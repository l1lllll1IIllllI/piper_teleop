"""잔차 보조자 (Residual Copilot, Sha 외 2026, arXiv 2603.17016) 기준선 PPO 학습 — 우리 다리 꽂기 시뮬 (exp007, 2026-11-18). 시뮬 전용.

방법·관측·보상: casil/teleop_sim/residual_copilot.py 머리말.
환경: N 개 프로세스 (spawn) 가 각자 rollout_insert 에피소드를 30 Hz 프레임 단위로 돈다. 조작자 = 사람 손 궤적 재생 (collect_insert_demos 와 같은
    seed → 궤적·조준 오차 0–6 mm · 시작 자세, 보조 'none' (꺼진 깔때기), 손목 서보 보정 COMP_WRIST_P). 매 프레임 관측을 주 프로세스로 보내고 행동을 받는다
    (CopilotOperator 의 policy 가 파이프). 성공 (처음 맞물림) · 실패 (손상 · 기울기 > 10° · 상판 이동 > 10 mm) 면 그 자리에서 끝, 12 s 가 지나면 시간 초과 (실패).
seed: 840000 + 작업자 번호 + k·N (train 800000– · val 810000– · test 820000– · pilot 830000– 와 안 겹침).
PPO: 원 설정 (γ 0.995, λ 0.95, lr 1e-4 KL 0.008 적응, clip 0.2, 가치 clip, horizon 128 /환경, minibatch 512, mini_epochs 4, critic_coef 2, grad_norm 1,
    bounds_loss 1e-4, 관측·가치 정규화, 이점 정규화). 환경별로 horizon 만큼 모이면 (다른 환경은 기다림) 한 번 갱신.
출력: ~/casil/runs/exp007_copilot_<tag>/ — latest.pt · best.pt (최근 200 에피소드 성공률 최고) · iter_XXXXX.pt, train_log.json (반복별 기록),
    episodes.jsonl (에피소드별).

    # 학습 (G1 어긋남 없음 / 배율 1, 회전 성분 없음)
    CASIL_PIPER_TELEOP=~/piper_teleop MUJOCO_GL=egl ~/casil_env/bin/python train_residual_copilot.py --tag gap0 --envs 4 --hours 6
    CASIL_PIPER_TELEOP=~/piper_teleop MUJOCO_GL=egl ~/casil_env/bin/python train_residual_copilot.py --tag gap1 --envs 4 --hours 6 --disturb 1.0 --rot 0
    # 평가 (rollout_insert 그대로, 결정적 행동). --ckpt none = 학습 안 한 망, --base 1 = 보조자 없이 같은 seed 도 같이
    ... train_residual_copilot.py --eval --ckpt ~/casil/runs/exp007_copilot_gap0/best.pt --seeds 810000-810029 --workers 2 --base 1
"""
import argparse
import json
import math
import multiprocessing as mp
import os
import sys
import time

os.environ.setdefault("MUJOCO_GL", "egl")
os.environ.setdefault("CASIL_PIPER_TELEOP", os.path.expanduser("~/piper_teleop"))

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, ROOT); sys.path.insert(0, HERE)

SEED0 = 840000
GEOM, GRASP = "manual52", 0.155


# ----------------------------------------------------------------------------------------------------------------------
# 에피소드 설정 (collect_insert_demos.run_one 과 같은 seed → 궤적·조준·시작 자세)
# ----------------------------------------------------------------------------------------------------------------------

def episode_spec(seed):
    import collect_insert_demos as D
    import eval_insert_funnel as E
    P = D.pool()
    rng = np.random.default_rng(seed + 7_000_000)
    src, ti, traj, i_stop = P[int(rng.integers(len(P)))]
    e = float(rng.choice([0.0, 2.0, 4.0, 6.0])) / 1000.0
    env, aim_dir, _ = E.insert_env(seed, GRASP, GEOM)
    return dict(src=src, ti=int(ti), traj=traj, i_stop=i_stop, e_mm=1000 * e, env=env, aim_xy=(e * np.cos(aim_dir), e * np.sin(aim_dir)))


def rollout_kw(spec, dscale, drot):
    import eval_insert_funnel as E
    import eval_insert_human as EH
    return dict(aim_xy=spec["aim_xy"], funnel=EH.filter_kw("none"), servo_comp=E.COMP_WRIST_P,
                disturb=dict(scale=dscale, rot=bool(drot)) if dscale > 0 else None)


# ----------------------------------------------------------------------------------------------------------------------
# 환경 작업자
# ----------------------------------------------------------------------------------------------------------------------

class _Stop(Exception):
    pass


def env_worker(wid, conn, n_envs, k0, dscale, drot, rew_cfg):
    """메시지 (작업자 → 주): ('step', obs, 직전 행동의 보상 또는 None, None) / ('done', None, 보상, 정보) / ('abort', None, None, 정보).
    주 → 작업자: ('act', 행동) / ('stop', None)."""
    import eval_insert_funnel as E
    E._init_worker()
    from casil.teleop_sim.human_operator import ReplayOperator
    from casil.teleop_sim.insert_task import rollout_insert
    from casil.teleop_sim.residual_copilot import CopilotOperator, CopilotReward, EpisodeEnd
    k = k0
    while True:
        seed = SEED0 + wid + k * n_envs
        k += 1
        spec = episode_spec(seed)
        sim = E._sim(GEOM, None)
        exl, box, t0 = [], {}, time.time()
        rew = CopilotReward(lambda: exl[0].hole, rew_cfg)

        def policy(obs):
            conn.send(("step", obs, box.pop("r", None), None))
            msg = conn.recv()
            if msg[0] == "stop":
                raise _Stop()
            return msg[1]

        def on_frame(op, st):
            if op.k == 0:
                return
            r, done, info = rew(st, op.res, op.res_prev)
            if done:
                raise EpisodeEnd(dict(info, n=op.k, terms=rew.terms))
            box["r"] = r

        ops = []

        def make_op(s, aim3):
            ops.append(CopilotOperator(ReplayOperator(spec["traj"], aim3, i_stop=spec["i_stop"]), sim, policy, on_frame=on_frame))
            return ops[-1]

        base = dict(seed=int(seed), src=spec["src"], traj=spec["ti"], e_mm=spec["e_mm"])
        try:
            out, _ = rollout_insert(sim, seed, spec["env"], ex_out=exl, operator=make_op, **rollout_kw(spec, dscale, drot))
            if not out.get("ok"):
                conn.send(("abort", None, None, dict(base, reason=out.get("reason"))))
                continue
            op = ops[0]                            # 12 s 다 돔: 마지막 행동의 보상 + 시간 초과
            r, _, info = rew(op.state(), op.res, op.res_prev, timeout=True)
            conn.send(("done", None, r, dict(base, **info, n=op.k, terms=rew.terms, rollout_success=bool(out["success"]),
                                             wall=round(time.time() - t0, 1), **op.summary())))
        except EpisodeEnd as ee:
            r = float(sum(ee.info["terms"].values()))
            conn.send(("done", None, r, dict(base, **ee.info, wall=round(time.time() - t0, 1), **ops[0].summary())))
        except _Stop:
            return
        except (EOFError, BrokenPipeError):
            return
        except Exception as ex:                    # 시뮬 예외: 이 에피소드만 버림
            conn.send(("abort", None, None, dict(base, reason=f"exception: {type(ex).__name__}: {ex}")))


# ----------------------------------------------------------------------------------------------------------------------
# PPO
# ----------------------------------------------------------------------------------------------------------------------

class PPO:
    def __init__(self, a):
        import torch
        from casil.teleop_sim.residual_copilot import make_net
        self.torch, self.a = torch, a
        self.net = make_net(log_std0=math.log(a.std0))
        self.opt = torch.optim.Adam(self.net.parameters(), lr=a.lr, eps=1e-8)
        self.lr = a.lr

    def act(self, obs):
        torch = self.torch
        with torch.no_grad():
            o = torch.as_tensor(obs, dtype=torch.float32)[None]
            d, mu, v = self.net.dist(o)
            act = d.sample()
            logp = d.log_prob(act).sum(-1)
            v = self.net.ret_rms.denorm(v)
        return act[0].numpy(), float(logp[0]), float(v[0])

    def value(self, obs):
        torch = self.torch
        with torch.no_grad():
            _, v = self.net(torch.as_tensor(np.asarray(obs), dtype=torch.float32)[None])
            return float(self.net.ret_rms.denorm(v)[0])

    def update(self, bufs, boot_obs):
        """bufs: 환경별 dict(obs, act, logp, val, rew, done) 리스트 (길이 horizon). boot_obs: 환경별 다음 관측."""
        torch, a = self.torch, self.a
        O, A, LP, V, RET, ADV = [], [], [], [], [], []
        for b, ob in zip(bufs, boot_obs):
            rew, done, val = np.array(b["rew"]), np.array(b["done"], float), np.array(b["val"])
            nv = self.value(ob)
            adv, last = np.zeros(len(rew)), 0.0
            for t in reversed(range(len(rew))):
                v_next = nv if t == len(rew) - 1 else val[t + 1]
                nonterm = 1.0 - done[t]
                delta = rew[t] + a.gamma * v_next * nonterm - val[t]
                last = delta + a.gamma * a.tau * nonterm * last
                adv[t] = last
            O.append(np.array(b["obs"])); A.append(np.array(b["act"])); LP.append(np.array(b["logp"])); V.append(val)
            ADV.append(adv); RET.append(adv + val)
        O, A, LP, V, ADV, RET = [torch.as_tensor(np.concatenate(x), dtype=torch.float32) for x in (O, A, LP, V, ADV, RET)]
        net = self.net
        net.ret_rms.update(RET[:, None])
        Vn, RETn = (V - net.ret_rms.mean.float()) / torch.sqrt(net.ret_rms.var.float() + 1e-5), net.ret_rms.norm(RET[:, None], clip=1e9)[:, 0]
        ADV = (ADV - ADV.mean()) / (ADV.std() + 1e-8)
        n, mb = len(O), min(a.minibatch, len(O))
        st = dict(pi_loss=[], v_loss=[], kl=[], clipfrac=[])
        net.train()
        for _ in range(a.mini_epochs):
            perm = torch.randperm(n)
            for i in range(0, n - mb + 1, mb):
                idx = perm[i:i + mb]
                d, mu, v = net.dist(O[idx])
                lp = d.log_prob(A[idx]).sum(-1)
                ratio = torch.exp(lp - LP[idx])
                s1, s2 = ratio * ADV[idx], ratio.clamp(1 - a.clip, 1 + a.clip) * ADV[idx]
                pi_loss = -torch.min(s1, s2).mean()
                v_clip = Vn[idx] + (v - Vn[idx]).clamp(-a.clip, a.clip)
                v_loss = torch.max((v - RETn[idx]) ** 2, (v_clip - RETn[idx]) ** 2).mean()
                b_loss = ((mu - 1.1).clamp_min(0) ** 2 + (-1.1 - mu).clamp_min(0) ** 2).sum(-1).mean()
                loss = pi_loss + 0.5 * a.critic_coef * v_loss + a.bounds_coef * b_loss
                self.opt.zero_grad()
                loss.backward()
                torch.nn.utils.clip_grad_norm_(net.parameters(), a.grad_norm)
                self.opt.step()
                with torch.no_grad():
                    lr_ = lp - LP[idx]
                    kl = (torch.exp(lr_) - 1 - lr_).mean().item()       # 근사 KL (k3 추정 — 늘 ≥ 0)
                    st["pi_loss"].append(pi_loss.item()); st["v_loss"].append(v_loss.item()); st["kl"].append(kl)
                    st["clipfrac"].append(((ratio - 1).abs() > a.clip).float().mean().item())
            # 원 설정의 adaptive lr (rl_games): KL 이 기준의 2 배를 넘으면 ÷1.5, 절반 아래면 ×1.5
            kl_ep = float(np.mean(st["kl"][-max(1, n // mb):]))
            if kl_ep > 2 * a.kl_threshold:
                self.lr = max(self.lr / 1.5, 1e-6)
            elif kl_ep < 0.5 * a.kl_threshold:
                self.lr = min(self.lr * 1.5, a.lr_max)
            for g in self.opt.param_groups:
                g["lr"] = self.lr
        net.eval()
        net.obs_rms.update(O)                        # 관측 정규화는 갱신 뒤에 (이번 갱신의 비율 계산과 일관되게)
        out = {k: float(np.mean(v)) for k, v in st.items()}
        out.update(lr=self.lr, std=[float(x) for x in net.log_std.exp().detach()], ret_mean=float(RET.mean()), v_mean=float(V.mean()))
        return out

    def save(self, path, extra):
        torch = self.torch
        tmp = path + ".tmp"
        torch.save(dict(model=self.net.state_dict(), cfg=self.net.cfg, optim=self.opt.state_dict(), lr=self.lr, **extra), tmp)
        os.replace(tmp, path)

    def load(self, path):
        ck = self.torch.load(path, map_location="cpu", weights_only=False)
        self.net.load_state_dict(ck["model"]); self.opt.load_state_dict(ck["optim"]); self.lr = ck["lr"]
        return ck


def train(a):
    import torch
    from multiprocessing.connection import wait
    torch.set_num_threads(a.threads)
    torch.manual_seed(a.seed)
    out = os.path.expanduser(os.path.join(a.runs, f"exp007_copilot_{a.tag}"))
    os.makedirs(out, exist_ok=True)
    ppo = PPO(a)
    it, steps, k0, log, best = 0, 0, 0, dict(args=vars(a), iters=[]), -1.0
    ep_hist = []
    if a.resume and os.path.exists(os.path.join(out, "latest.pt")):
        ck = ppo.load(os.path.join(out, "latest.pt"))
        it, steps, k0, best = ck["iter"], ck["env_steps"], ck["k_next"], ck.get("best", -1.0)
        log = json.load(open(os.path.join(out, "train_log.json")))
        ep_hist = [bool(r["success"]) for r in map(json.loads, open(os.path.join(out, "episodes.jsonl"))) if not r.get("aborted")]
        print(f"이어서: iter {it}, steps {steps}", flush=True)
    rew_cfg = json.loads(a.rew_cfg) if a.rew_cfg else None
    ctx = mp.get_context("spawn")
    N = a.envs
    procs, conns, last_msg = [None] * N, [None] * N, [0.0] * N
    k_next = [k0] * N
    n_eps = [0] * N              # 작업자별로 끝난 seed 수 (done/abort 하나 = seed 하나) → 다시 시작·이어하기 때 다음 seed 위치

    def start(i):
        pc, cc = ctx.Pipe()
        p = ctx.Process(target=env_worker, args=(i, cc, N, k_next[i], a.disturb, a.rot, rew_cfg), daemon=True)
        p.start()
        procs[i], conns[i], last_msg[i] = p, pc, time.time()

    for i in range(N):
        start(i)
    bufs = [dict(obs=[], act=[], logp=[], val=[], rew=[], done=[]) for _ in range(N)]
    pending, held = [None] * N, [None] * N
    ep_ret, ep_f = [0.0] * N, open(os.path.join(out, "episodes.jsonl"), "a", encoding="utf-8")
    t_start, t_it, n_ep_it, term_sum = time.time(), time.time(), 0, {}

    def finalize(i, r, done):
        if pending[i] is None:
            return
        o, act, lp, v = pending[i]
        b = bufs[i]
        b["obs"].append(o); b["act"].append(act); b["logp"].append(lp); b["val"].append(v); b["rew"].append(r); b["done"].append(bool(done))
        ep_ret[i] += r
        pending[i] = None

    def send_act(i, obs):
        act, lp, v = ppo.act(obs)
        conns[i].send(("act", act))
        pending[i] = (obs, act, lp, v)

    def budget_left():
        return (a.max_steps <= 0 or steps < a.max_steps) and (a.hours <= 0 or time.time() - t_start < a.hours * 3600) and (a.iters <= 0 or it < a.iters)

    print(f"학습 시작: {out}  envs {N}  disturb {a.disturb} rot {a.rot}", flush=True)
    while budget_left():
        live = [i for i in range(N) if held[i] is None]
        ready = wait([conns[i] for i in live], timeout=5.0)
        now = time.time()
        for c in ready:
            i = conns.index(c)
            try:
                kind, obs, r, info = c.recv()
            except (EOFError, OSError):
                print(f"작업자 {i} 끊김 → 다시 시작", flush=True)
                finalize(i, 0.0, True); ep_ret[i] = 0.0
                k_next[i] += n_eps[i] + 1; n_eps[i] = 0; start(i)
                continue
            last_msg[i] = now
            if kind == "step":
                if r is not None:
                    finalize(i, r, False)
                if len(bufs[i]["rew"]) >= a.horizon:
                    held[i] = obs
                else:
                    send_act(i, obs)
            elif kind == "done":
                finalize(i, r, True)
                rec = dict(info, ret=round(ep_ret[i], 3), iter=it, env_steps=steps + sum(len(b["rew"]) for b in bufs), env=i)
                ep_f.write(json.dumps(rec, ensure_ascii=False, default=float) + "\n"); ep_f.flush()
                ep_hist.append(bool(info["success"])); n_ep_it += 1; n_eps[i] += 1
                for kk, vv in info.get("terms", {}).items():
                    term_sum[kk] = term_sum.get(kk, 0.0) + vv
                ep_ret[i] = 0.0
            elif kind == "abort":
                finalize(i, 0.0, True)
                ep_ret[i] = 0.0; n_eps[i] += 1
                ep_f.write(json.dumps(dict(info, aborted=True, env=i), ensure_ascii=False, default=float) + "\n"); ep_f.flush()
        for i in range(N):                           # 멈춘 작업자 (물리 폭주 등) 감시
            if held[i] is None and now - last_msg[i] > a.stall_sec:
                print(f"작업자 {i} 응답 없음 {a.stall_sec:.0f} s → 다시 시작", flush=True)
                procs[i].kill(); procs[i].join(5)
                finalize(i, 0.0, True); ep_ret[i] = 0.0
                k_next[i] += n_eps[i] + 1; n_eps[i] = 0; start(i)
        if all(h is not None for h in held):
            t_col = time.time() - t_it
            n_new = sum(len(b["rew"]) for b in bufs)
            stats = ppo.update(bufs, held)
            steps += n_new; it += 1
            win = ep_hist[-200:]
            sr = float(np.mean(win)) if win else None
            rec = dict(iter=it, env_steps=steps, wall_h=round((time.time() - t_start) / 3600, 4), episodes=len(ep_hist), ep_this_iter=n_ep_it,
                       success_rate_200=sr, success_rate_iter=float(np.mean(ep_hist[-n_ep_it:])) if n_ep_it else None,
                       steps_per_s=round(n_new / max(t_col, 1e-6), 1), collect_s=round(t_col, 1), update_s=round(time.time() - t_it - t_col, 2),
                       rew_mean=float(np.mean(np.concatenate([b["rew"] for b in bufs]))),
                       terms_per_ep={kk: round(vv / max(n_ep_it, 1), 3) for kk, vv in term_sum.items()}, **stats)
            log["iters"].append(rec)
            print(json.dumps({k: rec[k] for k in ("iter", "env_steps", "episodes", "success_rate_200", "steps_per_s", "kl", "lr")}), flush=True)
            extra = dict(iter=it, env_steps=steps, k_next=max(k + n for k, n in zip(k_next, n_eps)) + 1, best=best, disturb=a.disturb, rot=a.rot)
            if it % a.save_every == 0 or not budget_left():
                ppo.save(os.path.join(out, "latest.pt"), extra)
                tmp = os.path.join(out, "train_log.json.tmp")
                json.dump(log, open(tmp, "w"), ensure_ascii=False, indent=1, default=float); os.replace(tmp, os.path.join(out, "train_log.json"))
            if it % a.keep_every == 0:
                ppo.save(os.path.join(out, f"iter_{it:05d}.pt"), extra)
            if sr is not None and len(ep_hist) >= min(200, a.best_min_eps) and sr > best:
                best = sr
                extra["best"] = best
                ppo.save(os.path.join(out, "best.pt"), extra)
            bufs = [dict(obs=[], act=[], logp=[], val=[], rew=[], done=[]) for _ in range(N)]
            for i in range(N):
                obs, held[i] = held[i], None
                send_act(i, obs)
            t_it, n_ep_it, term_sum = time.time(), 0, {}
    # 끝: 저장 후 작업자 정리
    ppo.save(os.path.join(out, "latest.pt"), dict(iter=it, env_steps=steps, k_next=max(k + n for k, n in zip(k_next, n_eps)) + 1, best=best,
                                                   disturb=a.disturb, rot=a.rot))
    log["done"] = dict(iter=it, env_steps=steps, wall_h=(time.time() - t_start) / 3600, episodes=len(ep_hist), best_success_rate_200=best)
    json.dump(log, open(os.path.join(out, "train_log.json"), "w"), ensure_ascii=False, indent=1, default=float)
    for i in range(N):
        try:
            conns[i].send(("stop", None))
        except Exception:
            pass
    for p in procs:
        p.join(10)
        if p.is_alive():
            p.kill()
    ep_f.close()
    print("끝", json.dumps(log["done"]), flush=True)


# ----------------------------------------------------------------------------------------------------------------------
# 평가: rollout_insert 그대로 (데모 수집과 같은 호출)
# ----------------------------------------------------------------------------------------------------------------------

def eval_one(task):
    seed, ckpt, use_copilot, dscale, drot = task
    import eval_insert_funnel as E
    from casil.teleop_sim.human_operator import ReplayOperator
    from casil.teleop_sim.insert_task import rollout_insert
    from casil.teleop_sim.residual_copilot import copilot_factory, load_copilot
    spec = episode_spec(seed)
    sim = E._sim(GEOM, None)
    base_f = lambda s, aim3: ReplayOperator(spec["traj"], aim3, i_stop=spec["i_stop"])
    ops = []
    if use_copilot:
        f = copilot_factory(sim, load_copilot(None if ckpt in (None, "none") else ckpt), base_f)
        op_f = lambda s, aim3: ops.append(f(s, aim3)) or ops[-1]
    else:
        op_f = base_f
    t0 = time.time()
    r, _ = rollout_insert(sim, seed, spec["env"], operator=op_f, **rollout_kw(spec, dscale, drot))
    keys = ("success", "engaged", "damaged", "tilt_deg", "tilt_deg_max", "start_tilt_deg", "top_moved_mm", "tip_lat_mm_at_mouth", "f_contact_max", "t_engage", "tcp_gap_mm_med", "reason")
    res = dict(seed=seed, copilot=bool(use_copilot), e_mm=spec["e_mm"], wall=round(time.time() - t0, 1), **{k: r.get(k) for k in keys})
    if ops:
        res.update(ops[0].summary())
    return res


def evaluate(a):
    lo, _, hi = a.seeds.partition("-")
    seeds = list(range(int(lo), int(hi) + 1)) if hi else [int(s) for s in a.seeds.split(",")]
    tasks = [(s, a.ckpt, True, a.disturb, a.rot) for s in seeds] + ([(s, None, False, a.disturb, a.rot) for s in seeds] if a.base else [])
    import eval_insert_funnel as E
    with mp.get_context("spawn").Pool(a.workers, initializer=E._init_worker) as pool:
        res = list(pool.imap(eval_one, tasks))
    for r in res:
        print(json.dumps(r, ensure_ascii=False, default=float), flush=True)
    for cop in (True, False):
        rr = [r for r in res if r["copilot"] == cop]
        if rr:
            print(f"{'copilot' if cop else 'base'}: 성공 {sum(r['success'] for r in rr)}/{len(rr)}", flush=True)
    if a.eval_out:
        with open(os.path.expanduser(a.eval_out), "a", encoding="utf-8") as f:
            for r in res:
                f.write(json.dumps(dict(r, ckpt=a.ckpt, disturb=a.disturb, rot=a.rot), ensure_ascii=False, default=float) + "\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", default="gap0")
    ap.add_argument("--runs", default="~/casil/runs")
    ap.add_argument("--envs", type=int, default=2)
    ap.add_argument("--disturb", type=float, default=0.0, help="G1 명령–실제 어긋남 재생 배율 (0 = 끔)")
    ap.add_argument("--rot", type=int, default=0, help="어긋남 재생에 회전 성분 (1/0)")
    ap.add_argument("--hours", type=float, default=0.0, help="벽시계 예산 (0 = 제한 없음)")
    ap.add_argument("--max_steps", type=int, default=0, help="환경 걸음 예산 (0 = 제한 없음)")
    ap.add_argument("--iters", type=int, default=0, help="PPO 반복 예산 (0 = 제한 없음)")
    ap.add_argument("--resume", type=int, default=0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--threads", type=int, default=2)
    # PPO (원 rl_games_ppo_cfg.yaml 값)
    ap.add_argument("--gamma", type=float, default=0.995)
    ap.add_argument("--tau", type=float, default=0.95)
    ap.add_argument("--lr", type=float, default=1e-4)
    ap.add_argument("--kl_threshold", type=float, default=0.008)
    ap.add_argument("--lr_max", type=float, default=1e-3, help="적응 lr 상한 (rl_games 는 1e-2 — 우리 묶음이 원 16k 보다 훨씬 작아 낮춤)")
    ap.add_argument("--clip", type=float, default=0.2)
    ap.add_argument("--horizon", type=int, default=128, help="환경당 걸음 (원 128; 환경 4 개면 256 권장 → 묶음 1024)")
    ap.add_argument("--minibatch", type=int, default=512)
    ap.add_argument("--mini_epochs", type=int, default=4)
    ap.add_argument("--critic_coef", type=float, default=2.0)
    ap.add_argument("--grad_norm", type=float, default=1.0)
    ap.add_argument("--bounds_coef", type=float, default=1e-4)
    ap.add_argument("--std0", type=float, default=0.3, help="처음 탐색 표준편차 (원 설정 1.0 — residual_copilot.make_net 설명)")
    ap.add_argument("--rew_cfg", default="", help="보상 설정 덮어쓰기 JSON (residual_copilot.REW 키)")
    ap.add_argument("--save_every", type=int, default=5)
    ap.add_argument("--keep_every", type=int, default=100)
    ap.add_argument("--best_min_eps", type=int, default=200)
    ap.add_argument("--stall_sec", type=float, default=300.0)
    # 평가
    ap.add_argument("--eval", action="store_true")
    ap.add_argument("--ckpt", default="none")
    ap.add_argument("--seeds", default="810000-810002")
    ap.add_argument("--workers", type=int, default=2)
    ap.add_argument("--base", type=int, default=0, help="보조자 없는 조작자도 같은 seed 로 (짝 비교)")
    ap.add_argument("--eval_out", default="")
    a = ap.parse_args()
    if a.eval:
        evaluate(a)
    else:
        train(a)


if __name__ == "__main__":
    main()
