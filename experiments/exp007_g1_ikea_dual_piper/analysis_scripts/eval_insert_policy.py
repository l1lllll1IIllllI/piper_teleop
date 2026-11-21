"""B축 시범 ③: 학습한 꽂기 정책 평가 — 수집 때 보조 × 배치 때 필터 2×2 (exp007, 2026-11-18). 시뮬 시간, val seed.

정책이 사람 자리를 대신한다: 관측 (실측 관절 · 다리 끝 − 구멍 · TCP − 구멍 · 기울기, 30 Hz, 이력 4) → 16프레임 Δq 묶음, 앞 8개 실행
(q_target = 예측 시점 실측 관절 + Δq_k) → 오른팔 StreamingArm.set_target. 배치 필터 on 이면 같은 팔의 명령 필터 (실측 상태 깔때기 + 속도 제한) 가
목표로 가는 100 Hz 걸음을 고친다 (사람 teleop 때와 같은 명령 버스). 손목 서보 보정은 항상 켬 (수집 때와 같음). 장면·시작 = insert_env (manual52).
성공 = 12 s 안 나사 맞물림 · 손상 없음 · 기울기 < 10° · 상판 이동 < 10 mm (rollout_insert 와 같음).

    ~/casil_env/bin/python eval_insert_policy.py --policies none_all,cmd_cbf_all,ours_all,none_eq,cmd_cbf_eq,ours_eq --deploy off,on --n 60 --out results/exp007/insert_policy_val_v1.json
"""
import argparse
import json
import multiprocessing as mp
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, ROOT); sys.path.insert(0, HERE)

import eval_insert_funnel as E  # noqa: E402
import eval_insert_human as EH  # noqa: E402

DEPLOY = {"off": None, "on": "bloom_funnel_g20_meas+gov15", "cmd": "bloom_funnel_g20",
          "on2": "bloom_funnel_g20_meas_slack+gov15"}     # on2 (2026-11-18): 멈춤 대신 어김 최소. 배치 때 손목 카메라는 없음 (정책 루프가 카메라 보정을 돌리지 않음)
FPS, T_TOTAL = 30, 12.0
_POL = {}


def _init():
    E._init_worker()
    import torch
    torch.set_num_threads(1)


def policy(name):
    if name not in _POL:
        from casil.teleop_sim.twist_policy import Policy
        _POL[name] = Policy(os.path.join(ROOT, "runs", f"exp007_insert_{name}", "best.pt"), device="cpu", execute=8)
    return _POL[name]


def obs(sim):
    tip, ax, _ = sim.leg_pose()
    hole = sim.hole_world(sim.hole_R)
    return np.concatenate([sim.q("R"), tip - hole, sim.tcp_world("R")[0] - hole, [np.arccos(np.clip(ax[2], -1, 1))]]).astype(np.float32)


def run_one(task):
    pname, dep, seed, dscale, drot = task
    from casil.teleop_sim.insert_task import InsertExecutor, leg_top_force
    sim = E._sim("manual52", None)
    env, _, _ = E.insert_env(seed, 0.155, "manual52")
    t0 = time.time()
    fk = EH.filter_kw(DEPLOY[dep]) if DEPLOY[dep] else None
    ex = InsertExecutor(sim, seed, env, funnel=fk, servo_comp=E.COMP_WRIST_P, disturb=dict(scale=dscale, rot=drot) if dscale > 0 else None)
    if not ex.ok:
        return dict(policy=pname, deploy=dep, seed=seed, ok=False, success=False, reason=ex.reason)
    pol = policy(pname)
    pol.reset()
    K, arm, spec = ex.K, ex.arms["R"], ex.tele["R"].spec
    th = sim.threads[0]
    chunk, j, q_base, last_ok, n_rej = None, 0, None, arm.q_target.copy(), 0
    t_eng, lat_mouth, f_max, n = None, None, 0.0, int(T_TOTAL * FPS)
    trk, lab = pol.cfg.get("obs_mode") == "trk", pol.cfg.get("label", "meas")      # 2026-11-20: 추종 어긋남 관측 · 명령 기준 라벨
    for k in range(n):
        o = obs(sim)
        if trk:
            o = np.concatenate([o, (arm.q_cmd - o[:6]).astype(np.float32)])
        pol.push(o)
        if chunk is None or j >= pol.execute:
            chunk, j = pol.predict(), 0
            q_base = np.array(arm.q_cmd, np.float64) if lab == "cmd" else o[:6].astype(np.float64)
        q = np.clip(q_base + chunk[j], K.JOINT_MIN, K.JOINT_MAX)
        j += 1
        if ex.T.pose_problem(spec, q):
            q, n_rej = last_ok, n_rej + 1
        last_ok = q
        arm.set_target(q)
        ex.k += 1
        ex.advance()
        tip, _, _ = sim.leg_pose()
        rel = tip - sim.hole_world(sim.hole_R)
        if lat_mouth is None and rel[2] < 0.002:
            lat_mouth = float(1000 * np.hypot(rel[0], rel[1]))
        f_max = max(f_max, float(leg_top_force(sim)))
        if t_eng is None and th.engaged:
            t_eng = k / FPS
        if (t_eng is not None and k / FPS - t_eng > 1.0) or th.damaged:
            break
    _, ax, _ = sim.leg_pose()
    tilt = float(np.degrees(np.arccos(np.clip(ax[2], -1, 1))))
    moved = float(1000 * np.linalg.norm(sim.hole_world(sim.hole_R)[:2] - ex.hole[:2]))
    succ = bool(th.engaged and not th.damaged and tilt < 10 and moved < 10)
    return dict(policy=pname, deploy=dep, seed=int(seed), ok=True, success=succ, engaged=bool(th.engaged), damaged=bool(th.damaged), tilt_deg=tilt,
                top_moved_mm=moved, t_engage=t_eng, tip_lat_mm_at_mouth=lat_mouth, f_contact_max=f_max, rejected=n_rej,
                tip_h_mm_end=float(1000 * rel[2]), wall=round(time.time() - t0, 1),
                funnel=(ex.funnel.summary() if ex.funnel is not None else None))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--policies", required=True)
    ap.add_argument("--deploy", default="off,on")
    ap.add_argument("--n", type=int, default=60)
    ap.add_argument("--seed0", type=int, default=E.VAL0)
    ap.add_argument("--workers", type=int, default=19)
    ap.add_argument("--out", required=True)
    ap.add_argument("--disturb", type=float, default=0.0, help="G1 명령–실제 어긋남 재생 배율 (collect_insert_demos 와 같음)")
    ap.add_argument("--rot", type=int, default=1, help="어긋남 재생에 회전 성분 (1/0)")
    a = ap.parse_args()
    P, Dp = a.policies.split(","), a.deploy.split(",")
    tasks = [(p, d, a.seed0 + i, a.disturb, bool(a.rot)) for p in P for d in Dp for i in range(a.n)]
    print(f"정책 {len(P)} × 배치 {len(Dp)} × seed {a.n} = {len(tasks)}", flush=True)
    res, t0 = {}, time.time()
    with mp.get_context("spawn").Pool(a.workers, initializer=_init) as pool:
        for r in pool.imap_unordered(run_one, tasks, chunksize=1):
            res.setdefault((r["policy"], r["deploy"]), []).append(r)
    rows = []
    for p in P:
        for d in Dp:
            R = sorted(res.get((p, d), []), key=lambda r: r["seed"])
            S = [r for r in R if r.get("ok")]
            med = lambda k_: float(np.median([r[k_] for r in S if r.get(k_) is not None])) if any(r.get(k_) is not None for r in S) else None
            row = dict(policy=p, deploy=d, n=len(R), success=int(sum(r["success"] for r in R)), engaged=int(sum(r.get("engaged", False) for r in R)),
                       damaged=int(sum(r.get("damaged", False) for r in R)), f_contact_max_med=med("f_contact_max"), tip_lat_mm_at_mouth_med=med("tip_lat_mm_at_mouth"),
                       t_engage_med=med("t_engage"), fail_reasons=sorted({str(r.get("reason")) for r in R if not r.get("ok")}),
                       by_seed=[[r["seed"], bool(r["success"])] for r in R])
            rows.append(row)
            print(f"{p:14s} 배치 필터 {d:3s}: {row['success']:3d}/{row['n']}  접촉력 중앙 {row['f_contact_max_med']}  입구 옆 오차 중앙 {row['tip_lat_mm_at_mouth_med']}", flush=True)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    json.dump(dict(note="B축 시범: 보조 조건별 데모로 학습한 꽂기 정책 (MLP) × 배치 필터. 시뮬, val seed, 관측의 다리·구멍 위치는 참값.",
                   seeds=[a.seed0, a.seed0 + a.n - 1], disturb_scale=a.disturb, disturb_rot=bool(a.rot), rows=rows, sec=round(time.time() - t0)), open(a.out, "w"), ensure_ascii=False, indent=1)
    print("saved", a.out, round(time.time() - t0), "s")


if __name__ == "__main__":
    main()
