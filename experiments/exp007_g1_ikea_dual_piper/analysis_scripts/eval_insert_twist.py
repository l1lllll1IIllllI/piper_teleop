"""꽂기 → 조이기 이어 돌리기 평가 (exp007, 2026-11-14, 사용자 결정 '연결 평가 진행'). val seed (810000–) 만 — 탐색용, test seed 는 쓰지 않는다.

    python eval_insert_twist.py --n 30 --workers 22 --out results/exp007/insert_twist_val_v1.json

장면·그리퍼·조이기 실행기·정책 = 규약 v3 (test_protocol_v3.json: 그리퍼 25 N · abs_height · 쥔 동안만 CBF · hand-mlp-s0) 그대로.
꽂기 = eval_insert_funnel.py 와 같은 시작점·조작자·깔때기 필터 (v2, FUNNEL), 잡는 높이는 조이기와 같은 env_params(seed)['g_sim'] (≈ 155 mm).
조건: 손목 마찰 {모델 값, 0.03} × { twist_only (지금까지의 조이기 평가: 맞물린 상태를 만들어 놓고 시작),
       chain (꽂기 → 놓고 다시 잡기 → 조이기): 깔때기 · 곧게 e {0, 4, 8} mm / 필터 없음 · 맞추고 내려감 e {0, 4} mm,
       direct (꽂기부터 조이기 자세로 쥐고 쥔 채 이어감): 깔때기 · 곧게 e 0 — 비교용 }.
전체 성공 = 꽂기 성공 ∧ 조이기 성공 (완전 체결 · 손상 없음 · 기울기 < 10° · 상판 이동 < 10 mm, 조이기 230 s 안). 시작 IK 실패도 실패로 셈.

    python eval_insert_twist.py --set comp --n 30 --workers 22 --out results/exp007/insert_twist_val_comp_v1.json
--set comp (2026-11-14): 엔코더 기준 손목 보정을 꽂기 동안만 / 조이기까지 넣은 연결 (conditions 설명). 기본 --set v1 은 위의 처음 조건 그대로.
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

VAL0 = 810000
CKPT = os.path.join(ROOT, "runs", "exp007v2h_hand_mlp_s0", "best.pt")
EXECUTOR = dict(abs_height=True, cbf=dict(active=True, when="closed", r_mm=3.0, z_mm=3.0, e_deg=12.0, gamma=0.2, m_mm=None))     # 규약 v3
MAX_SEC = 230.0
STALL_SEC = 1200.0


def conditions(which="v1"):
    C = []
    if which == "comp":
        # 엔코더 기준 손목 보정 (casil.teleop_sim.servo_comp, 2026-11-14 사용자 결정 '진행하자'). comp: 'insert' = 꽂기 동안만, 'both' = 조이기까지.
        # comp_cfg: 'j6' = eval_insert_funnel.COMP (joint6 비례+적분), 'wristp' = COMP_WRIST_P (손목 세 관절 비례). 보정 없는 기준선은 v1 결과 + 조준 4 mm 한 조건 (같은 수치가 나오는지 확인용)
        for wrist in (None, 0.03):
            C.append(dict(wrist=wrist, mode="twist_only", method=None, e_mm=0, comp="both", comp_cfg="j6"))
            C.append(dict(wrist=wrist, mode="chain", method="funnel_trust", e_mm=4))
            for comp in ("insert", "both"):
                for e in (0, 4, 8):
                    C.append(dict(wrist=wrist, mode="chain", method="funnel_trust", e_mm=e, comp=comp, comp_cfg="j6"))
            for e in (4, 8):
                C.append(dict(wrist=wrist, mode="chain", method="funnel_trust", e_mm=e, comp="insert", comp_cfg="wristp"))
        return C
    for wrist in (None, 0.03):
        C.append(dict(wrist=wrist, mode="twist_only", method=None, e_mm=0))
        for e in (0, 4, 8):
            C.append(dict(wrist=wrist, mode="chain", method="funnel_trust", e_mm=e))
        for e in (0, 4):
            C.append(dict(wrist=wrist, mode="chain", method="none_careful", e_mm=e))
        C.append(dict(wrist=wrist, mode="direct", method="funnel_trust", e_mm=0))
    return C


_POL = {}


def _init_worker():
    import faulthandler
    faulthandler.enable()
    import torch
    torch.set_num_threads(1)


def run_one(task):
    ci, c, seed = task
    import eval_insert_funnel as E
    from gen_statgen_demos import env_params
    from casil.teleop_sim.insert_twist import rollout_insert_twist
    from casil.teleop_sim.twist_policy import Policy, rollout_hand
    if "p" not in _POL:
        _POL["p"] = Policy(CKPT)
    pol, sim = _POL["p"], E._sim("stud16", c["wrist"])
    p = env_params(seed)
    t0 = time.time()
    cfg = {"j6": E.COMP, "wristp": E.COMP_WRIST_P}[c["comp_cfg"]] if c.get("comp") else None
    ins_comp = dict(servo_comp=cfg) if cfg is not None else {}
    ex_kw = dict(EXECUTOR, servo_comp=cfg) if c.get("comp") == "both" else EXECUTOR
    try:
        if c["mode"] == "twist_only":
            tw = rollout_hand(pol, sim, seed, p, max_sec=MAX_SEC, executor_kw=ex_kw)
            r = dict(seed=int(seed), success=bool(tw.get("success", False)), stage=("done" if tw.get("success") else "twist") if "tight" in tw else "twist_start",
                     insert=None, twist=tw)
        else:
            ienv, aim_dir, _ = E.insert_env(seed, 0.155)
            env = dict(top_jitter=p["top_jitter"], g_sim=p["g_sim"], bias_extra_deg=p["bias_extra_deg"], leg_yaw=p["leg_yaw"], start_xy=ienv["start_xy"], h0=ienv["h0"])
            active, approach = E.METHODS[c["method"]]
            e = c["e_mm"] / 1000.0
            r = rollout_insert_twist(pol, sim, seed, env, insert_kw=dict(aim_xy=(e * np.cos(aim_dir), e * np.sin(aim_dir)), op_kw=dict(approach=approach),
                                                                        funnel=dict(active=active, **E.FUNNEL), **ins_comp),
                                     executor_kw=ex_kw, max_sec=MAX_SEC, regrasp=(c["mode"] == "chain"))
    except Exception as ex:            # 한 에피소드의 예외가 전체를 멈추지 않게 — 실패로 세고 사유를 남김
        r = dict(seed=int(seed), success=False, stage="exception", reason=f"{type(ex).__name__}: {ex}", insert=None, twist=None)
    r["wall"] = round(time.time() - t0, 1)
    return ci, r


def summarize(c, eps):
    E_ = sorted(eps, key=lambda r: r["seed"])
    tw = [r["twist"] for r in E_ if r.get("twist") and "tight" in r["twist"]]
    ok = [t for t in tw if t["success"]]
    med = lambda v: float(np.median(v)) if len(v) else None
    stages = {}
    for r in E_:
        stages[r["stage"]] = stages.get(r["stage"], 0) + 1
    out = dict(c, n=len(E_), success=int(sum(r["success"] for r in E_)), stages=stages,
               inserted=int(sum(bool(r["insert"] and r["insert"].get("success")) for r in E_)) if c["mode"] != "twist_only" else None,
               twist_started=len(tw), twist_success=len(ok), tight=int(sum(t["tight"] for t in tw)), damaged=int(sum(t["damaged"] for t in tw)),
               t_tight_med=med([t["t_tight"] for t in ok]), leg_tilt_med=med([t["leg_tilt_deg"] for t in tw]),
               top_moved_max=float(max([t["top_moved_mm"] for t in tw], default=0.0)), turns_med=med([t["turns"] for t in tw]))
    rg = [t["regrasp"] for t in tw if "regrasp" in t]
    if rg:
        out["regrasp"] = dict(regrasped=int(sum(g["regrasped"] for g in rg)), engaged_after=int(sum(g["engaged_after_regrasp"] for g in rg)),
                              yaw_reached_deg_med=med([g["yaw_reached_deg"] for g in rg]), tilt_after_deg_med=med([g["tilt_after_regrasp_deg"] for g in rg]),
                              t_regrasp_med=med([g["t_regrasp"] for g in rg]))
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=30)
    ap.add_argument("--workers", type=int, default=20)
    ap.add_argument("--out", required=True)
    ap.add_argument("--only", type=int, nargs="*", help="조건 번호만 (시험용)")
    ap.add_argument("--set", default="v1", choices=["v1", "comp"])
    a = ap.parse_args()
    if os.path.exists(a.out):
        raise SystemExit(f"이미 있음: {a.out}")
    C = conditions(a.set)
    idx = list(range(len(C))) if not a.only else a.only
    seeds = [VAL0 + i for i in range(a.n)]
    tasks = [(ci, C[ci], s) for ci in idx for s in seeds]
    res = {ci: [] for ci in idx}
    lost, t0 = [], time.time()
    with mp.Pool(a.workers, initializer=_init_worker) as pool:
        pend = {i: pool.apply_async(run_one, (t,)) for i, t in enumerate(tasks)}
        done, last = 0, time.time()
        while pend:
            got = [i for i, h in pend.items() if h.ready()]
            for i in got:
                ci, r = pend.pop(i).get()
                res[ci].append(r); done += 1
                if done % 30 == 0:
                    print(f"{done}/{len(tasks)}  {time.time() - t0:.0f} s", flush=True)
            if got:
                last = time.time()
            elif time.time() - last > STALL_SEC:
                for i in sorted(pend):
                    ci, c, seed = tasks[i]
                    res[ci].append(dict(seed=int(seed), success=False, stage="worker_lost", insert=None, twist=None))
                    lost.append(dict(c, seed=int(seed)))
                    print("LOST", c, seed, flush=True)
                break
            else:
                time.sleep(0.5)
    import eval_insert_funnel as E
    out = dict(split="val", seeds=[seeds[0], seeds[-1]], n=a.n, ckpt=os.path.relpath(CKPT, ROOT), executor=EXECUTOR, max_sec=MAX_SEC, grip=E.GRIP, funnel=E.FUNNEL, set=a.set,
               comp=dict(j6=dict(E.COMP, joints=list(E.COMP["joints"])), wristp=dict(E.COMP_WRIST_P, joints=list(E.COMP_WRIST_P["joints"]))),
               lost_episodes=lost, wall_sec=time.time() - t0,
               note="합성 조작자 (사람 데이터 아님) · 치수·서보 값은 가정 · 구멍 축·다리 끝 위치는 시뮬 참값 · val seed 탐색 (규약 고정·test 아님)",
               conditions=[summarize(C[ci], res[ci]) for ci in idx],
               episodes=[dict(C[ci], episodes=sorted(res[ci], key=lambda r: r["seed"])) for ci in idx])
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    json.dump(out, open(a.out, "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
    for s in out["conditions"]:
        print(f"wrist {str(s['wrist']):5s} {s['mode']:10s} {str(s['method']):13s} e {s['e_mm']} comp {str(s.get('comp')):6s} {str(s.get('comp_cfg')):6s}: 전체 {s['success']:2d}/{s['n']} | 꽂기 {s['inserted']} 조이기 시작 {s['twist_started']} 성공 {s['twist_success']}"
              f" | 단계 {s['stages']} | 체결 시각 중앙 {s['t_tight_med']} 기울기 중앙 {s['leg_tilt_med']} | {s.get('regrasp')}")
    print("saved", a.out, f"{time.time() - t0:.0f} s")
