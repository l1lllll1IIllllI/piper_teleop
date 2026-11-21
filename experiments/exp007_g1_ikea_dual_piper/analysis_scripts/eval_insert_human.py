"""다리 꽂기 평가 — 실제 사람 동작 조작자 (exp007, 2026-11-16).

eval_insert_funnel.py 의 bloom 비교와 같은 장면·초기조건·필터 설정 (manual52 = 받는 폭 2 mm, 구멍 오차 0) 에서
합성 조작자 (VisualOperator) 대신 human_operator.ReplayOperator 로 실제 사람 궤적을 재생한다 (열린 고리).
궤적: --traj npz (extract_human_reaches.py 출력). seed 는 val 810000–810029 만 쓰고, seed 하나에 서로 다른 궤적 --per_seed 개를 짝지어
(궤적 = (i + j·step) mod N) 조건마다 30 × per_seed 에피소드. 조준 오차 방향은 seed 별 무작위 (eval_insert_funnel 과 같음).

    python eval_insert_human.py --traj results/exp007/human_reaches_teleop_v1.npz --out results/exp007/insert_human_val_v1.json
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

FILTERS = {   # 이름: 필터 인자 (eval_insert_funnel 의 bloom 비교와 같은 값)
    "none": dict(active=False, **E.FUNNEL),
    "ours": dict(active=True, **dict(E.FUNNEL, qp="exact")),
    "bloom_funnel_g20": dict(active=True, **dict(E.FUNNEL, kind="bloom", mode="funnel", gamma_c=20.0)),
    "bloom_plane_g20": dict(active=True, **dict(E.FUNNEL, kind="bloom", mode="plane", gamma_c=20.0)),
    # 실측 관절로 장벽을 재는 변형 (2026-11-17, 원문 그림 1 '실제 위치 x_g' 해석) — 위 둘은 명령 관절 기준
    "bloom_funnel_g20_meas": dict(active=True, **dict(E.FUNNEL, kind="bloom", mode="funnel", gamma_c=20.0, state="meas")),
    "bloom_plane_g20_meas": dict(active=True, **dict(E.FUNNEL, kind="bloom", mode="plane", gamma_c=20.0, state="meas")),
    # 실측 상태 장벽 + 풀 수 없을 때 멈추지 않고 어김 최소 걸음 (2026-11-18, G1 어긋남 재생에서 'hold' 가 멈춘 채 다리가 기우는 문제)
    "bloom_funnel_g20_meas_slack": dict(active=True, **dict(E.FUNNEL, kind="bloom", mode="funnel", gamma_c=20.0, state="meas", infeasible="slack")),
}
_TR = {}


def filter_kw(name):
    """'ours' · 'none+gov30' · 'bloom_funnel_g20+gov15' … → rollout_insert 의 funnel 인자. '+govV' = 구멍 근처 다리 끝 속도 상한 V mm/s
    (speed_governor.SpeedGovernor 기본 구역: 입구 중심 20 mm 안 V, 60 mm 까지 선형으로 300 mm/s, 그 밖 제한 없음)."""
    base, _, gov = name.partition("+gov")
    kw = dict(FILTERS[base])
    if gov:
        kw["gov"] = dict(v_near_mm_s=float(gov))
    return kw


def _trajs(path):
    if path not in _TR:
        z = np.load(path, allow_pickle=True)
        _TR[path] = (list(z["trajs"]), json.loads(str(z["meta"])))
    return _TR[path]


def run_one(task):
    ci, c, seed, ti, traj_path = task
    from casil.teleop_sim.human_operator import ReplayOperator
    from casil.teleop_sim.insert_task import rollout_insert
    env, aim_dir, _ = E.insert_env(seed, 0.155, "manual52")
    e = c["e_mm"] / 1000.0
    ops = []
    if traj_path is None:          # --synthetic: 기존 합성 조작자 '곧게 내려감' (eval_insert_funnel 의 funnel_trust 와 같은 조작자) — 회귀 확인용
        make, op_kw = None, dict(approach=0.0)
    else:
        T, M = _trajs(traj_path)
        op_kw = None

        def make(s, aim3):
            op = ReplayOperator(T[ti], aim3, i_stop=M[ti]["i_stop"])
            ops.append(op)
            return op
    t0 = time.time()
    try:
        r, _ = rollout_insert(E._sim("manual52", None), seed, env, aim_xy=(e * np.cos(aim_dir), e * np.sin(aim_dir)),
                              funnel=filter_kw(c["filter"]), servo_comp=c.get("comp"), operator=make, op_kw=op_kw)
    except Exception as ex:
        r = dict(ok=False, success=False, seed=int(seed), reason=f"exception: {type(ex).__name__}: {ex}")
    r["wall"], r["traj"] = time.time() - t0, int(ti)
    if ops:
        r["op"] = ops[0].info
    return ci, r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--traj", default=None)
    ap.add_argument("--synthetic", action="store_true", help="사람 궤적 대신 합성 조작자 (곧게 내려감) — 회귀 확인용, seed 당 1 회")
    ap.add_argument("--out", required=True)
    ap.add_argument("--n", type=int, default=30)
    ap.add_argument("--per_seed", type=int, default=2)
    ap.add_argument("--e", default="0,2,4,6")
    ap.add_argument("--filters", default="none,ours,bloom_funnel_g20,bloom_plane_g20")
    ap.add_argument("--workers", type=int, default=20)
    ap.add_argument("--comps", default="none,wrist", help="none,wrist 중 고름")
    a = ap.parse_args()
    if a.synthetic:
        traj_path, N, a.per_seed = None, 1, 1
    else:
        traj_path = os.path.abspath(a.traj)
        N = len(_trajs(traj_path)[0])
    step = max(N // a.per_seed, 1)
    C = []
    for comp in [{"none": None, "wrist": E.COMP_WRIST_P}[x] for x in a.comps.split(",")]:
        for e in [float(x) for x in a.e.split(",")]:
            for f in a.filters.split(","):
                C.append(dict(filter=f, e_mm=e, **({} if comp is None else {"comp": comp})))
    tasks = [(ci, c, E.VAL0 + i, (i + j * step) % N, traj_path) for ci, c in enumerate(C) for i in range(a.n) for j in range(a.per_seed)]
    print(f"조건 {len(C)} × 에피소드 {a.n * a.per_seed} = {len(tasks)} (궤적 {N} 개)", flush=True)
    res = {ci: [] for ci in range(len(C))}
    t0 = time.time()
    with mp.get_context("spawn").Pool(a.workers, initializer=E._init_worker) as pool:
        for ci, r in pool.imap_unordered(run_one, tasks, chunksize=1):
            res[ci].append(r)
    out = []
    for ci, c in enumerate(C):
        R = res[ci]
        S = [r for r in R if r.get("ok")]
        med = lambda k: float(np.median([r[k] for r in S if r.get(k) is not None])) if any(r.get(k) is not None for r in S) else None
        row = dict(c, n=len(R), started=len(S), success=int(sum(r["success"] for r in R)), damaged=int(sum(bool(r.get("damaged")) for r in S)),
                   t_engage_med=med("t_engage"), tip_lat_at_mouth_med=med("tip_lat_mm_at_mouth"), f_contact_max_med=med("f_contact_max"),
                   fail_reasons=sorted({str(r.get("reason")) for r in R if not r.get("ok")}),
                   by_seed_traj=[[r["seed"], r["traj"], bool(r["success"])] for r in sorted(R, key=lambda r: (r["seed"], r["traj"]))])
        F = [r["funnel"] for r in S if "funnel" in r]
        if F:
            row["exit_funnel_ep"] = int(sum(f["exit_funnel"] > 0 for f in F))
        row["timeout_like"] = int(sum(1 for r in S if not r["success"] and not r.get("engaged") and r.get("tip_h_mm_end", -1) > 2.0))   # 끝까지 입구 위에 있음
        row["lat_at_mouth_med"] = med("tip_lat_mm_at_mouth")
        out.append(row)
        print(f"comp {'wrist' if 'comp' in c else 'none':5s} e {c['e_mm']:.0f} {c['filter']:17s}: {row['success']:3d}/{row['n']} "
              f"접촉력 중앙 {row['f_contact_max_med']} 맞물림 {row['t_engage_med']}", flush=True)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    with open(a.out, "w", encoding="utf-8") as f:
        json.dump(dict(set="synthetic" if traj_path is None else "human", traj=None if traj_path is None else os.path.relpath(traj_path, ROOT), n_traj=N, seeds=[E.VAL0, E.VAL0 + a.n - 1], per_seed=a.per_seed,
                       geom="manual52", note="실제 사람 궤적 재생 (열린 고리). 조준 오차 = 사람이 멈춘 점의 옆 오차로 정해 넣음. val seed 만.",
                       rows=out, sec=round(time.time() - t0)), f, ensure_ascii=False, indent=1)
    print("saved", a.out, round(time.time() - t0), "s")


if __name__ == "__main__":
    main()
