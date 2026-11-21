"""G1 어긋남 재생 시범 (exp007, 2026-11-18): 배율 × 회전 넣기 × 조건 × seed 40. 인자: 배율들 n 출력 회전(0,1) [조건들]. 결과 json + 표 출력."""
import os, sys, json, multiprocessing as mp
import numpy as np
AS = os.path.expanduser("~/casil/experiments/exp007_g1_ikea_dual_piper/analysis_scripts")
sys.path.insert(0, os.path.expanduser("~/casil")); sys.path.insert(0, AS)
import collect_insert_demos as C
import eval_insert_funnel as E
import eval_insert_human as EH

def one(t):
    cond, seed, scale, rot = t
    from casil.teleop_sim.human_operator import ReplayOperator
    from casil.teleop_sim.insert_task import rollout_insert
    P = C.pool()
    rng = np.random.default_rng(seed + 7_000_000)
    src, ti, traj, i_stop = P[int(rng.integers(len(P)))]
    e = float(rng.choice([0.0, 2.0, 4.0, 6.0])) / 1000.0
    env, aim_dir, _ = E.insert_env(seed, 0.155, "manual52")
    r, _ = rollout_insert(E._sim("manual52", None), seed, env, aim_xy=(e*np.cos(aim_dir), e*np.sin(aim_dir)),
                          funnel=EH.filter_kw(C.CONDS[cond.removesuffix("_cam")]), servo_comp=E.COMP_WRIST_P, record=False,
                          camera=dict(E.CAM) if cond.endswith("_cam") else None,      # '<조건>_cam' = 손목 카메라 (eval_insert_funnel.CAM) 로 깔때기 중심 보정
                          operator=lambda s, aim3: ReplayOperator(traj, aim3, i_stop=i_stop),
                          disturb=None if scale == 0 else dict(scale=scale, rot=rot))
    return dict(cond=cond, seed=seed, scale=scale, success=r.get("success"), gap=r.get("tcp_gap_mm_med"), gap90=r.get("tcp_gap_mm_p90"),
                lat=r.get("tip_lat_mm_at_mouth"), tiltmax=r.get("tilt_deg_max"), reason=r.get("reason"), rot=rot, funnel=r.get("funnel"), tilt_end=r.get("tilt_deg"), slip=r.get("slip_mm"), camera=r.get("camera"))

if __name__ == "__main__":
    scales = [float(x) for x in sys.argv[1].split(",")]
    n = int(sys.argv[2])
    CONDS_RUN = sys.argv[5].split(",") if len(sys.argv) > 5 else ["none", "cmd_cbf", "ours"]
    rots = [bool(int(x)) for x in sys.argv[4].split(",")]
    T = [(c, 800000 + i, s, ro) for ro in rots for s in scales for c in CONDS_RUN for i in range(n)]
    with mp.get_context("spawn").Pool(19, initializer=E._init_worker) as p:
        R = list(p.imap_unordered(one, T))
    json.dump(R, open(sys.argv[3], "w"))
    for ro in rots:
     for s in scales:
        for c in CONDS_RUN:
            S = [r for r in R if r["scale"] == s and r["cond"] == c and r["rot"] == ro]
            g = [r["gap"] for r in S if r["gap"] is not None]
            print(f"rot {int(ro)} scale {s:4.2f} {c:8s} 성공 {sum(bool(r['success']) for r in S):3d}/{len(S)}  TCP 어긋남 중앙 {np.median(g):5.1f} mm  p90 {np.median([r['gap90'] for r in S if r['gap90'] is not None]):5.1f}")
