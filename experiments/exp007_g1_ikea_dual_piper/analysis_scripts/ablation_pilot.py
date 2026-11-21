"""보조 방식 비교 · 우리 방법 어블레이션 · 강건성 시범 (exp007, 2026-11-18). 시뮬 전용, 학습 없음 — 데모 수집 단계의 성공률만.

조작자 = collect_insert_demos 와 같은 사람 손 궤적 재생 (seed 마다 무작위 궤적 · 조준 오차 0–6 mm) 또는 합성 조작자 (operator='synth_*').
seed 기본 830000– (학습 800000– · 검증 810000– · 시험 820000– 과 겹치지 않는 별도 구간).
조건은 아래 COND 표 (이름 → 필터 · 카메라 · 장면). 묶음 (SETS) 단위로 돌린다.

    CASIL_PIPER_TELEOP=~/piper_teleop MUJOCO_GL=egl ~/casil_env/bin/python ablation_pilot.py --sets baselines,ablation,robust --n 60 \
        --out ~/casil/results/exp007/ablation_pilot_v1.jsonl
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

import collect_insert_demos as C  # noqa: E402
import eval_insert_funnel as E  # noqa: E402

BLOOM = dict(active=True, **dict(E.FUNNEL, kind="bloom", mode="funnel", gamma_c=20.0))


def fk(state="cmd", infeasible="hold", gov=None, **over):
    kw = dict(BLOOM, state=state, infeasible=infeasible, **over)
    if gov is not None:
        kw["gov"] = dict(v_near_mm_s=float(gov))
    return kw


CAM = dict(E.CAM)
OURS = dict(funnel=fk("meas", "slack", 15), camera=CAM)          # 우리 전체: 실측 상태 + 어김 최소 + 구멍 앞 15 mm/s + 손목 카메라
COND = {
    # ---- 보조 방식 비교
    "none": dict(funnel=dict(active=False, **E.FUNNEL)),
    "speed_only": dict(funnel=dict(active=False, **E.FUNNEL, gov=dict(v_near_mm_s=15.0))),     # 깔때기 없이 구멍 앞 감속만 ("그냥 느리게")
    "cmd_cbf": dict(funnel=fk("cmd")),                                                         # Bloom 2026 (명령 관절)
    "cmd_cbf_cam": dict(funnel=fk("cmd"), camera=CAM),
    "meas_cbf": dict(funnel=fk("meas")),                                                       # Bloom 원문 해석 (실측 관절), 감속·카메라 없음
    "cmd_tip_v1": dict(funnel=dict(active=True, **dict(E.FUNNEL, qp="exact"))),                # 우리 v1 (명령 끝 깔때기)
    "const_margin": dict(funnel=fk("cmd", eps_mm=0.8)),                                        # 속도 무관 고정 여유 (깔때기를 0.8 mm 줄임, 입구 반경 1 mm)
    "ours": OURS,
    "cam_attract": dict(funnel=dict(active=False, **E.FUNNEL, attract=dict()), camera=CAM),                                  # Mühlbauer 2024 식 끌어당김 (벽 없음)
    "cam_attract_gov": dict(funnel=dict(active=False, **E.FUNNEL, attract=dict(), gov=dict(v_near_mm_s=15.0)), camera=CAM),  # + 구멍 앞 감속
    # ---- 우리 어블레이션 (하나씩 빼거나 바꿈)
    "abl_no_cam": dict(funnel=fk("meas", "slack", 15)),
    "abl_no_gov": dict(funnel=fk("meas", "slack"), camera=CAM),
    "abl_hold": dict(funnel=fk("meas", "hold", 15), camera=CAM),
    "abl_cmd_state": dict(funnel=fk("cmd", "slack", 15), camera=CAM),
    "abl_gov5": dict(funnel=fk("meas", "slack", 5), camera=CAM),
    "abl_gov30": dict(funnel=fk("meas", "slack", 30), camera=CAM),
    "abl_gamma5": dict(funnel=fk("meas", "slack", 15, gamma_c=5.0), camera=CAM),
    "abl_gamma50": dict(funnel=fk("meas", "slack", 15, gamma_c=50.0), camera=CAM),
    "abl_tilt10": dict(funnel=fk("meas", "slack", 15, tilt_deg=10.0), camera=CAM),
    "abl_cam_noise2": dict(funnel=fk("meas", "slack", 15), camera=dict(CAM, sigma_mm=2.0)),
    "abl_cam_delay5": dict(funnel=fk("meas", "slack", 15), camera=dict(CAM, delay=5)),
    "abl_cam_ideal": dict(funnel=fk("meas", "slack", 15), camera=dict(CAM, sigma_mm=0.0, delay=0, occl_mm=-100.0)),
    "abl_cam_occl15": dict(funnel=fk("meas", "slack", 15), camera=dict(CAM, occl_mm=15.0)),
    "abl_cam_one": dict(funnel=fk("meas", "slack", 15), camera=dict(CAM, axes="tangential")),
}
MAIN3 = ["none", "cmd_cbf_cam", "ours"]
SETS = {
    # (조건들, 어긋남 [(배율, 회전)], 장면, 조작자)
    "attract": (["cam_attract", "cam_attract_gov"], [(0.0, False), (1.0, False)], ["manual52"], ["replay"]),
    "baselines": ([k for k in COND if not k.startswith("abl_") and not k.startswith("cam_attract")], [(0.0, False), (1.0, False)], ["manual52"], ["replay"]),
    "ablation": ([k for k in COND if k.startswith("abl_")], [(0.0, False), (1.0, False)], ["manual52"], ["replay"]),
    "robust_geom": (MAIN3, [(0.0, False), (1.0, False)], ["manual52_tight", "manual52_loose"], ["replay"]),
    "robust_scale": (MAIN3 + ["cmd_cbf", "meas_cbf"], [(0.25, False), (0.5, False), (0.5, True), (1.0, True)], ["manual52"], ["replay"]),
    "robust_op": (MAIN3, [(0.0, False), (1.0, False)], ["manual52"], ["synth_slow", "synth_fast", "replay_noisy"]),
}
OPS = {"synth_slow": dict(v_max=0.010, approach=4.0), "synth_fast": dict(v_max=0.060, approach=0.0)}


def run_one(task):
    cond, seed, scale, rot, geom, opn = task
    from casil.teleop_sim.human_operator import ReplayOperator
    from casil.teleop_sim.insert_task import rollout_insert
    spec = COND[cond]
    P = C.pool()
    rng = np.random.default_rng(seed + 7_000_000)
    src, ti, traj, i_stop = P[int(rng.integers(len(P)))]
    e = float(rng.choice([0.0, 2.0, 4.0, 6.0])) / 1000.0
    env, aim_dir, _ = E.insert_env(seed, 0.155, geom)
    op_kw, operator = None, None
    if opn == "replay":
        operator = lambda s, aim3: ReplayOperator(traj, aim3, i_stop=i_stop)
    elif opn == "replay_noisy":            # 사람 궤적 + 손 추적 떨림 (2 Hz 대역 3 mm) — Reddy 식 'noisy pilot' 의 연속판
        rs = np.random.default_rng(seed + 5_000_000)
        n = len(traj)
        k = max(1, int(30 / 2))
        sm = np.stack([np.convolve(rs.standard_normal(n + 2 * k), np.ones(k) / k, "same")[k:-k] for _ in range(3)], 1)
        sm = 0.003 * sm / (sm.std(0, keepdims=True) + 1e-9)
        trajn = traj + sm
        operator = lambda s, aim3: ReplayOperator(trajn, aim3, i_stop=i_stop)
    else:
        op_kw = OPS[opn]
    t0 = time.time()
    try:
        r, _ = rollout_insert(E._sim(geom, None), seed, env, aim_xy=(e * np.cos(aim_dir), e * np.sin(aim_dir)),
                              funnel=dict(spec["funnel"]), camera=dict(spec["camera"]) if spec.get("camera") else None,
                              servo_comp=E.COMP_WRIST_P, op_kw=op_kw, operator=operator,
                              disturb=dict(scale=scale, rot=rot) if scale > 0 else None)
    except Exception as ex:
        r = dict(ok=False, success=False, reason=f"exception: {type(ex).__name__}: {ex}")
    f = r.get("funnel") or {}
    return dict(cond=cond, seed=int(seed), scale=scale, rot=rot, geom=geom, op=opn, success=bool(r.get("success")), ok=bool(r.get("ok")),
                reason=r.get("reason"), t_engage=r.get("t_engage"), f_contact_max=r.get("f_contact_max"), tilt_deg=r.get("tilt_deg"),
                lat_mouth=r.get("tip_lat_mm_at_mouth"), slip_mm=r.get("slip_mm"), tcp_gap_mm_med=r.get("tcp_gap_mm_med"),
                infeasible=f.get("infeasible"), governed=(f.get("governor") or {}).get("governed"), wall=round(time.time() - t0, 1))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sets", default="baselines,ablation,robust_geom,robust_scale,robust_op")
    ap.add_argument("--n", type=int, default=60)
    ap.add_argument("--seed0", type=int, default=830000)
    ap.add_argument("--workers", type=int, default=18)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    done = set()
    if os.path.exists(a.out):                       # 이어 돌리기: 이미 있는 (조건, seed, 배율, 회전, 장면, 조작자) 는 건너뜀
        for l in open(a.out):
            r = json.loads(l); done.add((r["cond"], r["seed"], r["scale"], r["rot"], r["geom"], r["op"]))
    tasks = []
    for sname in a.sets.split(","):
        conds, dist, geoms, ops = SETS[sname]
        for c in conds:
            for s, ro in dist:
                for g in geoms:
                    for o in ops:
                        for i in range(a.n):
                            t = (c, a.seed0 + i, s, ro, g, o)
                            if t not in done:
                                tasks.append(t)
    tasks = list(dict.fromkeys(tasks))
    print(f"시도 {len(tasks)} (이미 {len(done)})", flush=True)
    t0 = time.time()
    with open(a.out, "a", encoding="utf-8") as fo, mp.get_context("spawn").Pool(a.workers, initializer=E._init_worker) as pool:
        for k, r in enumerate(pool.imap_unordered(run_one, tasks, chunksize=1)):
            fo.write(json.dumps(r, ensure_ascii=False) + "\n"); fo.flush()
            if (k + 1) % 200 == 0:
                print(f"{k + 1}/{len(tasks)}  {round(time.time() - t0)} s", flush=True)
    print("끝", round(time.time() - t0), "s")


if __name__ == "__main__":
    main()
