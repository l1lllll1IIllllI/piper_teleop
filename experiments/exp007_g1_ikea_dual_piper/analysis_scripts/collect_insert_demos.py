"""B축 시범 ①: 보조 조건별 다리 꽂기 데모 수집 (exp007, 2026-11-17). 시뮬 전용.

조작자 = 실제 사람 손 궤적 (우리 teleop 31 + IKEA-ASM 475) 을 seed 마다 무작위로 하나 골라 재생 (ReplayOperator, 열린 고리).
조준 오차 e ∈ {0, 2, 4, 6} mm 무작위 (방향은 insert_env 의 seed 별 무작위). 손목 서보 보정 (COMP_WRIST_P) 은 모든 조건에 켬.
조건 (수집 때 보조): none / cmd_cbf (Bloom 명령 기준, γ20) / ours (Bloom 깔때기 실측 상태 + 구멍 근처 속도 제한 15 mm/s).
seed: train 800000–, 같은 seed 는 세 조건에서 같은 궤적·조준 → 짝 비교.

기록 (30 Hz, 에피소드마다): 관측 o_t (13) = 실측 관절 q (6) · 다리 끝 − 구멍 (3, m) · TCP − 구멍 (3, m) · 다리 기울기 (1, rad)
                         ⚠️ 다리 끝·구멍 위치는 시뮬 참값 (실기에서는 손목 카메라 등 인식 필요).
     행동 a_t (6) = 그 프레임의 오른팔 명령 관절 (필터를 거친 q_cmd) − 실측 관절 q. 성공이면 맞물린 뒤 1 s 까지만 남김.
--disturb s (2026-11-18): 공개 G1 IKEA 데이터에서 잰 '명령 vs 실제' 손끝 어긋남 기록을 배율 s 로 오른팔 서보 목표에 재생 (track_disturb.G1TrackDisturb).
출력: <out>/<cond>/s<seed>.npz (obs, act, success, ...) + <out>/<cond>/summary.jsonl

    ~/casil_env/bin/python collect_insert_demos.py --conds none,cmd_cbf,ours --seed0 800000 --n 300 --out ~/casil/datasets/derived/insert_demos_v1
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

CONDS = {"none": "none", "cmd_cbf": "bloom_funnel_g20", "ours": "bloom_funnel_g20_meas+gov15",
         "ours2": "bloom_funnel_g20_meas_slack+gov15",      # ours2 (2026-11-18): 풀 수 없을 때 멈춤 대신 어김 최소 걸음
         "cmd_cbf_cam": "bloom_funnel_g20", "ours2_cam": "bloom_funnel_g20_meas_slack+gov15",   # '_cam' = 손목 카메라 (E.CAM) 로 깔때기 중심 보정
         "attract_cam": "attract+gov15",
         "copilot_gap0": "none", "copilot_gap1": "none"}   # 잔차 RL 보조 (Sha 2026 식) — runs/exp007_copilot_<gap0|gap1>/best.pt, 깔때기 없음 (2026-11-18)
_COP = {}


def copilot_policy(cond):
    if cond not in _COP:
        from casil.teleop_sim.residual_copilot import load_copilot
        _COP[cond] = load_copilot(os.path.join(ROOT, "runs", f"exp007_copilot_{cond.split('_', 1)[1]}", "best.pt"), threads=1)
    return _COP[cond]      # 카메라 끌어당김 고정구 (Mühlbauer 2024 식) + 구멍 앞 감속 — 벽 없음 (2026-11-18)
POOL = [os.path.join(ROOT, "results/exp007/human_reaches_teleop_v1.npz"), os.path.join(ROOT, "results/exp007/human_reaches_ikea_asm_v1.npz")]
OBS_DIM, ACT_DIM = 13, 6


def pool():
    out = []
    for p in POOL:
        T, M = EH._trajs(p)
        out += [(os.path.basename(p), i, T[i], M[i]["i_stop"]) for i in range(len(T))]
    return out


def funnel_kw(cond):
    name = CONDS[cond]
    if name.startswith("attract"):
        kw = dict(active=False, **E.FUNNEL, attract=dict())
        if "+gov" in name:
            kw["gov"] = dict(v_near_mm_s=float(name.partition("+gov")[2]))
        return kw
    return EH.filter_kw(name)


def episode_arrays(R, success):
    hole = R["hole"]
    q = R["qR"]
    obs = np.concatenate([q, R["tip"], R["tcp"] - hole, np.radians(R["tilt"])[:, None]], 1).astype(np.float32)
    act = (R["cmdR"] - q).astype(np.float32)
    act_raw = (R["tgtR"] - q).astype(np.float32) if "tgtR" in R else None     # 필터 앞 사람 원 명령 라벨 (2026-11-18)
    if success:
        eng = np.flatnonzero(R["engaged"])
        if len(eng):
            obs, act = obs[:eng[0] + 31], act[:eng[0] + 31]
            act_raw = None if act_raw is None else act_raw[:eng[0] + 31]
    return obs, act, act_raw


def run_one(task):
    cond, seed, out_dir, dscale, drot = task
    from casil.teleop_sim.human_operator import ReplayOperator
    from casil.teleop_sim.insert_task import rollout_insert
    P = pool()
    rng = np.random.default_rng(seed + 7_000_000)
    src, ti, traj, i_stop = P[int(rng.integers(len(P)))]
    e = float(rng.choice([0.0, 2.0, 4.0, 6.0])) / 1000.0
    env, aim_dir, _ = E.insert_env(seed, 0.155, "manual52")
    sim = E._sim("manual52", None)
    base_f = lambda s, aim3: ReplayOperator(traj, aim3, i_stop=i_stop)
    if cond.startswith("copilot"):
        from casil.teleop_sim.residual_copilot import copilot_factory
        op_f = copilot_factory(sim, copilot_policy(cond), base_f)
    else:
        op_f = base_f
    t0 = time.time()
    try:
        r, R = rollout_insert(sim, seed, env, aim_xy=(e * np.cos(aim_dir), e * np.sin(aim_dir)),
                              funnel=funnel_kw(cond), servo_comp=E.COMP_WRIST_P, record=True,
                              camera=dict(E.CAM) if cond.endswith("_cam") else None,
                              operator=op_f,
                              disturb=dict(scale=dscale, rot=drot) if dscale > 0 else None)
    except Exception as ex:
        r, R = dict(ok=False, success=False, reason=f"exception: {type(ex).__name__}: {ex}"), None
    info = dict(cond=cond, seed=int(seed), src=src, traj=int(ti), e_mm=1000 * e, success=bool(r.get("success")), ok=bool(r.get("ok")),
                reason=r.get("reason"), tip_lat_mm_at_mouth=r.get("tip_lat_mm_at_mouth"), f_contact_max=r.get("f_contact_max"),
                tilt_deg=r.get("tilt_deg"), t_engage=r.get("t_engage"), wall=round(time.time() - t0, 1),
                disturb_scale=dscale, disturb_rot=drot, slip_mm=r.get("slip_mm"), tcp_gap_mm_med=r.get("tcp_gap_mm_med"), tcp_gap_mm_p90=r.get("tcp_gap_mm_p90"))
    if R is not None and r.get("ok"):
        obs, act, act_raw = episode_arrays(R, info["success"])
        info["n"] = len(obs)
        # 데모 품질 보조 지표: 행동 거칠기 (명령 관절 2차 차분 rms, deg/frame²)
        cmd = act + obs[:, :6]
        info["cmd_jerk_deg"] = float(np.degrees(np.sqrt(np.mean(np.diff(cmd, 2, axis=0) ** 2)))) if len(cmd) > 2 else None
        extra = {} if act_raw is None else dict(act_raw=act_raw)
        np.savez_compressed(os.path.join(out_dir, cond, f"s{seed}.npz"), obs=obs, act=act, success=info["success"], **extra)
    return info


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--conds", default="none,cmd_cbf,ours")
    ap.add_argument("--seed0", type=int, default=800000)
    ap.add_argument("--n", type=int, default=300)
    ap.add_argument("--workers", type=int, default=18)
    ap.add_argument("--out", required=True)
    ap.add_argument("--disturb", type=float, default=0.0, help="G1 에서 잰 명령–실제 어긋남 재생 배율 (0 = 끔, track_disturb)")
    ap.add_argument("--rot", type=int, default=1, help="어긋남 재생에 손 방향(회전) 성분을 넣을지 (1/0)")
    a = ap.parse_args()
    conds = a.conds.split(",")
    for c in conds:
        os.makedirs(os.path.join(a.out, c), exist_ok=True)
    tasks = [(c, a.seed0 + i, a.out, a.disturb, bool(a.rot)) for i in range(a.n) for c in conds]
    print(f"조건 {conds} × seed {a.n} = {len(tasks)}", flush=True)
    t0 = time.time()
    files = {c: open(os.path.join(a.out, c, "summary.jsonl"), "a", encoding="utf-8") for c in conds}
    done = {c: [0, 0] for c in conds}
    with mp.get_context("spawn").Pool(a.workers, initializer=E._init_worker) as pool_:
        for info in pool_.imap_unordered(run_one, tasks, chunksize=1):
            files[info["cond"]].write(json.dumps(info, ensure_ascii=False) + "\n"); files[info["cond"]].flush()
            done[info["cond"]][0] += 1; done[info["cond"]][1] += int(info["success"])
    for f in files.values():
        f.close()
    print(json.dumps({c: f"{s}/{n}" for c, (n, s) in done.items()}), round(time.time() - t0), "s")


if __name__ == "__main__":
    main()
