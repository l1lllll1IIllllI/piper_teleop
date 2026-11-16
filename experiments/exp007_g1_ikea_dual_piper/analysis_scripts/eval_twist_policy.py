"""조이기 정책 시뮬 평가: 시뮬 시간(병렬) 또는 벽시계 실시간(순차, 다른 부하 없이). 결과 JSONL + 요약.

규약: 설정 선택은 val seed(810000–) 로만, test seed(820000–) 는 설정마다 1 회. 초기조건 = gen_statgen_demos.env_params(seed).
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


def wilson(k, n, z=1.96):
    if n == 0:
        return (0.0, 0.0)
    p = k / n; d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d; h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (float(c - h), float(c + h))


def worker(args):
    seeds, ckpt, mode, ddim, device, max_sec, threads, ex_kw, sim_kw = args
    import torch
    torch.set_num_threads(threads)
    from gen_statgen_demos import env_params
    from casil.teleop_sim.scene import DualPiperSim, SimSpec
    from casil.teleop_sim.twist_policy import Policy, rollout_hand, rollout_realtime, rollout_simtime
    pol = Policy(ckpt, device=device, ddim_steps=ddim)
    sim = DualPiperSim(SimSpec(**sim_kw)) if sim_kw else DualPiperSim()
    out = []
    hand = pol.cfg.get("action") == "hand"
    for sd in seeds:
        t0 = time.time()
        if hand:
            r = rollout_hand(pol, sim, sd, env_params(sd), max_sec=max_sec, realtime=(mode == "realtime"), executor_kw=ex_kw)
        else:
            f = rollout_realtime if mode == "realtime" else rollout_simtime
            r = f(pol, sim, sd, env_params(sd), max_sec=max_sec)
        r.update(seed=sd, wall=round(time.time() - t0, 1))
        out.append(r)
        print(json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items()}, ensure_ascii=False), flush=True)
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", required=True)
    ap.add_argument("--split", choices=["val", "test"], required=True)
    ap.add_argument("--n", type=int, default=30)
    ap.add_argument("--mode", choices=["simtime", "realtime"], default="simtime")
    ap.add_argument("--ddim", type=int, default=None)
    ap.add_argument("--device", default="cpu")
    ap.add_argument("--workers", type=int, default=10)
    ap.add_argument("--max_sec", type=float, default=150.0)
    ap.add_argument("--out", required=True)
    ap.add_argument("--abs_height", action="store_true", help="HandExecutor 선택 수정: 연 동안 목표 높이를 시작 높이 기준 절대로 (손 수준 정책만)")
    ap.add_argument("--recover", action="store_true", help="HandExecutor 선택 수정: teleop 추종 해제 뒤 다시 engage (손 수준 정책만)")
    ap.add_argument("--cbf", choices=["off", "monitor", "on"], default="off",
                    help="오른팔 관절 명령 CBF 필터 (cbf_filter.py): monitor = 고치지 않고 장벽 통계만, on = 필터 적용 (손 수준 정책·시뮬 시간만)")
    ap.add_argument("--cbf_r_mm", type=float, default=3.0)
    ap.add_argument("--cbf_z_mm", type=float, default=3.0)
    ap.add_argument("--cbf_e_deg", type=float, default=12.0)
    ap.add_argument("--cbf_gamma", type=float, default=0.2)
    ap.add_argument("--cbf_m_mm", type=float, default=None, help="작업공간 추종 장벽 (명령이 실제 팔보다 이만큼 넘게 앞서가지 않게). 기본 없음")
    ap.add_argument("--cbf_when", choices=["always", "open", "closed"], default="always", help="필터를 거는 구간 (손을 놓은 동안만 / 쥔 동안만)")
    ap.add_argument("--gripper_kp", type=float, default=None, help="시뮬 그리퍼 위치 이득 N/m (기본 = SimSpec 기본값). 규약과 다른 값은 진단용")
    ap.add_argument("--gripper_force", type=float, default=None, help="시뮬 그리퍼 구동기 힘 상한 N — 손가락 한쪽 수직력(사양의 조임력)은 이 값의 절반")
    a = ap.parse_args()
    sim_kw = {k: v for k, v in dict(gripper_kp=a.gripper_kp, gripper_force=a.gripper_force).items() if v is not None}
    ex_kw = dict(abs_height=a.abs_height, recover=a.recover)
    if a.cbf != "off":
        ex_kw["cbf"] = dict(active=(a.cbf == "on"), r_mm=a.cbf_r_mm, z_mm=a.cbf_z_mm, e_deg=a.cbf_e_deg, gamma=a.cbf_gamma, m_mm=a.cbf_m_mm, when=a.cbf_when)
    base = dict(val=810000, test=820000)[a.split]
    seeds = list(range(base, base + a.n))
    if a.mode == "realtime":
        rows = worker((seeds, a.ckpt, a.mode, a.ddim, a.device, a.max_sec, 4, ex_kw, sim_kw))
    else:
        with mp.Pool(a.workers) as pool:
            rows = sum(pool.map(worker, [(seeds[w::a.workers], a.ckpt, a.mode, a.ddim, a.device, a.max_sec, 1, ex_kw, sim_kw) for w in range(a.workers)]), [])
    k = sum(r.get("success", False) for r in rows)
    summ = dict(ckpt=a.ckpt, split=a.split, mode=a.mode, ddim=a.ddim, device=a.device, executor=ex_kw, sim_overrides=sim_kw, n=len(rows), success=k, rate=k / max(len(rows), 1),
                wilson95=wilson(k, len(rows)), tight=sum(r.get("tight", False) for r in rows), damaged=sum(r.get("damaged", False) for r in rows),
                t_tight_med=float(np.median([r["t_tight"] for r in rows if r.get("t_tight") is not None])) if any(r.get("t_tight") for r in rows) else None)
    for key in ("infer_ms_med", "infer_ms_p95", "loop_late_ms_p95", "loop_hz", "loop_period_ms_p95", "frames_skipped", "physics_lag_ms_p95",
                "action_age_frames_med", "action_age_frames_p95", "arm_cmd_gap_ms_max"):
        v = [r[key] for r in rows if r.get(key) is not None]
        if v:
            summ[key + "_median_over_eps"] = float(np.median(v))
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    with open(a.out, "w", encoding="utf-8") as f:
        json.dump(dict(summary=summ, episodes=rows), f, ensure_ascii=False, indent=1, default=float)
    print(json.dumps(summ, ensure_ascii=False, indent=1))
