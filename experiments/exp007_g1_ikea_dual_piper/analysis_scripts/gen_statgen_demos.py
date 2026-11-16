"""G1 조이기 통계(StatTwist) → piper_teleop(원본 ArmTeleop) → MuJoCo 양팔 Piper 시연 생성 (병렬).

환경 무작위 (seed 로 결정): 상판 위치 ±15 mm, 집기 높이 G ±15 mm, 툴 회전 기준 ±8°, 다리 초기 회전 임의.
통과 기준 (생성 전에 고정, 2026-11-10): 완전 체결(tight) · 손상 없음 · 다리 기울기 < 10° · 상판 이동 < 10 mm.
seed 구간: train 800000–, val 810000–, test 820000– (정책 평가는 env_params(seed) 로 같은 초기조건을 재현).
출력: datasets_public/derived/statgen_twist_v1/ (공개 데이터 통계에서 파생된 시뮬 데이터 — 사용자 데이터와 분리).
"""
import argparse
import json
import multiprocessing as mp
import os
import sys
import time

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
sys.path.insert(0, ROOT)

KEEP = dict(require_tight=True, max_tilt_deg=10.0, max_top_moved_mm=10.0)
SPLITS = dict(train=800000, val=810000, test=820000)


def env_params(seed):
    from casil.teleop_sim.replay import G_SIM
    rng = np.random.default_rng(seed)
    return dict(top_jitter=rng.uniform(-0.015, 0.015, 2), g_sim=G_SIM + rng.uniform(-0.015, 0.015),
                bias_extra_deg=rng.uniform(-8, 8), leg_yaw=rng.uniform(-np.pi, np.pi))


def keep(s):
    return bool(s.get("ok") and s["tight"] and not s["damaged"] and s["leg_tilt_deg"] < KEEP["max_tilt_deg"]
                and s["top_moved_mm"] < KEEP["max_top_moved_mm"])


def worker(args):
    seeds, out, wid, cycles = args
    from casil.teleop_sim.replay import StatTwist, replay_twist
    from casil.teleop_sim.scene import DualPiperSim
    sim = DualPiperSim()
    path = os.path.join(out, f"summary_w{wid:02d}.jsonl")
    done = {json.loads(l)["seed"] for l in open(path, encoding="utf-8")} if os.path.exists(path) else set()
    with open(path, "a", encoding="utf-8") as f:
        for sd in seeds:
            if sd in done:
                continue
            t0 = time.time()
            try:
                s, rec = replay_twist(None, None, sim, rt=StatTwist(sd, cycles=cycles), record=True, stop_when_tight=True, seed=sd, **env_params(sd))
            except Exception as e:
                s, rec = dict(ok=False, reason=f"{type(e).__name__}: {e}"), None
            s.update(seed=sd, wall=round(time.time() - t0, 1), keep=keep(s))
            if s["keep"] and rec is not None:
                np.savez_compressed(os.path.join(out, "rec", f"s{sd}.npz"), **rec)
            f.write(json.dumps(s, ensure_ascii=False, default=float) + "\n"); f.flush()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(os.path.dirname(ROOT), "datasets_public", "derived", "statgen_twist_v2"))
    ap.add_argument("--split", default="train")
    ap.add_argument("--n", type=int, default=300)
    ap.add_argument("--workers", type=int, default=14)
    ap.add_argument("--cycles", type=int, default=45)
    a = ap.parse_args()
    os.makedirs(os.path.join(a.out, "rec"), exist_ok=True)
    seeds = list(range(SPLITS[a.split], SPLITS[a.split] + a.n))
    json.dump(dict(keep=KEEP, splits=SPLITS, cycles=a.cycles, stats="results/exp007/g1_twist_stats_v1.json",
                   source="BitRobot/G1_WBT_Dex1_Building-Children-Table rev 4b5961c (CC-BY-4.0) — 조이기 사이클 분포만 사용"),
              open(os.path.join(a.out, f"config_{a.split}.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    with mp.Pool(a.workers) as pool:
        pool.map(worker, [(seeds[w::a.workers], a.out, w, a.cycles) for w in range(a.workers)])
    rows = [json.loads(l) for w in range(a.workers) for p in [os.path.join(a.out, f"summary_w{w:02d}.jsonl")] if os.path.exists(p) for l in open(p, encoding="utf-8")]
    rows = [r for r in rows if SPLITS[a.split] <= r["seed"] < SPLITS[a.split] + a.n]
    print(f"{a.split}: {len(rows)} episodes, keep {sum(r['keep'] for r in rows)}, tight {sum(bool(r.get('tight')) for r in rows)}")
