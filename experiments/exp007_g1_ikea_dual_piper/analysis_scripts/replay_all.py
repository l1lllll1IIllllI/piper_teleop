"""공개 G1 데이터의 조이기 블록 전체를 MuJoCo 양팔 Piper 로 재생 (병렬) → 블록별 요약 JSONL + 기준 통과 재생 기록(npz).

통과 기준 (재생 결과를 보기 전에 고정, 2026-11-10):
  ok · 손상 없음 · 끝에 나사 맞물림 유지 · 다리 기울기 < 10° · 상판 이동 < 10 mm · 다리 회전 ≥ 데이터 손 회전의 50 %
출력은 공개 데이터 파생물 → datasets_public/derived/replay_twist_v1/ (사용자 데이터와 섞지 않음).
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

KEEP = dict(max_tilt_deg=10.0, max_top_moved_mm=10.0, min_turn_ratio=0.5)


def keep(s):
    return bool(s.get("ok") and not s["damaged"] and s["engaged"] and s["leg_tilt_deg"] < KEEP["max_tilt_deg"]
                and s["top_moved_mm"] < KEEP["max_top_moved_mm"] and (s.get("turn_ratio") or 0) >= KEEP["min_turn_ratio"])


def worker(args):
    idxs, out_dir, wid = args
    from casil.teleop_sim.g1_data import G1Blocks, G1FK, closed_runs
    from casil.teleop_sim.replay import replay_twist
    from casil.teleop_sim.scene import DualPiperSim
    D, fk, sim = G1Blocks(), G1FK(), DualPiperSim()
    path = os.path.join(out_dir, f"summary_w{wid:02d}.jsonl")
    done = set()
    if os.path.exists(path):
        done = {json.loads(l)["i"] for l in open(path, encoding="utf-8")}
    with open(path, "a", encoding="utf-8") as f:
        for i in idxs:
            if i in done:
                continue
            b = D.get(i)
            t0 = time.time()
            if len(closed_runs(b, "R", 12, 1)) < 2:
                s = dict(ok=False, reason="twist grasps < 2", episode=b["episode"], block=b["block"])
                rec = None
            else:
                try:
                    s, rec = replay_twist(b, fk, sim, record=True, seed=i)
                except Exception as e:      # 기록하고 계속
                    s, rec = dict(ok=False, reason=f"exception {type(e).__name__}: {e}", episode=b["episode"], block=b["block"]), None
            s["i"], s["wall"] = i, round(time.time() - t0, 1)
            s["keep"] = keep(s)
            if s["keep"] and rec is not None:
                np.savez_compressed(os.path.join(out_dir, "rec", f"b{i:05d}.npz"), **rec)
            f.write(json.dumps(s, ensure_ascii=False) + "\n"); f.flush()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(os.path.dirname(ROOT), "datasets_public", "derived", "replay_twist_v1"))
    ap.add_argument("--workers", type=int, default=14)
    ap.add_argument("--limit", type=int, default=0)
    a = ap.parse_args()
    from casil.teleop_sim.g1_data import G1Blocks
    n = len(G1Blocks())
    idx = list(range(n if not a.limit else min(a.limit, n)))
    os.makedirs(os.path.join(a.out, "rec"), exist_ok=True)
    json.dump(dict(keep_criteria=KEEP, n_blocks=len(idx), started=time.strftime("%Y-%m-%d %H:%M:%S"),
                   source="BitRobot/G1_WBT_Dex1_Building-Children-Table rev 4b5961c (CC-BY-4.0)"),
              open(os.path.join(a.out, "run_config.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    chunks = [(idx[w::a.workers], a.out, w) for w in range(a.workers)]
    with mp.Pool(a.workers) as pool:
        pool.map(worker, chunks)
    rows = []
    for w in range(a.workers):
        p = os.path.join(a.out, f"summary_w{w:02d}.jsonl")
        if os.path.exists(p):
            rows += [json.loads(l) for l in open(p, encoding="utf-8")]
    ok = [r for r in rows if r.get("ok")]
    print(f"blocks {len(rows)}, replayed {len(ok)}, keep {sum(r['keep'] for r in rows)}")
