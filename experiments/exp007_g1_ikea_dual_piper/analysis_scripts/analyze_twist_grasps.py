"""조이기 구간의 '닫힌 채 돌리기' 구간으로 (1) 회전 표기 판별 (2) 다리 축 방향 (3) 가상 집기점(손 좌표 오프셋) 추정.

판별 기준 (데이터만으로): 손이 다리를 쥐고 돌면 (a) 회전이 한 축 둘레 (축 흩어짐 작음) (b) 쥔 점이 고정 (고정점 잔차 작음).
세 표기 후보 중 두 지표가 모두 가장 작은 것을 고른다. 결과 JSON 저장.
"""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..")))
from casil.teleop_sim.g1_data import CONVENTIONS, G1Blocks, closed_runs, fit_fixed_point, hand_pose, rotation_axis  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--n_blocks", type=int, default=400)
ap.add_argument("--out", required=True)
args = ap.parse_args()

D = G1Blocks()
rng = np.random.default_rng(0)
pick = rng.choice(len(D), size=min(args.n_blocks, len(D)), replace=False)
res = {c: dict(spread=[], rms=[], axis=[], ang=[], o=[]) for c in CONVENTIONS}
n_runs = 0
for i in pick:
    b = D.get(int(i))
    for s, e in closed_runs(b, "R", min_len=15):
        n_runs += 1
        for c in CONVENTIONS:
            p, R = hand_pose(b, "R", c)
            a, ang, spread = rotation_axis(R[s:e])
            if a is None or ang < np.deg2rad(15):
                continue
            o, cpt, rms = fit_fixed_point(p[s:e], R[s:e])
            res[c]["spread"].append(spread); res[c]["rms"].append(rms); res[c]["axis"].append(a)
            res[c]["ang"].append(np.degrees(ang)); res[c]["o"].append(o)
summary = {}
for c, r in res.items():
    if not r["rms"]:
        continue
    ax = np.array(r["axis"])
    ax_mean = ax.mean(0) / np.linalg.norm(ax.mean(0))
    summary[c] = dict(n=len(r["rms"]), axis_spread_deg_median=float(np.median(r["spread"])), fixed_point_rms_mm_median=1000 * float(np.median(r["rms"])),
                      axis_mean_root=ax_mean.round(4).tolist(), axis_vs_root_z_deg=float(np.degrees(np.arccos(abs(ax_mean[2])))),
                      rot_per_grasp_deg_median=float(np.median(r["ang"])), rot_per_grasp_deg_p90=float(np.percentile(r["ang"], 90)),
                      grasp_offset_hand_frame_median_m=np.median(np.array(r["o"]), 0).round(4).tolist())
    print(c, json.dumps(summary[c], ensure_ascii=False))
best = min(summary, key=lambda c: (summary[c]["axis_spread_deg_median"], summary[c]["fixed_point_rms_mm_median"]))
ok_both = best == min(summary, key=lambda c: summary[c]["fixed_point_rms_mm_median"])
print("closed runs", n_runs, "best", best, "(두 지표 일치)" if ok_both else "(두 지표 불일치 — 판별 불확실)")
os.makedirs(os.path.dirname(args.out), exist_ok=True)
with open(args.out, "w", encoding="utf-8") as f:
    json.dump(dict(n_blocks=len(pick), n_closed_runs=n_runs, summary=summary, best=best, criteria_agree=ok_both,
                   source=D.meta["source"], revision=D.meta["revision"]), f, ensure_ascii=False, indent=2)
print("saved", args.out)
