"""블록(꽂기→조이기)별 특징: 관절 FK 손목 자세로 조이기 잡기 구간을 분석해
- 잡을 때마다 수직축 회전량, 잡기 횟수, 총 조이기 회전
- 가상 집기점 o (손목 좌표, 고정점 최소제곱)과 다리 축 위 점 c (골반 좌표) → 블록마다 구멍(다리 축) 위치 추정
- 왼손: 조이기 동안 닫힘 비율, 다리 축 대비 상대 위치
출력: results/exp007/g1_block_features_v1.json (블록별) + 요약 출력.
"""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..")))
from casil.teleop_sim.g1_data import G1FK, G1Blocks, closed_runs, fit_fixed_point, grip_closed_mask, rotvec_of  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--out", required=True)
ap.add_argument("--limit", type=int, default=0)
args = ap.parse_args()

D, fk = G1Blocks(), G1FK()
z = np.array([0.0, 0.0, 1.0])
rows = []
N = len(D) if not args.limit else min(args.limit, len(D))
for i in range(N):
    b = D.get(i)
    W = fk.wrist_poses(b["q"])
    pR, RR = W["R"]
    pL, RL = W["L"]
    runs = closed_runs(b, "R", min_len=12)
    yaws, os_, cs, rms = [], [], [], []
    for s, e in runs:
        rv = rotvec_of(RR[e - 1] @ RR[s].T)
        yaws.append(float(np.degrees(rv @ z)))
        if np.linalg.norm(rv) > np.deg2rad(15):
            o, c, r = fit_fixed_point(pR[s:e], RR[s:e])
            os_.append(o); cs.append(c); rms.append(r)
    rot = b["phase"] == 1
    lc = grip_closed_mask(b, "L", phase=1)
    row = dict(i=i, episode=b["episode"], block=b["block"], sec_insert=b["sec_insert"], sec_rotate=b["sec_rotate"],
               n_grasp=len(runs), n_fit=len(os_), yaw_per_grasp_deg=yaws, total_yaw_deg=float(np.sum(yaws)),
               L_closed_frac=float(lc[rot].mean()) if rot.any() else None)
    if os_:
        o = np.median(np.array(os_), 0)
        # 축 위 점 c 는 축 방향으로 불확정 → 각 c 를 '잡을 때 손 높이' 평면에서 비교하지 않고 수평 위치만 사용
        c = np.median(np.array(cs), 0)
        row.update(grasp_offset_wrist=o.round(4).tolist(), axis_point_pelvis=c.round(4).tolist(), fit_rms_mm=1000 * float(np.median(rms)),
                   axis_point_xy_spread_mm=1000 * float(np.median(np.linalg.norm(np.array(cs)[:, :2] - c[:2], axis=1))),
                   L_wrist_rel_axis_mean=(np.mean(pL[rot], 0) - c).round(4).tolist() if rot.any() else None,
                   R_wrist_insert_start_rel_axis=(pR[0] - c).round(4).tolist())
    rows.append(row)
    if i % 200 == 0:
        print(i, "/", N, flush=True)
os.makedirs(os.path.dirname(args.out), exist_ok=True)
json.dump(dict(source=D.meta["source"], revision=D.meta["revision"], license=D.meta["license"], blocks=rows), open(args.out, "w", encoding="utf-8"), ensure_ascii=False)
F = [r for r in rows if r.get("grasp_offset_wrist")]
yaw_all = np.concatenate([r["yaw_per_grasp_deg"] for r in rows if r["yaw_per_grasp_deg"]])
print(f"blocks {len(rows)}, with fit {len(F)}")
print("grasps per block median %.0f (p25 %.0f p75 %.0f)" % tuple(np.percentile([r["n_grasp"] for r in rows], [50, 25, 75])))
print("yaw per grasp median %.1f deg (p10 %.1f p90 %.1f)" % tuple(np.percentile(yaw_all, [50, 10, 90])))
print("total yaw per block median %.0f deg (p25 %.0f p75 %.0f)" % tuple(np.percentile([r["total_yaw_deg"] for r in rows], [50, 25, 75])))
O = np.array([r["grasp_offset_wrist"] for r in F])
print("grasp offset (wrist frame) median", np.median(O, 0).round(4), "IQR", (np.percentile(O, 75, 0) - np.percentile(O, 25, 0)).round(4))
print("fit rms median %.1f mm, axis point xy spread within block median %.1f mm" % (np.median([r["fit_rms_mm"] for r in F]), np.median([r["axis_point_xy_spread_mm"] for r in F])))
C = np.array([r["axis_point_pelvis"] for r in F]); print("axis point (pelvis) median", np.median(C, 0).round(3), "p10", np.percentile(C, 10, 0).round(3), "p90", np.percentile(C, 90, 0).round(3))
Lrel = np.array([r["L_wrist_rel_axis_mean"] for r in F if r["L_wrist_rel_axis_mean"] is not None]); print("L wrist rel axis median", np.median(Lrel, 0).round(3))
print("L closed frac during rotate median %.2f" % np.median([r["L_closed_frac"] for r in rows if r["L_closed_frac"] is not None]))
print("saved", args.out)
