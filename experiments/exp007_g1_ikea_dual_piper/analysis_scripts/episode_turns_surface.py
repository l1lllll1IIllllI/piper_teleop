"""에피소드별 (1) 다리당 조이기 회전 수 (2) 다리 집기 순간 가상 집기점 높이 (골반 좌표) — 공개 데이터 G1 관절 FK.

(1) 모든 '조이기' 구간에서 손이 닫힌 동안의 수직축 회전을 양손 모두 합산(부호 포함) → ÷ 4 다리 ÷ 360°.
    다리 4 개를 모두 꽂은 에피소드(꽂기 구간 ≥ 4)만. 손을 놓고 되돌리는 회전은 닫힘 구간이 아니라 빠짐.
(2) '다리 집기' 구간에서 손이 닫히는 순간(열림→닫힘) 의 가상 집기점 z = 손목 z + (R·o)_z, o = 블록 분석의 손목 좌표 오프셋 중간값
    (오른손 (0.0467, −0.0556, −0.027) m, 왼손은 y 반전). 눕힌 다리를 쥐면 이 높이 ≈ 작업면 + 다리 반지름.
"""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..")))
from casil.teleop_sim.g1_data import G1FK, rotvec_of  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--aux", default=os.path.join(os.path.dirname(__file__), "..", "..", "..", "..", "datasets_public", "derived", "g1_ikea_aux_v1.npz"))
ap.add_argument("--features", required=True)
ap.add_argument("--out", required=True)
args = ap.parse_args()

feat = json.load(open(args.features, encoding="utf-8"))
O = np.median(np.array([b["grasp_offset_wrist"] for b in feat["blocks"] if b.get("grasp_offset_wrist")]), 0)
o_side = {"R": O, "L": O * np.array([1, -1, 1])}
Z = np.load(args.aux)
eps = sorted({k.split("/")[0] for k in Z.files})
fk = G1FK()
zax = np.array([0, 0, 1.0])


def closed_mask(h, band=0.15):
    lo, hi = np.percentile(h, [10, 90])
    if hi - lo < 0.4:
        return np.full(len(h), np.median(h) < 2.25)
    mid, w = (lo + hi) / 2, band * (hi - lo)
    out, st = np.zeros(len(h), bool), h[0] < mid
    for i, v in enumerate(h):
        st = False if (st and v > mid + w) else True if (not st and v < mid - w) else st
        out[i] = st
    return out


rows = []
for e in eps:
    r = dict(episode=int(e[1:]), n_insert_seg=int(Z[f"{e}/n_insert_seg"]))
    if f"{e}/rot_q" in Z.files:
        q, h, sg = Z[f"{e}/rot_q"], Z[f"{e}/rot_h"], Z[f"{e}/rot_seg"]
        W = fk.wrist_poses(q[::2])
        h, sg = h[::2], sg[::2]
        tot = {"L": 0.0, "R": 0.0}
        for s_id in np.unique(sg):
            k = np.flatnonzero(sg == s_id)
            for side, col in (("L", 0), ("R", 1)):
                c = closed_mask(h[k, col].astype(float))
                R = W[side][1][k]
                i = 0
                while i < len(k):
                    if not c[i]:
                        i += 1
                        continue
                    j = i
                    while j < len(k) and c[j]:
                        j += 1
                    if j - i >= 6:
                        tot[side] += float(rotvec_of(R[j - 1] @ R[i].T) @ zax)
                    i = j
        r.update(twist_L_deg=np.degrees(tot["L"]), twist_R_deg=np.degrees(tot["R"]))
    if f"{e}/pick_q" in Z.files:
        q, h = Z[f"{e}/pick_q"], Z[f"{e}/pick_h"]
        W = fk.wrist_poses(q)
        zs = []
        for side, col in (("L", 0), ("R", 1)):
            c = closed_mask(h[:, col].astype(float))
            for t in np.flatnonzero(np.diff(c.astype(int)) == 1) + 1:
                p, R = W[side][0][t], W[side][1][t]
                zs.append(float((p + R @ o_side[side])[2]))
        r.update(pick_tcp_z=zs)
    rows.append(r)
full = [r for r in rows if r["n_insert_seg"] >= 4 and "twist_R_deg" in r]
turns = np.array([-(r["twist_L_deg"] + r["twist_R_deg"]) / 4 / 360 for r in full])
zall = np.concatenate([r["pick_tcp_z"] for r in rows if r.get("pick_tcp_z")])
zep = np.array([np.median(r["pick_tcp_z"]) for r in rows if r.get("pick_tcp_z")])
summary = dict(n_episodes=len(rows), n_full=len(full),
               turns_per_leg_median=float(np.median(turns)), turns_per_leg_p25=float(np.percentile(turns, 25)), turns_per_leg_p75=float(np.percentile(turns, 75)),
               right_hand_share=float(np.median([r["twist_R_deg"] / (r["twist_L_deg"] + r["twist_R_deg"]) for r in full if abs(r["twist_L_deg"] + r["twist_R_deg"]) > 1])),
               pick_tcp_z_pelvis_median=float(np.median(zall)), pick_tcp_z_episode_median_p10_p90=[float(np.percentile(zep, 10)), float(np.percentile(zep, 90))],
               grasp_offset_wrist_used=O.round(4).tolist())
print(json.dumps(summary, ensure_ascii=False, indent=1))
os.makedirs(os.path.dirname(args.out), exist_ok=True)
json.dump(dict(summary=summary, episodes=rows), open(args.out, "w", encoding="utf-8"), ensure_ascii=False)
