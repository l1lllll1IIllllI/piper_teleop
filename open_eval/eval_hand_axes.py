"""
손 추정 (WiLoR) 의 손 방향 오차를 축별로 잰다 — 공개 데이터 HO-Cap

왜: 손 회전 3 개를 모두 로봇에 넘겨도 되는지, 축마다 얼마나 믿어야 하는지 (손 공분산의 회전 성분) 를 정하려면
    비틀기 / 꺾기 / 좌우 기울임의 오차를 따로 알아야 한다. 교시 코드가 쓰는 것과 같은 함수 (hand_wilor, human_tracker.hand_frame) 로 잰다.

재는 것 (손마다, 프레임마다)
    e = log(R_gt^T R_pred) 를 참값 손 좌표축 성분으로 [x 손가락 축 둘레 = 비틀기, y 손 옆 축 둘레 = 꺾기, z 손바닥 법선 둘레 = 좌우]
    손바닥 위치 오차 (depth 로 붙인 위치 − 참값 관절 평균), 손을 못 찾은 비율, 좌우 손 판정 오류

참값: HO-Cap label 의 hand_joints_3d (카메라 좌표, 관절 순서는 우리 코드와 같음). 논문이 밝힌 참값 자체의 오차는 손 11.5 ~ 14.3 mm

실행:  ~/teleop_env/bin/python open_eval/eval_hand_axes.py --root datasets/external/HO-Cap --subject subject_5 --out <npz>
"""

import argparse
import glob
import os
import sys
from types import SimpleNamespace

import cv2
import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO)

from hand_wilor import WilorHands                                        # noqa: E402
from human_tracker import PALM_IDX, PALM_POLY_IDX, hand_frame, palm_from_region, to_camera_axes   # noqa: E402

SIDES = ["right", "left"]              # label 의 손 순서
HAND_MASK_ID = {"right": 5, "left": 6}  # seg_mask 값: 물체 1 ~ 4 (sequence 의 object_ids 순서), 오른손 5, 왼손 6
DEPTH_SCALE = 0.001                    # HO-Cap depth png 는 mm
MATCH_MAX_PX = 40.0                    # 추정 손 ↔ 참값 손 짝짓기: 2D keypoint 평균 거리 한계


def rotvec(R):
    return cv2.Rodrigues(np.asarray(R, dtype=np.float64))[0].ravel()


def run(root, subject, out, step, cams):

    wilor = WilorHands()
    rec = []

    for seq in sorted(glob.glob(os.path.join(root, subject, "2*"))):
        serials = sorted(d for d in os.listdir(seq) if os.path.isdir(os.path.join(seq, d)) and not d.startswith("hololens"))
        if cams:
            serials = serials[:cams]
        for ci, serial in enumerate(serials):
            labels = sorted(glob.glob(os.path.join(seq, serial, "label_*.npz")))[::step]
            for lf in labels:
                fid = int(os.path.basename(lf)[6:12])
                rgb = cv2.imread(os.path.join(seq, serial, f"color_{fid:06d}.jpg"))
                dep = cv2.imread(os.path.join(seq, serial, f"depth_{fid:06d}.png"), cv2.IMREAD_ANYDEPTH)
                if rgb is None or dep is None:
                    continue
                rgb = rgb[:, :, ::-1]
                depth_m = dep.astype(np.float32) * DEPTH_SCALE
                H, W = depth_m.shape
                lab = np.load(lf)
                K = lab["cam_K"]
                intr = SimpleNamespace(fx=K[0, 0], fy=K[1, 1], ppx=K[0, 2], ppy=K[1, 2])
                mask = lab["seg_mask"]

                res = wilor.process(np.ascontiguousarray(rgb))
                pred = []
                if res.multi_hand_landmarks:
                    for img_lm, wl, hd in zip(res.multi_hand_landmarks, res.multi_hand_world_landmarks, res.multi_handedness):
                        uv = np.array([[l.x * W, l.y * H] for l in img_lm.landmark])
                        P = np.array([[l.x, l.y, l.z] for l in wl.landmark])
                        pred.append((uv, P, "right" if hd.classification[0].label == "Left" else "left"))

                for hi, side in enumerate(SIDES):
                    J3, J2 = lab["hand_joints_3d"][hi], lab["hand_joints_2d"][hi].astype(float)
                    if not (J3[:, 2] > 0).all():
                        continue
                    inside = (J2[:, 0] >= 0) & (J2[:, 0] < W) & (J2[:, 1] >= 0) & (J2[:, 1] < H)
                    if inside.sum() < 21:
                        continue                                   # 손이 영상 밖으로 걸친 프레임은 뺌
                    mid = HAND_MASK_ID[side]
                    vis = float((mask[J2[:, 1].astype(int), J2[:, 0].astype(int)] == mid).mean())

                    R_gt = hand_frame(J3, side)
                    ray = J3[PALM_IDX].mean(axis=0); ray = ray / np.linalg.norm(ray)
                    row = dict(seq=os.path.basename(seq), cam=ci, frame=fid, side=hi, vis=vis, z=float(J3[0, 2]),
                               size_px=float(np.linalg.norm(J2[9] - J2[0])),
                               face=float(abs(R_gt[:, 2] @ ray)),          # 손바닥 법선과 시선의 |cos| (1 = 손바닥이나 손등이 카메라 정면)
                               point=float(abs(R_gt[:, 0] @ ray)),         # 손가락 방향과 시선의 |cos| (1 = 손가락이 카메라를 가리킴)
                               found=0, side_ok=0, e=np.full(3, np.nan), ec=np.full(3, np.nan), off=np.nan, dp=np.full(3, np.nan))

                    if pred:
                        d = [np.linalg.norm(uv - J2, axis=1).mean() for uv, _, _ in pred]
                        j = int(np.argmin(d))
                        if d[j] < MATCH_MAX_PX:
                            uv, P, side_pred = pred[j]
                            row["found"] = 1
                            row["side_ok"] = int(side_pred == side)
                            R_pred = hand_frame(P, side)           # 좌우 판정 오류는 따로 세고, 방향은 참값 쪽 손으로 계산
                            row["e"] = np.degrees(rotvec(R_gt.T @ R_pred))
                            # 시선 보정: 추정한 손바닥 2D 위치를 지나는 시선으로 (참값을 쓰지 않음)
                            # teleop 이 쓰는 것과 같은 함수 (human_tracker.to_camera_axes)
                            Pc, row["off"] = to_camera_axes(P, uv[PALM_IDX].mean(axis=0), intr)
                            row["ec"] = np.degrees(rotvec(R_gt.T @ hand_frame(Pc, side)))
                            p_cam, _, _ = palm_from_region(depth_m, uv[PALM_POLY_IDX], intr)
                            if p_cam is not None:
                                row["dp"] = p_cam - J3[PALM_IDX].mean(axis=0)
                    rec.append(row)
            print(f"{os.path.basename(seq)} cam {ci} ({serial}): {len(rec)} hand samples so far", flush=True)

    keys = ["cam", "frame", "side", "vis", "z", "size_px", "face", "point", "found", "side_ok", "off"]
    np.savez(out, seq=np.array([r["seq"] for r in rec]), e=np.array([r["e"] for r in rec]), ec=np.array([r["ec"] for r in rec]),
             dp=np.array([r["dp"] for r in rec]),
             **{k: np.array([r[k] for r in rec]) for k in keys})
    print("saved", out, len(rec))


def summarize(path):

    d = np.load(path)
    found = d["found"] == 1
    n = len(found)
    print(f"손 표본 {n} 개, 찾은 비율 {found.mean() * 100:.1f} %, 찾은 것 중 좌우 판정 맞음 {d['side_ok'][found].mean() * 100:.1f} %")
    print(f"손이 광축에서 벗어난 각: 중앙값 {np.nanmedian(d['off']):.1f} deg, 90 % 값 {np.nanpercentile(d['off'], 90):.1f} deg")
    for title, key in (("지금 코드 (WiLoR keypoint 를 카메라 축 기준으로 그대로 씀)", "e"), ("시선 보정 뒤", "ec")):
        print(f"\n== {title} ==")
        _summarize_rot(d, d[key], found, n)
    _summarize_pos(d, found)


def _summarize_rot(d, e, found, n):

    def line(name, m):
        m = m & found
        if m.sum() < 30:
            return
        a = np.abs(e[m])
        tot = np.linalg.norm(e[m], axis=1)
        print(f"  {name:34s} n {m.sum():6d} | 중앙값 |오차| deg  비틀기 {np.median(a[:, 0]):5.1f}  꺾기 {np.median(a[:, 1]):5.1f}  좌우 {np.median(a[:, 2]):5.1f}"
              f" | 90 % 값  {np.percentile(a[:, 0], 90):5.1f} {np.percentile(a[:, 1], 90):5.1f} {np.percentile(a[:, 2], 90):5.1f}"
              f" | 전체 각 {np.median(tot):5.1f} (90 %: {np.percentile(tot, 90):5.1f}), 30 deg 초과 {np.mean(tot > 30) * 100:4.1f} %")

    all_ = np.ones(n, bool)
    line("전체", all_)
    for lo, hi in ((0, 8), (8, 16), (16, 24), (24, 90)):
        line(f"광축에서 벗어난 각 {lo} ~ {hi} deg", (d["off"] >= lo) & (d["off"] < hi))
    line("손바닥·손등이 정면 (face ≥ 0.8)", d["face"] >= 0.8)
    line("손이 옆으로 섬 (face < 0.4)", d["face"] < 0.4)
    line("손가락이 카메라를 가리킴 (point ≥ 0.8)", d["point"] >= 0.8)
    for c in np.unique(d["cam"]):
        line(f"카메라 {c}", d["cam"] == c)

    # 프레임 사이 흔들림과 1 초 사이 변화: 상대 mapping 에서는 천천히 변하는 치우침이 상쇄되므로 이 값이 실제 로봇에 가는 오차에 가깝다
    for lag, name in ((1, "연속 프레임 (1/30 s)"), (30, "1 초 간격")):
        diffs = []
        for s in np.unique(d["seq"]):
            for c in np.unique(d["cam"]):
                for h in (0, 1):
                    m = (d["seq"] == s) & (d["cam"] == c) & (d["side"] == h) & found
                    f, ee = d["frame"][m], e[m]
                    idx = {int(fr): i for i, fr in enumerate(f)}
                    pairs = [(i, idx[int(fr) + lag]) for fr, i in idx.items() if int(fr) + lag in idx]
                    if pairs:
                        a, b = np.array(pairs).T
                        diffs.append(ee[b] - ee[a])
        if diffs:
            dd = np.concatenate(diffs)
            print(f"  {name:22s} 오차의 변화, 중앙값 |Δ| deg: 비틀기 {np.median(np.abs(dd[:, 0])):.2f}  꺾기 {np.median(np.abs(dd[:, 1])):.2f}  좌우 {np.median(np.abs(dd[:, 2])):.2f}"
                  f" | 90 % 값 {np.percentile(np.abs(dd[:, 0]), 90):.1f} {np.percentile(np.abs(dd[:, 1]), 90):.1f} {np.percentile(np.abs(dd[:, 2]), 90):.1f} (쌍 {len(dd)})")



def _summarize_pos(d, found):

    dp = d["dp"]
    ok = found & np.isfinite(dp).all(axis=1)
    if ok.sum() > 30:
        print(f"\n손바닥 위치 (depth 를 얻은 {ok.sum()} 개): 참값 대비 치우침 중앙값 mm x {np.median(dp[ok, 0]) * 1000:.1f} y {np.median(dp[ok, 1]) * 1000:.1f} z {np.median(dp[ok, 2]) * 1000:.1f}")
        r = dp[ok] - np.median(dp[ok], axis=0)
        print(f"  치우침을 뺀 뒤 중앙값 |오차| mm: 영상 가로 {np.median(np.abs(r[:, 0])) * 1000:.1f}  세로 {np.median(np.abs(r[:, 1])) * 1000:.1f}  깊이 {np.median(np.abs(r[:, 2])) * 1000:.1f}"
              f" | 90 % 값 {np.percentile(np.abs(r[:, 0]), 90) * 1000:.1f} {np.percentile(np.abs(r[:, 1]), 90) * 1000:.1f} {np.percentile(np.abs(r[:, 2]), 90) * 1000:.1f}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default=os.path.join(REPO, "datasets/external/HO-Cap"))
    ap.add_argument("--subject", default="subject_5")
    ap.add_argument("--out", required=True)
    ap.add_argument("--step", type=int, default=1, help="프레임 간격")
    ap.add_argument("--cams", type=int, default=0, help="앞에서부터 이 수의 카메라만 (0 = 전부)")
    ap.add_argument("--summary-only", action="store_true")
    a = ap.parse_args()
    if not a.summary_only:
        run(a.root, a.subject, a.out, a.step, a.cams)
    summarize(a.out)
