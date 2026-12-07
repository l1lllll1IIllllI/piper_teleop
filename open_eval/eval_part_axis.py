"""
카메라 한 대의 depth 로 원기둥 부품의 축을 얼마나 정확히 읽는지 잰다 — 공개 데이터 HO-Cap

왜: 보조가 맡는 구속 (축을 나란히, 축을 겹치게) 은 부품 축의 방향과 위치에 달려 있다.
    손에 쥐여 가려진 원기둥은 HO-Cap 논문이 스스로 어렵다고 밝힌 조건이라, 이 길이 버티는지를 가장 먼저 잰다.

방법: label 의 부품 영역 (seg_mask) 안의 depth 점에 open_eval/axis_fit.fit_cylinder 를 맞춘다.
      참값 축 = label 의 부품 자세 (obj_poses, 카메라 좌표) × mesh 에서 구한 대칭축.
      부품 영역은 참값 mask 를 쓴다 → 이 수치는 영역을 따는 단계의 오차가 빠진 값이다 (맞춤 자체의 한계).

재는 것 (부품마다, 카메라마다, 프레임마다)
    방향 오차 (deg), 옆 방향 위치 오차 (mm, 참값 축 위 부품 중심에서 추정 축까지의 수직 거리), 추정 반지름
    가림 정도: 보이는 픽셀 수 / 가려지지 않았을 때의 윤곽 넓이, 그 윤곽 안의 손 픽셀 비율

실행:  ~/teleop_env/bin/python open_eval/eval_part_axis.py --subject subject_4 --objects G16_3,G11_1,G11_2 --out <npz>
"""

import argparse
import glob
import os
import sys

import cv2
import numpy as np
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)

from axis_fit import axis_errors, fit_cylinder, masked_points       # noqa: E402

DEPTH_SCALE = 0.001
HAND_IDS = (5, 6)                      # seg_mask: 오른손 5, 왼손 6
MIN_POINTS = 60


def load_vertices(path):
    return np.array([l.split()[1:4] for l in open(path) if l.startswith("v ")], dtype=float)


def model_axis(V):
    """mesh 꼭짓점 → (대칭축, 축 위의 가운데 점, 반지름, 옆면 맞춤 잔차 mm, 길이)"""

    c = V.mean(axis=0)
    ax = np.linalg.eigh(np.cov((V - c).T))[1][:, 2]
    h = (V - c) @ ax
    m = (h > np.quantile(h, 0.15)) & (h < np.quantile(h, 0.85))
    f = fit_cylinder(V[m], None, huber=0.002)
    d = f["axis"]
    hh = V @ d
    mid = 0.5 * (hh.min() + hh.max())
    p = f["point"] + (mid - f["point"] @ d) * d
    return d, p, f["radius"], f["rms"] * 1000, float(hh.max() - hh.min())


def object_ids(seq):
    ids, on = [], False
    for line in open(os.path.join(seq, "meta.yaml")):
        if line.startswith("object_ids:"):
            on = True
        elif on and line.strip().startswith("- "):
            ids.append(line.strip()[2:].strip())
        elif on:
            break
    return ids


def run(root, subject, objects, out, step):

    rec = []
    models = {}

    for seq in sorted(glob.glob(os.path.join(root, subject, "2*"))):
        if not os.path.exists(os.path.join(seq, "meta.yaml")):
            continue                                   # 자세 파일만 있고 영상은 받지 않은 sequence
        ids = object_ids(seq)
        targets = [(i, o) for i, o in enumerate(ids) if o in objects]
        if not targets:
            continue
        for i, o in targets:
            if o not in models:
                V = load_vertices(os.path.join(root, "models", o, "cleaned_mesh_10000.obj"))
                models[o] = (V, cKDTree(V)) + model_axis(V)
                print(f"{o}: 반지름 {models[o][4] * 1000:.1f} mm, 길이 {models[o][6] * 1000:.0f} mm, mesh 옆면이 원기둥에서 벗어난 정도 {models[o][5]:.2f} mm")

        serials = sorted(d for d in os.listdir(seq) if os.path.isdir(os.path.join(seq, d)) and not d.startswith("hololens"))
        for ci, serial in enumerate(serials):
            for lf in sorted(glob.glob(os.path.join(seq, serial, "label_*.npz")))[::step]:
                fid = int(os.path.basename(lf)[6:12])
                dep = cv2.imread(os.path.join(seq, serial, f"depth_{fid:06d}.png"), cv2.IMREAD_ANYDEPTH)
                if dep is None:
                    continue
                depth_m = dep.astype(np.float64) * DEPTH_SCALE
                H, W = depth_m.shape
                lab = np.load(lf)
                K = lab["cam_K"].astype(np.float64)
                seg = lab["seg_mask"]
                hand = np.isin(seg, HAND_IDS)

                for i, o in targets:
                    T = lab["obj_poses"][i].astype(np.float64)
                    if not np.isfinite(T).all() or abs(np.linalg.det(T[:3, :3]) - 1.0) > 1e-2 or T[2, 3] <= 0:
                        continue
                    V, tree, d_m, p_m, r_m, _, L = models[o]
                    axis_gt, cen_gt = T[:3, :3] @ d_m, T[:3, :3] @ p_m + T[:3, 3]

                    # 가려지지 않았을 때의 윤곽 (꼭짓점 투영의 볼록 껍질) 과 그 안의 손 픽셀
                    Vc = V[::5] @ T[:3, :3].T + T[:3, 3]
                    if (Vc[:, 2] < 0.05).any():
                        continue
                    uv = (Vc[:, :2] / Vc[:, 2:]) * [K[0, 0], K[1, 1]] + [K[0, 2], K[1, 2]]
                    hull = cv2.convexHull(uv.astype(np.float32))
                    area = float(cv2.contourArea(hull))
                    full = np.zeros((H, W), np.uint8)
                    cv2.fillConvexPoly(full, np.round(hull).astype(np.int32), 1)
                    in_img = float(full.sum()) / max(area, 1.0)
                    if area < 50 or in_img < 0.98:
                        continue                               # 영상 밖으로 걸친 경우는 뺌

                    m = seg == (i + 1)
                    vis = float(m.sum()) / area
                    hand_in = float((hand & (full > 0)).sum()) / area
                    ray = cen_gt / np.linalg.norm(cen_gt)
                    row = dict(seq=os.path.basename(seq), obj=o, cam=ci, frame=fid, vis=vis, hand=hand_in, z=float(cen_gt[2]),
                               diam_px=float(2 * r_m * K[0, 0] / cen_gt[2]), along=float(abs(axis_gt @ ray)),
                               n=0, surf=np.nan, ang_free=np.nan, lat_free=np.nan, r_free=np.nan, ang_known=np.nan, lat_known=np.nan)

                    m = cv2.erode(m.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)   # 가장자리의 섞인 depth 제거
                    P, N = masked_points(depth_m, K, m)
                    row["n"] = len(P)
                    if len(P) >= MIN_POINTS:
                        # 점이 참값 mesh 표면에서 떨어진 거리 (depth 와 참값 자세가 서로 맞는지의 확인값)
                        Pm = (P - T[:3, 3]) @ T[:3, :3]
                        row["surf"] = float(np.median(tree.query(Pm[:: max(1, len(Pm) // 400)])[0]))
                        f = fit_cylinder(P, N)
                        if f is not None:
                            row["ang_free"], row["lat_free"] = axis_errors(f, axis_gt, cen_gt)
                            row["r_free"] = f["radius"]
                        f = fit_cylinder(P, N, radius=r_m)
                        if f is not None:
                            row["ang_known"], row["lat_known"] = axis_errors(f, axis_gt, cen_gt)
                    rec.append(row)
            print(f"{os.path.basename(seq)} cam {ci}: {len(rec)} samples so far", flush=True)

    keys = [k for k in rec[0] if k not in ("seq", "obj")]
    np.savez(out, seq=np.array([r["seq"] for r in rec]), obj=np.array([r["obj"] for r in rec]),
             radius_true=np.array([models[r["obj"]][4] for r in rec]), **{k: np.array([r[k] for r in rec]) for k in keys})
    print("saved", out, len(rec))


def summarize(path):

    d = np.load(path)
    n = len(d["vis"])
    fitted = np.isfinite(d["ang_free"])
    print(f"표본 {n} 개 (부품 × 카메라 × 프레임), 맞춤이 된 비율 {fitted.mean() * 100:.1f} %")
    print(f"depth 점이 참값 mesh 표면에서 떨어진 거리, 중앙값 {np.nanmedian(d['surf']) * 1000:.1f} mm")

    def line(name, m):
        m = m & fitted
        if m.sum() < 30:
            print(f"  {name:38s} n {m.sum():6d} (표본 부족)")
            return
        q = lambda a, p: np.nanpercentile(a[m], p)
        print(f"  {name:38s} n {m.sum():6d} | 반지름 모름: 방향 {q(d['ang_free'], 50):5.1f} deg (90 %: {q(d['ang_free'], 90):5.1f}), 옆 위치 {q(d['lat_free'], 50) * 1000:5.1f} mm ({q(d['lat_free'], 90) * 1000:5.1f})"
              f" | 반지름 앎: 방향 {q(d['ang_known'], 50):5.1f} ({q(d['ang_known'], 90):5.1f}), 옆 위치 {q(d['lat_known'], 50) * 1000:5.1f} ({q(d['lat_known'], 90) * 1000:5.1f})")

    all_ = np.ones(n, bool)
    line("전체", all_)
    free = d["hand"] < 0.02
    line("손이 닿지 않음 (손 픽셀 < 2 %)", free)
    line("쥐고 있음 (손 픽셀 ≥ 10 %)", d["hand"] >= 0.10)
    line("쥐고 있음, 손이 많이 가림 (≥ 30 %)", d["hand"] >= 0.30)
    line("보이는 넓이 ≥ 70 %", d["vis"] >= 0.7)
    line("보이는 넓이 40 ~ 70 %", (d["vis"] >= 0.4) & (d["vis"] < 0.7))
    line("보이는 넓이 < 40 %", d["vis"] < 0.4)
    line("축이 시선과 나란한 쪽 (|cos| ≥ 0.7)", d["along"] >= 0.7)
    line("지름이 영상에서 30 px 이상", d["diam_px"] >= 30)
    line("지름이 영상에서 30 px 미만", d["diam_px"] < 30)
    for o in np.unique(d["obj"]):
        line(f"부품 {o}", d["obj"] == o)
        mm = (d["obj"] == o) & fitted
        if mm.any():
            print(f"      참 반지름 {d['radius_true'][mm][0] * 1000:.1f} mm, 추정 반지름 중앙값 {np.nanmedian(d['r_free'][mm]) * 1000:.1f} mm")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default=os.path.join(REPO, "datasets/external/HO-Cap"))
    ap.add_argument("--subject", required=True)
    ap.add_argument("--objects", required=True, help="쉼표로 나눈 부품 번호 (원기둥 모양만)")
    ap.add_argument("--out", required=True)
    ap.add_argument("--step", type=int, default=3)
    ap.add_argument("--summary-only", action="store_true")
    a = ap.parse_args()
    if not a.summary_only:
        run(a.root, a.subject, set(a.objects.split(",")), a.out, a.step)
    summarize(a.out)
