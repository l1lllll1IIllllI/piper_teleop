"""
부품 읽기 (그림 1 의 ③) 를 다시 잰다 — 공개 데이터 HO-Cap, 이번에는 SAM 2.1 로 직접 딴 mask 로

eval_part_axis.py 와 다른 점
    - 부품 영역: label 의 참값 mask 가 아니라 open_eval/make_sam_masks.py 가 만든 것 (첫 프레임에 점 두 개, 그 뒤는 SAM 2.1 video)
    - 방법 둘을 같은 mask 에서 비교:  depth 점만 (axis_fit.fit_cylinder)  /  윤곽선 + depth (axis_fit.fit_axis_silhouette, 반지름도 같이 추정)
    - 참값 없이 보는 수치를 더했다. HO-Cap 의 참값 자세는 오차가 3.4 mm 이고 (논문), 대상 물체가 정확한 원기둥이 아니라
      (mesh 옆면이 원기둥에서 1.9 ~ 3.4 mm 벗어남) 참값과의 차이만으로는 몇 mm 아래를 가릴 수 없다.
        카메라 사이 일치   같은 순간 같은 부품을 여러 카메라가 각자 읽은 축이 서로 얼마나 다른가 (카메라 보정만 믿으면 됨)
        시간 반복성        손이 닿지 않은 동안 같은 카메라가 읽은 축이 프레임마다 얼마나 흔들리는가
    - 맞춤이 스스로 낸 불확실도 (sigma) 가 실제 오차를 가려내는지

실행:  ~/teleop_env/bin/python -I open_eval/eval_part_axis2.py --out open_eval/results/hocap_subject4_part_axis2.npz
       ~/teleop_env/bin/python -I open_eval/eval_part_axis2.py --out <같은 파일> --summary-only
"""

import argparse
import glob
import os
import sys
from multiprocessing import Pool

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)

from axis_fit import axis_errors, fit_axis_silhouette, fit_cylinder, masked_points, unit       # noqa: E402
from eval_part_axis import DEPTH_SCALE, HAND_IDS, MIN_POINTS, load_vertices, model_axis, object_ids       # noqa: E402

ROOT = os.path.join(REPO, "datasets/external/HO-Cap")
MASKS = os.path.join(REPO, "datasets/derived/hocap_sam_masks")
NAN3 = np.full(3, np.nan)


def to_object(f, T, d_m, p_m):
    """추정 축을 참값 부품 좌표로: 방향 (모델 축과 같은 쪽), 부품 가운데에서 본 축의 옆 위치 벡터"""

    R, t = T[:3, :3], T[:3, 3]
    d = R.T @ f["axis"]
    if d @ d_m < 0:
        d = -d
    x = R.T @ (f["point"] - t) - p_m
    return d, x - (x @ d) * d


def job(arg):
    seq, ci, serial, objects, step, gt_mask = arg
    name = os.path.basename(seq)
    mf = os.path.join(MASKS, f"{name}_cam{ci}.npz")
    if not os.path.exists(mf):
        return []
    md = np.load(mf)
    H, W = (int(x) for x in md["shape"])
    names = [str(o) for o in md["objects"]]
    fidx = {int(f): k for k, f in enumerate(md["frames"])}
    ids = object_ids(seq)
    models = {}
    for o in names:
        V = load_vertices(os.path.join(ROOT, "models", o, "cleaned_mesh_10000.obj"))
        models[o] = (V,) + model_axis(V)
    rec = []
    for lf in sorted(glob.glob(os.path.join(seq, serial, "label_*.npz")))[::step]:
        fid = int(os.path.basename(lf)[6:12])
        if fid not in fidx:
            continue
        dep = cv2.imread(os.path.join(seq, serial, f"depth_{fid:06d}.png"), cv2.IMREAD_ANYDEPTH)
        if dep is None:
            continue
        depth_m = dep.astype(np.float64) * DEPTH_SCALE
        lab = np.load(lf)
        K = lab["cam_K"].astype(np.float64)
        seg = lab["seg_mask"]
        hand = np.isin(seg, HAND_IDS)
        for j, o in enumerate(names):
            if o not in objects:
                continue
            i = ids.index(o)
            T = lab["obj_poses"][i].astype(np.float64)
            if not np.isfinite(T).all() or abs(np.linalg.det(T[:3, :3]) - 1.0) > 1e-2 or T[2, 3] <= 0:
                continue
            V, d_m, p_m, r_m, _, L = models[o]
            axis_gt, cen_gt = T[:3, :3] @ d_m, T[:3, :3] @ p_m + T[:3, 3]
            Vc = V[::5] @ T[:3, :3].T + T[:3, 3]
            if (Vc[:, 2] < 0.05).any():
                continue
            uv = (Vc[:, :2] / Vc[:, 2:]) * [K[0, 0], K[1, 1]] + [K[0, 2], K[1, 2]]
            hull = cv2.convexHull(uv.astype(np.float32))
            area = float(cv2.contourArea(hull))
            full = np.zeros((H, W), np.uint8)
            cv2.fillConvexPoly(full, np.round(hull).astype(np.int32), 1)
            if area < 50 or float(full.sum()) / max(area, 1.0) < 0.98:
                continue
            g = seg == (i + 1)
            m = np.unpackbits(md["masks"][j, fidx[fid]])[:H * W].reshape(H, W).astype(bool)
            if gt_mask:
                m = g                                   # 확인용: 참값 mask 를 쓰면 영역을 따는 단계의 오차가 빠진다
            ray = cen_gt / np.linalg.norm(cen_gt)
            row = dict(seq=name, obj=o, cam=ci, frame=fid, vis=float(g.sum()) / area, hand=float((hand & (full > 0)).sum()) / area, z=float(cen_gt[2]),
                       diam_px=float(2 * r_m * K[0, 0] / cen_gt[2]), along=float(abs(axis_gt @ ray)), radius_true=r_m,
                       iou=float((m & g).sum()) / max(float((m | g).sum()), 1.0), area=float(m.sum()),
                       ang_old=np.nan, lat_old=np.nan, ang_oldk=np.nan, lat_oldk=np.nan, d_old=NAN3, x_old=NAN3,
                       ang_new=np.nan, lat_new=np.nan, r_new=np.nan, sig_dir=np.nan, sig_lat=np.nan, n_sil=0, sil_frac=np.nan, rms=np.nan, d_new=NAN3, x_new=NAN3)
            if m.sum() >= MIN_POINTS:
                me = cv2.erode(m.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
                P, N = masked_points(depth_m, K, me)
                if len(P) >= MIN_POINTS:
                    f = fit_cylinder(P, N)
                    if f is not None:
                        row["ang_old"], row["lat_old"] = axis_errors(f, axis_gt, cen_gt)
                        row["d_old"], row["x_old"] = to_object(f, T, d_m, p_m)
                    f = fit_cylinder(P, N, radius=r_m)
                    if f is not None:
                        row["ang_oldk"], row["lat_oldk"] = axis_errors(f, axis_gt, cen_gt)
                f = fit_axis_silhouette(depth_m, K, m)
                if f is not None:
                    row["ang_new"], row["lat_new"] = axis_errors(f, axis_gt, cen_gt)
                    row["d_new"], row["x_new"] = to_object(f, T, d_m, p_m)
                    row.update(r_new=f["radius"], sig_dir=np.degrees(f["sigma_dir"]), sig_lat=f["sigma_lat"], n_sil=f["n_sil"], sil_frac=f["sil_frac"], rms=f["rms"])
            rec.append(row)
    return rec


def run(a):
    objects = a.objects.split(",")
    jobs = []
    for seq in sorted(glob.glob(os.path.join(ROOT, a.subject, "2*"))):
        if not os.path.exists(os.path.join(seq, "meta.yaml")):
            continue
        serials = sorted(d for d in os.listdir(seq) if os.path.isdir(os.path.join(seq, d)) and not d.startswith("hololens"))
        jobs += [(seq, ci, s, objects, a.step, a.gt_mask) for ci, s in enumerate(serials)]
    with Pool(min(a.procs, len(jobs))) as pool:
        rec = sum(pool.map(job, jobs, chunksize=1), [])
    keys = [k for k in rec[0] if k not in ("seq", "obj")]
    np.savez(a.out, seq=np.array([r["seq"] for r in rec]), obj=np.array([r["obj"] for r in rec]), **{k: np.array([r[k] for r in rec]) for k in keys})
    print("saved", a.out, len(rec))


def q(x, p):
    x = x[np.isfinite(x)]
    return np.percentile(x, p) if len(x) else np.nan


def summarize(path):
    d = np.load(path)
    n = len(d["frame"])
    side, free, held = d["along"] < 0.7, d["hand"] < 0.02, d["hand"] >= 0.10
    print(f"표본 {n:,} 개 (부품 x 카메라 x 프레임).  SAM 2.1 mask 와 참값 mask 의 IoU 중앙값 {np.nanmedian(d['iou']):.3f} (10 % 값 {q(d['iou'], 10):.3f})")
    print("\n[1] 참값 자세와의 차이.  값: 중앙값 (90 % 값).  읽은 비율 = 값을 낸 표본의 비율")
    print(f"    {'':34s}{'표본':>7s} | {'depth 만, 반지름 모름':^34s} | {'depth 만, 반지름 앎':^30s} | {'윤곽 + depth, 반지름 모름':^40s}")

    def line(name, m):
        def cell(ka, kl):
            ok = m & np.isfinite(d[ka])
            return f"{ok.sum() / max(m.sum(), 1) * 100:4.0f} % {q(d[ka][ok], 50):5.1f} ({q(d[ka][ok], 90):5.1f}) deg {q(d[kl][ok], 50) * 1000:5.1f} ({q(d[kl][ok], 90) * 1000:5.1f}) mm"
        pad = 34 - sum(2 if ord(c) > 0x1100 else 1 for c in name)
        print(f"    {name}{' ' * pad}{int(m.sum()):7d} | {cell('ang_old', 'lat_old')} | {cell('ang_oldk', 'lat_oldk')} | {cell('ang_new', 'lat_new')}")

    line("옆에서 봄, 손이 닿지 않음", side & free)
    line("옆에서 봄, 손이 쥠 (≥ 10 %)", side & held)
    line("축이 시선과 나란한 쪽 (≥ 0.7)", ~side)
    for o in np.unique(d["obj"]):
        line(f"  부품 {o} (옆, 안 닿음)", side & free & (d["obj"] == o))
    ok = side & free & np.isfinite(d["ang_new"])
    print(f"    추정 반지름 / 참 반지름 (윤곽 + depth, 옆 · 안 닿음): 중앙값 {np.median(d['r_new'][ok] / d['radius_true'][ok]):.3f}")

    print("\n[2] 맞춤이 낸 불확실도가 실제 오차를 가려내는가 (윤곽 + depth, 옆에서 본 표본 전체)")
    ok = side & np.isfinite(d["ang_new"]) & np.isfinite(d["sig_dir"])
    for name, key, err, unit_, sc in (("방향", "sig_dir", "ang_new", "deg", 1.0), ("옆 위치", "sig_lat", "lat_new", "mm", 1000.0)):
        s, e = d[key][ok] * sc, d[err][ok] * sc
        rk = lambda v: np.argsort(np.argsort(v))
        rho = np.corrcoef(rk(s), rk(e))[0, 1]
        order = np.argsort(s)
        parts = [f"가장 확실하다고 한 {p} %: {np.median(e[order[:int(len(e) * p / 100)]]):.1f}" for p in (25, 50, 100)]
        print(f"    {name}: 불확실도와 오차의 순위 상관 {rho:+.2f}.  오차 중앙값 ({unit_}) — " + ", ".join(parts) + f".  불확실도 중앙값 {np.median(s):.2f} {unit_}")

    print("\n[3] 카메라 사이 일치 (참값을 쓰지 않음): 같은 순간 같은 부품을 3 대 이상이 옆에서 읽었을 때, 각 카메라의 값이 그 중앙에서 벗어난 정도")
    for name, kd, kx in (("depth 만", "d_old", "x_old"), ("윤곽 + depth", "d_new", "x_new")):
        for gname, gm in (("손이 닿지 않음", free), ("손이 쥠", held)):
            good = side & gm & np.isfinite(d[kd]).all(axis=1)
            key = np.array([f"{s}|{o}|{f}" for s, o, f in zip(d["seq"][good], d["obj"][good], d["frame"][good])])
            D, X = d[kd][good], d[kx][good]
            dev_a, dev_x = [], []
            for k in np.unique(key):
                m = key == k
                if m.sum() < 3:
                    continue
                dm = unit(np.median(D[m], axis=0))
                xm = np.median(X[m], axis=0)
                dev_a += list(np.degrees(np.arccos(np.clip(D[m] @ dm, -1, 1))))
                dev_x += list(np.linalg.norm(X[m] - xm, axis=1) * 1000)
            if dev_a:
                print(f"    {name:14s} {gname}: 표본 {len(dev_a):6d}, 방향 {np.median(dev_a):5.1f} deg (90 %: {np.percentile(dev_a, 90):5.1f}), 옆 위치 {np.median(dev_x):5.1f} mm (90 %: {np.percentile(dev_x, 90):5.1f})")

    print("\n[4] 시간 반복성: 손이 닿지 않은 동안 같은 카메라가 읽은 축이 흔들리는 정도 (그 구간의 중앙값에서 벗어난 각 · 거리), 그리고 1 초 (30 프레임) 중앙값을 쓴 경우")
    for name, kd, kx, ka, kl in (("depth 만", "d_old", "x_old", "ang_old", "lat_old"), ("윤곽 + depth", "d_new", "x_new", "ang_new", "lat_new")):
        dev_a, dev_x, sm_a, sm_x, raw_a, raw_x = [], [], [], [], [], []
        good = side & free & np.isfinite(d[kd]).all(axis=1)
        for s in np.unique(d["seq"]):
            for o in np.unique(d["obj"]):
                for c in np.unique(d["cam"]):
                    m = np.flatnonzero(good & (d["seq"] == s) & (d["obj"] == o) & (d["cam"] == c))
                    if len(m) < 60:
                        continue
                    m = m[np.argsort(d["frame"][m])]
                    # 연속 구간 (프레임이 이어지고 손이 닿지 않은) 으로 나눔
                    for run_ in np.split(m, np.flatnonzero(np.diff(d["frame"][m]) > 2) + 1):
                        if len(run_) < 45:
                            continue
                        D, X = d[kd][run_], d[kx][run_]
                        dm, xm = unit(np.median(D, axis=0)), np.median(X, axis=0)
                        dev_a += list(np.degrees(np.arccos(np.clip(D @ dm, -1, 1))))
                        dev_x += list(np.linalg.norm(X - xm, axis=1) * 1000)
                        # 지난 1 초의 중앙값 (과거만) 을 썼을 때 참값과의 차이
                        for t in range(29, len(run_)):
                            Dw, Xw = D[t - 29:t + 1], X[t - 29:t + 1]
                            ds, xs = unit(np.median(Dw, axis=0)), np.median(Xw, axis=0)
                            sm_a.append(np.degrees(np.arccos(np.clip(abs(ds @ GT_AXIS[o]), 0, 1))))      # 참값 부품 좌표에서는 모델 축이 곧 참값
                            sm_x.append(np.linalg.norm(xs) * 1000)
                            raw_a.append(d[ka][run_[t]]); raw_x.append(d[kl][run_[t]] * 1000)
        if dev_a:
            print(f"    {name:14s} 흔들림: 방향 {np.median(dev_a):5.2f} deg (90 %: {np.percentile(dev_a, 90):5.2f}), 옆 위치 {np.median(dev_x):5.2f} mm (90 %: {np.percentile(dev_x, 90):5.2f})"
                  f" | 참값과의 차이 — 프레임마다: {np.median(raw_a):4.1f} deg, {np.median(raw_x):4.1f} mm → 1 초 중앙값: {np.median(sm_a):4.1f} deg, {np.median(sm_x):4.1f} mm")


GT_AXIS = {}


def load_gt_axes(objects):
    for o in objects:
        V = load_vertices(os.path.join(ROOT, "models", o, "cleaned_mesh_10000.obj"))
        GT_AXIS[o] = model_axis(V)[0]


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--subject", default="subject_4")
    ap.add_argument("--objects", default="G16_3,G11_1,G11_2")
    ap.add_argument("--out", required=True)
    ap.add_argument("--step", type=int, default=1)
    ap.add_argument("--procs", type=int, default=20)
    ap.add_argument("--gt-mask", action="store_true", help="확인용: SAM mask 대신 label 의 참값 mask 를 쓴다")
    ap.add_argument("--summary-only", action="store_true")
    a = ap.parse_args()
    if not a.summary_only:
        run(a)
    load_gt_axes(a.objects.split(","))
    summarize(a.out)
