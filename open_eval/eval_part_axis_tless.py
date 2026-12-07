"""
부품 축 읽기를 정확한 회전체로 잰다 — 공개 데이터 T-LESS (Hodan et al., WACV 2017; BOP 형식, CC BY 4.0)

왜 T-LESS 인가: HO-Cap 의 물체는 음료 팩 · 병이라 원기둥으로 맞추면 5 deg, 5 mm 가 남는다 (물체 모양 탓). T-LESS 에는 CAD 가 있는 회전 대칭 부품이
    11 종 있고 (models_info.json 의 symmetries_continuous), 참값 축은 CAD 의 z 축 그대로다 (따로 맞추지 않는다).
자료: train_primesense — 부품 하나를 회전판 위에 놓고 Primesense (구조광 RGB-D) 로 찍은 400 x 400 영상 1,296 장 (거리 약 0.64 m).
부품 영역: open_eval/make_sam_masks_tless.py 가 SAM 2.1 로 딴 것 (T-LESS 가 주는 mask 는 참값 자세로 그린 것이라 쓰지 않는다. --gt-mask 는 확인용)

비교하는 방법 (모두 반지름 · 치수를 모르는 채로)
    depth 만          axis_fit.fit_cylinder (점에 원기둥을 맞춤)
    윤곽 + depth      axis_fit.fit_axis_silhouette (반지름이 일정한 원기둥)
    회전체            axis_fit.fit_axis_sor (높이별 반지름을 같이 추정)

재는 것: 방향 오차 (deg), 옆 위치 오차 (mm, 부품 가운데 높이에서 참값 축과 추정 축 사이의 거리), 맞춤이 낸 불확실도가 오차를 가려내는지
    방향 오차는 둘로 나눠 본다:  영상 평면 안 (시선 둘레로 돈 것)  /  영상 평면 밖 (카메라 쪽 · 반대쪽으로 기운 것)
    두 시점: 같은 부품을 방위가 30 · 60 · 90 deg 다른 두 곳에서 본 것을 합친다. 시점마다 "카메라 중심과 추정 축을 지나는 평면" 을 만들고
            두 평면이 만나는 선을 축으로 본다 (depth 를 쓰지 않는다). 두 시점 사이의 상대 자세는 자료의 값을 쓴다 (실제로는 카메라 보정 · 로봇 기구학이 준다).
한계: 부품이 작다 (지름 35 ~ 108 mm, 높이 46 ~ 81 mm). 가림이 없다 (혼자 놓여 있음). 손이 쥔 경우는 이 자료로 볼 수 없다.

실행:  ~/teleop_env/bin/python -I open_eval/eval_part_axis_tless.py --out open_eval/results/tless_part_axis.npz
"""

import argparse
import json
import os
import sys
from multiprocessing import Pool

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)

from axis_fit import axis_errors, fit_axis_silhouette, fit_axis_sor, fit_cylinder, masked_points       # noqa: E402

ROOT = os.path.join(REPO, "datasets/external/T-LESS")
MASKS = os.path.join(REPO, "datasets/derived/tless_sam_masks")
SYMMETRIC = (1, 2, 3, 4, 13, 14, 15, 16, 17, 24, 30)
METHODS = (("dep", "depth 만"), ("sil", "윤곽 + depth"), ("sor", "회전체"))


def load_ply_vertices(path):
    with open(path, "rb") as f:
        n = 0
        while True:
            line = f.readline().decode().strip()
            if line.startswith("element vertex"):
                n = int(line.split()[-1])
            if line == "end_header":
                break
        return np.loadtxt(f, max_rows=n)[:, :3]


def split_error(f, axis_gt, cen_gt):
    """방향 오차를 (영상 평면 안, 밖) 으로 (deg)"""
    d = f["axis"] if f["axis"] @ axis_gt > 0 else -f["axis"]
    ray = cen_gt / np.linalg.norm(cen_gt)
    e = np.cross(axis_gt, d)
    a_in = abs(float(e @ ray))
    return np.degrees(np.arcsin(min(a_in, 1.0))), np.degrees(np.arcsin(min(float(np.linalg.norm(e - (e @ ray) * ray)), 1.0)))


def job(arg):
    o, step, gt_mask = arg
    d = os.path.join(ROOT, "train/train_primesense", f"{o:06d}")
    mf = os.path.join(MASKS, f"obj_{o:06d}.npz")
    if not os.path.exists(mf) and not gt_mask:
        return []
    gt, cam = json.load(open(os.path.join(d, "scene_gt.json"))), json.load(open(os.path.join(d, "scene_camera.json")))
    V = load_ply_vertices(os.path.join(ROOT, "models/models_cad", f"obj_{o:06d}.ply")) / 1000.0
    z_mid = 0.5 * (V[:, 2].min() + V[:, 2].max())
    height, r_max = float(np.ptp(V[:, 2])), float(np.linalg.norm(V[:, :2], axis=1).max())
    if not gt_mask:
        md = np.load(mf)
        H, W = (int(x) for x in md["shape"])
        fidx = {int(f): k for k, f in enumerate(md["frames"])}
    rec = []
    for k in sorted(gt, key=int)[::step]:
        fid = int(k)
        dep = cv2.imread(os.path.join(d, "depth", f"{fid:06d}.png"), cv2.IMREAD_ANYDEPTH)
        g = cv2.imread(os.path.join(d, "mask_visib", f"{fid:06d}_000000.png"), cv2.IMREAD_GRAYSCALE) > 0
        if dep is None:
            continue
        K = np.array(cam[k]["cam_K"], dtype=np.float64).reshape(3, 3)
        depth_m = dep.astype(np.float64) * cam[k]["depth_scale"] / 1000.0
        R, t = np.array(gt[k][0]["cam_R_m2c"]).reshape(3, 3), np.array(gt[k][0]["cam_t_m2c"]) / 1000.0
        axis_gt, cen_gt = R[:, 2], t + R[:, 2] * z_mid
        m = g if gt_mask else np.unpackbits(md["masks"][fidx[fid]])[:H * W].reshape(H, W).astype(bool)
        row = dict(obj=o, frame=fid, elev=float(cam[k].get("elev", np.nan)), mode=int(cam[k].get("mode", 0)), along=float(abs(axis_gt @ (cen_gt / np.linalg.norm(cen_gt)))),
                   z=float(cen_gt[2]), height=height, r_max=r_max, iou=float((m & g).sum()) / max(float((m | g).sum()), 1.0), area=float(m.sum()),
                   sig_dir=np.nan, sig_lat=np.nan, n_sil=0, r_sor=np.nan, in_sil=np.nan, out_sil=np.nan, in_sor=np.nan, out_sor=np.nan,
                   z_mid=z_mid, cam_o=-R.T @ t, plane_n=np.full(3, np.nan), d_obj=np.full(3, np.nan))
        for key, _ in METHODS:
            row["ang_" + key], row["lat_" + key] = np.nan, np.nan
        if m.sum() >= 60:
            me = cv2.erode(m.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
            P, N = masked_points(depth_m, K, me)
            if len(P) >= 60:
                f = fit_cylinder(P, N)
                if f is not None:
                    row["ang_dep"], row["lat_dep"] = axis_errors(f, axis_gt, cen_gt)
            f = fit_axis_silhouette(depth_m, K, m)
            if f is not None:
                row["ang_sil"], row["lat_sil"] = axis_errors(f, axis_gt, cen_gt)
                row["in_sil"], row["out_sil"] = split_error(f, axis_gt, cen_gt)
            f = fit_axis_sor(depth_m, K, m)
            if f is not None:
                row["ang_sor"], row["lat_sor"] = axis_errors(f, axis_gt, cen_gt)
                row.update(sig_dir=np.degrees(f["sigma_dir"]), sig_lat=f["sigma_lat"], n_sil=f["n_sil"], r_sor=f["radius"])
                row["in_sor"], row["out_sor"] = split_error(f, axis_gt, cen_gt)
                # 부품 (참값) 좌표에서: 추정 축의 방향, 카메라 중심과 추정 축을 지나는 평면의 법선
                d_o = R.T @ f["axis"]
                d_o = d_o if d_o[2] > 0 else -d_o
                n = np.cross(R.T @ (f["point"] - t) - row["cam_o"], d_o)
                row["d_obj"], row["plane_n"] = d_o, n / max(np.linalg.norm(n), 1e-12)
        rec.append(row)
    return rec


def q(x, p):
    x = x[np.isfinite(x)]
    return np.percentile(x, p) if len(x) else np.nan


def summarize(path):
    d = np.load(path)
    print(f"표본 {len(d['obj']):,} 개 (부품 {len(np.unique(d['obj']))} 종 x 영상).  SAM 2.1 mask 와 참값 mask 의 IoU 중앙값 {np.nanmedian(d['iou']):.3f} (10 % 값 {q(d['iou'], 10):.3f})")
    print("값: 중앙값 (90 % 값).  읽은 비율 = 값을 낸 표본의 비율.  |cos| = 축과 시선이 나란한 정도 (0 = 옆에서 봄, 1 = 축 방향으로 봄)")
    head = f"    {'':38s}{'표본':>6s} | " + " | ".join(f"{name:^40s}" for _, name in METHODS)
    print(head)

    def line(name, m):
        cells = []
        for key, _ in METHODS:
            ok = m & np.isfinite(d["ang_" + key])
            cells.append(f"{ok.sum() / max(m.sum(), 1) * 100:4.0f} % {q(d['ang_' + key][ok], 50):5.1f} ({q(d['ang_' + key][ok], 90):5.1f}) deg {q(d['lat_' + key][ok], 50) * 1000:5.1f} ({q(d['lat_' + key][ok], 90) * 1000:5.1f}) mm")
        pad = 38 - sum(2 if ord(c) > 0x1100 else 1 for c in name)
        print(f"    {name}{' ' * pad}{int(m.sum()):6d} | " + " | ".join(cells))

    al = d["along"]
    line("옆에서 봄 (|cos| < 0.35)", al < 0.35)
    line("비스듬히 (0.35 ~ 0.7)", (al >= 0.35) & (al < 0.7))
    line("축 방향에 가깝게 (≥ 0.7)", al >= 0.7)
    tall = d["height"] > 1.4 * 2 * d["r_max"] * 0.5      # 높이가 지름의 0.7 배보다 큰 것
    print("    -- 옆에서 본 경우, 부품별 (높이 x 최대 지름 mm)")
    for o in np.unique(d["obj"]):
        m = (d["obj"] == o) & (al < 0.35)
        line(f"  부품 {o:2d} ({d['height'][d['obj'] == o][0] * 1000:.0f} x {2 * d['r_max'][d['obj'] == o][0] * 1000:.0f})", m)

    print("\n방향 오차를 나눠 보면 (회전체).  영상 평면 안 = 시선 둘레로 돈 것,  밖 = 카메라 쪽 · 반대쪽으로 기운 것.  중앙값 (90 % 값) deg")
    for name, m in (("옆에서 봄 (|cos| < 0.35)", al < 0.35), ("비스듬히 (0.35 ~ 0.7)", (al >= 0.35) & (al < 0.7))):
        ok = m & np.isfinite(d["in_sor"])
        print(f"    {name}: 안 {q(d['in_sor'][ok], 50):5.2f} ({q(d['in_sor'][ok], 90):5.2f}),  밖 {q(d['out_sor'][ok], 50):5.1f} ({q(d['out_sor'][ok], 90):5.1f})"
              f"   | 윤곽 + depth (원기둥): 안 {q(d['in_sil'][ok], 50):5.2f} ({q(d['in_sil'][ok], 90):5.2f}),  밖 {q(d['out_sil'][ok], 50):5.1f} ({q(d['out_sil'][ok], 90):5.1f})")

    print("\n두 시점을 합치면 (회전체의 시점별 평면 두 개가 만나는 선, depth 없이).  같은 높이각에서 방위만 다른 두 영상, 둘 다 |cos| < 0.7")
    az = np.degrees(np.arctan2(d["cam_o"][:, 1], d["cam_o"][:, 0]))
    good = (al < 0.7) & np.isfinite(d["plane_n"]).all(axis=1)
    for sep in (30, 60, 90):
        ea, el_, e1 = [], [], []
        for o in np.unique(d["obj"]):
            for mo in np.unique(d["mode"]):
                for e in np.unique(d["elev"]):
                    idx = np.flatnonzero(good & (d["obj"] == o) & (d["mode"] == mo) & (d["elev"] == e))
                    for i in idx:
                        dd = (az[idx] - az[i] + 180) % 360 - 180
                        js = idx[np.abs(dd - sep) < 3]
                        for j in js[:1]:
                            ni, nj = d["plane_n"][i], d["plane_n"][j]
                            ax = np.cross(ni, nj)
                            if np.linalg.norm(ax) < 1e-6:
                                continue
                            ax = ax / np.linalg.norm(ax) * np.sign(ax[2] if ax[2] != 0 else 1.0)
                            zm = d["z_mid"][i]
                            A = np.array([ni[:2], nj[:2]])
                            b = np.array([ni @ d["cam_o"][i] - ni[2] * zm, nj @ d["cam_o"][j] - nj[2] * zm])
                            if abs(np.linalg.det(A)) < 1e-9:
                                continue
                            xy = np.linalg.solve(A, b)
                            ea.append(np.degrees(np.arccos(np.clip(ax[2], -1, 1)))); el_.append(np.linalg.norm(xy) * 1000); e1.append(d["ang_sor"][i])
        if ea:
            print(f"    방위 차 {sep:2d} deg: 쌍 {len(ea):5d} 개, 방향 {np.median(ea):5.2f} deg (90 %: {np.percentile(ea, 90):5.2f}), 옆 위치 {np.median(el_):5.2f} mm (90 %: {np.percentile(el_, 90):5.2f})"
                  f"   | 같은 영상을 한 시점으로만 읽으면 방향 {np.median(e1):5.1f} deg (90 %: {np.percentile(e1, 90):5.1f})")

    print("\n맞춤이 낸 불확실도가 실제 오차를 가려내는가 (회전체, |cos| < 0.7)")
    ok = (al < 0.7) & np.isfinite(d["ang_sor"]) & np.isfinite(d["sig_dir"])
    for name, key, err, unit_, sc in (("방향", "sig_dir", "ang_sor", "deg", 1.0), ("옆 위치", "sig_lat", "lat_sor", "mm", 1000.0)):
        s, e = d[key][ok] * sc, d[err][ok] * sc
        rk = lambda v: np.argsort(np.argsort(v))
        order = np.argsort(s)
        parts = [f"가장 확실하다고 한 {p} %: {np.median(e[order[:int(len(e) * p / 100)]]):.2f}" for p in (25, 50, 100)]
        print(f"    {name}: 불확실도와 오차의 순위 상관 {np.corrcoef(rk(s), rk(e))[0, 1]:+.2f}.  오차 중앙값 ({unit_}) — " + ", ".join(parts) + f".  불확실도 중앙값 {np.nanmedian(s):.2f} {unit_}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--objects", default=",".join(map(str, SYMMETRIC)))
    ap.add_argument("--step", type=int, default=2, help="영상을 몇 장마다 쓸지 (방위 5 deg 간격으로 찍힌 것)")
    ap.add_argument("--gt-mask", action="store_true", help="확인용: SAM mask 대신 T-LESS 의 참값 mask")
    ap.add_argument("--procs", type=int, default=11)
    ap.add_argument("--summary-only", action="store_true")
    a = ap.parse_args()
    if not a.summary_only:
        jobs = [(int(o), a.step, a.gt_mask) for o in a.objects.split(",")]
        with Pool(min(a.procs, len(jobs))) as pool:
            rec = sum(pool.map(job, jobs, chunksize=1), [])
        np.savez(a.out, **{k: np.array([r[k] for r in rec]) for k in rec[0]})
        print("saved", a.out, len(rec))
    summarize(a.out)
