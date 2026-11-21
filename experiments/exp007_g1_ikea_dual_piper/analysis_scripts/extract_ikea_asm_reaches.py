"""IKEA-ASM 사람 조립 영상에서 '다리를 구멍으로 가져가 맞추는' 손 궤적을 잘라 낸다 (exp007, 2026-11-17).

두 번째 사람 데이터: 우리 teleop 기록 (extract_human_reaches.py, 31개) 은 사람 손 → 원본 teleop → 로봇 명령 궤적이고,
여기서는 맨손으로 실제 가구를 조립하는 사람의 손목 궤적이다 (지연·추적기 필터 없음, 대신 영상 키포인트 잡음).

입력 (모두 IKEA-ASM 원본, ~/Downloads/woo/IKEA_ASM 의 zip 을 그대로 읽음 — 압축 해제 불필요):
  - action_annotations/gt_segments.json : 행동 구간 (프레임, 25 fps)
  - pose_annotations: dev3 의 프레임별 2D 자세 (keypoint_rcnn, COCO 17점) + 드문 3D 자세 정답 (cm, 색 카메라 좌표)
구간: 'pick up leg' 끝 − 0.3 s 부터 바로 뒤의 'align leg screw with table thread' 끝 (= 돌리기 시작, 다리가 구멍에 맞음) + 0.4 s.
      i_stop = align 끝, 끝점 = align 끝부터 0.4 s 평균. 손 = 이 구간 이동 경로가 긴 쪽 손목.
mm 환산 (근사 ⚠️): 2D 손목 픽셀 × (그 영상의 3D 정답에서 가장 가까운 프레임의 같은 손목 깊이 Z / 색 카메라 초점거리 1081.37 px).
      영상 평면 안의 움직임만 잡힌다 (x = 오른쪽, z = 위, 깊이 방향 y = 0). depth 동영상은 손실 압축 8비트라 정답 3D 와 상관 0.35 로 거리 복원 불가 → 쓰지 않음.
      ReplayOperator 는 궤적의 시작→끝 현을 실제 시작→조준 방향으로 돌려 쓰므로, 평면 궤적이어도 속도·멈칫거림·떨림 모양은 유지된다.
평활: 결측·낮은 점수 (< 2) 보간 → 중앙값 5프레임 → Savitzky–Golay (9프레임 = 0.36 s, 2차) → 25 → 30 Hz 선형 보간.

    ~/casil_env/bin/python extract_ikea_asm_reaches.py --out results/exp007/human_reaches_ikea_asm_v1.npz
"""
import argparse
import json
import multiprocessing as mp
import os
import zipfile

import numpy as np
from scipy.signal import medfilt, savgol_filter

SRC = os.path.expanduser("~/Downloads/woo/IKEA_ASM/pose_annotations-007.zip")
SEG = os.path.expanduser("~/casil/datasets/public/ikea_asm/action_annotations/gt_segments.json")
FURN = ("Lack_Side_Table", "Lack_Coffee_Table", "Lack_TV_Bench")
FIN, FOUT = 25.0, 30.0
FC, CX, CY = 1081.37, 959.5, 539.5          # dev3 색 카메라 (Calibration/*/dev3/ColorIns.txt)
PRE_S, HOLD_S = 0.3, 0.4
MIN_DISP, MIN_DUR = 0.030, 0.4
WR = (9, 10)                                # COCO 왼·오른 손목
_Z = {}


def zf():
    if "z" not in _Z:
        _Z["z"] = zipfile.ZipFile(SRC)
        _Z["names"] = set(_Z["z"].namelist())
    return _Z["z"], _Z["names"]


def kp(video, f):
    z, names = zf()
    n = f"{video}/dev3/predictions/pose2d/keypoint_rcnn/scan_video_{f:012d}_keypoints.json"
    if n not in names:
        return None
    p = json.loads(z.read(n)).get("people") or []
    if not p:
        return None
    k = np.array(p[0]["pose_keypoints_2d"], float).reshape(-1, 3)
    return k[list(WR)]


def gt3d(video):
    z, names = zf()
    pre = f"{video}/dev3/pose3d/"
    out = {}
    for n in names:
        if n.startswith(pre) and n.endswith(".json"):
            P = np.array(json.loads(z.read(n))["pose_keypoints_3d"], float).reshape(-1, 4)
            out[int(n[len(pre):-5])] = P[list(WR), 2]          # 손목 깊이 Z (cm)
    return out


def clean(xy, sc):
    ok = (sc >= 2.0) & np.isfinite(xy).all(1)
    if ok.sum() < 8:
        return None
    t = np.arange(len(xy))
    xy = np.stack([np.interp(t, t[ok], xy[ok, i]) for i in range(2)], 1)
    xy = np.stack([medfilt(xy[:, i], 5) for i in range(2)], 1)
    w = min(9, len(xy) // 2 * 2 - 1)
    return np.stack([savgol_filter(xy[:, i], w, 2) for i in range(2)], 1) if w >= 5 else xy


def one(video):
    db = json.load(open(SEG))["database"][video]["annotation"]
    Zgt = gt3d(video)
    out = []
    for i, a in enumerate(db):
        if a["label"] != "align leg screw with table thread" or i == 0 or db[i - 1]["label"] != "pick up leg":
            continue
        f_up, f_end = db[i - 1]["segment"][1], a["segment"][1]
        f0, f1 = max(int(f_up - PRE_S * FIN), 0), int(f_end + HOLD_S * FIN) + 1
        K = [kp(video, f) for f in range(f0, f1)]
        if sum(k is not None for k in K) < 0.8 * len(K):
            continue
        K = np.array([k if k is not None else np.full((2, 3), np.nan) for k in K])
        best = None
        for h in range(2):
            xy = clean(K[:, h, :2], np.nan_to_num(K[:, h, 2]))
            if xy is None:
                continue
            L = np.linalg.norm(np.diff(xy, axis=0), axis=1).sum()
            if best is None or L > best[0]:
                best = (L, h, xy)
        if best is None or not Zgt:
            continue
        _, h, xy = best
        fg = min(Zgt, key=lambda g: abs(g - (f0 + f1) / 2))
        Zm = float(Zgt[fg][h]) * 10.0                      # mm
        if not 1000 < Zm < 4500:
            continue
        s = Zm / FC / 1000.0                               # m / px
        p25 = np.c_[(xy[:, 0] - CX) * s, np.zeros(len(xy)), -(xy[:, 1] - CY) * s]
        t25 = np.arange(len(p25)) / FIN
        t30 = np.arange(0, t25[-1] + 1e-9, 1 / FOUT)
        p = np.stack([np.interp(t30, t25, p25[:, j]) for j in range(3)], 1)
        i_stop = int(round((f_end - f0) / FIN * FOUT))
        hold = int(round(HOLD_S * FOUT))
        if i_stop + 1 >= len(p):
            continue
        end = p[i_stop:min(i_stop + hold, len(p))].mean(0)
        tr = p - end
        i_start = int(round((f_up - f0) / FIN * FOUT))
        v = np.r_[0.0, np.linalg.norm(np.diff(p, axis=0), axis=1) * FOUT]
        seg_v = v[max(i_start, 1):i_stop + 1]
        disp = float(np.linalg.norm(tr[max(i_start, 0)]))
        dur = (i_stop - i_start) / FOUT
        if disp < MIN_DISP or dur < MIN_DUR or not len(seg_v):
            continue
        out.append((tr, dict(src=video, f_pickup_end=int(f_up), f_align_end=int(f_end), hand="left" if h == 0 else "right", Z_mm=Zm, gt_frame=int(fg),
                             n=len(tr), i_start=i_start, i_stop=i_stop, disp_mm=1000 * disp, dz_mm=float(-1000 * tr[i_start, 2]), dur_s=float(dur),
                             v_peak_mm_s=float(1000 * seg_v.max()), v_mean_mm_s=float(1000 * seg_v.mean()),
                             jitter_after_mm=float(1000 * np.sqrt(np.mean(np.sum(tr[i_stop:] ** 2, 1)))))))
    return video, out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--workers", type=int, default=16)
    a = ap.parse_args()
    db = json.load(open(SEG))["database"]
    vids = sorted(v for v in db if v.split("/")[0] in FURN)
    trajs, meta, nv = [], [], 0
    with mp.get_context("fork").Pool(a.workers) as pool:
        for v, res in pool.imap_unordered(one, vids, chunksize=2):
            nv += 1
            for tr, m in res:
                trajs.append(tr); meta.append(m)
    order = sorted(range(len(meta)), key=lambda i: (meta[i]["src"], meta[i]["f_align_end"]))
    trajs, meta = [trajs[i] for i in order], [meta[i] for i in order]
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    np.savez(a.out, trajs=np.array(trajs, dtype=object), meta=json.dumps(meta, ensure_ascii=False))
    q = lambda k: np.percentile([m[k] for m in meta], [10, 50, 90]).round(1).tolist()
    print(json.dumps(dict(videos=nv, n=len(meta), by_furniture={f: sum(m["src"].startswith(f) for m in meta) for f in FURN},
                          disp_mm=q("disp_mm"), dur_s=q("dur_s"), v_mean_mm_s=q("v_mean_mm_s"), v_peak_mm_s=q("v_peak_mm_s"),
                          jitter_after_mm=q("jitter_after_mm"), Z_mm=q("Z_mm")), ensure_ascii=False))
    print("saved", a.out)


if __name__ == "__main__":
    main()
