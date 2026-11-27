"""
RGB-D 기록의 Offline Replay (카메라와 로봇 없이)

    python replay_rgbd.py teleop_logs/rgbd_20261125_101500_static_1m
    python replay_rgbd.py <기록 폴더> --palm plane --tag plane      # 설정을 바꿔 같은 영상으로 비교
    python replay_rgbd.py <기록 폴더> --show                        # 추정 결과를 화면으로 확인

기록 폴더의 영상을 HumanTracker 에 그대로 다시 넣는다. 필터에 들어가는 시각은 녹화 때의 host 시각이므로
녹화 때와 같은 조건으로 추정이 재현된다 (MediaPipe 자체의 미세한 비결정성은 남을 수 있음).

출력 (기록 폴더 안)
    replay_<tag>.csv    프레임 × 손마다: 유효 여부, 손바닥 위치 (body frame, m), 손 방향 (회전벡터, rad), grip, 메시지
    replay_<tag>.json   요약 지표 (아래)

요약 지표의 뜻
    valid_pct           손을 찾은 프레임 비율 (%)
    lost_events         찾다가 놓친 횟수, longest_lost_frames: 가장 길게 놓친 프레임 수
    palm_step_mm        연속 유효 프레임 사이 손바닥 이동 거리의 RMS / 95 백분위 (mm). 손을 멈춘 기록이면 정지 Jitter 의 지표
    palm_std_mm         손바닥 위치의 축별 표준편차 (mm). 손을 멈춘 기록에서만 의미가 있음
    rot_step_deg        연속 유효 프레임 사이 손 방향 변화의 RMS / 95 백분위 (deg)
    proc_ms             프레임당 추정 계산 시간 (ms) — 이 PC 에서 다시 잰 값
    fps_recorded        녹화 때의 프레임 간격에서 구한 fps
    cam_to_host_ms      촬영 → host 수신 지연 (ms). 카메라 timestamp 가 host 시계와 같은 축일 때만 계산
"""

import argparse
import csv
import json
import os

import cv2
import numpy as np

from human_tracker import HumanTracker, so3_log
from rgbd_io import ReplaySource


def pct(x, q):
    return float(np.percentile(x, q)) if len(x) else None


def rms(x):
    return float(np.sqrt(np.mean(np.square(x)))) if len(x) else None


def summarize(rows, sides, frames, proc_ms):

    out = dict(n_frames=len(frames))

    t = np.array([f["t"] for f in frames])
    if len(t) > 1:
        out["fps_recorded"] = float(1.0 / np.median(np.diff(t)))
        out["frame_dt_ms_p95"] = pct(np.diff(t) * 1e3, 95)
    out["proc_ms"] = dict(median=pct(proc_ms, 50), p95=pct(proc_ms, 95))

    lag = [f["t_wall"] * 1e3 - f["t_cam_ms"] for f in frames
           if f["ts_domain"] in ("global_time", "system_time") and np.isfinite(f["t_cam_ms"])]
    out["cam_to_host_ms"] = dict(median=pct(lag, 50), p95=pct(lag, 95), n=len(lag))

    for side in sides:
        r = [x for x in rows if x["side"] == side]
        valid = np.array([x["valid"] for x in r], dtype=bool)
        s = dict(valid_pct=float(100.0 * valid.mean()) if len(valid) else None)

        lost, longest, run = 0, 0, 0
        for k, v in enumerate(valid):
            if not v:
                run += 1
                if k > 0 and valid[k - 1]:
                    lost += 1
            else:
                longest, run = max(longest, run), 0
        s["lost_events"], s["longest_lost_frames"] = lost, max(longest, run)

        steps, rsteps, palms = [], [], []
        for a, b in zip(r[:-1], r[1:]):
            if a["valid"] and b["valid"]:
                steps.append(np.linalg.norm(b["palm"] - a["palm"]) * 1e3)
                rsteps.append(np.degrees(np.linalg.norm(so3_log(a["R"].T @ b["R"]))))
        palms = np.array([x["palm"] for x in r if x["valid"]])

        s["palm_step_mm"] = dict(rms=rms(steps), p95=pct(steps, 95))
        s["rot_step_deg"] = dict(rms=rms(rsteps), p95=pct(rsteps, 95))
        s["palm_std_mm"] = (palms.std(axis=0) * 1e3).tolist() if len(palms) > 1 else None
        out[side] = s

    return out


def run(rec_dir, tag="baseline", palm="region", show=False, limit=0, hand_model=None):

    src = ReplaySource(rec_dir)
    tracker = HumanTracker(source=src, palm_method=palm, hand_model=hand_model)
    sides = tracker.sides

    rows, frames, proc_ms = [], [], []
    csv_path = os.path.join(rec_dir, f"replay_{tag}.csv")

    with open(csv_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["idx", "t", "side", "valid", "palm_x", "palm_y", "palm_z", "rx", "ry", "rz", "grip_ratio",
                    "n_pts", "msg"])
        try:
            while True:
                fr = tracker.grab()
                if fr is None or (limit and len(frames) >= limit):
                    break
                img, states = tracker.process(fr)
                frames.append(dict(t=fr.t, t_wall=fr.t_wall, t_cam_ms=fr.t_cam_ms, ts_domain=fr.ts_domain))
                proc_ms.append(tracker.proc_ms)

                for side in sides:
                    st = states[side]
                    ok = bool(st.hand_valid)
                    palm_v = np.array(st.palm, dtype=float) if ok else np.full(3, np.nan)
                    R = np.array(st.R_hand, dtype=float) if ok else np.eye(3)
                    rv = so3_log(R) if ok else np.full(3, np.nan)
                    rows.append(dict(side=side, valid=ok, palm=palm_v, R=R))
                    w.writerow([fr.idx, f"{fr.t:.6f}", side, int(ok)]
                               + [f"{v:.5f}" for v in palm_v] + [f"{v:.5f}" for v in rv]
                               + [f"{st.grip_ratio:.3f}" if ok and st.grip_ratio is not None else "",
                                  st.extra.get("n_pts", ""), st.msg])

                if show:
                    view = img.copy()
                    tracker.draw(view, states)
                    cv2.imshow("replay_rgbd", view)
                    if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                        break
        finally:
            tracker.close()
            if show:
                cv2.destroyAllWindows()

    summary = summarize(rows, sides, frames, proc_ms)
    summary.update(recording=os.path.abspath(rec_dir), tag=tag, palm_method=palm,
                   color_format=src.meta.get("color_format"), n_dropped_at_record=src.meta.get("n_dropped"))
    with open(os.path.join(rec_dir, f"replay_{tag}.json"), "w") as f:
        json.dump(summary, f, indent=2, ensure_ascii=False)

    return summary, csv_path


def main():

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recording", help="기록 폴더 (teleop_logs/rgbd_...)")
    ap.add_argument("--tag", default="baseline", help="출력 파일 이름에 붙일 표시")
    ap.add_argument("--palm", choices=["region", "plane", "patch"], default="region", help="손바닥 depth 방식")
    ap.add_argument("--show", action="store_true", help="추정 결과를 화면에 표시")
    ap.add_argument("--limit", type=int, default=0, help="앞에서 이 프레임 수만 처리 (0 = 전부)")
    args = ap.parse_args()

    summary, csv_path = run(args.recording, args.tag, args.palm, args.show, args.limit)
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    print("프레임별 결과:", csv_path)


if __name__ == "__main__":
    main()
