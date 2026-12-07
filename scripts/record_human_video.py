#!/usr/bin/env python3
"""
사람이 맨손으로 작업하는 영상을 녹화한다 (로봇 없음) — "사람 영상 → 로봇 교시 데이터" 변환을 시험할 재료

    python scripts/record_human_video.py utter_leg_screw              # 60 초 녹화
    python scripts/record_human_video.py utter_leg_screw --sec 90
    python scripts/record_human_video.py utter_leg_screw --note "다리 1 개, 오른손으로 돌림"

왜: 최종 목표는 유튜브 같은 임의 영상에서 교시 데이터를 만드는 것이다 (2026-11-30).
    그 전 단계로, 같은 작업을 사람이 직접 하는 영상을 우리 카메라로 찍어 변환 → 실제 로봇 재생까지 확인한다.
    변환 모델은 RGB 만 쓴다. 같이 저장하는 depth 는 RGB 로 추정한 값이 맞는지 재는 정답으로만 쓴다.

저장 (human_videos/<task>/episode_XXXXXX/, Git 추적 안 함)
    rgb/000000.jpg      컬러 848x480
    depth/000000.png    depth 16 bit, 컬러에 정렬 (m = 값 x meta 의 depth_scale)
    t.npy               프레임 시각 (초, 첫 프레임 = 0)
    meta.json           카메라 내부 파라미터, depth_scale, fps, 메모

로봇에는 연결하지 않는다 (CAN, piper_sdk 를 쓰지 않음). 메인 카메라 (human_tracker.MAIN_CAMERA_SERIAL) 만 연다.
끝내기: --sec 이 지나면 스스로 끝난다. 일찍 끝내려면 Ctrl+C (그때까지 찍은 것은 저장됨).
"""

import argparse
import json
import os
import queue
import sys
import threading
import time

import cv2
import numpy as np
import pyrealsense2 as rs

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from human_tracker import MAIN_CAMERA_SERIAL      # noqa: E402

ROOT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "human_videos")
WIDTH, HEIGHT, FPS = 848, 480, 60                 # teleop 의 메인 카메라 설정과 같음
COUNTDOWN_SEC = 5.0                               # 녹화 전 준비 시간 (화면에 숫자 표시)
JPEG_QUALITY = 92


def next_episode_dir(task):

    d = os.path.join(ROOT, task)
    os.makedirs(d, exist_ok=True)
    n = [int(x.split("_")[1]) for x in os.listdir(d) if x.startswith("episode_")]
    ep = os.path.join(d, f"episode_{(max(n) + 1 if n else 0):06d}")
    os.makedirs(os.path.join(ep, "rgb"))
    os.makedirs(os.path.join(ep, "depth"))
    return ep


def writer_loop(q):

    while True:
        item = q.get()
        if item is None:
            return
        path, img, params = item
        cv2.imwrite(path, img, params)


def main():

    ap = argparse.ArgumentParser()
    ap.add_argument("task", help="작업 이름 (폴더 이름으로 씀). 예: utter_leg_screw")
    ap.add_argument("--sec", type=float, default=60.0, help="녹화 길이 (초)")
    ap.add_argument("--note", default="", help="meta.json 에 남길 메모")
    ap.add_argument("--no-preview", action="store_true", help="미리보기 창 없이 녹화")
    args = ap.parse_args()

    cfg = rs.config()
    cfg.enable_device(MAIN_CAMERA_SERIAL)
    cfg.enable_stream(rs.stream.color, WIDTH, HEIGHT, rs.format.bgr8, FPS)
    cfg.enable_stream(rs.stream.depth, WIDTH, HEIGHT, rs.format.z16, FPS)
    pipe = rs.pipeline()
    profile = pipe.start(cfg)
    align = rs.align(rs.stream.color)
    intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
    depth_scale = profile.get_device().first_depth_sensor().get_depth_scale()

    ep = None
    q = queue.Queue(maxsize=600)
    th = threading.Thread(target=writer_loop, args=(q,), daemon=True)
    th.start()
    ts, dropped = [], 0
    t_start = time.time()
    print(f"카메라 열림 ({MAIN_CAMERA_SERIAL}). {COUNTDOWN_SEC:.0f} 초 뒤 녹화 시작, {args.sec:.0f} 초 동안. 일찍 끝내려면 Ctrl+C")

    try:
        while True:
            frames = align.process(pipe.wait_for_frames())
            c, d = frames.get_color_frame(), frames.get_depth_frame()
            if not c or not d:
                continue
            color, depth = np.asanyarray(c.get_data()), np.asanyarray(d.get_data())
            now = time.time() - t_start
            rec = now >= COUNTDOWN_SEC

            if rec:
                if ep is None:
                    ep = next_episode_dir(args.task)
                    t_rec0 = c.get_timestamp() / 1000.0
                    print(f"녹화 시작 → {ep}")
                i = len(ts)
                try:
                    q.put_nowait((os.path.join(ep, "rgb", f"{i:06d}.jpg"), color.copy(), [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY]))
                    q.put_nowait((os.path.join(ep, "depth", f"{i:06d}.png"), depth.copy(), []))
                    ts.append(c.get_timestamp() / 1000.0 - t_rec0)
                except queue.Full:
                    dropped += 1
                if now - COUNTDOWN_SEC >= args.sec:
                    break

            if not args.no_preview:
                view = color.copy()
                if rec:
                    cv2.circle(view, (24, 24), 9, (0, 0, 255), -1)
                    cv2.putText(view, f"REC {now - COUNTDOWN_SEC:5.1f} / {args.sec:.0f} s", (42, 31), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
                else:
                    cv2.putText(view, f"{COUNTDOWN_SEC - now:.0f}", (WIDTH // 2 - 20, HEIGHT // 2), cv2.FONT_HERSHEY_SIMPLEX, 3.0, (0, 255, 255), 5)
                cv2.imshow("record_human_video", view)
                cv2.waitKey(1)
    except KeyboardInterrupt:
        print("\nCtrl+C — 여기까지 저장합니다.")
    finally:
        pipe.stop()
        q.put(None)
        th.join()
        cv2.destroyAllWindows()

    if ep is None or not ts:
        print("녹화된 프레임이 없습니다.")
        return
    np.save(os.path.join(ep, "t.npy"), np.asarray(ts))
    dur = ts[-1] - ts[0] if len(ts) > 1 else 0.0
    meta = dict(task=args.task, note=args.note, n_frames=len(ts), duration_s=round(dur, 3),
                mean_fps=round((len(ts) - 1) / dur, 2) if dur > 0 else 0.0, dropped_frames=dropped,
                camera_serial=MAIN_CAMERA_SERIAL, width=WIDTH, height=HEIGHT, fps_setting=FPS,
                fx=intr.fx, fy=intr.fy, cx=intr.ppx, cy=intr.ppy, depth_scale=depth_scale,
                depth="16 bit PNG, aligned to color. metres = value * depth_scale. 변환 모델의 입력이 아니라 정답 비교용",
                recorded_at=time.strftime("%Y-%m-%d %H:%M:%S"))
    with open(os.path.join(ep, "meta.json"), "w") as f:
        json.dump(meta, f, indent=2, ensure_ascii=False)
    print(f"저장: {ep}  ({len(ts)} 프레임, {dur:.1f} 초, 평균 {meta['mean_fps']} fps, 버린 프레임 {dropped})")


if __name__ == "__main__":
    main()
