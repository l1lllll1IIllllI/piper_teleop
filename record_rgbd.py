"""
RGB-D 원본 녹화 (로봇 없이, 카메라만 필요)

    python record_rgbd.py                    # SPACE 로 시작/정지, q 로 종료
    python record_rgbd.py --seconds 20       # 시작하자마자 20 초 녹화하고 종료
    python record_rgbd.py --lossless         # 컬러도 PNG (용량 약 5 배)

로봇에는 연결하지 않고 어떤 명령도 보내지 않는다.
저장 위치: teleop_logs/rgbd_<시각>[_<이름>]/  → replay_rgbd.py 로 다시 처리

화면
    k : 어깨 선으로 사람 정면 방향 보정 (teleop.py 의 k 와 같은 보정. 보정 시점이 기록에 남음)
"""

import argparse
import os
import time

import cv2

from human_tracker import HumanTracker
from rgbd_io import RgbdRecorder


def main():

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--name", default="", help="폴더 이름 뒤에 붙일 설명 (예: static_1m, slow_reach)")
    ap.add_argument("--seconds", type=float, default=0.0, help="0 보다 크면 바로 시작해서 이 시간만큼 녹화하고 종료")
    ap.add_argument("--lossless", action="store_true", help="컬러를 PNG 로 저장 (기본 JPEG 품질 95)")
    ap.add_argument("--out", default="teleop_logs")
    ap.add_argument("--camera-pitch", type=float, default=None, help="카메라 기울기 deg (기본: IMU 자동)")
    ap.add_argument("--res", default="auto", choices=["auto", "848x480", "640x480"])
    ap.add_argument("--depth-preset", default="medium_density")
    ap.add_argument("--no-track", action="store_true", help="MediaPipe 추정을 돌리지 않고 영상만 받음 (녹화 fps 를 높이려면)")
    args = ap.parse_args()

    tracker = HumanTracker(
        resolution=None if args.res == "auto" else tuple(int(v) for v in args.res.split("x")),
        camera_pitch_deg=args.camera_pitch,
        depth_preset=args.depth_preset,
    )

    rec = None
    t_start = None

    def start():
        nonlocal rec, t_start
        name = "rgbd_" + time.strftime("%Y%m%d_%H%M%S") + (f"_{args.name}" if args.name else "")
        rec = RgbdRecorder(os.path.join(args.out, name), dict(tracker.record_meta(), name=args.name),
                           lossless=args.lossless)
        t_start = time.perf_counter()
        print("녹화 시작:", rec.dir)

    def stop():
        nonlocal rec
        n, dropped = rec.close()
        dur = time.perf_counter() - t_start
        print(f"녹화 종료: {n} 프레임 / {dur:.1f} s ({n / max(dur, 1e-6):.1f} fps), 누락 {dropped} → {rec.dir}")
        rec = None

    if args.seconds > 0:
        start()

    try:
        while True:
            fr = tracker.grab()
            if rec is not None:
                rec.write(fr, C=tracker.C)

            if args.no_track:
                img, states = fr.color, {}
            else:
                img, states = tracker.process(fr)
                img = img.copy()
                tracker.draw(img, states)              # 영상 위에 직접 그림 (돌려주는 값 없음)

            label = "REC" if rec is not None else "SPACE: record   k: body yaw   q: quit"
            cv2.putText(img, label, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (0, 0, 255) if rec is not None else (255, 255, 255), 2, cv2.LINE_AA)
            cv2.imshow("record_rgbd", img)
            key = cv2.waitKey(1) & 0xFF

            if key in (ord("q"), 27):
                break
            if key == ord(" ") and args.seconds <= 0:
                stop() if rec is not None else start()
            if key == ord("k") and not args.no_track:
                yaw = tracker.calibrate_body(tracker.shoulders())
                print("어깨 선 보정:", "실패 (양 어깨가 보여야 함)" if yaw is None else f"{yaw:+.1f} deg")
            if rec is not None and args.seconds > 0 and time.perf_counter() - t_start >= args.seconds:
                break
    finally:
        if rec is not None:
            stop()
        tracker.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
