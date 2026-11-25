#!/usr/bin/env python3
"""
RealSense 카메라 점검 (읽기만 함, 로봇과 무관)

    ~/teleop_env/bin/python scripts/check_camera.py

확인하는 것
    1. 연결된 RealSense 장치: 모델, serial, firmware, USB 종류 (USB 3 이어야 848x480 @ 30 fps)
    2. 컬러 + depth 스트림을 몇 초 받아 실제 fps 와 프레임 누락
    3. timestamp domain (global_time / system_time 이면 host 시계와 같은 축 → Latency 계산 가능)
    4. 컬러 intrinsics, depth scale
    5. depth 유효 픽셀 비율 (0.25 ~ 2.5 m)
    6. IMU 로 잰 카메라 기울기 (D435i 만 해당)
"""

import argparse
import sys
import time

import numpy as np


def main():

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seconds", type=float, default=3.0)
    ap.add_argument("--res", default="848x480")
    ap.add_argument("--fps", type=int, default=30)
    args = ap.parse_args()

    import pyrealsense2 as rs

    devs = rs.context().query_devices()
    if len(devs) == 0:
        print("[NOT FOUND] RealSense 장치가 없음 → 케이블, USB 3 포트, udev 규칙 확인")
        return 1

    def info(d, key):
        return d.get_info(key) if d.supports(key) else "?"

    for d in devs:
        usb = info(d, rs.camera_info.usb_type_descriptor)
        print(f"1. {info(d, rs.camera_info.name)}  serial {info(d, rs.camera_info.serial_number)}  "
              f"firmware {info(d, rs.camera_info.firmware_version)}  USB {usb}"
              + ("" if usb.startswith("3") else "  [주의] USB 3 가 아님 → 해상도와 fps 제한"))
        has_imu = any(p.stream_type() == rs.stream.accel for s in d.query_sensors() for p in s.get_stream_profiles())
        print(f"   IMU: {'있음' if has_imu else '없음 (D435i 가 아니면 기울기를 --camera-pitch 로 직접 지정)'}")

    w, h = (int(v) for v in args.res.split("x"))
    pipe, cfg = rs.pipeline(), rs.config()
    cfg.enable_stream(rs.stream.color, w, h, rs.format.bgr8, args.fps)
    cfg.enable_stream(rs.stream.depth, w, h, rs.format.z16, args.fps)
    try:
        profile = pipe.start(cfg)
    except RuntimeError as exc:
        print(f"[FAIL] {w}x{h} @ {args.fps} 스트림을 열 수 없음: {exc}")
        print("       USB 2 연결이면 --res 640x480 으로 다시 시도")
        return 1

    align = rs.align(rs.stream.color)
    scale = profile.get_device().first_depth_sensor().get_depth_scale()
    intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()

    stamps, numbers, lags, valid, domain = [], [], [], [], ""
    try:
        for _ in range(15):                       # 자동 노출이 안정될 때까지 버림
            pipe.wait_for_frames()
        t0 = time.time()
        while time.time() - t0 < args.seconds:
            frames = align.process(pipe.wait_for_frames())
            t_wall = time.time()
            c, d = frames.get_color_frame(), frames.get_depth_frame()
            domain = str(c.get_frame_timestamp_domain()).split(".")[-1]
            stamps.append(c.get_timestamp())
            numbers.append(c.get_frame_number())
            lags.append(t_wall * 1e3 - c.get_timestamp())
            z = np.asanyarray(d.get_data()).astype(np.float32) * scale
            valid.append(float(np.mean((z > 0.25) & (z < 2.5))))
    finally:
        pipe.stop()

    dt = np.diff(stamps)
    missed = int(np.sum(np.diff(numbers) - 1))
    print(f"2. {w}x{h}: {len(stamps)} 프레임 / {args.seconds:.0f} s → {1000.0 / np.median(dt):.1f} fps "
          f"(간격 중앙값 {np.median(dt):.1f} ms, 최대 {dt.max():.1f} ms), 프레임 번호 누락 {missed}")
    print(f"3. timestamp domain: {domain}")
    if domain in ("global_time", "system_time"):
        print(f"   촬영 → host 수신 지연: 중앙값 {np.median(lags):.1f} ms, 95 백분위 {np.percentile(lags, 95):.1f} ms")
    else:
        print("   [주의] 카메라 내부 시계 → host 시각과 직접 뺄 수 없음 (Latency 는 다른 방법으로 재야 함)")
    print(f"4. intrinsics: fx {intr.fx:.1f} fy {intr.fy:.1f} ppx {intr.ppx:.1f} ppy {intr.ppy:.1f} "
          f"model {str(intr.model).split('.')[-1]}, depth scale {scale} m")
    print(f"5. depth 유효 픽셀 (0.25~2.5 m): 평균 {100 * np.mean(valid):.0f} %")

    try:
        pipe2, cfg2 = rs.pipeline(), rs.config()
        cfg2.enable_stream(rs.stream.accel)
        pipe2.start(cfg2)
        acc = []
        t0 = time.time()
        while time.time() - t0 < 0.5:
            for f in pipe2.wait_for_frames(1000):
                if f.is_motion_frame():
                    m = f.as_motion_frame().get_motion_data()
                    acc.append([m.x, m.y, m.z])
        pipe2.stop()
        a = np.mean(acc, axis=0)
        up = a / np.linalg.norm(a)
        pitch = np.degrees(np.arctan2(-up[2], -up[1]))
        roll = np.degrees(np.arctan2(up[0], np.hypot(up[1], up[2])))
        print(f"6. IMU: |a| = {np.linalg.norm(a):.2f} m/s², 아래로 {pitch:.1f} deg, 옆으로 {roll:.1f} deg")
    except Exception as exc:                      # IMU 가 없거나 권한이 없을 때
        print(f"6. IMU 를 읽지 못함 ({str(exc)[:60]})")

    return 0


if __name__ == "__main__":
    sys.exit(main())
