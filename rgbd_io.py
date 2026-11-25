"""
RGB-D 원본 기록과 재생 (Offline Replay / Benchmark 용)

기록 폴더 구조
    meta.json      카메라 intrinsics, depth_scale, 해상도, 카메라→body 회전 C, 기록 조건, 끝날 때 프레임 수/누락 수
    frames.csv     프레임마다 한 줄: idx, t, t_wall, t_cam_ms, ts_domain, frame_no
    events.jsonl   기록 중 바뀐 것 (어깨 선 보정으로 C 가 바뀐 프레임 등)
    color/000000.jpg (또는 .png)   BGR 8 bit. 기본 JPEG 품질 95, lossless=True 면 PNG
    depth/000000.png               컬러에 정렬된 depth, 16 bit 원본값 (× depth_scale = m). 무손실

시각 3 종
    t         host 의 time.perf_counter() (s). 프레임을 받은 직후. 필터와 제어가 쓰는 시각 → 재생 때 그대로 넣으면 필터 동작이 같아짐
    t_wall    host 의 time.time() (s, epoch)
    t_cam_ms  RealSense frame timestamp (ms). ts_domain 이 global_time / system_time 이면 host epoch 와 같은 축이라
              (t_wall·1000 − t_cam_ms) 가 "촬영 → host 수신" 지연. hardware_clock 이면 카메라 내부 시계라 직접 뺄 수 없음

디스크 쓰기는 별도 스레드에서 한다. 대기열이 가득 차면 그 프레임은 버리고 누락 수를 센다 (제어 루프를 막지 않기 위해).
"""

import csv
import json
import os
import queue
import threading
import time
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class Frame:
    color: np.ndarray               # (H, W, 3) BGR uint8
    depth_raw: np.ndarray           # (H, W) uint16, 컬러에 정렬됨
    t: float                        # host perf_counter (s)
    t_wall: float = 0.0             # host epoch (s)
    t_cam_ms: float = float("nan")  # 카메라 timestamp (ms)
    ts_domain: str = ""
    frame_no: int = -1


def intrinsics_to_dict(intr):
    return dict(width=intr.width, height=intr.height, fx=intr.fx, fy=intr.fy, ppx=intr.ppx, ppy=intr.ppy,
                model=str(intr.model).split(".")[-1], coeffs=[float(c) for c in intr.coeffs])


def intrinsics_from_dict(d):
    """기록된 값으로 rs.intrinsics 를 다시 만든다 (deprojection 함수가 같은 객체를 받도록)"""

    import pyrealsense2 as rs

    intr = rs.intrinsics()
    intr.width, intr.height = int(d["width"]), int(d["height"])
    intr.fx, intr.fy, intr.ppx, intr.ppy = float(d["fx"]), float(d["fy"]), float(d["ppx"]), float(d["ppy"])
    intr.model = getattr(rs.distortion, d.get("model", "none"), rs.distortion.none)
    intr.coeffs = [float(c) for c in d.get("coeffs", [0.0] * 5)]
    return intr


# ============================================================
# RECORD
# ============================================================

class RgbdRecorder:

    FIELDS = ["idx", "t", "t_wall", "t_cam_ms", "ts_domain", "frame_no"]

    def __init__(self, out_dir, meta, lossless=False, jpeg_quality=95, queue_size=120):

        self.dir = out_dir
        os.makedirs(os.path.join(out_dir, "color"), exist_ok=True)
        os.makedirs(os.path.join(out_dir, "depth"), exist_ok=True)

        self.ext = "png" if lossless else "jpg"
        self.jpeg_quality = int(jpeg_quality)
        self.meta = dict(meta, color_format=self.ext, jpeg_quality=None if lossless else self.jpeg_quality,
                         started_wall=time.time(), format_version=1)
        self._write_meta()

        self._csv_file = open(os.path.join(out_dir, "frames.csv"), "w", newline="")
        self._csv = csv.writer(self._csv_file)
        self._csv.writerow(self.FIELDS)
        self._events = open(os.path.join(out_dir, "events.jsonl"), "w")

        self.n_written = 0
        self.n_dropped = 0
        self._idx = 0
        self._C = None
        self._q = queue.Queue(maxsize=queue_size)
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _write_meta(self):

        with open(os.path.join(self.dir, "meta.json"), "w") as f:
            json.dump(self.meta, f, indent=2, ensure_ascii=False)

    def write(self, frame, C=None):
        """프레임 하나를 대기열에 넣는다. C (카메라→body 3x3) 가 직전과 다르면 events 에 남긴다. 누락되면 False"""

        if C is not None and (self._C is None or not np.allclose(C, self._C)):
            self._C = np.array(C, dtype=float)
            self.event("C", C=self._C.tolist())

        try:
            # 다음 프레임에서 카메라 버퍼가 재사용될 수 있으므로 복사해서 넘김
            self._q.put_nowait((self._idx, frame.color.copy(), frame.depth_raw.copy(), frame))
        except queue.Full:
            self.n_dropped += 1
            return False

        self._idx += 1
        return True

    def event(self, kind, **data):
        """다음에 기록될 프레임 번호와 함께 한 줄 남긴다"""

        self._events.write(json.dumps(dict(idx=self._idx, kind=kind, **data), ensure_ascii=False) + "\n")
        self._events.flush()

    def _loop(self):

        while True:
            item = self._q.get()
            if item is None:
                return
            idx, color, depth, fr = item
            name = f"{idx:06d}"
            params = [] if self.ext == "png" else [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality]
            cv2.imwrite(os.path.join(self.dir, "color", f"{name}.{self.ext}"), color, params)
            cv2.imwrite(os.path.join(self.dir, "depth", f"{name}.png"), depth)
            self._csv.writerow([idx, f"{fr.t:.6f}", f"{fr.t_wall:.6f}", f"{fr.t_cam_ms:.3f}", fr.ts_domain, fr.frame_no])
            self.n_written += 1

    def close(self):

        self._q.put(None)
        self._thread.join()
        self._csv_file.close()
        self._events.close()
        self.meta.update(n_frames=self.n_written, n_dropped=self.n_dropped, ended_wall=time.time())
        self._write_meta()
        return self.n_written, self.n_dropped


# ============================================================
# REPLAY
# ============================================================

class ReplaySource:
    """
    기록 폴더를 카메라처럼 읽는다. HumanTracker(source=ReplaySource(dir)) 로 쓰면 카메라 없이 같은 처리를 다시 돌릴 수 있다.
    grab() 은 다음 Frame, 끝나면 None.
    """

    def __init__(self, rec_dir):

        self.dir = rec_dir
        with open(os.path.join(rec_dir, "meta.json")) as f:
            self.meta = json.load(f)

        self.width, self.height = int(self.meta["width"]), int(self.meta["height"])
        self.depth_scale = float(self.meta["depth_scale"])
        self.intr = intrinsics_from_dict(self.meta["intrinsics"])
        self.C0 = np.array(self.meta["C"], dtype=float)
        self.tilt_source = self.meta.get("tilt_source", "recorded")
        self.ext = self.meta.get("color_format", "jpg")

        with open(os.path.join(rec_dir, "frames.csv")) as f:
            self.rows = list(csv.DictReader(f))

        self.events = {}
        ev_path = os.path.join(rec_dir, "events.jsonl")
        if os.path.exists(ev_path):
            with open(ev_path) as f:
                for line in f:
                    if line.strip():
                        e = json.loads(line)
                        self.events.setdefault(int(e["idx"]), []).append(e)

        self.i = 0

    def __len__(self):
        return len(self.rows)

    def events_at(self, idx):
        return self.events.get(idx, [])

    def grab(self):

        if self.i >= len(self.rows):
            return None

        r = self.rows[self.i]
        idx = int(r["idx"])
        name = f"{idx:06d}"
        color = cv2.imread(os.path.join(self.dir, "color", f"{name}.{self.ext}"), cv2.IMREAD_COLOR)
        depth = cv2.imread(os.path.join(self.dir, "depth", f"{name}.png"), cv2.IMREAD_UNCHANGED)
        if color is None or depth is None:
            raise FileNotFoundError(f"프레임 {name} 의 영상 파일이 없음 ({self.dir})")

        self.i += 1
        fr = Frame(color=color, depth_raw=depth, t=float(r["t"]), t_wall=float(r["t_wall"]),
                   t_cam_ms=float(r["t_cam_ms"]), ts_domain=r["ts_domain"], frame_no=int(r["frame_no"]))
        fr.idx = idx
        return fr

    def close(self):
        pass
