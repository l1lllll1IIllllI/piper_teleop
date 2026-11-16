"""사람 조립 촬영 '테이크' 로더 (2026-11-02, exp006 B). 실제 촬영 영상은 아직 없다 — 이 모듈은 입력 형식과 읽기만 정의한다.

테이크 폴더 구조 (experiments/exp006_single_piper_real/capture_guide.md):
  <take_id>/take.json          메타데이터 (spec/take_manifest_template.json 형식, 필수)
  <take_id>/rgb.mp4            RGB 영상  — 또는 rgb/000000.png … (프레임 열)
  <take_id>/depth/000000.png   깊이 (uint16, 값 × depth_scale = m, 선택)
  <take_id>/timestamps.csv     frame,t_rgb_s,t_depth_s (선택; 없으면 mp4 프레임 표시 시각을 읽고 '장치 시각 아님' 으로 표시)
  <take_id>/annotations.json   구간·사건 라벨 (선택, 사람이 작성)
  <take_id>/recording.bag      RealSense 원본 (선택; pyrealsense2 가 있을 때만 읽음 — 현재 PC 에 미설치)

시간 원칙: 모든 시각은 초, 테이크 시작 = 0. 장치 타임스탬프가 있으면 그것을, 없으면 컨테이너 표시 시각(PTS)을 쓰고 출처를 기록한다.
깊이는 RGB 와 같은 화소 격자로 정렬됐는지(aligned_to_color) 를 메타데이터로 받는다. 정렬 안 된 깊이는 depth_intrinsics 로만 쓴다.
"""
from __future__ import annotations
import csv, json, os
from dataclasses import dataclass, field
import numpy as np
import cv2

REQUIRED_META = ["take_id", "session_id", "product", "leg_id", "camera.model", "camera.rgb_resolution", "camera.fps_nominal",
                 "camera.intrinsics_source", "scale_reference.type", "split_group"]
PHASE_LABELS = ["idle", "approach_leg", "grasp_leg", "transport", "align", "insert", "engage", "twist", "regrasp_release",
                "regrasp_grasp", "seat_check", "release", "retreat", "failure", "recovery"]
EVENT_TYPES = ["thread_engaged", "full_seat", "regrasp", "slip", "cross_thread", "drop", "hand_occluded_start", "hand_occluded_end",
               "hole_occluded_start", "hole_occluded_end", "out_of_view_start", "out_of_view_end", "abort"]


class NotAvailable(RuntimeError):
    pass


def get_path(d, dotted):
    cur = d
    for k in dotted.split("."):
        if not isinstance(cur, dict) or k not in cur:
            return None
        cur = cur[k]
    return cur


@dataclass
class Frame:
    idx: int
    t: float                    # s, 테이크 시작 기준
    rgb: np.ndarray             # H×W×3 uint8 (RGB 순서)
    depth_m: np.ndarray | None  # H×W float32 (m), 0 = 무효
    t_depth: float | None


@dataclass
class Take:
    root: str
    meta: dict
    rgb_kind: str                       # mp4 | png | bag
    n_frames: int
    t_rgb: np.ndarray                   # (N,) s
    t_depth: np.ndarray | None
    time_source: str                    # device_csv | container_pts | nominal_fps
    depth_files: list = field(default_factory=list)
    annotations: dict | None = None

    @property
    def has_depth(self):
        return bool(self.depth_files)

    def frames(self, stride=1, start=0, stop=None, with_depth=True):
        """프레임 반복자. mp4 는 순차 디코딩 (임의 접근은 느림)."""
        stop = self.n_frames if stop is None else min(stop, self.n_frames)
        scale = float(get_path(self.meta, "camera.depth_scale") or 0.001)
        if self.rgb_kind == "mp4":
            cap = cv2.VideoCapture(os.path.join(self.root, "rgb.mp4"))
            i = 0
            while i < stop:
                ok, bgr = cap.read()
                if not ok:
                    break
                if i >= start and (i - start) % stride == 0:
                    yield self._frame(i, cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), scale, with_depth)
                i += 1
            cap.release()
        elif self.rgb_kind == "png":
            files = sorted(os.listdir(os.path.join(self.root, "rgb")))
            for i in range(start, stop, stride):
                bgr = cv2.imread(os.path.join(self.root, "rgb", files[i]), cv2.IMREAD_COLOR)
                yield self._frame(i, cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), scale, with_depth)
        else:
            raise NotAvailable("bag 직접 읽기는 pyrealsense2 필요 — 먼저 rgb.mp4 + depth/*.png 로 내보내기 (capture_guide.md)")

    def _frame(self, i, rgb, scale, with_depth):
        dm, td = None, None
        if with_depth and self.depth_files and i < len(self.depth_files):
            raw = cv2.imread(self.depth_files[i], cv2.IMREAD_UNCHANGED)
            if raw is not None:
                dm = raw.astype(np.float32) * scale
            td = None if self.t_depth is None else float(self.t_depth[i])
        return Frame(i, float(self.t_rgb[i]), rgb, dm, td)


def _mp4_times(path):
    """컨테이너 표시 시각(PTS) 을 프레임마다 읽음 (가변 프레임률 휴대폰 영상 확인용). 반환 (t (N,), fps 헤더)."""
    cap = cv2.VideoCapture(path)
    if not cap.isOpened():
        raise IOError(f"열 수 없음: {path}")
    fps = cap.get(cv2.CAP_PROP_FPS)
    ts = []
    while True:
        ok = cap.grab()
        if not ok:
            break
        ts.append(cap.get(cv2.CAP_PROP_POS_MSEC) / 1000.0)
    cap.release()
    t = np.asarray(ts, float)
    if len(t) and t[0] != 0:
        t = t - t[0]
    return t, fps


def load_take(root) -> Take:
    root = os.path.abspath(root)
    mp = os.path.join(root, "take.json")
    if not os.path.exists(mp):
        raise FileNotFoundError(f"take.json 없음: {root}")
    meta = json.load(open(mp, encoding="utf-8"))
    if os.path.exists(os.path.join(root, "rgb.mp4")):
        kind = "mp4"
    elif os.path.isdir(os.path.join(root, "rgb")):
        kind = "png"
    elif os.path.exists(os.path.join(root, "recording.bag")):
        kind = "bag"
    else:
        raise FileNotFoundError(f"RGB 없음 (rgb.mp4 / rgb/ / recording.bag): {root}")
    depth_files = []
    if os.path.isdir(os.path.join(root, "depth")):
        depth_files = [os.path.join(root, "depth", f) for f in sorted(os.listdir(os.path.join(root, "depth"))) if f.endswith(".png")]
    t_depth = None
    csvp = os.path.join(root, "timestamps.csv")
    if os.path.exists(csvp):
        rows = list(csv.DictReader(open(csvp, encoding="utf-8")))
        t_rgb = np.array([float(r["t_rgb_s"]) for r in rows])
        if rows and "t_depth_s" in rows[0] and rows[0]["t_depth_s"] not in ("", None):
            t_depth = np.array([float(r["t_depth_s"]) if r["t_depth_s"] != "" else np.nan for r in rows])
        src = "device_csv"
        n = len(t_rgb)
        if kind == "mp4":
            n = min(n, int(cv2.VideoCapture(os.path.join(root, "rgb.mp4")).get(cv2.CAP_PROP_FRAME_COUNT)) or n)
    elif kind == "mp4":
        t_rgb, _ = _mp4_times(os.path.join(root, "rgb.mp4"))
        n, src = len(t_rgb), "container_pts"
    elif kind == "png":
        n = len(os.listdir(os.path.join(root, "rgb")))
        fps = float(get_path(meta, "camera.fps_nominal") or 30)
        t_rgb, src = np.arange(n) / fps, "nominal_fps"
    else:
        raise NotAvailable("bag 은 timestamps 를 내보낸 뒤 사용")
    ann = None
    ap = os.path.join(root, "annotations.json")
    if os.path.exists(ap):
        ann = json.load(open(ap, encoding="utf-8"))
    return Take(root, meta, kind, int(n), np.asarray(t_rgb[:n], float), None if t_depth is None else t_depth[:n], src, depth_files, ann)


def find_takes(root):
    """root 아래 take.json 이 있는 폴더 모두."""
    out = []
    for dp, dn, fn in os.walk(root):
        if "take.json" in fn:
            out.append(dp)
    return sorted(out)
