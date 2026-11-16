"""원본 piper_teleop 의 human_tracker.HumanTracker 를 '고치지 않고' 가상 카메라 영상으로 돌리기 위한 대역 (2026-11-14, 시뮬 전용).

원본 human_tracker.py 는 모듈 첫머리에서 pyrealsense2 와 mediapipe.solutions (Pose · Hands) 를 쓴다. 이 PC 에는
    - pyrealsense2 가 없고 (RealSense 미연결),
    - mediapipe 1.2.0 은 solutions API 가 없고 tasks API (HandLandmarker) 만 있다. Pose 모델 파일은 없다.
그래서 원본 파일을 읽어 들이는 동안만 두 이름을 아래 대역으로 바꿔 끼운다 (원본 파일·site-packages 는 건드리지 않음):
    pyrealsense2 대역  : 파이프라인이 virtual_hand.VirtualHandCam 이 그린 컬러·깊이를 낸다. 내부 파라미터·역투영 식은 핀홀 모형.
    mediapipe 대역     : solutions.hands.Hands.process() 가 tasks HandLandmarker (models/mediapipe/hand_landmarker.task) 결과를 solutions 꼴로 바꿔 돌려준다.
                         solutions.pose.Pose.process() 는 오른 손목 픽셀만 참값으로 돌려준다 (가상 장면에 몸통이 없고 Pose 모델도 없음 — VirtualTracker(pose_wrist=)).
                         → 어깨·팔꿈치·아래팔 기준 값 (arm_valid, hand_vec, wrist_ang) 과 Pose 인식 자체는 시험하지 못한다. 손 ↔ 좌우 짝짓기는 원본의 '손목과 가까운 손' 경로.
    time.perf_counter  : 원본 필터 (One Euro) 가 프레임 간격을 벽시계로 재므로, 시뮬 프레임 시각 (k / 30 s) 을 돌려주는 시계로 바꿔 끼운다.
원본에서 그대로 도는 것: read() 의 깊이 정렬 → 손바닥 영역 깊이 (palm_from_region) → 3D 역투영 → 튐 제거 → body 좌표 변환 → One Euro 필터 → HumanState.
실제와 다른 것: 손 영상이 그린 모형, 깊이가 렌더러 값 (+ 단순 잡음), Hands 모델이 tasks 판 (원본은 solutions 판 — 둘 다 MediaPipe 손 랜드마크 모델이지만 같은 가중치인지는 미확인).
"""
from __future__ import annotations

import importlib.util
import os
import sys
import types

import numpy as np

from casil.teleop_sim.upstream import upstream_dir
from casil.teleop_sim.virtual_hand import VirtualHandCam

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
MP_MODEL = os.path.join(ROOT, "models", "mediapipe", "hand_landmarker.task")
FPS = 30


class _Clock:
    def __init__(self):
        self.t = 0.0

    def perf_counter(self):
        return self.t

    def time(self):
        return self.t


class _NS:
    def __init__(self, **kw):
        self.__dict__.update(kw)


def _fake_rs(src):
    """src: (color_bgr uint8, depth_m float32) 를 돌려주는 함수와 intr dict 를 가진 객체."""
    rs = types.ModuleType("pyrealsense2")
    rs.stream = _NS(color="color", depth="depth", accel="accel")
    rs.format = _NS(bgr8="bgr8", z16="z16")
    rs.option = _NS(visual_preset="visual_preset", laser_power="laser_power")
    rs.camera_info = _NS(usb_type_descriptor="usb")

    class Intr:
        def __init__(self):
            self.__dict__.update(src.intr)

    class _Frame:
        def __init__(self, a):
            self.a = a

        def get_data(self):
            return self.a

    class _Frames:
        def __init__(self, color, depth_m):
            self.c, self.d = color, np.clip(np.round(depth_m * 1000.0), 0, 65535).astype(np.uint16)     # z16, 1 mm 눈금

        def get_color_frame(self):
            return _Frame(self.c)

        def get_depth_frame(self):
            return _Frame(self.d)

    class _Sensor:
        def get_depth_scale(self):
            return 0.001

        def set_option(self, *a):
            pass

        def supports(self, *a):
            return False

    class _Profile:
        def get_device(self):
            return _NS(first_depth_sensor=lambda: _Sensor())

        def get_stream(self, *a):
            return _NS(as_video_stream_profile=lambda: _NS(get_intrinsics=lambda: Intr()))

    class pipeline:
        def start(self, cfg=None):
            return _Profile()

        def wait_for_frames(self, *a):
            return _Frames(*src.frame())

        def stop(self):
            pass

    class config:
        def enable_stream(self, *a):
            pass

    class align:
        def __init__(self, *a):
            pass

        def process(self, frames):
            return frames

    rs.pipeline, rs.config, rs.align = pipeline, config, align
    rs.rs2_deproject_pixel_to_point = lambda intr, px, z: [(px[0] - intr.ppx) / intr.fx * z, (px[1] - intr.ppy) / intr.fy * z, z]
    rs.rs2_project_point_to_pixel = lambda intr, p: [intr.fx * p[0] / p[2] + intr.ppx, intr.fy * p[1] / p[2] + intr.ppy]
    return rs


def _fake_mp(clock, src):
    import mediapipe as real
    from mediapipe.tasks import python as mpt
    from mediapipe.tasks.python import vision

    class Hands:
        def __init__(self, max_num_hands=2, model_complexity=1, min_detection_confidence=0.6, min_tracking_confidence=0.5):
            self.opts = vision.HandLandmarkerOptions(
                base_options=mpt.BaseOptions(model_asset_path=MP_MODEL), running_mode=vision.RunningMode.VIDEO, num_hands=max_num_hands,
                min_hand_detection_confidence=min_detection_confidence, min_hand_presence_confidence=min_detection_confidence,
                min_tracking_confidence=min_tracking_confidence)
            self.lm = vision.HandLandmarker.create_from_options(self.opts)
            self.last_ms = -1

        def restart(self):
            """인식기를 새로 만듦 — VIDEO 모드의 추적 상태 (이전 프레임의 손 영역·좌우 판정) 가 다음 에피소드로 넘어가지 않게.
            넘어가게 두면 한 번 틀어진 상태가 수백 프레임 이어짐 (vcam v1: 한 작업자가 연속 30 에피소드 '손 없음')."""
            self.lm.close()
            self.lm = vision.HandLandmarker.create_from_options(self.opts)

        def process(self, rgb):
            ms = max(int(round(clock.t * 1000)), self.last_ms + 1)        # VIDEO 모드는 시각이 늘어나야 함
            self.last_ms = ms
            res = self.lm.detect_for_video(real.Image(image_format=real.ImageFormat.SRGB, data=np.ascontiguousarray(rgb)), ms)
            key = "none" if not res.hand_landmarks else "+".join(sorted(c[0].category_name for c in res.handedness))
            src.hand_stats[key] = src.hand_stats.get(key, 0) + 1
            if not res.hand_landmarks:
                return _NS(multi_hand_landmarks=None, multi_hand_world_landmarks=None, multi_handedness=None)
            return _NS(multi_hand_landmarks=[_NS(landmark=h) for h in res.hand_landmarks],
                       multi_hand_world_landmarks=[_NS(landmark=h) for h in res.hand_world_landmarks],
                       multi_handedness=[_NS(classification=[_NS(label=c[0].category_name, score=c[0].score)]) for c in res.handedness])

        def close(self):
            self.lm.close()

    class Pose:
        def __init__(self, **kw):
            pass

        def process(self, rgb):
            px = src.pose_wrist_px
            if px is None:
                return _NS(pose_landmarks=None, pose_world_landmarks=None)
            # 오른 손목 (16 번) 만 '보임' 으로 — 위치는 참값. 원본은 이 픽셀과 가까운 손을 오른손으로 짝짓는다 (좌우 판정 라벨보다 먼저 쓰는 경로)
            lm = [_NS(x=0.0, y=0.0, z=0.0, visibility=0.0) for _ in range(33)]
            lm[16] = _NS(x=float(px[0]) / src.intr["width"], y=float(px[1]) / src.intr["height"], z=0.0, visibility=1.0)
            return _NS(pose_landmarks=_NS(landmark=lm), pose_world_landmarks=None)

        def close(self):
            pass

    mp = types.ModuleType("mediapipe")
    mp.solutions = _NS(hands=_NS(Hands=Hands, HAND_CONNECTIONS=()), pose=_NS(Pose=Pose, POSE_CONNECTIONS=()),
                       drawing_utils=_NS(draw_landmarks=lambda *a, **k: None))
    return mp


class VirtualTracker:
    """가상 카메라 + 원본 HumanTracker. track(wrist_body, R_hand, curl) → (원본 HumanState {side: state}, 참값 dict)."""

    def __init__(self, sides=("left", "right"), cam_kw=None, palm_method="region", depth_min=0.25, depth_max=2.5, pose_wrist="truth"):
        """pose_wrist: 'truth' (기본) = Pose 자리에서 오른 손목 픽셀만 참값으로 돌려줌 → 원본의 '손목과 가까운 손' 짝짓기 경로가 돈다 (실제로는 Pose 가 몸에서 찾는 값 —
        Pose 자체는 시험 대상이 아님). None = Pose 가 사람을 못 찾은 것으로 → 원본은 MediaPipe 의 좌우 판정 라벨로 짝지음 (캡슐 손에서는 라벨이 자주 뒤집힘)."""
        assert pose_wrist in ("truth", None)
        self.cam = VirtualHandCam(**(cam_kw or {}))
        self.intr = self.cam.intr
        self.clock = _Clock()
        self._frame = None
        self.pose_mode, self.pose_wrist_px, self.hand_stats = pose_wrist, None, {}
        keep = {k: sys.modules.get(k) for k in ("pyrealsense2", "mediapipe")}
        sys.modules["pyrealsense2"], sys.modules["mediapipe"] = _fake_rs(self), _fake_mp(self.clock, self)
        try:
            spec = importlib.util.spec_from_file_location("piper_teleop_human_tracker_virtual", os.path.join(upstream_dir(), "human_tracker.py"))
            self.ht = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(self.ht)
        finally:
            for k, v in keep.items():
                if v is None:
                    sys.modules.pop(k, None)
                else:
                    sys.modules[k] = v
        self.ht.time = self.clock                                        # 원본 모듈 안의 time 이름만 시뮬 시계로
        self.tracker = self.ht.HumanTracker(sides=sides, resolution=(self.intr["width"], self.intr["height"]), fps=FPS, camera_pitch_deg=0.0,
                                            depth_min=depth_min, depth_max=depth_max, palm_method=palm_method)
        self.k = 0

    def frame(self):
        return self._frame

    def track(self, wrist_body, R_hand, curl=0.0, thumb=0.0):
        self.cam.set_pose(wrist_body, R_hand, curl=curl, thumb=thumb)
        self._frame = self.cam.render()
        self.pose_wrist_px = self.cam.project(self.cam.to_cam(self.cam.landmarks_body()[0]))[0] if self.pose_mode == "truth" else None
        self.clock.t = self.k / FPS
        self.k += 1
        color, states = self.tracker.read()
        L = self.cam.landmarks_body()
        truth = dict(landmarks=L, palm=L[self.ht.PALM_IDX].mean(0), palm_px=self.cam.project(self.cam.to_cam(L[self.ht.PALM_IDX].mean(0)))[0])
        return states, truth, color

    def restart(self):
        """에피소드 사이: 손 인식기를 새로 만들고 원본 필터·통계를 비움."""
        self.tracker.hands.restart()
        self.tracker.reset_filters()
        self.hand_stats.clear()

    def close(self):
        self.tracker.close()
        self.cam.rgb.close(); self.cam.dep.close()      # 렌더러를 여기서 닫음 — 나중에 쓰레기 수집 때 닫히면 그때 쓰이던 다른 렌더러의 깊이 버퍼가 깨짐 (vcam v2)


R_PALM_TO_CAM = np.column_stack([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]])      # 손바닥이 카메라 쪽 · 손가락 위 (가상 손 모형이 가장 잘 인식되는 자세)


class VirtualHandInput:
    """teleop 입력 자리: '사람 손 변위' → 가상 손을 그만큼 옮겨 그림 → 원본 HumanTracker → HumanState (손바닥 위치·유효 여부는 추적값).
    손 방향과 그립은 추적값을 쓰지 않고 고정 (R_hand = I, grip_ratio = 0 = 쥠) — 꽂기는 손 방향 고정·쥔 채로 하는 과제이고,
    캡슐 손 모형의 엄지 모양이 거칠어 그립 추정을 믿을 근거가 없음 (추적된 그립 비율은 통계로만 남김).
    insert_task.InsertExecutor(tracker=) 에 넣어 쓴다. 에피소드마다 reset() (원본 필터 초기화 + 예열 프레임)."""

    def __init__(self, side="right", dist=0.75, cam_kw=None, palm_method="region", warmup=30, pose_wrist="truth"):
        from casil.teleop_sim.upstream import HumanState
        self.HumanState, self.side, self.warmup = HumanState, side, int(warmup)
        self.vt = VirtualTracker(sides=(side,), cam_kw=cam_kw, palm_method=palm_method, pose_wrist=pose_wrist)
        c = self.vt.cam.cam_pos
        self.w0 = np.array([c[0] - dist, 0.05, c[2] - 0.12])
        self.cfg = dict(side=side, dist=dist, palm_method=palm_method, cam=dict(cam_kw or {}), pose_wrist=pose_wrist)
        self.reset()

    def configure(self, dist=0.75, palm_method="region", cam_kw=None, pose_wrist="truth"):
        """같은 카메라·추적기를 두고 설정만 바꿈 (다음 reset 부터 적용). 한 프로세스에서 렌더러를 여러 번 새로 만들면 깊이 영상이 깨지는 일이 있어
        (vcam v2: 조건이 바뀔 때마다 새로 만들었더니 일부 조건이 통째로 '손바닥 깊이 없음') 작업자당 하나만 만들고 이것으로 바꿔 쓴다."""
        assert pose_wrist in ("truth", None)
        kw = dict(cam_kw or {})
        assert set(kw) <= {"depth_noise_at_1m", "depth_common_at_1m"}, kw
        c = self.vt.cam
        c.noise, c.common = float(kw.get("depth_noise_at_1m", 0.0)), float(kw.get("depth_common_at_1m", 0.0))
        self.w0 = np.array([c.cam_pos[0] - dist, 0.05, c.cam_pos[2] - 0.12])
        self.vt.pose_mode, self.vt.tracker.palm_method = pose_wrist, palm_method
        self.cfg = dict(side=self.side, dist=dist, palm_method=palm_method, cam=kw, pose_wrist=pose_wrist)

    def reset(self, seed=None):
        if seed is not None:                              # 깊이 잡음을 에피소드 seed 로 다시 맞춤 (작업 순서와 무관하게 같은 잡음)
            self.vt.cam.rng = np.random.default_rng(int(seed) + 8_000_000)
        self.vt.restart()
        self.n = self.n_valid = self.lost_run = self.lost_run_max = 0
        self.ref, self.err, self.grip, self.msgs = None, [], [], {}
        for _ in range(self.warmup):                     # 검출·필터가 자리 잡게 (teleop 에는 넘기지 않음)
            self.vt.track(self.w0, R_PALM_TO_CAM)

    def state(self, k, dpalm):
        dpalm = np.asarray(dpalm, float)
        states, truth, _ = self.vt.track(self.w0 + dpalm, R_PALM_TO_CAM)
        st = states[self.side]
        self.n += 1
        if not st.hand_valid:
            self.lost_run += 1
            self.lost_run_max = max(self.lost_run_max, self.lost_run)
            self.msgs[st.msg or "?"] = self.msgs.get(st.msg or "?", 0) + 1
            return self.HumanState(t=k / FPS, hand_valid=False, msg=st.msg)
        self.n_valid += 1
        self.lost_run = 0
        if self.ref is None:
            self.ref = (np.array(st.palm, float), dpalm.copy())
        self.err.append((st.palm - self.ref[0]) - (dpalm - self.ref[1]))          # 추적된 변위 − 실제 변위 (teleop 이 쓰는 것은 변위)
        self.grip.append(float(st.grip_ratio))
        return self.HumanState(t=k / FPS, hand_valid=True, palm=np.array(st.palm, float), R_hand=np.eye(3), grip_ratio=0.0)

    def summary(self):
        E = 1000.0 * np.array(self.err) if self.err else np.zeros((1, 3))
        return dict(self.cfg, frames=int(self.n), valid=int(self.n_valid), lost_run_max=int(self.lost_run_max), lost_reasons=dict(self.msgs),
                    disp_err_mm_rms=[float(v) for v in np.sqrt((E ** 2).mean(0))], disp_err_mm_max=float(np.linalg.norm(E, axis=1).max()),
                    grip_ratio_med=float(np.median(self.grip)) if self.grip else None, hand_labels=dict(self.vt.hand_stats))
