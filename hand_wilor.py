"""
WiLoR (WiLoR-mini) 손 추정을 MediaPipe Hands 와 같은 모양의 결과로 돌려주는 어댑터

왜: 2026-11-27 녹화 2 개 (40 s, 손가락이 카메라를 향하는 자세 포함) 에서 같은 영상을 두 모델에 돌린 결과
    MediaPipe  손 방향이 프레임 사이 90 deg 넘게 뒤집힘 16 회 / 4 회, 좌우 손 판정 바뀜 14 회 / 11 회, 30 deg 넘는 튐 7.4 % / 3.6 %
    WiLoR      뒤집힘 0 회 / 0 회, 좌우 판정 바뀜 0 회 / 2 회, 30 deg 넘는 튐 0.6 % / 2.2 %
    속도는 둘 다 프레임당 약 23 ms (RTX 5090). 그래프: teleop_logs/wrist_check/hand_estimator_comparison.pdf

설치: 별도 환경 ~/teleop_env_wilor 에 torch + wilor_mini 가 있다 (Python 과 numpy 판이 teleop 환경과 같음).
      teleop 환경에 없으면 그 환경의 site-packages 를 import 경로 맨 뒤에 붙여 쓴다 (teleop 환경의 패키지가 우선).
가중치: 처음 실행할 때 HuggingFace 에서 받는다. WiLoR 가중치 CC BY-NC-ND 4.0, MANO 비상업 라이선스 (연구용).

결과 형식 (MediaPipe 와 같음)
    multi_hand_landmarks        landmark 21 개, x / y = 영상 크기로 나눈 값 (0 ~ 1)
    multi_hand_world_landmarks  landmark 21 개, 카메라 축 (x 오른쪽, y 아래, z 앞) 의 3D (m). 손 안의 상대 위치만 의미 있음
    multi_handedness            classification[0].label — MediaPipe 관례 (거울 영상 기준) 에 맞춰 실제 오른손 = "Left"
"""

import os
import sys
from types import SimpleNamespace

import numpy as np

WILOR_SITE_PACKAGES = os.path.expanduser("~/teleop_env_wilor/lib/python3.10/site-packages")
HAND_CONF = 0.3                    # 손 검출기 (YOLO) 신뢰도 하한
MAX_HANDS = 2

# 다섯 손가락 펴짐 (human_tracker.hand_openness 의 원시값) 범위: 같은 녹화에서 주먹 약 0.60 ~ 0.70, 다 폄 약 1.0
OPEN_FIST, OPEN_FLAT = 0.70, 0.95


class WilorHands:

    def __init__(self, device="cuda"):

        try:
            import torch
            from wilor_mini.pipelines.wilor_hand_pose3d_estimation_pipeline import WiLorHandPose3dEstimationPipeline
        except ImportError:
            if not os.path.isdir(WILOR_SITE_PACKAGES):
                raise
            sys.path.append(WILOR_SITE_PACKAGES)
            import torch
            from wilor_mini.pipelines.wilor_hand_pose3d_estimation_pipeline import WiLorHandPose3dEstimationPipeline

        from mediapipe.framework.formats import landmark_pb2

        self._pb = landmark_pb2
        self._torch = torch
        dev = torch.device(device if torch.cuda.is_available() else "cpu")
        self.pipe = WiLorHandPose3dEstimationPipeline(
            device=dev, dtype=torch.float16 if dev.type == "cuda" else torch.float32, verbose=False)
        self.device = dev.type

        warm = np.zeros((480, 848, 3), np.uint8)             # 첫 추론은 느림 (약 0.3 s) → 미리 한 번
        self.pipe.predict(warm)

    def process(self, rgb):

        H, W = rgb.shape[:2]
        hands = self.pipe.predict(rgb, hand_conf=HAND_CONF)
        # 큰 손부터 MAX_HANDS 개 (배경의 다른 사람 손, 오검출 제외)
        hands = sorted(hands, key=lambda h: -(h["hand_bbox"][2] - h["hand_bbox"][0]) * (h["hand_bbox"][3] - h["hand_bbox"][1]))[:MAX_HANDS]

        img_lms, world_lms, handed = [], [], []
        for h in hands:
            w = h["wilor_preds"]
            k2 = np.asarray(w["pred_keypoints_2d"], dtype=float).reshape(21, 2)
            k3 = np.asarray(w["pred_keypoints_3d"], dtype=float).reshape(21, 3)
            if not (np.all(np.isfinite(k2)) and np.all(np.isfinite(k3))):
                continue
            img = self._pb.NormalizedLandmarkList()
            wl = self._pb.LandmarkList()
            for (u, v), (x, y, z) in zip(k2, k3):
                img.landmark.add(x=float(u / W), y=float(v / H), z=0.0)
                wl.landmark.add(x=float(x), y=float(y), z=float(z))
            img_lms.append(img)
            world_lms.append(wl)
            label = "Left" if h["is_right"] >= 0.5 else "Right"       # MediaPipe 관례 (거울상) 에 맞춤
            handed.append(SimpleNamespace(classification=[SimpleNamespace(label=label, score=1.0)]))

        if not img_lms:
            return SimpleNamespace(multi_hand_landmarks=None, multi_hand_world_landmarks=None, multi_handedness=None)
        return SimpleNamespace(multi_hand_landmarks=img_lms, multi_hand_world_landmarks=world_lms, multi_handedness=handed)

    def close(self):
        pass
