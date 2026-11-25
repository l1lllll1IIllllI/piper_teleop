"""
카메라 없이 돌려 보는 가짜 손 입력 (teleop.py --demo 가 사용)

실제 추정 대신 정해진 궤적을 두 손 위치로 내보낸다. 카메라, MediaPipe, 로봇 어느 것도 쓰지 않는다.
교시 프로그램의 나머지 부분 (Mapping, IK, 충돌 검사, 명령 보간, MuJoCo 화면) 이 도는 모습을 보기 위한 것이며,
손 인식 성능과는 아무 관계가 없다.

궤적 (20 초 주기)
    0 ~ 5 s    두 손이 같이 위아래로 8 cm
    5 ~ 10 s   오른손만 앞뒤로 8 cm
    10 ~ 20 s  두 손이 서로 가까워졌다가 멀어짐 (각 30 cm) → 충돌 검사가 팔을 멈추는 구간
"""

import time

import cv2
import numpy as np

from human_tracker import HumanState

BASE = {"left": np.array([0.5, 0.2, 0.0]), "right": np.array([0.5, -0.2, 0.0])}


def offsets(t):
    """시각 t (s) 의 두 손 위치 변화 (body frame: X 앞, Y 왼쪽, Z 위)"""

    u = t % 20.0
    L, R = np.zeros(3), np.zeros(3)
    if u < 5.0:
        z = 0.08 * np.sin(2 * np.pi * u / 5.0)
        L[2] = R[2] = z
    elif u < 10.0:
        R[0] = -0.08 * (1 - np.cos(2 * np.pi * (u - 5.0) / 5.0)) / 2
    else:
        y = 0.30 * (1 - np.cos(2 * np.pi * (u - 10.0) / 10.0)) / 2
        L[1], R[1] = -y, y
    return {"left": L, "right": R}


class DemoTracker:

    palm_method = "demo"
    tilt_source = "demo"
    width, height = 848, 480
    camera_pitch_deg = camera_roll_deg = body_yaw_deg = 0.0
    C = np.eye(3)
    last_frame = None

    def __init__(self, sides=("left", "right"), fps=30.0):
        self.sides = tuple(sides)
        self.dt = 1.0 / fps
        self.t0 = time.perf_counter()
        self.t_next = self.t0

    def read(self):
        self.t_next += self.dt
        time.sleep(max(0.0, self.t_next - time.perf_counter()))
        t = time.perf_counter()
        off = offsets(t - self.t0)

        img = np.full((self.height, self.width, 3), 30, np.uint8)
        cv2.putText(img, "DEMO: synthetic hands (no camera)", (8, 470), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (0, 200, 255), 2, cv2.LINE_AA)
        states = {}
        for side in self.sides:
            p = BASE[side] + off[side]
            states[side] = HumanState(t=t, hand_valid=True, palm=p, R_hand=np.eye(3), grip_ratio=1.0)
            # 위에서 내려다본 그림: 화면 오른쪽 = 사람 왼쪽 (거울처럼)
            px = (int(self.width / 2 + p[1] * 700), int(self.height / 2 - p[2] * 700 - (p[0] - 0.5) * 300))
            cv2.circle(img, px, 14, (255, 140, 60) if side == "left" else (60, 80, 230), -1)
        return img, states

    def draw(self, img, states, labels=None):
        return img

    def arm_length(self, side):
        return None, ""

    def shoulders(self):
        return {}

    def calibrate_body(self, shoulders):
        return None

    def reset_filters(self):
        pass

    def close(self):
        pass
