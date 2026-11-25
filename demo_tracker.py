"""
카메라 없이 돌려 보는 가짜 손 입력 (teleop.py --demo 가 사용)

실제 추정 대신 정해진 궤적을 두 손의 위치, 손목 비틀기, 손가락 벌림으로 내보낸다. 카메라, MediaPipe, 로봇 어느 것도
쓰지 않는다. Mapping, IK, 충돌 검사, 명령 보간, MuJoCo 시뮬레이션이 이어져 도는 모습을 보기 위한 것이며,
손 인식 성능과는 아무 관계가 없다.

궤적 (32 초 주기, 추종이 시작된 뒤부터). 손 이동량 = 로봇 TCP 이동량 (스케일 1) 을 전제로 한다.
    0 ~ 20 s   왼손: 빨간 상자 위로 이동 → 내려감 → 손가락 닫음 → 들어 올림 → 손목 비틀기 60° → 내려놓음 → 손가락 엶 → 복귀
    20 ~ 30 s  두 손이 서로 가까워졌다가 멀어짐 (각 30 cm) → 충돌 검사가 팔을 멈추는 구간
"""

import time

import cv2
import numpy as np

from human_tracker import HumanState

BASE = {"left": np.array([0.5, 0.2, 0.0]), "right": np.array([0.5, -0.2, 0.0])}
PERIOD = 32.0
START_HOLD = 1.5                     # 추종이 시작될 때까지 손을 가만히 두는 시간 (s)

# 왼손이 집을 물체의 파지점 − 준비 자세의 TCP (왼팔 base 좌표, m). sim_mujoco.OBJECTS 의 cube_red 와 맞춘 값
GRASP = np.array([0.35, 0.10, 0.055]) - np.array([0.2992, 0.0, 0.2526])
ABOVE = GRASP + np.array([-0.05, 0.0, 0.10])
LIFT = GRASP + np.array([0.0, 0.0, 0.15])

# (끝 시각 s, 위치, 손목 비틀기 deg, 손가락 벌림 비율)
LEFT_KEYS = [
    (0.0, np.zeros(3), 0.0, 1.0),
    (3.0, ABOVE, 0.0, 1.0),
    (5.5, GRASP, 0.0, 1.0),
    (6.0, GRASP, 0.0, 1.0),
    (6.4, GRASP, 0.0, 0.2),           # 손가락 닫음
    (7.5, GRASP, 0.0, 0.2),
    (9.5, LIFT, 0.0, 0.2),
    (11.0, LIFT, 60.0, 0.2),          # 든 채로 손목 비틀기
    (12.5, LIFT, 0.0, 0.2),
    (14.5, GRASP + [0.0, 0.0, 0.003], 0.0, 0.2),
    (15.0, GRASP + [0.0, 0.0, 0.003], 0.0, 0.2),
    (15.4, GRASP + [0.0, 0.0, 0.003], 0.0, 1.0),   # 손가락 엶
    (16.5, GRASP + [0.0, 0.0, 0.003], 0.0, 1.0),
    (18.0, ABOVE, 0.0, 1.0),
    (20.0, np.zeros(3), 0.0, 1.0),
]


def smooth(a):
    return 0.5 - 0.5 * np.cos(np.pi * np.clip(a, 0.0, 1.0))


def hands(t):
    """추종 시작 뒤 t (s) 의 {side: (위치 변화, 손목 비틀기 deg, 손가락 벌림)}"""

    u = max(t, 0.0) % PERIOD
    L = (np.zeros(3), 0.0, 1.0)
    R = (np.zeros(3), 0.0, 1.0)

    if u < 20.0:
        for (t0, p0, w0, g0), (t1, p1, w1, g1) in zip(LEFT_KEYS[:-1], LEFT_KEYS[1:]):
            if u <= t1:
                a = smooth((u - t0) / (t1 - t0))
                L = (p0 + a * (np.asarray(p1) - p0), w0 + a * (w1 - w0), g0 + (u - t0) / (t1 - t0) * (g1 - g0))
                break
    elif u < 30.0:
        y = 0.30 * (1 - np.cos(2 * np.pi * (u - 20.0) / 10.0)) / 2
        L = (np.array([0.0, -y, 0.0]), 0.0, 1.0)
        R = (np.array([0.0, y, 0.0]), 0.0, 1.0)

    return {"left": L, "right": R}


def rot_x(deg):
    """손가락 방향 (손 좌표의 첫째 축) 둘레 회전 = 손목 비틀기"""

    c, s = np.cos(np.deg2rad(deg)), np.sin(np.deg2rad(deg))
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


class DemoTracker:

    palm_method = "demo"
    tilt_source = "demo"
    width, height = 848, 480
    camera_pitch_deg = camera_roll_deg = body_yaw_deg = 0.0
    C = np.eye(3)
    last_frame = None

    def __init__(self, sides=("left", "right"), fps=30.0, realtime=True):
        self.sides = tuple(sides)
        self.dt = 1.0 / fps
        self.realtime = realtime            # False: 기다리지 않고 프레임마다 dt 씩 지난 것으로 (테스트용)
        self.t0 = time.perf_counter()
        self.t_next = self.t0
        self.n = 0

    def read(self):
        self.n += 1
        if self.realtime:
            self.t_next += self.dt
            time.sleep(max(0.0, self.t_next - time.perf_counter()))
            t = time.perf_counter()
        else:
            t = self.t0 + self.n * self.dt
        h = hands(t - self.t0 - START_HOLD)

        img = np.full((self.height, self.width, 3), 30, np.uint8)
        cv2.putText(img, "DEMO: synthetic hands (no camera)", (8, 470), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (0, 200, 255), 2, cv2.LINE_AA)
        states = {}
        for side in self.sides:
            off, twist, grip = h[side]
            p = BASE[side] + off
            states[side] = HumanState(t=t, hand_valid=True, palm=p, R_hand=rot_x(twist), grip_ratio=float(grip))
            px = (int(self.width / 2 + p[1] * 700), int(self.height / 2 - p[2] * 500 - (p[0] - 0.5) * 300))
            cv2.circle(img, px, int(6 + 10 * grip), (255, 140, 60) if side == "left" else (60, 80, 230), -1)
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
