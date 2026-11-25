"""
가구 조립 시연용 가짜 조작자 (teleop.py --demo assembly 가 사용)

사람 대신 "화면을 보고 손을 움직이는" 간단한 규칙이다. 시뮬레이션에서 부품 위치와 Gripper 끝 위치를 읽고,
목표와의 차이를 줄이는 방향으로 손 위치를 조금씩 옮긴다 (사람이 눈으로 보며 맞추는 것에 해당).
그 손 위치와 손가락 벌림이 teleop 의 Mapping → IK → 충돌 검사 → 명령 보간을 그대로 거쳐 시뮬레이션의 팔을 움직인다.

    손 속도 = clip(GAIN × (목표 TCP − 지금 TCP), 최대 MAX_SPEED)        (m/s)

카메라와 손 인식은 쓰지 않는다. 따라서 이 시연은 "인식이 완벽하고 조작자가 화면을 보며 보정할 때 나머지 계통으로
조립이 되는가" 만 보여 준다. 실제 손 추정의 떨림과 지연, 사람의 조작 능력은 들어 있지 않다.

순서: 다리 4 개를 하나씩 (왼팔 2 개, 오른팔 2 개) 집기 → 들기 → 소켓 위로 → 맞추기 → 내리기 (체결) → 놓기 → 물러나기
"""

import time

import cv2
import numpy as np

import sim_furniture as F
from human_tracker import HumanState, so3_exp, so3_log

BASE = {"left": np.array([0.5, 0.2, 0.0]), "right": np.array([0.5, -0.2, 0.0])}
GAIN = 2.5                 # 1/s
MAX_SPEED = 0.10           # m/s (손가락 동작 중 팔 고정이 풀리지 않도록 teleop 의 FINGER_FREEZE_MAX_SPEED 근처)
ROT_GAIN = 2.0             # 1/s. 다리 기울기를 바로잡는 손목 회전: 각속도 = ROT_GAIN × (다리 축 × 수직축)
MAX_ROT_SPEED = 0.6        # rad/s
GRASP_UP = 0.025           # 다리 중심보다 이만큼 위를 잡음 (m)
CLEAR_Z = 0.07             # 옮길 때 다리 아래 끝을 소켓 바닥에서 이만큼 띄움 (m)
STEP_TIMEOUT = 12.0        # 한 단계가 이보다 오래 걸리면 포기하고 다음 다리로 (s)


class AssemblyOperator:

    palm_method = "demo"
    tilt_source = "demo"
    width, height = 848, 480
    camera_pitch_deg = camera_roll_deg = body_yaw_deg = 0.0
    C = np.eye(3)
    last_frame = None

    def __init__(self, sides=("left", "right"), fps=30.0, realtime=True):
        self.sides = tuple(sides)
        self.dt = 1.0 / fps
        self.realtime = realtime
        self.feedback = None                 # teleop 이 넣어 줌: () → 시뮬레이션 상태 (sim_mujoco.PiperSim.snapshot)
        self.t0 = time.perf_counter()
        self.t_next = self.t0
        self.n = 0
        self.hand = {s: BASE[s].copy() for s in ("left", "right")}
        self.grip = {s: 1.0 for s in ("left", "right")}
        self.R = {s: np.eye(3) for s in ("left", "right")}      # 손 방향 (teleop 의 --rot full 로 툴에 그대로 전달됨)
        self.home = {}                       # 추종 시작 때의 TCP (끝나고 돌아갈 곳)
        self.job = 0                         # 지금 끼우는 다리 번호
        self.phase = "wait"
        self.phase_t = 0.0
        self.hold = None                     # 잡은 순간의 (TCP − 다리 아래 끝): 옮기는 동안 다리 끝 위치를 TCP 로 환산
        self.done = False
        self.log = []                        # (시각, 다리, 단계) 기록

    # ---------------- 단계 ----------------

    def set_phase(self, name, t):
        self.phase, self.phase_t = name, t
        self.log.append((round(t, 2), F.LEGS[self.job] if self.job < 4 else "-", name))

    def plan(self, s, t):
        """지금 단계의 (움직일 팔, 목표 TCP 또는 None, 손가락 벌림). 단계 전환도 여기서"""

        if self.job >= 4:
            if self.phase != "home":
                self.set_phase("home", t)
            self.done = all(np.linalg.norm(s["tcp"][sd] - self.home[sd]) < 0.01 for sd in self.home)
            return None, None, 1.0

        leg = F.LEGS[self.job]
        side = F.LEG_SIDE[self.job]
        L = s["legs"][leg]
        tcp = s["tcp"][side]
        sock = s["sockets"][leg]
        el = t - self.phase_t
        near = lambda target, tol: np.linalg.norm(tcp - target) < tol

        if leg in s["connected"] and self.phase in ("above_socket", "align", "insert"):
            self.set_phase("release", t)
        if el > STEP_TIMEOUT and self.phase not in ("release", "retreat"):
            print(f"[assembly] {leg}: '{self.phase}' 단계가 {STEP_TIMEOUT:.0f} s 안에 끝나지 않음 → 놓고 다음으로")
            self.set_phase("release", t)

        grasp = L["center"] + np.array([0.0, 0.0, GRASP_UP])

        if self.phase == "wait":
            if t > 1.0:
                self.set_phase("above_leg", t)
            return side, None, 1.0
        if self.phase == "above_leg":
            target = grasp + [0.0, 0.0, 0.08]
            if near(target, 0.006):
                self.set_phase("down_to_leg", t)
            return side, target, 1.0
        if self.phase == "down_to_leg":
            if near(grasp, 0.004) and el > 0.5:
                self.set_phase("close", t)
            return side, grasp, 1.0
        if self.phase == "close":
            if el > 1.2:
                self.hold = tcp - L["bottom"]
                self.set_phase("lift", t)
            return side, None, 0.15
        if self.phase == "lift":
            target = np.array([tcp[0], tcp[1], sock[2] + CLEAR_Z + self.hold[2]])
            if abs(tcp[2] - target[2]) < 0.006:
                self.set_phase("above_socket", t)
            return side, target, 0.15
        if self.phase == "above_socket":
            # 다리 아래 끝이 소켓 위에 오도록: 목표 TCP = 지금 TCP + (소켓 위 점 − 다리 아래 끝)
            err = sock + [0.0, 0.0, CLEAR_Z] - L["bottom"]
            if np.linalg.norm(err) < 0.004:
                self.set_phase("align", t)
            return side, tcp + err, 0.15
        if self.phase == "align":
            err = sock + [0.0, 0.0, CLEAR_Z * 0.5] - L["bottom"]
            tilt = np.degrees(np.arccos(np.clip(L["axis"][2], -1.0, 1.0)))
            if np.hypot(err[0], err[1]) < 0.0015 and abs(err[2]) < 0.004 and tilt < 1.5 and el > 0.8:
                self.set_phase("insert", t)
            return side, tcp + err, 0.15
        if self.phase == "insert":
            err = sock - L["bottom"]
            err[2] = max(err[2], -0.02)                    # 천천히 내림
            if L["bottom"][2] < sock[2] + 2 * F.WALL_H * 0.6:   # 소켓 벽 안으로 들어간 뒤에는 옆으로 밀지 않고 내리기만
                err[:2] = 0.0
            if L["bottom"][2] < sock[2] + 0.003 and el > 0.5:   # 바닥에 닿음 → 놓는다 (손을 떼야 체결됨)
                self.set_phase("release", t)
            return side, tcp + err, 0.15
        if self.phase == "release":
            if el > 1.5:
                self.set_phase("retreat", t)
            return side, None, 1.0
        if self.phase == "retreat":
            target = np.array([self.home[side][0], self.home[side][1], max(tcp[2], self.home[side][2])])
            if tcp[2] < self.home[side][2] - 0.01:
                target = tcp + [0.0, 0.0, 0.05]            # 먼저 위로
            if near(self.home[side], 0.02) or el > 6.0:
                self.job += 1
                self.set_phase("above_leg" if self.job < 4 else "home", t)
            return side, target, 1.0
        return side, None, 1.0

    # ---------------- tracker 인터페이스 ----------------

    def read(self):
        self.n += 1
        if self.realtime:
            self.t_next += self.dt
            time.sleep(max(0.0, self.t_next - time.perf_counter()))
            t = time.perf_counter()
        else:
            t = self.t0 + self.n * self.dt
        tt = t - self.t0

        s = self.feedback() if self.feedback is not None else None
        text = "waiting for simulation"
        if s and s.get("legs"):
            if not self.home:
                if tt > 1.0:                                # 추종이 시작된 뒤의 자세를 복귀 위치로
                    self.home = {sd: s["tcp"][sd].copy() for sd in s["tcp"]}
            else:
                side, target, grip = self.plan(s, tt)
                if side is not None:
                    self.grip[side] = grip
                    if self.phase in ("lift", "above_socket", "align", "insert") and self.job < 4:
                        # 잡은 다리가 기울어 있으면 손목을 돌려 세운다 (사람이 손목을 꺾어 맞추는 것에 해당)
                        a = s["legs"][F.LEGS[self.job]]["axis"]
                        w = ROT_GAIN * np.cross(a, [0.0, 0.0, 1.0])
                        n = np.linalg.norm(w)
                        if n > MAX_ROT_SPEED:
                            w *= MAX_ROT_SPEED / n
                        self.R[side] = so3_exp(w * self.dt) @ self.R[side]
                    elif self.phase in ("retreat", "above_leg"):
                        # 놓은 뒤에는 손목을 원래 방향으로 되돌린다 (안 그러면 다리마다 보정이 쌓여 툴 방향이 점점 틀어짐)
                        w = ROT_GAIN * so3_log(self.R[side].T)
                        n = np.linalg.norm(w)
                        if n > MAX_ROT_SPEED:
                            w *= MAX_ROT_SPEED / n
                        self.R[side] = self.R[side] @ so3_exp(w * self.dt)
                    if target is not None:
                        v = GAIN * (np.asarray(target) - s["tcp"][side])
                        sp = np.linalg.norm(v)
                        if sp > MAX_SPEED:
                            v *= MAX_SPEED / sp
                        self.hand[side] = self.hand[side] + v * self.dt
                elif self.phase == "home":
                    for sd in self.home:
                        v = np.clip(GAIN * (self.home[sd] - s["tcp"][sd]), -MAX_SPEED, MAX_SPEED)
                        self.hand[sd] = self.hand[sd] + v * self.dt
                text = f"{F.LEGS[self.job] if self.job < 4 else 'done'}: {self.phase}   connected {len(s['connected'])}/4"

        img = np.full((self.height, self.width, 3), 30, np.uint8)
        cv2.putText(img, "DEMO assembly: scripted operator (no camera)", (8, 440), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (0, 200, 255), 2, cv2.LINE_AA)
        cv2.putText(img, text, (8, 470), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
        states = {}
        for sd in self.sides:
            states[sd] = HumanState(t=t, hand_valid=True, palm=self.hand[sd].copy(), R_hand=self.R[sd].copy(),
                                    grip_ratio=float(self.grip[sd]))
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
