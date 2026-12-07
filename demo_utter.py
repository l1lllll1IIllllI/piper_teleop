"""
IKEA UTTER 조립 시연용 가짜 조작자 (teleop.py --demo utter 가 사용)

demo_assembly.py 와 같은 방식이다: 시뮬레이션에서 부품과 Gripper 의 위치·방향을 읽고, 목표와의 차이를 줄이는 쪽으로
손의 위치와 방향을 조금씩 바꾼다. 그 손 입력이 teleop 의 Mapping (회전 3자유도) → IK → 충돌 검사 → 명령 보간을 거친다.
카메라와 손 인식은 쓰지 않고, 부품 위치는 오차 없이 안다.

다리 하나의 순서
    out       base 에서 조금 멀어짐 (가까우면 30 deg 자세를 만들 수 없음)
    level     Gripper 축을 다리 축 (30 deg 아래) 에 맞춤
    reach     다리 끝의 뒤쪽 (축 연장선 위) 으로 이동
    posture   J6 를 한쪽 끝 (−WIND 또는 +WIND deg) 으로 감아 둠
    onto      다리 끝을 3 cm 물도록 전진
    close     잡기
    lift      받침에서 들어 올림
    carry     받침 위로 넘겨 다리 끝이 소켓 앞에 오도록 옮기면서 다리 축을 소켓 축에 맞춤
    approach  천천히 밀어 넣어 나사를 물림
    spin      J6 로 다리를 돌림 (+WIND deg 까지). Gripper 는 들어가는 다리를 따라감
    regrip    덜 조여졌으면: 놓기 → J6 를 되감기 → 다시 잡기 → spin
    release   다 조여지면 놓기
    retreat   뒤로 빠진 뒤 처음 자세로
아래쪽 두 다리를 끝내면 지그가 상판을 180 deg 돌릴 때까지 기다렸다가 나머지 둘을 끼운다.
"""

import time

import cv2
import numpy as np

import sim_utter as U
from human_tracker import HumanState, so3_exp, so3_log

BASE = {"left": np.array([0.5, 0.2, 0.0]), "right": np.array([0.5, -0.2, 0.0])}
GAIN, MAX_SPEED = 2.5, 0.10            # 위치: 1/s, m/s
ROT_GAIN, MAX_ROT = 2.5, 0.8           # 방향: 1/s, rad/s
SPIN_SPEED = 0.6                       # 돌리는 속도 (rad/s). 방향 추종 한계 (MAX_ROT) 보다 느려야 목표가 앞서 달아나지 않음
WIND = 80.0                            # J6 를 쓰는 범위 ±deg (한계는 ±120). 한 번에 160 deg: teleop 은 손 회전을 기준 대비로 다루므로
                                       # 기준을 다시 잡지 않고 180 deg 넘게 돌리면 회전 표현이 뒤집혀 목표가 튄다 (220 deg 로 했을 때 확인)
BITE = 0.035                           # 다리 끝을 무는 깊이 (m). 더 깊이 (55 mm) 넣으면 Gripper 몸체가 다리 끝을 밀어 받침에서 밀려났음
LIFT = 0.09                            # 받침에서 들어 올리는 높이 (m). 굵은 다리 끝이 받침의 옆 턱 위로 올라오게
CARRY_CLEAR = 0.10                     # 옮길 때 다리 끝이 소켓 앞 지점보다 이만큼 위를 지나감 (m)
STEP_TIMEOUT = 20.0
N_JOBS = 4                             # 끼울 다리 수


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


class UtterOperator:

    palm_method = "demo"
    tilt_source = "demo"
    width, height = 848, 480
    camera_pitch_deg = camera_roll_deg = body_yaw_deg = 0.0
    C = np.eye(3)
    last_frame = None

    def __init__(self, sides=("left", "right"), fps=30.0, realtime=True, n_jobs=N_JOBS):
        self.sides = tuple(sides)
        self.n_jobs = n_jobs
        self.dt = 1.0 / fps
        self.realtime = realtime
        self.feedback = None
        self.noise = None                     # 손 추정 오차 (sim_assist.HandNoise). 있으면 teleop 에 넘기는 손 자세에 더한다
        self.t0 = time.perf_counter()
        self.t_next = self.t0
        self.n = 0
        self.hand = {s: BASE[s].copy() for s in ("left", "right")}
        self.R = {s: np.eye(3) for s in ("left", "right")}
        self.grip = {s: 1.0 for s in ("left", "right")}
        self.home = {}                        # {side: (TCP, 툴 회전)} 추종 시작 때
        self.job = 0
        self.phase = "wait"
        self.phase_t = 0.0
        self.rho = 0.0                        # Gripper 의 축 둘레 각 (처음 자세 대비, rad)
        self.settle = 0
        self.done = False
        self.log = []

    def set_phase(self, name, t):
        self.phase, self.phase_t = name, t
        self.log.append((round(t, 2), U.LEGS[self.job] if self.job < self.n_jobs else "-", name))

    # ---------------- 목표 계산 ----------------

    def tool_R_for(self, side, u, roll_like):
        """툴 축 (flange z) 이 수평 방향 u 를 향하는 회전. 축 둘레 각은 roll_like (지금 툴 회전) 에서 가장 가까운 것"""

        z = u / np.linalg.norm(u)
        x = roll_like[:, 0] - (roll_like[:, 0] @ z) * z
        if np.linalg.norm(x) < 1e-6:
            x = np.cross([0.0, 0.0, 1.0], z)
        x = x / np.linalg.norm(x)
        return np.column_stack([x, np.cross(z, x), z])

    def plan(self, s, t):
        """(팔, 목표 TCP 또는 None, 각속도 벡터 (world, rad/s), 손가락 벌림)"""

        zero = np.zeros(3)
        if self.job >= self.n_jobs:
            if self.phase != "home":
                self.set_phase("home", t)
            self.done = all(np.linalg.norm(s["tcp"][sd] - self.home[sd][0]) < 0.015 for sd in self.home)
            return None, None, zero, 1.0

        leg = U.LEGS[self.job]
        side = U.LEG_SIDE[self.job]
        L = s["legs"][leg]
        tcp, Rt = s["tcp"][side], s["tool_R"][side]
        j6 = np.degrees(s["joints"][side][5])
        el = t - self.phase_t
        u = L["axis"]
        eng, sax = s["sockets"][leg]["engage"], s["sockets"][leg]["axis"]
        hp, hR = self.home[side]
        base = np.array([0.0, U.BASE_Y[side], 0.0])
        az = lambda p: np.arctan2(p[1] - base[1], p[0] - base[0])
        near = lambda target, tol: np.linalg.norm(tcp - target) < tol
        align = lambda Rdes: np.clip(ROT_GAIN * so3_log(Rdes @ Rt.T), -MAX_ROT, MAX_ROT)
        ang = lambda Rdes: np.degrees(np.linalg.norm(so3_log(Rdes @ Rt.T)))

        def canon(axis):
            """툴 축이 axis 를 향하고, 축 둘레 각은 처음 자세를 방위각만큼 돌린 것 + self.rho 인 회전 (완전히 정해진 목표)"""
            ref = rot_z(np.arctan2(axis[1], axis[0]) - az(hp)) @ hR
            return self.tool_R_for(side, axis, ref) @ rot_z(self.rho)

        def radial(pitch_deg):
            """TCP 의 방위각 방향으로 pitch_deg 만큼 아래를 향하는 축 (손목이 옆으로 꺾이지 않는 방향)"""
            a, p = az(tcp), np.deg2rad(pitch_deg)
            return np.array([np.cos(p) * np.cos(a), np.cos(p) * np.sin(a), -np.sin(p)])

        def wind(target):
            """J6 가 target (deg) 이 되도록 축 둘레 각 self.rho 를 조금씩 바꿈"""
            self.rho += float(np.clip(1.5 * np.deg2rad(target - j6), -SPIN_SPEED, SPIN_SPEED)) * self.dt

        if leg in s["seated"] and self.phase in ("spin", "regrip_open", "regrip_wind", "regrip_close"):
            self.set_phase("release", t)
        if el > STEP_TIMEOUT and self.phase not in ("release", "retreat", "wait", "flipwait"):
            print(f"[utter] {leg}: '{self.phase}' 단계가 {STEP_TIMEOUT:.0f} s 안에 끝나지 않음 → 놓고 다음으로")
            self.set_phase("release", t)

        stand = L["near"] - u * 0.08
        free = radial(U.TILT_DEG)                           # 물건을 들지 않았을 때의 툴 축

        if self.phase == "wait":
            if t > 1.0:
                self.rho = 0.0
                self.set_phase("out", t)
            return side, None, zero, 1.0
        if self.phase == "flipwait":                       # 지그가 상판을 돌리는 동안 기다림
            if s["flipped"]:
                self.rho = 0.0
                self.set_phase("out", t)
            return side, None, zero, 1.0
        if self.phase == "out":                            # 먼저 base 에서 멀어짐: 가까우면 teleop 의 안전 규칙이 툴을 세워서
            target = hp + np.array([np.cos(az(hp)), np.sin(az(hp)), 0.0]) * 0.08 + [0.0, 0.0, 0.08]   # 30 deg 자세가 안 됨
            if near(target, 0.008):
                self.set_phase("level", t)
            return side, target, zero, 1.0
        if self.phase == "level":                          # 제자리에서 Gripper 를 30 deg 아래로 (J5 만 움직임)
            if ang(canon(free)) < 2.0:
                self.set_phase("reach", t)
            return side, None, align(canon(free)), 1.0
        if self.phase == "reach":                          # 다리 끝의 뒤쪽으로. 툴 축은 방위각을 따라 돌아 다리 축과 맞게 됨
            if near(stand, 0.006) and ang(canon(free)) < 2.5:
                self.set_phase("posture", t)
            return side, stand, align(canon(free)), 1.0
        if self.phase == "posture":                        # J6 를 한쪽 끝으로 감아 둠
            # 소켓이 팔의 정면에서 옆으로 벗어나 있으면 (실측 치수에서 13 cm) 거기서는 J4 가 약 45 deg 돌아가 있고 같은 툴 회전에
            # J6 가 약 40 deg 밀린다. 안쪽 (Y 가 작은 쪽) 으로 벗어나면 − 쪽으로 밀려, −WIND 에서 출발했을 때 옮기는 중에
            # 한계 (−120 deg) 에 닿아 툴 방향이 20~30 deg 틀어졌다. 그때는 +WIND 로 잡는다.
            # 첫 번째 돌리기는 짧아지고, 그 뒤로는 소켓에서 −WIND 로 되감아 돌린다
            start = WIND if eng[1] < base[1] - 0.05 else -WIND
            wind(start)
            if abs(j6 - start) < 4.0 and near(stand, 0.008):
                self.set_phase("onto", t)
            return side, stand, align(canon(u)), 1.0
        if self.phase == "onto":
            target = L["near"] + u * BITE
            # 목표에 닿은 순간이 아니라 0.4 초 동안 머문 뒤에 잡는다 (닿자마자 잡으면 팔이 아직 움직이는 중이라 빗나갔음)
            self.settle = self.settle + 1 if near(target, 0.004) and ang(canon(u)) < 2.0 else 0
            if self.settle >= 12:
                self.settle = 0
                self.set_phase("close", t)
            return side, target, align(canon(u)), 1.0
        if self.phase == "close":
            if el > 1.2:
                self.lift_to = tcp + np.array([0.0, 0.0, LIFT])
                self.set_phase("lift", t)
            return side, None, zero, 0.0
        if self.phase == "lift":
            if near(self.lift_to, 0.006):
                self.set_phase("carry", t)
            return side, self.lift_to, zero, 0.0

        # 여기부터는 잡은 다리의 끝과 축으로 제어: 다리 축 → 소켓 축, 다리 끝 → 목표점
        w_axis = np.clip(ROT_GAIN * np.cross(u, sax), -MAX_ROT, MAX_ROT)
        tilt = np.degrees(np.arccos(np.clip(u @ sax, -1.0, 1.0)))
        if self.phase == "carry":
            # 옮기는 동안 다리 축은 TCP 의 방위각을 따라 돌린다 (제자리에서 옆으로 돌리면 손목 J4 가 크게 돌아감).
            # 다리 끝이 소켓 앞 3 cm 안에 오면 소켓 축에 정확히 맞춘다. 그때는 TCP 가 소켓 축 위에 있어 두 방향이 거의 같다.
            pre = eng - sax * 0.05
            # 소켓 앞 지점은 받침보다 낮고 옆에 있다. 바로 가면 다리 끝이 받침의 턱에 걸려 Gripper 안에서 다리가 돌아가 빠졌다.
            # 그래서 옆으로 6 cm 넘게 떨어져 있는 동안은 CARRY_CLEAR 만큼 위를 지나간다
            if np.linalg.norm((pre - L["tip"])[:2]) > 0.06:
                pre = pre + np.array([0.0, 0.0, CARRY_CLEAR])
            err = pre - L["tip"]
            close_in = np.linalg.norm(eng - sax * 0.05 - L["tip"]) < 0.03
            w = w_axis if close_in else np.clip(ROT_GAIN * np.cross(u, radial(U.TILT_DEG)), -MAX_ROT, MAX_ROT)
            if np.linalg.norm(err) < 0.004 and tilt < 1.5:
                self.set_phase("approach", t)
            return side, tcp + err, w, 0.0
        if self.phase == "approach":
            if leg in s["engaged"]:
                # 지금 Gripper 의 축 둘레 각을 기준으로 삼는다 (옮기는 동안 조금 달라졌을 수 있음)
                M = self.tool_R_for(side, sax, rot_z(np.arctan2(sax[1], sax[0]) - az(hp)) @ hR).T @ Rt
                self.rho = float(np.arctan2(M[1, 0], M[0, 0]))
                self.set_phase("spin", t)
                return side, None, zero, 0.0
            err = eng - L["tip"]
            ax = float(err @ sax)                           # 축 방향으로는 천천히
            err = err - ax * sax + min(ax, 0.012) * sax
            return side, tcp + err, w_axis, 0.0
        # 나사가 물린 뒤에는 Gripper 를 "소켓 축 위의 정해진 점" 에 둔다 (다리 끝을 따라가게 하면 다리와 팔이 함께 옆으로
        # 흘러 나사 결합이 벌어졌다). 들어간 깊이 = 돈 바퀴 수 × LEAD
        on_axis = eng + sax * (s["turns"][leg] * U.LEAD) - sax * (U.LEG_LEN - BITE)
        if self.phase == "spin":
            if j6 > WIND - 3.0:
                self.set_phase("regrip_open", t)
            if ang(canon(sax)) < 15.0:                    # 실제 방향이 따라온 만큼만 목표를 앞으로 (앞서 달아나면 180 deg 를 넘어 뒤집힘)
                self.rho += SPIN_SPEED * self.dt          # 축 둘레 각을 올리면 J6 가 돌아 다리가 돈다
            return side, on_axis, align(canon(sax)), 0.0
        if self.phase == "regrip_open":
            if el > 0.8 and s["gap"][side] > 0.06:          # 손가락이 충분히 벌어진 뒤에 되감는다
                self.set_phase("regrip_wind", t)
            return side, None, zero, 1.0
        if self.phase == "regrip_wind":
            wind(-WIND)
            if abs(j6 + WIND) < 4.0 and near(on_axis, 0.004):
                self.set_phase("regrip_close", t)
            return side, on_axis, align(canon(sax)), 1.0
        if self.phase == "regrip_close":
            if el > 1.0:
                self.set_phase("spin", t)
            return side, None, zero, 0.0
        if self.phase == "release":
            if el > 1.2:
                self.set_phase("retreat", t)
            return side, None, zero, 1.0
        if self.phase == "retreat":
            back = L["near"] - u * 0.10
            if el < 2.0:
                return side, back, zero, 1.0
            if el < 7.0:                                   # 제자리에서 J6 를 풀고 30 deg 아래 방향으로
                wind(0.0)
                return side, back, align(canon(free)), 1.0
            self.rho = 0.0
            Rhome = rot_z(az(tcp) - az(hp)) @ hR
            if (near(hp, 0.02) and ang(Rhome) < 5.0) or el > 18.0:
                self.job += 1
                nxt = "home" if self.job >= self.n_jobs else ("flipwait" if self.job == 2 and not s["flipped"] else "out")
                self.set_phase(nxt, t)
            return side, hp, align(Rhome), 1.0
        return side, None, zero, 1.0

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
                if tt > 1.0:
                    self.home = {sd: (s["tcp"][sd].copy(), s["tool_R"][sd].copy()) for sd in s["tcp"]}
            else:
                side, target, w, grip = self.plan(s, tt)
                movers = [(side, target, w)] if side is not None else []
                if side is None and self.phase == "home":
                    movers = [(sd, self.home[sd][0], np.zeros(3)) for sd in self.home]
                else:
                    self.grip[side] = grip
                for sd, tg, ww in movers:
                    if tg is not None:
                        v = GAIN * (np.asarray(tg) - s["tcp"][sd])
                        sp = np.linalg.norm(v)
                        if sp > MAX_SPEED:
                            v *= MAX_SPEED / sp
                        self.hand[sd] = self.hand[sd] + v * self.dt
                    if np.linalg.norm(ww) > 0:
                        self.R[sd] = so3_exp(ww * self.dt) @ self.R[sd]
                nm = U.LEGS[self.job] if self.job < self.n_jobs else "done"
                turns = s["turns"].get(nm, 0.0) if self.job < self.n_jobs else 0.0
                text = f"{nm}: {self.phase}  turns {turns:.2f}/{U.TURNS}  seated {len(s['seated'])}/4"

        img = np.full((self.height, self.width, 3), 30, np.uint8)
        cv2.putText(img, text, (8, 470), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
        states = {}
        for sd in self.sides:
            palm, Rh, valid = self.hand[sd].copy(), self.R[sd].copy(), True
            if self.noise is not None:        # 조작자가 뜻한 손 자세 + 손 추정이 틀린 양 (위치는 base 축, 방향은 손 좌표축)
                dp, dr, valid = self.noise.at(sd, self.n)
                palm, Rh = palm + dp, Rh @ so3_exp(dr)
            states[sd] = HumanState(t=t, hand_valid=valid, palm=palm, R_hand=Rh, grip_ratio=float(self.grip[sd]))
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
