"""공개 G1 데이터 블록(꽂기→조이기) → piper_teleop ArmTeleop(원본) → MuJoCo 양팔 Piper 재생 (exp007).

데이터 → '사람 손' 입력 (HumanState):
- 손 위치 palm = G1 손목(관절 FK, menagerie g1) + R·o_perp  (o_perp: 조이기 고정점 분석의 손목→다리 중심선 수직 오프셋,
  results/exp007/g1_grasp_geometry_v1.json). 왼손은 o_perp 의 y 부호 반전.
- 손 방향 R_hand = G1 손목 회전 (골반 좌표). teleop 회전 모드 'yaw' (수직축 성분만 → 툴을 수직축으로 돌림 = 다리 조이기).
- 그립 = 블록의 hand_cmd 를 꽂기/조이기 구간별 적응 기준으로 닫힘/열림 (g1_data.grip_closed_mask).
데이터 정리 (물리 제약 투영, 문서화): 조이기 중 손이 닫힌 구간에서는 가상 집기점이 다리 축 위에 고정이어야 하므로 그 구간 xy 를 고정점 c 로.
좌표 맞춤: 첫 '조이기 잡기' 순간의 오른손 집기점 → 시뮬 오른쪽 구멍 축 위, 스터드 끝이 start_depth 만큼 들어간 높이 (+ 시뮬 집기 높이 g).
  즉 데이터에서는 상대 움직임만 쓰고 절대 높이·위치는 쓰지 않음 (작업면 높이 추정이 데이터만으로 일관되지 않음: 2026-11-10 분석).
teleop 설정 (원본 상수 값만 바꿈, 코드 수정 없음): 적응 스케일 끔(1:1), 손가락 움직일 때 팔 고정 끔(재생 충실도), FOLLOW_AZIMUTH 끔.
"""
from __future__ import annotations

import json
import os
import types

import numpy as np

from casil.teleop_sim import mj_kin
from casil.teleop_sim.g1_data import G1FK, closed_runs, fit_fixed_point, grip_closed_mask
from casil.teleop_sim.scene import ARMS, DualPiperSim
from casil.teleop_sim.sim_arm import MujocoPiperArm
from casil.teleop_sim.upstream import HumanState, load

_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
GEOM_JSON = os.path.join(_ROOT, "results", "exp007", "g1_grasp_geometry_v1.json")
G_SIM = 0.155             # ⚠️ 시뮬 집기 높이: 스터드 끝 → 집기점. 0.075 (집기점 z≈0.10) 에서는 시작 자세 J5 ≈ −60° (한계 −70°) 라
                          #    −50° 조이기 끝이 IK 한계 밖 → teleop 이 위치 오차(최대 4 cm)를 받아들여 다시 잡을 때마다 누적 → 다리 끌려나옴
                          #    (2026-11-10 twist_diag). 집기점 z≈0.18 + 툴 20° 에서 연속 ±48°, 시작 J5 −24° (yaw_range 분석)
SIDE_PITCH_DEG = 20.0     # 옆 잡기 툴 기울기
CLOSE_SETTLE_DEG = 2.0    # 그리퍼 닫기는 팔이 목표에 도착(관절 오차 이 값 이하)한 뒤 — 되돌리며 닫으면 다리를 거꾸로 돌림 (twist_diag: −18°/회)
CLOSE_MAX_WAIT = 0.5      # s
FPS = 30.0


def side_rot(az, pitch_deg=SIDE_PITCH_DEG):
    p = np.deg2rad(pitch_deg)
    z = np.array([np.cos(p) * np.cos(az), np.cos(p) * np.sin(az), -np.sin(p)])
    y = np.array([-np.sin(az), np.cos(az), 0.0])
    return np.stack([np.cross(y, z), y, z], 1)


def twist_yaw(R, R0):
    """R R0ᵀ 의 수직축(swing-twist) 성분 (teleop 'yaw' 모드와 같은 식)."""
    dR = R @ R0.T
    return 2.0 * np.arctan2(dR[1, 0] - dR[0, 1], 1.0 + np.trace(dR))


class Retarget:
    def __init__(self, block, fk: G1FK, geom=None, smooth=5):
        geom = geom or json.load(open(GEOM_JSON, encoding="utf-8"))
        o = {"R": np.array(geom["o_perp_R"]), "L": np.array(geom["o_perp_R"]) * [1, -1, 1]}
        self.b = block
        W = fk.wrist_poses(block["q"])
        self.R = {s: W[s][1] for s in "LR"}
        self.p = {s: W[s][0] + np.einsum("tij,j->ti", W[s][1], o[s]) for s in "LR"}
        T = len(block["t"])
        self.closed = {}
        for s in "LR":
            c = np.zeros(T, bool)
            for ph in (0, 1):
                c |= grip_closed_mask(block, s, phase=ph)
            self.closed[s] = c
        # 조이기 잡기 구간: 집기점 xy 를 고정점으로
        self.runs = closed_runs(block, "R", min_len=12, phase=1)
        pR = self.p["R"].copy()
        for s, e in self.runs:
            oo, c, rms = fit_fixed_point(self.p["R"][s:e] - np.einsum("tij,j->ti", self.R["R"][s:e], np.zeros(3)), self.R["R"][s:e])
            # fit 는 손목이 아니라 집기점 궤적에 대해: p + R·oo = c → 집기점 보정량 oo 가 작으면 xy 를 c 로
            pR[s:e, :2] = c[:2]
        if smooth > 1:
            k = np.ones(smooth) / smooth
            for s in "LR":
                src = pR if s == "R" else self.p["L"]
                self.p[s] = np.stack([np.convolve(np.pad(src[:, j], (smooth // 2, smooth - 1 - smooth // 2), mode="edge"), k, "valid") for j in range(3)], 1)
        else:
            self.p["R"] = pR
        self.k_anchor = self.runs[0][0] if self.runs else int(np.argmax(block["phase"] == 1))
        self.T = T
        yR = np.array([twist_yaw(self.R["R"][t], self.R["R"][0]) for t in range(T)])
        yL = np.array([twist_yaw(self.R["L"][t], self.R["L"][0]) for t in range(T)])
        self.yaw = {"R": np.unwrap(yR), "L": np.unwrap(yL)}
        # 그립 판정 물리 보정: 조이기 구간에서 손이 되감는 방향(+)으로 20°/s 넘게 돌면 '놓음' (쥔 채 되감으면 다리가 풀림).
        # Dex1 은 되감을 때 조금만 벌려 적응 기준으로 '닫힘' 판정되는 프레임이 있음 — 전체 되감기 프레임의 14 % (2026-11-10, 120 블록)
        rate = np.gradient(np.convolve(self.yaw["R"], np.ones(5) / 5, "same")) * FPS
        back = (block["phase"] == 1) & (rate > np.deg2rad(20))
        self.closed["R"] = self.closed["R"] & ~back
        self.n_back_fix = int((back & grip_closed_mask(block, "R", phase=1)).sum())
        self.data_twist_deg = float(np.degrees(sum(np.unwrap(yR[s:e])[-1] - np.unwrap(yR[s:e])[0] for s, e in self.runs)))

    def mapped(self, hole_world, start_depth, base):
        """시뮬 세계 좌표로 옮긴 집기점 궤적 {side: (T,3)} — 오프셋 Δ 는 양손 공통."""
        target = np.array([hole_world[0], hole_world[1], hole_world[2] - start_depth + G_SIM])
        delta = target - self.p["R"][self.k_anchor]
        return {s: self.p[s] + delta for s in "LR"}, delta

    def human_state(self, side, k):
        return HumanState(t=k / FPS, hand_valid=True, palm=self.p[side][k].copy(), R_hand=self.R[side][k].copy(),
                          grip_ratio=0.0 if self.closed[side][k] else 1.0)


def teleop_setup(up):
    """원본 teleop 의 설정 상수만 바꿈 (코드 수정 없음)."""
    T = up.teleop
    T.FINGER_MOTION_RATE = 1e9
    T.FOLLOW_AZIMUTH = False
    # 원본: 위치 오차 2 cm 까지는 그대로 받고(경고만), 4 cm 까지 허용 → 조이기 회전 한계에서 TCP 가 다리 축을 벗어남.
    # 2 mm 넘으면 위치 우선 IK(툴 방향을 최대 30° 양보)로, 1 cm 넘으면 목표 무시.
    T.IK_REACH_WARN_M = 0.002
    T.IK_REJECT_M = 0.01
    # J4 → 0 당김 끔: 옆 잡기 조이기에서는 J4 가 크게 움직여야 하는데, 당김이 손목을 특이점(J5≈0) 쪽으로 몰아 IK 실패 (twist_diag)
    T.IK_REST_WEIGHT = np.zeros(6)
    return T


class CloseGate:
    """데이터가 '닫기' 로 바뀌어도 팔이 목표에 도착할 때까지(또는 CLOSE_MAX_WAIT) 열린 채로 둠. 실제 닫힌 순간을 알려줌."""

    def __init__(self, closed0):
        self.closed = closed0
        self.wait_t = None

    def __call__(self, want_closed, arm, t):
        """닫기·열기 모두: 팔이 목표에 도착(명령 관절 오차 ≤ CLOSE_SETTLE_DEG)하거나 CLOSE_MAX_WAIT 지나면 바꿈.
        열기도 기다리는 이유: 팔이 데이터의 조이기 회전을 다 따라가기 전에 열면 회전이 버려짐 (2026-11-10 합성 시험)."""
        if want_closed != self.closed:
            self.wait_t = t if self.wait_t is None else self.wait_t
            settled = np.max(np.abs(arm.q_target - arm.q_cmd)) < np.deg2rad(CLOSE_SETTLE_DEG)
            if settled or t - self.wait_t >= CLOSE_MAX_WAIT:
                self.closed, self.wait_t = want_closed, None
                return want_closed, True
            return self.closed, False
        self.wait_t = None
        return self.closed, False


def global_ik(K, T_target, tcp, rng, n=60, prefer=None, good_margin_deg=40.0):
    """무작위 시작 IK, 손목 관절(J4–J6) 한계 여유가 큰 해. 여유 good_margin_deg 이상인 해를 찾으면 바로 멈춤."""
    best, bs = None, None
    for k in range(n):
        q0 = prefer if (k == 0 and prefer is not None) else rng.uniform(K.JOINT_MIN, K.JOINT_MAX)
        q, pe, re = K.ik(T_target, q0, tcp, iterations=150, damping=0.005)
        if pe < 1e-3 and re < 1e-2:
            margin = np.min(np.minimum(q - K.JOINT_MIN, K.JOINT_MAX - q)[3:])     # 손목 관절 한계 여유
            score = -margin + 0.1 * abs(q[3])
            if best is None or score < bs:
                best, bs = q, score
            if margin >= np.deg2rad(good_margin_deg):
                break
    return best


LEFT_PRESS_Z = 0.035      # 왼손 집기점 높이 (세계 z). 데이터: G1 왼손은 조이기 내내 닫힌 채 상판 구석(돌기)을 잡음 → 시뮬 상판엔 돌기가 없어
                          # 패드 아래 끝(집기점 −≈13 mm)이 상판 윗면(0.025)을 누르는 높이로 대체. 안 누르면 조이기 반력에 상판이 23 mm 밀림
LEFT_TABLE_Z = 0.030      # 왼팔만 teleop 바닥 한계(--table-z)를 0.03 으로 (기본 0.05 면 누를 수 없음)
LEFT_PITCH_DEG = 90.0     # 왼팔 툴 수직 아래 (누르기만 함; 옆 잡기 20° 로는 이 높이 IK 해 없음 2026-11-10)


def arm_pitch(a):
    return LEFT_PITCH_DEG if a == "L" else SIDE_PITCH_DEG


def reanchor_measured(tele, arm, sim, a, st):
    """기준 재설정을 '명령 자세' 대신 '측정 자세' 로: 다리·상판이 밀려 팔이 명령에서 벗어난 만큼을 버림 (힘겨루기 누적 방지).
    원본 ArmTeleop.reanchor(st, q) 의 q 인자 사용 + 속도 제한 상태(q_cmd)도 측정값으로 (실시간 스레드를 멈추지 않게 잠금 안에서만 바꿈)."""
    q = sim.q(a)
    with arm._lock:
        arm._q_cmd = q.copy()
        arm._q_target = q.copy()
    tele.reanchor(st, q=q)


def _new_teleops(up, T, sim, K, q0, opts, grip0):
    tele, arms = {}, {}
    for a in ARMS:
        spec = T.RobotSpec(name=f"PiPER-{a}", K=K, ready_deg=np.rad2deg(q0[a]), zero_deg=np.zeros(6), tcp_offset=mj_kin.TCP_OFFSET,
                           engage_ok=lambda q: np.rad2deg(q[1]) >= 20.0)
        spec.ws_min = np.array([0.10, -0.40, LEFT_TABLE_Z if a == "L" else 0.05]); spec.ws_max = np.array([0.55, 0.40, 0.55])
        arm = MujocoPiperArm(sim, a, K)
        arm.start_sim_time(q0[a])
        arm.set_gripper(grip0[a])
        tele[a] = T.ArmTeleop("left" if a == "L" else "right", spec, arm, opts)
        tele[a].grip_closed = grip0[a] < 0.5
        arms[a] = arm
    return tele, arms


class SyntheticTwist:
    """시험용 가짜 '데이터': 손 위치 고정, 닫힌 채 수직축 −step° 회전 → 열기 → 되돌리기 → 닫기 반복 (Retarget 과 같은 인터페이스)."""

    def __init__(self, cycles=6, step_deg=50.0, t_rot=1.5, t_open=0.4, t_back=0.8, t_close=0.4):
        seq = []
        for _ in range(cycles):
            seq += [("rot", int(t_rot * FPS))] + [("open", int(t_open * FPS))] + [("back", int(t_back * FPS))] + [("close", int(t_close * FPS))]
        yaw, Y, C = 0.0, [], []
        for ph, n in seq:
            for _ in range(n):
                if ph == "rot":
                    yaw -= np.deg2rad(step_deg) / n
                elif ph == "back":
                    yaw += np.deg2rad(step_deg) / n
                Y.append(yaw); C.append(ph in ("rot", "close"))
        self.T = len(Y)
        Rz = lambda a: np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1.0]])
        self.R = {"R": np.array([Rz(a) for a in Y]), "L": np.repeat(np.eye(3)[None], self.T, 0)}
        self.p = {"R": np.repeat(np.array([[0.30, -0.15, 0.10]]), self.T, 0), "L": np.repeat(np.array([[0.30, 0.15, 0.10]]), self.T, 0)}
        self.closed = {"R": np.array(C), "L": np.ones(self.T, bool)}
        self.yaw = {"R": np.array(Y), "L": np.zeros(self.T)}
        self.k_anchor = 0
        self.runs = [(0, 1)]
        self.data_twist_deg = -step_deg * cycles
        self.b = dict(episode=-1, block=-1)

    def mapped(self, hole_world, start_depth, base):
        target = np.array([hole_world[0], hole_world[1], hole_world[2] - start_depth + G_SIM])
        delta = target - self.p["R"][0]
        return {s: self.p[s] + delta for s in "LR"}, delta

    def human_state(self, side, k):
        return HumanState(t=k / FPS, hand_valid=True, palm=self.p[side][k].copy(), R_hand=self.R[side][k].copy(),
                          grip_ratio=0.0 if self.closed[side][k] else 1.0)


STATS_JSON = os.path.join(_ROOT, "results", "exp007", "g1_twist_stats_v1.json")


class StatTwist(SyntheticTwist):
    """공개 G1 데이터 조이기 사이클 분포에서 뽑은 '손' 입력 (exp007 v1 시연 생성).
    사이클 = (잡고 돌리는 각 rot, 되감는 각 back, 잡은 시간 t_closed, 놓은 시간 t_open) 을 데이터 표본 4,419 개에서 통째로 복원추출
    (항목 간 상관 유지, results/exp007/g1_twist_stats_v1.json). 돌리기는 매끈한 cos 속도 곡선, 놓은 시간의 앞 25 % 는 멈춤 후 되감기.
    손 위치는 고정 (G1 은 조이는 동안 다리 축 위, 고정점 잔차 9 mm) — 위치 처리는 replay_twist 의 다리 축 중심 회전이 맡음."""

    TIME_SCALE = 1.5     # 사람 동작을 로봇이 1.5 배 느리게 실행: G1 잡은 시간 중간값 1.1 s 에 −52° 면 손목이 순간 70°/s 이상 →
                         # teleop 관절 속도 제한 60°/s 에 걸려 다리 회전 = 명령의 ~30 % (2026-11-10 seed 1–3)

    def __init__(self, seed, cycles=30, stats=None, time_scale=None):
        st = stats or json.load(open(STATS_JSON, encoding="utf-8"))["samples"]
        ts = self.TIME_SCALE if time_scale is None else time_scale
        rng = np.random.default_rng(seed)
        n = len(st["rot_deg"])
        Y, C, self.cycle_params = [], [], []
        yaw = 0.0
        for _ in range(cycles):
            j = int(rng.integers(n))
            rot, back = np.deg2rad(st["rot_deg"][j]), np.deg2rad(st["back_deg"][j])
            n_c, n_o = max(int(ts * st["t_closed"][j] * FPS), 6), max(int(ts * st["t_open"][j] * FPS), 6)
            self.cycle_params.append((st["rot_deg"][j], st["back_deg"][j], st["t_closed"][j], st["t_open"][j]))
            s = (1 - np.cos(np.linspace(0, np.pi, n_c))) / 2
            Y += list(yaw + rot * s); C += [True] * n_c
            yaw += rot
            # 되감기: 사이클 시작 각으로 복귀 (±3° 잡음). 데이터의 back − |rot| 차이를 그대로 쓰면 사이클마다 표류가 쌓여
            # Piper 연속 회전 범위(±48°)를 넘음 — 되감는 시간은 데이터 표본 그대로
            back = -rot + np.deg2rad(rng.normal(0, 3.0))
            n_hold = max(int(0.25 * n_o), 2)
            s2 = (1 - np.cos(np.linspace(0, np.pi, n_o - n_hold))) / 2
            Y += [yaw] * n_hold + list(yaw + back * s2); C += [False] * n_o
            yaw += back
        self.T = len(Y)
        Rz = lambda a: np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1.0]])
        self.R = {"R": np.array([Rz(a) for a in Y]), "L": np.repeat(np.eye(3)[None], self.T, 0)}
        self.p = {"R": np.repeat(np.array([[0.30, -0.15, 0.10]]), self.T, 0), "L": np.repeat(np.array([[0.30, 0.15, 0.10]]), self.T, 0)}
        self.closed = {"R": np.array(C), "L": np.ones(self.T, bool)}
        self.yaw = {"R": np.array(Y) - np.array(Y)[0], "L": np.zeros(self.T)}
        self.k_anchor = 0
        self.runs = [(0, 1)]
        self.data_twist_deg = float(sum(c[0] for c in self.cycle_params))
        self.b = dict(episode=-1, block=-1)


def axis_locked_palm(tele, sim, st):
    """오른손 손 입력(palm)을 바꿔 teleop 위치 목표의 xy 가 '측정한 다리 축' 위에 오게 함 (z 는 데이터 상대 변화 그대로).
    teleop camera 매핑: 목표 p = ref.T + (palm − ref.palm) → palm' = ref.palm + (p_axis − ref.T) 의 xy 성분만 교체."""
    ref = tele.ref
    tip, ax, _ = sim.leg_pose()
    p_ref = ref["T"][:3, 3]
    z_t = p_ref[2] + (st.palm[2] - ref["palm"][2])
    s = (z_t - tip[2]) / max(ax[2], 0.3)
    p_axis = tip + s * ax - sim.base["R"]
    palm = st.palm.copy()
    palm[:2] = ref["palm"][:2] + (p_axis[:2] - p_ref[:2])
    st.palm = palm
    return st


def grasp_offset_tool(sim, arm="R"):
    """툴(TCP) 좌표에서 본 '다리 중심선 위 점' (TCP 높이에서). 잡을 때마다 측정."""
    p, R = sim.tcp_world(arm)
    tip, ax, _ = sim.leg_pose()
    s = (p[2] - tip[2]) / max(ax[2], 0.3)
    return R.T @ (tip + s * ax - p)


GRASP_Z_RANGE = (0.08, 0.36)   # 구멍 높이 기준 다시 잡는 높이 범위 (다리 0.4 m 안)


def concentric_palm(tele, sim, st, o_tool, arm="R", closed=True, hole_fixed=None, z_open=None):
    """툴 회전을 '다리 축 둘레' 로: teleop 이 이번 프레임에 낼 툴 방향 R (원본 ArmTeleop.orient, yaw 모드) 에 대해
    TCP 목표 p = c − R·o_tool (c = 현재 구멍 축 위, 잡은 높이의 점) 가 되도록 손 입력 palm 의 xy 를 바꿈. z 는 데이터 상대 변화 그대로.
    이유: TCP 둘레로 돌리면 손 안 다리 중심이 TCP 와 어긋난 만큼 다리가 옆으로 밀려 기울고(14°), 열린 손가락에 걸려 되감김 (2026-11-10)."""
    ref = tele.ref
    p_ref = ref["T"][:3, 3]
    R = tele.orient(st, p_ref, ref, twist_rate=False)
    # 회전 중심: 에피소드 시작 때 구멍 위치(세계 고정). '현재 구멍' 을 쓰면 상판이 밀릴 때 목표도 따라가 되먹임으로 9–52 mm 밀림
    # (버그 수정 뒤 데이터 블록 0,1,2,4 재생, 2026-11-10) — 고정 기준이면 팔이 다리를 통해 상판을 제자리로 붙잡음
    hole = (sim.hole_world(sim.hole_R) if hole_fixed is None else np.asarray(hole_fixed)) - sim.base[arm]
    # 높이: 쥔 동안은 기준 높이 고정 (나사 물린 다리를 쥔 채 올리면 상판까지 끌려 밀림 — 블록 0 에서 손 0.19→0.33 m, 2026-11-10),
    # 연 동안만 데이터 상대 높이 변화 (G1 은 다시 잡을 때 다리를 따라 높이를 바꿈), 다리 범위 안으로 제한
    # z_open (팔 base 기준 절대 높이) 을 주면 연 동안 '직전 기준 + 상대 변화' 대신 그 높이로 — 닫는 순간 측정 자세에 실린 높이 오차가
    # 다음 잡기로 넘어가 쌓이지 않게 (2026-11-11 높이 누적 분석). None = 이전 동작 그대로
    z_rel = p_ref[2] + (st.palm[2] - ref["palm"][2]) if z_open is None else z_open
    z_t = p_ref[2] if closed else np.clip(z_rel, hole[2] + GRASP_Z_RANGE[0], hole[2] + GRASP_Z_RANGE[1])
    c = np.array([hole[0], hole[1], z_t + (R @ o_tool)[2]])
    p = c - R @ o_tool
    palm = st.palm.copy()
    palm[:2] = ref["palm"][:2] + (p[:2] - p_ref[:2])
    palm[2] = ref["palm"][2] + (z_t - p_ref[2])
    st.palm = palm
    return st


HOME_Q = np.array([0.0, 1.57, -1.3485, 0.0, 0.0, 0.0])     # menagerie keyframe (구멍 위치 읽기용 임시 리셋)


def replay_twist(block, fk, sim: DualPiperSim | None = None, seed=0, record=True, max_sec=None, reanchor=True,
                 axis_lock=False, left_press=True, rt=None, concentric=True, top_jitter=(0.0, 0.0), g_sim=None,
                 bias_extra_deg=0.0, stop_when_tight=False, leg_yaw=0.0):
    """조이기 구간만 재생 (v1). 시작: 다리가 오른쪽 구멍에 나사 맞물림(start_depth) 상태로 오른손에 쥐어짐.
    데이터 시작 = 블록의 첫 '조이기 잡기' 프레임. reanchor=True: 데이터 그립이 바뀔 때마다 teleop 클러치처럼 기준 재설정
    (손-다리 관계가 잡을 때마다 달라지는 것을 흡수; 원본 ArmTeleop.reanchor 사용)."""
    up = load()
    T = teleop_setup(up)
    sim = sim or DualPiperSim()
    K = mj_kin.make(up)
    rng = np.random.default_rng(seed)
    rt = rt or Retarget(block, fk)
    block = block or rt.b
    if not rt.runs:
        return dict(ok=False, reason="no twist grasp", episode=block["episode"], block=block["block"]), None
    init = init_episode(sim, K, up, rt, rng, top_jitter, g_sim, bias_extra_deg, leg_yaw, left_press)
    if "fail" in init:
        return dict(ok=False, reason=init["fail"], episode=block["episode"], block=block["block"]), None
    k0, hole, P, delta, q0, grip0 = (init[k] for k in ("k0", "hole", "P", "delta", "q0", "grip0"))
    return _run_twist(up, T, sim, K, rt, block, k0, hole, P, delta, q0, grip0, record, max_sec, reanchor, axis_lock, left_press,
                      concentric, stop_when_tight)


def init_episode(sim, K, up, rt, rng, top_jitter=(0.0, 0.0), g_sim=None, bias_extra_deg=0.0, leg_yaw=0.0, left_press=True):
    """조이기 에피소드 시작 상태: 상판 배치 → 구멍 위치 → 양팔 시작 자세(IK) → 다리를 구멍에 물린 채 오른손에 쥠 → 나사 맞물림.
    시연 생성(replay_twist)과 정책 평가(twist_policy)가 같은 함수로 같은 초기조건을 만듦."""
    k0 = rt.k_anchor
    u = sim.sc.utter
    g = G_SIM if g_sim is None else g_sim
    # 구멍 위치는 이번 에피소드 상판 배치로 리셋한 뒤 읽음 (이전: 리셋 전에 읽어 앞 에피소드에서 밀린 상판 위치를 썼음 — 2026-11-10 버그 수정)
    sim.reset({a: HOME_Q for a in ARMS}, {a: 1.0 for a in ARMS}, top_xy_jitter=top_jitter, settle_steps=1)
    hole = sim.hole_world(sim.hole_R)
    P, delta = rt.mapped(hole, u.thread.start_depth + 0.0005, None)
    P["R"] = P["R"] + np.array([0.0, 0.0, g - G_SIM])
    P["L"] = P["L"] + np.array([0.0, 0.0, (LEFT_PRESS_Z if left_press else 0.12) - P["L"][k0, 2]])
    q0, grip0 = {}, {"R": 0.0, "L": 0.0 if rt.closed["L"][k0] else 1.0}
    for a in ARMS:
        pb = P[a][k0] - sim.base[a]
        az = np.arctan2(pb[1], pb[0])
        y = rt.yaw[a][k0:] - rt.yaw[a][k0]
        bias = -(np.max(y) + np.min(y)) / 2 + (np.deg2rad(bias_extra_deg) if a == "R" else 0.0)
        Rt = up.teleop.rot_z(bias) @ side_rot(az, arm_pitch(a))
        Tt = np.eye(4); Tt[:3, :3] = Rt; Tt[:3, 3] = pb
        q = global_ik(K, Tt, mj_kin.TCP_OFFSET, rng)
        if q is None:
            return dict(fail=f"start IK fail {a}")
        q0[a] = q
    tcp0 = P["R"][k0]
    tip0 = np.array([hole[0], hole[1], tcp0[2] - g])
    sim.reset(q0, {"L": grip0["L"], "R": 1.0}, leg_pose=(tip0, leg_yaw), close_R=True, top_xy_jitter=top_jitter)
    sim.threads[0].force_engage()
    return dict(k0=k0, hole=hole, P=P, delta=delta, q0=q0, grip0=grip0)


def _run_twist(up, T, sim, K, rt, block, k0, hole, P, delta, q0, grip0, record, max_sec, reanchor, axis_lock, left_press,
               concentric, stop_when_tight):
    opts = types.SimpleNamespace(pos_scale=1.0, rot_mode="yaw", adaptive=False, grip_mode="binary", grip_follow=True,
                                 mirror=np.eye(3), mapping="camera", twist_boost=False, abs_origin=np.array([0, 0, 0.3]), dry_run=False)
    tele, arms = _new_teleops(up, T, sim, K, q0, opts, grip0)
    for a in ARMS:
        tele[a].arm_len_fn = None
        tele[a].engage(rt.human_state(a, k0))
        if not tele[a].engaged:
            return dict(ok=False, reason=f"engage fail {a}: {tele[a].warn}", episode=block["episode"], block=block["block"]), None
    k_end = rt.T if max_sec is None else min(rt.T, k0 + int(max_sec * FPS))
    rec = {k: [] for k in ("t", "k", "qL", "qR", "gL", "gR", "tauR", "tauL", "tcpL", "tcpR", "leg_tip", "leg_axis", "leg_R", "hole",
                           "cmdL", "cmdR", "gcmdL", "gcmdR", "turns", "depth", "engaged", "tight")} if record else None
    tick_dt = arms["R"].command_dt
    next_tick = sim.time
    warn_counts = {a: {} for a in ARMS}
    n_reanchor = 0
    gates = {a: CloseGate(bool(rt.closed[a][k0])) for a in ARMS}
    o_tool = grasp_offset_tool(sim)
    tight_at, k_last = None, k0
    for k in range(k0, k_end):
        k_last = k
        if stop_when_tight and tight_at is not None and k - tight_at >= int(0.5 * FPS):
            break
        for a in ARMS:
            if a == "L" and left_press:
                # 왼팔: 데이터 손 움직임을 따르지 않고 처음 누른 자세 유지 (G1 왼손은 상판 돌기를 잡고 움직였지만 시뮬 상판엔 돌기가 없어
                # 그 움직임을 따르면 누른 채 상판을 끌고 감 — 블록 1·2 에서 180 mm, 2026-11-10)
                continue
            st = rt.human_state(a, k)
            eff, changed = gates[a](bool(rt.closed[a][k]), arms[a], k / FPS)
            st.grip_ratio = 0.0 if eff else 1.0
            if axis_lock and a == "R":
                st = axis_locked_palm(tele[a], sim, st)
            if concentric and a == "R":
                st = concentric_palm(tele[a], sim, st, o_tool, closed=eff, hole_fixed=hole)
            tele[a].step(st)
            if reanchor and changed:
                reanchor_measured(tele[a], arms[a], sim, a, st)
                n_reanchor += a == "R"
                if a == "R" and eff:
                    o_tool = grasp_offset_tool(sim)
            if tele[a].warn:
                w = tele[a].warn.split("(")[0].strip()
                warn_counts[a][w] = warn_counts[a].get(w, 0) + 1
        t_end = (k - k0 + 1) / FPS
        while sim.time < t_end - 1e-9:
            if sim.time >= next_tick - 1e-9:
                for a in ARMS:
                    arms[a].tick()
                next_tick += tick_dt
            sim.step(1)
        if record:
            th = sim.thread_best()
            tip, ax, Rl = sim.leg_pose()
            rec["t"].append(sim.time); rec["k"].append(k)
            for a in ARMS:
                rec[f"q{a}"].append(sim.q(a)); rec[f"g{a}"].append(sim.gripper_opening(a)); rec[f"tau{a}"].append(sim.wrist_torque(a))
                rec[f"tcp{a}"].append(sim.tcp_world(a)[0]); rec[f"cmd{a}"].append(arms[a].q_target); rec[f"gcmd{a}"].append(0.0 if tele[a].grip_closed else 1.0)
            rec["leg_tip"].append(tip); rec["leg_axis"].append(ax); rec["leg_R"].append(Rl); rec["hole"].append(sim.hole_world(sim.hole_R))
            rec["turns"].append(th.get("turns", 0.0)); rec["depth"].append(th.get("depth", np.nan))
            rec["engaged"].append(bool(th.get("engaged", False))); rec["tight"].append(bool(th.get("tight", False)))
        if stop_when_tight and tight_at is None and sim.threads[0].tight:
            tight_at = k
    k_end = k_last + 1
    th = sim.thread_best()
    tip, ax, _ = sim.leg_pose()
    data_turns = -rt.data_twist_deg / 360.0
    hole_now = sim.hole_world(sim.hole_R)
    extra = dict(top_moved_mm=float(1000 * np.linalg.norm(hole_now[:2] - hole[:2])),
                 leg_hole_lat_mm=float(1000 * np.linalg.norm(tip[:2] - hole_now[:2])),
                 gripR_final=sim.gripper_opening("R"))
    summ = dict(ok=True, episode=block["episode"], block=block["block"], frames=k_end - k0, sec=(k_end - k0) / FPS,
                engaged=bool(th.get("engaged", False) or th.get("tight", False)), turns=float(th.get("turns", 0.0)),
                depth_mm=1000 * float(th["depth"]) if th.get("depth") is not None else None,
                seated=bool(th.get("seated", False)), tight=bool(th.get("tight", False)), damaged=bool(th["damaged"]),
                leg_tilt_deg=float(np.degrees(np.arccos(np.clip(ax[2], -1, 1)))), data_turns=data_turns,
                turn_ratio=float(th.get("turns", 0.0)) / data_turns if data_turns > 0.05 else None,
                n_reanchor_R=n_reanchor, delta=delta.round(4).tolist(), warn=warn_counts, **extra)
    if record:
        rec = {k: np.asarray(v) for k, v in rec.items()}
    return summ, rec


def _rz(a):
    return np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1.0]])


class HandExecutor:
    """'사람 손' 입력(수직축 손 회전 yaw, 잡기 여부) → piper_teleop ArmTeleop → 양팔 Piper. _run_twist 의 한 프레임과 같은 로직
    (도착 후 잡기/놓기, 다리 축 중심 회전, 측정 자세 기준 재설정, 왼팔 누르기 고정). 정책이 사람 자리를 대신할 때 씀.
    realtime=False: step() 이 물리 1/30 s 를 진행 (원본 _loop 계산을 tick 으로). realtime=True: 물리·팔 스레드가 따로 돎.

    선택 수정 (기본 꺼짐 = 기존 평가·시연과 같은 동작, 2026-11-11 마지막 조임 실패 분석에서 나온 것):
    - abs_height: 연 동안의 목표 높이를 '시작 높이 + 손 높이 변화' (절대) 로. 기존은 직전 기준(=닫는 순간 측정 자세) 기준 상대라
      닫을 때마다 실린 높이 오차(관절 보간 경로의 볼록함 + 서보 지연, +5–60 mm)가 쌓여 다리 윗면 위로 올라갔음.
    - recover: 원본 teleop 안전 로직이 추종을 해제하면 (관절 오차 15° 등) 사람이 하듯 손을 열고 → 팔을 측정 자세에 세우고 →
      RECOVER_WAIT 뒤 다시 engage. 기존은 해제된 채 끝까지 정지."""

    RECOVER_WAIT = 0.5      # s, 해제 뒤 다시 engage 하기까지 (손 열림 + 팔 정지 대기)

    def __init__(self, sim, seed, env_kw, realtime=False, init_cycles=60, abs_height=False, recover=False, cbf=None, start=None, servo_comp=None):
        """cbf: None (기본, 필터 없음) 또는 cbf_filter.CbfCommandFilter 인자 dict (active, r_mm, z_mm, e_deg, gamma) — 오른팔 관절 명령에
        CBF 필터를 건다 (2026-11-12). active=False 면 관찰만. 시뮬 시간 모드 전용 (실시간은 원본 _loop 스레드가 명령을 내므로 미연결).
        start: None (기본) = init_episode 로 시작 상태를 만듦 (다리가 맞물린 채 쥔 상태). dict(q0={arm: 지금의 명령 관절각}, grip0, hole) 을 주면
        시뮬을 리셋하지 않고 '지금 상태' 에서 이어받음 — 꽂기 뒤 조이기 (insert_twist.py, 2026-11-14). 이때 env_kw 는 쓰지 않고,
        sim.time 이 0 부터 다시 가도록 부르는 쪽에서 sim.t0 을 맞춰 둘 것 (step 이 k / 30 s 와 sim.time 을 비교함).
        servo_comp: None (기본) 또는 servo_comp.EncoderCompensator 인자 dict — 오른팔이 서보로 보내는 값에 엔코더 기준 보정 (2026-11-14). 시뮬 시간 모드 전용."""
        self.cbf, self.comp = None, None
        up = load()
        self.T = teleop_setup(up)
        self.K = mj_kin.make(up)
        self.sim, self.realtime = sim, realtime
        rt = StatTwist(seed, cycles=init_cycles)        # 시작 상태(툴 기준 각)를 시연 생성과 같게 — 손 입력에는 쓰지 않음
        init = init_episode(sim, self.K, up, rt, np.random.default_rng(seed), **env_kw) if start is None else dict(start)
        self.ok = "fail" not in init
        if not self.ok:
            self.reason = init["fail"]
            return
        self.init, self.hole = init, init["hole"]
        opts = types.SimpleNamespace(pos_scale=1.0, rot_mode="yaw", adaptive=False, grip_mode="binary", grip_follow=True,
                                     mirror=np.eye(3), mapping="camera", twist_boost=False, abs_origin=np.array([0, 0, 0.3]), dry_run=False)
        self.tele, self.arms = _new_teleops(up, self.T, sim, self.K, init["q0"], opts, init["grip0"])
        # (이전: 실시간에서 IK 재시작 3 회로 줄임. fast_ik 로 재시작 8 회도 프레임 p99 32 ms 라 불필요 → 시뮬 시간과 같은 로직, 2026-11-11)
        self.palm = rt.p["R"][0].copy()
        for a in ARMS:
            self.tele[a].arm_len_fn = None
            self.tele[a].engage(rt.human_state(a, 0))
        self.ok = all(self.tele[a].engaged for a in ARMS)
        self.gate = CloseGate(True)
        self.o_tool = grasp_offset_tool(sim)
        self.k, self.next_tick = 0, sim.time
        self.closed_cmd, self.yaw_cmd = True, 0.0
        self.abs_height, self.recover = bool(abs_height), bool(recover)
        self.z0, self.palm0 = float(self.tele["R"].ref["T"][2, 3]), self.palm.copy()      # 시작 잡기 높이 (팔 base 기준)
        self.released_t, self.n_release, self.n_reengage, self.release_log = None, 0, 0, []
        if servo_comp is not None:
            if realtime:
                raise NotImplementedError("서보 보정은 시뮬 시간 모드(tick)에만 연결됨")
            from casil.teleop_sim.servo_comp import EncoderCompensator
            self.comp = EncoderCompensator(dt=self.arms["R"].command_dt, seed=seed, q_min=self.K.JOINT_MIN, q_max=self.K.JOINT_MAX, **servo_comp)
            self.arms["R"].send_comp = self.comp
        if cbf is not None:
            if realtime:
                raise NotImplementedError("CBF 필터는 시뮬 시간 모드(tick)에만 연결됨 — 실시간은 원본 StreamingArm._loop 스레드라 미지원")
            from casil.teleop_sim.cbf_filter import CbfCommandFilter
            self.cbf = CbfCommandFilter(self.K, mj_kin.TCP_OFFSET, **cbf)
            self.arms["R"].cmd_filter = self.cbf
            self._cbf_task()

    def _cbf_task(self):
        """이번 프레임의 장벽 기준: 구멍 축(에피소드 시작 때 위치, 실행기와 같은 기준), 잡은 점, 방금 낸 IK 목표의 높이."""
        self.cbf.set_task((self.hole - self.sim.base["R"])[:2], self.o_tool, self.arms["R"].q_target, self.gate.closed)

    def _recover(self, st):
        """추종이 해제된 동안: 손 열기 + 팔을 측정 자세에 세우기 (걸린 채 계속 미는 것 중단) → RECOVER_WAIT 뒤 원본 engage().
        engage 가 거부되면 (자세 조건 등) 다음 프레임에 다시 시도. 해제 사유는 release_log 에 남김."""
        sim, tele, arm = self.sim, self.tele["R"], self.arms["R"]
        t = self.k / FPS
        if self.released_t is None:
            self.released_t = t
            self.n_release += 1
            self.release_log.append(dict(t=float(sim.time), reason=str(tele.warn)))
            tele.grip_closed = False
            arm.set_gripper(1.0)
            self.gate.closed, self.gate.wait_t = False, None
        q = sim.q("R")
        with arm._lock:
            arm._q_cmd = q.copy()
            arm._q_target = q.copy()
        if t - self.released_t < self.RECOVER_WAIT:
            return
        st.grip_ratio = 1.0
        tele.err_since = None
        tele.engage(st)
        if tele.engaged:
            self.released_t = None
            self.n_reengage += 1

    def step(self, hand_yaw, closed):
        sim, tele, arm = self.sim, self.tele["R"], self.arms["R"]
        self.yaw_cmd, self.closed_cmd = float(hand_yaw), bool(closed)
        st = HumanState(t=self.k / FPS, hand_valid=True, palm=self.palm.copy(), R_hand=_rz(hand_yaw), grip_ratio=0.0 if closed else 1.0)
        if self.recover and not tele.engaged:
            self._recover(st)
        else:
            eff, changed = self.gate(bool(closed), arm, self.k / FPS)
            st.grip_ratio = 0.0 if eff else 1.0
            z_open = self.z0 + (st.palm[2] - self.palm0[2]) if self.abs_height else None
            st = concentric_palm(tele, sim, st, self.o_tool, closed=eff, hole_fixed=self.hole, z_open=z_open)
            tele.step(st)
            if changed:
                reanchor_measured(tele, arm, sim, "R", st)
                if eff:
                    self.o_tool = grasp_offset_tool(sim)
        if self.cbf is not None:
            self._cbf_task()
        self.k += 1
        if not self.realtime:
            while sim.time < self.k / FPS - 1e-9:
                if sim.time >= self.next_tick - 1e-9:
                    for a in ARMS:
                        self.arms[a].tick()
                    self.next_tick += arm.command_dt
                sim.step(1)


def replay_block(block, fk, sim: DualPiperSim | None = None, seed=0, record=True, max_sec=None):
    """반환: (summary dict, record dict or None)."""
    up = load()
    T = teleop_setup(up)
    sim = sim or DualPiperSim()
    K = mj_kin.make(up)
    rng = np.random.default_rng(seed)
    rt = Retarget(block, fk)
    u = sim.sc.utter
    hole = sim.hole_world(sim.hole_R)
    P, delta = rt.mapped(hole, u.thread.start_depth, None)
    # 시작 자세: 옆 잡기, 데이터 회전 범위의 가운데가 툴 중립이 되게 기준 방향을 돌림
    q0, R0 = {}, {}
    for a in ARMS:
        pb = P[a][0] - sim.base[a]
        az = np.arctan2(pb[1], pb[0])
        y = rt.yaw[a]
        bias = -(np.max(y) + np.min(y)) / 2
        Rt = up.teleop.rot_z(bias) @ side_rot(az)
        Tt = np.eye(4); Tt[:3, :3] = Rt; Tt[:3, 3] = pb
        q = global_ik(K, Tt, mj_kin.TCP_OFFSET, rng)
        if q is None:
            return dict(ok=False, reason=f"start IK fail {a}", episode=block["episode"], block=block["block"]), None
        q0[a], R0[a] = q, Rt
    pR0 = P["R"][0]
    leg_tip = pR0 - np.array([0, 0, G_SIM])
    sim.reset(q0, {"L": 0.0 if rt.closed["L"][0] else 1.0, "R": 1.0}, leg_pose=(leg_tip, 0.0), close_R=True)
    opts = types.SimpleNamespace(pos_scale=1.0, rot_mode="yaw", adaptive=False, grip_mode="binary", grip_follow=True,
                                 mirror=np.eye(3), mapping="camera", twist_boost=False, abs_origin=np.array([0, 0, 0.3]), dry_run=False)
    tele, arms = {}, {}
    for a in ARMS:
        spec = T.RobotSpec(name=f"PiPER-{a}", K=K, ready_deg=np.rad2deg(q0[a]), zero_deg=np.zeros(6), tcp_offset=mj_kin.TCP_OFFSET,
                           engage_ok=lambda q: np.rad2deg(q[1]) >= 20.0)
        spec.ws_min = np.array([0.10, -0.40, 0.05]); spec.ws_max = np.array([0.55, 0.40, 0.55])
        arm = MujocoPiperArm(sim, a, K)
        arm.start_sim_time(q0[a])
        arm.set_gripper(0.0 if a == "R" else (0.0 if rt.closed["L"][0] else 1.0))
        at = T.ArmTeleop("left" if a == "L" else "right", spec, arm, opts)
        at.arm_len_fn = None
        at.engage(rt.human_state(a, 0))
        if not at.engaged:
            return dict(ok=False, reason=f"engage fail {a}: {at.warn}", episode=block["episode"], block=block["block"]), None
        tele[a], arms[a] = at, arm
    n_frames = rt.T if max_sec is None else min(rt.T, int(max_sec * FPS))
    rec = {k: [] for k in ("t", "qL", "qR", "gL", "gR", "tauR", "tauL", "tcpL", "tcpR", "leg_tip", "leg_axis", "hole", "cmdL", "cmdR",
                           "gcmdL", "gcmdR", "turns", "depth", "engaged", "phase")} if record else None
    tick_dt = arms["R"].command_dt
    next_tick = sim.time
    warn_counts = {a: {} for a in ARMS}
    for k in range(n_frames):
        for a in ARMS:
            tele[a].step(rt.human_state(a, k))
            if tele[a].warn:
                w = tele[a].warn.split("(")[0].strip()
                warn_counts[a][w] = warn_counts[a].get(w, 0) + 1
        t_end = (k + 1) / FPS
        while sim.time < t_end - 1e-9:
            if sim.time >= next_tick - 1e-9:
                for a in ARMS:
                    arms[a].tick()
                next_tick += tick_dt
            sim.step(1)
        if record:
            th = sim.thread_best()
            tip, ax, _ = sim.leg_pose()
            rec["t"].append(sim.time); rec["phase"].append(int(block["phase"][k]))
            for a in ARMS:
                rec[f"q{a}"].append(sim.q(a)); rec[f"g{a}"].append(sim.gripper_opening(a)); rec[f"tau{a}"].append(sim.wrist_torque(a))
                rec[f"tcp{a}"].append(sim.tcp_world(a)[0]); rec[f"cmd{a}"].append(arms[a].q_target); rec[f"gcmd{a}"].append(0.0 if tele[a].grip_closed else 1.0)
            rec["leg_tip"].append(tip); rec["leg_axis"].append(ax); rec["hole"].append(hole)
            rec["turns"].append(th.get("turns", 0.0)); rec["depth"].append(th.get("depth", np.nan)); rec["engaged"].append(bool(th.get("engaged", False)))
    th = sim.thread_best()
    tip, ax, _ = sim.leg_pose()
    tcpR = sim.tcp_world("R")[0]
    held = float(np.linalg.norm((tcpR - tip) - ((tcpR - tip) @ ax) * ax)) < 0.03
    summ = dict(ok=True, episode=block["episode"], block=block["block"], frames=n_frames, sec=n_frames / FPS,
                engaged=bool(th.get("engaged", False) or th.get("tight", False)), hole=th["hole"], turns=float(th.get("turns", 0.0)),
                depth_mm=1000 * float(th.get("depth", np.nan)) if th.get("depth") is not None else None,
                seated=bool(th.get("seated", False)), tight=bool(th.get("tight", False)), damaged=bool(th["damaged"]),
                leg_tilt_deg=float(np.degrees(np.arccos(np.clip(ax[2], -1, 1)))), leg_in_hand=held,
                data_twist_deg=rt.data_twist_deg, delta=delta.round(4).tolist(), warn=warn_counts)
    if record:
        rec = {k: np.asarray(v) for k, v in rec.items()}
    return summ, rec
