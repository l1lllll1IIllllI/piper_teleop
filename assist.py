"""
교시 보조 실행부: 단계 판단 (②) 과 부품 읽기 (③) 의 결과로 구속을 만들고, 명령 융합 (④, fusion.py) 을 teleop 의 명령 경로에 넣는다

    teleop.ArmTeleop.target_cartesian 이 사람 손에서 만든 목표 자세 T_h 를 IK 에 넘기기 직전에 Assist.apply 를 부른다.
        T_h  →  구속 후보  →  후보마다 "지금 이 구속이 맞을 확률" p  →  가장 그럴듯한 후보 하나로 융합  →  T*
    작업 공간 · 충돌 · 관절 한계 검사는 그 뒤에 teleop 이 그대로 한다. 이 파일은 로봇에 아무것도 보내지 않는다.

구속 후보 (부품 이름 · 치수 없이, 읽은 축과 gripper 상태만으로 만든다)
    쥔 부품이 있을 때   쥔 부품의 축 ↔ 받는 쪽 축 (구멍)             쓰는 단계: insert, screw
    쥔 부품이 없을 때   gripper 가 무는 선 ↔ 부품의 축               쓰는 단계: pick, screw (조이는 중에 놓고 다시 잡을 때)
    gripper 가 무는 선은 둘이다 (끝에서 물기 = 툴 축, 옆에서 물기 = 손가락 사이를 가로지르는 축). 조작자가 가져가는 쪽이 아래의 확률로 골라진다.

그 구속이 지금 맞을 확률   p = π L1 / (π L1 + (1 - π) L0)
    π   단계 판단이 그 구속을 쓰는 단계에 준 믿음 (사전 확률)
    L   사람 목표가 구속에서 벗어난 양 r 을 두 가정으로 설명했을 때의 가능도
          구속이 맞다 (조작자가 그 축을 겨누고 있다)   r ~ N(0, S1),   S1 = A Σ_h A^T + W^-1   (손 추정 오차와 축을 읽은 오차로 설명되는 만큼)
          맞지 않다                                    r ~ N(0, S1 + Σ_0),  Σ_0 = 작업 공간 어디든 · 어느 방향이든 될 수 있다는 넓은 분포
    문턱값을 따로 두지 않는다: 잡히는 범위는 손 오차의 크기 (공개 데이터에서 잰 값) 와 작업 공간의 크기에서 나온다.
    단계 믿음이 높으면 잡히는 범위가 넓어지고 낮으면 좁아진다. 단계 판단이 경계에서 0.5 ~ 1 s 늦더라도 손이 축에 정확히 와 있으면 구속이 걸린다.
    융합 결과   u* = u_h + p (u_f - u_h),   u_f = 그 구속으로 융합한 명령 (fusion.fuse, 보조 세기 1)
              "구속이 맞다 (확률 p) 면 u_f, 아니면 u_h" 의 평균이다

구조 문서의 식 (6) 과 다른 점 (2026-12-06, 연결하면서 바꿈)
    문서는 보조 세기 β = 단계 믿음 x 보이는 비율 을 구속의 확실한 정도 W 에 곱한다 (식 5). 그런데 축을 읽은 정확도 (0.4 mm) 가 손 (수 mm ~ cm) 보다
    수천 배 확실해서, β 가 0.02 여도 구속 쪽으로 99 % 끌려간다 (tests/test_assist.py). β 는 켜고 끄는 구실을 하지 못한다.
    그래서 (1) 확률을 W 가 아니라 결과에 곱하고 (위의 평균), (2) 단계 믿음을 사전 확률로 두고 "사람 목표가 그 축을 겨누고 있는가" 로 갱신했다.
    (2) 가 없으면 단계가 pick 으로 판단된 순간, 손이 어디에 있든 툴이 부품 축으로 끌려간다.
    단계 믿음과 겨눔 확률을 그냥 곱하는 것도 해 봤다: 단계 믿음이 0.9 면 손이 벗어난 양의 10 % 가 늘 새어 나가, 구속 방향으로 툴을 맞추는 데 수 초가 걸렸다.
    근거가 되는 생각: 목표가 여럿일 때 사후 확률로 보조를 섞는 것 (shared autonomy 의 goal inference), 추적에서의 validation gate.
    이 조합을 다룬 선행 연구는 아직 찾아 읽지 않았다 — 문서에 넣기 전에 확인이 필요하다.

풀리지 않은 문제: 명령한 자세와 실제 자세의 차이
    로봇은 명령한 자세에 정확히 가 있지 않다 (중력 처짐, 서보 오차. 시뮬레이션의 팔은 빈손일 때 6 mm, 다리를 들면 1 ~ 2 cm 처졌다 — 실제 PiPER 의 값이 아니다).
    사람은 눈으로 보고 손을 옮겨 이것을 메우지만, 구속이 걸린 방향에서는 사람의 그 보정이 걸러진다 → 구속을 명령 자세에 걸면 처진 만큼 어긋난 채로 남는다.
    측정한 관절각으로 그 차이를 구해 메우는 방식 (offset="track") 을 넣어 봤으나, 쥔 부품이 받는 쪽에 닿으면 닿아서 생긴 차이까지 메우려 들어
    명령이 2 cm 가까이 밀려났다 (적분기 windup). 이것은 융합이 아니라 하위단 제어 (그림 1 의 ⑤) 가 풀어야 할 일로 보고 기본값은 꺼 두었다.

기억이 없다 (offset="off" 일 때): 같은 사람 목표 · 같은 축 · 같은 단계 믿음이면 언제나 같은 T* 가 나온다.
    구속에서 벗어나려면 손을 잡히는 범위 밖으로 옮기면 된다. 그때 툴은 손이 가리키는 곳으로 간다.
    쥐거나 놓을 때는 teleop 이 원래 하던 대로 기준을 다시 잡으므로 (손가락이 움직이는 동안 팔 고정) 구속이 바뀌어도 툴이 튀지 않는다.
"""

from dataclasses import dataclass

import numpy as np

import fusion

HOLD_KINDS = ("insert", "screw")         # 쥔 부품의 축 ↔ 받는 쪽 축 을 쓰는 단계 (task_spec.KINDS)
FREE_KINDS = ("pick", "screw")           # gripper 가 무는 선 ↔ 부품의 축 을 쓰는 단계
# gripper 가 무는 선 (flange 좌표). 공개 PiPER 모델 (MuJoCo Menagerie agilex_piper) 에서 두 손가락은 flange 의 y 축을 따라 닫힌다 → 옆에서 문 원기둥의 축은 x.
#   실제 gripper 에서 확인한 값이 아니다
GRASP_LINES = (("z", np.array([0.0, 0.0, 1.0])), ("x", np.array([1.0, 0.0, 0.0])))
SIGMA0_TILT = float(np.sqrt((np.pi - 2.0) / 2.0))   # "겨누고 있지 않다" 의 방향 분포: 아무 방향이나 될 수 있을 때 두 선 사이 각의 제곱 평균 (pi - 2) 을 두 성분에 나눈 것 (rad)
MAX_AGE = 2.0                            # 읽은 지 이보다 오래된 축은 쓰지 않는다 (s). 읽기 주기 (0.5 s) 의 네 배
OFFSET_TC = 0.5                          # 명령 자세와 측정 자세의 차이를 평균하는 시간 (s). 서보가 명령을 따라오는 시간 (약 0.1 s) 보다 길게


@dataclass
class Receiver:
    """받는 쪽 축 (구멍): 입구의 한 점, 들어가는 방향 (공통 좌표)"""

    name: str
    point: np.ndarray
    dir: np.ndarray
    sigma_lat: float
    sigma_tilt: float
    t: float = 0.0


@dataclass
class Held:
    """gripper 가 쥔 부품의 축 (툴 좌표): 쥔 쪽 끝과 반대쪽 끝"""

    name: str
    root: np.ndarray
    tip: np.ndarray
    sigma_lat: float
    sigma_tilt: float
    t: float


def segment_distance(p, a, b):
    """점 p 에서 선분 a-b 까지의 거리"""

    d = b - a
    s = float(np.clip((p - a) @ d / max(d @ d, 1e-12), 0.0, 1.0))
    return float(np.linalg.norm(p - (a + s * d)))


def constraint_probability(prior, u_h, L_h, c, sigma0):
    """
    구속 c 가 지금 맞을 확률 p. prior = 단계 믿음 π, u_h · L_h = 사람 목표와 그 확실한 정도, sigma0 = "겨누고 있지 않다" 의 넓은 분포 (구속 성분마다)
    돌려주는 것: (p, 사람 목표가 구속에서 벗어난 정도 — 손 · 축 오차로 잰 Mahalanobis 거리)
    """

    r = c.b - c.A @ u_h
    S1 = c.A @ np.linalg.solve(L_h, c.A.T) + np.linalg.inv(c.W)
    S0 = S1 + np.diag(np.asarray(sigma0, dtype=float) ** 2)
    d1 = float(r @ np.linalg.solve(S1, r))
    l1 = -0.5 * (d1 + np.linalg.slogdet(S1)[1]) + np.log(max(prior, 1e-9))
    l0 = -0.5 * (r @ np.linalg.solve(S0, r) + np.linalg.slogdet(S0)[1]) + np.log(max(1.0 - prior, 1e-9))
    return float(1.0 / (1.0 + np.exp(np.clip(l0 - l1, -60.0, 60.0)))), float(np.sqrt(d1))


class Assist:

    def __init__(self, arms, base_T, mode="split", grip_reach=0.035, view_dir_fn=None, measured_fn=None, offset="off"):
        """
        arms         teleop.ArmTeleop 목록
        base_T       {side: 공통 좌표 ← 그 팔의 base (4, 4)}
        mode         fusion.fuse 의 방식 ("split" | "joint")
        grip_reach   gripper 가 닫혀 있고 TCP 에서 부품 축까지가 이 거리 안이면 "쥐고 있다" 로 본다 (m). 손가락이 벌어지는 폭의 반
        view_dir_fn  HumanState → 조작자 카메라가 손을 보는 방향 (로봇 base 좌표의 단위벡터). 손 위치 오차는 이 방향으로 크다
        measured_fn  팔 → 측정한 관절각 (rad, 6). 없으면 그 팔의 read_joints()
        offset       명령 자세와 측정 자세의 차이를 어떻게 다룰지
                       "off"     다루지 않는다 (구속을 명령 자세에 건다). 기본값: 쌓이는 상태가 없고, 그 차이를 메우는 일은 하위단 제어의 몫으로 둔다
                       "track"   늘 따라가며 메운다. 쥔 부품이 받는 쪽에 닿아 있으면 닿아서 생긴 차이까지 메우려 들어 명령이 계속 밀려난다 (시뮬레이션에서 확인)
                       "freeze"  쥔 부품에 구속이 걸려 있는 동안에는 갱신을 멈춘다 (그 직전의 값을 쓴다)
                     세 방식 모두 직접 만든 시뮬레이션에서 한두 번 돌려 본 것뿐이라 어느 것이 낫다고 말할 근거가 없다 (2026-12-06)
        """

        self.arms = {a.side: a for a in arms}
        self.base_T = {s: np.asarray(T, dtype=float) for s, T in base_T.items()}
        self.base_inv = {s: np.linalg.inv(T) for s, T in self.base_T.items()}
        self.mode = mode
        self.grip_reach = grip_reach
        self.view_dir_fn = view_dir_fn or (lambda st: np.array([1.0, 0.0, 0.0]))
        self.measured_fn = measured_fn or (lambda arm: arm.arm.read_joints())
        self.offset_mode = offset
        self.offset = {s: np.zeros(6) for s in self.arms}      # 측정한 툴 자세 - 명령한 툴 자세 [이동 m ; 회전벡터 rad], 천천히 변하는 부분
        self.t_offset = {s: None for s in self.arms}
        self.coupled = {s: False for s in self.arms}           # 쥔 부품에 구속이 걸려 있는가 (직전 주기)
        self.belief = {}                 # 단계 종류 → 믿음 (②)
        self.parts = []                  # part_reader.PartAxis (③), 공통 좌표
        self.receivers = []              # Receiver, 공통 좌표
        self.held = {s: None for s in self.arms}
        self.info = {s: {} for s in self.arms}
        for a in arms:
            a.assist_fn = self.apply

    # ---------------- 입력 (②, ③) ----------------

    def set_step(self, belief):
        """단계 판단: {종류: 믿음}. 종류는 task_spec.KINDS"""

        self.belief = dict(belief)

    def set_axes(self, parts, receivers, tool_T, t):
        """
        부품 읽기 결과. parts: PartAxis 목록, receivers: Receiver 목록 (둘 다 공통 좌표), tool_T: {side: 영상을 찍은 순간의 공통 좌표 ← 툴}
        닫힌 gripper 의 TCP 가 어느 부품의 축에 닿아 있으면 그 부품을 "쥔 부품" 으로 보고 툴 좌표로 적어 둔다 (다음 읽기까지 툴과 함께 움직인다)
        """

        self.parts = [p for p in parts if p is not None]
        self.receivers = list(receivers)
        for side, arm in self.arms.items():
            if not arm.grip_closed:
                self.held[side] = None
                continue
            T = tool_T[side]
            near = [(segment_distance(T[:3, 3], p.a, p.b), p) for p in self.parts]
            near = [x for x in near if x[0] < self.grip_reach]
            if not near:
                continue                                  # 이번에 못 읽었으면 (가려짐) 지난번에 적어 둔 것을 MAX_AGE 까지 쓴다
            p = min(near, key=lambda x: x[0])[1]
            Ti = np.linalg.inv(T)
            ends = sorted((Ti[:3, :3] @ e + Ti[:3, 3] for e in (p.a, p.b)), key=np.linalg.norm)      # TCP 에 가까운 끝 = 쥔 쪽
            self.held[side] = Held(p.name, ends[0], ends[1], p.sigma_lat, p.sigma_tilt, t)

    # ---------------- 구속 후보 ----------------

    def candidates(self, arm, T_now, t):
        """(구속, 그 구속을 쓰는 단계 종류, 이름) 목록. 구속은 그 팔의 base 좌표, 오차 전부를 한 번에 줄이는 것 (kp = 1)"""

        Bi = self.base_inv[arm.side]
        pos = lambda x: Bi[:3, :3] @ x + Bi[:3, 3]
        vec = lambda v: Bi[:3, :3] @ v
        p_tool, R = T_now[:3, 3], T_now[:3, :3]
        out = []

        h = self.held[arm.side]
        if h is not None and not arm.grip_closed:
            h = self.held[arm.side] = None
        if h is not None:
            if t - h.t > MAX_AGE:
                return out
            root, tip = R @ h.root + p_tool, R @ h.tip + p_tool
            for r in self.receivers:
                if t - r.t > MAX_AGE:
                    continue
                c = fusion.axis_constraint(p_tool, tip, tip - root, pos(r.point), vec(r.dir),
                                           np.hypot(h.sigma_lat, r.sigma_lat), np.hypot(h.sigma_tilt, r.sigma_tilt))
                out.append((c, HOLD_KINDS, f"{h.name} -> {r.name}"))
            return out

        other = {x.name for x in self.held.values() if x is not None}
        for p in self.parts:
            if t - p.t > MAX_AGE or p.name in other:      # 다른 팔이 쥐고 움직이는 부품은 읽은 뒤로 자리가 바뀌었을 수 있다
                continue
            for nm, line in GRASP_LINES:
                c = fusion.axis_constraint(p_tool, p_tool, R @ line, pos(p.mid), vec(p.dir), p.sigma_lat, p.sigma_tilt, sign_free=True)
                out.append((c, FREE_KINDS, f"tool {nm} -> {p.name}"))
        return out

    def track_offset(self, arm, t):
        """명령한 자세와 측정한 자세의 차이를 OFFSET_TC 로 평균해 둔다 (팔이 움직이는 동안의 뒤처짐은 평균에서 대부분 빠진다)"""

        if self.offset_mode == "off":
            return self.offset[arm.side]
        K, tcp = arm.K, arm.spec.tcp_offset
        T_c, T_m = K.fk(arm.arm.q_cmd, tcp), K.fk(self.measured_fn(arm), tcp)
        d = np.concatenate([T_m[:3, 3] - T_c[:3, 3], K.rotvec_from_matrix(T_m[:3, :3] @ T_c[:3, :3].T)])
        t0 = self.t_offset[arm.side]
        self.t_offset[arm.side] = t
        if self.offset_mode == "freeze" and self.coupled[arm.side] and t0 is not None:
            return self.offset[arm.side]
        if t0 is None or t - t0 > 1.0:               # 처음이거나 오래 끊겼으면 지금 값에서 다시
            self.offset[arm.side] = d
        else:
            a = (t - t0) / (OFFSET_TC + (t - t0))
            self.offset[arm.side] = self.offset[arm.side] + a * (d - self.offset[arm.side])
        return self.offset[arm.side]

    def sigma0(self, arm):
        """ "겨누고 있지 않다" 의 분포: 옆 위치는 작업 공간 상자 안 어디든 (고른 분포의 표준편차 = 변 / sqrt 12), 방향은 아무 쪽이나"""

        s = float(np.mean(arm.spec.ws_max - arm.spec.ws_min) / np.sqrt(12.0))
        return np.array([s, s, SIGMA0_TILT, SIGMA0_TILT])

    # ---------------- 명령 융합 (④) ----------------

    def apply(self, arm, T_h, st):
        """사람 목표 자세 T_h (그 팔의 base 좌표, 4x4) → 융합한 목표 자세. 쓸 구속이 없으면 T_h 그대로"""

        info = self.info[arm.side] = dict(label="", prior=0.0, dist=0.0, p=0.0, moved_mm=0.0, moved_deg=0.0, n_cand=0)
        if not self.belief:
            return T_h
        K = arm.K
        off = self.track_offset(arm, st.t)
        self.coupled[arm.side] = False
        T_now = K.fk(arm.q_ik, arm.spec.tcp_offset)                    # 직전에 낸 목표. 명령은 이 자세에서 얼마나 움직일지로 적는다
        T_act = np.eye(4)                                              # 그 목표를 냈을 때 실제로 오는 자세. 구속 오차는 여기서 잰다
        T_act[:3, 3] = T_now[:3, 3] + off[:3]
        T_act[:3, :3] = K.matrix_from_rotvec(off[3:]) @ T_now[:3, :3]
        u_h = np.concatenate([T_h[:3, 3] - T_now[:3, 3], K.rotvec_from_matrix(T_h[:3, :3] @ T_now[:3, :3].T)])
        L_h = fusion.hand_precision(arm.o.mirror @ st.R_hand, self.view_dir_fn(st), scale=max(arm.gain, 1e-3))
        s0 = self.sigma0(arm)

        best = None
        cands = self.candidates(arm, T_act, st.t)
        info["n_cand"] = len(cands)
        for c, kinds, label in cands:
            prior = float(sum(self.belief.get(k, 0.0) for k in kinds))
            if prior <= 0.0:
                continue
            p, dist = constraint_probability(prior, u_h, L_h, c, s0)
            if best is None or p > best[0]:
                best = (p, prior, dist, c, label)
        if best is None:
            return T_h

        p, prior, dist, c, label = best
        self.coupled[arm.side] = self.held[arm.side] is not None and p > 0.5
        u_f, _ = fusion.fuse(u_h, L_h, [c], 1.0, self.mode)
        du = p * (u_f - u_h)
        u = u_h + du
        T = np.eye(4)
        T[:3, 3] = T_now[:3, 3] + u[:3]
        T[:3, :3] = K.matrix_from_rotvec(u[3:]) @ T_now[:3, :3]
        info.update(label=label, prior=prior, dist=dist, p=p, moved_mm=float(np.linalg.norm(du[:3]) * 1e3),
                    moved_deg=float(np.degrees(np.linalg.norm(du[3:]))))
        return T

    def text(self, side):
        """화면 · 기록에 쓰는 한 줄"""

        i = self.info.get(side) or {}
        if not i.get("label"):
            return "assist: -"
        return f"assist: {i['label']}  p {i['p']:.2f} (step {i['prior']:.2f}, off {i['dist']:.1f} sigma)  moved {i['moved_mm']:.1f} mm {i['moved_deg']:.1f} deg"
