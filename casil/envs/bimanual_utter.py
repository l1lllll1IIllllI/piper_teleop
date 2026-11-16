"""양팔 Piper + IKEA UTTER 테이블 MuJoCo 장면 (개발 환경 v0).

치수 근거: UTTER 길이 58.1 cm · 폭 41.9 cm · 높이 42.9 cm 는 ikea.com 제품 페이지(60357737) 측정값 ✅.
상판 두께·다리 위치·다리 지름·나사 사양·질량·카펫 마찰·두 팔 배치는 **임시값 ⚠️** (실물·실기 배치 측정 후 교체).

좌표: 세계 z 위. 두 팔은 바닥(z=0)에 +x 를 바라보게 y=±arm_y 에 설치. 상판은 뒤집혀(밑면이 위) 바닥에 놓이고,
다리 구멍은 상판 밑면에 있어 삽입 방향은 세계 −z.
상판 body 좌표계: 밑면 z=0, 윗면(테이블 상면) z=top_t, 구멍 삽입 방향 +z(body). 뒤집어 놓으면 세계 −z.
다리 body 좌표계: 원점 = 스터드 끝, 스터드 +z 로 stud_len, 그 위에 다리. 삽입 방향 = −z(body).
TCP: 각 팔 link6 좌표계 (0, 0, 0.105) — 손가락 패드 중심. 접근 방향 = link6 +z, 손가락 닫힘 축 = link6 y.
그리퍼 ctrl: 0 = 닫힘, 0.035 = 열림(패드 간격 ≈ 75 mm).
"""
import os
from dataclasses import dataclass, field
import numpy as np
import mujoco
from .twist_thread import ThreadJoint, ThreadSpec, plate_with_holes_boxes

PIPER_XML = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
                         "third_party", "agilex_piper", "piper.xml")
ARMS = ("L", "R")
ARM_JOINTS = [f"joint{i}" for i in range(1, 7)]
TCP_OFFSET = np.array([0.0, 0.0, 0.105])
HOME_Q = np.array([0.0, 1.57, -1.3485, 0.0, 0.0, 0.0])   # menagerie keyframe "home"


@dataclass
class UtterSpec:
    top_x: float = 0.419            # ✅ 폭 (장면에서 x 방향으로 둠)
    top_y: float = 0.581            # ✅ 길이
    total_h: float = 0.429          # ✅ 높이
    top_t: float = 0.025            # ⚠️
    hole_inset: float = 0.045       # ⚠️ 상판 모서리 → 구멍 중심 (x·y 각각)
    leg_r: float = 0.020            # ⚠️
    stud_r: float = 0.008           # ⚠️
    clearance: float = 0.0005       # ⚠️
    hole_chamfer: float = 0.0015    # ⚠️ 구멍 입구 45° 모따기 (사출 인서트의 일반적 lead-in 가정 — 실물 확인 필요).
                                    #    0 이면 끝이 날카로워 스터드가 1.25 mm 만 어긋나도 걸려 안 들어감 (2026-10-28 T1 seed 5)
    top_mass: float = 1.2           # ⚠️ kg
    leg_mass: float = 0.25          # ⚠️ kg
    thread: ThreadSpec = field(default_factory=ThreadSpec)

    @property
    def stud_len(self):
        return self.thread.seat_depth + 0.001

    @property
    def leg_len(self):
        return self.total_h - self.top_t - self.stud_len

    def holes_xy(self):
        hx, hy = self.top_x / 2 - self.hole_inset, self.top_y / 2 - self.hole_inset
        return [(sx * hx, sy * hy) for sx in (-1, 1) for sy in (-1, 1)]


@dataclass
class SceneSpec:
    # 배치 (2026-10-28 scripts/layout_search.py 로 선정, 실기를 여기에 맞춤): 간격 0.70 m, 베이스 높이 0.35 m, 둘 다 +x 정면
    # (탐색은 0.30 m 를 골랐으나, 조이기 시작 높이(TCP 0.42 m)가 0.30 m 에서는 도달 한계(0.40 m) 밖 → 0.35 m 로 상향.
    #  0.35 m: x 0.14–0.22 m·TCP z 0.39–0.44 m 전 범위에서 위에서-잡기 12 yaw 모두 IK 성공, 바닥 다리 집기 가능)
    arm_y: float = 0.35             # 두 팔 간격의 절반
    arm_z: float = 0.35             # 팔 베이스 높이 (작업면=바닥 기준)
    arm_yaw_in: float = 0.0         # ⚠️ rad, 각 팔을 안쪽(중앙)으로 돌린 각 (0 = 둘 다 +x 로 나란히)
    gripper_kp: float = 1000.0      # ⚠️ N/m (menagerie 40)
    gripper_force: float = 10.0     # ⚠️ N, 그리퍼 조임력 상한 (menagerie forcerange 값; 실기 사양 미확인).
                                    #    10 N 에서 위에서 잡은 다리로 전달 가능한 비틀림 토크 ≈ 0.25 N·m (T1b 측정) → 조임 판정 0.4 N·m 미달
    top_center: tuple = (0.38, 0.0) # ⚠️
    floor_friction: float = 0.8     # ⚠️ 카펫
    # 바닥 접촉 차원·구름 마찰 (기본 3 = 구름·비틀림 마찰 없음, 이전 모델). 눕힌 원통 다리는 condim 3 에서 작은 교란에도
    #  멈추지 않고 굴러감 (2026-10-29 T4 pick seed 0: 3 s 에 27 cm) → 집기 과제는 6 + 구름 마찰 (⚠️ 카펫 값 미측정)
    floor_condim: int = 3
    floor_roll: float = 0.0001
    part_friction: float = 0.6      # ⚠️ 폴리프로필렌-고무 패드
    # 상판 geom 마찰 (None = part_friction). MuJoCo 접촉 마찰 = 두 geom 중 큰 값 → 상판-바닥 μ = max(floor, top).
    # 상판 < part_friction 이면 스터드-구멍 접촉은 다리 쪽 0.6 그대로 (T2 측정용: 미끄러운 바닥에서 상판이 도는지, 2026-10-29)
    top_friction: float | None = None
    # 부품 접촉 강성: 팔 모델 기본(solref 0.02)과 섞이면 손가락이 다리에 ~4 mm 파고들어 다리가 손 안에서 흔들림 →
    # 부품 geom 의 solref 를 단단하게 하고 solmix 를 크게 해 부품 쪽 값이 지배하게 함 (MuJoCo: 혼합 가중 = solmix 비)
    part_solref: tuple = (0.004, 1.0)
    part_solmix: float = 20.0
    physics_dt: float = 0.001
    camera_pos: tuple = (-0.30, 0.0, 0.85)   # ⚠️ RealSense 위치
    leg_layout: str = "floor"       # floor: 팔 바깥쪽 바닥에 눕힘
    # 다리 세우기 정렬 지그 (2026-10-29, 기본 없음 = 이전 모델): 바닥에 고정한 블록, 가운데 깔때기(45° 사각 모따기) + 스터드 주머니.
    #  느슨하게 쥔 다리 스터드를 넣고 손을 깔때기 중심 위로 → 다리 수직. 실기에서 만들 치수 = jig_size·jig_t·jig_hole_half·jig_chamfer
    jigs: tuple = ()                # ((x, y), ...)
    jig_size: float = 0.10
    jig_t: float = 0.04
    jig_hole_half: float = 0.0095   # 스터드 반지름 0.008 + 1.5 mm
    jig_chamfer: float = 0.03       # 입구 반폭 0.0395


def _quat_from_mat(R):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R, float).reshape(9))
    return q


def build_model(utter: UtterSpec | None = None, scene: SceneSpec | None = None):
    u, sc = utter or UtterSpec(), scene or SceneSpec()
    s = mujoco.MjSpec()
    s.option.timestep = sc.physics_dt
    s.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    s.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    s.option.impratio = 10
    s.option.jacobian = mujoco.mjtJacobian.mjJAC_DENSE      # 나사 잠금(weld) 토크 계산용
    s.visual.global_.offwidth, s.visual.global_.offheight = 1280, 960
    wb = s.worldbody
    wb.add_light(pos=[0.3, 0, 1.5], dir=[0, 0, -1], diffuse=[0.8, 0.8, 0.8])
    wb.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[2, 2, 0.01], rgba=[0.55, 0.5, 0.45, 1],
                friction=[sc.floor_friction, 0.005, sc.floor_roll], condim=sc.floor_condim)
    for a, y in zip(ARMS, (sc.arm_y, -sc.arm_y)):
        child = mujoco.MjSpec.from_file(PIPER_XML)
        child.body("link6").add_site(name="tcp", pos=TCP_OFFSET.tolist(), size=[0.005, 0, 0], rgba=[0, 1, 0, 1])
        # ⚠️ 그리퍼: menagerie 기본 kp 40 N/m 이면 지름 40 mm 다리를 닫아도 조임력 ≈ 0.8 N 이라 0.25 kg 다리가 미끄러짐.
        #    kp 를 올려 forcerange(±10 N, 원 모델 값)가 실제 조임력 상한이 되게 함. 실기 그리퍼 힘 사양 확인 후 교체.
        g = child.actuator("gripper")
        g.gainprm[0] = sc.gripper_kp
        g.biasprm[1] = -sc.gripper_kp
        g.forcerange = [-sc.gripper_force, sc.gripper_force]
        # ⚠️ 손가락 대칭(joint8 = −joint7) equality 가 기본 solref 0.02 로 무르면 쥔 다리가 한쪽으로 ~3 mm 쏠림 → 단단하게
        for e in child.equalities:
            e.solref = [0.004, 1.0]
        yaw = -np.sign(y) * sc.arm_yaw_in            # L(+y) 은 시계방향, R(−y) 은 반시계방향으로 → 안쪽
        fr = wb.add_frame(pos=[0, y, sc.arm_z], quat=[np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)])
        if sc.arm_z > 0:   # 받침대 (충돌 포함)
            wb.add_geom(name=f"{a}_pedestal", type=mujoco.mjtGeom.mjGEOM_BOX, pos=[0, y, sc.arm_z / 2],
                        size=[0.06, 0.06, sc.arm_z / 2], rgba=[0.3, 0.3, 0.3, 1])
        s.attach(child, prefix=f"{a}/", frame=fr)
    # 상판: 뒤집힘 (x 축 180° 회전) → body z=0(밑면)이 세계 위쪽
    cx, cy = sc.top_center
    top = wb.add_body(name="top", pos=[cx, cy, u.top_t], quat=[0, 1, 0, 0])
    top.add_freejoint(name="top_free")
    # 구멍 입구 = 상판 밑면(body z=0, 삽입 +z) → mouth="bottom"
    boxes = plate_with_holes_boxes(u.top_x, u.top_y, u.top_t, u.holes_xy(), u.stud_r + u.clearance,
                                   chamfer=u.hole_chamfer, mouth="bottom")
    vol = u.top_x * u.top_y * u.top_t
    for p, z, q in boxes:
        top.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, pos=p, size=z, quat=q, rgba=[0.95, 0.95, 0.95, 1],
                     friction=[sc.part_friction if sc.top_friction is None else sc.top_friction, 0.005, 0.0001], density=u.top_mass / vol,
                     solref=list(sc.part_solref), solmix=sc.part_solmix)
    for i, (hx, hy) in enumerate(u.holes_xy()):
        top.add_site(name=f"hole{i}", pos=[hx, hy, 0.0], size=[0.004, 0, 0], rgba=[1, 0, 0, 1])
    for k, (jx, jy) in enumerate(sc.jigs):
        jb = wb.add_body(name=f"jig{k}", pos=[jx, jy, 0.0])
        for p, z, q in plate_with_holes_boxes(sc.jig_size, sc.jig_size, sc.jig_t, [(0.0, 0.0)], sc.jig_hole_half,
                                              chamfer=sc.jig_chamfer, mouth="top"):
            jb.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, pos=p, size=z, quat=q, rgba=[0.4, 0.6, 0.9, 1],
                        friction=[sc.part_friction, 0.005, 0.0001], solref=list(sc.part_solref), solmix=sc.part_solmix)
    # 다리 4개
    stud_vol = np.pi * u.stud_r ** 2 * u.stud_len
    leg_vol = np.pi * u.leg_r ** 2 * u.leg_len
    dens = u.leg_mass / (stud_vol + leg_vol)
    for i in range(4):
        side = 1 if i < 2 else -1
        pos = [0.12, side * (sc.arm_y + 0.10 + 0.07 * (i % 2)), u.leg_r]
        # 눕힘: body z 축(다리 축)을 세계 +x 로 (스터드 끝이 팔 쪽, 다리는 +x 로 뻗음) — y 축 기준 +90°
        leg = wb.add_body(name=f"leg{i}", pos=pos, quat=[np.cos(np.pi / 4), 0, np.sin(np.pi / 4), 0])
        leg.add_freejoint(name=f"leg{i}_free")
        leg.add_geom(name=f"leg{i}_stud", type=mujoco.mjtGeom.mjGEOM_CYLINDER, fromto=[0, 0, 0, 0, 0, u.stud_len],
                     size=[u.stud_r, 0, 0], density=dens, rgba=[0.9, 0.9, 0.9, 1], friction=[sc.part_friction, 0.005, 0.0001],
                     solref=list(sc.part_solref), solmix=sc.part_solmix)
        leg.add_geom(name=f"leg{i}_body", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                     fromto=[0, 0, u.stud_len, 0, 0, u.stud_len + u.leg_len], size=[u.leg_r, 0, 0], density=dens,
                     rgba=[0.95, 0.95, 0.95, 1], friction=[sc.part_friction, 0.005, 0.0001],
                     solref=list(sc.part_solref), solmix=sc.part_solmix)
        leg.add_site(name=f"leg{i}_mid", pos=[0, 0, u.stud_len + u.leg_len / 2], size=[0.004, 0, 0])
    # 나사 체결 잠금용 weld (구멍 × 다리 16 쌍, 비활성 정의 — ThreadJoint 가 조임 판정 시 활성화)
    for h in range(4):
        for l in range(4):
            s.add_equality(name=f"lock_h{h}_l{l}", type=mujoco.mjtEq.mjEQ_WELD, name1="top", name2=f"leg{l}",
                           objtype=mujoco.mjtObj.mjOBJ_BODY, active=False, solref=[0.004, 1.0])
    # 카메라 (상판 중심을 바라봄)
    cam = np.array(sc.camera_pos); tgt = np.array([cx, cy, 0.0])
    zc = cam - tgt; zc /= np.linalg.norm(zc)
    xc = np.cross([0, 0, 1.0], zc); xc /= np.linalg.norm(xc)
    yc = np.cross(zc, xc)
    wb.add_camera(name="realsense", pos=cam.tolist(), quat=_quat_from_mat(np.stack([xc, yc, zc], 1)).tolist(), fovy=58)
    m = s.compile()
    return m, s


class BimanualUtterEnv:
    """물리 스텝·나사 연동·관절 위치 제어·감쇠 최소제곱 IK. 정책 인터페이스(관측·행동 정규화)는 다음 단계."""

    def __init__(self, utter: UtterSpec | None = None, scene: SceneSpec | None = None):
        self.u, self.sc = utter or UtterSpec(), scene or SceneSpec()
        self.model, self.spec = build_model(self.u, self.sc)
        self.data = mujoco.MjData(self.model)
        m = self.model
        self.qadr = {a: np.array([m.jnt_qposadr[m.joint(f"{a}/{j}").id] for j in ARM_JOINTS]) for a in ARMS}
        self.dadr = {a: np.array([m.jnt_dofadr[m.joint(f"{a}/{j}").id] for j in ARM_JOINTS]) for a in ARMS}
        self.act = {a: np.array([m.actuator(f"{a}/{j}").id for j in ARM_JOINTS]) for a in ARMS}
        self.grip = {a: m.actuator(f"{a}/gripper").id for a in ARMS}
        self.tcp = {a: m.site(f"{a}/tcp").id for a in ARMS}
        self.jrange = {a: m.jnt_range[[m.joint(f"{a}/{j}").id for j in ARM_JOINTS]] for a in ARMS}
        self.threads = []
        for h in range(4):
            hx, hy = self.u.holes_xy()[h]
            for l in range(4):
                self.threads.append(ThreadJoint(m, self.data, "top", f"leg{l}", hole_pos=[hx, hy, 0], hole_axis=[0, 0, 1],
                                                hole_ref=[1, 0, 0], stud_tip=[0, 0, 0], stud_axis=[0, 0, -1],
                                                stud_ref=[1, 0, 0], spec=self.u.thread, lock_eq=f"lock_h{h}_l{l}"))
        self.active_threads = None          # None = 16 쌍 모두, 아니면 [(hole, leg), ...] 만 계산 (속도)
        self.servo_ki = 5.0                 # 1/s, 서보 적분 이득 (joint1–5). 실기 서보의 정상상태 오차 제거를 흉내 ⚠️
        self.servo_integ_lim = 0.15         # rad
        self.reset()

    def reset(self):
        mujoco.mj_resetData(self.model, self.data)
        for a in ARMS:
            self.data.qpos[self.qadr[a]] = HOME_Q
            self.data.ctrl[self.act[a]] = HOME_Q
            self.data.ctrl[self.grip[a]] = 0.035
        for t in self.threads:
            t.reset()
        self.q_ref = {a: None for a in ARMS}
        self.integ = {a: np.zeros(6) for a in ARMS}
        self.integrate = {a: True for a in ARMS}
        mujoco.mj_forward(self.model, self.data)

    def set_target(self, a, q_ref, grip=None, integrate=True):
        """관절 목표 (서보 PI 사용). integrate=False 면 적분값을 고정 (접촉 중 순응성 유지).
        joint6 은 적분하지 않는다: ctrl6 − q6 가 곧 손목 토크 추정치(kp6·오차)가 되도록."""
        self.q_ref[a] = np.asarray(q_ref, float).copy()
        self.integrate[a] = integrate
        if grip is not None:
            self.data.ctrl[self.grip[a]] = grip

    def wrist_torque_est(self, a):
        """손목(joint6) 토크 추정 = 액추에이터 힘 (position 서보의 kp·오차, 고유수용 정보)."""
        return float(self.data.actuator_force[self.act[a][5]])

    def step(self, n=1):
        dt = self.model.opt.timestep
        pairs = None if self.active_threads is None else {h * 4 + l for h, l in self.active_threads}
        for _ in range(n):
            for a in ARMS:
                if self.q_ref[a] is not None:
                    err = self.q_ref[a] - self.data.qpos[self.qadr[a]]
                    if self.integrate[a]:
                        self.integ[a][:5] = np.clip(self.integ[a][:5] + self.servo_ki * err[:5] * dt,
                                                    -self.servo_integ_lim, self.servo_integ_lim)
                    self.data.ctrl[self.act[a]] = self.q_ref[a] + self.integ[a]
            self.data.xfrc_applied[:] = 0
            for k, t in enumerate(self.threads):
                if pairs is None or k in pairs:
                    t.apply(dt)
            mujoco.mj_step(self.model, self.data)

    def thread_status(self):
        out = []
        for k, t in enumerate(self.threads):
            if t.engaged or t.seated or t.damaged:
                out.append(dict(hole=k // 4, leg=k % 4, **{x: t.last[x] for x in ("depth", "turns", "seated", "tight", "damaged")}))
        return out

    def tcp_pose(self, a):
        d = self.data
        return d.site_xpos[self.tcp[a]].copy(), d.site_xmat[self.tcp[a]].reshape(3, 3).copy()

    def ik(self, a, pos, R=None, q0=None, restarts=12, seed=0, **kw):
        """여러 초기값(현재 자세 + 무작위)에서 _ik_once 를 돌려 오차가 가장 작은 해. 반환 (q, 위치오차 m, 자세오차 rad)."""
        rng = np.random.default_rng(seed)
        lo, hi = self.jrange[a][:, 0], self.jrange[a][:, 1]
        starts = [self.data.qpos[self.qadr[a]].copy() if q0 is None else np.asarray(q0, float), HOME_Q.copy()]
        starts += [rng.uniform(lo, hi) for _ in range(restarts)]
        best = None
        for qs in starts:
            q, pe, re = self._ik_once(a, pos, R, qs, **kw)
            score = pe + 0.05 * re
            if best is None or score < best[0]:
                best = (score, q, pe, re)
            if pe < 1e-3 and re < np.radians(1):
                break
        return best[1], best[2], best[3]

    def _ik_once(self, a, pos, R, q0, iters=300, damping=1e-4, tol=1e-4, rot_w=0.3, max_step=0.2):
        m = self.model
        dd = mujoco.MjData(m)
        dd.qpos[:] = self.data.qpos
        q = np.asarray(q0, float).copy()
        lo, hi = self.jrange[a][:, 0], self.jrange[a][:, 1]
        jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        sid = self.tcp[a]
        for _ in range(iters):
            dd.qpos[self.qadr[a]] = q
            mujoco.mj_kinematics(m, dd); mujoco.mj_comPos(m, dd)
            ep = np.asarray(pos) - dd.site_xpos[sid]
            if R is not None:
                Rc = dd.site_xmat[sid].reshape(3, 3)
                er = 0.5 * (np.cross(Rc[:, 0], R[:, 0]) + np.cross(Rc[:, 1], R[:, 1]) + np.cross(Rc[:, 2], R[:, 2]))
            else:
                er = np.zeros(3)
            if np.linalg.norm(ep) < tol and np.linalg.norm(er) < 1e-3:
                break
            mujoco.mj_jacSite(m, dd, jp, jr, sid)
            J = np.vstack([jp[:, self.dadr[a]], rot_w * jr[:, self.dadr[a]]]) if R is not None else jp[:, self.dadr[a]]
            e = np.r_[ep, rot_w * er] if R is not None else ep
            dq = J.T @ np.linalg.solve(J @ J.T + damping * np.eye(J.shape[0]), e)
            n = np.linalg.norm(dq)
            if n > max_step:
                dq *= max_step / n
            q = np.clip(q + dq, lo, hi)
        dd.qpos[self.qadr[a]] = q
        mujoco.mj_kinematics(m, dd)
        pe = float(np.linalg.norm(np.asarray(pos) - dd.site_xpos[sid]))
        re = 0.0
        if R is not None:
            Rc = dd.site_xmat[sid].reshape(3, 3)
            re = float(np.arccos(np.clip((np.trace(Rc.T @ R) - 1) / 2, -1, 1)))
        return q, pe, re

    def move_joints(self, a, q_target, secs, grip=None, steps_per_ctrl=10):
        """관절 목표로 선형 보간하며 이동 (position 액추에이터)."""
        q_start = self.data.ctrl[self.act[a]].copy()
        n = max(1, int(secs / (self.model.opt.timestep * steps_per_ctrl)))
        for k in range(1, n + 1):
            self.data.ctrl[self.act[a]] = q_start + (np.asarray(q_target) - q_start) * k / n
            if grip is not None:
                self.data.ctrl[self.grip[a]] = grip
            self.step(steps_per_ctrl)

    def render(self, camera="realsense", w=640, h=480):
        if not hasattr(self, "_renderer"):
            self._renderer = mujoco.Renderer(self.model, h, w)
        self._renderer.update_scene(self.data, camera=camera)
        return self._renderer.render()


def down_rot(yaw):
    """TCP 접근축(link6 z)을 세계 −z 로, 손가락 닫힘축(link6 y)을 세계 xy 평면의 yaw 방향으로."""
    y = np.array([np.cos(yaw), np.sin(yaw), 0.0])
    z = np.array([0, 0, -1.0])
    x = np.cross(y, z)
    return np.stack([x, y, z], 1)
