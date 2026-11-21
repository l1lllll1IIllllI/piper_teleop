"""양팔 Piper + 뒤집은 UTTER 상판 (모두 바닥 z=0) — 공개 G1 IKEA 데이터 재생·학습용 장면 (exp007, 2026-11-10).

사용자 지정 배치 (2026-11-10): 두 Piper base 중심 간격 0.40 m (y = ±0.20), base 높이 z = 0, 가구(상판)도 바닥 z = 0 위.
데이터에서 정한 것 (results/exp007, BitRobot G1 IKEA 데이터 CC-BY-4.0):
- 상판 방향: G1 은 조이는 동안 왼손이 오른손 집기점에서 왼쪽 0.31 m (UTTER 짧은 변 구멍 간격 0.329 m) → 짧은 변이 로봇 쪽 (상판 90° 회전)
- 오른팔이 다리를 꽂고 조이고, 왼팔은 다른 구석 위를 잡음 (데이터: 조이기 회전의 대부분이 오른손, 왼손은 조이기 내내 닫힘)
- 나사 완전 체결 회전 수 2.0 (데이터: 다리당 손 쥔 채 회전 중간값 2.1 회 — 미끄러짐 포함 상한) → seat_depth = 2 mm + 2.0 × 6 mm
임시값 ⚠️: 피치 6 mm·조임 토크·다리/상판 치수·그리퍼 힘 (casil/envs/twist_thread.py·bimanual_utter.py 기존값), 상판 위치(가까운 구멍 x 0.29 m)
v1 범위: 오른팔이 다리를 이미 쥔 상태에서 시작 (집기 제외) — 꽂기 → 조이기.

좌표: 세계 = 바닥 위, x 앞, y 왼쪽, z 위. 팔 a 의 base 좌표 = 세계 − (0, y_a, 0) (회전 없음) → teleop base 좌표와 같은 축.
다리 body: 원점 = 스터드 끝, +z 가 다리 축 (UtterSpec 정의).
"""
from __future__ import annotations

import threading
from dataclasses import dataclass, field, replace

import mujoco
import numpy as np

from casil.envs.bimanual_utter import PIPER_XML, UtterSpec
from casil.envs.twist_thread import ThreadJoint, ThreadSpec, plate_with_holes_boxes
from casil.teleop_sim.mj_kin import TCP_OFFSET

ARMS = ("L", "R")
ARM_JOINTS = [f"joint{i}" for i in range(1, 7)]
GRIP_OPEN = 0.035          # 손가락 1 개 이동 (m), 패드 간격 ≈ 75 mm
DATA_TURNS = 2.0           # 데이터 기반 완전 체결 회전 수


def data_thread_spec():
    t = ThreadSpec()
    return replace(t, seat_depth=t.start_depth + DATA_TURNS * t.pitch)


@dataclass
class SimSpec:
    arm_y: float = 0.20                 # ✅ 사용자 지정 (중심 간격 0.40 m)
    arm_z: float = 0.0                  # ✅ 사용자 지정
    near_hole_x: float = 0.34           # ⚠️ 가까운 두 구멍의 x. 0.29 에서는 데이터 꽂기 시작점(조이기 점보다 몸 쪽 5–7 cm)이
                                        #    base 에 너무 가까워 손목 최소 반경·IK 실패 (2026-11-10 블록 1·300) → 0.34 (옆 잡기 ±52° 가능)
    top_yaw_deg: float = 90.0           # 데이터: 짧은 변이 로봇 쪽
    gripper_kp: float = 1000.0          # ⚠️ bimanual_utter 와 같음
    gripper_force: float = 20.0         # ⚠️ T1b 조이기 기준
    floor_friction: float = 0.8
    part_friction: float = 0.6
    part_solref: tuple = (0.004, 1.0)
    part_solmix: float = 20.0
    physics_dt: float = 0.001
    arm_kp_scale: float = 1.0           # ⚠️ 관절 서보 강성 배율 (menagerie kp 80/80/80/40/10/10). 실기 MIT 추종 모드(teleop 사용)의 강성은 미확인
    servo_ki: float = 5.0               # ⚠️ 서보 적분 (joint1–5), bimanual_utter 와 같음
    servo_integ_lim: float = 0.15
    # 손목 관절(joint4–6) 마찰 (N·m). None = 모델 값 그대로 (menagerie 0.3). 위치 이득이 joint5·6 에서 10 N·m/rad 라 0.3 이면 ±1.7° 불감대
    # → 잡은 점에서 155 mm 떨어진 다리 끝이 ±4–5 mm (2026-11-14 꽂기 시험). 실기 값 미확인 — 꽂기 평가에서 민감도용으로만 바꿈
    wrist_frictionloss: float | None = None
    # ⚠️ 다리 회전 정지마찰 (자유관절 회전 dof 의 frictionloss, N·m). 나사 모델(twist_thread)은 점성 마찰만 있어 손을 떼도
    # 다리 무게(2.5 N)의 나사 토크 0.0024 N·m 로 계속 돌아 들어감 (≈0.014 회/s, 100 s 면 완전 체결 — 2026-11-10 정책 평가에서 발견).
    # 실물 나사는 자기 고정 → 구속 기반 마찰로 근사. 값은 크리프를 막고 손 조이기(≈0.4 N·m)에는 작은 수준으로 정함 (실측 아님)
    leg_rot_frictionloss: float = 0.003   # 바닥값. 맞물린 동안은 매 스텝 τ0 + μ_t·r_t·|축력| (나사 마찰의 정지 성분) 로 갱신 → 축 하중이 커져도 자기 고정
    leg_stiction: bool = True
    utter: UtterSpec = field(default_factory=lambda: UtterSpec(thread=data_thread_spec()))

    def arm_base(self, a):
        return np.array([0.0, self.arm_y if a == "L" else -self.arm_y, self.arm_z])

    def top_pose(self):
        """상판 중심 (x, y) 와 z 회전 — 가까운 두 구멍이 x = near_hole_x, y = ±(짧은 변 구멍 간격/2)."""
        u = self.utter
        hx_long = u.top_y / 2 - u.hole_inset           # 긴 변(body y) 방향 구멍 반간격 → 90° 회전 후 세계 x
        return np.array([self.near_hole_x + hx_long, 0.0]), np.deg2rad(self.top_yaw_deg)


def _quat_z(yaw):
    return np.array([np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)])


def top_quat(yaw):
    q = np.zeros(4)
    mujoco.mju_mulQuat(q, _quat_z(yaw), np.array([0.0, 1.0, 0.0, 0.0]))     # 뒤집힘(x 축 180°) 후 z 회전
    return q


def build_model(sc: SimSpec):
    u = sc.utter
    s = mujoco.MjSpec()
    s.option.timestep = sc.physics_dt
    s.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    s.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    s.option.impratio = 10
    s.option.jacobian = mujoco.mjtJacobian.mjJAC_DENSE
    s.visual.global_.offwidth, s.visual.global_.offheight = 1280, 960
    wb = s.worldbody
    wb.add_light(pos=[0.3, 0, 1.5], dir=[0, 0, -1], diffuse=[0.8, 0.8, 0.8])
    wb.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[2, 2, 0.01], rgba=[0.2, 0.2, 0.22, 1],
                friction=[sc.floor_friction, 0.005, 0.0001])
    for a in ARMS:
        child = mujoco.MjSpec.from_file(PIPER_XML)
        child.body("link6").add_site(name="tcp", pos=[0, 0, TCP_OFFSET], size=[0.005, 0, 0], rgba=[0, 1, 0, 1])
        g = child.actuator("gripper")
        g.gainprm[0] = sc.gripper_kp
        g.biasprm[1] = -sc.gripper_kp
        g.forcerange = [-sc.gripper_force, sc.gripper_force]
        for e in child.equalities:
            e.solref = [0.004, 1.0]
        if sc.arm_kp_scale != 1.0:
            for j in ARM_JOINTS:
                act = child.actuator(j)
                act.gainprm[0] *= sc.arm_kp_scale
                act.biasprm[1] *= sc.arm_kp_scale
        fr = wb.add_frame(pos=sc.arm_base(a).tolist())
        s.attach(child, prefix=f"{a}/", frame=fr)
    pf = dict(friction=[sc.part_friction, 0.005, 0.0001], solref=list(sc.part_solref), solmix=sc.part_solmix)
    (cx, cy), yaw = sc.top_pose()
    top = wb.add_body(name="top", pos=[cx, cy, u.top_t], quat=top_quat(yaw).tolist())
    top.add_freejoint(name="top_free")
    vol = u.top_x * u.top_y * u.top_t
    for p, z, q in plate_with_holes_boxes(u.top_x, u.top_y, u.top_t, u.holes_xy(), u.stud_r + u.clearance,
                                          chamfer=u.hole_chamfer, mouth="bottom"):
        top.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, pos=p, size=z, quat=q, rgba=[0.95, 0.95, 0.95, 1],
                     density=u.top_mass / vol, **pf)
    for i, (hx, hy) in enumerate(u.holes_xy()):
        top.add_site(name=f"hole{i}", pos=[hx, hy, 0.0], size=[0.004, 0, 0], rgba=[1, 0, 0, 1])
    stud_vol = np.pi * u.stud_r ** 2 * u.stud_len
    leg_vol = np.pi * u.leg_r ** 2 * u.leg_len
    dens = u.leg_mass / (stud_vol + leg_vol)
    leg = wb.add_body(name="leg", pos=[0.3, -0.5, 0.0])
    fj = leg.add_freejoint(name="leg_free")
    leg.add_geom(name="leg_stud", type=mujoco.mjtGeom.mjGEOM_CYLINDER, fromto=[0, 0, 0, 0, 0, u.stud_len],
                 size=[u.stud_r, 0, 0], density=dens, rgba=[0.9, 0.9, 0.9, 1], **pf)
    leg.add_geom(name="leg_body", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                 fromto=[0, 0, u.stud_len, 0, 0, u.stud_len + u.leg_len], size=[u.leg_r, 0, 0], density=dens,
                 rgba=[0.85, 0.75, 0.6, 1], **pf)
    for i in range(4):
        s.add_equality(name=f"lock{i}", type=mujoco.mjtEq.mjEQ_WELD, name1="top", name2="leg",
                       objtype=mujoco.mjtObj.mjOBJ_BODY, active=False, solref=[0.004, 1.0])
    wb.add_camera(name="overview", pos=[-0.30, 0.0, 0.70], xyaxes=[0, -1, 0, 0.8, 0, 0.6], fovy=60)
    m = s.compile()
    if sc.wrist_frictionloss is not None:
        for a in ARMS:
            for j in ARM_JOINTS[3:]:
                m.dof_frictionloss[m.jnt_dofadr[m.joint(f"{a}/{j}").id]] = sc.wrist_frictionloss
    if sc.leg_stiction:
        da = m.jnt_dofadr[m.joint("leg_free").id]
        m.dof_frictionloss[da + 3:da + 6] = sc.leg_rot_frictionloss
        # 마찰 구속을 단단하게: 기본 solimp(0.9, 0.95) 로는 20 N 으로 누를 때 20 s 에 0.28 회 미끄러짐 → (0.99, 0.999) 로 |Δ| < 0.01 회 (2026-11-10)
        m.dof_solref[da + 3:da + 6] = [0.004, 1.0]
        m.dof_solimp[da + 3:da + 6] = [0.99, 0.999, 0.001, 0.5, 2.0]
    return m, s


class DualPiperSim:
    """물리·나사·서보. 스레드 안전: 외부 스레드(실시간 실험)는 self.lock 을 잡고 접근."""

    def __init__(self, spec: SimSpec | None = None):
        self.sc = spec or SimSpec()
        self.model, self.spec = build_model(self.sc)
        self.data = mujoco.MjData(self.model)
        m = self.model
        self.lock = threading.RLock()
        self.qadr = {a: np.array([m.jnt_qposadr[m.joint(f"{a}/{j}").id] for j in ARM_JOINTS]) for a in ARMS}
        self.dadr = {a: np.array([m.jnt_dofadr[m.joint(f"{a}/{j}").id] for j in ARM_JOINTS]) for a in ARMS}
        self.act = {a: np.array([m.actuator(f"{a}/{j}").id for j in ARM_JOINTS]) for a in ARMS}
        self.grip = {a: m.actuator(f"{a}/gripper").id for a in ARMS}
        self.grip_q = {a: m.jnt_qposadr[m.joint(f"{a}/joint7").id] for a in ARMS}
        self.tcp = {a: m.site(f"{a}/tcp").id for a in ARMS}
        self.leg = m.body("leg").id
        self.leg_free = m.jnt_qposadr[m.joint("leg_free").id]
        self._leg_dof = m.jnt_dofadr[m.joint("leg_free").id]
        self.leg_push = 0.0
        self.top = m.body("top").id
        self.top_free = m.jnt_qposadr[m.joint("top_free").id]
        self.hole_site = [m.site(f"hole{i}").id for i in range(4)]
        self.base = {a: self.sc.arm_base(a) for a in ARMS}
        u = self.sc.utter
        mujoco.mj_forward(m, self.data)
        self.hole_R = int(np.argmin([np.linalg.norm(self.data.site_xpos[h][:2] - [self.sc.near_hole_x, -1]) for h in self.hole_site]))
        self.hole_L = int(np.argmin([np.linalg.norm(self.data.site_xpos[h][:2] - [self.sc.near_hole_x, 1]) for h in self.hole_site]))
        # 나사 모델은 가까운 두 구멍만 (먼 두 구멍은 팔이 닿지 않음 — 계산 시간 절반)
        hxy = u.holes_xy()
        self.threads = [ThreadJoint(m, self.data, "top", "leg", hole_pos=[hxy[i][0], hxy[i][1], 0], hole_axis=[0, 0, 1], hole_ref=[1, 0, 0],
                                    stud_tip=[0, 0, 0], stud_axis=[0, 0, -1], stud_ref=[1, 0, 0], spec=u.thread, lock_eq=f"lock{i}")
                        for i in (self.hole_R, self.hole_L)]
        self.q_ref = {a: np.zeros(6) for a in ARMS}
        self.integ = {a: np.zeros(6) for a in ARMS}
        self.q_bias = {a: np.zeros(6) for a in ARMS}       # 서보 목표에 더하는 숨은 어긋남 (track_disturb, 2026-11-18). 엔코더 (q) 에는 보이고 명령 (q_ref) 에는 안 보임
        self.t0 = 0.0

    # ---------------- reset
    def reset(self, q_init, grip_init, leg_pose=None, top_xy_jitter=(0.0, 0.0), settle_steps=300, close_R=False):
        """q_init: {arm: q6}, grip_init: {arm: ratio}. leg_pose: (stud_tip_world, yaw) 또는 None(장면 밖).
        close_R: 다리를 놓은 뒤 오른손 닫기 (쥔 상태로 시작)."""
        m, d, sc = self.model, self.data, self.sc
        mujoco.mj_resetData(m, d)
        (cx, cy), yaw = sc.top_pose()
        d.qpos[self.top_free:self.top_free + 7] = [cx + top_xy_jitter[0], cy + top_xy_jitter[1], sc.utter.top_t, *top_quat(yaw)]
        for a in ARMS:
            d.qpos[self.qadr[a]] = q_init[a]
            d.ctrl[self.act[a]] = q_init[a]
            d.ctrl[self.grip[a]] = grip_init[a] * GRIP_OPEN
            d.qpos[self.grip_q[a]] = grip_init[a] * GRIP_OPEN
        if leg_pose is not None:
            p, lyaw = leg_pose
            d.qpos[self.leg_free:self.leg_free + 7] = [*p, *_quat_z(lyaw)]
        for t in self.threads:
            t.reset()
        self.q_ref = {a: np.array(q_init[a], float) for a in ARMS}
        self.integ = {a: np.zeros(6) for a in ARMS}
        self.q_bias = {a: np.zeros(6) for a in ARMS}       # 서보 목표에 더하는 숨은 어긋남 (track_disturb, 2026-11-18). 엔코더 (q) 에는 보이고 명령 (q_ref) 에는 안 보임
        mujoco.mj_forward(m, d)
        if close_R:
            # 다리를 손 안에 고정한 채 손가락만 닫음 (중력으로 떨어지지 않게 다리 자유관절을 매 스텝 되돌림)
            qleg = d.qpos[self.leg_free:self.leg_free + 7].copy()
            d.ctrl[self.grip["R"]] = 0.0
            for _ in range(settle_steps):
                d.qpos[self.leg_free:self.leg_free + 7] = qleg
                d.qvel[m.jnt_dofadr[m.joint("leg_free").id]:][:6] = 0
                self.step(1)
        self.step(settle_steps)
        self.t0 = float(d.time)

    # ---------------- 명령 / 상태 (팔 base 좌표, rad)
    def set_cmd(self, a, q, grip_ratio=None):
        with self.lock:
            self.q_ref[a] = np.asarray(q, float).copy()
            if grip_ratio is not None:
                self.data.ctrl[self.grip[a]] = float(np.clip(grip_ratio, 0.0, 1.0)) * GRIP_OPEN

    def q(self, a):
        with self.lock:
            return self.data.qpos[self.qadr[a]].copy()

    def gripper_opening(self, a):
        with self.lock:
            return float(self.data.qpos[self.grip_q[a]] / GRIP_OPEN)

    def wrist_torque(self, a):
        with self.lock:
            return float(self.data.actuator_force[self.act[a][5]])

    def tcp_world(self, a):
        with self.lock:
            return self.data.site_xpos[self.tcp[a]].copy(), self.data.site_xmat[self.tcp[a]].reshape(3, 3).copy()

    def leg_pose(self):
        """(스터드 끝 세계 위치, 다리 축 단위벡터(스터드 → 위), 다리 회전행렬)."""
        with self.lock:
            R = self.data.xmat[self.leg].reshape(3, 3).copy()
            return self.data.xpos[self.leg].copy(), R[:, 2].copy(), R

    def hole_world(self, i):
        with self.lock:
            return self.data.site_xpos[self.hole_site[i]].copy()

    def thread_best(self):
        """가장 진행된 구멍의 나사 상태 dict (+hole 번호)."""
        best, bi = None, -1
        for i, t in enumerate(self.threads):
            st = t.last
            if not st:
                continue
            key = (st.get("tight", False), st.get("engaged", False), st.get("turns", 0.0))
            if best is None or key > (best.get("tight", False), best.get("engaged", False), best.get("turns", 0.0)):
                best, bi = st, i
        out = dict(best or {})
        out["hole"] = (self.hole_R, self.hole_L)[bi] if bi >= 0 else -1
        out["damaged"] = any(t.damaged for t in self.threads)
        return out

    @property
    def time(self):
        return float(self.data.time) - self.t0

    # ---------------- 물리
    def step(self, n=1):
        m, d, sc = self.model, self.data, self.sc
        dt = m.opt.timestep
        with self.lock:
            for _ in range(n):
                for a in ARMS:
                    tgt = self.q_ref[a] + self.q_bias[a]
                    err = tgt - d.qpos[self.qadr[a]]
                    self.integ[a][:5] = np.clip(self.integ[a][:5] + sc.servo_ki * err[:5] * dt, -sc.servo_integ_lim, sc.servo_integ_lim)
                    d.ctrl[self.act[a]] = tgt + self.integ[a]
                d.xfrc_applied[:] = 0
                for t in self.threads:
                    t.apply(dt)
                if self.leg_push:                       # 시험용: 다리를 아래로 누르는 외력 (N)
                    d.xfrc_applied[self.leg, 2] -= self.leg_push
                if sc.leg_stiction:
                    self._update_stiction()
                mujoco.mj_step(m, d)

    def _update_stiction(self):
        """다리 회전 정지마찰 = 맞물린 나사의 마찰 τ0 + μ_t r_t |F_ax| (ThreadJoint 의 점성 마찰과 같은 크기의 정지 성분)."""
        ts = self.sc.utter.thread
        fl = self.sc.leg_rot_frictionloss
        for t in self.threads:
            st = t.last
            if st and (st.get("engaged") or st.get("locked")):
                fl = max(fl, ts.tau0 + ts.mu_t * ts.r_t * abs(st.get("f_axial", 0.0)))
        da = self._leg_dof
        self.model.dof_frictionloss[da + 3:da + 6] = fl

    def render(self, camera="overview", w=640, h=480):
        if not hasattr(self, "_renderer"):
            self._renderer = mujoco.Renderer(self.model, h, w)
        with self.lock:
            self._renderer.update_scene(self.data, camera=camera)
            return self._renderer.render()
