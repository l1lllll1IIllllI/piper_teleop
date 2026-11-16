"""단일 Piper · 같은 높이 작업면 · 손목 카메라 조건의 운동학 도달성 검사 (2026-11-02, exp006).

물리 시뮬레이션이 아니다. 관절 한계 안의 역기구학(IK) 해가 있는지, 그 자세에서 정적 충돌이 없는지, 손에 쥔 다리를 결합축으로
얼마나 연속해서 돌릴 수 있는지(재파지 횟수), 손목 카메라가 구멍을 볼 수 있는지만 본다. 접촉력·나사 맞물림·체결 성공은 판정하지 않는다.

좌표: 원점 = Piper 베이스 바닥면 중심 = 작업면 높이 (z = 0, 베이스를 작업면 위에 바로 둠). x = 베이스 정면, z = 위.
  기존 양팔 시뮬의 '베이스 +0.35 m 받침대' 배치는 쓰지 않는다.
결합축 d = 다리 스터드가 구멍으로 들어가는 방향(단위 벡터). 다리는 구멍에서 −d 쪽으로 뻗는다.
  - 상판을 뒤집어 작업면에 둠: d = (0, 0, −1)
  - 상판을 세워 지그에 고정: d = 수평 (베이스에서 멀어지는 방향 등)
쥐는 방식 = 동축 파지: 손가락이 다리 자유단을 감싸고 TCP 접근축(link6 +z) = d. 그래야 joint6 회전 = 다리 회전.
  TCP = 다리 자유단 + d·grip_depth.  (옆에서 쥐고 팔 전체로 돌리는 방식은 이 모듈 밖 — 기존 scripts/reach_study.py 참고)
다리 진행량 p: 스터드 끝이 구멍 입구에서 d 방향으로 들어간 거리. pre = −pre_gap(입구 위), mouth = 0(맞물림 시작), seated = seat_depth(완전 체결).
  자유단 E(p) = hole + d·(p − seat_depth) − d·L_out   (L_out = 완전 체결 때 구멍 입구 면에서 자유단까지 거리)

⚠️ 모든 치수·장착값은 호출자가 넘긴다. 이 모듈의 기본값은 '가정' 이며 실측값이 아니다 (experiments/exp006_single_piper_real/spec).
"""
from __future__ import annotations
import os
from dataclasses import dataclass, field, asdict
import numpy as np
import mujoco

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
PIPER_XML = os.path.join(ROOT, "third_party", "agilex_piper", "piper.xml")
TCP_OFFSET = np.array([0.0, 0.0, 0.105])          # 기존 시뮬과 같은 정의(손가락 패드 중심) ⚠️ 실기 그리퍼 TCP 미확인
HOME_Q = np.array([0.0, 1.57, -1.3485, 0.0, 0.0, 0.0])
JOINTS = [f"joint{i}" for i in range(1, 7)]

# 관절 한계 (rad). 출처가 서로 다르므로 세 집합을 둔다. 실제 펌웨어 한계·영점·부호가 MJCF 와 같은지는 미확인 ⚠️
#  - mjcf: third_party/agilex_piper/piper.xml (MuJoCo Menagerie, Piper_ros URDF 유래)
#  - sdk : agilexrobotics/piper_sdk piper_sdk/piper_param/piper_param_manager.py __PIPER_PARAM_ORIGIN (2026-11-02 확인)
#  - conservative: 두 집합의 교집합 (기본)
LIMITS_SDK = np.array([[-2.6179, 2.6179], [0.0, 3.14], [-2.967, 0.0], [-1.745, 1.745], [-1.22, 1.22], [-2.09439, 2.09439]])


@dataclass
class WristCam:
    """손목 카메라 상자 + 시야. 위치·자세는 link6 좌표 (광축 = link6 +z 로 가정). ⚠️ 기종·장착 미확인 — 모두 가정."""
    name: str = "none"
    half: tuple = (0.021, 0.021, 0.0115)     # 상자 반치수 (m)
    pos: tuple = (0.06, 0.0, 0.06)           # link6 원점 기준 상자 중심
    fov_long_deg: float = 87.0               # 긴 변 방향 시야각
    fov_short_deg: float = 58.0
    long_axis: str = "y"                     # 영상 긴 변이 link6 의 어느 축인지
    min_z: float = 0.07                      # 최소 깊이 거리 (m)
    max_z: float = 0.50


CAMS = {
    "none": None,
    # 아래 수치는 판매처·대리점 표기(2026-11-02 검색)이며 공식 데이터시트와 대조하지 않았다 ⚠️ — 출처는 spec/rig_assumptions.json
    "d405_assumed": WristCam("d405_assumed", (0.021, 0.021, 0.0115), (0.06, 0.0, 0.06), 87.0, 58.0, "y", 0.07, 0.50),
    "d435_assumed": WristCam("d435_assumed", (0.0125, 0.045, 0.0125), (0.06, 0.0, 0.06), 87.0, 58.0, "y", 0.28, 3.0),
    # 사용자 확인(2026-11-03): 손목 카메라 = D435. 크기 90×25×25 mm·깊이 시야 85.2×58°·동작 거리 ~0.3–3 m = Intel 공식 사양 페이지 (SKU 128255).
    #  장착 위치·방향은 여전히 가정 ⚠️ (link6 기준 (0.06, 0, 0.06) m, 광축 = 접근축, 긴 변 = link6 y)
    "d435": WristCam("d435", (0.0125, 0.045, 0.0125), (0.06, 0.0, 0.06), 85.2, 58.0, "y", 0.30, 3.0),
}


@dataclass
class Fixture:
    """상판(또는 좌판) 을 상자로 근사. 구멍은 상자 면 위에 있고 상자 안쪽으로 d 방향."""
    mode: str = "top_flipped"                # top_flipped (d = −z) | top_on_edge (d 수평)
    top_x: float = 0.419                      # 상판 짧은 변 (m)
    top_y: float = 0.581                      # 상판 긴 변
    top_t: float = 0.025                      # 두께 ⚠️
    inset: float = 0.045                      # 모서리 → 구멍 중심 ⚠️


@dataclass
class LegGeom:
    L_out: float = 0.404                      # 완전 체결 때 구멍 입구 면 → 다리 자유단 (m)
    leg_r: float = 0.020                      # ⚠️
    seat_depth: float = 0.018                 # ⚠️ 입구에서 완전 체결까지 스터드 진행량
    grip_depth: float = 0.020                 # 자유단 → TCP(패드 중심) 거리 (가정)
    pre_gap: float = 0.015                    # 삽입 전 스터드 끝 ↔ 입구


@dataclass
class ReachCfg:
    limits: str = "conservative"              # mjcf | sdk | conservative
    cam: str = "none"
    pos_tol: float = 0.002
    ori_tol_deg: float = 3.0
    pen_tol: float = 0.001                    # 이 깊이보다 깊게 겹치면 충돌
    twist_step_deg: float = 5.0
    twist_starts: int = 12
    max_joint_jump: float = 0.6               # 회전 연속 경로에서 한 걸음 관절 변화 상한 (rad)
    restarts: int = 10
    seed: int = 0


def frame_from_axis(d, yaw):
    """z = d, 그 둘레 yaw 회전. 기준 y0 = d × (세계 z 또는 x)."""
    d = np.asarray(d, float) / np.linalg.norm(d)
    a = np.array([0, 0, 1.0]) if abs(d[2]) < 0.9 else np.array([1.0, 0, 0])
    y0 = np.cross(d, a); y0 /= np.linalg.norm(y0)
    x0 = np.cross(y0, d)
    R0 = np.stack([x0, y0, d], 1)
    c, s = np.cos(yaw), np.sin(yaw)
    return R0 @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def _quat_z_to(d):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, frame_from_axis(d, 0.0).reshape(9))
    return q


def fixture_box(fx: Fixture, hole, d):
    """(중심, 반치수, quat). 배치 가정: top_flipped = 상판 바닥에 평평, 구멍이 베이스에 가까운 모서리 쪽(상판은 +x 와 바깥 y 로 뻗음).
    top_on_edge = 상판을 세워(면 법선 = d) 바닥에 세움, 구멍이 아래 모서리 쪽(높이 inset 기준이 아니라 hole z 그대로), 바깥 옆으로 뻗음."""
    hole = np.asarray(hole, float)
    if fx.mode == "top_flipped":
        sy = 1.0 if hole[1] >= 0 else -1.0
        cx = hole[0] - fx.inset + fx.top_x / 2
        cy = hole[1] - sy * fx.inset + sy * fx.top_y / 2
        return np.array([cx, cy, fx.top_t / 2]), np.array([fx.top_x / 2, fx.top_y / 2, fx.top_t / 2]), np.array([1.0, 0, 0, 0])
    d = np.asarray(d, float) / np.linalg.norm(d)
    lat = np.cross(np.array([0, 0, 1.0]), d); lat /= np.linalg.norm(lat)
    if lat[:2] @ hole[:2] < 0:
        lat = -lat                                                 # 바깥(베이스 중심선에서 먼 쪽)으로
    u = np.cross(d, lat)
    if u[2] < 0:
        u = -u                                                     # 상판 면 안에서 위쪽
    H, W = fx.top_x, fx.top_y                                      # 세운(기울인) 상판: 면 안 위쪽 = 짧은 변, 옆 = 긴 변
    c = hole + d * fx.top_t / 2 + lat * (W / 2 - fx.inset) + u * (H / 2 - fx.inset)   # 구멍 = 아래·바깥 모서리에서 inset
    R = np.stack([lat, u, d], 1)
    if np.linalg.det(R) < 0:
        R[:, 0] = -R[:, 0]
    q = np.zeros(4); mujoco.mju_mat2Quat(q, R.reshape(9))
    return c, np.array([W / 2, H / 2, fx.top_t / 2]), q


def fixture_bottom_z(fx: Fixture, hole, d):
    """고정물 상자 가장 낮은 꼭짓점 높이 (< 0 이면 작업면 아래로 들어가는 불가능한 배치)."""
    c, h, q = fixture_box(fx, hole, d)
    R = np.zeros(9); mujoco.mju_quat2Mat(R, q); R = R.reshape(3, 3)
    corners = [c + R @ (h * np.array(s)) for s in np.array(np.meshgrid([-1, 1], [-1, 1], [-1, 1])).T.reshape(-1, 3)]
    return float(min(p[2] for p in corners))


class SingleArmScene:
    def __init__(self, fx: Fixture, leg: LegGeom, hole, d, cfg: ReachCfg):
        self.fx, self.leg, self.cfg = fx, leg, cfg
        self.hole = np.asarray(hole, float); self.d = np.asarray(d, float) / np.linalg.norm(d)
        s = mujoco.MjSpec()
        s.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST    # piper.xml 과 같게 (attach 충돌 경고 방지, 운동학엔 무관)
        s.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
        s.option.impratio = 10
        wb = s.worldbody
        wb.add_geom(name="surface", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[3, 3, 0.01])
        child = mujoco.MjSpec.from_file(PIPER_XML)
        l6 = child.body("link6")
        l6.add_site(name="tcp", pos=TCP_OFFSET.tolist(), size=[0.005, 0, 0])
        self.cam = CAMS[cfg.cam]
        if self.cam is not None:
            l6.add_geom(name="wristcam", type=mujoco.mjtGeom.mjGEOM_BOX, size=list(self.cam.half), pos=list(self.cam.pos),
                        contype=1, conaffinity=1, group=3)
        fr = wb.add_frame(pos=[0, 0, 0])
        s.attach(child, prefix="arm/", frame=fr)
        c, h, q = fixture_box(fx, self.hole, self.d)
        fb = wb.add_body(name="fixture", pos=c.tolist(), quat=q.tolist())
        fb.add_geom(name="fixture", type=mujoco.mjtGeom.mjGEOM_BOX, size=h.tolist())
        lb = wb.add_body(name="leg", mocap=True, pos=[5, 5, 1])
        self.leg_half = leg.L_out / 2
        lb.add_geom(name="leg", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[leg.leg_r, self.leg_half, 0])
        self.m = s.compile()
        self.dd = mujoco.MjData(self.m)
        m = self.m
        self.qadr = np.array([m.jnt_qposadr[m.joint(f"arm/{j}").id] for j in JOINTS])
        self.dadr = np.array([m.jnt_dofadr[m.joint(f"arm/{j}").id] for j in JOINTS])
        self.tcp = m.site("arm/tcp").id
        self.l6 = m.body("arm/link6").id
        mj = m.jnt_range[[m.joint(f"arm/{j}").id for j in JOINTS]].copy()
        self.lim = {"mjcf": mj, "sdk": LIMITS_SDK,
                    "conservative": np.stack([np.maximum(mj[:, 0], LIMITS_SDK[:, 0]), np.minimum(mj[:, 1], LIMITS_SDK[:, 1])], 1)}[cfg.limits]
        self.gid = {n: m.geom(n).id for n in ("surface", "fixture", "leg")}
        self.cam_gid = m.geom("arm/wristcam").id if self.cam is not None else -1
        self.finger_bodies = {m.body("arm/link7").id, m.body("arm/link8").id}
        self.arm_bodies = {b for b in range(m.nbody) if m.body(b).name.startswith("arm/")}
        self.jp, self.jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))

    # ------------------------------------------------------------ 기하
    def free_end(self, p):
        L = self.leg
        return self.hole + self.d * (p - L.seat_depth) - self.d * L.L_out

    def tcp_target(self, p, yaw):
        return self.free_end(p) + self.d * self.leg.grip_depth, frame_from_axis(self.d, yaw)

    def set_leg(self, p):
        E = self.free_end(p)
        c = E + self.d * self.leg_half
        self.dd.mocap_pos[0] = c
        self.dd.mocap_quat[0] = _quat_z_to(self.d)

    def set_leg_pose(self, R_leg, free_end):
        """임의 자세의 다리 (R_leg z = 다리 축, 끝 쪽). 원기둥 = 자유단에서 z 로 L_out 길이 (robot_plan 용)."""
        self.dd.mocap_pos[0] = np.asarray(free_end, float) + R_leg[:, 2] * self.leg_half
        q = np.zeros(4); mujoco.mju_mat2Quat(q, np.asarray(R_leg, float).reshape(9))
        self.dd.mocap_quat[0] = q

    def leg_surface_clearance(self, p):
        E = self.free_end(p); M = self.hole + self.d * (p - self.leg.seat_depth)
        return float(min(E[2], M[2]) - self.leg.leg_r * np.sqrt(max(0.0, 1 - self.d[2] ** 2)))

    # ------------------------------------------------------------ IK
    def _fk(self, q):
        self.dd.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.m, self.dd); mujoco.mj_comPos(self.m, self.dd)
        return self.dd.site_xpos[self.tcp].copy(), self.dd.site_xmat[self.tcp].reshape(3, 3).copy()

    def ik(self, pos, R, q0, iters=120, rot_w=0.3, damping=1e-4, max_step=0.25):
        lo, hi = self.lim[:, 0], self.lim[:, 1]
        q = np.clip(np.asarray(q0, float).copy(), lo, hi)
        for _ in range(iters):
            p, Rc = self._fk(q)
            ep = pos - p
            er = 0.5 * (np.cross(Rc[:, 0], R[:, 0]) + np.cross(Rc[:, 1], R[:, 1]) + np.cross(Rc[:, 2], R[:, 2]))
            if np.linalg.norm(ep) < 1e-4 and np.linalg.norm(er) < 5e-4:
                break
            mujoco.mj_jacSite(self.m, self.dd, self.jp, self.jr, self.tcp)
            J = np.vstack([self.jp[:, self.dadr], rot_w * self.jr[:, self.dadr]])
            e = np.r_[ep, rot_w * er]
            dq = J.T @ np.linalg.solve(J @ J.T + damping * np.eye(6), e)
            n = np.linalg.norm(dq)
            if n > max_step:
                dq *= max_step / n
            q = np.clip(q + dq, lo, hi)
        p, Rc = self._fk(q)
        pe = float(np.linalg.norm(pos - p))
        re = float(np.degrees(np.arccos(np.clip((np.trace(Rc.T @ R) - 1) / 2, -1, 1))))
        return q, pe, re

    def ok_pose(self, pe, re):
        return pe <= self.cfg.pos_tol and re <= self.cfg.ori_tol_deg

    # ------------------------------------------------------------ 충돌
    def collisions(self, q, p):
        """정적 충돌 분류 (침투 > pen_tol). 손가락(link7·8)–다리 접촉은 파지로 보고 제외. 상판–다리는 겹칠 수 있으므로(삽입) 제외.
        p = None 이면 다리 자세를 바꾸지 않음 (set_leg_pose 로 미리 둔 자세)."""
        if p is not None:
            self.set_leg(p)
        self.dd.qpos[self.qadr] = q
        mujoco.mj_forward(self.m, self.dd)
        out = dict(arm_env=0, arm_leg=0, self_=0, cam_env=0, cam_leg=0)
        m = self.m
        for i in range(self.dd.ncon):
            c = self.dd.contact[i]
            if c.dist > -self.cfg.pen_tol:
                continue
            g1, g2 = c.geom1, c.geom2
            b1, b2 = m.geom_bodyid[g1], m.geom_bodyid[g2]
            gs = {g1, g2}
            if self.cam_gid in gs:
                other = g2 if g1 == self.cam_gid else g1
                if other == self.gid["leg"]:
                    out["cam_leg"] += 1
                elif m.geom_bodyid[other] not in self.arm_bodies:
                    out["cam_env"] += 1
                continue
            a1, a2 = b1 in self.arm_bodies, b2 in self.arm_bodies
            if a1 and a2:
                if {b1, b2} != self.finger_bodies:
                    out["self_"] += 1
            elif a1 or a2:
                other_g = g2 if a1 else g1
                arm_b = b1 if a1 else b2
                if other_g == self.gid["leg"]:
                    if arm_b not in self.finger_bodies:
                        out["arm_leg"] += 1
                else:
                    out["arm_env"] += 1
        return out

    def free(self, q, p):
        c = self.collisions(q, p)
        return all(v == 0 for v in c.values()), c

    # ------------------------------------------------------------ 카메라
    def cam_center(self, q, p):
        """광학 중심 = 카메라 상자 앞면(link6 +z 쪽) 중심 (가정). (위치, link6 회전)."""
        self.set_leg(p)
        self.dd.qpos[self.qadr] = q
        mujoco.mj_forward(self.m, self.dd)
        R6 = self.dd.xmat[self.l6].reshape(3, 3); p6 = self.dd.xpos[self.l6]
        return p6 + R6 @ np.asarray(self.cam.pos) + R6[:, 2] * self.cam.half[2], R6

    def camera_view(self, q, p, target):
        """손목 카메라에서 target 이 시야각·최소/최대 거리 안에 있고 가려지지 않는지. 반환 dict."""
        if self.cam is None:
            return None
        cpos, R6 = self.cam_center(q, p)
        v = np.asarray(target, float) - cpos
        loc = R6.T @ v
        z = loc[2]
        res = dict(depth_m=float(z))
        if z <= 0:
            res.update(in_fov=False, in_range=False, occluded=None, visible=False)
            return res
        al, sh = (1, 0) if self.cam.long_axis == "y" else (0, 1)
        ang_l = np.degrees(np.arctan2(abs(loc[al]), z)); ang_s = np.degrees(np.arctan2(abs(loc[sh]), z))
        in_fov = ang_l <= self.cam.fov_long_deg / 2 and ang_s <= self.cam.fov_short_deg / 2
        in_range = self.cam.min_z <= z <= self.cam.max_z
        dist = float(np.linalg.norm(v))
        gid = np.array([-1], np.int32)
        hit = mujoco.mj_ray(self.m, self.dd, cpos, v / dist, None, 1, self.l6, gid)
        occluded = bool(hit >= 0 and hit < dist - 0.003)
        res.update(in_fov=bool(in_fov), in_range=bool(in_range), occluded=occluded,
                   occluder=(self.m.geom(int(gid[0])).name or f"geom{int(gid[0])}") if occluded else None,
                   visible=bool(in_fov and in_range and not occluded))
        return res

    # ------------------------------------------------------------ 검사
    def solve_pose(self, p, yaw, q_hint, rng, need_free=True):
        pos, R = self.tcp_target(p, yaw)
        lo, hi = self.lim[:, 0], self.lim[:, 1]
        starts = [q_hint, HOME_Q] + [rng.uniform(lo, hi) for _ in range(self.cfg.restarts)]
        best_kin = None
        for qs in starts:
            q, pe, re = self.ik(pos, R, qs)
            if not self.ok_pose(pe, re):
                continue
            if best_kin is None:
                best_kin = q
            if not need_free or self.free(q, p)[0]:
                return q, True, True
        return best_kin, best_kin is not None, False

    def twist_arc(self, p, rng):
        """진행량 p 에서 한 번 쥔 채 결합축 둘레로 연속 회전 가능한 최대 각 (deg, 최대 360).
        시작 yaw 를 twist_starts 개 시도, 각각 ± 방향으로 twist_step 씩 IK 연속 추종(직전 해에서 출발, 관절 점프·충돌 없으면 통과)."""
        cfg = self.cfg
        step = np.radians(cfg.twist_step_deg)
        nmax = int(round(360 / cfg.twist_step_deg))
        best = (0.0, None, None)
        for k in range(cfg.twist_starts):
            y0 = 2 * np.pi * k / cfg.twist_starts
            q0, kin, fr = self.solve_pose(p, y0, HOME_Q, rng)
            if q0 is None or not fr:
                continue
            span = [0, 0]
            for sgn, idx in ((1, 1), (-1, 0)):
                q = q0
                for n in range(1, nmax + 1):
                    if span[0] + span[1] + 1 > nmax:
                        break
                    pos, R = self.tcp_target(p, y0 + sgn * n * step)
                    qn, pe, re = self.ik(pos, R, q, iters=60)
                    if not self.ok_pose(pe, re) or np.max(np.abs(qn - q)) > cfg.max_joint_jump or not self.free(qn, p)[0]:
                        break
                    q = qn; span[idx] = n
            arc = min(360.0, (span[0] + span[1]) * cfg.twist_step_deg)
            if arc > best[0]:
                best = (arc, float(np.degrees(y0 - span[0] * step)), float(np.degrees(y0 + span[1] * step)))
            if best[0] >= 360.0:
                break
        return best

    def evaluate(self, with_twist=True):
        L, cfg = self.leg, self.cfg
        rng = np.random.default_rng(cfg.seed)
        res = dict(hole=self.hole.round(4).tolist(), d=self.d.round(4).tolist(),
                   leg_surface_clearance_m=round(min(self.leg_surface_clearance(p) for p in (-L.pre_gap, 0.0, L.seat_depth)), 4),
                   fixture_bottom_z_m=round(fixture_bottom_z(self.fx, self.hole, self.d), 4) if self.fx.mode != "top_flipped" else 0.0)
        poses = {"pre": -L.pre_gap, "mouth": 0.0, "seated": L.seat_depth}
        # 빠른 기각: 손목 중심(TCP − 접근축·(0.105 + 0.091)) 이 어깨(joint2, z 0.123)에서 0.60 m 넘게 떨어지면
        #  link2·link3 길이 합(≈ 0.285 + 0.25 m, piper.xml)보다 멀어 IK 를 돌리지 않음
        wc = self.tcp_target(0.0, 0.0)[0] - self.d * (0.105 + 0.091)
        res["wrist_center_from_shoulder_m"] = round(float(np.linalg.norm(wc - np.array([0, 0, 0.123]))), 3)
        if res["wrist_center_from_shoulder_m"] > 0.60:
            for name in poses:
                res[name] = dict(reach_kin=False, reach_free=False, q=None, collisions_of_kin_solution=None,
                                 twist_arc_deg=0.0, twist_range_deg=None, skipped="wrist_center_too_far")
            res["twist_arc_min_deg"] = 0.0; res["regrasps_per_turn"] = None
            return res
        q_hint = HOME_Q
        for name, p in poses.items():
            reach_kin = reach_free = False; qs = None; coll = None
            for k in range(cfg.twist_starts):                               # 어떤 yaw 로든 닿는가
                yaw = 2 * np.pi * k / cfg.twist_starts
                q, kin, fr = self.solve_pose(p, yaw, q_hint, rng)
                reach_kin |= kin
                if fr:
                    reach_free, qs = True, q
                    break
                if kin and coll is None:
                    coll = self.collisions(q, p)
            res[name] = dict(reach_kin=bool(reach_kin), reach_free=bool(reach_free),
                             q=None if qs is None else np.round(qs, 4).tolist(),
                             collisions_of_kin_solution=coll if not reach_free else None)
            if qs is not None:
                q_hint = qs
        if self.cam is not None and res["pre"]["q"] is not None:
            q = np.array(res["pre"]["q"])
            # 구멍 중심과, 카메라 쪽 입구 가장자리(중심에서 카메라 방향으로 leg_r + 5 mm) 두 점
            cdir = self.cam_center(q, -L.pre_gap)[0] - self.hole
            cdir = cdir - (cdir @ self.d) * self.d
            n = np.linalg.norm(cdir)
            rim = self.hole + (cdir / n * (L.leg_r + 0.005) if n > 1e-6 else 0)
            res["camera_pre"] = dict(hole_center=self.camera_view(q, -L.pre_gap, self.hole),
                                     near_rim=self.camera_view(q, -L.pre_gap, rim))
        if with_twist:
            for name in ("mouth", "seated"):
                if res[name]["reach_free"]:
                    arc, a0, a1 = self.twist_arc(poses[name], rng)
                else:
                    arc, a0, a1 = 0.0, None, None
                res[name]["twist_arc_deg"] = arc
                res[name]["twist_range_deg"] = None if a0 is None else [round(a0, 1), round(a1, 1)]
            arc = min(res["mouth"]["twist_arc_deg"], res["seated"]["twist_arc_deg"])
            res["twist_arc_min_deg"] = arc
            res["regrasps_per_turn"] = None if arc <= 0 else int(np.ceil(360.0 / arc) - 1)
        return res


def evaluate_hole(fx: Fixture, leg: LegGeom, hole, d, cfg: ReachCfg, with_twist=True):
    sc = SingleArmScene(fx, leg, hole, d, cfg)
    r = sc.evaluate(with_twist=with_twist)
    r["cfg"] = asdict(cfg); r["fixture"] = asdict(fx); r["leg"] = asdict(leg)
    return r
