"""
가구 조립 장면: IKEA UTTER (상판 1 + 돌려 끼우는 다리 4)

공식 CAD 나 IROS 2026 대회의 시뮬레이션 자료가 아니라, 연구실 실물을 RealSense D435i 로 찍어 잰 치수로 기본 도형을 써서
직접 만든 모델이다.

    실측 (2026-11-26, teleop_logs/rgbd_20261126_16*_parts_*; A4 용지로 눈금 확인: 210 → 217 mm, 297 → 301 mm, 오차 약 3 %)
        소켓 중심 간격 231 mm (정사각형, 4 변 227~233 mm), 소켓 바깥지름 48 / 안지름 39 mm, 높이 26 mm
        다리 길이 281 mm, 지름 23 mm (발 쪽) ~ 38 mm (나사 쪽), 끼운 뒤 다리 끝 높이 268 mm → 삽입 깊이 약 16 mm
        조임 회전 3 ~ 3.5 바퀴 (사용자가 실물로 센 값)
        → 상판이 약 28 cm 정사각형이다. IKEA 제품 정보의 UTTER 탁자 (58 x 42 x 43 cm) 가 아니라 같은 이름의 의자 크기다.
    추정 (재지 못함)  다리 질량 0.12 kg, 판 두께 4 mm, 굵은 끝의 길이 40 mm, 돌릴 때 걸리는 마찰 0.05 N·m
    단순화           다리는 원기둥 두 개 (몸통 지름 26 mm + 나사 쪽 지름 38 mm). 실제는 연속으로 굵어지는 원뿔형이다.

배치 (PiPER 의 손목 구조 때문에 이렇게 정했다)
    - 다리를 돌리려면 Gripper 축이 다리 축과 나란해야 한다. PiPER 는 Gripper 를 수직 아래로 향하기 어렵고 (J5 ±70 deg),
      완전히 수평으로 두면 J4 와 J6 축이 겹치는 특이 자세가 되어 손목이 엉뚱하게 돈다 (시뮬레이션에서 확인).
      그래서 상판을 이젤처럼 30 deg 뒤로 기울여 세우고, 다리를 30 deg 아래로 향하게 들고 가서 끼운다. 이때 J5 는 26~50 deg.
    - 두 base 의 간격 (0.5 m) 이 소켓 간격 (231 mm) 보다 넓어, 아래쪽 소켓은 각 팔의 정면에서 13 cm 안쪽에 있다.
      소켓 축은 정면을 향하므로 끼울 때 Gripper 가 팔의 방위각에서 약 15 deg 틀어지고 J4 가 약 45 deg 돌아간다.
    - 다리 받침은 굵은 나사 쪽 끝이 걸리지 않게 만들었다 (처음에는 굵은 끝이 기둥과 옆 턱 뒤에 걸려 들어 올리지 못했다).
    - 위쪽 소켓 2 개는 높아서 30 deg 자세로는 손이 닿지 않는다. 아래쪽 2 개를 조립한 뒤
      지그가 상판을 면 안에서 180 deg 돌려 나머지 2 개를 아래로 내린다 (자동).
    - 상판은 지그에 고정되어 있다 (사람이나 다른 팔이 잡아 주는 역할을 지그가 대신함).

나사 관절
    소켓마다 "nut" 이 상판에 붙어 있고, nut 은 소켓 축 둘레 회전 (hinge) 과 축 방향 이동 (slide) 을 한다.
    두 관절은 이동 = LEAD/(2π) × 회전 으로 묶여 있다 (나사). 이 관계는 매 step 뒤에 이동 관절의 위치와 속도를 회전에서
    계산해 덮어쓰는 방식으로 지킨다. (MuJoCo 의 관절 결합 구속으로 해 봤으나 20 N 으로 밀면 돌지 않고 10~30 mm 들어가
    나사 노릇을 하지 못했다.) 따라서 축 방향으로 밀어도 들어가지 않고, 민다고 저절로 돌지도 않는다 (자기 잠금 나사).
    다리 끝이 소켓 입구에 맞게 들어오면 다리를 nut 에 고정한다 (맞물림). 그 뒤로는 다리를 돌려야만 들어간다.
    끝까지 돌리면 관절 한계에 닿는다 (조임 완료). 나사산의 형상, 엇물림, 조임 토크는 계산하지 않는다.
"""

import numpy as np

# ---------------- 치수 (m) ----------------
TOP_L, TOP_W, TOP_T = 0.28, 0.28, 0.004         # 상판 길이, 폭, 판 두께 (실측: 소켓 중심 간격 231 mm + 소켓 바깥지름 48 mm)
SOCKET_INSET = 0.0245                           # 모서리에서 소켓 중심까지 → 소켓 중심 간격 231 mm
COLLAR_DEPTH = 0.022                            # 소켓 테두리가 판에서 나온 길이 (실측: 판 포함 전체 높이 26 mm)
LEG_R, LEG_LEN, LEG_MASS = 0.013, 0.281, 0.12   # 다리 몸통 반지름 (실측 지름 23~28 mm), 길이 (실측 281 mm). 질량은 추정
LEG_HEAD_R, LEG_HEAD_LEN = 0.019, 0.04          # 나사 쪽 끝의 굵은 부분 (실측 지름 약 38 mm, 길이는 영상에서 본 근사)
SOCKET_IN = LEG_HEAD_R + 0.002                  # 소켓 안쪽 반폭 (틈 한쪽 2 mm). 실측 소켓 안지름 약 39 mm
LEAD = 0.005                                    # 한 바퀴에 들어가는 깊이 (실측 삽입 깊이 약 16 mm ÷ 3.25 바퀴)
TURNS = 3.25                                    # 끝까지 조이는 데 필요한 회전 (사용자가 실물로 센 값: 3 ~ 3.5 바퀴)
THREAD_FRICTION = 0.05                          # N·m
FEED_ARMATURE = 2.0                             # nut 의 축 방향 가상 질량 (kg)
ENGAGE_DEPTH = 0.005                            # 소켓 입구에서 이만큼 들어온 곳에서 나사가 물림
ENGAGE_RADIAL, ENGAGE_AXIAL, ENGAGE_TILT_DEG = 0.003, 0.003, 6.0

# ---------------- 배치. 좌표는 왼팔 base 기준: X 앞, Y 왼쪽, Z 위 ----------------
TILT_DEG = 30.0
_c, _s = np.cos(np.deg2rad(TILT_DEG)), np.sin(np.deg2rad(TILT_DEG))
AXIS = np.array([_c, 0.0, -_s])                 # 다리가 들어가는 방향 (30 deg 아래)
PLATE_UP = np.array([_s, 0.0, _c])              # 상판 면을 따라 위쪽
PLATE_Y = np.array([0.0, 1.0, 0.0])
R_TOP = np.column_stack([PLATE_Y, PLATE_UP, AXIS])     # 상판 body 좌표 (x 옆, y 면 따라 위, z 들어가는 방향)

LEGS = [f"leg{i + 1}" for i in range(4)]
LEG_SIDE = ["left", "right", "left", "right"]   # 조립 순서대로: 왼팔, 오른팔, (상판 180 deg 회전), 왼팔, 오른팔
# 다리별 소켓 위치 (상판 body 의 x, y). 앞의 둘은 처음부터 아래쪽, 뒤의 둘은 상판을 돌리면 아래로 내려옴
_hx, _hy = TOP_L / 2 - SOCKET_INSET, TOP_W / 2 - SOCKET_INSET
SOCKET_B = [(_hx, -_hy), (-_hx, -_hy), (-_hx, _hy), (_hx, _hy)]
ENGAGE_Z = -COLLAR_DEPTH + ENGAGE_DEPTH         # 맞물리는 점의 body z (밑면이 z = 0)

# 왼팔 쪽 아래 소켓의 맞물림 점이 여기 오도록 상판을 놓는다 (Gripper 가 다루기 좋은 높이)
# 상판 (28 cm) 이 두 base (간격 0.5 m) 의 가운데에 오게 한다: 아래 두 소켓이 각 팔의 정면에서 13 cm 안쪽
_LOW_LEFT = np.array([0.70, -0.25 + (TOP_L / 2 - SOCKET_INSET), 0.15])
TOP_POS = _LOW_LEFT - R_TOP @ np.array([SOCKET_B[0][0], SOCKET_B[0][1], ENGAGE_Z])
BASE_Y = {"left": 0.0, "right": -0.5}           # 두 base 의 Y (base 간격 0.5 m 전제)

# 다리 받침: 다리를 그 팔의 base 에서 뻗어 나가는 방향 (방위각) 으로, 30 deg 아래로 기울여 놓는다.
# base 에서 0.36 m 보다 가까우면 teleop 의 안전 규칙 (손목이 base 에 가까울 때 툴을 세움) 때문에 30 deg 자세를 만들 수 없다.
RACK_R0, RACK_Z0 = 0.43, 0.31                   # 다리의 로봇 쪽 (위쪽) 끝: base 축에서의 거리, 높이 (J5 가 20~55 deg 인 높이대)
RACK_AZ = [14.0, -14.0, 36.0, -36.0]            # 다리별 방위각 (deg), 그 다리를 다룰 팔의 base 기준. 받침 사이가 10 cm 면 Gripper 가 옆 받침에 걸렸음
FLIP_SPEED = 0.8                                # 지그가 상판을 돌리는 속도 (rad/s)
FLIP_WAIT = 12.0                                # 아래쪽 두 다리가 조여지고 이만큼 지난 뒤 돌림 (s). 2 초로 했을 때는 물러나던 팔을 상판이 쳤음

# 부품을 보는 작업대 카메라 세 대 (교시 보조의 부품 읽기용, sim_assist.py): 이름 → (위치, 보는 점, 영상의 위쪽, 세로 화각 deg)
# 위에서 하나, 양옆에서 하나씩. 받침 위의 다리와 소켓 앞의 다리를 모두 축에 비스듬하거나 옆에서 보고 (시선과 축의 cos 0.5 이하),
# 위 카메라와 옆 카메라의 시선이 다리 축 둘레로 60 deg 넘게 벌어진다. 시뮬레이션에서 정한 배치이며 실제 장비의 배치가 아니다
BENCH_CAMS = {
    "bench_top": ([0.55, -0.25, 1.40], [0.55, -0.25, 0.20], (1.0, 0.0, 0.0), 35.0),
    "bench_left": ([0.55, 0.80, 0.65], [0.55, 0.00, 0.20], (0.0, 0.0, 1.0), 45.0),
    "bench_right": ([0.55, -1.30, 0.65], [0.55, -0.50, 0.20], (0.0, 0.0, 1.0), 45.0),
}


def rack_pose(i):
    """다리 i 가 받침에 놓인 자세: (로봇 쪽 끝 위치, 축 방향 단위벡터)"""

    az = np.deg2rad(RACK_AZ[i])
    h = np.array([np.cos(az), np.sin(az), 0.0])
    near = np.array([0.0, BASE_Y[LEG_SIDE[i]], RACK_Z0]) + RACK_R0 * h
    return near, _c * h - _s * np.array([0.0, 0.0, 1.0])


def axis_frame(u):
    """z 축이 u 인 회전행렬 (x 축은 수평)"""

    z = u / np.linalg.norm(u)
    x = np.cross([0.0, 0.0, 1.0], z)
    x = x / np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


def _quat(R):
    import mujoco

    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.ascontiguousarray(R, dtype=float).reshape(9))
    return q


def look_at(pos, target, up=(0.0, 0.0, 1.0)):
    """pos 에서 target 을 보는 카메라의 xyaxes (MuJoCo: 카메라는 -z 를 본다)"""

    f = np.asarray(target, dtype=float) - np.asarray(pos, dtype=float)
    f = f / np.linalg.norm(f)
    x = np.cross(f, up)
    x = x / np.linalg.norm(x)
    return [*x, *np.cross(x, f)]


def add_to_spec(spec):

    import mujoco

    G, J = mujoco.mjtGeom, mujoco.mjtJoint
    wb = spec.worldbody
    white, gray, steel = [0.95, 0.95, 0.93, 1], [0.7, 0.7, 0.72, 1], [0.35, 0.37, 0.4, 1]

    # 조작자 쪽 (로봇 뒤 위) 에서 보는 카메라
    wb.add_camera(name="operator", pos=[-0.60, -0.25, 1.00], xyaxes=[0, -1, 0, 0.5, 0, 0.87])
    for name, (pos, look, up, fovy) in BENCH_CAMS.items():
        wb.add_camera(name=name, pos=pos, xyaxes=look_at(pos, look, up), fovy=fovy)

    # 지그 (고정): 상판 뒤의 기둥과 바닥판
    back = TOP_POS + AXIS * (TOP_T + 0.03)
    wb.add_geom(type=G.mjGEOM_BOX, size=[0.03, 0.04, back[2] / 2], pos=[back[0] + 0.02, TOP_POS[1], back[2] / 2], rgba=steel)
    wb.add_geom(type=G.mjGEOM_BOX, size=[0.10, 0.20, 0.008], pos=[back[0] + 0.02, TOP_POS[1], 0.008], rgba=steel)

    # 상판: 면에 수직인 축 둘레로 도는 관절 하나 (지그가 돌림. Utter.update 가 각도를 직접 정함)
    top = wb.add_body(name="top", pos=TOP_POS, quat=_quat(R_TOP))
    top.add_joint(name="flip", type=J.mjJNT_HINGE, axis=[0, 0, 1], armature=5.0)
    top.add_geom(type=G.mjGEOM_BOX, size=[TOP_L / 2, TOP_W / 2, TOP_T / 2], pos=[0, 0, TOP_T / 2], rgba=white, mass=0.95)

    o, t, h = SOCKET_IN + 0.003, 0.003, COLLAR_DEPTH / 2
    for i, (sx, sy) in enumerate(SOCKET_B):
        for dx, dy, hx, hy in ((o, 0, t, o + t), (-o, 0, t, o + t), (0, o, SOCKET_IN, t), (0, -o, SOCKET_IN, t)):
            top.add_geom(type=G.mjGEOM_BOX, size=[hx, hy, h], pos=[sx + dx, sy + dy, -h], rgba=gray, mass=0.005)

        # nut: 원점 = 맞물리는 점, z = 들어가는 방향
        nut = top.add_body(name=f"nut{i + 1}", pos=[sx, sy, ENGAGE_Z])
        nut.add_joint(name=f"turn{i + 1}", type=J.mjJNT_HINGE, axis=[0, 0, 1], range=[0, TURNS * 360.0],   # MjSpec 의 각도 단위는 deg
                      limited=True, frictionloss=THREAD_FRICTION, damping=0.02, armature=0.0005)
        nut.add_joint(name=f"feed{i + 1}", type=J.mjJNT_SLIDE, axis=[0, 0, 1], armature=FEED_ARMATURE)
        nut.add_geom(type=G.mjGEOM_SPHERE, size=[0.004, 0, 0], mass=0.01, contype=0, conaffinity=0, rgba=[0, 0, 0, 0])

    # 다리: 기준 자세 (qpos0) = 소켓에 물린 순간의 자세 → weld 의 상대 자세를 MuJoCo 가 여기서 계산
    for i, n in enumerate(LEGS):
        tip = TOP_POS + R_TOP @ np.array([SOCKET_B[i][0], SOCKET_B[i][1], ENGAGE_Z])
        b = wb.add_body(name=n, pos=tip - AXIS * (LEG_LEN / 2), quat=_quat(R_TOP))
        b.add_freejoint(name=n)
        # 접촉을 단단하게 (priority 로 이 값이 쓰이게 함): 기본값으로는 가벼운 손가락 (26 g) 과의 접촉이 물러서
        # 손가락 접촉면이 다리 속으로 8~18 mm 파고들고, 벌리라는 명령에도 빠져나오지 못했다
        b.add_geom(type=G.mjGEOM_CYLINDER, size=[LEG_R, LEG_LEN / 2, 0], rgba=white, mass=LEG_MASS,
                   friction=[1.5, 0.02, 0.0005], condim=4, priority=1, solref=[0.004, 1.0], solimp=[0.95, 0.99, 0.001, 0.5, 2])
        b.add_geom(type=G.mjGEOM_CYLINDER, size=[LEG_HEAD_R, LEG_HEAD_LEN / 2, 0], pos=[0, 0, LEG_LEN / 2 - LEG_HEAD_LEN / 2],
                   rgba=white, mass=0.0001, friction=[1.5, 0.02, 0.0005], condim=4, priority=1, solref=[0.004, 1.0],
                   solimp=[0.95, 0.99, 0.001, 0.5, 2])                      # 나사 쪽 굵은 끝 (소켓에 들어가는 부분)
        # 돌아가는 것이 보이도록 옆면에 줄 하나. 겉면에서 0.6 mm 만 나오게 한다: 4 mm 튀어나온 띠였을 때는 다리의 윤곽이 한쪽으로 넓어져
        # 카메라로 읽은 축이 1 ~ 2 mm 치우쳤다 (실제 다리에는 없는 것)
        b.add_geom(type=G.mjGEOM_BOX, size=[0.0006, 0.004, LEG_LEN / 2], pos=[LEG_R, 0, 0], rgba=[0.2, 0.4, 0.9, 1],
                   contype=0, conaffinity=0, mass=0.0001)
        e = spec.add_equality(name=f"grip_{n}", type=mujoco.mjtEq.mjEQ_WELD, objtype=mujoco.mjtObj.mjOBJ_BODY,
                              name1=f"nut{i + 1}", name2=n)
        e.solref = [0.004, 1.0]              # 기본값 (0.02) 은 가벼운 다리에 너무 물러서 20 N 으로 밀면 25 mm 들어갔음
        e.data[:] = 0.0                      # 상대 자세를 비워 두면 기준 자세 (qpos0) 에서 계산됨
        e.data[10] = 1.0
        e.active = False

    # 다리 받침 (고정): 기둥 두 개 + 옆 턱 + 아래쪽 끝의 멈춤턱 (기울어져 있어 미끄러지지 않게)
    for i in range(4):
        near, u = rack_pose(i)
        R = axis_frame(u)
        q = _quat(R)
        # 굵은 끝 (마지막 40 mm) 에서 떨어진 곳만 받치고, 옆 턱은 굵은 끝이 지나갈 만큼 벌린다.
        # (기둥을 0.22 에 두고 턱을 몸통 굵기에 맞췄을 때는 굵은 끝이 기둥과 턱 뒤에 걸려, 들어 올릴 때 다리가 끼이고 손가락이 벌어졌다)
        for d in (0.08, 0.18):
            c = near + u * d                                   # 다리 축 위의 점
            under = c - np.array([0.0, 0.0, 1.0]) * (LEG_R / _c)
            wb.add_geom(type=G.mjGEOM_BOX, size=[0.012, 0.012, under[2] / 2], pos=[under[0], under[1], under[2] / 2], rgba=steel)
            for sgn in (-1, 1):
                p = c + sgn * R[:, 0] * (LEG_HEAD_R + 0.007)
                wb.add_geom(type=G.mjGEOM_BOX, size=[0.004, 0.012, 0.012], pos=p, quat=q, rgba=steel)
        stop = near + u * (LEG_LEN + 0.005)
        wb.add_geom(type=G.mjGEOM_BOX, size=[0.03, 0.03, 0.004], pos=stop, quat=q, rgba=steel)
        wb.add_geom(type=G.mjGEOM_BOX, size=[0.012, 0.012, stop[2] / 2], pos=[stop[0], stop[1], stop[2] / 2 - 0.02], rgba=steel)


class Utter:
    """나사 맞물림, 조임, 지그 회전 관리. PiperSim 이 매 step 뒤에 update() 를 부른다"""

    def __init__(self, model, data):

        import mujoco

        self.mj = mujoco
        self.model, self.data = model, data
        self.top = model.body("top").id
        self.leg = {n: model.body(n).id for n in LEGS}
        self.leg_geoms = {n: {g for g in range(model.ngeom) if model.geom_bodyid[g] == self.leg[n]} for n in LEGS}
        robot_bodies = {b for b in range(model.nbody) if model.body(b).name.startswith(("left_", "right_"))}
        self.robot_geoms = {g for g in range(model.ngeom) if model.geom_bodyid[g] in robot_bodies}
        self.nut = {n: model.body(f"nut{i + 1}").id for i, n in enumerate(LEGS)}
        self.eq = {n: model.equality(f"grip_{n}").id for n in LEGS}
        J = lambda name: model.joint(name)
        self.turn = {n: J(f"turn{i + 1}").qposadr[0] for i, n in enumerate(LEGS)}
        self.turn_v = {n: J(f"turn{i + 1}").dofadr[0] for i, n in enumerate(LEGS)}
        self.feed = {n: J(f"feed{i + 1}").qposadr[0] for i, n in enumerate(LEGS)}
        self.feed_v = {n: J(f"feed{i + 1}").dofadr[0] for i, n in enumerate(LEGS)}
        self.flip_q, self.flip_v = J("flip").qposadr[0], J("flip").dofadr[0]
        self.rel0 = {n: model.eq_data[self.eq[n], 6:10].copy() for n in LEGS}     # 물린 자세의 상대 회전 (nut 기준)
        self.engaged = []
        self.reset()

    def reset(self):
        """다리를 받침에 놓고, 나사를 모두 풀고, 상판을 처음 방향으로"""

        for i, n in enumerate(LEGS):
            j = self.model.joint(n)
            near, u = rack_pose(i)
            c = near + u * LEG_LEN / 2 + np.array([0.0, 0.0, 0.002])
            self.data.qpos[j.qposadr[0]:j.qposadr[0] + 7] = [*c, *_quat(axis_frame(u))]
            self.data.qvel[j.dofadr[0]:j.dofadr[0] + 6] = 0
            self.data.eq_active[self.eq[n]] = 0
            self.data.qpos[self.turn[n]] = 0.0
            self.data.qpos[self.feed[n]] = 0.0
        self.data.qpos[self.flip_q] = 0.0
        self.engaged = []
        self.flip_target = 0.0
        self.seated_since = None
        self.mj.mj_forward(self.model, self.data)

    # ---------------- 상태 ----------------

    def top_R(self):
        return self.data.xmat[self.top].reshape(3, 3)

    def socket(self, i):
        """다리 i 의 소켓: (맞물리는 점, 들어가는 방향) — 지금 상판 자세 기준"""

        R = self.top_R()
        return self.data.xpos[self.top] + R @ np.array([SOCKET_B[i][0], SOCKET_B[i][1], ENGAGE_Z]), R[:, 2].copy()

    def leg_ends(self, name):
        """(로봇 쪽 끝, 소켓 쪽 끝, 축 방향 단위벡터)"""

        i = self.leg[name]
        R = self.data.xmat[i].reshape(3, 3)
        c = self.data.xpos[i]
        return c - R[:, 2] * LEG_LEN / 2, c + R[:, 2] * LEG_LEN / 2, R[:, 2].copy()

    def turns(self, name):
        return float(self.data.qpos[self.turn[name]] / (2 * np.pi))

    def seated(self, name):
        return name in self.engaged and self.turns(name) >= TURNS - 0.04

    def held(self, name):
        lg = self.leg_geoms[name]
        for c in self.data.contact[:self.data.ncon]:
            if (c.geom1 in lg and c.geom2 in self.robot_geoms) or (c.geom2 in lg and c.geom1 in self.robot_geoms):
                return True
        return False

    def flipped(self):
        return abs(self.data.qpos[self.flip_q] - np.pi) < 1e-3

    # ---------------- 매 step ----------------

    def update(self):
        k = LEAD / (2 * np.pi)
        for n in LEGS:                                   # 나사: 이동 = k × 회전
            self.data.qpos[self.feed[n]] = k * self.data.qpos[self.turn[n]]
            self.data.qvel[self.feed_v[n]] = k * self.data.qvel[self.turn_v[n]]

        # 지그: 아래쪽 두 다리가 조여지고 로봇이 손을 뗀 뒤 FLIP_WAIT 지나면 상판을 180 deg 돌림
        if self.flip_target == 0.0:
            if self.seated(LEGS[0]) and self.seated(LEGS[1]) and not self.held(LEGS[0]) and not self.held(LEGS[1]):
                self.seated_since = self.data.time if self.seated_since is None else self.seated_since
                if self.data.time - self.seated_since > FLIP_WAIT:
                    self.flip_target = np.pi
            else:
                self.seated_since = None
        q = self.data.qpos[self.flip_q]
        step = np.clip(self.flip_target - q, -FLIP_SPEED * self.model.opt.timestep, FLIP_SPEED * self.model.opt.timestep)
        self.data.qpos[self.flip_q] = q + step
        self.data.qvel[self.flip_v] = step / self.model.opt.timestep

        for i, n in enumerate(LEGS):
            if n in self.engaged:
                continue
            _, tip, axis = self.leg_ends(n)
            p, a = self.socket(i)
            d = tip - p
            axial = float(d @ a)
            radial = float(np.linalg.norm(d - axial * a))
            tilt = np.degrees(np.arccos(np.clip(axis @ a, -1.0, 1.0)))
            if radial < ENGAGE_RADIAL and abs(axial) < ENGAGE_AXIAL and tilt < ENGAGE_TILT_DEG:
                # 지금의 다리 회전 위치 (축 둘레) 그대로 nut 에 고정: 물린 자세의 상대 회전 ⊗ (축 둘레 φ)
                Rn = self.data.xmat[self.nut[n]].reshape(3, 3)
                Rl = self.data.xmat[self.leg[n]].reshape(3, 3)
                R0 = np.zeros(9)
                self.mj.mju_quat2Mat(R0, self.rel0[n])
                M = R0.reshape(3, 3).T @ (Rn.T @ Rl)
                phi = np.arctan2(M[1, 0], M[0, 0])
                qz = np.array([np.cos(phi / 2), 0.0, 0.0, np.sin(phi / 2)])
                q4 = np.zeros(4)
                self.mj.mju_mulQuat(q4, self.rel0[n], qz)
                self.model.eq_data[self.eq[n], 6:10] = q4
                self.data.eq_active[self.eq[n]] = 1
                self.engaged.append(n)

    def snapshot(self):
        out = dict(legs={}, sockets={}, engaged=list(self.engaged), seated=[n for n in LEGS if self.seated(n)], turns={},
                   held=[n for n in LEGS if self.held(n)],
                   flip_deg=float(np.degrees(self.data.qpos[self.flip_q])), flipped=bool(self.flipped()))
        for i, n in enumerate(LEGS):
            near, tip, axis = self.leg_ends(n)
            p, a = self.socket(i)
            out["legs"][n] = dict(near=near.copy(), tip=tip.copy(), axis=axis)
            out["sockets"][n] = dict(engage=p, axis=a)
            out["turns"][n] = self.turns(n)
        return out


def check(sim):
    """조립 결과를 실제 자세로 판정. 다리 끝이 끝까지 들어갔고 (2 mm 이내), 축이 소켓 축과 맞고 (2 deg), TURNS 바퀴 돌았는지"""

    U = sim.utter
    out = dict(legs={})
    for i, n in enumerate(LEGS):
        _, tip, axis = U.leg_ends(n)
        p, a = U.socket(i)
        d = tip - (p + a * TURNS * LEAD)
        depth = float(d @ a)
        radial = float(np.linalg.norm(d - depth * a) * 1e3)
        tilt = float(np.degrees(np.arccos(np.clip(axis @ a, -1.0, 1.0))))
        ok = bool(abs(depth) < 0.002 and radial < 2.0 and tilt < 2.0 and U.turns(n) >= TURNS - 0.06)
        out["legs"][n] = dict(depth_mm=depth * 1e3, xy_mm=radial, tilt_deg=tilt, turns=U.turns(n), ok=ok)
    out["ok"] = bool(all(v["ok"] for v in out["legs"].values()))
    return out
