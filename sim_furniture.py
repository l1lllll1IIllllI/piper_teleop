"""
가구 조립 장면: 소형 탁자 (상판 1 + 다리 4)

IKEA 의 실제 CAD 가 아니다. LACK 같은 "상판에 다리 4 개를 끼우는" 구조를 PiPER 의 도달 거리 (약 0.6 m) 와
가반 하중 (1.5 kg) 에 맞게 줄여 기본 도형으로 만든 것이다. 조립은 가구를 뒤집어 놓고 하는 방식 그대로
상판을 바닥에 두고 다리를 위에서 끼운다.

    상판   200 x 200 x 18 mm, 0.4 kg. 네 귀퉁이에 소켓 (안쪽 26 mm 사각, 깊이 18 mm)
    다리   지름 22 mm, 길이 120 mm 원기둥, 30 g. 소켓과의 틈은 한쪽 2 mm

체결 규칙 (나사 대신)
    다리 아래 끝이 소켓 중심에서 수평 3 mm 이내, 상판 윗면에서 4 mm 이내, 기울기 12 deg 이내로 들어오면
    그리고 Gripper 가 그 다리에서 손을 뗀 뒤에, 그 다리를 소켓 중심에 바로 세워 고정한다 (MuJoCo weld).
    (잡고 있는 동안 고정하면 기울게 잡힌 다리를 세우려는 힘과 Gripper 가 맞서 상판이 튕겨 나가는 것을 확인했다.) 실제 나사 체결이나 dowel 의 끼워맞춤 힘은 계산하지 않는다.
    소켓 벽과 다리의 접촉은 계산하므로, 어긋난 채로 내리면 벽에 걸려 들어가지 않는다.
"""

import numpy as np

TOP_HALF = (0.10, 0.10, 0.009)
TOP_POS = (0.36, -0.25, 0.009)              # 왼팔 base 기준 (base 간격 0.5 m 일 때 두 팔의 가운데)
SOCKET_XY = [(-0.07, 0.07), (0.07, 0.07), (-0.07, -0.07), (0.07, -0.07)]   # 상판 중심 기준. 앞의 둘은 왼팔 쪽
SOCKET_IN = 0.013                           # 소켓 안쪽 반폭
WALL_T, WALL_H = 0.002, 0.009               # 벽 반두께, 반높이
LEG_R, LEG_HALF = 0.011, 0.06
LEG_START = [(0.30, 0.15), (0.42, 0.15), (0.30, -0.65), (0.42, -0.65)]      # 다리가 서 있는 곳 (왼팔 base 기준)
LEG_SIDE = ["left", "left", "right", "right"]                               # 그 다리를 끼울 팔

SNAP_XY, SNAP_Z, SNAP_TILT_DEG = 0.003, 0.004, 12.0     # 기울기 한계: Gripper 로 잡으면 다리가 7~8 deg 기운 채 들림 (시뮬레이션에서 확인)

LEGS = [f"leg{i + 1}" for i in range(4)]


def socket_world(i):
    """소켓 i 의 바닥 중심 (상판이 처음 위치에 있을 때, 왼팔 base 기준)"""

    return np.array([TOP_POS[0] + SOCKET_XY[i][0], TOP_POS[1] + SOCKET_XY[i][1], 2 * TOP_HALF[2]])


def add_to_spec(spec):
    """상판, 다리, 체결용 weld (처음엔 꺼 둠) 를 장면에 추가"""

    import mujoco

    G = mujoco.mjtGeom
    wb = spec.worldbody
    wood, dark = [0.86, 0.72, 0.5, 1], [0.55, 0.42, 0.28, 1]

    top = wb.add_body(name="top", pos=TOP_POS)
    top.add_freejoint(name="top")
    top.add_geom(type=G.mjGEOM_BOX, size=TOP_HALF, rgba=wood, mass=0.4, friction=[1.0, 0.005, 0.0001])
    zc = TOP_HALF[2] + WALL_H
    for sx, sy in SOCKET_XY:
        o = SOCKET_IN + WALL_T
        for dx, dy, hx, hy in ((o, 0, WALL_T, o + WALL_T), (-o, 0, WALL_T, o + WALL_T),
                               (0, o, SOCKET_IN, WALL_T), (0, -o, SOCKET_IN, WALL_T)):
            top.add_geom(type=G.mjGEOM_BOX, size=[hx, hy, WALL_H], pos=[sx + dx, sy + dy, zc], rgba=dark, mass=0.002)

    # 다리의 기준 자세 (qpos0) 를 "소켓에 끼워진 자세" 로 둔다 → weld 가 유지할 상대 자세를 MuJoCo 가 여기서 계산한다.
    # 실제 시작 위치 (LEG_START) 로는 Assembly.reset() 이 옮긴다.
    for name, (sx, sy) in zip(LEGS, SOCKET_XY):
        b = wb.add_body(name=name, pos=[TOP_POS[0] + sx, TOP_POS[1] + sy, 2 * TOP_HALF[2] + LEG_HALF])
        b.add_freejoint(name=name)
        b.add_geom(type=G.mjGEOM_CYLINDER, size=[LEG_R, LEG_HALF, 0], rgba=wood, mass=0.03,
                   friction=[1.5, 0.01, 0.0005], condim=4)
        e = spec.add_equality(name=f"fix_{name}", type=mujoco.mjtEq.mjEQ_WELD, objtype=mujoco.mjtObj.mjOBJ_BODY,
                              name1="top", name2=name)
        e.data[:] = 0.0                      # 상대 자세를 비워 두면 기준 자세 (qpos0) 에서 계산됨
        e.data[10] = 1.0
        e.active = False


class Assembly:
    """체결 상태 관리. PiperSim 이 매 step 뒤에 update() 를 부른다"""

    def __init__(self, model, data):

        import mujoco

        self.mj = mujoco
        self.model, self.data = model, data
        self.top = model.body("top").id
        self.leg = {n: model.body(n).id for n in LEGS}
        self.eq = {n: model.equality(f"fix_{n}").id for n in LEGS}
        self.connected = []
        self.leg_geoms = {n: {g for g in range(model.ngeom) if model.geom_bodyid[g] == self.leg[n]} for n in LEGS}
        robot_bodies = {b for b in range(model.nbody) if model.body(b).name.startswith(("left_", "right_"))}
        self.robot_geoms = {g for g in range(model.ngeom) if model.geom_bodyid[g] in robot_bodies}
        self.reset()

    def held(self, name):
        """로봇 (Gripper 포함) 의 어느 부분이든 이 다리에 닿아 있으면 True"""

        lg = self.leg_geoms[name]
        for c in self.data.contact[:self.data.ncon]:
            if (c.geom1 in lg and c.geom2 in self.robot_geoms) or (c.geom2 in lg and c.geom1 in self.robot_geoms):
                return True
        return False

    def reset(self):
        """다리를 시작 위치에 세우고 체결을 모두 푼다"""

        for n, (x, y) in zip(LEGS, LEG_START):
            j = self.model.joint(n)
            self.data.qpos[j.qposadr[0]:j.qposadr[0] + 7] = [x, y, LEG_HALF, 1, 0, 0, 0]
            self.data.qvel[j.dofadr[0]:j.dofadr[0] + 6] = 0
            self.data.eq_active[self.eq[n]] = 0
        self.connected = []
        self.mj.mj_forward(self.model, self.data)

    def leg_bottom(self, name):
        i = self.leg[name]
        R = self.data.xmat[i].reshape(3, 3)
        return self.data.xpos[i] - R[:, 2] * LEG_HALF, R

    def socket(self, idx):
        """소켓 idx 의 바닥 중심과 상판 회전 (지금 상판 위치 기준)"""

        R = self.data.xmat[self.top].reshape(3, 3)
        p = self.data.xpos[self.top] + R @ np.array([SOCKET_XY[idx][0], SOCKET_XY[idx][1], TOP_HALF[2]])
        return p, R

    def update(self):
        for idx, n in enumerate(LEGS):
            if n in self.connected:
                continue
            pb, Rl = self.leg_bottom(n)
            ps, Rt = self.socket(idx)
            d = Rt.T @ (pb - ps)                           # 상판 좌표계에서 본 어긋남
            tilt = np.degrees(np.arccos(np.clip(Rl[:, 2] @ Rt[:, 2], -1.0, 1.0)))
            if np.hypot(d[0], d[1]) < SNAP_XY and abs(d[2]) < SNAP_Z and tilt < SNAP_TILT_DEG and not self.held(n):
                self.data.eq_active[self.eq[n]] = 1
                self.connected.append(n)


def check(snapshot_fn_or_sim):
    """
    조립 결과를 자세로 판정 (체결 표시가 아니라 실제 위치로). PiperSim 을 받는다.
    return: dict(top_shift_mm, top_tilt_deg, legs={이름: dict(xy_mm, z_mm, tilt_deg, ok)}, ok)
    """

    sim = snapshot_fn_or_sim
    A = sim.assembly
    Rt = sim.data.xmat[A.top].reshape(3, 3)
    out = dict(top_shift_mm=float(np.linalg.norm(sim.data.xpos[A.top][:2] - np.array(TOP_POS[:2])) * 1e3),
               top_tilt_deg=float(np.degrees(np.arccos(np.clip(Rt[2, 2], -1.0, 1.0)))), legs={})
    for i, n in enumerate(LEGS):
        pb, Rl = A.leg_bottom(n)
        ps, _ = A.socket(i)
        d = Rt.T @ (pb - ps)
        tilt = float(np.degrees(np.arccos(np.clip(Rl[:, 2] @ Rt[:, 2], -1.0, 1.0))))
        ok = bool(np.hypot(d[0], d[1]) < 0.002 and abs(d[2]) < 0.002 and tilt < 2.0)
        out["legs"][n] = dict(xy_mm=float(np.hypot(d[0], d[1]) * 1e3), z_mm=float(d[2] * 1e3), tilt_deg=tilt, ok=ok)
    out["ok"] = bool(all(v["ok"] for v in out["legs"].values()) and out["top_tilt_deg"] < 2.0)
    return out
