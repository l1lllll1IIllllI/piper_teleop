"""
MuJoCo 동역학 시뮬레이션: 공식 PiPER 모델 두 대 + 잡을 수 있는 물체

    bash scripts/fetch_piper_mujoco_model.sh       # 모델을 한 번 받아 둠 (약 34 MB)
    python teleop.py --demo                        # 카메라 없이 가짜 손 궤적
    python teleop.py --sim                         # 카메라로 내 손을 추적

sim_view.py (막대 모델, 명령 관절각을 그대로 그림) 와 다른 점
    - 모델: MuJoCo Menagerie 의 agilex_piper (AgileX 공개 URDF 에서 만든 MJCF, 실제 외형 mesh, Gripper 손가락 포함)
    - 동역학: 관절마다 위치 제어기 (모델에 들어 있는 kp, kv) 가 명령을 따라가도록 mj_step 으로 적분한다.
      관절이 명령보다 늦게 따라오고, 물체와 닿으면 밀리고, Gripper 로 물체를 잡으면 마찰로 들린다.
    - 물체: 작업대 위의 상자 몇 개 (자유롭게 움직이는 강체)

실제 로봇과 같지 않은 점 (중요)
    - 제어기 이득 (kp, kv), 마찰, 관성은 Menagerie 모델의 값이다. 실제 PiPER 에서 잰 값이 아니므로
      여기서 본 추종 지연과 오차를 실제 로봇의 값으로 쓸 수 없다.
    - Menagerie 모델은 구형 URDF (firmware S-V1.6-3 미만) 기준이라 joint2, joint3 의 영점이 신형과 2 deg 다르다.
      우리 코드 (신형 DH, SDK FK 와 일치) 와 맞추기 위해 명령에 +2 / −2 deg 를 더해 넣는다 (JOINT_OFFSET).
      보정 뒤 flange 위치 차이는 1.5 mm 이내 (모델의 link6 에 1.4 mm 옆 방향 offset 이 있음).
    - Gripper 가 잡는 힘은 임의로 정한 값이다 (GRIPPER_KP). 모델 기본값으로는 손목을 돌릴 때 물체가 미끄러져 올렸다.
      실제 Gripper 의 힘은 재지 않았다.
    - 접촉 모델 (마찰 계수, 손가락 접촉면) 은 근사다. "시뮬레이션에서 잡혔다" 가 실물에서도 잡힌다는 뜻은 아니다.
"""

import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL_XML = os.path.join(HERE, "third_party", "mujoco_menagerie", "agilex_piper", "piper.xml")

JOINT_OFFSET = np.deg2rad([0.0, 2.0, -2.0, 0.0, 0.0, 0.0])    # 우리 관절각 (신형 DH) → 모델 관절각 (구형 URDF)
GRIPPER_KP = 400.0                                            # Gripper 위치 제어 이득 (N/m). 30 mm 물체를 잡으면 약 8 N (힘 한계 10 N). 실측값 아님
GRIPPER_KP_UTTER, GRIPPER_FORCE_UTTER = 2000.0, 25.0             # UTTER 장면의 Gripper 이득과 힘 한계 (N). 실측값 아님
GRIPPER_KV_PER_KP = 0.1                                       # Gripper 감쇠 = 이 값 × 이득 (N·s/m)
GRIPPER_KV_UTTER = 60.0                                       # UTTER 장면의 Gripper 감쇠. 200 으로 하면 다시 잡을 때 다리가 밀려났음
FINGER_MIN = 0.001                                            # 닫힘 명령의 최소값 (m): 접촉면끼리 맞닿기 직전에서 멈춤
FINGER_OPEN = 0.035                                           # 손가락 하나의 최대 이동 (m). 두 손가락 사이 70 mm

# 작업대 위 물체: (이름, 크기 반치수 m, 왼팔 base 기준 위치 m, 색)
OBJECTS = [
    ("cube_red", (0.015, 0.015, 0.03), (0.35, 0.10, 0.03), (0.85, 0.2, 0.2, 1)),
    ("cube_blue", (0.015, 0.015, 0.03), (0.35, -0.60, 0.03), (0.2, 0.35, 0.9, 1)),
    ("bar_wood", (0.015, 0.09, 0.03), (0.40, -0.25, 0.03), (0.8, 0.65, 0.4, 1)),
]


def available():
    return os.path.exists(MODEL_XML)


def build_spec(sides, base_T, scene="blocks"):
    """두 팔 + 작업대 + 물체가 있는 장면 (mujoco.MjSpec). 팔의 이름은 '<side>_' 접두어. scene: blocks | table (가구 조립)"""

    import mujoco

    spec = mujoco.MjSpec()
    spec.option.timestep = 0.002
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10
    spec.visual.global_.offwidth, spec.visual.global_.offheight = 1920, 1080      # 화면 밖 렌더링의 최대 크기 (부품 읽기용 카메라가 이 크기로 찍음)

    ys = [base_T[s][1, 3] for s in sides]
    cx, cy = 0.3, float(np.mean(ys))
    wb = spec.worldbody
    wb.add_light(pos=[cx, cy, 2.0], dir=[0, 0, -1])
    wb.add_light(pos=[cx + 1.5, cy, 1.5], dir=[-0.7, 0, -0.7])
    wb.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.6, 0.8, 0.02], pos=[cx, cy, -0.02],
                rgba=[0.78, 0.78, 0.74, 1], friction=[1.0, 0.005, 0.0001])
    wb.add_camera(name="front", pos=[cx + 1.25, cy, 0.75], xyaxes=[0, 1, 0, -0.45, 0, 0.9])

    if scene == "table":
        import sim_furniture
        sim_furniture.add_to_spec(spec)
    elif scene == "utter":
        import sim_utter
        sim_utter.add_to_spec(spec)
        # MuJoCo 의 마찰은 부드러운 구속이라 계속 걸리는 힘에 조금씩 미끄러진다 (creep). 380 mm 다리를 끝에서 잡으면
        # 다리가 Gripper 안에서 닫는 축 둘레로 서서히 돌아가 9 초 만에 39 deg 틀어졌다 → 미끄럼 보정 반복을 켠다
        spec.option.noslip_iterations = 10
    else:
        for name, half, pos, rgba in OBJECTS:
            b = wb.add_body(name=name, pos=pos)
            b.add_freejoint(name=name)
            b.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=half, rgba=rgba, mass=0.05,
                       friction=[1.5, 0.01, 0.0005], condim=4)

    for side in sides:
        T = base_T[side]
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, np.ascontiguousarray(T[:3, :3]).reshape(9))
        frame = wb.add_frame(pos=T[:3, 3], quat=quat)
        child = mujoco.MjSpec.from_file(MODEL_XML)
        for key in list(child.keys):                      # 한 팔짜리 keyframe 은 합친 모델에서 크기가 맞지 않음
            spec.delete(key) if False else child.delete(key)
        for act in child.actuators:                       # Gripper 제어기: 모델 기본값 (kp 40) 은 잡는 힘이 1 N 이하라
            if act.name == "gripper":                     # 손목을 돌리면 물체가 미끄러짐 → GRIPPER_KP 로 올림
                kp = GRIPPER_KP_UTTER if scene == "utter" else GRIPPER_KP
                act.gainprm[0] = kp
                act.biasprm[1] = -kp
                # 감쇠도 같이 올린다. 이득만 올렸더니 빈손으로 닫을 때 손가락이 빠르게 닫히며 서로를 지나쳐 엇갈린 채 끼었고,
                # 벌리라는 명령에도 열리지 않았다 (실제 카메라로 --sim 을 돌려 보고 발견)
                act.biasprm[2] = -(GRIPPER_KV_UTTER if scene == "utter" else GRIPPER_KV_PER_KP * kp)
                if scene == "utter":                      # 380 mm 다리를 끝에서 잡아 수평으로 들려면 더 큰 힘이 필요
                    act.forcerange = [-GRIPPER_FORCE_UTTER, GRIPPER_FORCE_UTTER]
        spec.attach(child, prefix=f"{side}_", frame=frame)

    return spec


class PiperSim:
    """
    한 프로세스 안에서 쓰는 시뮬레이션 (창 없음). 테스트와 화면 프로세스가 같이 쓴다.
    관절각은 모두 우리 코드의 정의 (신형 DH) 로 주고받는다.
    """

    def __init__(self, sides, base_T, q_init=None, scene="blocks"):

        import mujoco

        self.mj = mujoco
        self.sides = list(sides)
        self.scene = scene
        self.model = build_spec(self.sides, base_T, scene).compile()
        self.data = mujoco.MjData(self.model)
        self.assembly = None
        self.utter = None
        if scene == "table":
            import sim_furniture
            self.assembly = sim_furniture.Assembly(self.model, self.data)
        elif scene == "utter":
            import sim_utter
            self.utter = sim_utter.Utter(self.model, self.data)
        m = self.model
        self.qadr = {s: [m.joint(f"{s}_joint{i}").qposadr[0] for i in range(1, 7)] for s in self.sides}
        self.vadr = {s: [m.joint(f"{s}_joint{i}").dofadr[0] for i in range(1, 7)] for s in self.sides}
        self.fadr = {s: [m.joint(f"{s}_joint7").qposadr[0], m.joint(f"{s}_joint8").qposadr[0]] for s in self.sides}
        self.uadr = {s: [m.actuator(f"{s}_joint{i}").id for i in range(1, 7)] for s in self.sides}
        self.gadr = {s: m.actuator(f"{s}_gripper").id for s in self.sides}
        self.flange = {s: m.body(f"{s}_link6").id for s in self.sides}

        for s in self.sides:
            q = np.zeros(6) if q_init is None else np.asarray(q_init[s], dtype=float)
            self.data.qpos[self.qadr[s]] = q + JOINT_OFFSET
            self.command(s, q, 1.0)
            self.data.qpos[self.fadr[s]] = [FINGER_OPEN, -FINGER_OPEN]
        mujoco.mj_forward(m, self.data)

    # ---------------- 명령 / 상태 ----------------

    def command(self, side, q, grip_ratio=None):
        """관절 위치 명령 (rad, 6) 과 Gripper 열림 비율 (0 닫힘 ~ 1 열림)"""

        self.data.ctrl[self.uadr[side]] = np.asarray(q, dtype=float) + JOINT_OFFSET
        if grip_ratio is not None:
            self.data.ctrl[self.gadr[side]] = max(FINGER_MIN, FINGER_OPEN * float(np.clip(grip_ratio, 0.0, 1.0)))

    def step(self, seconds):
        """seconds 만큼 시뮬레이션 시간을 진행"""

        for _ in range(max(1, int(round(seconds / self.model.opt.timestep)))):
            self.step_once()

    def step_once(self):
        self.mj.mj_step(self.model, self.data)
        if self.assembly is not None:
            self.assembly.update()
        if self.utter is not None:
            self.utter.update()

    def snapshot(self, tcp_offset=0.13):
        """조작자 (또는 시연 스크립트) 가 화면에서 보는 것에 해당하는 상태"""

        out = dict(t=float(self.data.time), joints={s: self.joints(s).copy() for s in self.sides},
                   tcp={s: self.tcp(s, tcp_offset) for s in self.sides},
                   tool_R={s: self.flange_pose(s)[1] for s in self.sides},
                   gap={s: self.finger_gap(s) for s in self.sides}, connected=[], legs={}, sockets={})
        if self.assembly is not None:
            import sim_furniture
            out["connected"] = list(self.assembly.connected)
            for i, n in enumerate(sim_furniture.LEGS):
                pb, R = self.assembly.leg_bottom(n)
                out["legs"][n] = dict(bottom=pb.copy(), center=self.data.body(n).xpos.copy(), axis=R[:, 2].copy())
                out["sockets"][n] = self.assembly.socket(i)[0].copy()
            out["assembly"] = sim_furniture.check(self)
        if self.utter is not None:
            import sim_utter
            out.update(self.utter.snapshot())
            out["utter"] = sim_utter.check(self)
        return out

    def joints(self, side):
        """시뮬레이션 팔의 실제 관절각 (rad, 우리 정의)"""

        return self.data.qpos[self.qadr[side]] - JOINT_OFFSET

    def finger_gap(self, side):
        """두 손가락 사이 거리 (m)"""

        a, b = self.data.qpos[self.fadr[side]]
        return float(a - b)

    def flange_pose(self, side):
        """flange (link6) 의 위치와 회전행렬 (공통 좌표계)"""

        i = self.flange[side]
        return self.data.xpos[i].copy(), self.data.xmat[i].reshape(3, 3).copy()

    def tcp(self, side, tcp_offset):
        p, R = self.flange_pose(side)
        return p + R[:, 2] * tcp_offset

    def object_pos(self, name):
        return self.data.body(name).xpos.copy()

    def set_object(self, name, pos):
        """물체를 지정한 위치에 가만히 놓는다 (시연/테스트용)"""

        j = self.model.joint(name)
        self.data.qpos[j.qposadr[0]:j.qposadr[0] + 7] = [*pos, 1, 0, 0, 0]
        self.data.qvel[j.dofadr[0]:j.dofadr[0] + 6] = 0
        self.mj.mj_forward(self.model, self.data)

    def render(self, width=1280, height=720, camera=None):
        camera = camera or ("operator" if self.scene == "utter" else "front")
        r = self.mj.Renderer(self.model, height, width)
        self.mj.mj_forward(self.model, self.data)
        r.update_scene(self.data, camera=camera)
        img = r.render()
        r.close()
        return img


# ============================================================
# 화면 프로세스 (teleop.py 가 사용)
# ============================================================

class SimProcess:
    """
    시뮬레이션과 MuJoCo 창을 별도 프로세스에서 실시간으로 돌린다. teleop 은 명령만 보내고 가끔 상태를 받는다.
    (영상 창과 같은 프로세스에서 MuJoCo 창을 열면 종료할 때 프로그램이 죽는 것을 확인해 프로세스를 나눔)
    """

    def __init__(self, arms, base_T, q_init, scene="blocks"):
        """arms: [(side, 기구학 모듈, tcp_offset)]"""

        self.scene = scene

        self.sides = [a[0] for a in arms]
        self.base_T = {s: np.array(base_T[s]) for s in self.sides}
        self.q_init = {s: np.array(q_init[s]) for s in self.sides}
        self.cmd = {s: (self.q_init[s].copy(), 1.0) for s in self.sides}
        self.state = {}                     # 화면 프로세스가 보낸 최근 상태: {side: 관절각}
        self.viewer = None

    def open(self):

        import multiprocessing as mp

        ctx = mp.get_context("spawn")
        self._conn, child = ctx.Pipe()
        self.viewer = ctx.Process(target=_sim_process, args=(self.sides, self.base_T, self.q_init, child, self.scene), daemon=True)
        self.viewer.start()
        child.close()

    def set(self, side, q, grip_ratio=None):
        g = self.cmd[side][1] if grip_ratio is None else float(grip_ratio)
        self.cmd[side] = (np.array(q, dtype=float), g)

    def sync(self):
        """최근 명령을 보내고, 와 있는 상태를 읽는다. 창이 닫혔으면 False"""

        if self.viewer is None:
            return True
        if not self.viewer.is_alive():
            return False
        try:
            self._conn.send(self.cmd)
            while self._conn.poll():
                self.state = self._conn.recv()
        except (BrokenPipeError, EOFError, OSError):
            return False
        return True

    def tracking_error_deg(self, side):
        """명령 관절각과 시뮬레이션 관절각의 최대 차이 (deg). 아직 상태를 못 받았으면 None"""

        if side not in self.state.get("joints", {}):
            return None
        return float(np.max(np.abs(np.rad2deg(self.cmd[side][0] - self.state["joints"][side]))))

    def snapshot(self):
        """화면 프로세스가 보낸 가장 최근 상태 (아직 없으면 None)"""

        return self.state or None

    def close(self):
        if self.viewer is not None:
            try:
                self._conn.send(None)
                self._conn.close()
            except (BrokenPipeError, OSError):
                pass
            self.viewer.join(timeout=2.0)
            if self.viewer.is_alive():
                self.viewer.terminate()
            self.viewer = None


def _sim_process(sides, base_T, q_init, conn, scene="blocks"):

    import time

    import mujoco
    import mujoco.viewer

    sim = PiperSim(sides, base_T, q_init, scene)
    dt = sim.model.opt.timestep
    cy = float(np.mean([base_T[s][1, 3] for s in sides]))

    show = os.environ.get("TELEOP_SIM_HEADLESS") != "1"       # 1 이면 창 없이 같은 실시간 루프만 (점검용)
    v = None
    if show:
        v = mujoco.viewer.launch_passive(sim.model, sim.data, show_left_ui=False, show_right_ui=False)
        v.cam.lookat[:] = [0.3, cy, 0.2]
        v.cam.distance, v.cam.azimuth, v.cam.elevation = 1.6, 180.0, -25.0
    try:
        t_wall = time.perf_counter()
        t_view = 0.0
        while v is None or v.is_running():
            try:
                cmd = "none"
                while conn.poll():
                    cmd = conn.recv()
            except (EOFError, OSError):
                break
            if cmd is None:
                break
            if cmd != "none":
                for s, (q, g) in cmd.items():
                    sim.command(s, q, g)

            # 실제 시간에 맞춰 진행 (밀리면 최대 50 ms 만 따라잡음)
            now = time.perf_counter()
            lag = min(now - t_wall, 0.05)
            n = int(lag / dt)
            for _ in range(n):
                sim.step_once()
            t_wall = now - (lag - n * dt)

            if now - t_view > 1.0 / 60.0:
                t_view = now
                if v is not None:
                    v.sync()
                try:
                    conn.send(sim.snapshot())
                except (BrokenPipeError, OSError):
                    break
            time.sleep(0.001)
    finally:
        if v is not None:
            v.close()

class InlineSim:
    """창 없이 같은 프로세스에서 도는 시뮬레이션 (테스트용). sync() 한 번에 frame_dt 만큼 진행"""

    def __init__(self, arms, base_T, q_init, frame_dt=1.0 / 30.0, scene="blocks"):
        self.sim = PiperSim([a[0] for a in arms], base_T, q_init, scene)
        self.frame_dt = frame_dt
        self.cmd = {}

        self.viewer = None

    def open(self):
        """같은 프로세스에서 MuJoCo 창을 연다. OpenCV 창과 함께 쓰면 종료할 때 죽으므로 영상 창이 없는 시연 모드에서만 쓴다"""

        import mujoco.viewer

        m = self.sim
        self.viewer = mujoco.viewer.launch_passive(m.model, m.data, show_left_ui=False, show_right_ui=False)
        cy = float(np.mean([m.model.body(f"{s}_base_link").pos[1] for s in m.sides])) if False else -0.25
        self.viewer.cam.lookat[:] = [0.3, cy, 0.2]
        self.viewer.cam.distance, self.viewer.cam.azimuth, self.viewer.cam.elevation = 1.6, 180.0, -25.0
        if m.scene == "utter":                     # 상판이 맞은편에 서 있으므로 로봇 뒤쪽에서 봄
            self.viewer.cam.lookat[:] = [0.45, cy, 0.3]
            self.viewer.cam.distance, self.viewer.cam.azimuth, self.viewer.cam.elevation = 1.7, 20.0, -25.0

    def set(self, side, q, grip_ratio=None):
        self.cmd[side] = np.array(q, dtype=float)
        self.sim.command(side, q, grip_ratio)

    def sync(self):
        self.sim.step(self.frame_dt)
        if self.viewer is not None:
            if not self.viewer.is_running():
                return False
            self.viewer.sync()
        return True

    def tracking_error_deg(self, side):
        if side not in self.cmd:
            return None
        return float(np.max(np.abs(np.rad2deg(self.cmd[side] - self.sim.joints(side)))))

    def snapshot(self):
        return self.sim.snapshot()

    def close(self):
        if self.viewer is not None:
            self.viewer.close()
            self.viewer = None
