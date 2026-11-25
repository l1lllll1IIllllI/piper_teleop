"""
MuJoCo 양팔 화면 (실제 로봇 없이 교시 결과를 눈으로 확인)

    python teleop.py --sim                     # 카메라 + MuJoCo 창. 로봇에는 연결하지 않음
    python teleop.py --sim --base-sep 0.6

무엇을 보여 주는가
    teleop.py 가 로봇에 보내려던 관절 명령 (100 Hz 스레드의 q_cmd) 을 MuJoCo 모델의 관절각에 그대로 넣어 그린다.
    즉 "명령대로 정확히 움직이는 이상적인 로봇" 이다. 모터 동역학, 추종 오차, 중력, 접촉은 계산하지 않는다
    (mj_forward 로 기구학만 갱신). 실제 로봇의 지연이나 오차를 알려 주지는 않는다.

모델
    관절 좌표계는 piper_kin 의 Modified DH 에서 그대로 만든다 → 화면의 TCP 위치가 코드의 FK 와 같다 (테스트로 확인).
    link 모양은 충돌 검사 (collision.py) 와 같은 capsule 이다. 실제 외형 mesh 가 아니므로 생김새는 단순하지만,
    화면에서 두 capsule 이 닿으면 충돌 검사가 막는 바로 그 상황이다.
    초록 점 = TCP, 회색 판 = 작업대 (각 base 바닥면 z = 0).
"""

import numpy as np

import collision


def _quat(R):
    """회전행렬 → MuJoCo quaternion (w, x, y, z)"""

    import mujoco

    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R, dtype=float).reshape(9))
    return q


def _f(v):
    return " ".join(f"{x:.6f}" for x in np.ravel(v))


def arm_xml(name, K, tcp_offset, T_base, rgba):
    """팔 하나의 MJCF body 묶음 (문자열). 관절 이름 = <name>_j1 ~ j6, 손가락 = <name>_f1 / f2, TCP site = <name>_tcp"""

    T0 = [K._link_transform(K.DH_ALPHA[i], K.DH_A[i], K.DH_THETA[i], K.DH_D[i]) for i in range(6)]
    r_link, r_tool = collision.LINK_RADIUS, collision.TOOL_RADIUS
    col = _f(rgba)

    out = [f'<body name="{name}_base" pos="{_f(T_base[:3, 3])}" quat="{_f(_quat(T_base[:3, :3]))}">',
           f'<geom type="cylinder" fromto="0 0 0 0 0 0.05" size="0.06" rgba="0.25 0.25 0.25 1"/>']

    # base 원점 → J1 원점 (기둥)
    p1 = T0[0][:3, 3]
    if np.linalg.norm(p1) > 1e-6:
        out.append(f'<geom type="capsule" fromto="0 0 0 {_f(p1)}" size="{r_link}" rgba="{col}"/>')

    for i in range(6):
        lo, hi = K.JOINT_MIN[i], K.JOINT_MAX[i]
        out.append(f'<body name="{name}_l{i + 1}" pos="{_f(T0[i][:3, 3])}" quat="{_f(_quat(T0[i][:3, :3]))}">')
        out.append(f'<joint name="{name}_j{i + 1}" type="hinge" axis="0 0 1" range="{lo:.5f} {hi:.5f}"/>')
        if i < 5:
            p = T0[i + 1][:3, 3]                      # 다음 관절 원점 (이 body 좌표계)
            if np.linalg.norm(p) > 1e-6:
                out.append(f'<geom type="capsule" fromto="0 0 0 {_f(p)}" size="{r_link}" rgba="{col}"/>')
            else:
                out.append(f'<geom type="sphere" size="{r_link}" rgba="{col}"/>')

    # flange → Gripper 끝 (충돌 모델과 같은 capsule, 반투명) + 손가락 두 개 + TCP 점
    end = tcp_offset + collision.TOOL_EXTRA
    out.append(f'<geom type="capsule" fromto="0 0 0 0 0 {end:.4f}" size="{r_tool}" rgba="{_f(list(rgba[:3]) + [0.18])}"/>')
    out.append(f'<geom type="box" pos="0 0 {tcp_offset * 0.35:.4f}" size="0.03 0.045 {tcp_offset * 0.35:.4f}" rgba="0.2 0.2 0.2 1"/>')
    for k, sgn in ((1, 1.0), (2, -1.0)):
        out.append(f'<body name="{name}_finger{k}" pos="0 0 {tcp_offset * 0.7:.4f}">')
        out.append(f'<joint name="{name}_f{k}" type="slide" axis="0 {sgn:.0f} 0" range="0 0.05"/>')
        out.append(f'<geom type="box" pos="0 {sgn * 0.006:.4f} {tcp_offset * 0.15 + 0.005:.4f}" '
                   f'size="0.012 0.006 {tcp_offset * 0.15 + 0.005:.4f}" rgba="0.9 0.9 0.9 1"/>')
        out.append('</body>')
    out.append(f'<site name="{name}_tcp" pos="0 0 {tcp_offset:.4f}" size="0.008" rgba="0 1 0 1"/>')

    out.extend(['</body>'] * 6)
    out.append('</body>')
    return "\n".join(out)


def build_xml(arms):
    """arms: [(이름, 기구학 모듈, tcp_offset, base 4x4, rgba)] → MJCF 문자열"""

    bodies = "\n".join(arm_xml(*a) for a in arms)
    cx = float(np.mean([a[3][0, 3] for a in arms])) + 0.3
    cy = float(np.mean([a[3][1, 3] for a in arms]))
    return f"""<mujoco model="dual_arm_view">
  <option gravity="0 0 0"/>
  <visual><headlight ambient="0.45 0.45 0.45" diffuse="0.6 0.6 0.6"/><global offwidth="1280" offheight="720"/></visual>
  <default><geom contype="0" conaffinity="0"/></default>
  <worldbody>
    <light pos="{cx:.2f} {cy:.2f} 2.0" dir="0 0 -1"/>
    <geom type="box" pos="{cx:.2f} {cy:.2f} -0.01" size="0.7 0.9 0.01" rgba="0.75 0.75 0.72 1"/>
    <camera name="front" pos="{cx + 1.5:.2f} {cy:.2f} 0.9" xyaxes="0 1 0 -0.45 0 0.9"/>
{bodies}
  </worldbody>
</mujoco>"""


class SimView:

    COLORS = {"left": (0.2, 0.45, 0.9, 1.0), "right": (0.9, 0.3, 0.25, 1.0)}

    def __init__(self, arms, base_T):
        """arms: [(side, 기구학 모듈, tcp_offset)], base_T: {side: 4x4}"""

        import mujoco

        self.mj = mujoco
        self.sides = [a[0] for a in arms]
        self.xml = build_xml([(side, K, tcp, base_T[side], self.COLORS.get(side, (0.6, 0.6, 0.6, 1.0)))
                              for side, K, tcp in arms])
        self.model = mujoco.MjModel.from_xml_string(self.xml)
        self.data = mujoco.MjData(self.model)
        self.qadr = {s: [self.model.joint(f"{s}_j{i + 1}").qposadr[0] for i in range(6)] for s in self.sides}
        self.fadr = {s: [self.model.joint(f"{s}_f{k}").qposadr[0] for k in (1, 2)] for s in self.sides}
        self.viewer = None
        mujoco.mj_forward(self.model, self.data)

    def set(self, side, q, grip_ratio=None):
        """관절각 (rad, 6) 과 Gripper 열림 비율 (0 닫힘 ~ 1 열림) 을 모델에 넣는다"""

        self.data.qpos[self.qadr[side]] = q
        if grip_ratio is not None:
            self.data.qpos[self.fadr[side]] = 0.05 * float(np.clip(grip_ratio, 0.0, 1.0))

    def forward(self):
        self.mj.mj_forward(self.model, self.data)

    def tcp(self, side):
        """모델의 TCP 위치 (공통 좌표계, m)"""

        return self.data.site(f"{side}_tcp").xpos.copy()

    def open(self):
        """
        창을 연다. MuJoCo 창은 별도 프로세스에서 돌린다: 영상 창 (OpenCV) 과 같은 프로세스에서 열면
        두 창의 그래픽 라이브러리가 충돌해 종료할 때 프로그램이 죽는 것을 확인했기 때문이다.
        """

        import multiprocessing as mp

        ctx = mp.get_context("spawn")
        self._conn, child = ctx.Pipe()
        lookat = [0.3, float(np.mean([self.model.body(f"{s}_base").pos[1] for s in self.sides])), 0.25]
        self.viewer = ctx.Process(target=_viewer_process, args=(self.xml, child, lookat), daemon=True)
        self.viewer.start()
        child.close()

    def sync(self):
        """모델 상태를 화면 프로세스로 보낸다. 창이 닫혔으면 False"""

        self.forward()
        if self.viewer is None:
            return True
        if not self.viewer.is_alive():
            return False
        try:
            self._conn.send(self.data.qpos.copy())
        except (BrokenPipeError, OSError):
            return False
        return True

    def render(self, width=1280, height=720):
        """화면 없이 한 장 그려서 RGB 배열로 (확인/기록용)"""

        r = self.mj.Renderer(self.model, height, width)
        self.forward()
        r.update_scene(self.data, camera="front")
        img = r.render()
        r.close()
        return img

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


def _viewer_process(xml, conn, lookat):
    """화면 프로세스: 받은 관절값 중 가장 최근 것을 그린다. None 을 받거나 연결이 끊기거나 창이 닫히면 끝"""

    import mujoco
    import mujoco.viewer

    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    with mujoco.viewer.launch_passive(model, data, show_left_ui=False, show_right_ui=False) as v:
        v.cam.lookat[:] = lookat
        v.cam.distance, v.cam.azimuth, v.cam.elevation = 1.8, 180.0, -25.0
        while v.is_running():
            try:
                if not conn.poll(0.02):
                    continue
                q = conn.recv()
                while conn.poll():                    # 밀린 것은 버리고 최신 값만
                    q = conn.recv()
            except (EOFError, OSError):
                break
            if q is None:
                break
            data.qpos[:] = q
            mujoco.mj_forward(model, data)
            v.sync()
