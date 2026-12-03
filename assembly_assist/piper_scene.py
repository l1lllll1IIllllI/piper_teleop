"""
양팔 PiPER + UTTER 상판 (평평히 뒤집어 놓음) + 다리 하나. 나사는 실제 크기의 SDF 접촉 (plugin/thread_sdf.c).

    배치의 근거   공개 시연 (BitRobot G1 UTTER) 과 같은 놓임: 상판을 뒤집어 작업대에 놓고, 다리를 위에서 세워 끼운다.
                  한 팔이 상판을 잡고 다른 팔이 다리를 다룬다 (지그 없음).
    좌표          왼팔 base 기준: X 앞, Y 왼쪽, Z 위. 오른팔 base 는 y = -0.5 m (가정값. 실제 배치를 잰 값이 아님)
    치수          sim_utter.py 의 실측값 (소켓 간격 231 mm, 소켓 높이 26 mm, 다리 281 mm, 나사 쪽 지름 38 mm, 3.25 바퀴에 16 mm)
    추정 (재지 못함)  나사산 높이 3 mm, 모따기 1 mm, 반지름 틈 0.3 mm, 상판 질량 0.5 kg, 다리 질량 0.12 kg, 테두리 벽 (두께 4 mm, 높이 22 mm),
                     마찰 (나사 0.3, 손가락 1.5)
    PiPER 는 툴을 수직 아래로 향할 수 없어 (J5 ±70 deg) 다리를 옆에서 쥔다. 돌리기 = 손 전체를 다리 축 둘레로 돌림.
"""
import os, sys, numpy as np, mujoco
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, ".."))
import piper_kin as K, sim_mujoco as SM
mujoco.mj_loadPluginLibrary(os.path.join(HERE, "plugin", "libthread_sdf.so"))

SIDES = ("left", "right"); BASE = {"left": np.eye(4), "right": np.eye(4)}; BASE["right"][1, 3] = -0.5
TCP = 0.105                                     # flange 에서 손가락 접촉면 가운데까지. 모델의 접촉면은 0.075 ~ 0.135 m (손가락 끝이 0.135). 처음에 0.165 로 잘못 두어 손가락 끝 모서리로만 쥐고 있었다
DIMS = os.environ.get("UTTER_DIMS", "cam")       # 나사 · 소켓 · 다리 치수의 출처. "cam" = 2026-11-26 에 카메라 영상에서 잰 값 (눈금 오차 약 3 %. 보고서의 수치는 이 값), "ruler" = 2026-12-03 에 자로 잰 값 + 공개 STL
if DIMS == "ruler":   # 자: 다리 약 262 mm, 나사 바깥지름 약 44 mm, 나사 구간 약 25 mm, 삽입 깊이 약 30 mm. STL (Thingiverse 4100847, UTTER 에 끼우는 대체 다리): 오른나사 한 줄, lead 6.64 mm, 3.3 바퀴, 나사산 높이 약 1 mm
    LEAD, R_THREAD, TURNS = 0.00664, 0.022, 3.3; T_DEPTH, T_LEN, HEAD_R, HEAD_LEN = 0.001, 0.022, 0.020, 0.008; LEG_LEN = 0.262; CH_M = 0.003      # 끝 모따기: STL 의 끝 반지름 18 mm (마루 21.5 mm)
    W_SOCK, H_SOCK, HOLE = 0.026, 0.034, 0.028    # 소켓 블록의 반폭과 높이는 재지 못한 가정값 (벽 4 mm, 삽입 깊이 30 mm 가 들어가는 높이)
else:
    LEAD, R_THREAD, TURNS = 0.0049, 0.019, 3.25; T_DEPTH, T_LEN, HEAD_R, HEAD_LEN = 0.003, 0.016, 0.019, 0.024; LEG_LEN = 0.281; CH_M = 0.001      # 16 mm / 3.25 바퀴
    W_SOCK, H_SOCK, HOLE = 0.024, 0.026, 0.020
PLATE_C = np.array([0.33, -0.25]); HALF = 0.14; INSET = 0.0245; T_SLAB = 0.004; H_BLK = H_SOCK - T_SLAB
SOCKET = np.array([PLATE_C[0] - HALF + INSET, PLATE_C[1] - HALF + INSET, H_SOCK])       # 작업할 소켓의 입구 중심 (오른팔 쪽 가까운 모서리)
GRASP_H = 0.085                                 # 나사 끝에서 쥐는 곳까지. 공개 시연은 약 5 cm 인데, PiPER 손가락 접촉면 (길이 60 mm) 이 굵은 나사 쪽 끝 (40 mm) 에 걸리지 않게 올림

def objects_xml():
    c = HALF - INSET; walls = "".join('<geom type="box" size="%g %g 0.011" pos="%g %g 0.015" rgba="0.92 0.92 0.92 1"/>' % s for s in ((HALF - 0.03, 0.002, 0.03, HALF - 0.002), (HALF - 0.03, 0.002, -0.03, -HALF + 0.002) if False else (HALF, 0.002, 0, -HALF + 0.002), (0.002, HALF, HALF - 0.002, 0), (0.002, HALF, -HALF + 0.002, 0)))
    walls = "".join('<geom type="box" size="%g %g 0.011" pos="%g %g 0.015" rgba="0.92 0.92 0.92 1"/>' % s for s in ((HALF, 0.002, 0, HALF - 0.002), (HALF, 0.002, 0, -HALF + 0.002), (0.002, HALF, HALF - 0.002, 0), (0.002, HALF, -HALF + 0.002, 0)))
    collars = "".join('<geom type="box" size="%g %g %g" pos="%g %g %g" rgba="0.9 0.9 0.9 1"/>' % (W_SOCK, W_SOCK, H_BLK / 2, s[0], s[1], T_SLAB + H_BLK / 2) for s in ((c, c), (c, -c), (-c, c)))
    return f"""
<mujoco>
  <extension>
    <plugin plugin="thread.sdf.male"><instance name="legthread"><config key="radius" value="{R_THREAD}"/><config key="lead" value="{LEAD}"/><config key="depth" value="{T_DEPTH}"/><config key="length" value="{T_LEN}"/><config key="chamfer" value="{CH_M}"/><config key="body_radius" value="{HEAD_R}"/><config key="body_length" value="{HEAD_LEN}"/></instance></plugin>
    <plugin plugin="thread.sdf.female"><instance name="socket"><config key="radius" value="{R_THREAD}"/><config key="lead" value="{LEAD}"/><config key="depth" value="{T_DEPTH}"/><config key="hole_depth" value="{HOLE}"/><config key="chamfer" value="0.001"/><config key="half_width" value="{W_SOCK}"/><config key="height" value="{H_BLK}"/></instance></plugin>
  </extension>
  <asset><mesh name="legthread"><plugin instance="legthread"/></mesh><mesh name="socket"><plugin instance="socket"/></mesh></asset>
  <worldbody>
    <light pos="0.3 -0.25 2" dir="0 0 -1"/><light pos="1.6 -0.25 1.4" dir="-0.7 0 -0.7"/>
    <geom name="table" type="box" size="0.6 0.8 0.02" pos="0.3 -0.25 -0.02" rgba="0.55 0.55 0.52 1" friction="1.0 0.005 0.0001"/>
    <camera name="front" pos="1.05 -0.25 0.55" xyaxes="0 1 0 -0.5 0 0.87"/><camera name="rgbd" pos="0.72 -0.52 0.36" xyaxes="0.2923 0.9563 -0.0000 -0.3675 0.1123 0.9232" fovy="42"/><camera name="close" pos="0.62 -0.62 0.32" xyaxes="0.75 0.66 0 -0.25 0.28 0.93"/>
    <body name="plate" pos="{PLATE_C[0]} {PLATE_C[1]} 0">
      <freejoint name="plate"/>
      <geom type="box" size="{HALF} {HALF} {T_SLAB / 2}" pos="0 0 {T_SLAB / 2}" rgba="0.95 0.95 0.95 1" mass="0.35" friction="1.0 0.005 0.0001"/>
      {walls}{collars}
      <geom name="socket" type="sdf" mesh="socket" pos="{-c} {-c} {H_SOCK}" rgba="0.8 0.86 0.95 1" friction="0.3" solref="0.003 1" solimp=".95 .99 .0001" mass="0.02"><plugin instance="socket"/></geom>
    </body>
    <body name="leg" pos="{SOCKET[0]} {SOCKET[1]} 0.10">
      <freejoint name="leg"/>
      <geom name="legthread" type="sdf" mesh="legthread" rgba="0.75 0.85 1 1" friction="0.3" solref="0.003 1" solimp=".95 .99 .0001" mass="0.03"><plugin instance="legthread"/></geom>
      <geom name="legbody" type="cylinder" size="0.013 {(LEG_LEN - T_LEN - HEAD_LEN) / 2}" pos="0 0 {T_LEN + HEAD_LEN + (LEG_LEN - T_LEN - HEAD_LEN) / 2}" rgba="0.75 0.85 1 1" mass="0.09" friction="1.5 0.01 0.0005" condim="4"/>
    </body>
  </worldbody>
  <equality><weld name="hold_leg" body1="leg" active="true"/></equality>
</mujoco>"""

FINGER_TC = float(os.environ.get("FINGER_TC", 0.004))      # 손가락을 묶는 구속의 시상수 (s). 작을수록 단단하다 (2 x timestep 이상)

def build():
    spec = mujoco.MjSpec.from_string(objects_xml()); o = spec.option
    o.timestep = 0.001; o.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST; o.cone = mujoco.mjtCone.mjCONE_ELLIPTIC; o.impratio = 10; o.noslip_iterations = 10; o.sdf_iterations = 10; o.sdf_initpoints = 20
    spec.visual.global_.offwidth, spec.visual.global_.offheight = 1280, 720
    for side in SIDES:
        T = BASE[side]; quat = np.zeros(4); mujoco.mju_mat2Quat(quat, np.ascontiguousarray(T[:3, :3]).reshape(9)); frame = spec.worldbody.add_frame(pos=T[:3, 3], quat=quat)
        child = mujoco.MjSpec.from_file(SM.MODEL_XML)
        for key in list(child.keys): child.delete(key)
        for act in child.actuators:
            if act.name == "gripper": kp = SM.GRIPPER_KP_UTTER; act.gainprm[0] = kp; act.biasprm[1] = -kp; act.biasprm[2] = -SM.GRIPPER_KV_UTTER; act.forcerange = [-SM.GRIPPER_FORCE_UTTER, SM.GRIPPER_FORCE_UTTER]
        for eq in child.equalities: eq.solref = [FINGER_TC, 1.0]      # 두 손가락을 묶는 구속 (joint8 = -joint7): 실제 집게는 모터 하나가 두 손가락을 기구로 함께 움직인다. 공개 모델의 기본값 (0.02 s) 은 물러서, 쥐는 힘 25 N 에서 두 손가락이 9 mm 어긋나고 쥔 물체가 한쪽으로 4~5 mm 밀렸다 (확인됨)
        spec.attach(child, prefix=f"{side}_", frame=frame)
    return spec.compile()

class Rig:
    """관절각은 우리 정의 (piper_kin) 로 주고받는다. 측정은 관절각 (encoder) → FK 만 쓴다 (truth 로 시작하는 것은 시뮬레이터의 참값: 채점 · 초기화용)"""
    def __init__(self):
        self.m = m = build(); self.d = mujoco.MjData(m)
        self.qadr = {s: [m.joint(f"{s}_joint{i}").qposadr[0] for i in range(1, 7)] for s in SIDES}; self.uadr = {s: [m.actuator(f"{s}_joint{i}").id for i in range(1, 7)] for s in SIDES}
        self.gadr = {s: m.actuator(f"{s}_gripper").id for s in SIDES}; self.fadr = {s: [m.joint(f"{s}_joint7").qposadr[0], m.joint(f"{s}_joint8").qposadr[0]] for s in SIDES}; self.q_cmd = {}
    def set_arm(self, side, q, grip=1.0):
        self.d.qpos[self.qadr[side]] = np.asarray(q) + SM.JOINT_OFFSET; self.d.qpos[self.fadr[side]] = [SM.FINGER_OPEN * grip, -SM.FINGER_OPEN * grip]; self.command(side, q, grip)
    def command(self, side, q, grip=None):
        self.q_cmd[side] = np.asarray(q, float).copy(); self.d.ctrl[self.uadr[side]] = self.q_cmd[side] + SM.JOINT_OFFSET
        if grip is not None: self.d.ctrl[self.gadr[side]] = max(SM.FINGER_MIN, SM.FINGER_OPEN * float(np.clip(grip, 0, 1)))
    def joints(self, side): return self.d.qpos[self.qadr[side]] - SM.JOINT_OFFSET
    def tcp(self, side, q=None):
        """손가락 접촉면 가운데의 자세 (4x4, 공통 좌표). q 가 없으면 지금의 관절각 (측정) 으로"""
        return BASE[side] @ K.fk(self.joints(side) if q is None else q, TCP)
    def ik(self, side, T_world, seed=None):
        q, pe, re = K.ik(np.linalg.inv(BASE[side]) @ T_world, self.q_cmd[side] if seed is None else seed, TCP, iterations=60); return q, pe, re
    def step(self, n=1):
        for _ in range(n): mujoco.mj_step(self.m, self.d)
    def truth(self, body):
        i = self.m.body(body).id; T = np.eye(4); T[:3, :3] = self.d.xmat[i].reshape(3, 3); T[:3, 3] = self.d.xpos[i]; return T
    def render(self, camera="front", w=1280, h=720):
        r = mujoco.Renderer(self.m, h, w); r.update_scene(self.d, camera=camera); img = r.render(); r.close(); return img

def side_pose(p, az_deg, pitch_deg, roll_up=True):
    """옆에서 쥐는 자세: 툴 축 (z) 이 방위각 az, 수평에서 pitch 만큼 아래. 손가락이 닫히는 방향 (y) 은 수평"""
    az, pt = np.radians(az_deg), np.radians(pitch_deg); z = np.array([np.cos(az) * np.cos(pt), np.sin(az) * np.cos(pt), -np.sin(pt)]); up = np.array([0, 0, 1.0 if roll_up else -1.0])
    x = up - (up @ z) * z; x /= np.linalg.norm(x); T = np.eye(4); T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, np.cross(z, x), z, p; return T
SEEDS = [np.radians(a) for a in ([0, 60, -60, 0, 30, 0], [0, 90, -90, 0, 0, 0], [0, 45, -100, 0, 60, 0], [30, 80, -60, 40, 40, 0], [-30, 80, -60, -40, 40, 0], [0, 120, -80, 0, -40, 0], [40, 100, -100, 80, 50, 60], [-40, 100, -100, -80, 50, -60])]
def ik_any(side, T_world, seed=None):
    for s in ([seed] if seed is not None else []) + SEEDS:
        q, pe, re = K.ik(np.linalg.inv(BASE[side]) @ T_world, s, TCP, iterations=200)
        if pe < 5e-4 and re < np.radians(0.5): return q
    return None
def margin(q): return float(np.degrees(np.minimum(q - K.JOINT_MIN, K.JOINT_MAX - q).min()))

if __name__ == "__main__":
    # 오른팔: 소켓 위의 다리를 옆에서 쥐고 다리 축 둘레로 돌 수 있는 범위
    g = SOCKET + [0, 0, GRASP_H]; print("right arm, grasp point", np.round(g, 3))
    for pt in (35, 50, 60):
        for up in (True, False):
            ok, seed = [], None
            for az in range(-180, 181, 5):
                q = ik_any("right", side_pose(g, az, pt, up), seed)
                if q is not None and margin(q) >= 3: ok.append(az); seed = q
                else: seed = None
            runs, cur = [], []
            for a in ok:
                if cur and a - cur[-1] > 5: runs.append(cur); cur = []
                cur.append(a)
            if cur: runs.append(cur)
            print("   pitch %d roll %s: azimuth ranges %s" % (pt, "up" if up else "down", [(r[0], r[-1]) for r in runs]))
    # 왼팔: 상판 테두리 벽을 쥘 수 있는 자리
    print("left arm, rim grasp candidates (wall, point, azimuth, pitch, roll) with joint margin:")
    for name, pts, azs in (("left wall", [(x, PLATE_C[1] + HALF - 0.002) for x in (0.25, 0.33, 0.41)], (0, 180)), ("near wall", [(PLATE_C[0] - HALF + 0.002, y) for y in (-0.16, -0.22, -0.28)], (90, -90))):
        for (x, y) in pts:
            for az in azs:
                for pt in (40, 55, 70):
                    for up in (True, False):
                        q = ik_any("left", side_pose([x, y, 0.022], az, pt, up))
                        if q is not None and margin(q) >= 3: print("   %s (%.2f, %.2f) az %4d pitch %d roll %s margin %.0f deg" % (name, x, y, az, pt, "up" if up else "down", margin(q)))
