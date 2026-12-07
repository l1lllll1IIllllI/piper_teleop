"""
교시 보조를 UTTER 시뮬레이션 (teleop.py --demo utter) 에 잇는 부분. 시뮬레이션에만 쓰는 것들을 여기 모았다.

    무엇이 실제와 같은 코드이고 무엇이 대신 넣은 것인가
        ④ 명령 융합      실제와 같은 코드 (teleop.ArmTeleop.target_cartesian → assist.Assist.apply → fusion.fuse)
        ③ 부품 읽기      축을 구하는 코드는 실제와 같다 (part_reader: 작업대 카메라 세 대 중 부품이 잘 보이는 두 대의 윤곽 → 축). 다만
                           · 카메라는 MuJoCo 의 렌더링이다 (잡음 · 보정 오차 없음)
                           · 부품 영역은 SAM 이 아니라 렌더러가 주는 것을 쓴다 (SimCameras). 실제에서는 SAM 2.1 로 딴다
                           · 받는 쪽 구멍의 축은 읽는 방법이 아직 없다 → 시뮬레이션의 참값에 T-LESS 에서 잰 크기의 오차를 더해 넣는다 (receivers)
        ② 단계 판단      학습한 VLM 은 실제 영상 (G1) 으로 배운 것이라 시뮬레이션 영상에 쓸 수 없다 → 가짜 조작자가 지금 하는 단계를
                         VLM 의 검증 정확도만큼의 믿음으로 넣는다 (step_belief)
        ① 손 읽기        가짜 조작자의 손 자세에 실제 손 추정 오차를 더한다 (HandNoise: 공개 데이터 HO-Cap 에서 WiLoR + depth 가 실제로 틀린 값)

    따라서 여기서 나오는 수치는 "이어 붙인 것이 돈다" 는 확인이지 방법의 평가가 아니다. 평가는 공개 데이터로 한다.
"""

import multiprocessing
import os
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import part_reader
import sim_utter as U
from assist import Assist, Receiver
from human_tracker import FILTER_POS, FILTER_ROT, OneEuro
from sim_mujoco import FINGER_OPEN
from task_spec import KINDS

HERE = os.path.dirname(os.path.abspath(__file__))
HAND_ERR = os.path.join(HERE, "open_eval/results/hocap_subject5_hand_axes.npz")

CAMS = tuple(U.BENCH_CAMS)               # sim_utter.add_to_spec 이 놓는 작업대 카메라 (위, 왼쪽 옆, 오른쪽 옆)
CAM_W, CAM_H = 1920, 1080
READ_EVERY = 15                          # 부품 읽기 주기 (프레임). 30 Hz 에서 0.5 s
READ_NEAR = 0.15                         # 계산을 줄이려고 TCP 에서 (부품 길이의 반 + 이 거리) 안의 부품만 다시 읽는다 (m). 구속에 잡히는 범위 (약 0.1 m) 보다 크게
STEP_CONF = 0.894                        # 단계 믿음: 학습한 VLM 의 검증 정확도 (vt_model/runs/vlm_step_full, 영상 3 장)
# 가짜 조작자의 단계 → 작업 명세의 단계 종류 (task_spec.KINDS)
PHASE_KIND = dict(out="pick", level="pick", reach="pick", posture="pick", onto="pick", close="pick",
                  lift="insert", carry="insert", approach="insert",
                  spin="screw", regrip_open="screw", regrip_wind="screw", regrip_close="screw")


def step_belief(op):
    kind = PHASE_KIND.get(op.phase, "idle")
    rest = (1.0 - STEP_CONF) / (len(KINDS) - 1)
    return {k: (STEP_CONF if k == kind else rest) for k in KINDS}


class HandNoise:
    """
    실제 손 추정 오차를 시간 순서대로 내준다. HO-Cap subject_5 에서 WiLoR + depth (시선 보정 뒤) 가 틀린 값 (open_eval/eval_hand_axes.py), 30 Hz.
    손을 3 초 넘게 이어서 찾은 구간만 골라 이어 붙인다 (이은 자리에서 값이 튀지 않게 차이를 빼 줌). 그 사이의 짧은 빠짐 (5 프레임까지) 은 "손을 못 찾음" 으로 둔다.
    teleop 이 받는 것과 같게, 추적기가 쓰는 One Euro filter (human_tracker.FILTER_POS / FILTER_ROT) 를 거친다.

        at(side, n) → (위치 오차 [앞뒤 (카메라 깊이), 좌우, 위아래] m,  방향 오차 [비틀기, 꺾기, 좌우] rad (손 좌표),  손을 찾았는가)
    """

    def __init__(self, seed=0, path=HAND_ERR, min_len=90, max_gap=5, fps=30.0):
        d = np.load(path)
        ok = (d["found"] == 1) & np.isfinite(d["dp"]).all(axis=1) & np.isfinite(d["ec"]).all(axis=1)
        pos, rot = d["dp"][:, [2, 0, 1]], np.radians(d["ec"])
        runs = []
        for seq in np.unique(d["seq"]):
            for cam in np.unique(d["cam"]):
                for side in (0, 1):
                    m = np.flatnonzero((d["seq"] == seq) & (d["cam"] == cam) & (d["side"] == side))
                    m = m[np.argsort(d["frame"][m])]
                    g = m[ok[m]]
                    if len(g) == 0:
                        continue
                    cut = np.flatnonzero(np.diff(d["frame"][g]) > max_gap + 1) + 1
                    for part in np.split(g, cut):
                        f0, f1 = d["frame"][part[0]], d["frame"][part[-1]]
                        if f1 - f0 + 1 < min_len:
                            continue
                        P, R, V = np.zeros((f1 - f0 + 1, 3)), np.zeros((f1 - f0 + 1, 3)), np.zeros(f1 - f0 + 1, bool)
                        k = d["frame"][part] - f0
                        P[k], R[k], V[k] = pos[part], rot[part], True
                        for i in range(1, len(V)):                  # 빠진 프레임은 직전 값 (손을 못 찾은 것으로 표시됨)
                            if not V[i]:
                                P[i], R[i] = P[i - 1], R[i - 1]
                        runs.append((P, R, V))
        rng = np.random.default_rng(seed)
        self.trace = {}
        for side in ("left", "right"):
            P, R, V, p0, r0 = [], [], [], np.zeros(3), np.zeros(3)
            for i in rng.permutation(len(runs)):
                p, r, v = runs[i]
                P.append(p - p[0] + p0); R.append(r - r[0] + r0); V.append(v)
                p0, r0 = P[-1][-1], R[-1][-1]
            P, R, V = np.concatenate(P), np.concatenate(R), np.concatenate(V)
            fp, fr = OneEuro(*FILTER_POS), OneEuro(*FILTER_ROT)
            for i in range(len(P)):
                if V[i]:
                    P[i], R[i] = fp(P[i], i / fps), fr(R[i], i / fps)
                else:
                    P[i], R[i] = P[i - 1], R[i - 1]
            self.trace[side] = (P, R, V)
        self.n_runs, self.seconds = len(runs), len(P) / fps

    def at(self, side, n):
        P, R, V = self.trace[side]
        i = n % len(P)
        return P[i], R[i], bool(V[i])


class SimCameras:
    """시뮬레이션의 작업대 카메라: depth 와 부품 영역 (렌더러가 주는 것) → part_reader.View"""

    def __init__(self, sim, names=CAMS, width=CAM_W, height=CAM_H):
        self.sim, self.names, self.w, self.h = sim, names, width, height
        self.ren = sim.mj.Renderer(sim.model, height, width)
        self.K, self.cid = {}, {}
        for nm in names:
            cid = sim.model.camera(nm).id
            f = (height / 2) / np.tan(np.radians(sim.model.cam_fovy[cid]) / 2)
            self.K[nm] = np.array([[f, 0.0, width / 2 - 0.5], [0.0, f, height / 2 - 0.5], [0.0, 0.0, 1.0]])    # 픽셀 (u, v) 의 가운데가 (u + 0.5, v + 0.5)
            self.cid[nm] = cid

    def pose(self, name):
        """공통 좌표 ← 카메라 (x 오른쪽, y 아래, z 앞). MuJoCo 의 카메라는 y 위, z 뒤"""

        T = np.eye(4)
        T[:3, :3] = self.sim.data.cam_xmat[self.cid[name]].reshape(3, 3) @ np.diag([1.0, -1.0, -1.0])
        T[:3, 3] = self.sim.data.cam_xpos[self.cid[name]]
        return T

    def view(self, name, bodies):
        """bodies: {부품 이름: body 번호}"""

        d, r = self.sim.data, self.ren
        r.update_scene(d, camera=name)
        r.enable_depth_rendering()
        depth = r.render().copy()
        r.disable_depth_rendering()
        r.enable_segmentation_rendering()
        seg = r.render().copy()
        r.disable_segmentation_rendering()
        geom = np.where(seg[:, :, 1] == int(self.sim.mj.mjtObj.mjOBJ_GEOM), seg[:, :, 0], -1)
        body = np.where(geom >= 0, self.sim.model.geom_bodyid[np.maximum(geom, 0)], -1)
        return part_reader.View(depth=depth.astype(np.float64), K=self.K[name], T=self.pose(name),
                                masks={nm: body == b for nm, b in bodies.items()}, name=name)

    def rgb(self, name):
        self.ren.update_scene(self.sim.data, camera=name)
        return self.ren.render().copy()

    def project(self, name, P):
        """공통 좌표의 점들 (N, 3) → 픽셀 (N, 2)"""

        T = self.pose(name)
        c = (np.atleast_2d(P) - T[:3, 3]) @ T[:3, :3]
        uvw = c @ self.K[name].T
        return uvw[:, :2] / uvw[:, 2:3]


class SimAssist:

    def __init__(self, d, op, sim, assist=True, mode="split", noise_seed=None, seed=0, offset="off"):
        """d: teleop.DualTeleop, op: demo_utter.UtterOperator, sim: sim_mujoco.PiperSim"""

        self.d, self.op, self.sim = d, op, sim
        self.noise = None
        if noise_seed is not None:
            self.noise = op.noise = HandNoise(noise_seed)
            print(f"[demo] 손 자세에 실제 손 추정 오차를 더합니다 (HO-Cap, 이어서 찾은 구간 {self.noise.n_runs} 개, {self.noise.seconds:.0f} s 를 되풀이)")
        self.assist = None
        self.reads = []                      # 읽기마다 (t, 부품, 시점 수, 방향 오차 deg, 옆 위치 오차 mm) — 참값과 비교 (확인용)
        if not assist:
            return
        # 부품마다 축 맞춤에 약 1 s 가 걸린다 → 부품별로 다른 프로세스에서 한다 (시뮬레이션 시간은 읽는 동안 멈춰 있으므로 결과는 같다)
        self.pool = ProcessPoolExecutor(max_workers=4, mp_context=multiprocessing.get_context("spawn"))
        self.cams = SimCameras(sim)
        self.assist = Assist(d.arms, d.base_T, mode=mode, grip_reach=FINGER_OPEN, measured_fn=lambda arm: self.sim.joints(arm.side), offset=offset)
        self.legs = {n: sim.model.body(n).id for n in U.LEGS}
        self.parts = {}
        # 받는 쪽 축에 더할 오차: T-LESS 두 시점의 중앙값 (옆 0.4 mm, 방향 0.7 deg) 이 되는 크기, 방향은 무작위. 한 번 정하면 그대로 (치우침)
        rng = np.random.default_rng(seed)
        s_lat, s_tilt = (x / 1.1774 for x in part_reader.SIGMA_TWO_VIEW)
        self.rec_err = {n: (rng.normal(0.0, s_lat, 2), rng.normal(0.0, s_tilt, 2)) for n in U.LEGS}
        print("[assist] 교시 보조 켬. 부품 축은 작업대 카메라 영상 (두 시점) 에서 읽고 (영역은 렌더러가 줌), "
              "받는 쪽 축은 참값 + T-LESS 수준의 오차, 단계는 가짜 조작자의 단계를 넣습니다.")

    def receivers(self, t):
        out = []
        for i, n in enumerate(U.LEGS):
            p, a = self.sim.utter.socket(i)
            e1 = part_reader.unit(np.cross(a, [0.0, 0.0, 1.0]))
            e2 = np.cross(a, e1)
            dl, dt = self.rec_err[n]
            out.append(Receiver(f"socket{i + 1}", p + dl[0] * e1 + dl[1] * e2, part_reader.unit(a + dt[0] * e1 + dt[1] * e2),
                                *part_reader.SIGMA_TWO_VIEW, t=t))
        return out

    def tool_T(self):
        """공통 좌표 ← 툴. 시뮬레이션 팔의 실제 관절각으로 FK (실제 로봇이면 encoder 값)"""

        return {a.side: self.d.base_T[a.side] @ a.K.fk(self.sim.joints(a.side), a.spec.tcp_offset) for a in self.d.arms}

    def read(self, t):
        tool = self.tool_T()
        tcps = [T[:3, 3] for T in tool.values()]
        want = [n for n in U.LEGS if n not in self.parts
                or min(np.linalg.norm(self.parts[n].mid - p) for p in tcps) < READ_NEAR + 0.5 * self.parts[n].length]
        if want:
            views = [self.cams.view(nm, {n: self.legs[n] for n in want}) for nm in CAMS]
            jobs = [([c for c in (part_reader.crop(v, n) for v in views) if c is not None], n, t) for n in want]
            for n, pa in zip(want, self.pool.map(part_reader.read_part_job, jobs)):
                if pa is None:
                    continue
                self.parts[n] = pa
                _, _, axis = self.sim.utter.leg_ends(n)
                c = self.sim.data.xpos[self.legs[n]]
                off = pa.mid - c
                self.reads.append((t, n, pa.n_views, float(np.degrees(np.arccos(min(1.0, abs(pa.dir @ axis))))),
                                   float(np.linalg.norm(off - (off @ axis) * axis) * 1e3)))
        self.assist.set_axes(list(self.parts.values()), self.receivers(t), tool, t)

    def tick(self, n, states):
        if self.assist is None:
            return
        self.assist.set_step(step_belief(self.op))
        if n % READ_EVERY == 0:
            self.read(next(iter(states.values())).t)
