"""다리 꽂기 — 구멍 위에서 시작해 나사 첫 맞물림까지 (exp007, 2026-11-14, 사용자 결정 '치수 없이 진행').

장면: scene.DualPiperSim 그대로 (상판 구멍 = 모따기 있는 정사각 충돌 구멍, 다리 끝 = 원통, 맞물림 판정 = twist_thread.ThreadJoint 의 capture 조건).
실물 치수가 없으므로 구멍 틈·모따기·나사부 지름은 SimSpec(utter=...) 로 바꿔 가며 '범위' 로 평가한다 (평가 스크립트의 GEOMS).

시작: 오른손이 다리를 옆에서 쥔 채 (조이기와 같은 잡기 높이), 다리 끝이 구멍 입구 위 h0, 옆으로 start_xy 만큼 떨어진 곳. 왼팔은 조이기와 같이 상판 누르기.
입력: '사람 손 위치' 의 변위 (piper_teleop camera 매핑, 1:1) → 원본 ArmTeleop → 100 Hz 관절 명령. 손 방향은 고정 (툴 자세 유지).
보조: funnel_filter.FunnelCommandFilter 를 오른팔 명령에 건다 (선택). 깔때기 중심은 '추정한' 구멍 축 = 참값 + axis_err.

합성 조작자 (VisualOperator): 사람 데이터가 아님. 실제 다리 끝을 보면서 조준점으로 손을 움직이는 닫힌 고리 (비례 속도 + 지연).
조준점 = 구멍 축에서 옆으로 aim_xy, 입구 아래 depth — '조작자의 정렬 오차가 e 일 때 어떻게 되는가' 를 본다.
(처음엔 열린 고리 직선으로 했으나 서보 처짐·손목 유연성으로 실제 다리 끝이 명령과 3–5 mm 달라 e = 0 도 실패 — 사람은 보면서 고치므로 닫힌 고리로 바꿈.)
"""
from __future__ import annotations

import types

import mujoco
import numpy as np

from casil.teleop_sim import mj_kin
from casil.teleop_sim.replay import (FPS, G_SIM, HOME_Q, LEFT_PRESS_Z, _new_teleops, arm_pitch, global_ik, side_rot, teleop_setup)
from casil.teleop_sim.scene import ARMS
from casil.teleop_sim.upstream import HumanState, load

PALM0 = np.array([0.30, -0.15, 0.10])      # 손 입력의 임의 원점 (camera 매핑은 engage 때 손 위치 기준 상대 변위만 씀)
LEFT_DY = 0.30                             # 왼손 누르는 점: 오른쪽 구멍에서 왼쪽으로 (조이기 init_episode 와 같은 자리)


def init_insert_episode(sim, K, up, rng, top_jitter=(0.0, 0.0), g_sim=None, leg_yaw=0.0, start_xy=(0.0, 0.0), h0=0.04, bias_deg=0.0, left_press=True,
                        left_dy=LEFT_DY):
    """꽂기 시작 상태: 상판 배치 → 구멍 위치 → 양팔 시작 자세(IK) → 다리를 구멍 위 (start_xy, h0) 에 세운 채 오른손에 쥠. 나사는 맞물리지 않음.
    left_dy: 왼손 누르는 점 (오른쪽 구멍에서 +y). 기본 0.30 m 는 반대쪽 구멍 중심에서 29 mm — 구멍 반폭이 10 mm (스터드 16 mm) 일 때만 비켜 있음.
    나사부 40 mm 가정 (반폭 22 mm) 에서는 왼손가락이 구멍에 끼어 상판을 들어 올림 (접촉력 ≈ 2,000 N · 구멍 15 mm 이동, 2026-11-14) → 그 장면은 더 작게 줄 것."""
    g = G_SIM if g_sim is None else g_sim
    sim.reset({a: HOME_Q for a in ARMS}, {a: 1.0 for a in ARMS}, top_xy_jitter=top_jitter, settle_steps=1)
    hole = sim.hole_world(sim.hole_R)
    tip0 = hole + np.array([start_xy[0], start_xy[1], h0])
    P = {"R": tip0 + np.array([0.0, 0.0, g]), "L": np.array([hole[0], hole[1] + left_dy, LEFT_PRESS_Z if left_press else 0.12])}
    q0 = {}
    for a in ARMS:
        pb = P[a] - sim.base[a]
        az = np.arctan2(pb[1], pb[0])
        Rt = up.teleop.rot_z(np.deg2rad(bias_deg) if a == "R" else 0.0) @ side_rot(az, arm_pitch(a))
        Tt = np.eye(4); Tt[:3, :3] = Rt; Tt[:3, 3] = pb
        q = global_ik(K, Tt, mj_kin.TCP_OFFSET, rng)
        if q is None:
            return dict(fail=f"start IK fail {a}")
        q0[a] = q
    sim.reset(q0, {"L": 0.0, "R": 1.0}, leg_pose=(tip0, leg_yaw), close_R=True, top_xy_jitter=top_jitter)
    return dict(hole=hole, q0=q0, grip0={"R": 0.0, "L": 0.0}, tip0=tip0)


def tip_offset_tool(sim, arm="R"):
    """툴(TCP) 좌표에서 본 다리 끝 — 쥔 뒤 측정 (시뮬 참값; 실기는 잡은 높이·다리 치수에서 추정해야 함)."""
    p, R = sim.tcp_world(arm)
    tip, _, _ = sim.leg_pose()
    return R.T @ (tip - p)


def leg_top_force(sim):
    """다리–상판 접촉 수직력의 합 (N)."""
    m, d = sim.model, sim.data
    f, w = 0.0, np.zeros(6)
    for i in range(d.ncon):
        c = d.contact[i]
        b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
        if {b1, b2} == {sim.leg, sim.top}:
            mujoco.mj_contactForce(m, d, i, w)
            f += abs(w[0])
    return float(f)


class VisualOperator:
    """합성 조작자 (사람 데이터 아님) — 다리 끝을 보면서 손을 움직이는 닫힌 고리.
    매 프레임 (30 Hz): 본 것 = delay 전의 실제 다리 끝 (구멍 입구 기준) + 잡음, 손 속도 = kp·(aim − 본 것), 크기 v_max 로 제한, 손 변위에 적분.
    aim = (옆 조준 오차 e_x, e_y, −깊이): 조작자가 '구멍이 여기' 라고 믿는 점. 로봇 쪽 오차(서보 처짐 등)는 보면서 고치므로 끝 위치는 aim 으로 간다.
    막혀서 다리 끝이 안 움직이면 손은 lead_max 까지만 더 나간 채 계속 민다 (물러나거나 다시 시도하는 판단은 넣지 않음).
    내려가는 방식: 옆으로 맞춘 만큼만 내려간다 — 목표 높이 = aim_z + approach·(본 옆 오차). 곧은 직선으로 가면 맞추기 전에 판에 닿음
    (시작 25 mm 옆·40 mm 위에서 입구 높이에 올 때 아직 3–4 mm 옆, 2026-11-14). approach 4 = 옆 오차 1.5 mm 일 때 입구 높이 (깊이 6 mm 기준).
    값 (가정): kp 1 /s, v_max 20 mm/s (G1 꽂기: 30–40 mm 를 수 초에 내려옴), delay 0.2 s, approach 4.
    kp 2 /s 는 이 시뮬에서 다리 끝이 ±11 mm 로 계속 흔들림 (2026-11-14): 손목 관절 마찰 0.3 N·m ÷ 위치 이득 10 N·m/rad = ±1.7° 불감대
    (menagerie 모델 값, 실기 미확인) × 잡은 점–다리 끝 155 mm → 다리 끝 ±4–5 mm 가 조작자 되먹임과 맞물림. kp 1 /s 는 9 s 안에 수렴."""

    def __init__(self, seed, aim, kp=1.0, v_max=0.020, delay=0.2, t_total=12.0, approach=4.0, lead_max=0.015, noise_mm=0.0, noise_hz=2.0):
        """lead_max: 손 변위가 '본 다리 끝의 이동' 보다 이만큼 넘게 앞서가지 않음 (가정 15 mm) — 로봇이 안 따라오면 사람도 손을 더 내밀지 않는다고 봄.
        없으면 막힌 동안 손 변위가 끝없이 쌓여 원본 teleop 목표가 늘 최대 속도로 벽을 밀었음 (2026-11-14)."""
        self.aim, self.kp, self.v_max, self.approach = np.asarray(aim, float), float(kp), float(v_max), float(approach)
        self.lead_max, self.tip0 = lead_max, None
        self.n = int(round(t_total * FPS))
        self.nd = max(int(round(delay * FPS)), 0)
        self.buf = []
        self.d = np.zeros(3)
        self.noise = np.zeros((self.n, 3))
        if noise_mm > 0:
            rng = np.random.default_rng(seed + 77)
            w = rng.normal(size=(self.n + 200, 3))
            al = 1.0 - np.exp(-2 * np.pi * noise_hz / FPS)
            y = np.zeros_like(w)
            for i in range(1, len(w)):
                y[i] = y[i - 1] + al * (w[i] - y[i - 1])
            y = y[200:]
            self.noise = y / y.std(0) * (noise_mm / 1000.0)

    def step(self, tip_rel):
        """tip_rel: 지금의 실제 다리 끝 (구멍 입구 기준). 반환: 손 변위."""
        k = len(self.buf)
        self.buf.append(np.asarray(tip_rel, float) + self.noise[min(k, self.n - 1)])
        seen = self.buf[max(k - self.nd, 0)]
        goal = self.aim.copy()
        goal[2] = min(goal[2] + self.approach * np.hypot(*(seen[:2] - self.aim[:2])), max(seen[2], goal[2]))   # 올라가지는 않음
        v = self.kp * (goal - seen)
        s = np.linalg.norm(v)
        if s > self.v_max:
            v = v * (self.v_max / s)
        self.d = self.d + v / FPS
        if self.tip0 is None:
            self.tip0 = seen.copy()
        if self.lead_max is not None:
            lead = self.d - (seen - self.tip0)
            n = np.linalg.norm(lead)
            if n > self.lead_max:
                self.d = (seen - self.tip0) + lead * (self.lead_max / n)
        return self.d.copy()


class WristCamera:
    """손목 카메라를 '다리 끝 − 구멍' 의 수평 상대 위치 센서로 흉내 (2026-11-14, 사용자 질문 '손목에 카메라를 달면'). 영상 처리는 없음 —
    시뮬 참값에 아래 오차를 입힌 값을 30 Hz 로 낸다. 실제 카메라의 검출 실패·조명·초점은 넣지 않음.
    sigma_mm: 프레임마다 독립인 잡음 (축별 표준편차), bias_mm: 에피소드 내내 고정인 치우침 크기 (방향은 seed 로 무작위 — 눈금·보정 오차),
    delay: 측정이 늦게 오는 프레임 수, occl_mm: 다리 끝이 입구 위 이 높이보다 낮으면 다리가 구멍을 가려 측정 없음,
    axes: 'both' = 수평 두 축 다 (직각 방향 카메라 2 대 — 예: 오른·왼 손목), 'tangential' = 오른 손목 1 대: 카메라 축 (팔 base → 구멍 방향) 에
          수직인 수평 성분만 보임 (카메라 축 방향 성분은 측정 없음)."""

    def __init__(self, seed, view_dir_xy, sigma_mm=0.5, bias_mm=0.0, delay=2, occl_mm=5.0, axes="both"):
        assert axes in ("both", "tangential")
        self.rng = np.random.default_rng(seed + 7_000_000)
        ang = self.rng.uniform(-np.pi, np.pi)
        self.bias = bias_mm / 1000.0 * np.array([np.cos(ang), np.sin(ang)])
        self.sigma, self.delay, self.occl, self.axes = sigma_mm / 1000.0, int(delay), occl_mm / 1000.0, axes
        n = np.asarray(view_dir_xy, float)[:2]
        n = n / np.linalg.norm(n)
        self.t_hat = np.array([-n[1], n[0]])           # 카메라 축에 수직인 수평 방향 (한 대일 때 보이는 축)
        self.buf, self.n_meas, self.n_occl = [], 0, 0

    def push(self, r_true_xy, a_true, kin_rel_xy):
        """이번 프레임의 참값 (다리 끝 − 구멍 xy, 입구 위 높이) 과 같은 순간의 기구학 값을 넣고, delay 프레임 전의 (측정, 기구학 값) 을 돌려줌.
        가려졌거나 아직 측정이 없으면 None."""
        z = None if a_true < self.occl else np.asarray(r_true_xy, float) + self.bias + self.sigma * self.rng.standard_normal(2)
        self.buf.append((z, np.asarray(kin_rel_xy, float).copy()))
        if len(self.buf) <= self.delay:
            return None
        z, kin = self.buf[-1 - self.delay]
        if z is None:
            self.n_occl += 1
            return None
        self.n_meas += 1
        return z, kin


class InsertExecutor:
    """'사람 손 위치 변위' → piper_teleop ArmTeleop(원본) → 오른팔. 왼팔은 처음 누른 자세 유지. 시뮬 시간 모드 전용."""

    SETTLE_SEC = 1.5
    FB_TAU = 1.0        # s, tip_feedback 의 다리 끝 보정 시정수

    def __init__(self, sim, seed, env_kw, funnel=None, axis_err=(0.0, 0.0), tip_feedback=False, camera=None, servo_comp=None, tracker=None, disturb=None):
        """funnel: None 또는 FunnelCommandFilter 인자 dict. axis_err: 깔때기 중심(추정 구멍 축)의 오차 xy (m) — 참값에 더함.
        tip_feedback: False = 다리 끝 위치를 쥘 때 한 번 재고 그 뒤로는 명령 관절각에서 계산 (다리가 손에 고정이라는 가정).
                      True = 매 프레임(30 Hz) 실제 다리 끝을 재서 그 차이의 느린 평균(FB_TAU)으로 보정 (시뮬 참값 — 실기는 다리 끝과 구멍을
                      함께 보는 카메라가 필요). 이때 axis_err 는 '구멍 − 다리 끝' 상대 측정의 오차로 읽으면 됨.
        camera: None 또는 dict — WristCamera 인자 (sigma_mm, bias_mm, delay, occl_mm, axes) + 추정기 선택:
            tau (s, 기본 0.3): 보정값의 저역 통과 시정수,
            ref ('meas' 기본 | 'cmd'): 측정과 견줄 기구학 다리 끝을 실제 관절각 / 명령 관절각 어느 쪽에서 계산할지.
                'meas' = 필터가 보는 다리 끝이 '본 다리 끝 − 본 구멍 + (명령과 실제 관절각의 기구학 차이)' 가 됨: 구멍 위치 오차·손 안 다리 위치 오차가
                         지워지고, 팔이 명령을 따라잡으면 다리 끝이 갈 곳을 본다. 서보 지연과 무관해 빨리 따라가도 벽을 넘지 않지만
                         서보 정상 오차 (명령대로 안 가는 만큼) 는 못 고침. δ 값 자체는 쥘 때의 서보 오차가 섞여 있어 구멍 오차와 같지 않음.
                'cmd'  = 필터가 보는 다리 끝 = 본 다리 끝 (서보 정상 오차까지 보정) 이지만 지연도 같이 들어감 (tip_feedback 과 같은 꼴).
                         val 앞 12 seed 탐색: 이상적 카메라에서도 6–7 / 12 (손 안 미끄러짐 7–9 mm) — 'meas' 는 10–12 / 12. 평가는 'meas'.
            깔때기 장벽의 다리 끝 보정 δ (funnel.set_tip_bias) 의 수평 성분을 [측정 − (기구학 다리 끝 − 깔때기 중심)] 쪽으로 옮긴다.
            즉 깔때기는 '카메라가 본 구멍' 을 중심으로 서고, axis_err (처음 아는 구멍 위치의 오차) 는 카메라가 보이는 축에서 지워진다.
        servo_comp: None 또는 dict — servo_comp.EncoderCompensator 인자 (joints, ki, lim_deg, delay, noise_deg). 오른팔이 서보로 보내는 값에
            엔코더 기준 적분 보정을 더한다 (필터 유무와 무관). 자리 잡는 동안 (SETTLE_SEC) 부터 켜므로 쥔 뒤 다리 끝을 잴 때 정지 오차가 이미 줄어 있다.
        tracker: None (기본) = 손 변위를 그대로 teleop 에 넘김 (추적 오차 없음). virtual_realsense.VirtualHandInput 을 주면 손 변위만큼 가상 손을 옮겨 그리고
            원본 HumanTracker 가 추적한 손바닥 위치를 teleop 에 넘긴다 (손 방향·그립은 고정). 추적이 끊긴 프레임은 hand_valid=False 로 넘어가
            원본 teleop 의 끊김 처리 (0.3 s 넘으면 정지, 1 s 넘으면 추종 해제) 가 그대로 돈다.
        disturb: None (기본) 또는 dict — track_disturb.G1TrackDisturb 인자 (scale, rot, ramp …). 실제 로봇 (G1) 에서 잰 '명령 vs 실제' 손끝 어긋남 기록을
            오른팔 서보 목표에 더한다 (엔코더에는 보이고 명령에는 안 보임). 자리 잡기 (SETTLE_SEC) 시작부터 재생 → 쥔 뒤 다리 끝을 잴 때의 어긋남은 보정에 들어감."""
        up = load()
        self.T = teleop_setup(up)
        self.K = mj_kin.make(up)
        self.sim, self.funnel, self.tip_feedback = sim, None, bool(tip_feedback)
        self.tracker = tracker
        if tracker is not None:
            tracker.reset(seed)
        self.cam = None
        init = init_insert_episode(sim, self.K, up, np.random.default_rng(seed), **env_kw)
        self.ok = "fail" not in init
        if not self.ok:
            self.reason = init["fail"]
            return
        self.init, self.hole = init, init["hole"]
        opts = types.SimpleNamespace(pos_scale=1.0, rot_mode="yaw", adaptive=False, grip_mode="binary", grip_follow=True,
                                     mirror=np.eye(3), mapping="camera", twist_boost=False, abs_origin=np.array([0, 0, 0.3]), dry_run=False)
        self.tele, self.arms = _new_teleops(up, self.T, sim, self.K, init["q0"], opts, init["grip0"])
        for a in ARMS:
            self.tele[a].arm_len_fn = None
            st = self._human(0, np.zeros(3)) if a == "R" else self._state(0, np.zeros(3))
            n_wait = 0
            while a == "R" and tracker is not None and not st.hand_valid and n_wait < 30:      # 사람도 손이 잡힌 뒤에 추종을 켬 — 최대 1 s 기다림
                st, n_wait = self._human(0, np.zeros(3)), n_wait + 1
            self.tele[a].engage(st)
        self.ok = all(self.tele[a].engaged for a in ARMS)
        if not self.ok:
            self.reason = "engage fail: " + " / ".join(str(self.tele[a].warn) for a in ARMS)
            return
        self.comp = None
        if servo_comp is not None:
            from casil.teleop_sim.servo_comp import EncoderCompensator
            self.comp = EncoderCompensator(dt=self.arms["R"].command_dt, seed=seed, q_min=self.K.JOINT_MIN, q_max=self.K.JOINT_MAX, **servo_comp)
            self.arms["R"].send_comp = self.comp
        self.k, self.next_tick = 0, sim.time
        self.dist = None
        if disturb is not None:
            from casil.teleop_sim.track_disturb import G1TrackDisturb
            self.dist, self.t_dist0 = G1TrackDisturb(seed, **disturb), sim.time
        for _ in range(int(self.SETTLE_SEC * FPS)):     # 서보 적분·손 안 다리가 자리 잡을 때까지 제자리 (처음 1 s 동안 TCP 가 6 mm 올라옴, 2026-11-14)
            self.step(np.zeros(3))
        # 다리 끝·다리 축을 '명령한' 툴 좌표 기준으로 잼 (쥔 뒤 한 번 보정하는 것에 해당 — 이때의 서보 정상 오차까지 들어감)
        tip, ax, _ = sim.leg_pose()
        Tc = self.K.fk(self.arms["R"].q_cmd, mj_kin.TCP_OFFSET)
        self.o_tip = Tc[:3, :3].T @ (tip - sim.base["R"] - Tc[:3, 3])
        self.axis_tool = Tc[:3, :3].T @ ax
        self.o_tip_meas0 = tip_offset_tool(sim)                      # 손 안 미끄러짐 기록용 (실제 툴 좌표 기준)
        self.delta = np.zeros(3)
        self.cam = None
        if funnel is not None:
            from casil.teleop_sim.funnel_filter import FunnelCommandFilter
            kw = dict(funnel)
            kind = kw.pop("kind", None)          # None (기본) = 우리 필터. 'bloom' = bloom_baseline.BloomBaselineFilter (Bloom 외 2026 형 기준선, 2026-11-15)
            gov = kw.pop("gov", None)            # None (기본) = 기존 동작. dict = speed_governor.SpeedGovernor 인자 (구멍 근처 속도 제한, 2026-11-17)
            att = kw.pop("attract", None)        # None (기본) = 기존 동작. dict = attract_filter.AttractFilter 인자 (카메라 끌어당김 비교 대상, 2026-11-18)
            if kind == "bloom":
                from casil.teleop_sim.bloom_baseline import BloomBaselineFilter
                self.funnel = BloomBaselineFilter(self.K, mj_kin.TCP_OFFSET, dt=self.arms["R"].command_dt, **kw)
            else:
                assert kind is None, kind
                self.funnel = FunnelCommandFilter(self.K, mj_kin.TCP_OFFSET, **kw)
            if att is not None:
                from casil.teleop_sim.attract_filter import AttractFilter
                self.funnel = AttractFilter(self.funnel, dt=self.arms["R"].command_dt, **att)
            if gov is not None:
                from casil.teleop_sim.speed_governor import SpeedGovernor
                self.funnel = SpeedGovernor(self.funnel, dt=self.arms["R"].command_dt, **gov)
            c = self.hole - sim.base["R"]
            self.funnel.set_task(c[:2] + np.asarray(axis_err, float), c[2], self.o_tip, self.axis_tool)
            self.arms["R"].cmd_filter = self.funnel
            if camera is not None:
                kw = dict(camera)
                self.cam_tau, self.cam_ref = float(kw.pop("tau", 0.3)), kw.pop("ref", "meas")
                assert self.cam_ref in ("meas", "cmd")
                self.cam = WristCamera(seed, c[:2], **kw)       # 카메라 축 = 오른팔 base → 구멍 (옆 잡기의 접근 방향)

    @staticmethod
    def _state(k, dpalm):
        return HumanState(t=k / FPS, hand_valid=True, palm=PALM0 + dpalm, R_hand=np.eye(3), grip_ratio=0.0)

    def _human(self, k, dpalm):
        return self._state(k, dpalm) if self.tracker is None else self.tracker.state(k, dpalm)

    def tip_kin(self, q):
        """funnel.tip(q) 와 같은 값 (보정 없는 기구학 다리 끝) 을 메인 스레드의 기구학 self.K 로 계산. 실시간 모드에서는 필터가 팔 스레드에서
        자기 기구학 객체를 쓰므로 (mj_kin 은 MjData 하나를 공유 — 두 스레드가 같이 쓰면 값이 섞임) 메인 스레드 쪽 계산은 이것으로."""
        T = self.K.fk(q, mj_kin.TCP_OFFSET)
        return T[:3, 3] + T[:3, :3] @ self.funnel.o

    def step(self, dpalm):
        """한 프레임 (30 Hz): 손 입력 → teleop 목표 (frame) → 시뮬 시간으로 1/30 s 진행 (advance). 실시간 모드는 frame 만 부르고 진행은 스레드가."""
        self.frame(dpalm)
        self.advance()

    def frame(self, dpalm):
        sim, arm = self.sim, self.arms["R"]
        self.tele["R"].step(self._human(self.k, np.asarray(dpalm, float)))
        if self.funnel is not None and self.tip_feedback:
            # 다리 끝 보정 δ: (실제 다리 끝 − 명령 상태의 기구학 다리 끝) 의 느린 평균 (시정수 FB_TAU). 빠르면 서보 지연까지 들어가 벽을 넘음
            err = (sim.leg_pose()[0] - sim.base["R"]) - self.tip_kin(arm.q_cmd)
            self.delta = self.delta + min(1.0, 1.0 / (FPS * self.FB_TAU)) * (err - self.delta)
            self.funnel.set_tip_bias(self.delta)
        if self.cam is not None:
            tip, hole = sim.leg_pose()[0], sim.hole_world(sim.hole_R)
            q_ref = arm.q_cmd if self.cam_ref == "cmd" else sim.q("R")
            got = self.cam.push((tip - hole)[:2], float(tip[2] - hole[2]), self.tip_kin(q_ref)[:2] - self.funnel.c_xy)
            if got is not None:
                z, kin = got
                err = (z - kin) - self.delta[:2]
                if self.cam.axes == "tangential":
                    err = (err @ self.cam.t_hat) * self.cam.t_hat
                self.delta[:2] = self.delta[:2] + min(1.0, 1.0 / (FPS * self.cam_tau)) * err
                self.funnel.set_tip_bias(self.delta)
        self.k += 1

    def advance(self):
        sim, arm = self.sim, self.arms["R"]
        while sim.time < self.k / FPS - 1e-9:
            if sim.time >= self.next_tick - 1e-9:
                if self.dist is not None:
                    sim.q_bias["R"] = self.dist.bias(sim.time - self.t_dist0, sim.q("R"), self.K, mj_kin.TCP_OFFSET)
                for a in ARMS:
                    self.arms[a].tick()
                self.next_tick += arm.command_dt
            sim.step(1)


SUCCESS = dict(max_tilt_deg=10.0, max_top_moved_mm=10.0)       # 조이기 평가와 같은 기준 + 맞물림


def rollout_insert(sim, seed, env_kw, aim_xy=(0.0, 0.0), depth=0.006, op_kw=None, funnel=None, axis_err=(0.0, 0.0), tip_feedback=False, record=False,
                   ex_out=None, camera=None, servo_comp=None, tracker=None, realtime=None, operator=None, disturb=None):
    """한 에피소드. aim_xy: 조작자 조준점의 옆 오차 (실제 구멍 축 기준, m), depth: 조준 깊이 (입구 아래, m).
    realtime: None (기본) = 시뮬 시간 (기존). dict 를 주면 벽시계 실시간 (2026-11-15): 자리 잡기 (SETTLE_SEC) 까지는 시뮬 시간으로 같게 한 뒤
        양팔을 rt_hooks.HookedMujocoPiperArm 으로 바꿔 100 Hz 스레드로 돌리고 (필터·보정은 그 스레드 안), 물리는 벽시계 스레드, 조작자·teleop 은
        이 함수가 30 Hz 벽시계로 돈다. dict 키: chunk (물리 한 번에 진행할 스텝, 기본 2), switch_ms (파이썬 스레드 전환 간격, 기본 그대로),
        budget_ms (필터 계산 예산, 기본 5), log_out (리스트를 주면 팔별 주기 기록을 담아 줌).
        필터는 팔 스레드용 기구학 객체를 따로 받는다 (mj_kin 이 MjData 를 공유하므로).
    성공 = 끝에서 나사 맞물림 · 손상 없음 · 다리 기울기 < 10° · 상판 이동 < 10 mm.
    ex_out: 리스트를 주면 실행기 (InsertExecutor) 를 거기에 담아 돌려줌 — 꽂은 뒤 조이기로 이어받을 때 끝 명령 관절각을 읽는 용도.
    camera: InsertExecutor 의 camera (손목 카메라 흉내로 깔때기 중심 보정). funnel 이 있을 때만.
    servo_comp: InsertExecutor 의 servo_comp (엔코더 기준 서보 보정). tracker: InsertExecutor 의 tracker (가상 카메라 손 추적)."""
    ex = InsertExecutor(sim, seed, env_kw, funnel=funnel, axis_err=axis_err, tip_feedback=tip_feedback, camera=camera, servo_comp=servo_comp, tracker=tracker,
                        disturb=disturb)
    if ex_out is not None:
        ex_out.append(ex)
    if not ex.ok:
        return dict(ok=False, reason=ex.reason, success=False, seed=int(seed)), None
    th, hole = sim.threads[0], ex.hole
    tip, ax, _ = sim.leg_pose()
    start = tip - hole
    aim3 = np.array([aim_xy[0], aim_xy[1], -depth])
    # operator: None = 합성 조작자 (VisualOperator, 기존). 함수 (seed, aim3) → 조작자 를 주면 그것을 씀 (human_operator.ReplayOperator 등, 2026-11-16)
    op = VisualOperator(seed, aim3, **(op_kw or {})) if operator is None else operator(seed, aim3)
    keys = ("t", "tip", "tilt", "engaged", "f_axial", "depth", "f_contact", "tcp", "hole", "qR", "cmdR", "tgtR")
    rec = {k: [] for k in keys}
    o_tip0 = ex.o_tip_meas0.copy()
    t_start = sim.time
    rt = _RealtimeRun(ex, realtime) if realtime is not None else None
    try:
        for k in range(op.n):
            if rt is None:
                ex.step(op.step(tip - sim.hole_world(sim.hole_R)))
            else:
                rt.wait_frame(k)
                ex.frame(op.step(tip - sim.hole_world(sim.hole_R)))
            with sim.lock:                             # 실시간: 이 프레임의 기록은 한 물리 상태에서 (시뮬 시간에서는 영향 없음)
                tip, ax, _ = sim.leg_pose()
                st = th.last
                rec["t"].append(sim.time); rec["tip"].append(tip - sim.hole_world(sim.hole_R)); rec["tilt"].append(np.degrees(np.arccos(np.clip(ax[2], -1, 1))))
                rec["engaged"].append(bool(st.get("engaged", False))); rec["f_axial"].append(float(st.get("f_axial", 0.0))); rec["depth"].append(float(st.get("depth", np.nan)))
                rec["f_contact"].append(leg_top_force(sim)); rec["tcp"].append(sim.tcp_world("R")[0]); rec["hole"].append(sim.hole_world(sim.hole_R))
                rec["qR"].append(sim.q("R")); q_cmd = ex.arms["R"].q_cmd; rec["cmdR"].append(q_cmd)
                rec["tgtR"].append(ex.arms["R"].q_target.copy())     # 필터 앞 teleop 목표 (사람 원 명령 — 행동 라벨 비교용, 2026-11-18)
                if ex.funnel is not None:                      # 명령 상태의 기구학 다리 끝 (구멍 입구 기준) — 실제 다리 끝과 견주는 용도
                    rec.setdefault("tip_cmd", []).append(ex.tip_kin(q_cmd) + sim.base["R"] - sim.hole_world(sim.hole_R))
    finally:
        if rt is not None:
            rt.stop()
    R = {k: np.asarray(v) for k, v in rec.items()}
    lat = np.hypot(R["tip"][:, 0], R["tip"][:, 1])
    hole_now = sim.hole_world(sim.hole_R)
    engaged = bool(th.engaged)
    out = dict(ok=True, seed=int(seed), engaged=engaged, t_engage=None if th.t_engaged is None else float(th.t_engaged - sim.t0 - t_start),
               damaged=bool(th.damaged), tilt_deg=float(R["tilt"][-1]), tilt_deg_max=float(R["tilt"].max()),
               top_moved_mm=float(1000 * np.linalg.norm(hole_now[:2] - hole[:2])),
               start_lat_mm=float(1000 * np.hypot(start[0], start[1])), start_h_mm=float(1000 * start[2]), start_tilt_deg=float(R["tilt"][0]),
               tip_lat_mm_end=float(1000 * lat[-1]), tip_h_mm_end=float(1000 * R["tip"][-1, 2]), tip_h_mm_min=float(1000 * R["tip"][:, 2].min()),
               f_contact_max=float(R["f_contact"].max()), f_axial_max=float(np.abs(R["f_axial"]).max()),
               slip_mm=float(1000 * np.linalg.norm(tip_offset_tool(sim) - o_tip0)),
               teleop_engaged=bool(ex.tele["R"].engaged), warn=str(ex.tele["R"].warn or ""))
    # 다리 끝이 처음 입구 높이 + 2 mm 아래로 내려온 순간의 옆 어긋남 (실제 다리 끝 — 입구에 닿을 때 얼마나 맞았는가)
    low = np.flatnonzero(R["tip"][:, 2] < 0.002)
    out["tip_lat_mm_at_mouth"] = float(1000 * lat[low[0]]) if len(low) else None
    if "tip_cmd" in R:
        # 오차 분해 (mm, 참 구멍 축 기준 수평 벡터, 2026-11-15 오차 예산 평가용):
        #   tip = 실제 다리 끝, tip_cmd = 명령 상태의 기구학 다리 끝, axis_err = 깔때기 중심 (추정 구멍 축) 의 오차.
        #   tip − tip_cmd = 서보 추종 오차 + 손 안 미끄러짐, tip_cmd − axis_err = 추정 축 기준 명령 끝점 (깔때기 관 안이면 |·| ≤ 명령 관 반경)
        # 두 순간: 'h2' = 실제 다리 끝이 처음 입구 위 2 mm 아래로 온 때 (tip_lat_mm_at_mouth 와 같은 순간),
        #          'h0' = 처음 입구 높이 + 0.3 mm 아래로 온 때 (다리 끝 아랫면이 입구 면에 닿는 순간 — 여기서 옆 어긋남 ≤ 틈 + 모따기 여야 들어감)
        for key, zc in (("mouth_mm", 0.002), ("mouth0_mm", 0.0003)):
            idx = np.flatnonzero(R["tip"][:, 2] < zc)
            if len(idx):
                i0 = idx[0]
                out[key] = dict(tip=[float(1000 * v) for v in R["tip"][i0, :2]], tip_cmd=[float(1000 * v) for v in R["tip_cmd"][i0, :2]],
                                cmd_h=float(1000 * R["tip_cmd"][i0, 2]), axis_err=[float(1000 * v) for v in axis_err], t=float(R["t"][i0] - t_start))
    out["success"] = bool(engaged and not out["damaged"] and out["tilt_deg"] < SUCCESS["max_tilt_deg"] and out["top_moved_mm"] < SUCCESS["max_top_moved_mm"])
    # 명령–실제 관절각 차이 (엔코더로 보이는 것, 관절별) — 다리 끝이 입구 위에 있는 동안 (닿기 전) 의 중앙값·최대
    air = R["tip"][:, 2] > 0.002
    if air.any():
        qe = np.degrees(np.abs(R["cmdR"][air] - R["qR"][air]))
        out["q_err_deg_med"], out["q_err_deg_max"] = [float(v) for v in np.median(qe, 0)], [float(v) for v in qe.max(0)]
        if "tip_cmd" in R:      # 명령 상태의 기구학 다리 끝과 실제 다리 끝의 옆 차이 (쥔 뒤 잰 시점의 차이를 0 으로 본 값)
            de = 1000 * np.hypot(*(R["tip_cmd"][air, :2] - R["tip"][air, :2]).T)
            out["tip_cmd_err_mm_med"], out["tip_cmd_err_mm_max"] = float(np.median(de)), float(de.max())
    # 명령 관절의 기구학 TCP 와 실제 TCP 의 거리 (mm) — 실제로 생긴 '명령 vs 실제' 어긋남 (G1 에서 잰 값과 견주는 용도, 2026-11-18)
    tcp_cmd = np.array([ex.K.fk(qc, mj_kin.TCP_OFFSET)[:3, 3] for qc in R["cmdR"]]) + sim.base["R"]
    g = 1000 * np.linalg.norm(tcp_cmd - R["tcp"], axis=1)
    out["tcp_gap_mm_med"], out["tcp_gap_mm_p90"] = float(np.median(g)), float(np.percentile(g, 90))
    if ex.dist is not None:
        out["disturb"] = ex.dist.summary()
    if ex.comp is not None:
        out["servo_comp"] = ex.comp.summary()
    if ex.tracker is not None:
        out["tracker"] = ex.tracker.summary()
    if ex.funnel is not None:
        out["funnel"] = ex.funnel.summary()
        # 실제 다리 끝의 깔때기 여유 (참 구멍 축 기준, 입구 위에 있는 동안의 최소) — 명령이 아니라 실물이 깔때기 안에 있었는가
        up_ = R["tip"][:, 2] > 0.0
        # 원래 깔때기 F (radius_nominal) 기준 — 축소 깔때기 (eps_mm) 를 쓸 때 명령에 건 반경이 아니라 F 에 대해 잰다 (eps 0 이면 같은 값)
        out["tip_margin_true_mm_min"] = float(1000 * np.min([ex.funnel.radius_nominal(a)[0] - d for a, d in zip(R["tip"][up_, 2], lat[up_])])) if up_.any() else None
        # 같은 값을 입구 바로 위 4 mm 구간에서만: 전체 최소는 움직이기 시작할 때의 서보 지연 (깔때기 꺾이는 높이 25 mm 근처, 수 mm–십수 mm) 이 정하므로
        # 꽂히느냐를 가르는 입구 근처는 따로 본다 (2026-11-14 서보 보정 진단)
        low_ = up_ & (R["tip"][:, 2] <= 0.004)
        if low_.any() and "tip_cmd" in R:
            # 같은 구간 (입구 위 0–4 mm) 의 3 차원 |실제 − 명령| 다리 끝 차이 최대 (mm) — 축소 깔때기 명제가 요구하는 ε 는 한 순간이 아니라 이 구간 전체의 상한
            out["tip_cmd_err3_mm_max_low"] = float(1000 * np.max(np.linalg.norm(R["tip"][low_] - R["tip_cmd"][low_], axis=1)))
        out["tip_margin_true_mm_min_low"] = float(1000 * np.min([ex.funnel.radius_nominal(a)[0] - d for a, d in zip(R["tip"][low_, 2], lat[low_])])) if low_.any() else None
    if ex.cam is not None:
        out["camera"] = dict(n_meas=int(ex.cam.n_meas), n_occl=int(ex.cam.n_occl), delta_xy_mm_end=[float(1000 * v) for v in ex.delta[:2]],
                             bias_mm=float(1000 * np.linalg.norm(ex.cam.bias)), ref=ex.cam_ref, tau=ex.cam_tau)
    if rt is not None:
        out["realtime"] = rt.summary()
    if record and ex.funnel is not None:
        R["trace"] = ex.funnel.trace()
    return out, (R if record else None)


class _RealtimeRun:
    """rollout_insert(realtime=...) 의 스레드 관리: 양팔 → HookedMujocoPiperArm (같은 상태 이어받음), 물리 → RealtimePhysics, 프레임 시각 맞추기."""

    def __init__(self, ex, cfg):
        import sys
        import time
        from casil.teleop_sim import rt_hooks
        cfg = dict(cfg or {})
        self.time, self.sim, self.ex = time, ex.sim, ex
        self.log_out = cfg.get("log_out")
        self.old_switch = sys.getswitchinterval()
        if cfg.get("switch_ms") is not None:
            sys.setswitchinterval(cfg["switch_ms"] / 1000.0)
        if ex.funnel is not None:
            ex.funnel.kin = mj_kin.make(load())                               # 팔 스레드 전용 기구학 (같은 모델, 다른 MjData)
        for a in ARMS:
            rt_hooks.to_realtime(ex.arms[a], log=True, budget_ms=cfg.get("budget_ms", 5.0))
        self.phys = rt_hooks.RealtimePhysics(self.sim, chunk=cfg.get("chunk", 2))
        self.phys.start()
        for a in ARMS:
            rt_hooks.start_from_current(ex.arms[a])
        self.t0 = time.perf_counter()
        self.late, self.frame_ms, self._f0 = [], [], None

    def wait_frame(self, k):
        """k 번째 프레임 시각 (t0 + k/FPS) 까지 기다림. 늦었으면 바로 (늦은 만큼 기록)."""
        now = self.time.perf_counter()
        if self._f0 is not None:
            self.frame_ms.append(1000 * (now - self._f0))
        target = self.t0 + k / FPS
        if now < target:
            self.time.sleep(target - now)
        self.late.append(max(0.0, now - target))
        self._f0 = self.time.perf_counter()

    def stop(self):
        import sys
        self.sim_minus_wall = float(self.sim.time - self.phys.s0 - (self.time.perf_counter() - self.phys.t0))   # 물리가 벽시계보다 뒤처진 양 (음수 = 늦음)
        self.switch_used = sys.getswitchinterval()
        for a in ARMS:
            self.ex.arms[a].stop()
        self.phys.stop()
        sys.setswitchinterval(self.old_switch)
        if self.log_out is not None:
            self.log_out.append({a: self.ex.arms[a].log_arrays() for a in ARMS})

    def summary(self):
        late = np.array(self.late) if self.late else np.zeros(1)
        fm = np.array(self.frame_ms) if self.frame_ms else np.zeros(1)
        return dict(arms={a: self.ex.arms[a].timing_summary() for a in ARMS}, physics=self.phys.summary(),
                    frame_late_ms_p99=float(1000 * np.percentile(late, 99)), frame_late_ms_max=float(1000 * late.max()),
                    frame_work_ms_med=float(np.median(fm)), frame_work_ms_p99=float(np.percentile(fm, 99)),
                    sim_minus_wall_end_s=self.sim_minus_wall, switch_interval_s=float(self.switch_used))
