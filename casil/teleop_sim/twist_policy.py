"""학습한 조이기 정책 실행 — 시뮬 시간 평가 + 벽시계 실시간 실험 (exp007).

공통: 초기조건 = replay.init_episode (시연 생성과 같은 함수, 같은 seed → 같은 상판·집기 높이·툴 기준·다리 회전).
정책 출력: 다음 chunk 프레임의 Δq(6) + 그리퍼(1). 실행 목표 q_target = (추론에 쓴 관측 시점의 측정 관절) + Δq_k.
안전층 (원본 piper_teleop 재사용): pose_problem(바닥·base 근접 자세 거부) → 직전 목표 유지, 관절 한계 clip,
  StreamingArm 관절 속도 제한(60°/s, 모든 관절 같은 비율). 왼팔은 시작 자세(상판 누르기) 유지 — 정책 대상 아님 (v1).
성공 = 완전 체결(tight) · 손상 없음 · 다리 기울기 < 10° · 상판 이동 < 10 mm, 제한 시간 안.

실시간 모드 스레드:
  물리: 벽시계에 맞춰 1 ms 스텝 (2 ms 마다 2 스텝 묶음) · 팔: 원본 StreamingArm._loop (100 Hz, start()) ·
  정책: 관측 30 Hz, 추론은 별도 스레드 (끝나는 대로 최신 chunk 교체, chunk 안의 행동은 '관측 시각 + k/30 s' 에 해당하는 것을 씀 → 추론 지연만큼 앞부분 건너뜀)
"""
from __future__ import annotations

import threading
import time

import numpy as np
import torch

from casil.policies.skill_arch import build_model
from casil.teleop_sim import mj_kin
from casil.teleop_sim.replay import FPS, StatTwist, init_episode, teleop_setup
from casil.teleop_sim.scene import ARMS, DualPiperSim
from casil.teleop_sim.sim_arm import MujocoPiperArm
from casil.teleop_sim.twist_dataset import obs_from
from casil.teleop_sim.upstream import load

SUCCESS = dict(max_tilt_deg=10.0, max_top_moved_mm=10.0)


class Policy:
    def __init__(self, ckpt, device="cpu", ddim_steps=None, execute=8):
        z = torch.load(ckpt, map_location=device, weights_only=False)
        self.cfg = dict(z["cfg"])
        if ddim_steps is not None:
            self.cfg["ddim_steps"] = ddim_steps
        self.st = {k: np.asarray(v, np.float32) for k, v in z["stats"].items()}
        # cfg["impl"] == "insert_arch": 꽂기 정책 구조 비교용 ACT / Diffusion Policy (casil/policies/insert_arch.py, 2026-11-18).
        # impl 없음 = 예전 체크포인트 (skill_arch 의 mlp / diffusion) 그대로.
        self.impl = self.cfg.get("impl")
        if self.impl == "insert_arch":
            from casil.policies.insert_arch import build_model as build_insert
            self.model = build_insert(self.cfg).to(device)
        else:
            self.model = build_model(self.cfg, self.cfg["obs_dim"], self.cfg["act_dim"]).to(device)
        self.model.load_state_dict(z["model"])
        if self.cfg.get("arch") == "diffusion" and ddim_steps is not None:
            self.model.n_ddim = ddim_steps
        self.model.eval()
        self.dev, self.execute = device, execute
        self.hist, self.stride = self.cfg["hist"], self.cfg["stride"]
        self.gen = torch.Generator(device=device)

    def reset(self):
        self.buf = []
        self.gen.manual_seed(0)

    def push(self, o):
        self.buf.append(np.asarray(o, np.float32))

    def x(self):
        T = len(self.buf)
        idx = [max(T - 1 - k * self.stride, 0) for k in range(self.hist)]
        X = (np.stack([self.buf[i] for i in idx]) - self.st["o_mu"]) / self.st["o_sd"]
        return torch.tensor(X.reshape(1, -1), device=self.dev)

    @torch.no_grad()
    def predict(self, x=None):
        x = self.x() if x is None else x
        if self.impl == "insert_arch":          # act: z = 0, dp: DDIM (reset 때 seed 0 으로 맞춘 generator)
            y = self.model.predict(x, generator=self.gen)[0].cpu().numpy()
        elif self.cfg.get("arch") == "diffusion":
            y = self.model(x, generator=self.gen)[0].cpu().numpy()
        else:
            y = self.model(x)[0].cpu().numpy().reshape(self.cfg["chunk"], -1)
        return y * self.st["a_sd"] + self.st["a_mu"]


def _obs(sim):
    p, _ = sim.tcp_world("R")
    tip, ax, _ = sim.leg_pose()
    return obs_from(sim.q("R"), sim.gripper_opening("R"), sim.wrist_torque("R"), p, tip, ax, sim.hole_world(sim.hole_R))


def _setup(sim, seed, env_kw):
    up = load()
    T = teleop_setup(up)
    K = mj_kin.make(up)
    rt = StatTwist(seed, cycles=4)               # 초기조건(툴 기준 각)만 시연 생성과 같게 — 행동에는 쓰지 않음
    init = init_episode(sim, K, up, rt, np.random.default_rng(seed), **env_kw)
    if "fail" in init:
        return None
    spec = T.RobotSpec(name="PiPER-R", K=K, ready_deg=np.rad2deg(init["q0"]["R"]), zero_deg=np.zeros(6), tcp_offset=mj_kin.TCP_OFFSET,
                       engage_ok=lambda q: True)
    spec.ws_min = np.array([0.10, -0.40, 0.05]); spec.ws_max = np.array([0.55, 0.40, 0.55])
    arms = {a: MujocoPiperArm(sim, a, K) for a in ARMS}
    for a in ARMS:
        arms[a].set_gripper(0.0)
    return dict(T=T, K=K, spec=spec, init=init, arms=arms)


def _apply(arms, spec, T, K, q_base, a, last_ok):
    q = np.clip(q_base + a[:6], K.JOINT_MIN, K.JOINT_MAX)
    if T.pose_problem(spec, q):
        q = last_ok
        rejected = True
    else:
        rejected = False
    arms["R"].set_target(q)
    arms["R"].set_gripper(0.0 if a[6] < 0.5 else 1.0)
    return q, rejected


def _result(sim, hole0, t_tight, t_end, extra):
    th = sim.thread_best()
    tip, ax, _ = sim.leg_pose()
    tilt = float(np.degrees(np.arccos(np.clip(ax[2], -1, 1))))
    moved = float(1000 * np.linalg.norm(sim.hole_world(sim.hole_R)[:2] - hole0[:2]))
    tight = bool(th.get("tight", False))
    ok = tight and not th["damaged"] and tilt < SUCCESS["max_tilt_deg"] and moved < SUCCESS["max_top_moved_mm"]
    return dict(success=bool(ok), tight=tight, turns=float(th.get("turns", 0.0)), damaged=bool(th["damaged"]), leg_tilt_deg=tilt,
                top_moved_mm=moved, t_tight=t_tight, sec=t_end, **extra)


class _HandHist:
    """손 입력 이력 → hand_extra 관측 (마지막 잡기/놓기 변경 위치를 점진 갱신)."""

    def __init__(self):
        self.yaw, self.closed, self.frame = [0.0], [True], [0]
        self.last = 0                    # 마지막 변경이 일어난 이력 위치

    def add(self, y, c, f=None):
        """f: 프레임 번호 (실시간에서 건너뛴 프레임이 있으면 경과 시간 계산에 반영). None 이면 직전 + 1."""
        if bool(c) != self.closed[-1]:
            self.last = len(self.closed)
        self.yaw.append(float(y)); self.closed.append(bool(c)); self.frame.append(self.frame[-1] + 1 if f is None else int(f))

    def extra(self):
        return np.array([float(self.closed[-1]), self.yaw[-1] - self.yaw[self.last],
                         (self.frame[-1] - self.frame[self.last]) / FPS], np.float32)


def rollout_hand(policy: Policy, sim: DualPiperSim, seed, env_kw, max_sec=210.0, realtime=False, executor_kw=None):
    """손 수준 정책 (사람 자리): 정책 → (손 yaw, 잡기) → HandExecutor(piper_teleop) → Piper. realtime=True 면 벽시계 실시간.
    executor_kw: HandExecutor 선택 수정 (abs_height, recover). None = 기존 동작."""
    from casil.teleop_sim.replay import HandExecutor
    ex = HandExecutor(sim, seed, env_kw, realtime=realtime, **(executor_kw or {}))
    if not ex.ok:
        return dict(success=False, reason=getattr(ex, "reason", "engage fail"))
    hole0 = ex.hole
    policy.reset()
    H = _HandHist()
    obs = lambda: np.concatenate([_obs(sim), H.extra()])
    t_tight = None
    if not realtime:
        ex.step(0.0, True)
        chunk, j, base, infer_ms = None, 0, 0.0, []
        while sim.time < max_sec:
            policy.push(obs())
            if chunk is None or j >= policy.execute:
                t0 = time.perf_counter(); chunk = policy.predict(); infer_ms.append(1000 * (time.perf_counter() - t0))
                j, base = 0, H.yaw[-1]
            y, c = base + chunk[j, 0], chunk[j, 1] > 0.5
            ex.step(y, c); H.add(y, c); j += 1
            if t_tight is None and sim.threads[0].tight:
                t_tight = sim.time
            if (t_tight is not None and sim.time - t_tight > 0.5) or sim.thread_best()["damaged"]:
                break
        return _result(sim, hole0, t_tight, sim.time, dict(infer_ms_med=float(np.median(infer_ms)), mode="hand-simtime",
                                                           n_release=ex.n_release, n_reengage=ex.n_reengage,
                                                           **({"cbf": ex.cbf.summary()} if ex.cbf is not None else {})))

    # ---------------- 벽시계 실시간 ----------------
    stop = threading.Event()
    lag = []

    def physics():
        t0 = time.perf_counter(); s0 = sim.time
        while not stop.is_set():
            target = s0 + (time.perf_counter() - t0)
            n = int((target - sim.time) / sim.model.opt.timestep)
            if n > 0:
                sim.step(min(n, 20)); lag.append(target - sim.time)
            else:
                time.sleep(0.0005)

    for a in ARMS:
        ex.arms[a].start(ex.init["q0"][a])            # 원본 StreamingArm._loop (100 Hz)
    th_phys = threading.Thread(target=physics, daemon=True); th_phys.start()
    lock, ev = threading.Lock(), threading.Event()
    req, latest = {}, dict(chunk=None)
    infer_ms, ages = [], []

    def infer():
        while not stop.is_set():
            if not ev.wait(0.05):
                continue
            ev.clear()
            with lock:
                x, f0, base = req["x"], req["f"], req["base"]
            t0 = time.perf_counter(); c = policy.predict(x); infer_ms.append(1000 * (time.perf_counter() - t0))
            with lock:
                latest.update(chunk=c, f=f0, base=base)

    th_inf = threading.Thread(target=infer, daemon=True); th_inf.start()
    # 시간 기준 루프: 프레임 번호 f = 경과 벽시계 × 30 Hz. 늦으면 밀린 프레임을 건너뛰고 chunk 에서 현재 프레임의 행동을 씀
    # (이전: 반복마다 f += 1 → 반복이 느리면(≈13 Hz) 시간이 어긋난 채 누적, 2026-11-10 실시간 v0)
    y, c = 0.0, True
    periods, skipped, last_req_f = [], 0, -10 ** 9
    t_start = time.perf_counter(); t_prev = t_start; f_prev = -1
    try:
        while True:
            now = time.perf_counter()
            periods.append(now - t_prev); t_prev = now
            f = int((now - t_start) * FPS)
            skipped += max(0, f - f_prev - 1); f_prev = f
            policy.push(obs())
            if f - last_req_f >= policy.execute:
                with lock:
                    req.update(x=policy.x(), f=f, base=H.yaw[-1])
                ev.set(); last_req_f = f
            with lock:
                ch, f0, base = latest.get("chunk"), latest.get("f"), latest.get("base")
            if ch is not None:
                jj = f - f0
                ages.append(jj)
                if jj < len(ch):
                    y, c = base + ch[jj, 0], ch[jj, 1] > 0.5
            ex.step(y, c); H.add(y, c, f)
            if t_tight is None and sim.threads[0].tight:
                t_tight = sim.time
            if (t_tight is not None and sim.time - t_tight > 0.5) or sim.time > max_sec or sim.thread_best()["damaged"]:
                break
            time.sleep(max(0.0, t_start + (f + 1) / FPS - time.perf_counter()))
    finally:
        stop.set()
        for a in ARMS:
            ex.arms[a].stop()
        th_phys.join(1.0); th_inf.join(1.0)
    lag = np.array(lag) if lag else np.zeros(1)
    ages = np.array(ages) if ages else np.zeros(1)
    return _result(sim, hole0, t_tight, sim.time, dict(
        mode="hand-realtime", infer_ms_med=float(np.median(infer_ms)) if infer_ms else None,
        infer_ms_p95=float(np.percentile(infer_ms, 95)) if infer_ms else None, n_infer=len(infer_ms),
        loop_hz=float(len(periods) / max(time.perf_counter() - t_start, 1e-9)), loop_period_ms_p95=float(1000 * np.percentile(periods[1:] or [0], 95)),
        frames_skipped=int(skipped), physics_lag_ms_p95=float(1000 * np.percentile(lag, 95)),
        action_age_frames_med=float(np.median(ages)), action_age_frames_p95=float(np.percentile(ages, 95)),
        arm_cmd_gap_ms_max=float(1000 * ex.arms["R"].max_gap), wall_sec=time.perf_counter() - t_start))


def rollout_simtime(policy: Policy, sim: DualPiperSim, seed, env_kw, max_sec=90.0):
    S = _setup(sim, seed, env_kw)
    if S is None:
        return dict(success=False, reason="init fail")
    arms, spec, T, K, init = S["arms"], S["spec"], S["T"], S["K"], S["init"]
    for a in ARMS:
        arms[a].start_sim_time(init["q0"][a])
    policy.reset()
    hole0 = init["hole"]
    chunk, q_base, j = None, None, 0
    last_ok, n_rej, t_tight, infer_ms = init["q0"]["R"], 0, None, []
    next_tick, k = sim.time, 0
    while sim.time < max_sec:
        policy.push(_obs(sim))
        if chunk is None or j >= policy.execute:
            t0 = time.perf_counter(); chunk = policy.predict(); infer_ms.append(1000 * (time.perf_counter() - t0))
            q_base, j = sim.q("R"), 0
        last_ok, rej = _apply(arms, spec, T, K, q_base, chunk[j], last_ok); n_rej += rej; j += 1
        k += 1
        while sim.time < k / FPS - 1e-9:
            if sim.time >= next_tick - 1e-9:
                for a in ARMS:
                    arms[a].tick()
                next_tick += arms["R"].command_dt
            sim.step(1)
        if t_tight is None and sim.threads[0].tight:
            t_tight = sim.time
        if t_tight is not None and sim.time - t_tight > 0.5:
            break
        if sim.thread_best()["damaged"]:
            break
    return _result(sim, hole0, t_tight, sim.time, dict(n_rejected=n_rej, infer_ms_med=float(np.median(infer_ms)), mode="simtime"))


def rollout_realtime(policy: Policy, sim: DualPiperSim, seed, env_kw, max_sec=90.0):
    """벽시계 실시간: 물리·팔(원본 StreamingArm 스레드)·정책 추론이 동시에 돌고, 추론 지연이 그대로 반영됨."""
    S = _setup(sim, seed, env_kw)
    if S is None:
        return dict(success=False, reason="init fail")
    arms, spec, T, K, init = S["arms"], S["spec"], S["T"], S["K"], S["init"]
    policy.reset()
    hole0 = init["hole"]
    stop = threading.Event()
    lag = []

    def physics():
        t0 = time.perf_counter(); s0 = sim.time
        while not stop.is_set():
            target = s0 + (time.perf_counter() - t0)
            n = int((target - sim.time) / sim.model.opt.timestep)
            if n > 0:
                sim.step(min(n, 20))
                lag.append(target - sim.time)
            else:
                time.sleep(0.0005)

    for a in ARMS:
        arms[a].start(init["q0"][a])              # 원본 StreamingArm._loop 스레드 (100 Hz)
    th_phys = threading.Thread(target=physics, daemon=True); th_phys.start()

    lock = threading.Lock()
    latest = dict(chunk=None, t_obs=None, q_base=None)
    req = dict(x=None, t_obs=None, q_base=None)
    infer_ms, stale_frames = [], []
    ev = threading.Event()

    def infer():
        while not stop.is_set():
            if not ev.wait(0.05):
                continue
            ev.clear()
            with lock:
                x, t_obs, qb = req["x"], req["t_obs"], req["q_base"]
            t0 = time.perf_counter()
            c = policy.predict(x)
            infer_ms.append(1000 * (time.perf_counter() - t0))
            with lock:
                latest.update(chunk=c, t_obs=t_obs, q_base=qb)

    th_inf = threading.Thread(target=infer, daemon=True); th_inf.start()
    last_ok, n_rej, t_tight, loop_dt = init["q0"]["R"], 0, None, []
    t_start = time.perf_counter(); next_t = t_start; last_req = -1e9
    try:
        while True:
            now = time.perf_counter()
            loop_dt.append(now - next_t)
            policy.push(_obs(sim))
            t_sim = sim.time
            if now - last_req >= policy.execute / FPS:   # execute 프레임마다 새 추론 요청 (끝나지 않았으면 다음 요청은 끝난 뒤 반영)
                with lock:
                    req.update(x=policy.x(), t_obs=t_sim, q_base=sim.q("R"))
                ev.set(); last_req = now
            with lock:
                c, t_obs, qb = latest["chunk"], latest["t_obs"], latest["q_base"]
            if c is not None:
                j = int(round((t_sim - t_obs) * FPS))
                stale_frames.append(j)
                if j < len(c):
                    last_ok, rej = _apply(arms, spec, T, K, qb, c[j], last_ok); n_rej += rej
            if t_tight is None and sim.threads[0].tight:
                t_tight = sim.time
            if (t_tight is not None and sim.time - t_tight > 0.5) or sim.time > max_sec or sim.thread_best()["damaged"]:
                break
            next_t += 1.0 / FPS
            time.sleep(max(0.0, next_t - time.perf_counter()))
    finally:
        stop.set()
        for a in ARMS:
            arms[a].stop()
        th_phys.join(1.0); th_inf.join(1.0)
    lag = np.array(lag) if lag else np.zeros(1)
    st = np.array(stale_frames) if stale_frames else np.zeros(1)
    return _result(sim, hole0, t_tight, sim.time, dict(
        mode="realtime", n_rejected=n_rej, infer_ms_med=float(np.median(infer_ms)) if infer_ms else None,
        infer_ms_p95=float(np.percentile(infer_ms, 95)) if infer_ms else None, n_infer=len(infer_ms),
        loop_late_ms_p95=float(1000 * np.percentile(loop_dt, 95)), physics_lag_ms_p95=float(1000 * np.percentile(lag, 95)),
        action_age_frames_med=float(np.median(st)), action_age_frames_p95=float(np.percentile(st, 95)),
        arm_cmd_gap_ms_max=float(1000 * arms["R"].max_gap), wall_sec=time.perf_counter() - t_start))
