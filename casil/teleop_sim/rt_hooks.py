"""실시간 100 Hz 루프에 명령 필터·서보 보정을 끼우는 어댑터 (2026-11-15). piper_teleop 원본 파일은 고치지 않고 상속만 한다.

원본 arm_base.StreamingArm._loop (100 Hz 스레드) 의 한 주기:
    dq = 속도 제한(q_target − q_cmd) → q_cmd += dq → _send(q_cmd, grip)
HookedLoopMixin._loop 는 같은 계산에 두 자리를 더한다 (둘 다 None 이면 원본과 같은 값을 보낸다 — tests 에서 확인).
    cmd_filter(q_cmd, dq, q_meas, step, t) → dq      속도 제한 뒤의 dq 를 고침 (funnel_filter.FunnelCommandFilter 등, 시뮬 시간 tick() 과 같은 호출)
    send_comp(q_cmd, q_meas) → q_send                 서보로 보내는 값만 바꿈 (servo_comp.EncoderCompensator), q_cmd 는 그대로
    q_meas = 이 주기 처음에 한 번 읽은 관절각 (_read_joints_hw — 실기: CAN 피드백, 시뮬: MuJoCo, dry-run: q_cmd)
안전 쪽 처리:
    - cmd_filter 가 예외를 내면 그 주기 dq = 0 (정지 — 장벽 조건을 항상 만족하는 값), send_comp 가 예외를 내면 q_cmd 를 그대로 보냄. 횟수·마지막 예외를 남김.
    - 계산이 budget_ms 를 넘은 주기 수를 센다 (파이썬에서는 계산을 중간에 끊을 수 없어 세기만 함).
기록 (log=True): 주기마다 벽시계 시각·간격·계산 시간(필터/보정/전체)·dq 크기·고친 양·q_cmd·보낸 값·q_meas. log_arrays() 로 꺼냄.

실기용 HookedPiperArm 은 원본 PiperArm 을 그대로 상속한다 (연결·enable·_send 는 원본). ⚠️ 이 클래스로 실제 팔을 움직여 본 적 없음 —
이 대화에서는 dry-run (CAN 없이 명령값 = 가상 상태) 과 MuJoCo 에서만 확인했다. 실기 첫 시험은 사용자가 직접, 필터를 관찰 모드 (active=False) 로 먼저.

Piper 두 대 (dual_piper_teleop): 원본 teleop.SIDE_ROBOT 는 {"left": "piper", "right": "milly"} 이다. DualTeleop 생성자 동안만
{"left": "piper", "right": "piper"} 로 바꿨다가 되돌리고, 팔 객체는 CAN 이름을 따로 준 두 개를 arms= 로 넘긴다 (원본 make_arm 은 piper 를
args.piper_can 하나로만 만들기 때문). 원본 CAN 은 Linux SocketCAN 이라 Windows 에서는 dry-run·시뮬만 된다.
"""
from __future__ import annotations

import threading
import time
import traceback

import numpy as np

from casil.teleop_sim.upstream import load

_up = load()

LOG_COLS = ("t", "gap", "ms_total", "ms_filter", "ms_comp", "dq_nom", "dq_change", "err_flag")      # 뒤에 q_cmd(6) q_send(6) q_meas(6)


class HookedLoopMixin:
    """StreamingArm 하위 클래스 앞에 섞어 쓰는 _loop (원본과 같은 시각 맞추기 + 두 자리 + 기록)."""

    cmd_filter = None
    send_comp = None

    def hook_setup(self, cmd_filter=None, send_comp=None, log=True, budget_ms=5.0, clock=None):
        """clock: 필터에 넘길 시각 함수 (기본 = 이 스레드 시작부터의 벽시계 s). 시뮬은 sim.time 을 넘기면 시뮬 시간 tick() 과 같은 값."""
        self.cmd_filter, self.send_comp = cmd_filter, send_comp
        self.log_on, self.budget_ms = bool(log), float(budget_ms)
        self._clock = clock
        self.rows, self.rows_q = [], []
        self.n_filter_err = self.n_comp_err = self.n_over = 0
        self.last_err = ""
        self.max_gap = 0.0
        return self

    # 원본 _loop 와 같은 줄은 오른쪽 주석에 원본 그대로 적음
    def _loop(self):
        if not hasattr(self, "log_on"):
            self.hook_setup()
        next_t = time.perf_counter()                                          # next_t = time.perf_counter()
        last_t = next_t                                                       # last_t = next_t
        t0 = next_t
        self.max_gap = 0.0                                                    # self.max_gap = 0.0
        while self._running:                                                  # while self._running:
            now = time.perf_counter()                                         #     now = time.perf_counter()
            gap = now - last_t                                                #     gap = now - last_t
            last_t = now                                                      #     last_t = now
            if gap > 0.06 and not self.dry_run:                               #     if gap > 0.06 and not self.dry_run: print(...)
                print(f"[!] {self.name} 명령 간격 {gap * 1000:.0f} ms (목표 {self.command_dt * 1000:.0f} ms) — 메인 루프가 CPU 를 오래 점유?")
            self.max_gap = max(self.max_gap, gap)                             #     self.max_gap = max(self.max_gap, gap)
            self._tick_hooked(now - t0, gap)
            next_t += self.command_dt                                         #     next_t += self.command_dt
            sleep = next_t - time.perf_counter()                              #     sleep = next_t - time.perf_counter()
            if sleep > 0:                                                     #     if sleep > 0: time.sleep(sleep)
                time.sleep(sleep)
            else:                                                             #     else: next_t = time.perf_counter()
                next_t = time.perf_counter()

    def _tick_hooked(self, t_wall=0.0, gap=0.0):
        """한 주기. 원본: 잠금 안에서 속도 제한·적분·복사 → 잠금 밖에서 _send. 필터·보정은 잠금 밖에서 계산한다
        (원본 잠금은 메인 스레드의 set_target 과 공유 — 필터 1 ms 동안 메인 스레드를 막지 않게). 그 사이 바뀐 q_target 은 다음 주기에 반영."""
        c0 = time.perf_counter()
        filt = self.cmd_filter
        with self._lock:
            step = self._max_vel * self.command_dt                            # step = self._max_vel * self.command_dt
            dq = self._q_target - self._q_cmd                                 # dq = self._q_target - self._q_cmd
            m = np.max(np.abs(dq))                                            # m = np.max(np.abs(dq))
            if m > step:                                                      # if m > step: dq *= step / m
                dq *= step / m
            ref = self._q_cmd
            q_cmd0 = self._q_cmd.copy()
            if filt is None:                                                  # 필터 없음: 원본과 똑같이 같은 잠금 안에서 적분
                self._q_cmd = self._q_cmd + dq                                # self._q_cmd = self._q_cmd + dq
                q = self._q_cmd.copy()                                        # q = self._q_cmd.copy()
            grip = self._gripper_ratio                                        # grip = self._gripper_ratio
        dq_nom = dq.copy()
        err = 0
        need_meas = filt is not None or self.send_comp is not None or self.log_on
        q_meas = self.read_joints() if need_meas else None                    # (원본에 없음) 이 주기의 관절각 한 번
        ms_f = ms_c = 0.0
        if filt is not None:
            f0 = time.perf_counter()
            try:
                t = self._clock() if self._clock is not None else t_wall
                dq = np.asarray(filt(q_cmd0, dq, q_meas, step, t), float)
                if dq.shape != (6,) or not np.all(np.isfinite(dq)):
                    raise ValueError(f"filter returned {dq!r}")
            except Exception as e:                                            # 필터가 죽으면 정지 (dq = 0)
                dq = np.zeros(6)
                self.n_filter_err += 1
                self.last_err = "filter: " + "".join(traceback.format_exception_only(type(e), e)).strip()
                err |= 1
            ms_f = 1000 * (time.perf_counter() - f0)
            with self._lock:
                if self._q_cmd is ref:                                        # 필터 계산 중 다른 스레드가 q_cmd 를 바꿨으면 (예: 해제 후 재설정) 그 값을 존중
                    self._q_cmd = q_cmd0 + dq
                else:
                    dq = np.zeros(6)
                    err |= 4
                q = self._q_cmd.copy()
        q_send = q
        if self.send_comp is not None:
            c1 = time.perf_counter()
            try:
                q_send = np.asarray(self.send_comp(q, q_meas), float)
                if q_send.shape != (6,) or not np.all(np.isfinite(q_send)):
                    raise ValueError(f"comp returned {q_send!r}")
            except Exception as e:                                            # 보정이 죽으면 q_cmd 그대로
                q_send = q
                self.n_comp_err += 1
                self.last_err = "comp: " + "".join(traceback.format_exception_only(type(e), e)).strip()
                err |= 2
            ms_c = 1000 * (time.perf_counter() - c1)
        if not self.dry_run:                                                  # if not self.dry_run: self._send(q, grip)
            self._send(q_send, grip)
        ms = 1000 * (time.perf_counter() - c0)
        self.n_over += int(ms > self.budget_ms)
        if self.log_on:
            self.rows.append((t_wall, gap, ms, ms_f, ms_c, float(np.max(np.abs(dq_nom))), float(np.max(np.abs(dq - dq_nom))), float(err)))
            self.rows_q.append(np.concatenate([q, q_send, q_meas]))

    def log_arrays(self):
        """(주기별 값 dict). 열 이름 LOG_COLS + q_cmd·q_send·q_meas (rad)."""
        X = np.array(self.rows, float).reshape(-1, len(LOG_COLS))
        Q = np.array(self.rows_q, float).reshape(-1, 18)
        out = {c: X[:, i] for i, c in enumerate(LOG_COLS)}
        out.update(q_cmd=Q[:, :6], q_send=Q[:, 6:12], q_meas=Q[:, 12:])
        return out

    def timing_summary(self):
        L = self.log_arrays() if self.log_on else {}
        out = dict(n_filter_err=int(self.n_filter_err), n_comp_err=int(self.n_comp_err), n_over_budget=int(self.n_over), budget_ms=self.budget_ms,
                   last_err=self.last_err, max_gap_ms=float(1000 * self.max_gap))
        if L and len(L["t"]) > 2:
            g = 1000 * L["gap"][1:]
            out.update(ticks=int(len(L["t"])), gap_ms_med=float(np.median(g)), gap_ms_p99=float(np.percentile(g, 99)), gap_ms_max=float(g.max()),
                       gap_over_15ms=int(np.sum(g > 15.0)), rate_hz=float((len(L["t"]) - 1) / max(L["t"][-1] - L["t"][0], 1e-9)))
            for k in ("ms_total", "ms_filter", "ms_comp"):
                v = L[k]
                out[k] = dict(med=float(np.median(v)), p99=float(np.percentile(v, 99)), max=float(v.max()))
        return out


class HookedPiperArm(HookedLoopMixin, _up.teleop.PiperArm):
    """원본 PiperArm (실기 CAN) + 자리 두 개. 연결·enable·_send·비상정지는 원본 그대로. ⚠️ 실기 미시험 (모듈 설명)."""

    def __init__(self, *a, cmd_filter=None, send_comp=None, log=True, budget_ms=5.0, **kw):
        super().__init__(*a, **kw)
        self.hook_setup(cmd_filter, send_comp, log, budget_ms)


def _sim_arm_class():
    from casil.teleop_sim.sim_arm import MujocoPiperArm

    class HookedMujocoPiperArm(HookedLoopMixin, MujocoPiperArm):
        """시뮬 Piper (MuJoCo) + 실시간 자리. MujocoPiperArm 의 시뮬 시간 tick() 은 그대로 쓸 수 있다 (같은 cmd_filter·send_comp 속성)."""

        def __init__(self, *a, log=True, budget_ms=5.0, **kw):
            super().__init__(*a, **kw)
            self.hook_setup(None, None, log, budget_ms, clock=lambda: self.sim.time)

    return HookedMujocoPiperArm


HookedMujocoPiperArm = _sim_arm_class()


def to_realtime(arm, log=True, budget_ms=5.0):
    """시뮬 시간으로 만든 MujocoPiperArm 을 같은 상태 (q_cmd·q_target·그리퍼·cmd_filter·send_comp) 그대로 실시간 자리 클래스로 바꾼다.
    ArmTeleop 등이 쥔 참조가 그대로 이어지도록 새 객체를 만들지 않고 클래스만 바꾼다."""
    from casil.teleop_sim.sim_arm import MujocoPiperArm
    assert isinstance(arm, MujocoPiperArm) and not arm._running
    f, c = arm.cmd_filter, arm.send_comp
    arm.__class__ = HookedMujocoPiperArm
    arm.hook_setup(f, c, log, budget_ms, clock=lambda: arm.sim.time)
    return arm


def start_from_current(arm):
    """원본 start() 는 q_cmd·q_target 을 initial_q 로 다시 놓는다. 이어받을 때는 지금 q_cmd·q_target 을 지키고 스레드만 켠다."""
    with arm._lock:
        qc, qt = arm._q_cmd.copy(), arm._q_target.copy()
    arm.start(initial_q=qc)
    with arm._lock:
        arm._q_target = qt


def dual_piper_teleop(args, arms, tracker):
    """원본 DualTeleop 를 Piper 두 대로 만든다. arms = {"left": 팔, "right": 팔} (CAN 이름을 따로 준 HookedPiperArm 등).
    SIDE_ROBOT 는 생성자 동안만 바꾸고 되돌린다 (원본 모듈 상태를 남기지 않음). tracker 는 원본 HumanTracker 또는 같은 메서드를 가진 대역."""
    T = _up.teleop
    old = T.SIDE_ROBOT
    T.SIDE_ROBOT = {"left": "piper", "right": "piper"}
    try:
        return T.DualTeleop(args, tracker=tracker, arms=arms)
    finally:
        T.SIDE_ROBOT = old


class RealtimePhysics:
    """MuJoCo 를 벽시계에 맞춰 돌리는 스레드. sim.step 은 sim.lock 을 쥐므로 한 번에 chunk 스텝만 (팔 스레드가 오래 기다리지 않게)."""

    def __init__(self, sim, chunk=2):
        self.sim, self.chunk = sim, int(chunk)
        self.stop_ev = threading.Event()
        self.lag = []
        self.th = None

    def start(self):
        self.t0, self.s0 = time.perf_counter(), self.sim.time
        self.th = threading.Thread(target=self._run, daemon=True)
        self.th.start()

    def _run(self):
        sim, dt = self.sim, self.sim.model.opt.timestep
        while not self.stop_ev.is_set():
            target = self.s0 + (time.perf_counter() - self.t0)
            n = int((target - sim.time) / dt)
            if n > 0:
                sim.step(min(n, self.chunk))
                self.lag.append(target - sim.time)
            else:
                time.sleep(0.0002)

    def stop(self):
        self.stop_ev.set()
        if self.th is not None:
            self.th.join(1.0)

    def summary(self):
        lag = np.array(self.lag) if self.lag else np.zeros(1)
        return dict(lag_ms_med=float(1000 * np.median(lag)), lag_ms_p99=float(1000 * np.percentile(lag, 99)), lag_ms_max=float(1000 * lag.max()))
