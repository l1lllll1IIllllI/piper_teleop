"""로봇(Xavier) 쪽 안전 감독 (2026-11-03, exp006 D). Python 3.8, numpy.

행동 chunk 를 받아 '이번 제어 틱에 무엇을 할지' 를 정한다. 장치에 보내는 것은 실행기(executor)이며, 이 모듈은 결정만 한다.
모든 한계값은 가정값이다 ⚠️ (Piper 실측·펌웨어 확인 전). 실제 이동 명령 전송은 이 저장소에서 구현하지 않았다 (backends.py).

규칙 (판단 순서):
 1. 형식 오류 → 거부.
 2. seq 가 이미 받은 것 이하 → 거부 (중복·순서 뒤바뀜).
 3. 관측 나이 age = 로봇 시계 지금 − (ref_state_seq 상태를 찍은 로봇 시각). 상태 기록에 없으면(너무 오래됨) 거부.
    age > max_obs_age → 거부 (오래된 관측으로 만든 행동).
 4. 지연 보정: chunk 의 첫 k0 = floor(age / dt) 스텝은 이미 지난 시각의 목표 → 건너뜀. 남은 스텝 < min_steps 면 거부.
 5. 관절 한계(여유 포함)·그리퍼 범위를 벗어난 목표가 하나라도 있으면 chunk 전체 거부 (잘라 쓰지 않음).
 6. 첫 목표가 현재 측정 관절에서 max_jump 보다 멀면 거부 (튐). 연속 목표 사이 속도가 vmax 를 넘으면 거부.
 7. 통과하면 이전 chunk 를 대체.
매 틱: 유효 chunk 의 현재 시각 목표를 냄. chunk 를 다 썼거나 만료 → HOLD (현재 자세 유지 = 새 목표 없음).
통신: 마지막으로 PC 메시지를 받은 뒤 comm_timeout 넘으면 HOLD, comm_lost 넘으면 STOPPED (빗장: 사람이 reset 해야 풀림).
"""
import math
import numpy as np

LIMITS_CONSERVATIVE = [[-2.618, 2.618], [0.0, 3.14], [-2.697, 0.0], [-1.745, 1.745], [-1.22, 1.22], [-2.09439, 2.09439]]


class SupervisorCfg(object):
    def __init__(self, **kw):
        self.max_obs_age = 0.25          # s ⚠️ 가정
        self.min_steps = 2
        self.joint_limits = LIMITS_CONSERVATIVE   # rad, MJCF ∩ SDK 표기 (실기 펌웨어 미확인)
        self.limit_margin = 0.05         # rad
        self.grip_range = (0.0, 0.07)    # m, piper_sdk gripper_range
        self.max_jump = 0.15             # rad, 첫 목표 − 현재 측정
        self.vmax = 2.0                  # rad/s ⚠️ 가정
        self.comm_timeout = 0.3          # s → HOLD
        self.comm_lost = 1.0             # s → STOPPED (빗장)
        self.state_history = 200         # 관측 나이 계산용으로 보관하는 상태 수
        for k, v in kw.items():
            if not hasattr(self, k):
                raise KeyError(k)
            setattr(self, k, v)


class Supervisor(object):
    def __init__(self, cfg=None):
        self.cfg = cfg or SupervisorCfg()
        lim = np.asarray(self.cfg.joint_limits, float)
        self.lo, self.hi = lim[:, 0] + self.cfg.limit_margin, lim[:, 1] - self.cfg.limit_margin
        self.state_t = {}                # seq → t_mono
        self.last_action_seq = -1
        self.chunk = None                # dict(q, g, dt, t_start, kind, seq)
        self.last_rx = None
        self.stopped = False
        self.counters = dict(accepted=0, rejected=0, hold_ticks=0, cmd_ticks=0)
        self.last_reject = None

    # ---------------- 상태·통신
    def note_state(self, seq, t_mono):
        self.state_t[seq] = t_mono
        if len(self.state_t) > self.cfg.state_history:
            for k in sorted(self.state_t)[:len(self.state_t) - self.cfg.state_history]:
                del self.state_t[k]

    def note_rx(self, t_mono):
        self.last_rx = t_mono

    def reset_stop(self):
        self.stopped = False
        self.chunk = None

    # ---------------- 행동 판정
    def _reject(self, why):
        self.counters["rejected"] += 1
        self.last_reject = why
        return dict(accepted=False, reason=why)

    def offer(self, msg, t_now, q_meas):
        """action 메시지 판정. 반환 dict(accepted, reason, k0, age)."""
        if self.stopped:
            return self._reject("stopped_latched")
        if msg["seq"] <= self.last_action_seq:
            return self._reject("stale_or_duplicate_seq")
        ts = self.state_t.get(msg["ref_state_seq"])
        if ts is None:
            return self._reject("ref_state_unknown_or_too_old")
        age = t_now - ts
        if age > self.cfg.max_obs_age:
            return self._reject("obs_too_old age=%.3f" % age)
        dt = float(msg["dt"])
        q = np.asarray(msg["q_targets"], float)
        g = np.asarray(msg["grip_targets"], float)
        k0 = int(math.floor(age / dt + 1e-6))                      # 부동소수점 (0.1/0.02 = 4.999…) 보정
        if len(q) - k0 < self.cfg.min_steps:
            return self._reject("chunk_exhausted_by_latency k0=%d n=%d" % (k0, len(q)))
        q, g = q[k0:], g[k0:]
        if np.any(q < self.lo) or np.any(q > self.hi):
            j = np.where(np.any((q < self.lo) | (q > self.hi), axis=0))[0].tolist()
            return self._reject("joint_limit joints=%s" % j)
        if np.any(g < self.cfg.grip_range[0] - 1e-9) or np.any(g > self.cfg.grip_range[1] + 1e-9):
            return self._reject("grip_range")
        jump = float(np.max(np.abs(q[0] - np.asarray(q_meas, float))))
        if jump > self.cfg.max_jump:
            return self._reject("first_target_jump %.3f rad" % jump)
        if len(q) > 1:
            v = float(np.max(np.abs(np.diff(q, axis=0)))) / dt
            if v > self.cfg.vmax:
                return self._reject("velocity %.2f rad/s" % v)
        self.last_action_seq = msg["seq"]
        self.chunk = dict(q=q, g=g, dt=dt, t_start=t_now, kind=msg["kind"], seq=msg["seq"],
                          tau=(np.asarray(msg["pred_wrist_tau"], float)[k0:] if msg.get("pred_wrist_tau") else None))
        self.counters["accepted"] += 1
        return dict(accepted=True, reason="ok", k0=k0, age=age)

    # ---------------- 틱
    def tick(self, t_now):
        """반환 dict(mode, q_target|None, grip_target|None, chunk_seq, step, kind, pred_tau)."""
        if self.stopped:
            return dict(mode="stopped", q_target=None, grip_target=None)
        if self.last_rx is not None:
            silent = t_now - self.last_rx
            if silent > self.cfg.comm_lost:
                self.stopped = True; self.chunk = None
                return dict(mode="stopped", q_target=None, grip_target=None, reason="comm_lost %.2fs" % silent)
            if silent > self.cfg.comm_timeout:
                self.counters["hold_ticks"] += 1
                return dict(mode="hold", q_target=None, grip_target=None, reason="comm_timeout %.2fs" % silent)
        c = self.chunk
        if c is None:
            self.counters["hold_ticks"] += 1
            return dict(mode="hold", q_target=None, grip_target=None, reason="no_chunk")
        k = int(math.floor((t_now - c["t_start"]) / c["dt"] + 1e-9))
        if k >= len(c["q"]):
            self.chunk = None
            self.counters["hold_ticks"] += 1
            return dict(mode="hold", q_target=None, grip_target=None, reason="chunk_done")
        self.counters["cmd_ticks"] += 1
        return dict(mode="run", q_target=c["q"][k].tolist(), grip_target=float(c["g"][k]), chunk_seq=c["seq"], step=k, kind=c["kind"],
                    pred_tau=None if c["tau"] is None else float(c["tau"][min(k, len(c["tau"]) - 1)]))
