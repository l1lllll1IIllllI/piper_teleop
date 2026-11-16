"""PC 쪽 추론 클라이언트 (2026-11-03, exp006 D). 로봇 쪽 Runtime 에 TCP 로 붙어 state 를 받고 action chunk 를 보낸다.

정책 어댑터 (모두 predict(state, history) → (q_targets (n,6), grip (n,), kind, pred_tau|None)):
- ReplayPolicy  : 미리 계산한 관절 궤적(exp006 C 의 에피소드 npz)을 시간에 맞춰 잘라 보냄 → kind = open_loop_replay.
                  **폐루프 정책 실행이 아니다** (관측을 보지 않음). 기록·보고에서 반드시 구분.
- ChunkPolicy   : 관측 함수 obs_fn(state, history) → 정책(NpPolicy 등).predict(frames) → chunk. kind = closed_loop_policy.
                  ⚠️ 단일 팔 실기 관측으로 학습한 정책은 아직 없다. 관측 정의는 학습 데이터(single_arm_demo)와 같아야 한다.
- HoldPolicy    : 현재 자세 유지 목표 (통신·지연 시험용).
"""
import time
import numpy as np
from . import protocol as P


class HoldPolicy(object):
    kind = "closed_loop_policy"
    policy_id = "hold_test"

    def __init__(self, n=8):
        self.n = n

    def predict(self, state, history):
        q = np.tile(np.asarray(state["q"], float), (self.n, 1))
        return q, np.full(self.n, float(state["grip"]) if state["grip"] == state["grip"] else 0.07), None


class ReplayPolicy(object):
    kind = "open_loop_replay"

    def __init__(self, episode_npz, n=16, dt=None):
        z = np.load(episode_npz, allow_pickle=False)
        self.q, self.g, self.t = z["q"], z["grip"], z["t"]
        self.n = n
        self.dt = float(np.median(np.diff(self.t))) if dt is None else dt
        self.t0 = None
        self.policy_id = "replay:%s" % episode_npz

    def predict(self, state, history):
        if self.t0 is None:
            self.t0 = state["t_mono"]
        i = int(round((state["t_mono"] - self.t0) / self.dt))
        idx = np.clip(np.arange(i, i + self.n), 0, len(self.q) - 1)
        return self.q[idx], self.g[idx], None


class ChunkPolicy(object):
    kind = "closed_loop_policy"

    def __init__(self, policy, obs_fn, policy_id):
        self.policy, self.obs_fn, self.policy_id = policy, obs_fn, policy_id
        self.frames = []

    def predict(self, state, history):
        self.frames.append(self.obs_fn(state, history))
        y = self.policy.predict(self.frames)
        return y[:, :6], y[:, 6], None


class Client(object):
    def __init__(self, conn, policy, execute=8, dt=0.02, delay_s=0.0):
        """execute: chunk 를 보낸 뒤 이만큼의 새 state 가 오면 다시 추론. delay_s: 시험용 인위 지연 (오래된 관측 거부 시험)."""
        self.conn, self.pol, self.execute, self.dt, self.delay = conn, policy, execute, dt, delay_s
        self.seq = 0
        self.hb = 0
        self.history = []
        self.since = 10 ** 9
        self.rtt = []
        self.infer = []
        self.sent = 0

    def step(self):
        msgs = self.conn.poll()
        for m in msgs:
            if m["type"] == "state":
                self.history.append(m)
                self.since += 1
            elif m["type"] == "heartbeat" and m.get("echo_t") is not None:
                self.rtt.append(time.monotonic() - m["echo_t"])
        if self.history and self.since >= self.execute:
            st = self.history[-1]
            t0 = time.monotonic()
            q, g, tau = self.pol.predict(st, self.history)
            ti = time.monotonic() - t0
            if self.delay:
                time.sleep(self.delay)
            self.infer.append(ti)
            self.seq += 1
            self.conn.send(P.make("action", seq=self.seq, ref_state_seq=st["seq"], kind=self.pol.kind, policy_id=self.pol.policy_id,
                                  dt=self.dt, q_targets=np.asarray(q, float).tolist(), grip_targets=np.asarray(g, float).tolist(),
                                  t_infer_s=ti, pred_wrist_tau=None if tau is None else list(map(float, tau))))
            self.sent += 1
            self.since = 0
        return msgs

    def heartbeat(self):
        self.hb += 1
        self.conn.send(P.make("heartbeat", seq=self.hb, t_mono=time.monotonic(), echo_seq=None, echo_t=None))
