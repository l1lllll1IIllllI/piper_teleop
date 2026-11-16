"""로봇(Xavier) 쪽 실행 고리 (2026-11-03, exp006 D). Python 3.8, numpy.

매 틱 (기본 50 Hz ⚠️ 가정): 상태 읽기 → PC 에 state 송신 → 받은 action 을 감독에 제출 → 감독이 정한 목표 → 백엔드.
기본 모드 dry_run: 장치에 어떤 명령도 보내지 않고, '보냈을 목표' 를 기록만 한다. armed 모드는 can_command 백엔드가 있을 때만 가능한데
이 저장소의 백엔드는 모두 can_command = False 이므로 실제 이동은 불가능하다 (실이동은 현장 확인 뒤 별도 단계).
FakePiper 만 simulate=True 로 목표를 가짜 팔에 적용해 폐루프 흐름을 시험할 수 있다.

기록 (JSON 한 줄/틱, 공통 시간축 t_mono): 측정 q·그리퍼·effort, 원래 명령(chunk 의 현재 스텝 목표), 적용 명령(감독 결과),
  감독 결정·이유, 예측 손목 토크(PC 가 보낸 경우), 관측 손목 effort(SDK 원값), 받은 action 의 판정·관측 나이.
"""
import json
import time
from . import protocol as P
from .supervisor import Supervisor


class Runtime(object):
    def __init__(self, backend, conn_provider, supervisor=None, hz=50.0, log_path=None, simulate=False, clock=time.monotonic):
        self.be, self.conn_provider = backend, conn_provider
        self.sup = supervisor or Supervisor()
        self.dt = 1.0 / hz
        self.mode = "dry_run"
        self.simulate = simulate and hasattr(backend, "simulate_command")
        self.clock = clock
        self.seq = 0
        self.hb_seq = 0
        self.log = open(log_path, "w", encoding="utf-8") if log_path else None
        self.events = []

    def _log(self, rec):
        if self.log:
            self.log.write(json.dumps(rec, ensure_ascii=False) + "\n")

    def step(self):
        st = self.be.read()
        t = st["t_mono"]
        self.seq += 1
        self.sup.note_state(self.seq, t)
        conn = self.conn_provider()
        decisions = []
        if conn is not None and not conn.closed:
            msg = P.make("state", seq=self.seq, t_mono=t, q=[float(x) for x in st["q"]], grip=float(st["grip"]),
                         effort=st.get("effort"), mode=self.mode if not self.sup.stopped else "stopped", backend=self.be.name,
                         flags=st.get("flags", []))
            conn.send(msg)
            for m in conn.poll():
                self.sup.note_rx(self.clock())
                if m["type"] == "action":
                    d = self.sup.offer(m, self.clock(), st["q"])
                    decisions.append(dict(action_seq=m["seq"], kind=m["kind"], ref=m["ref_state_seq"], t_infer_s=m.get("t_infer_s"), **d))
                elif m["type"] == "heartbeat":
                    self.hb_seq += 1
                    conn.send(P.make("heartbeat", seq=self.hb_seq, t_mono=self.clock(), echo_seq=m["seq"], echo_t=m["t_mono"]))
        out = self.sup.tick(self.clock())
        applied = None
        if out.get("q_target") is not None:
            applied = dict(q=out["q_target"], grip=out["grip_target"])
            if self.mode == "armed" and getattr(self.be, "can_command", False):
                self.be.send(out["q_target"], out["grip_target"])        # (현재 어느 백엔드도 can_command 아님)
            elif self.simulate:
                self.be.simulate_command(out["q_target"], out["grip_target"])
        self._log(dict(t_mono=t, seq=self.seq, q=st["q"], grip=st["grip"], effort_obs=st.get("effort"), flags=st.get("flags"),
                       decision=out.get("mode"), reason=out.get("reason"), chunk_seq=out.get("chunk_seq"), step=out.get("step"),
                       kind=out.get("kind"), cmd_orig=out.get("q_target"), cmd_applied=applied, sent_to_device=False if self.mode != "armed" else None,
                       pred_wrist_tau=out.get("pred_tau"), actions=decisions or None))
        return st, out, decisions

    def run(self, seconds):
        t_end = self.clock() + seconds
        nxt = self.clock()
        while self.clock() < t_end:
            self.step()
            nxt += self.dt
            slack = nxt - self.clock()
            if slack > 0:
                time.sleep(slack)
            else:
                nxt = self.clock()                                         # 밀리면 따라잡지 않고 다시 맞춤
        if self.log:
            self.log.flush()
