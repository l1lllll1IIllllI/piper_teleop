"""PC 추론 ↔ Xavier 실행 최소 메시지 형식 'casil-piper-msg 1' (2026-11-03, exp006 D). Python 3.8, 표준 라이브러리만.

전송: TCP 위 JSON 한 줄 = 메시지 하나 (UTF-8, '\\n' 끝). 로컬 유선 LAN 이 확정되기 전에는 같은 PC 안 루프백으로만 시험했다.
시계 원칙: 두 기계의 시계를 맞추지 않는다. 로봇(Xavier) 은 자기 단조 시계(t_mono)로 상태에 시각을 찍고, PC 는 행동에
  '어느 상태(ref_state_seq)를 보고 만들었는지' 를 적는다. 로봇은 자기 시계로 그 상태가 얼마나 오래됐는지 계산해 거부·건너뛰기를 정한다.
단위: 관절 rad, 그리퍼 폭 m, 시간 s. SDK 정수 단위(0.001°, 0.001 mm) 변환은 로봇 쪽 백엔드만 한다.

메시지 (type 필드):
  state      로봇→PC  seq, t_mono, q[6], grip, effort[6]|null(SDK 원값, 단위 미확정), mode(dry_run|armed|hold|stopped), backend, flags[]
  action     PC→로봇  seq, ref_state_seq, kind(closed_loop_policy|open_loop_replay), policy_id, dt, q_targets[n][6], grip_targets[n],
                      t_infer_s (PC 추론 시간, 기록용), pred_wrist_tau[n]|null (정책·필터가 예측한 손목 토크, 기록용)
  heartbeat  양방향   seq, t_mono(보낸 쪽 시계), echo_seq|null, echo_t|null  → 왕복 시간 측정
  status     로봇→PC  mode, last_reject, counters{}
"""
import json

VERSION = "casil-piper-msg 1"
KINDS = ("closed_loop_policy", "open_loop_replay")
MODES = ("dry_run", "armed", "hold", "stopped")


class ProtocolError(ValueError):
    pass


def _num_list(v, n=None, name="list"):
    if not isinstance(v, list) or (n is not None and len(v) != n):
        raise ProtocolError("%s 길이 %s 필요" % (name, n))
    for x in v:
        if not isinstance(x, (int, float)) or x != x:
            raise ProtocolError("%s 에 숫자 아닌 값/NaN" % name)
    return v


def make(mtype, **kw):
    m = dict(type=mtype, ver=VERSION)
    m.update(kw)
    validate(m)
    return m


def validate(m):
    if not isinstance(m, dict) or m.get("ver") != VERSION:
        raise ProtocolError("버전 불일치: %r" % (m.get("ver") if isinstance(m, dict) else m))
    t = m.get("type")
    if t == "state":
        for k in ("seq", "t_mono", "q", "grip", "mode", "backend"):
            if k not in m:
                raise ProtocolError("state 에 %s 없음" % k)
        _num_list(m["q"], 6, "q")
        if m["mode"] not in MODES:
            raise ProtocolError("mode %r" % m["mode"])
    elif t == "action":
        for k in ("seq", "ref_state_seq", "kind", "dt", "q_targets", "grip_targets", "policy_id"):
            if k not in m:
                raise ProtocolError("action 에 %s 없음" % k)
        if m["kind"] not in KINDS:
            raise ProtocolError("kind %r" % m["kind"])
        if not (isinstance(m["dt"], (int, float)) and 0.001 <= m["dt"] <= 1.0):
            raise ProtocolError("dt 범위")
        qs = m["q_targets"]
        if not isinstance(qs, list) or not qs:
            raise ProtocolError("q_targets 비어 있음")
        for row in qs:
            _num_list(row, 6, "q_targets 행")
        _num_list(m["grip_targets"], len(qs), "grip_targets")
    elif t == "heartbeat":
        for k in ("seq", "t_mono"):
            if k not in m:
                raise ProtocolError("heartbeat 에 %s 없음" % k)
    elif t == "status":
        if "mode" not in m:
            raise ProtocolError("status 에 mode 없음")
    else:
        raise ProtocolError("알 수 없는 type %r" % t)
    return m


def encode(m):
    return (json.dumps(validate(m), ensure_ascii=False, separators=(",", ":")) + "\n").encode("utf-8")


def decode(line):
    try:
        m = json.loads(line.decode("utf-8") if isinstance(line, bytes) else line)
    except ValueError as e:
        raise ProtocolError("JSON 아님: %s" % e)
    return validate(m)
