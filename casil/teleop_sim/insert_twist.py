"""꽂기 → 조이기 이어 돌리기 (2026-11-14, 사용자 결정 '연결 평가 진행' — 시뮬 시간 모드 전용, val seed 탐색용).

지금까지 조이기 평가 (규약 v1–v3) 는 init_episode 가 '다리가 구멍에 맞물린 채 오른손에 쥔 상태' 를 만들어 놓고 시작했다 (force_engage).
여기서는 그 시작 상태를 꽂기 (insert_task.rollout_insert: 합성 조작자 + 선택적 깔때기 필터) 가 실제로 만든 상태로 바꾼다:
    1) 꽂기 12 s — 다리를 구멍 위 옆에서 쥔 채 시작, 나사 첫 맞물림까지.
    2) 꽂기가 성공 기준 (맞물림·손상 없음·기울기·상판 이동) 을 채우면 시뮬을 리셋하지 않고 조이기 실행기 (replay.HandExecutor, start=) 가
       끝 명령 관절각에서 이어받는다. 기본은 놓고 → 조이기 자세로 돌아 → 다시 잡은 뒤 조이기 정책 (rollout_insert_twist 설명).
조이기 쪽과 맞춘 것: 다시 잡은 뒤의 툴 yaw 치우침 (init_episode 와 같은 식 — 손목 회전 범위 한가운데서 시작), 잡는 높이 g_sim, 상판 흔들림, 다리 방향.
다른 것: 왼손 누르는 자리 (꽂기 = 오른쪽 구멍에서 +y 0.30 m, 조이기 init_episode = 데이터 손 위치), 맞물린 깊이·다리 기울기·손 안 다리 위치는
        꽂기가 남긴 그대로, 꽂기 끝의 명령–실제 차이 (깊이 바닥을 누르던 것) 도 그대로 넘어감.
구멍 위치: 조이기 실행기는 에피소드 시작 때의 구멍 위치 (시뮬 참값) 를 회전 중심으로 씀 — 규약 v3 과 같음 (실기는 추정 필요).
"""
from __future__ import annotations

import numpy as np

from casil.teleop_sim.insert_task import rollout_insert
from casil.teleop_sim.replay import StatTwist
from casil.teleop_sim.scene import ARMS


def twist_bias_deg(seed, bias_extra_deg=0.0, init_cycles=60):
    """조이기 시작 자세의 툴 yaw 치우침 (도). replay.init_episode 와 같은 식 — HandExecutor 가 쓰는 StatTwist(seed, cycles=60) 기준."""
    rt = StatTwist(seed, cycles=init_cycles)
    y = rt.yaw["R"][rt.k_anchor:] - rt.yaw["R"][rt.k_anchor]
    return float(np.degrees(-(np.max(y) + np.min(y)) / 2) + bias_extra_deg)


def _yaw_between(R0, R1):
    """수직축 둘레 회전 R1·R0ᵀ 의 각 (rad)."""
    D = R1 @ R0.T
    return float(np.arctan2(D[1, 0] - D[0, 1], D[0, 0] + D[1, 1]))


def twist_after_regrasp(policy, sim, seed, start, bias_deg, executor_kw=None, max_sec=230.0, yaw_rate_deg=30.0):
    """꽂기 끝 상태에서: 손을 놓고 → 툴을 다리 축 둘레로 bias_deg 돌리고 (연 채, HandExecutor 의 '되돌리기' 와 같은 동작) → 다시 잡은 뒤 조이기 정책.
    정책 루프는 twist_policy.rollout_hand 의 시뮬 시간 가지와 같고, 손 yaw 에 bias 만 더해 넘긴다 (teleop yaw 매핑은 상대값). max_sec 은 다시 잡은 뒤부터."""
    from casil.teleop_sim.replay import FPS, HandExecutor
    from casil.teleop_sim.twist_policy import _HandHist, _obs, _result
    ex = HandExecutor(sim, seed, {}, realtime=False, start=start, **(executor_kw or {}))
    if not ex.ok:
        return dict(success=False, reason=getattr(ex, "reason", "engage fail"))
    b = float(np.deg2rad(bias_deg))
    R0 = sim.tcp_world("R")[1]
    ex.step(0.0, True)
    n = 0
    while ex.gate.closed and n < 45:                   # 놓기 (팔이 멈출 때까지 기다리는 CloseGate 포함)
        ex.step(0.0, False); n += 1
    for _ in range(9):                                 # 손가락이 벌어질 때까지 0.3 s
        ex.step(0.0, False)
    steps = max(int(np.ceil(abs(bias_deg) / yaw_rate_deg * FPS)), 1)
    for i in range(1, steps + 1):                      # 연 채 다리 축 둘레로 돌기
        ex.step(b * i / steps, False)
    n = 0
    while not ex.gate.closed and n < 60:               # 다시 잡기
        ex.step(b, True); n += 1
    for _ in range(15):
        ex.step(b, True)
    tip, ax, _ = sim.leg_pose()
    info = dict(regrasped=bool(ex.gate.closed and ex.tele["R"].engaged), t_regrasp=float(sim.time),
                yaw_reached_deg=float(np.degrees(_yaw_between(R0, sim.tcp_world("R")[1]))),
                tilt_after_regrasp_deg=float(np.degrees(np.arccos(np.clip(ax[2], -1, 1)))), engaged_after_regrasp=bool(sim.threads[0].engaged),
                warn=str(ex.tele["R"].warn or ""))
    hole0, t0 = ex.hole, sim.time
    policy.reset()
    H = _HandHist()
    obs = lambda: np.concatenate([_obs(sim), H.extra()])
    t_tight, chunk, j, base = None, None, 0, 0.0
    while sim.time - t0 < max_sec:
        policy.push(obs())
        if chunk is None or j >= policy.execute:
            chunk = policy.predict(); j, base = 0, H.yaw[-1]
        y, c = base + chunk[j, 0], chunk[j, 1] > 0.5
        ex.step(b + y, c); H.add(y, c); j += 1
        if t_tight is None and sim.threads[0].tight:
            t_tight = sim.time
        if (t_tight is not None and sim.time - t_tight > 0.5) or sim.thread_best()["damaged"]:
            break
    return _result(sim, hole0, None if t_tight is None else t_tight - t0, sim.time - t0,
                   dict(mode="hand-simtime-after-regrasp", n_release=ex.n_release, n_reengage=ex.n_reengage, regrasp=info,
                        **({"cbf": ex.cbf.summary()} if ex.cbf is not None else {}),
                        **({"servo_comp": ex.comp.summary()} if ex.comp is not None else {})))


def rollout_insert_twist(policy, sim, seed, env_kw, insert_kw=None, executor_kw=None, max_sec=230.0, regrasp=True):
    """env_kw: gen_statgen_demos.env_params(seed) 의 키 (top_jitter, g_sim, bias_extra_deg, leg_yaw) + 꽂기 시작점 (start_xy, h0) [+ left_dy].
    insert_kw: rollout_insert 인자 (aim_xy, op_kw, funnel, axis_err ...). executor_kw: HandExecutor 선택 (abs_height, cbf ...). max_sec: 조이기 단계 제한.
    regrasp=True (기본): 꽂기는 툴 yaw 치우침 0 (꽂기 평가와 같은 자세) 으로 하고, 꽂은 뒤 놓고 조이기 자세로 돌아 다시 잡음 (twist_after_regrasp).
        공개 G1 데이터에서도 꽂기 블록의 58 % 가 꽂은 뒤 놓고 다시 잡아 돌림.
    regrasp=False: 꽂기부터 조이기 자세 (치우침 6–67°) 로 쥐고 쥔 채 이어감 — 이 자세로는 구멍 위·옆의 꽂기 시작점이 팔 도달 한계라
        IK 가 툴 방향을 양보하며 다리 끝이 흘러감 (2026-11-14 단일 seed 시험: val 810003 은 필터 없이도 다리 끝이 85 mm 까지 벗어남). 비교용으로만 둠.
    반환: dict(success, stage, insert=꽂기 결과, twist=조이기 결과 또는 None). stage = 'insert_start' (시작 IK 실패) · 'insert' (꽂기 실패) ·
    'twist_start' (조이기 실행기 engage 실패) · 'twist' (조이기 실패) · 'done' (끝까지 성공).
    전체 성공 = 꽂기 성공 ∧ 조이기 성공 (완전 체결 · 손상 없음 · 기울기 < 10° · 상판 이동 < 10 mm — 상판 이동은 꽂기 시작 때 구멍 위치 기준)."""
    from casil.teleop_sim.twist_policy import rollout_hand
    env = dict(env_kw)
    bias = twist_bias_deg(seed, env.pop("bias_extra_deg", 0.0))
    env["bias_deg"] = 0.0 if regrasp else bias
    keep = []
    r_ins, _ = rollout_insert(sim, seed, env, ex_out=keep, **(insert_kw or {}))
    out = dict(seed=int(seed), success=False, insert=r_ins, twist=None, bias_deg=bias, regrasp=bool(regrasp))
    if not r_ins.get("ok"):
        return dict(out, stage="insert_start")
    if not r_ins["success"]:
        return dict(out, stage="insert")
    ex_i = keep[0]
    start = dict(q0={a: np.array(ex_i.arms[a].q_cmd, float) for a in ARMS}, grip0={"R": 0.0, "L": 0.0}, hole=np.array(ex_i.hole, float))
    if ex_i.comp is not None and ex_i.comp.last_sent is not None:
        # 꽂기에서 서보 보정을 썼으면 서보로 가던 값은 q_cmd + 보정값 — 조이기 실행기는 그 '보낸 값' 에서 이어받아 서보 명령이 튀지 않게 함
        start["q0"]["R"] = np.array(ex_i.comp.last_sent, float)
    out["handover_comp_deg"] = None if ex_i.comp is None else [float(v) for v in np.degrees(start["q0"]["R"] - ex_i.arms["R"].q_cmd)]
    out["t_insert_sim"] = float(sim.time)
    sim.t0 = float(sim.data.time)                      # 조이기 단계의 시계를 0 부터 (HandExecutor.step · rollout_hand 가 sim.time 을 씀). 물리 상태는 그대로
    if regrasp:
        r_tw = twist_after_regrasp(policy, sim, seed, start, bias, executor_kw=executor_kw, max_sec=max_sec)
    else:
        r_tw = rollout_hand(policy, sim, seed, {}, max_sec=max_sec, executor_kw=dict(executor_kw or {}, start=start))
    out["twist"] = r_tw
    if "tight" not in r_tw:
        return dict(out, stage="twist_start")
    return dict(out, success=bool(r_tw["success"]), stage="done" if r_tw["success"] else "twist")
