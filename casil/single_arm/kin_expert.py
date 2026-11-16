"""운동학 전문가 기준선 (2026-11-02, exp006 C): 사람 영상 없이 구멍 좌표계 다리 궤적을 스크립트로 만든다.

영상 경로와 같은 LegTraj 형식 → 같은 robot_plan 검사·기록을 지난다 (source_type = kinematic_expert).
물리·접촉 시뮬이 아니다: 스터드가 구멍에 맞물리는지, 나사가 끝까지 들어가는지는 판정하지 않는다.
궤적: 구멍 위 시작(축 방향 −start_back, 횡 오차 σ) → 축 정렬 → 입구까지 삽입 → 회전 turns 바퀴(진행 p = 선형) → 체결 확인 정지.
⚠️ turns·seat_depth·속도는 가정값 (제품별 실측 전).
"""
from __future__ import annotations
from dataclasses import dataclass, asdict
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from casil.single_arm.calib import se3
from casil.single_arm.video2piper import LegTraj


@dataclass
class ExpertCfg:
    turns: float = 3.0                # ⚠️ UTTER 시뮬 가정값 (실측 전)
    seat_depth: float = 0.018         # ⚠️
    start_back: float = 0.04          # 시작: 입구에서 축 반대로 4 cm
    lateral_sigma: float = 0.003      # 시작 횡 오차 (구멍 추정 오차 흉내)
    tilt_sigma_deg: float = 3.0
    approach_speed: float = 0.03      # m/s
    insert_speed: float = 0.01
    twist_speed: float = 2.0          # rad/s (다리 회전)
    seat_check_s: float = 0.5
    dt: float = 0.02


def expert_leg_traj(seed: int, c: ExpertCfg) -> LegTraj:
    rng = np.random.default_rng(seed)
    lat = np.r_[rng.normal(0, c.lateral_sigma, 2), 0.0]
    tilt = Rotation.from_rotvec(np.r_[rng.normal(0, np.radians(c.tilt_sigma_deg), 2), 0.0]).as_matrix()
    T, ph, th, pr, eng = [], [], [], [], []

    def push(R, p, phase, theta=np.nan, prog=np.nan, e=False):
        T.append(se3(R, p)); ph.append(phase); th.append(theta); pr.append(prog); eng.append(e)

    p0 = np.array([0, 0, -c.start_back]) + lat
    pa = np.array([0, 0, -0.01])                                   # 정렬 끝: 입구 1 cm 앞, 축 위
    n = max(2, int(np.linalg.norm(pa - p0) / c.approach_speed / c.dt))
    sl = Slerp([0.0, 1.0], Rotation.from_matrix(np.stack([tilt, np.eye(3)])))
    for i in range(n):
        w = i / (n - 1)
        push(sl([w]).as_matrix()[0], p0 + (pa - p0) * w, "align")
    n = max(2, int(0.01 / c.insert_speed / c.dt))
    for i in range(1, n + 1):
        push(np.eye(3), pa + np.array([0, 0, 0.01]) * i / n, "insert")
    total = 2 * np.pi * c.turns
    n = max(2, int(total / c.twist_speed / c.dt))
    for i in range(n + 1):
        theta = total * i / n
        prog = c.seat_depth * i / n
        push(Rotation.from_euler("z", theta).as_matrix(), [0, 0, prog], "twist", theta, prog, True)
    for i in range(int(c.seat_check_s / c.dt)):
        push(Rotation.from_euler("z", total).as_matrix(), [0, 0, c.seat_depth], "seat_check", total, c.seat_depth, True)
    N = len(T)
    return LegTraj(np.arange(N) * c.dt, np.stack(T), np.array(ph, dtype=object), np.array(["expert"] * N, dtype=object),
                   np.zeros(N, np.uint16), np.array(eng), np.array(th), np.array(pr), "kinematic_expert",
                   dict(seed=seed, expert_cfg=asdict(c), excluded_reasons=[], note="운동학 스크립트 — 물리·접촉 검증 아님"))
