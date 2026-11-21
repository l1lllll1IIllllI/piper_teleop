"""실제 로봇의 '명령 vs 실제' 손끝 어긋남을 시뮬 PiPER 에 재생 (exp007, 2026-11-18).

원천: 공개 G1 IKEA 챌린지 데이터의 꽂기 · 다리 쥠 구간 (extract_g1_gap_traces.py → results/exp007/g1_gap_traces_v1.npz).
    한 기록 = 30 Hz 의 6 차원 어긋남 (실제 손끝 − 명령 손끝 m, 회전 벡터 rad). 관절 엔코더로 잰 것이라 '엔코더에 보이는' 어긋남이다.
넣는 자리: scene.DualPiperSim.q_bias — 서보 목표 (q_ref) 에 더하는 관절값. 명령 (q_cmd, 필터·teleop 이 보는 값) 에는 안 보이고 실측 관절에는 보인다.
    Δq = Jᵀ (J Jᵀ + λI)⁻¹ · s · [e_pos; e_rot]   (TCP 6 × 6 기하 자코비안, 실측 관절에서; s = 크기 배율)
    → 서보가 다 따라가면 실제 TCP ≈ 명령 TCP + s·어긋남. 다만 손목 엔코더 보정 (servo_comp) 이 켜져 있으면 손목 관절 몫은 그만큼 줄어든다
      → 실제로 생긴 어긋남은 rollout 결과의 tcp_gap_mm_* 로 따로 잰다.
에피소드마다 (seed 로 정해짐): 기록 하나를 무작위로 고르고, 수직축 둘레로 무작위 회전 (G1 골반 앞 방향 ≠ PiPER 앞 방향), 처음 ramp 초에 0 → 1.
    기록이 에피소드보다 짧으면 끝에서 거꾸로 재생 (왕복 — 값이 튀지 않음).
z=False (기본): 위아래 위치 성분은 뺀다. G1 기록에서 꽂는 동안 실제 손끝이 명령보다 평균 16 mm 위에 있는데, 이것은 다리를 눌러서 생긴 반작용이고
    시뮬은 접촉 반작용을 물리로 이미 만든다 (밖에서 또 넣으면 두 번 들어감 — 그리고 명령보다 늘 16 mm 위면 어떤 조건도 끝까지 못 내려감).
    옆 위치와 회전은 그대로 넣는다 (꽂기의 성패를 가르는 것).
⚠️ 가정: G1 과 PiPER 의 어긋남 모양이 같다고 봄 (크기는 s 로 바꿔 가며 봄). G1 기록은 G1 자신의 움직임·접촉에서 생긴 것이라 이 시뮬의 움직임과 맞물려 있지 않다
   (예: G1 에서 빨리 움직일 때 커지는 성질은 재생에 들어가지 않음).
"""
from __future__ import annotations

import os

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
TRACES = os.path.join(ROOT, "results/exp007/g1_gap_traces_v1.npz")
_LIB = {}


def _lib(path):
    if path not in _LIB:
        z = np.load(path)
        _LIB[path] = (z["data"].astype(np.float64), z["starts"], z["lens"])
    return _LIB[path]


class G1TrackDisturb:
    FPS = 30.0

    def __init__(self, seed, scale=1.0, path=TRACES, ramp=0.5, damping=1e-4, rot=True, z=False):
        data, starts, lens = _lib(path)
        rng = np.random.default_rng(int(seed) + 11_000_000)
        self.k = int(rng.integers(len(lens)))
        tr = data[starts[self.k]:starts[self.k] + lens[self.k]].copy()
        self.yaw = float(rng.uniform(-np.pi, np.pi))
        c, s_ = np.cos(self.yaw), np.sin(self.yaw)
        Rz = np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1]])
        tr[:, :3] = tr[:, :3] @ Rz.T
        tr[:, 3:] = tr[:, 3:] @ Rz.T
        if not rot:
            tr[:, 3:] = 0.0
        if not z:
            tr[:, 2] = 0.0
        self.tr = float(scale) * tr
        self.scale, self.ramp, self.lam = float(scale), float(ramp), float(damping)
        self.n_calls = 0

    def e(self, t):
        """t 초 (재생 시작부터) 의 6 차원 어긋남 (배율·램프 반영)."""
        n = len(self.tr)
        x = max(t, 0.0) * self.FPS
        period = 2 * (n - 1)
        x = x % period if period > 0 else 0.0
        if x > n - 1:
            x = period - x
        i = int(np.floor(x)); f = x - i
        v = self.tr[i] if i >= n - 1 else (1 - f) * self.tr[i] + f * self.tr[i + 1]
        return v * min(1.0, t / self.ramp if self.ramp > 0 else 1.0)

    def bias(self, t, q, kin, tcp_offset):
        J, _ = kin.jacobian(np.asarray(q, float), tcp_offset)
        e6 = self.e(t)
        self.n_calls += 1
        return J.T @ np.linalg.solve(J @ J.T + self.lam * np.eye(6), e6)

    def summary(self):
        p = 1000 * np.linalg.norm(self.tr[:, :3], axis=1)
        r = np.degrees(np.linalg.norm(self.tr[:, 3:], axis=1))
        return dict(trace=self.k, yaw_deg=float(np.degrees(self.yaw)), scale=self.scale, trace_pos_mm_med=float(np.median(p)),
                    trace_rot_deg_med=float(np.median(r)))
