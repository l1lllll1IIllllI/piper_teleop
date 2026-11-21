"""비교 대상: 손목 카메라 '끌어당김' 가상 고정구 (exp007, 2026-11-18).

Mühlbauer 외 (RA-L 2024) 의 비주얼 서보 가상 고정구를 이 시뮬의 100 Hz 관절 명령 자리에 옮긴 단순판:
    구멍 근처에서 다리 끝의 옆 어긋남 e = s_xy − c_xy 를 줄이는 쪽으로 명령 걸음에 끌어당김 속도를 더한다 (막는 벽 없음 — '부드러운 인력').
        v_xy = clip(−k·e, |v| ≤ v_max),   dq += J_sᵀ (J_s J_sᵀ + λI)⁻¹ [v_xy; 0]·dt     (위아래는 사람 그대로)
    켜지는 구역: 옆 거리 ≤ r_on, 입구 위 높이 ≤ h_on.
    s 는 실측 관절의 기구학 다리 끝 + 카메라 보정 δ (InsertExecutor 의 camera 가 set_tip_bias 로 넣음 — 우리 가이드와 같은 측정).
우리 가이드와의 차이: 벽 (CBF 장벽) 없음 · 기울기·깊이 장벽 없음 · 감속 없음. 끌어당김만으로 충분한지 보는 비교.
"""
from __future__ import annotations

import numpy as np

from casil.teleop_sim.cbf_filter import _skew


class AttractFilter:
    def __init__(self, inner, k=4.0, v_max_mm_s=20.0, r_on_mm=40.0, h_on_mm=40.0, lam=1e-4, dt=0.01):
        object.__setattr__(self, "inner", inner)
        self.k, self.v_max, self.r_on, self.h_on = float(k), v_max_mm_s / 1000.0, r_on_mm / 1000.0, h_on_mm / 1000.0
        self.lam, self.dt = float(lam), float(dt)
        self.n_pull, self.n_tick = 0, 0

    def __getattr__(self, k):
        return getattr(self.inner, k)

    def __setattr__(self, k, v):
        if k == "kin":
            setattr(self.inner, k, v)
        else:
            object.__setattr__(self, k, v)

    def __call__(self, q, dq_nom, q_meas, step, t=0.0):
        inner = self.inner
        self.n_tick += 1
        dq = np.asarray(dq_nom, float)
        if getattr(inner, "c_xy", None) is not None:
            qm = np.asarray(q_meas, float)
            J, T = inner.kin.jacobian(qm, inner.tcp)
            Ro = T[:3, :3] @ inner.o
            s = T[:3, 3] + Ro + inner.delta
            e = s[:2] - inner.c_xy
            a = s[2] - inner.z_t
            if np.linalg.norm(e) <= self.r_on and a <= self.h_on:
                v = -self.k * e
                nv = np.linalg.norm(v)
                if nv > self.v_max:
                    v = v * (self.v_max / nv)
                Js = J[:3] - _skew(Ro) @ J[3:]
                dq_add = Js.T @ np.linalg.solve(Js @ Js.T + self.lam * np.eye(3), np.r_[v, 0.0] * self.dt)
                dq = np.clip(dq + dq_add, -step, step)
                self.n_pull += 1
        return inner(q, dq, q_meas, step, t)

    def summary(self):
        out = self.inner.summary()
        out["attract"] = dict(k=self.k, v_max_mm_s=1000 * self.v_max, r_on_mm=1000 * self.r_on, h_on_mm=1000 * self.h_on, pulled=int(self.n_pull), ticks=int(self.n_tick))
        return out
