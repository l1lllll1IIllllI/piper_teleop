"""구멍 근처 속도 제한 (exp007, 2026-11-17) — 명령 필터 (깔때기·Bloom 기준선) 를 감싸서 다리 끝 명령 속도를 구멍 가까이에서 묶는다.

이유: 실제 사람 동작 (끝 50 mm 평균 중앙 58 mm/s, 최고 130–220 mm/s) 으로 재생하면 서보가 못 따라가 실제 다리 끝이 명령보다 늦고
     옆으로 벗어난 채 입구에 닿는다. 깔때기는 '명령' 만 지키므로 손목 보정을 켜도 25–29 / 60 (insert_human_val_v1, 합성 조작자 20 mm/s 는 30/30).
     끝 50 mm 평균 40 mm/s 미만인 궤적은 69 %, 80 mm/s 이상은 29 % → 명령 속도를 줄이면 명령–실제 차이 ε 가 줄어든다는 가설.
동작: 매 주기 (100 Hz) 명령 상태의 다리 끝 s(q) 와 구멍 입구 중심 m = (c_xy, z_mouth) 의 거리 r 로 속도 상한 v(r) 을 정하고
     |J_s·dq_nom| ≤ v(r)·dt 가 되게 dq_nom 을 같은 비율로 줄인 뒤 안쪽 필터에 넘긴다 (방향은 그대로 — 안쪽 필터의 보장은 그대로).
     v(r) = v_near (r ≤ r_near), r_far 까지 선형으로 v_far, 그 밖은 제한 없음.
     teleop 목표는 그대로라 사람이 빨리 움직여도 로봇이 늦게 따라가고, 사람이 멈추면 따라잡는다.
inner.active 와 무관하게 동작한다 (필터 끔 + 속도 제한만 = 따로 떼어 본 조건). 시뮬 시간 전용으로만 시험함 (실시간 모드는 kin 교체를 안쪽으로 넘김).
"""
from __future__ import annotations

import numpy as np

from casil.teleop_sim.cbf_filter import _skew


class SpeedGovernor:
    def __init__(self, inner, v_near_mm_s=30.0, r_near_mm=20.0, r_far_mm=60.0, v_far_mm_s=300.0, dt=0.01):
        object.__setattr__(self, "inner", inner)
        self.v_near, self.v_far = v_near_mm_s / 1000.0, v_far_mm_s / 1000.0
        self.r_near, self.r_far, self.dt = r_near_mm / 1000.0, r_far_mm / 1000.0, float(dt)
        self.n_gov, self.n_tick, self.v_max_seen = 0, 0, 0.0

    def __getattr__(self, k):                      # set_task · tip · c_xy · o · radius_nominal · trace … 는 안쪽 필터 것
        return getattr(self.inner, k)

    def __setattr__(self, k, v):
        if k == "kin":                             # 실시간 모드의 팔 스레드 전용 기구학 교체는 안쪽 필터로
            setattr(self.inner, k, v)
        else:
            object.__setattr__(self, k, v)

    def cap(self, r):
        """거리 r (m) 에서의 다리 끝 속도 상한 (m/s). None = 제한 없음."""
        if r >= self.r_far:
            return None
        f = min(max((r - self.r_near) / max(self.r_far - self.r_near, 1e-9), 0.0), 1.0)
        return self.v_near + (self.v_far - self.v_near) * f

    def __call__(self, q, dq_nom, q_meas, step, t=0.0):
        inner = self.inner
        self.n_tick += 1
        if getattr(inner, "c_xy", None) is not None:
            q, dq_nom = np.asarray(q, float), np.asarray(dq_nom, float)
            J, T = inner.kin.jacobian(q, inner.tcp)
            Ro = T[:3, :3] @ inner.o
            s = T[:3, 3] + Ro + inner.delta
            r = float(np.linalg.norm(np.r_[s[:2] - inner.c_xy, s[2] - inner.z_t]))
            c = self.cap(r)
            if c is not None:
                Js = J[:3] - _skew(Ro) @ J[3:]
                v = float(np.linalg.norm(Js @ dq_nom)) / self.dt
                self.v_max_seen = max(self.v_max_seen, v)
                if v > c:
                    dq_nom = dq_nom * (c / v)
                    self.n_gov += 1
        return inner(q, dq_nom, q_meas, step, t)

    def summary(self):
        out = self.inner.summary()
        out["governor"] = dict(v_near_mm_s=1000 * self.v_near, r_near_mm=1000 * self.r_near, r_far_mm=1000 * self.r_far, v_far_mm_s=1000 * self.v_far,
                               governed=int(self.n_gov), ticks=int(self.n_tick), v_nom_max_mm_s=float(1000 * self.v_max_seen))
        return out
