"""기준선: Bloom 외 (IEEE ToH 19(1):119–135, 2026) 형 CBF 가상 고정구 — 비교 실험용 (2026-11-15).

논문 식 (36) 의 구조를 이 시뮬의 100 Hz 관절 명령 자리에 옮긴 것:
    min ‖J(q)(dq − dq_nom)‖² + λ‖dq − dq_nom‖²                 (논문: ‖K_u e − J q̇‖² — 명목 작업공간 속도와의 차이. 여기서 명목 = 원본 teleop 의 속도 제한된 관절 걸음)
    s.t. ∇h(q)·dq ≥ −γ_c·dt·h(q)                                (연속시간 선형 CBF 조건 ḣ ≥ −γh 를 주기 dt 로 적용 — 한 번 풀고 끝, 실제 FK 로 확인하지 않음)
         |dq| ≤ 속도 한도 (주기당), 관절 한계                    (논문 식 36d)
    풀 수 없으면 정지 (dq = 0) — 논문에 없는 부분이라 가장 보수적인 쪽으로 둠.
우리 필터 (funnel_filter.FunnelCommandFilter) 와 다른 점 — 비교에서 분리하려는 것:
    (1) 이산시간 확인 없음 (선형화 조건만), (2) 작업공간 사영 (cart_slide)·걸음 제한 (step_frac) 없음, (3) 추종 오차 상자 없음, (4) 축소 (ε) 없음.
고정구 두 가지 (mode):
    'funnel' = 우리와 같은 장벽 (깔때기·기울기·깊이) — 위 (1)–(3) 의 효과만 봄.
    'plane'  = 논문의 기본형 그대로: 유한 평면 벽 (상판 윗면 = 구멍 입구 높이, h = a). 다리 끝이 구멍 축에서 hole_r 안이면 벽이 없음
               (논문: 손이 벽의 투영 밖이면 제약을 뺌). 안내 없이 '판에 박지 않게' 만 함 — 금지 영역형.
장벽을 재는 상태 (state, 2026-11-17 추가):
    'cmd'  = 명령 관절 q 에서 h·∇h 를 잼 (지금까지의 기본, 우리 필터와 같은 자리).
    'meas' = 실측 관절 q_meas 에서 h·∇h 를 잼 — 논문 원문 쪽 해석 (그림 1: 로봇 '실제' 위치 x_g 에 장벽, 1차 기구학 V_g = J q̇ 가정).
             걸음 dq 는 그대로 명령 q 에 더해짐 (논문: QP 의 q̇ 을 적분해 관절 위치 명령으로 보냄). 원문이 엔코더 값을 쓰는지는 명시 없음 → 두 해석을 다 보고.
목적 함수의 J 는 TCP 의 6 × 6 기하 자코비안 (선속도 m/s · 각속도 rad/s 를 그대로 더함 — 논문과 같은 꼴, 회전 가중 K_u 는 명목 쪽에 이미 들어 있다고 봄).
"""
from __future__ import annotations

import numpy as np

from casil.teleop_sim.cbf_filter import TOL, _skew, solve_qp_exact
from casil.teleop_sim.funnel_filter import FunnelCommandFilter


class BloomBaselineFilter(FunnelCommandFilter):
    def __init__(self, kin, tcp_offset, gamma_c=1.0, mode="funnel", hole_r_mm=None, dt=0.01, lam=1e-6, state="cmd", infeasible="hold",
                 slack_w=1e3, **funnel_kw):
        """gamma_c: 연속시간 감쇠율 (1/s, 논문 선택값 1.0). dt: 명령 주기. hole_r_mm: 'plane' 에서 벽이 없는 반경 (기본 = rb_mm, 받는 폭).
        infeasible: 'hold' (기본, 지금까지) = 장벽 조건을 다 맞추는 걸음이 없으면 멈춤 (dq = 0).
                    'slack' (2026-11-18) = 어김을 최소로 하는 걸음 — 장벽 조건에 여유 변수 s ≥ 0 을 두고 목적에 (slack_w·s)² 를 더해 다시 푼다
                    (항상 풀림). 걸음 한도·관절 한계는 그대로 지킴. 실측 상태 장벽에서 숨은 어긋남이 다리 끝을 한도 밖으로 밀면
                    'hold' 는 멈춘 채 더 밀리지만 'slack' 은 한 주기에 낼 수 있는 만큼 한도 안쪽으로 되돌린다.
                    slack_w: 1 m 어김의 가중 (목적 함수 단위 = TCP 속도 차이 m/주기). 1e3 이면 1 mm 어김 ≈ 명목에서 1 m 벗어남과 같은 값 → 사실상 어김 줄이기가 먼저.
        funnel_kw: FunnelCommandFilter 의 기하 인자 (rb_mm, slope, height_mm, slope_top, depth_mm, tilt_deg) — 나머지 (cart_slide 등) 는 쓰지 않음."""
        assert mode in ("funnel", "plane") and state in ("cmd", "meas") and infeasible in ("hold", "slack")
        for k in ("cart_slide", "step_frac", "recover", "recover_step_mm", "wrist_w", "qp", "e_deg", "gamma", "objective", "verify", "slide_frac", "slide_above_mm"):
            funnel_kw.pop(k, None)
        super().__init__(kin, tcp_offset, cart_slide=False, step_frac=None, **funnel_kw)
        self.gamma_c, self.mode, self.dt, self.lam, self.state = float(gamma_c), mode, float(dt), float(lam), state
        self.hole_r = self.rb if hole_r_mm is None else hole_r_mm / 1000.0
        self.n_plane_viol = 0          # 'plane': 벽 위 (축에서 hole_r 밖) 에서 명령 끝점이 입구 높이 아래로 간 주기
        self.n_infeasible = 0
        self.infeasible, self.slack_w = infeasible, float(slack_w)
        self.n_relaxed, self.slack_max = 0, 0.0      # 'slack' 로 푼 주기 수, 그때 남은 가장 큰 어김 (m)

    def _rows(self, q):
        """(h, A) — 이번 주기에 거는 장벽과 관절 기울기."""
        h, d, z, A = self._geom(q, grad=True)
        if self.mode == "funnel":
            return h, A
        J, T = self.kin.jacobian(q, self.tcp)
        Ro = T[:3, :3] @ self.o
        Js = J[:3] - _skew(Ro) @ J[3:]
        a = float(z - self.z_t)
        if d <= self.hole_r:
            return np.zeros(0), np.zeros((0, 6))
        return np.array([a]), Js[2:3].copy()

    def __call__(self, q, dq_nom, q_meas, step, t=0.0):
        if self.c_xy is None:
            return dq_nom
        q, dq_nom, q_meas = np.asarray(q, float), np.asarray(dq_nom, float), np.asarray(q_meas, float)
        _, d_m, z_m = self._geom(q_meas)
        g_m = self._g
        h_all, d, z, _ = self._geom(q, grad=True)                        # 기록·이탈 계산은 원래 깔때기 기준 (우리 필터와 같은 잣대)
        h, A = self._rows(q_meas if self.state == "meas" else q)     # 'meas': 장벽·기울기를 실측 상태에서
        lo = np.minimum(np.maximum(np.full(6, -step), self.kin.JOINT_MIN - q), 0.0)
        hi = np.maximum(np.minimum(np.full(6, step), self.kin.JOINT_MAX - q), 0.0)
        dq = dq_nom
        ae = np.abs(q - q_meas)
        if self.active:
            rhs = -self.gamma_c * self.dt * h
            if (len(h) and np.any(A @ dq_nom < rhs - TOL)) or np.any(dq_nom < lo) or np.any(dq_nom > hi):
                J, _ = self.kin.jacobian(q, self.tcp)
                H = J.T @ J + self.lam * np.eye(6)
                L = np.linalg.cholesky(H)                                  # H = L Lᵀ,  y = Lᵀ dq  →  min ‖y − Lᵀ dq_nom‖²
                Li = np.linalg.inv(L.T)                                    # dq = Li y
                G = np.vstack([A @ Li, Li, -Li]) if len(h) else np.vstack([Li, -Li])
                b = np.concatenate([rhs, lo, -hi]) if len(h) else np.concatenate([lo, -hi])
                y, ok = solve_qp_exact(L.T @ dq_nom, G, b, np.full(6, -1e9), np.full(6, 1e9))
                if ok:
                    dq = np.clip(Li @ y, lo, hi)
                elif self.infeasible == "slack" and len(h):
                    self.n_infeasible += 1
                    dq = self._solve_slack(L, Li, A, rhs, dq_nom, lo, hi)
                else:
                    dq = np.zeros(6)
                    self.n_infeasible += 1
                    self.n["hold"] += 1
                self.n["qp_fail"] += int(not ok)
        h1 = self._geom(q + dq)[0]
        g_c = self._g
        if self.mode == "plane":
            d1, a1 = float(np.hypot(g_c[0], g_c[1])), float(g_c[2] - self.z_t)
            self.n_plane_viol += int(d1 > self.hole_r and a1 < -TOL)
        n = self.n
        n["tick"] += 1
        n["modified"] += int(np.max(np.abs(dq - dq_nom)) > 1e-9)
        n["exit"][:len(h_all)] += ((h_all >= 0) & (h1 < -TOL)).astype(int)
        self.rows.append((t, float(self.closed), d, d_m, z - self.z_t, z_m - self.z_t, float(ae.max()),
                          float(np.max(np.abs(dq - dq_nom))), float(np.max(np.abs(dq_nom))), float(np.max(np.abs(dq))),
                          g_c[0], g_c[1], g_c[2], g_m[0], g_m[1], g_m[2], self.z_t, self.r_eff))
        return dq

    def _solve_slack(self, L, Li, A, rhs, dq_nom, lo, hi):
        """변수 x = [y (6); t (m)],  dq = Li y,  s = t / slack_w.  min ‖y − Lᵀ dq_nom‖² + ‖t‖²
        s.t. A Li y + t / slack_w ≥ rhs,  lo ≤ Li y ≤ hi,  t ≥ 0.  y = Lᵀ dq_nom · t 크게 하면 늘 만족 → 항상 풀림."""
        m = len(rhs)
        ALi = A @ Li
        w = self.slack_w
        G = np.vstack([np.hstack([ALi, np.eye(m) / w]),
                       np.hstack([Li, np.zeros((6, m))]), np.hstack([-Li, np.zeros((6, m))]),
                       np.hstack([np.zeros((m, 6)), np.eye(m)])])
        b = np.concatenate([rhs, lo, -hi, np.zeros(m)])
        x0 = np.concatenate([L.T @ dq_nom, np.zeros(m)])
        x, ok = solve_qp_exact(x0, G, b, np.full(6 + m, -1e9), np.full(6 + m, 1e9), max_iter=120)
        dq = np.clip(Li @ x[:6], lo, hi)
        self.n_relaxed += 1
        self.slack_max = max(self.slack_max, float(np.max(np.maximum(rhs - A @ dq, 0.0))))
        if not ok:                                   # 반복 초과 (드묾) — 마지막 값을 걸음 한도 안에서 그대로 씀
            self.n["qp_fail"] += 1
        return dq

    def summary(self):
        out = super().summary()
        out.update(kind="bloom", mode=self.mode, state=self.state, gamma_c=self.gamma_c, hole_r_mm=1000 * self.hole_r, plane_viol=int(self.n_plane_viol),
                   infeasible=int(self.n_infeasible), on_infeasible=self.infeasible, relaxed=int(self.n_relaxed),
                   slack_max_mm=1000 * self.slack_max)
        return out
