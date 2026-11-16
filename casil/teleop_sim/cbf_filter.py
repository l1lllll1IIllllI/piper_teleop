"""관절 명령 CBF 필터 (2026-11-12). 시뮬 시간 tick() 에서 쓰고, 2026-11-15 부터 실시간 100 Hz 스레드에도 rt_hooks 로 끼울 수 있음 (실기 미시험).

대상 시스템: 팔 제어 주기(100 Hz)의 '명령 상태' q_cmd. 이산 적분기 q⁺ = q + dq 이고 dq 가 입력이다.
사람/정책 → IK 목표 q_target 은 30 Hz 로 바뀌고, 원본(StreamingArm)은 dq_nom = '목표 쪽 관절 공간 직선, 속도 제한' 을 낸다.
이 필터는 dq_nom 을 가장 적게 고쳐 아래 장벽 h_i(q) ≥ 0 을 지킨다 (이산시간 CBF 조건).

    min ‖dq − dq_nom‖²
    s.t. h_i(q + dq) ≥ (1 − γ)·h_i(q)     (h_i(q) ≥ 0 일 때: 안전 집합 안이면 안에 머묾)
         h_i(q + dq) ≥ h_i(q)              (h_i(q) < 0 일 때: 밖이면 더 나빠지지 않음 — 과제가 바뀌거나 기준이 다시 잡힌 직후)
         lo ≤ dq ≤ hi                       (원본 속도 제한 ‖dq‖∞ ≤ step, 관절 한계, 추종 오차 장벽)

장벽 (팔 base 좌표)
    축 관     h = r² − ‖g_xy(q) − c_xy‖²,  g(q) = p(q) + R(q)·o_tool  (툴이 쥐고 있는 '다리 중심선 위 점'), c = 구멍 축
    높이 띠   h = (z_t + z_tol) − p_z(q),  h = p_z(q) − (z_t − z_tol)   (z_t = 이번 프레임 목표 q_target 의 TCP 높이)
    추종 오차 h_j = e_max − |q_j − q_meas,j|   (관절별; q_meas 는 그 주기 동안 고정으로 봄 → dq 의 상자 제약)

이산화: 조건은 h 를 선형화한 QP (∇h·dq ≥ −γh) 로 풀고, 실제 FK 로 h(q + dq) 를 다시 계산해 확인한다. 모자라면 그만큼 우변을 올려
다시 풀고(최대 3 회), 그래도 안 되면 dq 를 줄이거나 0 (정지) 으로 — dq = 0 은 항상 조건을 만족한다.
따라서 '명령 상태' 에 대해서는 주기 사이 선형화 오차 없이 조건이 성립한다 (연속시간 조건을 표본마다 적용하는 것이 아님).

보장 범위 (중요): 위는 q_cmd 에 대한 것. 실제 팔 q_meas 는 서보 지연·접촉으로 q_cmd 와 다르고, 그 차이는 추종 오차 장벽이 '명령이 더 벌리지 않는다'
까지만 묶는다 (밖에서 밀리면 벌어질 수 있음). 구멍 축 c 가 틀리면 장벽도 그만큼 틀린다 (시뮬은 참값 사용).

active=False (관찰 모드): dq_nom 을 그대로 내보내고 같은 통계만 기록 — 기준 동작이 장벽을 얼마나 넘는지 재는 용도.
"""
from __future__ import annotations

import numpy as np

TOL = 1e-10


def _skew(v):
    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])


def solve_qp(x0, A, b, lo, hi, sweeps=80, tol=1e-9):
    """min ‖x − x0‖²  s.t.  A x ≥ b, lo ≤ x ≤ hi  (Hildreth 쌍대 좌표 상승; 행 수가 적은 문제용).
    반환 (x, ok). ok=False 면 제약이 서로 모순이거나 수렴 못 함."""
    n = len(x0)
    G = np.vstack([A, np.eye(n), -np.eye(n)])
    c = np.concatenate([b, lo, -hi])
    nn = np.einsum("ij,ij->i", G, G)
    use = nn > 1e-18
    if np.any(~use & (c > tol)):
        return np.asarray(x0, float).copy(), False
    idx = np.flatnonzero(use)
    scale = np.sqrt(nn[idx])
    x = np.asarray(x0, float).copy()
    lam = np.zeros(len(c))
    for _ in range(sweeps):
        if np.max((c[idx] - G[idx] @ x) / scale) <= tol:
            return x, True
        for i in idx:
            new = max(0.0, lam[i] + (c[i] - G[i] @ x) / nn[i])
            if new != lam[i]:
                x += (new - lam[i]) * G[i]
                lam[i] = new
    return x, bool(np.max((c[idx] - G[idx] @ x) / scale) <= 1e-7)


def solve_qp_exact(x0, A, b, lo, hi, max_iter=60, tol=1e-12):
    """solve_qp 와 같은 문제의 정확해 — Goldfarb–Idnani 쌍대 능동집합법 (헤시안 = I) (2026-11-15, 실시간용 선택 옵션).
    제약 없는 최소점 x0 에서 시작해 가장 많이 어긴 제약을 하나씩 넣고, 쌍대 변수가 음이 되려는 제약은 뺀다. 매 단계 쌍대 실현 가능.
    Hildreth (solve_qp) 는 행끼리 거의 평행할 때 80 회 안에 수렴하지 못하는 일이 잦다 (깔때기 시험 722 회 중 690 회, 실현 가능한 문제였음).
    반환 (x, ok). ok=False = 실현 불가 판정 또는 반복 초과 (그때 x 는 마지막 값)."""
    n = len(x0)
    G = np.vstack([A, np.eye(n), -np.eye(n)])
    c = np.concatenate([b, lo, -hi])
    nn = np.sqrt(np.einsum("ij,ij->i", G, G))
    use = nn > 1e-18
    if np.any(~use & (c > 1e-9)):
        return np.asarray(x0, float).copy(), False
    x = np.asarray(x0, float).copy()
    act, u = [], []                                                         # 능동 제약 번호, 그 쌍대 변수
    for _ in range(max_iter):
        s = (G @ x - c) / np.where(use, nn, 1.0)
        s[~use] = 0.0
        p = int(np.argmin(s))
        if s[p] >= -1e-10:
            return x, True
        up = 0.0
        while True:                                                         # 제약 p 를 넣을 때까지 (중간에 다른 제약을 뺄 수 있음)
            g = G[p]
            if act:
                N = G[act].T                                                # n × k
                r, *_ = np.linalg.lstsq(N, g, rcond=None)                   # N r ≈ g
                z = g - N @ r
            else:
                r, z = np.zeros(0), g.copy()
            zz = float(z @ z)
            t2 = (c[p] - g @ x) / zz if zz > tol * float(g @ g) else np.inf  # 이 제약을 맞추는 전체 걸음
            t1, k = np.inf, -1
            for j in range(len(act)):
                if r[j] > 1e-14:
                    tj = u[j] / r[j]
                    if tj < t1:
                        t1, k = tj, j
            t = min(t1, t2)
            if not np.isfinite(t):
                return x, False                                             # 실현 불가
            if np.isfinite(t2):
                x = x + t * z
            u = [uj - t * rj for uj, rj in zip(u, r)]
            up += t
            if t2 <= t1:
                act.append(p); u.append(up)
                break
            del act[k]; del u[k]                                            # 쌍대 변수가 0 이 된 제약을 뺌
    s = (G @ x - c) / np.where(use, nn, 1.0)
    return x, bool(np.min(np.where(use, s, 0.0)) >= -1e-7)


class CbfCommandFilter:
    NAMES = ("axis", "z_hi", "z_lo", "lag_xy", "lag_z_hi", "lag_z_lo")

    def __init__(self, kin, tcp_offset, active=True, r_mm=3.0, z_mm=3.0, e_deg=12.0, gamma=0.2, m_mm=None, when="always", qp="hildreth",
                 objective="joint", verify=True):
        """m_mm (선택, 기본 없음): 작업공간 추종 장벽 — 명령의 잡은 점이 '실제 팔의 잡은 점' 에서 m_mm 넘게 앞서가지 않게 한다 (수평 거리, 높이 각각).
            h = m² − ‖g_xy(q) − g_xy(q_meas)‖²,  h = m − |p_z(q) − p_z(q_meas)|     (q_meas 는 그 주기 동안 고정으로 봄)
        명령 관(r)과 함께 성립하는 동안 실제 팔의 축 이탈 ≤ r + m (삼각부등식). 서보가 뒤처지면 명령이 기다리므로 느려질 수 있고,
        쥔 동안에는 명령–실제 차이(= 위치 서보가 다리에 거는 힘의 원인)를 묶는 역할을 한다."""
        assert when in ("always", "open", "closed")      # 필터를 거는 구간 (손을 놓은 동안만 / 쥔 동안만) — 구간별 영향 분리용. 통계는 항상 기록
        assert qp in ("hildreth", "exact")               # QP 풀이: hildreth (기존, 기본) / exact (solve_qp_exact — 실시간용, 2026-11-15)
        # 원인 가리기 2 차용 선택 (2026-11-16, 기본값 = 기존 동작):
        #   objective "joint" (기본) = min Σ w_j² (dq_j − dq_nom,j)²,  "task" = min ‖J(dq − dq_nom)‖² + λ‖dq − dq_nom‖² (Bloom 형 기준선과 같은 목적, J = TCP 6×6, λ = 1e-6)
        #   verify True (기본) = 실제 FK 로 h(q + dq) 확인 → 보정·축소·정지,  False = 선형화 QP 한 번 풀고 끝
        assert objective in ("joint", "task")
        self.qp, self.objective, self.verify = qp, objective, bool(verify)
        self._solve_qp = solve_qp if qp == "hildreth" else solve_qp_exact
        self.kin, self.tcp = kin, float(tcp_offset)
        self.active, self.when = bool(active), when
        self.r, self.z_tol, self.e_max, self.gamma = r_mm / 1000.0, z_mm / 1000.0, np.deg2rad(e_deg), float(gamma)
        self.m = None if m_mm is None else m_mm / 1000.0
        self.c_xy = None
        self.qp_w = np.ones(6)
        self.n = dict(tick=0, modified=0, corrected=0, shrunk=0, hold=0, qp_fail=0, exit=np.zeros(6, int), exit_err=0)
        self.rows = []          # 주기별 기록: t, closed, d_cmd, d_meas, z_cmd − z_t, z_meas − z_t, max|e|, ‖dq − dq_nom‖∞, ‖dq_nom‖∞, ‖dq‖∞

    # ---- 과제 (30 Hz, 실행기가 목표를 낸 뒤 호출)
    def set_task(self, c_xy, o_tool, q_target, closed):
        """c_xy: 구멍 축 xy (팔 base 좌표), o_tool: 툴 좌표에서 본 다리 중심선 위 점, q_target: 이번 프레임 IK 목표.
        관 반경은 목표 자신이 관 안에 있도록 넓힌다 (IK 위치 오차만큼) — 목표가 안전 집합 밖이면 도달할 수 없으므로."""
        self.c_xy, self.o = np.asarray(c_xy, float).copy(), np.asarray(o_tool, float).copy()
        _, T = self.kin.jacobian(q_target, self.tcp)
        g = T[:3, 3] + T[:3, :3] @ self.o
        self.z_t = float(T[2, 3])
        self.dev_target = float(np.linalg.norm(g[:2] - self.c_xy))
        self.r_eff = max(self.r, self.dev_target + 5e-4)
        self.closed = bool(closed)

    def _geom(self, q, grad=False, ref=None):
        """ref: 실제 팔의 (잡은 점 x, y, TCP 높이) — 주면 추종 장벽 3 행을 덧붙임."""
        J, T = self.kin.jacobian(q, self.tcp)
        Ro = T[:3, :3] @ self.o
        dxy = T[:2, 3] + Ro[:2] - self.c_xy
        z = float(T[2, 3])
        h = [self.r_eff ** 2 - dxy @ dxy, self.z_t + self.z_tol - z, z - (self.z_t - self.z_tol)]
        if ref is not None:
            mxy = dxy - np.array(ref[:2])
            h += [self.m ** 2 - mxy @ mxy, self.m - (z - ref[2]), self.m + (z - ref[2])]
        h = np.array(h)
        d = float(np.hypot(dxy[0], dxy[1]))
        self._g = (dxy[0], dxy[1], z)                                     # 기록용: 축 기준 잡은 점 xy, TCP 높이 (마지막 호출)
        if not grad:
            return h, d, z
        Jg = J[:3] - _skew(Ro) @ J[3:]
        A = [-2.0 * dxy @ Jg[:2], -J[2], J[2]]
        if ref is not None:
            A += [-2.0 * mxy @ Jg[:2], -J[2], J[2]]
        return h, d, z, np.stack(A)

    # ---- 100 Hz (MujocoPiperArm.tick 안, 속도 제한 뒤)
    def __call__(self, q, dq_nom, q_meas, step, t=0.0):
        if self.c_xy is None:
            return dq_nom
        q, dq_nom, q_meas = np.asarray(q, float), np.asarray(dq_nom, float), np.asarray(q_meas, float)
        _, d_m, z_m = self._geom(q_meas)
        g_m = self._g
        ref = g_m if self.m is not None else None
        h, d, z, A = self._geom(q, grad=True, ref=ref)
        e = q - q_meas
        ae = np.abs(e)
        B = ae + self.gamma * np.maximum(self.e_max - ae, 0.0)            # 다음 주기 |e| 허용값
        lo = np.minimum(np.maximum.reduce([np.full(6, -step), -B - e, self.kin.JOINT_MIN - q]), 0.0)
        hi = np.maximum(np.minimum.reduce([np.full(6, step), B - e, self.kin.JOINT_MAX - q]), 0.0)
        need = np.where(h >= 0, (1.0 - self.gamma) * h, h)                # 실제로 지켜야 하는 h(q + dq) 하한
        dq = dq_nom
        if self.active and (self.when == "always" or (self.when == "closed") == self.closed):
            rhs = np.where(h >= 0, -self.gamma * h, 0.0)

            w = self.qp_w                                                 # 관절별 가중 (기본 1): min Σ w_j² (dq_j − dq_nom,j)² — 변수 치환 x = w·dq

            if self.objective == "task":                                  # y = Lᵀ dq, H = JᵀJ + λI = L Lᵀ → min ‖y − Lᵀ dq_nom‖² (상자는 일반 제약 행으로)
                Jt, _ = self.kin.jacobian(q, self.tcp)
                L = np.linalg.cholesky(Jt.T @ Jt + 1e-6 * np.eye(6))
                Li = np.linalg.inv(L.T)
                big = np.full(6, 1e9)

                def solve(rhs):
                    y, ok = self._solve_qp(L.T @ dq_nom, np.vstack([A @ Li, Li, -Li]), np.concatenate([rhs, lo, -hi]), -big, big)
                    self.n["qp_fail"] += int(not ok)
                    return np.clip(Li @ y, lo, hi)
            else:
                def solve(rhs):
                    x, ok = self._solve_qp(dq_nom * w, A / w, rhs, lo * w, hi * w)
                    self.n["qp_fail"] += int(not ok)
                    return np.clip(x / w, lo, hi)                             # 상자는 정확히 (아래 확인은 이 값으로 함)

            if np.any(A @ dq_nom < rhs) or np.any(dq_nom < lo) or np.any(dq_nom > hi):
                dq = solve(rhs)
            good = not self.verify                                        # verify=False: 확인·보정·축소 건너뜀
            for it in range(4 if self.verify else 0):
                lack = need - self._geom(q + dq, ref=ref)[0]
                if np.all(lack <= TOL):
                    good = True
                    break
                if it == 3:
                    break
                rhs = rhs + np.where(lack > TOL, 1.5 * lack + TOL, 0.0)
                dq = solve(rhs)
                self.n["corrected"] += 1
            if not good:                                                  # 줄이거나 정지 (dq = 0 은 항상 만족, 상자는 0 을 포함)
                for s in (0.5, 0.25, 0.125, 0.0):
                    cand = s * dq
                    if s == 0.0 or np.all(need - self._geom(q + cand, ref=ref)[0] <= TOL):
                        break
                dq = cand
                self.n["hold" if s == 0.0 else "shrunk"] += 1
        h1 = self._geom(q + dq, ref=ref)[0]
        g_c = self._g
        n = self.n
        n["tick"] += 1
        n["modified"] += int(np.max(np.abs(dq - dq_nom)) > 1e-9)
        n["exit"][:len(h)] += ((h >= 0) & (h1 < -TOL)).astype(int)        # 안에 있다가 이번 명령으로 밖으로 나간 횟수
        n["exit_err"] += int(np.any((ae <= self.e_max) & (np.abs(e + dq) > self.e_max + 1e-12)))
        self.rows.append((t, float(self.closed), d, d_m, z - self.z_t, z_m - self.z_t, float(ae.max()),
                          float(np.max(np.abs(dq - dq_nom))), float(np.max(np.abs(dq_nom))), float(np.max(np.abs(dq))),
                          g_c[0], g_c[1], g_c[2], g_m[0], g_m[1], g_m[2], self.z_t, self.r_eff))
        return dq

    # ---- 요약
    COLS = ("t", "closed", "d_cmd", "d_meas", "dz_cmd", "dz_meas", "err", "dq_change", "dq_nom", "dq",
            "x_cmd", "y_cmd", "z_cmd", "x_meas", "y_meas", "z_meas", "z_t", "r_eff")   # x, y: 구멍 축 기준 잡은 점 (명령은 이번 주기 뒤 값)

    def trace(self):
        return np.array(self.rows, float).reshape(-1, len(self.COLS))

    def summary(self):
        X = self.trace()
        n = self.n
        out = dict(active=self.active, qp=self.qp, objective=self.objective, verify=self.verify, r_mm=1000 * self.r, z_mm=1000 * self.z_tol, e_deg=float(np.degrees(self.e_max)), gamma=self.gamma,
                   m_mm=None if self.m is None else 1000 * self.m, when=self.when,
                   ticks=int(n["tick"]), modified=int(n["modified"]), corrected=int(n["corrected"]), shrunk=int(n["shrunk"]), hold=int(n["hold"]),
                   qp_fail=int(n["qp_fail"]), exit_axis=int(n["exit"][0]), exit_z=int(n["exit"][1] + n["exit"][2]), exit_err=int(n["exit_err"]),
                   exit_lag=int(n["exit"][3:].sum()))
        if len(X) == 0:
            return out
        st = lambda v: dict(max=float(np.max(v)), p95=float(np.percentile(v, 95)), mean=float(np.mean(v)))
        for name, m in (("all", np.ones(len(X), bool)), ("closed", X[:, 1] > 0.5), ("open", X[:, 1] < 0.5)):
            if not m.any():
                continue
            Y = X[m]
            out[name] = dict(sec=float(len(Y) * 0.01),
                             axis_cmd_mm=st(1000 * Y[:, 2]), axis_meas_mm=st(1000 * Y[:, 3]),
                             z_cmd_mm=st(1000 * np.abs(Y[:, 4])), z_meas_mm=st(1000 * np.abs(Y[:, 5])),
                             err_deg=st(np.degrees(Y[:, 6])),
                             lag_xy_mm=st(1000 * np.hypot(Y[:, 10] - Y[:, 13], Y[:, 11] - Y[:, 14])), lag_z_mm=st(1000 * np.abs(Y[:, 12] - Y[:, 15])))
        mv = X[:, 8] > 1e-9                                               # 원본이 움직이려던 주기
        out["slow_frac"] = float(np.mean(X[mv, 9] < 0.5 * X[mv, 8])) if mv.any() else 0.0     # 그중 필터가 절반 넘게 줄인 비율
        out["dq_change_deg_max"] = float(np.degrees(X[:, 7].max()))
        return out
