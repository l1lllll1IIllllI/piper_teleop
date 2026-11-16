"""꽂기용 깔때기 장벽 — 관절 명령 CBF 필터 (2026-11-14). 실시간 100 Hz 스레드에는 rt_hooks 로 끼움 (2026-11-15, 시뮬·dry-run 만 시험 — 실기 미시험).

cbf_filter.CbfCommandFilter 의 풀이·검증 절차 (선형화 QP → 실제 FK 로 h(q + dq) 확인 → 모자라면 보정·축소·정지) 를 그대로 쓰고 장벽만 바꾼다.

대상 점: 손에 쥔 다리의 끝  s(q) = p(q) + R(q)·o_tip + δ
    o_tip: 툴 좌표에서 본 다리 끝 (쥘 때 한 번 잼 — 다리가 손에 고정이라고 가정), δ: 다리 끝 위치 보정 (base 좌표, 기본 0 — 아래)
장벽 (팔 base 좌표, c = 추정한 구멍 축, z_m = 구멍 입구 높이, a = s_z − z_m)
    깔때기   h = (ρ(a)² − ‖s_xy − c_xy‖²) / r_b          (제곱 꼴: 축 위에서도 매끈)
             ρ(a) = r_b                         (a ≤ 0: 구멍 안 — 반경 r_b 의 관)
                  = r_b + k·a                   (0 < a ≤ H: 깔때기 벽, 높이 1 에 옆으로 k)
                  = r_b + k·H + k_top·(a − H)   (a > H: 위쪽 넓은 사발 — 연속이 되게 이어 붙임)
    기울기   h = sin²θ_max − ‖u_xy‖²,  u = R(q)·ô  (ô: 툴 좌표의 다리 축) — 뒷받침용 (기본 6°)
    깊이     h = a + d_max                      (선택: 명령의 다리 끝이 입구 아래 d_max 보다 더 내려가지 않음 — 걸린 채 계속 누르는 양을 묶음)
    추종 오차 (부모와 같음, 관절별 상자)
QP 가중 wrist_w: 손목 관절 J4–J6 을 고치는 값을 wrist_w² 배 비싸게 → 다리 끝을 팔 몸통 관절(평행이동)로 옮긴다.
    가중 없이는 QP 가 '손목을 꺾어 다리 끝만 옮기는' 값싼 해를 골라 다리가 6° 기울고 벽에서 멈췄음 (2026-11-14 첫 시험).

동작: 조작자의 목표가 깔때기 밖이면 명령은 벽에 사영되어 벽을 따라 미끄러진다 (마찰 없는 가상 깔때기).
벽에서 아래로 미끄러지는 조건 (목표가 옆으로 e, 아래로 z_t 일 때, 작업공간 직선 근사): (a − z_t) > k·(e − ‖s_xy − c_xy‖). 아니면 벽 위에서 멈춘다.
    이 조건은 사영을 '작업공간' 에서 할 때만 맞는다 (cart_slide, v2 — __call__ 설명). QP 만 쓰면 (v1) 관절 공간에서 가장 가까운 해라
    벽에서 서는 일이 생긴다. cart_slide 에서는 조준 오차 e 가 커도 입구 위 ≈ (k·e − k·r_b − |z_t|) / (1 + k²) 높이까지는 내려온다 (입구 아래로는 안 감).

보장 범위: 매 주기 실제 FK 로 확인하는 것은 '명령 상태' 의 다리 끝 s(q_cmd). 실제 다리 끝과의 차이는
    (1) 서보 지연 — 실제 팔은 같은 경로를 늦게 따라가므로 경로 제약에는 영향이 작음,
    (2) 서보 정상 오차·이력 (이 시뮬: 손목 마찰 0.3 N·m ÷ 위치 이득 10 N·m/rad = ±1.7°, 다리 끝에서 ±4–5 mm) — 명령만으로는 못 없앰,
    (3) 손 안 미끄러짐 (다리 끝이 무언가에 닿으면 손 안에서 돈다).
δ (set_tip_bias): (2)(3) 가운데 '천천히 변하는 부분' 을 바깥 측정으로 보정하는 자리 — 실행기가 (실제 다리 끝 − s(q_cmd)) 의 느린 평균을 넣는다.
    빠르게 따라가게 하면 (1) 까지 δ 에 들어가 팔이 마저 움직일 때 벽을 넘는다 — 처음에 관절 오차 q_cmd − q_meas 의 0.2 s 평균으로 보상했다가
    명령의 깔때기 여유가 −10 mm 까지 샜음 (2026-11-14). 구멍 축 c·입구 높이 z_m 이 틀리면 장벽도 그만큼 틀린다 (평가에서 축 오차를 따로 넣음).
"""
from __future__ import annotations

import numpy as np

from casil.teleop_sim.cbf_filter import CbfCommandFilter, _skew


class FunnelCommandFilter(CbfCommandFilter):
    NAMES = ("funnel", "tilt", "depth")

    R_MIN = 5e-5        # 축소 깔때기의 최소 반경 (m) — ε ≥ r_b 이면 '실현 불가' 로 표시하고 이 값으로 둔다 (명령을 축 위로만 묶음)

    def __init__(self, kin, tcp_offset, active=True, rb_mm=1.0, slope=0.5, height_mm=25.0, slope_top=3.0, depth_mm=4.0, tilt_deg=6.0,
                 wrist_w=4.0, step_frac=0.2, e_deg=12.0, gamma=0.2, cart_slide=True, recover=0.0, recover_step_mm=0.1, eps_mm=0.0,
                 qp="hildreth", objective="joint", verify=True, slide_frac=1.0, slide_above_mm=None):
        """eps_mm (선택, 기본 0 = 기존 동작): 추종 오차 상한 ε 만큼 줄인 깔때기 ρ_ε(a) = ρ(a − ε) − ε 를 명령에 건다 (2026-11-15).
            ρ 는 r_b·slope·height·slope_top 으로 정한 '원래 깔때기' F. ρ 가 a 에 대해 비감소이므로 명령 끝점 s 가 ρ_ε 안이고 실제 끝점 s̃ 가
            ‖s̃ − s‖ ≤ ε 이면 s̃ 는 F 안 (증명: ‖s̃_xy − c‖ ≤ ‖s_xy − c‖ + ε ≤ ρ(a − ε) ≤ ρ(ã), ã ≥ a − ε).
            '설계식' 으로 쓸 때는 r_b = 구멍이 받아 주는 폭 w, ε = 추종 오차 상한 → 명령 관 반경 w − ε. ε ≥ r_b 이면 보장 불가 (feasible=False)."""
        super().__init__(kin, tcp_offset, active=active, r_mm=rb_mm, z_mm=0.0, e_deg=e_deg, gamma=gamma, m_mm=None, when="always", qp=qp,
                         objective=objective, verify=verify)              # objective·verify: 원인 가리기 2 차용 (cbf_filter 설명, 기본 = 기존 동작)
        self.eps = float(eps_mm) / 1000.0
        self.feasible = self.eps < rb_mm / 1000.0
        self.step_frac, self.n_slowed = step_frac, 0
        self.cart_slide, self.n_slid = bool(cart_slide), 0                 # False = v1 동작 (QP 만)
        # 약한 사영 (2026-11-16, 원인 가리기 뒤 '두 장점 합치기' 시험용, 기본 = 기존 동작): slide_frac β ∈ [0, 1] = 사영 보정량 (ds − ds0) 에 곱하는 비율,
        # slide_above_mm = 입구 위 높이 a 가 이 값보다 클 때만 사영 (None = 늘). 사영 없이도 QP·FK 확인이 안전을 맡으므로 보장은 그대로.
        self.slide_frac = float(slide_frac)
        self.slide_above = None if slide_above_mm is None else slide_above_mm / 1000.0
        # recover > 0: 추정한 다리 끝이 깔때기 밖일 때 안으로 되돌림 (주기당 비율, cart_slide 필요). 0 = 밖에서는 더 나빠지지 않게만 (v1·v2 동작)
        self.recover, self.recover_step, self.n_recover = float(recover), recover_step_mm / 1000.0, 0
        self.qp_w = np.array([1.0, 1.0, 1.0, wrist_w, wrist_w, wrist_w])
        self.wrist_w = float(wrist_w)
        self.rb, self.k, self.H, self.k_top = rb_mm / 1000.0, float(slope), height_mm / 1000.0, float(slope_top)
        self.d_max = None if depth_mm is None else depth_mm / 1000.0
        self.s2 = None if tilt_deg is None else float(np.sin(np.deg2rad(tilt_deg)) ** 2)
        self.tilt_deg = tilt_deg
        self.delta = np.zeros(3)
        self.closed = True
        self.r_eff = self.rb

    def set_task(self, c_xy, z_mouth, o_tip, axis_tool=None):
        """c_xy: (추정) 구멍 축 xy, z_mouth: 구멍 입구 높이 — 팔 base 좌표. o_tip: 툴 좌표의 다리 끝, axis_tool: 툴 좌표의 다리 축 (기울기 장벽용)."""
        self.c_xy, self.o = np.asarray(c_xy, float).copy(), np.asarray(o_tip, float).copy()
        self.z_t = float(z_mouth)
        self.u_tool = None if axis_tool is None else np.asarray(axis_tool, float) / np.linalg.norm(axis_tool)

    def set_tip_bias(self, delta):
        """다리 끝 위치 보정 δ (base 좌표, m): s(q) 에 더한다. 천천히 변하는 값만 넣을 것 (모듈 설명 참고)."""
        self.delta = np.asarray(delta, float).copy()

    def tip(self, q):
        """보정 없는 기구학 다리 끝 p(q) + R(q)·o_tip (base 좌표)."""
        T = self.kin.fk(q, self.tcp)
        return T[:3, 3] + T[:3, :3] @ self.o

    def radius(self, a):
        """명령에 거는 깔때기 반경과 기울기. eps = 0 이면 원래 깔때기 ρ(a), 아니면 축소 깔때기 ρ_ε(a) = ρ(a − ε) − ε (최소 R_MIN)."""
        if self.eps <= 0.0:
            return self.radius_nominal(a)
        r, dr = self.radius_nominal(a - self.eps)
        r -= self.eps
        if r < self.R_MIN:
            return self.R_MIN, 0.0
        return r, dr

    def radius_nominal(self, a):
        """원래 깔때기 F 의 반경 ρ(a) 와 기울기 dρ/da (실제 다리 끝이 F 안에 있었는지 볼 때 씀)."""
        if a <= 0.0:
            return self.rb, 0.0
        if a <= self.H:
            return self.rb + self.k * a, self.k
        return self.rb + self.k * self.H + self.k_top * (a - self.H), self.k_top

    def __call__(self, q, dq_nom, q_meas, step, t=0.0):
        """깔때기 근처 걸음 제한 (step_frac): 한 주기에 다리 끝이 그 높이의 깔때기 반경 ρ(a) 의 step_frac 배 넘게 움직이지 않게 dq_nom 을 줄인 뒤 부모 절차로.
        이유 (표본화): 원본 속도 한도 60°/s 는 다리 끝에서 한 주기 ≈ 3 mm — 반경 1–3 mm 인 깔때기 아래쪽에서는 선형화 오차(걸음² / r_b)가 장벽 값보다 커서
        매 주기 보정·축소로 넘어가 벽을 따라 '기어감' (기구학 시험: 15 s 에 입구 위 6 mm 에서 정체, 2026-11-14). ρ = 1 mm 에서 0.2 mm/주기 = 20 mm/s."""
        if self.active and self.c_xy is not None and (self.cart_slide or self.step_frac is not None):
            q, dq_nom = np.asarray(q, float), np.asarray(dq_nom, float)
            J, T = self.kin.jacobian(q, self.tcp)
            Ro = T[:3, :3] @ self.o
            Js = J[:3] - _skew(Ro) @ J[3:]
            s = T[:3, 3] + Ro + self.delta
            dxy, a = s[:2] - self.c_xy, float(s[2] - self.z_t)
            rho, drho = self.radius(a)
            if self.cart_slide and self.slide_frac > 0.0 and (self.slide_above is None or a > self.slide_above):
                # 작업공간 사영 (2026-11-14 v2): 원본 걸음의 '다리 끝 변위' 에서 벽(깔때기·깊이 바닥)의 법선 성분만 빼고 관절 걸음으로 되돌린 뒤 QP 로 넘긴다.
                # QP 는 관절 공간에서 가장 가까운 해를 고르므로 그대로 두면 벽에서 '관절 공간 국소 최소' 에 선다 — v1 에서 곧게 내려오는 명령이
                # 윗벽 (d 21 mm · 높이 27.5 mm) 에서 dq = 0 으로 멈췄고 (기구학 재현), 물리에서는 그 자리에서 떨려 다리가 손 안에서 흔들렸다.
                # 깊이 바닥에서도 같은 이유로 명령이 옆으로 흘러 관 벽 (r_b) 에 붙었다. 안전 보장은 그대로 — 뒤의 QP·실제 FK 확인이 최종.
                G = [((rho * rho - float(dxy @ dxy)) / self.rb, np.array([-2.0 * dxy[0], -2.0 * dxy[1], 2.0 * rho * drho]) / self.rb)]
                if self.d_max is not None:
                    G.append((a + self.d_max, np.array([0.0, 0.0, 1.0])))
                ds0 = Js @ dq_nom
                ds = ds0.copy()
                for _ in range(2):
                    for i, (h, g) in enumerate(G):
                        gg = float(g @ g)
                        want = -self.gamma * h if h >= 0 else 0.0
                        if i == 0 and h < 0 and self.recover > 0:
                            # 되돌림 (recover, 2026-11-14 카메라 시험): 다리 끝 추정이 깔때기 밖이면 (바깥 측정 δ 가 바뀌어 밖으로 나온 경우) 안쪽으로 끌어온다.
                            # 부모 QP 는 밖에서는 '더 나빠지지 않게' 만 하므로, 원본 걸음에 되돌리는 변위 (주기당 recover·|h|, 다리 끝 recover_step 이하) 를 넣어 준다
                            want = min(self.recover * (-h), np.sqrt(gg) * self.recover_step)
                            self.n_recover += 1
                        lack = want - float(g @ ds)
                        if lack > 0 and gg > 0:
                            ds = ds + g * (lack / gg)
                if np.max(np.abs(ds - ds0)) > 1e-12:
                    M = Js / self.qp_w ** 2                                 # 손목을 덜 쓰는 가중 유사역행렬
                    dq_nom = dq_nom + M.T @ np.linalg.solve(M @ Js.T + 1e-10 * np.eye(3), self.slide_frac * (ds - ds0))
                    m = float(np.max(np.abs(dq_nom)))
                    if m > step:
                        dq_nom = dq_nom * (step / m)                        # 같은 비율로 줄여도 위 부등식 (우변 ≤ 0) 은 유지됨
                    self.n_slid += 1
            if self.step_frac is not None:
                v = float(np.linalg.norm(Js @ dq_nom))
                cap = self.step_frac * rho
                if v > cap:
                    dq_nom = dq_nom * (cap / v)
                    self.n_slowed += 1
        return super().__call__(q, dq_nom, q_meas, step, t)

    def _geom(self, q, grad=False, ref=None):
        J, T = self.kin.jacobian(q, self.tcp)
        Ro = T[:3, :3] @ self.o
        s = T[:3, 3] + Ro + self.delta
        dxy = s[:2] - self.c_xy
        d = float(np.hypot(dxy[0], dxy[1]))
        a = float(s[2] - self.z_t)
        rho, drho = self.radius(a)
        h = [(rho * rho - d * d) / self.rb, 1.0, 1.0]
        A = np.zeros((3, 6))
        if grad:
            Js = J[:3] - _skew(Ro) @ J[3:]
            A[0] = (2.0 * rho * drho * Js[2] - 2.0 * dxy @ Js[:2]) / self.rb
        if self.s2 is not None and self.u_tool is not None:
            u = T[:3, :3] @ self.u_tool
            h[1] = self.s2 - float(u[:2] @ u[:2])
            if grad:
                A[1] = -2.0 * u[:2] @ (-_skew(u) @ J[3:])[:2]
        if self.d_max is not None:
            h[2] = a + self.d_max
            if grad:
                A[2] = Js[2]
        self._g = (dxy[0], dxy[1], float(s[2]))                           # 기록용: 축 기준 다리 끝 xy, 높이
        self.r_eff = rho
        if not grad:
            return np.array(h), d, float(s[2])
        return np.array(h), d, float(s[2]), A

    # 기록 열은 부모와 같은 자리: d_cmd·d_meas = 다리 끝의 축 이탈, dz_cmd·dz_meas = 입구 위 높이 a, r_eff = 그 높이의 깔때기 반경.
    # 'cmd' 는 명령 상태, 'meas' 는 실제 관절각의 FK — 둘 다 같은 o_tip·δ 를 쓴 값이라 실제 다리 끝과 다를 수 있음 (실제 값은 실행기가 따로 기록)
    def summary(self):
        X = self.trace()
        n = self.n
        out = dict(active=self.active, qp=self.qp, objective=self.objective, verify=self.verify, rb_mm=1000 * self.rb, eps_mm=1000 * self.eps, feasible=bool(self.feasible), slope=self.k, height_mm=1000 * self.H, slope_top=self.k_top,
                   depth_mm=None if self.d_max is None else 1000 * self.d_max, tilt_deg=self.tilt_deg, wrist_w=self.wrist_w,
                   step_frac=self.step_frac, slowed=int(self.n_slowed), cart_slide=self.cart_slide, slid=int(self.n_slid),
                   slide_frac=self.slide_frac, slide_above_mm=None if self.slide_above is None else 1000 * self.slide_above,
                   recover=self.recover, recovered=int(self.n_recover), e_deg=float(np.degrees(self.e_max)), gamma=self.gamma,
                   ticks=int(n["tick"]), modified=int(n["modified"]), corrected=int(n["corrected"]), shrunk=int(n["shrunk"]), hold=int(n["hold"]),
                   qp_fail=int(n["qp_fail"]), exit_funnel=int(n["exit"][0]), exit_tilt=int(n["exit"][1]), exit_depth=int(n["exit"][2]),
                   exit_err=int(n["exit_err"]))
        if len(X) == 0:
            return out
        C = {c: i for i, c in enumerate(self.COLS)}
        d_next = np.hypot(X[:, C["x_cmd"]], X[:, C["y_cmd"]])              # x_cmd·y_cmd·z_cmd·r_eff 는 이번 주기 '뒤' 명령 상태의 값
        a_next = X[:, C["z_cmd"]] - X[:, C["z_t"]]
        margin = X[:, C["r_eff"]] - d_next                                 # 명령의 깔때기 여유 (≥ 0 이면 안)
        d_meas = X[:, C["d_meas"]]
        rho_meas = np.array([self.radius(a)[0] for a in X[:, C["dz_meas"]]])
        out.update(margin_cmd_mm_min=float(1000 * margin.min()), margin_meas_mm_min=float(1000 * (rho_meas - d_meas).min()),
                   a_cmd_mm_min=float(1000 * a_next.min()),
                   d_cmd_mm_end=float(1000 * d_next[-1]), d_meas_mm_end=float(1000 * d_meas[-1]),
                   a_cmd_mm_end=float(1000 * a_next[-1]), a_meas_mm_end=float(1000 * X[-1, C["dz_meas"]]),
                   err_deg_max=float(np.degrees(X[:, C["err"]].max())),
                   lag_xy_mm_max=float(1000 * np.hypot(X[:, C["x_cmd"]] - X[:, C["x_meas"]], X[:, C["y_cmd"]] - X[:, C["y_meas"]]).max()),
                   lag_z_mm_max=float(1000 * np.abs(X[:, C["z_cmd"]] - X[:, C["z_meas"]]).max()),
                   dq_change_deg_max=float(np.degrees(X[:, C["dq_change"]].max())))
        mv = X[:, C["dq_nom"]] > 1e-9
        out["slow_frac"] = float(np.mean(X[mv, C["dq"]] < 0.5 * X[mv, C["dq_nom"]])) if mv.any() else 0.0
        return out
