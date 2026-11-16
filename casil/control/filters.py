"""정책 행동 보정 계층: 단순 lead 제한 / 해석적 이산 CBF.

행동 공간: Δx_d (setpoint 증분, m), 20 Hz.  하위 임피던스: F_cmd = Kp (x_d − x) − Kd ẋ.
힘 모델 (구속 방향 준정적, 최악 '막힘' 가정): 펙이 움직이지 못하면 펙이 받는 접촉력은
    F_{k+1} = F_k − Kp Δx_d          (F: 펙이 받는 힘, 부호는 env 의 contact force 와 같음)
축별 안전함수 (i ∈ {x,y,z}, s ∈ {+1,−1}):  h_i^s = F_lim − s F_i  ≥ 0
이산 CBF 조건 h_{k+1} ≥ (1−γ) h_k  ⇒  s Kp Δ_i ≥ −γ h_i^s
    ⇒  −γ (F_lim − F_i)/Kp ≤ Δ_i ≤ γ (F_lim + F_i)/Kp
QP min ||Δ − Δ_ref||² s.t. 위 상·하한 은 축별 box 이므로 해는 clip 이다 (수치 최적화 불필요).
상·하한은 F_lim > 0 이면 항상 공존하지만, 행동 한계 |Δ_i| ≤ max_delta 와 충돌할 수 있다
(예: F_i 가 F_lim + Kp·max_delta/γ 이상) → 행동 한계 안에서 가장 안전한 값으로 포화하고 opt_failure 로 센다.

보장 범위 (주장하지 않는 것):
- 위 모델은 '막힘' 가정의 선형 근사다. 자유공간에서는 보수적이고, 충격·마찰 stick-slip·관성·물리 스텝(1 kHz) 사이의 peak 는 모델 밖이다.
- F_k 에 측정 F/T(노이즈·bias·LPF 지연) 또는 임피던스 모델 추정치를 쓴다 — 오차만큼 조건이 틀릴 수 있다.
- 따라서 '30 N 위반 없음'은 보장이 아니라 실험으로 측정하는 대상이다. 축별 한계는 ||F||_2 한계의 √3 배까지 허용할 수 있다.

정보 접근: 필터는 policy obs 중 허용된 키만 받는다 (priv_* 는 제거 후 전달).
"""
import time
import numpy as np

ALLOWED_KEYS = ("tip_rel_hole_est", "tip_vel", "setpoint_lead", "t_frac", "force")


class FilteredPolicy:
    def __init__(self, policy, flt):
        self.policy, self.flt = policy, flt
        self.last_controller = None

    def reset(self):
        self.policy.reset()
        self.flt.reset()

    @property
    def mode_name(self):
        return getattr(self.policy, "mode_name", "-")

    def act(self, obs):
        a_ref = self.policy.act(obs)
        safe_obs = {k: obs[k] for k in ALLOWED_KEYS if k in obs}   # 특권 정보 차단
        t0 = time.perf_counter()
        a, info = self.flt.filter(a_ref, safe_obs)
        info["ms"] = (time.perf_counter() - t0) * 1e3
        self.last_controller = info
        return a


class _Base:
    def __init__(self, env_cfg, f_lim=25.0, force_source="measured_ft"):
        self.kp, self.dmax, self.f_lim = env_cfg.kp, env_cfg.max_delta, f_lim
        assert force_source in ("measured_ft", "proprio_impedance_model")
        self.force_source = force_source

    def reset(self):
        pass

    def force(self, obs):
        if self.force_source == "measured_ft":
            return np.asarray(obs["force"], dtype=np.float64)
        return -self.kp * np.asarray(obs["setpoint_lead"], dtype=np.float64)   # 막힘 가정의 임피던스 힘

    def _finish(self, a_ref, lo, hi, active=True):
        d_ref = np.clip(a_ref, -1, 1) * self.dmax
        infeasible = (lo > self.dmax) | (hi < -self.dmax)
        lo_c, hi_c = np.clip(lo, -self.dmax, self.dmax), np.clip(hi, -self.dmax, self.dmax)
        d = np.clip(d_ref, lo_c, hi_c)
        corr = np.linalg.norm(d - d_ref)
        h = self.f_lim - np.abs(self._F)
        return d / self.dmax, dict(correction_norm=corr * 1e3, intervened=bool(corr > 1e-9), opt_failed=bool(infeasible.any()),
                                    h_min=float(h.min()), h_norm=float(h.min() / self.f_lim), active=bool(active),
                                    pred_err=None, f_used=self._F.tolist())


class LeadLimit(_Base):
    """단순 제한: 다음 setpoint lead 가 Kp|lead_i| ≤ F_lim 이 되게 Δ 를 clip (힘 측정 없음, 고유수용만)."""
    name = "simple_limit"

    def __init__(self, env_cfg, f_lim=25.0):
        super().__init__(env_cfg, f_lim, "proprio_impedance_model")

    def filter(self, a_ref, obs):
        lead = np.asarray(obs["setpoint_lead"], dtype=np.float64)
        self._F = -self.kp * lead
        lim = self.f_lim / self.kp
        return self._finish(a_ref, -lim - lead, lim - lead)


class ContactSpeedLimit(_Base):
    """단순 제한(진단 기반 추가 비교군): 측정 F_z > 접촉 임계값이면 횡방향 setpoint 증분과 횡방향 lead 를 제한.
    근거: 기본 정책의 30 N 위반은 횡 이동 중 펙이 구멍에 떨어지며 벽과 충돌하는 순간의 spike (준정적 힘 모델 밖)."""
    name = "simple_limit"

    def __init__(self, env_cfg, dxy_max=0.001, lead_xy_max=0.006, contact_fz=1.5):
        super().__init__(env_cfg, f_lim=env_cfg.kp * lead_xy_max, force_source="measured_ft")
        self.dxy_max, self.lead_xy_max, self.contact_fz = dxy_max, lead_xy_max, contact_fz

    def filter(self, a_ref, obs):
        F = self.force(obs)
        self._F = F
        lo, hi = np.full(3, -np.inf), np.full(3, np.inf)
        contact = F[2] > self.contact_fz
        if contact:
            lead = np.asarray(obs["setpoint_lead"], dtype=np.float64)
            lo[:2] = np.maximum(-self.dxy_max, -self.lead_xy_max - lead[:2])
            hi[:2] = np.minimum(self.dxy_max, self.lead_xy_max - lead[:2])
            hi[:2] = np.maximum(hi[:2], lo[:2])   # lead 가 이미 한계를 넘으면 줄이는 방향만 허용
        return self._finish(a_ref, lo, hi, active=contact)


class VelocityCBF(_Base):
    """접촉 중 횡 속도 이산 CBF:  h(v) = v_max² − ||v_xy||².

    임피던스 동역학 (축 x,y 각각, 자유 운동 모델; 접촉 마찰·충돌력은 외란 w 로 미모델):
        m v̇ = Kp (x_d − x) − Kd v  ,  e := x − x_d  ⇒  d/dt [e, v] = A [e, v],  A = [[0, 1], [−Kp/m, −Kd/m]]
    정책 스텝 동안 x_d 는 x_d,k + Δ 로 고정 (zero-order hold, T = 50 ms). 따라서 τ ∈ [0, T] 에서
        v(τ) = c(τ) (lead_k + Δ) + d(τ) v_k ,   c(τ) = −[e^{Aτ}]_{21} > 0 ,  d(τ) = [e^{Aτ}]_{22}
    (lead_k = x_d,k − x_k). v(τ) 는 Δ 에 대해 affine 이고 두 축의 계수가 같으므로 ||v(τ)|| ≤ r 은 Δ_xy 의 원판 제약이다.
    이산 CBF 조건 h(v_{k+1}) ≥ (1−γ) h(v_k)  ⇔  ||v_{k+1}||² ≤ r² := γ v_max² + (1−γ)||v_k||²  (r² ≥ γ v_max² > 0 이라 항상 공집합 아님).
    스텝 사이 peak 를 위해 τ_j = jT/8 (j=1..8) 모두에 같은 r 을 적용 (샘플링 근사 — 연속 시간 보장 아님).
    QP  min ||Δ − Δ_ref||²  s.t. 원판 8개 ∩ |Δ_i| ≤ 4 mm  는 2D 이므로 활성 제약 후보 열거로 정확히 푼다.
    교집합이 비면(행동 한계 때문에 조건 만족 불가) Dykstra 근사해로 포화하고 opt_failed 로 센다.

    활성 조건 (EXP-015/016 과 동일): 측정 F_z > 1.5 N. 속도는 엔코더 속도(tip_vel, 시뮬레이션에서 노이즈 없음).
    보장하지 않는 것: 마찰·stick-slip·충돌력(w), 액추에이터 포화(80 N)·lead clip(5 cm), 측정 F_z 로 판정한 모드 전환 지연,
    샘플 사이 속도. 모델 예측 오차는 pred_err (예측 v_{k+1} vs 다음 관측 속도)로 매 스텝 기록해 실험적으로 평가한다.

    마찰 인지 모델 (mu_min > 0, EXP-020..022):  m v̇ = Kp L_eff − Kd v ,  s := μ_min F_z,meas / Kp  (마찰력을 lead 길이로 환산)
      Coulomb 마찰 크기 μ F_n 을 횡 구동에서 빼면 정책 스텝 동안 상수 힘이므로 setpoint 를 s 만큼 당긴 것과 같다.
      - 미끄럼 (||v_k|| > v_stick): 마찰은 −v̂_k 방향 상수  →  L_eff = L − s v̂_k  (Δ 에 affine, 원판 중심만 +s v̂_k 이동)
      - 정지   (||v_k|| ≤ v_stick): 마찰은 구동력 반대 방향  →  L_eff = L·max(0, 1 − s/||L||)  (soft-threshold).
        v_k≈0 이면 ||c L_eff|| ≤ r  ⇔  ||L|| ≤ s + r/c  (원판 반지름 +s, 정확). d v_k/c 항은 그대로 두는 근사.
      μ_min 은 무작위화 범위의 하한(0.3) — 에피소드별 실제 μ 가 아니라 설계 시 아는 사전 정보. μ ≥ μ_min 이면 마찰을 작게 잡아
      속도를 크게 예측하므로 마찰 크기에 대해서는 안전 측. 미끄럼 중 속도 반전 시 모델 마찰이 반대로 남아 속도를 과대 예측(안전 측).
      안전 측이 아닌 경우: 측정 F_z 의 bias·노이즈·LPF 지연(과대 측정 시 마찰 과대), F_z 가 바닥 수직항력이 아닐 때
      (구멍 벽 마찰 등), 구멍 가장자리에서 지지가 사라져 마찰이 스텝 중 소멸할 때. 실험으로 측정한다.
    """
    name = "analytic_cbf"

    def __init__(self, env_cfg, v_max=0.02, gamma=0.3, mass=1.1, contact_fz=1.5, n_samples=8, iters=200,
                 mu_min=0.0, v_stick=0.001):
        super().__init__(env_cfg, f_lim=1.0, force_source="measured_ft")
        from scipy.linalg import expm
        self.v_max, self.gamma, self.contact_fz, self.iters = v_max, gamma, contact_fz, iters
        self.mu_min, self.v_stick = mu_min, v_stick
        T = env_cfg.physics_dt * env_cfg.substeps
        A = np.array([[0.0, 1.0], [-env_cfg.kp / mass, -env_cfg.kd / mass]])
        taus = T * np.arange(1, n_samples + 1) / n_samples
        Phi = [expm(A * t) for t in taus]
        self.c = np.array([-P[1, 0] for P in Phi])
        self.d = np.array([P[1, 1] for P in Phi])
        assert np.all(self.c > 0)
        self._pred = None

    def reset(self):
        self._pred = None

    def _project(self, d_ref, centers, radii, tol=1e-10):
        """원판들 ∩ box 위로의 정확한 유클리드 투영 (2D 볼록 QP, 활성 제약 ≤2 개 후보 열거).
        후보: d_ref, 각 원/변 위 투영, 원-원·원-변 교점, box 꼭짓점 → 가능한 것 중 최근접.
        가능한 후보가 없으면(교집합 공집합) Dykstra 결과(제약 위반 최소화 근사)를 반환하고 viol>0."""
        dm = self.dmax
        def feasible(p):
            return np.all(np.abs(p) <= dm + tol) and all(np.linalg.norm(p - c) <= r + tol for c, r in zip(centers, radii))
        cands = [d_ref]
        for c, r in zip(centers, radii):
            off = d_ref - c; n = np.linalg.norm(off)
            cands.append(c + (off / n * r if n > 0 else np.array([r, 0.0])))
        lines = [(0, s * dm) for s in (-1, 1)] + [(1, s * dm) for s in (-1, 1)]   # (축, 값)
        for ax_, val in lines:
            p = d_ref.copy(); p[ax_] = val; cands.append(p)
        for i in range(len(centers)):
            for j in range(i + 1, len(centers)):
                cands += _circle_circle(centers[i], radii[i], centers[j], radii[j])
            for ax_, val in lines:
                cands += _circle_line(centers[i], radii[i], ax_, val)
        cands += [np.array([sx * dm, sy * dm]) for sx in (-1, 1) for sy in (-1, 1)]
        feas = [p for p in cands if feasible(p)]
        if feas:
            return min(feas, key=lambda p: np.linalg.norm(p - d_ref)), 0.0
        return self._project_dykstra(d_ref, centers, radii)

    def _project_dykstra(self, d_ref, centers, radii):
        """Dykstra 교대 투영 (교집합이 비었을 때의 대체 경로)."""
        sets = [("disk", c, r) for c, r in zip(centers, radii)] + [("box", None, None)]
        x = d_ref.copy()
        incr = [np.zeros(2) for _ in sets]
        for _ in range(self.iters):
            x_prev = x.copy()
            for i, (kind, c, r) in enumerate(sets):
                y = x + incr[i]
                if kind == "box":
                    p = np.clip(y, -self.dmax, self.dmax)
                else:
                    off = y - c
                    n = np.linalg.norm(off)
                    p = y if n <= r else c + off * (r / n)
                incr[i] = y - p
                x = p
            if np.linalg.norm(x - x_prev) < 1e-10:
                break
        viol = max([max(0.0, np.linalg.norm(x - c) - r) for c, r in zip(centers, radii)] + [max(0.0, np.abs(x).max() - self.dmax)])
        return x, viol

    def filter(self, a_ref, obs):
        lead = np.asarray(obs["setpoint_lead"], dtype=np.float64)[:2]
        v = np.asarray(obs["tip_vel"], dtype=np.float64)[:2]
        F = np.asarray(obs["force"], dtype=np.float64)
        self._F = F
        pred_err = None if self._pred is None else float(np.linalg.norm(v - self._pred))
        d_ref = np.clip(a_ref, -1, 1) * self.dmax
        d = d_ref.copy()
        h = self.v_max ** 2 - float(v @ v)
        active = F[2] > self.contact_fz
        s = self.mu_min * max(F[2], 0.0) / self.kp if active else 0.0   # 접촉 판정 시에만 마찰 반영
        sliding = float(np.linalg.norm(v)) > self.v_stick
        opt_failed = False
        if active:
            r = np.sqrt(self.gamma * self.v_max ** 2 + (1 - self.gamma) * float(v @ v))
            shift = s * v / np.linalg.norm(v) if (s > 0 and sliding) else np.zeros(2)
            grow = s if (s > 0 and not sliding) else 0.0
            centers = [-lead - dj * v / cj + shift for cj, dj in zip(self.c, self.d)]
            radii = [r / cj + grow for cj in self.c]
            d[:2], viol = self._project(d_ref[:2], centers, radii)
            opt_failed = viol > 1e-7
        self._pred = self.c[-1] * self._lead_eff(lead + d[:2], v, s, sliding) + self.d[-1] * v
        corr = np.linalg.norm(d - d_ref)
        return d / self.dmax, dict(correction_norm=corr * 1e3, intervened=bool(corr > 1e-9), opt_failed=bool(opt_failed),
                                    h_min=h, h_norm=h / self.v_max ** 2, active=bool(active), pred_err=pred_err,
                                    v_xy=float(np.linalg.norm(v)), f_used=F.tolist(), fric_lead_m=s,
                                    stuck=bool(active and not sliding))

    @staticmethod
    def _lead_eff(L, v, s, sliding):
        """마찰 반영 유효 lead (s=0 이면 L 그대로)."""
        if s <= 0:
            return L
        if sliding:
            return L - s * v / np.linalg.norm(v)
        n = np.linalg.norm(L)
        return L * max(0.0, 1.0 - s / n) if n > 0 else L


class AdaptiveVelocityCBF(VelocityCBF):
    """마찰 인지 속도 CBF + 정지 중 μ 온라인 추정 (EXP-023..025).

    추정 원리 (정지마찰 하한): 접촉 중 정책 한 스텝 동안 펙이 움직이지 않았다면(||v_{k−1}||, ||v_k|| ≤ v_stick)
    그 스텝에 가한 횡 구동력 Kp||L|| (Kd v ≈ 0) 은 정지마찰로 버텨진 것이므로  μ F_z ≥ Kp ||L||  ⇒  μ ≥ Kp||L|| / F_z.
        μ̂_k = clip( max(μ̂_{k−1}, Kp·min(||L_{k−1}||, ||lead_k||) / (max(F_z,k−1, F_z,k) + margin)), μ_min, μ_max )
    - L_{k−1} = 직전 스텝에 실제로 명령한 lead (lead_{k−1}+Δ_{k−1}), lead_k = 스텝 끝 lead — 둘 중 작은 값 (보수적).
    - F_z 는 최근 n_settle(=3) 스텝 중 최대값 + margin (측정 F_z 를 작게 읽으면 μ̂ 가 커지는 것을 막음), 그 n_settle 스텝 모두
      접촉 중일 때만 갱신 (접촉 직후 LPF 지연: α=0.5 → 3 스텝 후 잔여 12.5 %).
      margin = 3·sqrt(σ_bias² + (σ_noise·sqrt(α/(2−α)))²) = 3·sqrt(0.3² + 0.115²) ≈ 0.96 → 1.0 N (센서 사양에서 유도).
      개정 이력: 초기 설계(margin 0.5 N, 2 스텝)는 단위 검증에서 μ̂ 가 실제 μ 를 최대 17 % 넘었다
      (bias −0.48 N + 접촉 직후 LPF 지연; 정답 접촉력의 |F_t|/F_n 은 μ 이하였음 — 원인은 F_z 측정 오차). val/test 실행 전 수정.
    - 갱신은 표면 위(구멍 추정 기준 tip z ≥ z_surface_min)에서만: 구멍 안에서는 횡력을 벽 수직항력이 버텨 μ 와 무관.
    - μ̂ 는 에피소드 내 단조 증가 하한 → μ̂ ≤ μ (가정이 맞으면). 사용처는 부모 클래스의 s = μ̂ F_z,meas / Kp.
    탈출 동작: 정지 중 CBF 가 허용하는 구동력은 μ̂F_z + Kp r/c 이므로, 그래도 정지하면 μ̂ 가 올라가 다음 스텝 허용치가 커진다.
    안전 측이 아닌 경우: margin 을 넘는 F_z 오차, 벽·모서리 걸림을 '표면 위 정지'로 오판, MuJoCo 연성 접촉의 비정상 정지,
    μ_max(무작위화 상한 0.8) 를 넘는 실제 마찰은 없다고 가정. 실제 μ 와의 비교는 특권 정보로 사후 검증만 한다.
    """

    def __init__(self, env_cfg, v_max=0.02, gamma=0.3, mu_min=0.3, mu_max=0.8, fz_margin=1.0, z_surface_min=-0.0002,
                 n_settle=3, xy_clear_min=0.0, **kw):
        """xy_clear_min (개정 1, EXP-026..028): 구멍 추정 위치와의 축별 최대 거리 max(|dx|,|dy|) 가 이 값 이상일 때만 갱신.
        펙(반폭 10 mm)과 구멍(반폭 10.6 mm)의 정사각 단면이 겹칠 수 있는 범위 20.6 mm + 추정 오차 3σ 4.5 mm → 26 mm.
        EXP-023..025 val 에서 μ̂ > μ 갱신의 65/77 이 펙-구멍 겹침(가장자리 걸림)이었기 때문. 0 이면 조건 없음(기존 동작)."""
        super().__init__(env_cfg, v_max, gamma, mu_min=mu_min, **kw)
        self.mu_floor, self.mu_max, self.fz_margin, self.z_surface_min = mu_min, mu_max, fz_margin, z_surface_min
        self.n_settle, self.xy_clear_min = n_settle, xy_clear_min
        self.reset()

    def reset(self):
        super().reset()
        self.mu_min = self.mu_floor   # 부모 클래스가 쓰는 μ (= 현재 μ̂)
        self._prev = None
        self._fz_hist = []
        self.n_updates = 0

    def filter(self, a_ref, obs):
        lead = np.asarray(obs["setpoint_lead"], dtype=np.float64)
        v = np.asarray(obs["tip_vel"], dtype=np.float64)[:2]
        Fz = float(obs["force"][2])
        rel = np.asarray(obs["tip_rel_hole_est"], dtype=np.float64)
        on_surface = float(rel[2]) >= self.z_surface_min and float(np.max(np.abs(rel[:2]))) >= self.xy_clear_min
        self._fz_hist = (self._fz_hist + [Fz])[-self.n_settle:]
        settled = len(self._fz_hist) == self.n_settle and min(self._fz_hist) > self.contact_fz
        p = self._prev
        if (p is not None and settled and p["on_surface"] and on_surface
                and p["v"] <= self.v_stick and np.linalg.norm(v) <= self.v_stick):
            L = min(p["L_cmd"], float(np.linalg.norm(lead[:2])))
            bound = self.kp * L / (max(self._fz_hist) + self.fz_margin)
            if bound > self.mu_min:
                self.mu_min = min(bound, self.mu_max)
                self.n_updates += 1
        a, info = super().filter(a_ref, obs)
        self._prev = dict(contact=Fz > self.contact_fz, on_surface=on_surface, v=float(np.linalg.norm(v)), Fz=Fz,
                          L_cmd=float(np.linalg.norm(lead[:2] + a[:2] * self.dmax)))
        info.update(mu_hat=self.mu_min, mu_updates=self.n_updates)
        return a, info


def _circle_circle(c1, r1, c2, r2):
    d = np.linalg.norm(c2 - c1)
    if d == 0 or d > r1 + r2 or d < abs(r1 - r2):
        return []
    a = (r1 ** 2 - r2 ** 2 + d ** 2) / (2 * d)
    h = np.sqrt(max(r1 ** 2 - a ** 2, 0.0))
    u = (c2 - c1) / d
    m = c1 + a * u
    perp = np.array([-u[1], u[0]])
    return [m + h * perp, m - h * perp]


def _circle_line(c, r, ax_, val):
    dd = val - c[ax_]
    if abs(dd) > r:
        return []
    s = np.sqrt(r ** 2 - dd ** 2)
    out = []
    for sg in (-1, 1):
        p = np.empty(2); p[ax_] = val; p[1 - ax_] = c[1 - ax_] + sg * s
        out.append(p)
    return out


class DiscreteCBF(_Base):
    name = "analytic_cbf"

    def __init__(self, env_cfg, f_lim=25.0, gamma=0.3, force_source="measured_ft"):
        super().__init__(env_cfg, f_lim, force_source)
        self.gamma = gamma

    def filter(self, a_ref, obs):
        F = self.force(obs)
        self._F = F
        lo = -self.gamma * (self.f_lim - F) / self.kp
        hi = self.gamma * (self.f_lim + F) / self.kp
        return self._finish(a_ref, lo, hi)
