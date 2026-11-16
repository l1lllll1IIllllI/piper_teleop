"""T4 기술 정책용 안전층 (2026-11-02): 관절 액추에이터 힘(모터 전류 대용)으로 손 외력을 추정하고, 추정 외력 크기에 이산 CBF 상한을 둔다.

동기 (results/t4·exp005 입력 어블레이션 손상 3 건 추적): 정책이 다리를 잠근 뒤 그리퍼를 꽉 쥔 채 1.4–1.6 s 머물며 손이 잠긴 다리에 축 30–60 N +
횡 20 N 을 걸다가, 다리가 패드·상판 접촉의 stick-slip 으로 한 물리 스텝에 6.8 rad/s 로 튀어 weld 토크 4.4 N·m > tau_damage 4.0 → 손상.
손목 토크(joint6 서보 힘)는 패드 미끄러짐으로 ≤ 0.9 N·m 라 체결 토크 상한은 이 그리퍼에서 작동하지 않는다 → 손 외력(힘) 상한.

1) 손 외력 추정 hand_wrench_est (비특권: 관절 액추에이터 힘 + 로봇 동역학 모델):
   MuJoCo  M q̈ = qfrc_actuator + qfrc_passive + qfrc_constraint − qfrc_bias  →  외력(구속) 토크 τ_ext ≈ qfrc_bias − qfrc_actuator − qfrc_passive  (준정적, 관성 무시)
   손 렌치 W (세계 좌표, 힘 3 + 토크 3, '환경이 손에 가하는' 렌치):  Jᵀ W = τ_ext  →  W = (Jᵀ)⁺ τ_ext   (TCP 사이트 자코비안 6×6, 감쇠 최소제곱)
   보정 못 하는 것: 관절 frictionloss(0.3 N·m, 구속 항에 섞임)·관성·1 ms 지연 → 오차는 검증 스크립트(특권 접촉력 비교)로 측정해 보고.
2) 이산 CBF HandForceCBF: p = ||F_est|| (힘 크기), h = F_cap − p ≥ 0.
   '멈춤(stall)' 모델: 명령 ctrl = q + Δq 가 들어가면 (팔이 못 움직일 때) 다음 서보 힘은 f⁺ = kp ⊙ Δq 이므로
   τ_ext⁺ = τ_ext + f − kp ⊙ Δq,  F⁺ = F + B_f (f − kp ⊙ Δq)  (B_f = (Jᵀ)⁺ 의 힘 행 3×6, f = 현재 액추에이터 힘)
   n 방향으로 선형화: p⁺ ≈ p + n·B_f f − (n·B_f)(kp ⊙ Δq) = p + d + c·Δq.   조건 h⁺ ≥ (1−γ) h  ⇔  c·Δq ≤ γ h − d.
   n = 현재 명령으로 멈췄을 때의 예측 힘 F⁺ 의 방향 (예측 힘이 작으면 현재 힘 방향, 그것도 작으면 +z) — 예측점에서의 선형화라
   현재 힘이 0 인 자유공간에서도 '멈추면 생길 힘' 의 방향을 제약한다.
   한 번의 반공간 투영 Δq ← Δq − max(0, c·Δq − (γh − d))/||c||² · c (닫힌 형식) 은 관절 공간의 최소 보정이 힘을 줄이기보다 '돌릴' 수 있어
   ||F⁺|| 가 상한을 넘을 수 있다 → 예측 힘 방향 n 을 갱신하며 반공간 투영을 최대 12 회 반복 (공 ⊂ 각 반공간이므로 수렴 시 ||F⁺|| ≤ ρ,
   ρ = γ F_cap + (1−γ) p). 결과는 가능해이며 정확한 최소 노름 해는 아님 (보정량은 info 로 기록).
   자유공간에서는 F ≈ 0 이라 h 가 크고, 조건은 '지금 멈추더라도 F_cap 을 넘지 않을 명령' 으로 보수적(교착 가능성은 평가로 측정).
   그리퍼 명령은 건드리지 않는다. joint6 도 Δq 에 포함되지만 힘 행만 제약하므로 비틀림 토크는 제한하지 않는다.
보장 범위: 준정적·멈춤 모델 아래의 1 스텝 조건. 충격(1 ms 스파이크)·마찰 stick-slip·추정 오차는 모델 밖 → '손상 0' 은 보장이 아니라 측정 대상.
"""
from __future__ import annotations
import numpy as np
import mujoco


def hand_wrench_est(env, a, damping=1e-6):
    """(W (6,) 세계 좌표 [F, M], B = (Jᵀ)⁺ (6×6), f_act (6,) 현재 액추에이터 힘). 비특권: 액추에이터 힘·모델 바이어스·수동력·자코비안만 사용."""
    m, d = env.model, env.data
    dof = env.dadr[a]
    jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
    mujoco.mj_jacSite(m, d, jp, jr, env.tcp[a])
    J = np.vstack([jp[:, dof], jr[:, dof]])                       # 6×6
    f_act = np.asarray(d.actuator_force[env.act[a]], float)
    tau_ext = d.qfrc_bias[dof] - d.qfrc_actuator[dof] - d.qfrc_passive[dof]
    JT = J.T
    B = np.linalg.solve(JT.T @ JT + damping * np.eye(6), JT.T)     # (Jᵀ)⁺ = (J Jᵀ + λI)⁻¹ J  (6×6, J 정방이면 ≈ J⁻ᵀ)
    return B @ tau_ext, B, f_act


class HandForceCBF:
    """손 외력 크기 상한 이산 CBF. filter(env, a, dq_ref) → (dq, info)."""

    name = "hand_force_cbf"

    def __init__(self, env, f_cap=20.0, gamma=1.0, min_norm=0.5):
        self.f_cap, self.gamma, self.min_norm = float(f_cap), float(gamma), float(min_norm)
        m = env.model
        # position 액추에이터 kp (gainprm[0]) — 서보 '멈춤' 모델 f⁺ = kp ⊙ Δq
        self.kp = {aa: np.array([m.actuator_gainprm[i, 0] for i in env.act[aa]], float) for aa in env.act}
        self.reset()

    def reset(self):
        self.n_steps = self.n_intervened = 0
        self.max_p = 0.0; self.min_h = np.inf; self.max_corr = 0.0; self.sum_corr = 0.0

    def filter(self, env, a, dq_ref):
        dq_ref = np.asarray(dq_ref, float)
        W, B, f = hand_wrench_est(env, a)
        F = W[:3]
        p = float(np.linalg.norm(F))
        h = self.f_cap - p
        rho = self.gamma * self.f_cap + (1.0 - self.gamma) * p                 # h⁺ ≥ (1−γ)h ⇔ ||F⁺|| ≤ ρ
        Bf, kp = B[:3], self.kp[a]
        dq = dq_ref.copy()
        it = 0
        for it in range(1, 13):
            F_pred = F + Bf @ (f - kp * dq)                                     # 이 명령으로 멈췄을 때의 예측 힘
            p_pred = float(np.linalg.norm(F_pred))
            if p_pred <= rho + 1e-9:
                break
            n = F_pred / p_pred if p_pred > self.min_norm else (F / p if p > self.min_norm else np.array([0.0, 0.0, 1.0]))
            nB = n @ Bf                                                         # (6,)
            c = -nB * kp
            cc = float(c @ c)
            if cc < 1e-12:
                break
            viol = float(n @ F_pred) - rho                                      # n·F⁺(dq) − ρ > 0 → 반공간 밖
            dq = dq - viol / cc * c
        corr = float(np.linalg.norm(dq - dq_ref))
        self.n_steps += 1; self.n_intervened += int(corr > 1e-9)
        self.max_p = max(self.max_p, p); self.min_h = min(self.min_h, h); self.max_corr = max(self.max_corr, corr); self.sum_corr += corr
        return dq, dict(p=p, h=h, rho=rho, intervened=bool(corr > 1e-9), corr=corr, F=F, iters=it)

    def stats(self):
        return dict(safety_steps=self.n_steps, safety_intervened=self.n_intervened, safety_max_force=round(self.max_p, 2),
                    safety_min_h=round(float(self.min_h), 2) if np.isfinite(self.min_h) else None,
                    safety_max_corr_rad=round(self.max_corr, 4), safety_mean_corr_rad=round(self.sum_corr / max(1, self.n_steps), 5))


class WristTorqueCBF:
    """손목(joint6) 토크 상한 이산 CBF (원안의 '체결 토크 상한'). h = τ_cap − |τ6|, τ6 = 액추에이터 힘(= 손목 토크 추정, 비특권).
    서보 모델 (속도 유지): 명령 ctrl6 = q6 + Δq6 뒤 τ6⁺ = kp6·Δq6 − kv6·ω6 (ω6 = 현재 관절 속도가 한 스텝 유지된다고 봄).
      자유 회전(ω 3 rad/s, 전문가 lead 0.5 rad): τ⁺ ≈ 5 − 4.5 = 0.5 N·m → 간섭 없음. 다리가 잠겨 멈추면(ω → 0): τ⁺ = kp6·Δq6 → Δq6 가 상한에 묶임.
    조건 |τ6⁺| ≤ ρ = γ τ_cap + (1−γ)|τ6|  ⇔  Δq6 ∈ [(−ρ + kv6 ω6)/kp6, (ρ + kv6 ω6)/kp6]  → clip (1 차원).
    한계: 패드 미끄러짐(≈0.6–0.9 N·m)이 이미 토크를 제한하는 그리퍼에서는 τ6 자체가 상한에 거의 안 닿음 — 이 필터는 '멈춘 관절을 계속 미는 명령' 을 줄인다."""

    name = "wrist_torque_cbf"

    def __init__(self, env, tau_cap=1.2, gamma=1.0):
        self.tau_cap, self.gamma = float(tau_cap), float(gamma)
        m = env.model
        self.kp = {aa: float(m.actuator_gainprm[env.act[aa][5], 0]) for aa in env.act}
        self.kv = {aa: float(-m.actuator_biasprm[env.act[aa][5], 2]) for aa in env.act}      # position 액추에이터 bias = [0, −kp, −kv]
        self.reset()

    def reset(self):
        self.n_steps = self.n_intervened = 0
        self.max_tau = 0.0; self.min_h = np.inf; self.max_corr = 0.0; self.sum_corr = 0.0

    def filter(self, env, a, dq_ref):
        dq = np.asarray(dq_ref, float).copy()
        tau = float(env.wrist_torque_est(a))
        w = float(env.data.qvel[env.dadr[a][5]])
        h = self.tau_cap - abs(tau)
        rho = self.gamma * self.tau_cap + (1.0 - self.gamma) * abs(tau)
        lo, hi = (-rho + self.kv[a] * w) / self.kp[a], (rho + self.kv[a] * w) / self.kp[a]
        dq[5] = float(np.clip(dq[5], lo, hi))
        corr = abs(dq[5] - dq_ref[5])
        self.n_steps += 1; self.n_intervened += int(corr > 1e-9)
        self.max_tau = max(self.max_tau, abs(tau)); self.min_h = min(self.min_h, h); self.max_corr = max(self.max_corr, corr); self.sum_corr += corr
        return dq, dict(tau=tau, h=h, rho=rho, lo=lo, hi=hi, intervened=bool(corr > 1e-9), corr=corr)

    def stats(self):
        return dict(safety_steps=self.n_steps, safety_intervened=self.n_intervened, safety_max_tau=round(self.max_tau, 3),
                    safety_min_h=round(float(self.min_h), 3) if np.isfinite(self.min_h) else None,
                    safety_max_corr_rad=round(self.max_corr, 4), safety_mean_corr_rad=round(self.sum_corr / max(1, self.n_steps), 5))


class Both:
    """힘 CBF 뒤 손목 토크 CBF (토크 clip 은 Δq6 만 바꾸므로 힘 제약을 조금 어길 수 있음 — 통계는 둘 다 기록)."""

    name = "both"

    def __init__(self, env, f_cap=20.0, gamma=1.0, tau_cap=1.2, tau_gamma=None):
        self.force = HandForceCBF(env, f_cap=f_cap, gamma=gamma)
        self.torque = WristTorqueCBF(env, tau_cap=tau_cap, gamma=gamma if tau_gamma is None else tau_gamma)

    def reset(self):
        self.force.reset(); self.torque.reset()

    def filter(self, env, a, dq_ref):
        dq, i1 = self.force.filter(env, a, dq_ref)
        dq, i2 = self.torque.filter(env, a, dq)
        return dq, dict(force=i1, torque=i2, intervened=i1["intervened"] or i2["intervened"])

    def stats(self):
        s1, s2 = self.force.stats(), self.torque.stats()
        return dict(safety_steps=s1["safety_steps"], safety_intervened=s1["safety_intervened"], safety_intervened_tau=s2["safety_intervened"],
                    safety_max_force=s1["safety_max_force"], safety_min_h=s1["safety_min_h"], safety_max_tau=s2["safety_max_tau"], safety_min_h_tau=s2["safety_min_h"],
                    safety_max_corr_rad=max(s1["safety_max_corr_rad"], s2["safety_max_corr_rad"]), safety_mean_corr_rad=s1["safety_mean_corr_rad"] + s2["safety_mean_corr_rad"])


KINDS = {"hand_force_cbf": HandForceCBF, "wrist_torque_cbf": WristTorqueCBF, "both": Both}


def make_safety(env, spec):
    """skill_policy["safety"] = {"kind": "hand_force_cbf"|"wrist_torque_cbf"|"both", ...인자} → 필터 인스턴스. None/{} → None. 기본 kind = hand_force_cbf."""
    if not spec:
        return None
    kind = spec.get("kind", "hand_force_cbf")
    if kind not in KINDS:
        raise ValueError(f"모르는 안전층 {kind!r} (가능: {sorted(KINDS)})")
    kw = {k: v for k, v in spec.items() if k != "kind"}
    return KINDS[kind](env, **kw)
