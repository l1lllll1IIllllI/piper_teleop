"""보정 제어기 단위 검증 (실제 MuJoCo 환경 사용, 결과는 runs/ 에 기록하지 않음).

  python tests/test_filters.py
1) 속도 CBF 의 임피던스 자유운동 예측 v_{k+1} 이 접촉 없는 MuJoCo 진행과 일치하는가
2) Dykstra 투영이 격자 탐색 최적해와 일치하는가 (원판들 ∩ box)
3) 활성 시 이산 CBF 조건 ||v_pred|| <= r 이 투영 결과에서 성립하는가
"""
import os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from casil.envs.peg_insert import PegInsertEnv, EnvConfig
from casil.control.filters import VelocityCBF, AdaptiveVelocityCBF, FilteredPolicy


def main():
    checks = {}
    cfg = EnvConfig()
    env = PegInsertEnv(cfg, force_mode="measured")
    flt = VelocityCBF(cfg, v_max=0.02, gamma=0.3, mass=env.total_mass)
    # 1) 자유공간: 높은 곳에서 무작위 횡 행동, z 는 0
    rng = np.random.default_rng(0)
    errs, vmax_seen = [], 0.0
    obs = env.reset(seed=1, overrides=dict(start_xy=[0.1, 0.1]))   # 구멍과 먼 곳 → 접촉 없음
    for t in range(60):
        a = np.r_[rng.uniform(-1, 1, 2), 0.0]
        lead, v = obs["setpoint_lead"][:2], obs["tip_vel"][:2]
        pred = flt.c[-1] * (lead + a[:2] * cfg.max_delta) + flt.d[-1] * v
        obs, *_ = env.step(a)
        errs.append(np.linalg.norm(obs["tip_vel"][:2] - pred)); vmax_seen = max(vmax_seen, np.linalg.norm(obs["tip_vel"][:2]))
    rel = max(errs) / vmax_seen
    print(f"free-space 예측 오차 max {max(errs):.2e} m/s (관측 최대 속도 {vmax_seen:.3f} m/s, 상대 {rel:.2e})")
    checks["자유공간 예측 오차 < 관측 속도의 1%"] = rel < 1e-2
    # 2)·3) 투영 정확도
    worst_gap, cond_ok = 0.0, True
    g = np.linspace(-cfg.max_delta, cfg.max_delta, 401)
    G = np.stack(np.meshgrid(g, g, indexing="ij"), -1).reshape(-1, 2)
    n_infeasible = 0
    for k in range(300):
        lead, v, d_ref = rng.uniform(-0.006, 0.006, 2), rng.uniform(-0.05, 0.05, 2), rng.uniform(-0.004, 0.004, 2)
        r = np.sqrt(flt.gamma * flt.v_max ** 2 + (1 - flt.gamma) * v @ v)
        centers = [-lead - dj * v / cj for cj, dj in zip(flt.c, flt.d)]
        radii = [r / cj for cj in flt.c]
        x, viol = flt._project(d_ref, centers, radii)
        feas = np.all([np.linalg.norm(G - c, axis=1) <= rr for c, rr in zip(centers, radii)], axis=0)
        if feas.any():
            best = G[feas][np.argmin(np.linalg.norm(G[feas] - d_ref, axis=1))]
            worst_gap = max(worst_gap, np.linalg.norm(x - d_ref) - np.linalg.norm(best - d_ref))
            vp = [np.linalg.norm(cj * (lead + x) + dj * v) for cj, dj in zip(flt.c, flt.d)]
            cond_ok &= bool(max(vp) <= r + 1e-9) and viol == 0.0
        else:
            n_infeasible += 1
            checks.setdefault("불능 사례는 viol>0 으로 표시", True)
            checks["불능 사례는 viol>0 으로 표시"] &= viol > 0
    print(f"투영 거리 - 격자 최적 거리 최대 {worst_gap:.2e} m (격자 간격 {g[1] - g[0]:.1e} m), 격자상 불능 사례 {n_infeasible}/300")
    checks["정확 투영 ≈ 격자 최적 (격자 간격 이내)"] = worst_gap <= (g[1] - g[0])
    checks["투영 결과가 모든 샘플 시점에서 ||v|| <= r"] = cond_ok
    # 4) 마찰 인지 모델: 표면 접촉(구멍에서 떨어진 곳) 중 예측 오차 — 자유운동 모델과 비교. μ = μ_min, 0.8 두 경우.
    #    필터는 개입하지 않게 하고(평가만) 같은 궤적에서 두 모델의 v_{k+1} 예측을 비교한다.
    fric = VelocityCBF(cfg, v_max=0.02, gamma=0.3, mu_min=0.3)
    for mu in (0.3, 0.8):
        obs = env.reset(seed=2, overrides=dict(hole_xy=[0.0, 0.0], start_xy=[0.025, 0.0], friction=mu))
        e_free, e_fric, n_stuck = [], [], 0
        prev, zs = None, []
        for t in range(160):
            lead, v, F = obs["setpoint_lead"], obs["tip_vel"][:2], obs["force"]
            if F[2] > 1.5:
                zs.append(float(obs["tip_rel_hole_est"][2]))
            if prev is not None and prev[0]:
                e_free.append(np.linalg.norm(v - prev[1])); e_fric.append(np.linalg.norm(v - prev[2]))
            # z: 접촉 전 하강, 접촉 후 lead_z = −4 mm 유지 (≈3.2 N 가압). 횡: lead_xy ≤ 4 mm 내 무작위
            az = -1.0 if F[2] < 1.5 and t < 40 else np.clip((-0.004 - lead[2]) / cfg.max_delta, -1, 1)
            axy = np.clip(rng.uniform(-0.6, 0.6, 2), (-0.004 - lead[:2]) / cfg.max_delta, (0.004 - lead[:2]) / cfg.max_delta)
            L = lead[:2] + axy * cfg.max_delta
            s = fric.mu_min * max(F[2], 0) / fric.kp
            sliding = np.linalg.norm(v) > fric.v_stick
            n_stuck += (F[2] > 1.5) and not sliding
            prev = (F[2] > 1.5, fric.c[-1] * L + fric.d[-1] * v, fric.c[-1] * fric._lead_eff(L, v, s, sliding) + fric.d[-1] * v)
            obs, *_ = env.step(np.r_[axy, az])
        n_cmp = len(e_free)
        e_free, e_fric = np.mean(e_free) * 100, np.mean(e_fric) * 100
        print(f"접촉 중 예측 오차 (μ={mu}, 비교 {n_cmp} 스텝, 정지 판정 {n_stuck}): 자유운동 {e_free:.2f} cm/s, 마찰 인지 {e_fric:.2f} cm/s"
              f" [접촉 tip z 범위 {min(zs) * 1e3:.1f}..{max(zs) * 1e3:.1f} mm, 0 = 블록 상면, −30 = 바닥]")
        checks[f"μ={mu}: 마찰 인지 모델 접촉 중 예측 오차 < 자유운동 모델"] = e_fric < e_free
    # 5) 정지 상태 교착 해소 조건: v=0, F_z=3.7 N, lead=0 에서 허용되는 최대 횡 구동력 Kp||L|| 이 μ_min F_z 를 넘는가
    for name, f in (("자유운동", flt), ("마찰 인지", fric)):
        f.reset()
        a, _ = f.filter(np.array([1.0, 0.0, 0.0]), dict(setpoint_lead=np.zeros(3), tip_vel=np.zeros(3), force=np.array([0, 0, 3.7])))
        print(f"정지·F_z 3.7 N 에서 허용 횡 구동력 ({name}): {cfg.kp * a[0] * cfg.max_delta:.2f} N (μ_min F_z = {0.3 * 3.7:.2f} N)")
        if name == "마찰 인지":
            checks["마찰 인지: 정지 상태 허용 구동력 > μ_min F_z (μ=μ_min 이면 교착 아님)"] = cfg.kp * a[0] * cfg.max_delta > 0.3 * 3.7
    # 6) 적응형 μ̂: 표면 위(구멍에서 2.5 cm)에서 가압 + 횡 밀기를 필터를 거쳐 실행 — μ̂ ≤ 실제 μ (특권 정보로 사후 확인)
    #    정책 대신 '한 방향으로 계속 미는' 기준 행동 (교착 탈출 동작을 시험). 표면 접촉 시 tip z(구멍 추정 기준)도 기록.
    ada = AdaptiveVelocityCBF(cfg, v_max=0.02, gamma=0.3, mu_min=0.3, mu_max=0.8)   # 기본 margin 1.0 N, 3 스텝 안정
    pol = FilteredPolicy(type("P", (), dict(reset=lambda s: None, act=lambda s, o: s.a, a=None))(), ada)
    ok_bound, zmin, worst_ratio = True, 0.0, 0.0
    for mu in (0.3, 0.5, 0.65, 0.8):
        for seed in range(3, 13):   # seed 마다 F/T bias 가 다름 (σ 0.3 N)
            obs = env.reset(seed=seed, overrides=dict(hole_xy=[0.0, 0.0], start_xy=[0.025, 0.0], friction=mu))
            pol.reset(); moved = 0.0; x0 = None; mus = []
            for t in range(120):
                F = obs["force"]
                az = -1.0 if F[2] < 1.5 and t < 40 else np.clip((-0.004 - obs["setpoint_lead"][2]) / cfg.max_delta, -1, 1)
                # 횡 밀기는 접촉 후에만, 블록 상면(|y| ≤ 45 mm) 안에 머물도록 |y_rel| < 30 mm 에서 정지
                push = (1.0 if seed % 2 else -1.0) if (F[2] > 1.5 and abs(obs["tip_rel_hole_est"][1]) < 0.03) else 0.0
                pol.policy.a = np.array([0.0, push, az])
                a = pol.act(obs)
                if F[2] > 1.5:
                    zmin = min(zmin, float(obs["tip_rel_hole_est"][2]))
                    x0 = obs["tip_rel_hole_est"][:2].copy() if x0 is None else x0
                    moved = float(np.linalg.norm(obs["tip_rel_hole_est"][:2] - x0))
                mus.append(pol.last_controller["mu_hat"])
                obs, *_ = env.step(a)
            ok_bound &= max(mus) <= mu + 1e-9
            worst_ratio = max(worst_ratio, max(mus) / mu)
            if seed < 5:
                print(f"μ={mu} seed={seed}: μ̂ 최종 {mus[-1]:.3f} (갱신 {ada.n_updates}회, bias_z {env.ft_bias[2]:+.2f} N), 접촉 후 횡 이동 {moved * 1000:.1f} mm")
    print(f"적응형 μ̂ 최대 / 실제 μ = {worst_ratio:.3f} (μ 4개 × seed 10개)")
    print(f"표면 접촉 중 tip z (구멍 추정 기준) 최소 {zmin * 1000:.3f} mm (갱신 허용 하한 {ada.z_surface_min * 1000:.1f} mm)")
    checks["적응형: 모든 스텝에서 μ̂ ≤ 실제 μ"] = ok_bound
    checks["표면 접촉 중 tip z 가 갱신 허용 하한 위 (표면 위 정지를 놓치지 않음)"] = zmin >= ada.z_surface_min
    # 7) 개정 1 (xy_clear_min 26 mm): 구멍에서 먼 블록 상면(x=35 mm)에서는 갱신·μ̂ ≤ μ, 구멍과 겹치는 위치(x=15 mm)에서는 갱신 0
    ada1 = AdaptiveVelocityCBF(cfg, v_max=0.02, gamma=0.3, mu_min=0.3, mu_max=0.8, xy_clear_min=0.026)
    pol1 = FilteredPolicy(type("P", (), dict(reset=lambda s: None, act=lambda s, o: s.a, a=None))(), ada1)
    ok_far, ok_near, n_far_upd, worst1 = True, True, 0, 0.0
    for sx, push_ax in ((0.035, 1), (0.015, 0)):
        for mu in (0.5, 0.8):
            for seed in range(3, 9):
                obs = env.reset(seed=seed, overrides=dict(hole_xy=[0.0, 0.0], start_xy=[sx, 0.0], friction=mu))
                pol1.reset(); mus = []
                for t in range(100):
                    F = obs["force"]
                    az = -1.0 if F[2] < 1.5 and t < 40 else np.clip((-0.004 - obs["setpoint_lead"][2]) / cfg.max_delta, -1, 1)
                    lat = np.zeros(2)
                    if F[2] > 1.5 and abs(obs["tip_rel_hole_est"][1]) < 0.03:
                        lat[push_ax] = (1.0 if seed % 2 else -1.0) if push_ax == 1 else -1.0   # near: 구멍 쪽(−x)으로 밀기
                    pol1.policy.a = np.r_[lat, az]
                    obs, *_ = env.step(pol1.act(obs))
                    mus.append(pol1.last_controller["mu_hat"])
                if sx > 0.03:
                    ok_far &= max(mus) <= mu + 1e-9; n_far_upd += ada1.n_updates > 0; worst1 = max(worst1, max(mus) / mu)
                else:
                    ok_near &= ada1.n_updates == 0
    print(f"개정 1: 먼 표면 μ̂/μ 최대 {worst1:.3f}, 갱신 발생 에피소드 {n_far_upd}/12")
    checks["개정 1: 먼 표면에서 μ̂ ≤ 실제 μ"] = ok_far
    checks["개정 1: 먼 표면에서 갱신이 실제로 일어남 (≥ 절반)"] = n_far_upd >= 6
    checks["개정 1: 구멍과 겹치는 위치에서는 갱신 0"] = ok_near
    bad = 0
    for k, v in checks.items():
        print(("PASS " if v else "FAIL ") + k)
        bad += not v
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
