"""안전층 (casil/control/skill_safety.py): 손 외력 추정의 부호·크기, 이산 CBF 투영의 성질, SkillRunner 통합.
  python tests/test_skill_safety.py
"""
import os, sys, tempfile
import numpy as np, mujoco
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from casil.envs.bimanual_utter import BimanualUtterEnv, HOME_Q
from casil.control.skill_safety import hand_wrench_est, HandForceCBF, make_safety
from casil.policies.skill_bc import SkillRunner
from test_skill_input_ablation import _save_ckpt


def _hold(env, a, n, f_world=None, body=None):
    """env.step 과 같은 서보 갱신 + 외력(xfrc_applied) 인가 (env.step 은 xfrc 를 매 스텝 0 으로 두므로 여기서 직접 적분)."""
    d, m = env.data, env.model
    for _ in range(n):
        for aa in ("L", "R"):
            if env.q_ref[aa] is not None:
                d.ctrl[env.act[aa]] = env.q_ref[aa] + env.integ[aa]
        d.xfrc_applied[:] = 0
        if f_world is not None:
            d.xfrc_applied[body, :3] = f_world
        mujoco.mj_step(m, d)


def test_estimator_sign_and_magnitude():
    env = BimanualUtterEnv()
    a = "L"
    env.set_target(a, HOME_Q, grip=0.035, integrate=False)
    _hold(env, a, 1500)
    W0, B, f = hand_wrench_est(env, a)
    print(f"  정지·무접촉 |F_est| = {np.linalg.norm(W0[:3]):.2f} N (중력 보상 잔차: 관절 frictionloss 0.3 N·m 등)")
    assert np.linalg.norm(W0[:3]) < 3.0, W0
    body = env.model.body(f"{a}/link6").id
    for F in ([0, 0, 10.0], [6.0, 0, 0], [0, -6.0, 0]):
        _hold(env, a, 1500, np.array(F), body)
        W, _, _ = hand_wrench_est(env, a)
        err = np.linalg.norm(W[:3] - np.array(F))
        print(f"  외력 {F} → F_est {np.round(W[:3], 2)} (오차 {err:.2f} N)")
        assert err < 0.35 * np.linalg.norm(F) + 1.0, (F, W[:3])            # 부호 맞고 크기 오차 < 35 % + 1 N
    _hold(env, a, 1500)


def test_cbf_projection():
    env = BimanualUtterEnv()
    a = "R"
    env.set_target(a, HOME_Q, grip=0.035, integrate=False)
    _hold(env, a, 1500)
    flt = HandForceCBF(env, f_cap=5.0, gamma=1.0)
    kp = flt.kp[a]
    d = env.data
    dq_hold = (d.qfrc_bias[env.dadr[a]] - d.qfrc_passive[env.dadr[a]]) / kp         # 멈춤 모델에서 중력을 그대로 버티는 명령
    dq, info = flt.filter(env, a, dq_hold)
    print(f"  중력 유지 명령: p={info['p']:.2f} h={info['h']:.2f} 개입={info['intervened']} 보정={info['corr']:.4f}")
    assert not info["intervened"] or info["corr"] < 1e-3                             # 거의 개입 없음
    # 어깨(joint2)를 크게 눌러 멈추면 F_cap 을 넘는 명령 → 투영
    dq_push = dq_hold.copy(); dq_push[1] += 0.3
    dq2, info2 = flt.filter(env, a, dq_push)
    assert info2["intervened"] and np.linalg.norm(dq2 - dq_push) > 1e-3
    # 예측: 원 명령으로 멈추면 F_cap 초과, 투영된 명령이면 ||F⁺|| ≤ ρ = F_cap (γ=1)
    W, B, f = hand_wrench_est(env, a)
    Fv = W[:3]
    Fo = Fv + B[:3] @ (f - kp * dq_push)
    Fp = Fv + B[:3] @ (f - kp * dq2)
    print(f"  밀기 명령 예측 |F| {np.linalg.norm(Fo):.1f} N → 투영 후 {np.linalg.norm(Fp):.2f} N (상한 {flt.f_cap}, 반복 {info2['iters']}) 보정 {info2['corr']:.4f} rad")
    assert np.linalg.norm(Fo) > flt.f_cap and np.linalg.norm(Fp) <= flt.f_cap * 1.02 + 1e-6
    # 보정 뒤 다시 필터에 넣으면 개입 없음 (가능해)
    dq2b, info2b = flt.filter(env, a, dq2)
    assert info2b["corr"] < 1e-3                                                      # 경계 위 (ρ 와 1e-9 차) → 수치 잔차뿐
    # γ < 1 이면 더 보수적 (ρ 가 작음) → 보정이 같거나 큼
    flt2 = HandForceCBF(env, f_cap=5.0, gamma=0.5)
    dq3, info3 = flt2.filter(env, a, dq_push)
    assert info3["rho"] < info2["rho"] + 1e-9 and np.linalg.norm(dq3 - dq_push) >= np.linalg.norm(dq2 - dq_push) - 1e-9
    assert np.linalg.norm(Fv + B[:3] @ (f - kp * dq3)) <= info3["rho"] * 1.02 + 1e-6
    s = flt.stats()
    assert s["safety_steps"] == 3 and s["safety_intervened"] >= 1 and s["safety_max_force"] >= 0


def test_wrist_torque_cbf():
    from casil.control.skill_safety import WristTorqueCBF
    env = BimanualUtterEnv()
    a = "L"
    env.set_target(a, HOME_Q, grip=0.035, integrate=False)
    _hold(env, a, 1500)
    flt = WristTorqueCBF(env, tau_cap=1.2, gamma=1.0)
    assert abs(flt.kp[a] - 10.0) < 1e-9 and abs(flt.kv[a] - 1.5) < 1e-9                  # menagerie joint6: kp 10, kv 1.5
    dq = np.zeros(6); dq[5] = 0.5                                                        # 전문가식 lead 0.5 rad
    # 정지한 관절(ω=0)에서 0.5 rad 명령 → 멈춤 모델 τ⁺ = 5 N·m > 1.2 → 0.12 rad 로 clip
    out, info = flt.filter(env, a, dq)
    assert info["intervened"] and abs(out[5] - 1.2 / 10.0) < 1e-6 and np.allclose(out[:5], 0)
    # 관절이 3 rad/s 로 돌고 있으면 (속도 유지 모델) τ⁺ = 5 − 4.5 = 0.5 < 1.2 → 개입 없음
    env.data.qvel[env.dadr[a][5]] = 3.0
    out2, info2 = flt.filter(env, a, dq)
    assert not info2["intervened"] and abs(info2["hi"] - (1.2 + 4.5) / 10.0) < 1e-9
    env.data.qvel[env.dadr[a][5]] = 0.0
    s = flt.stats(); assert s["safety_steps"] == 2 and s["safety_intervened"] == 1


class _Thread:
    damaged = False


class _Job:
    def __init__(self, env, arm):
        from casil.tasks.t1_twist_leg import T1Config
        self.env, self.cfg, self.t0 = env, T1Config(mode="full", hole=1, leg=1, arm=arm, max_time=0.6, ctrl_dt=0.02), env.data.time
        self.info = dict(hole_est=np.array([0.3, -0.1, 0.02]), tip_offset_hand=None)
        self.thread = _Thread()

    def grasp_offset(self):
        return 0.41


def test_runner_integration():
    env = BimanualUtterEnv()
    with tempfile.TemporaryDirectory() as d:
        p = os.path.join(d, "m.pt"); _save_ckpt(p, "mlp", ())
        r0 = SkillRunner(p, ens=0.0, execute=8, grip_modes=[0.0, 0.012, 0.035])
        assert r0.safety_spec is None and r0._safety is None
        r1 = SkillRunner(p, ens=0.0, execute=8, grip_modes=[0.0, 0.012, 0.035], safety={"kind": "hand_force_cbf", "f_cap": 1e6, "gamma": 1.0})
        env.set_target("R", HOME_Q, grip=0.035); env.step(300)
        ev1 = r1.run(_Job(env, "R"))
        assert r1._safety is not None and ev1["safety_steps"] == ev1["policy_steps"] > 0 and ev1["safety_intervened"] == 0   # 상한이 커서 개입 0
        env.set_target("R", HOME_Q, grip=0.035); env.step(300)
        r2 = SkillRunner(p, ens=0.0, execute=8, grip_modes=[0.0, 0.012, 0.035], safety={"f_cap": 0.1, "gamma": 1.0})
        ev2 = r2.run(_Job(env, "R"))
        assert ev2["safety_intervened"] > 0 and "safety_max_force" in ev2                                                   # 상한 0.1 N → 개입
    assert make_safety(env, {}) is None and make_safety(env, None) is None
    assert make_safety(env, {"kind": "wrist_torque_cbf", "tau_cap": 1.2}).name == "wrist_torque_cbf" and make_safety(env, {"kind": "both"}).name == "both"
    try:
        make_safety(env, {"kind": "x"}); raise AssertionError("모르는 kind 통과")
    except ValueError:
        pass


if __name__ == "__main__":
    for fn in (test_estimator_sign_and_magnitude, test_cbf_projection, test_wrist_torque_cbf, test_runner_integration):
        fn(); print("ok", fn.__name__)
