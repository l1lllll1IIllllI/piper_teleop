"""1단계 검증: 환경 생성·센서 부호/좌표/단위·추정기·성공 판정·렌더링.

실행: python scripts/check_env.py --out runs/check_env
결과는 JSON + PNG 로 저장된다 (수치는 이 스크립트 실행에서만 생성).
"""
import argparse, json, os, sys, time
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from casil.envs.peg_insert import PegInsertEnv, EnvConfig


def press_test(env, target_force_z, steps=40):
    """구멍 상면(벽 위)에 펙을 대고 setpoint 를 아래로 밀어 정적 접촉력을 만든다."""
    c = env.cfg
    ov = dict(hole_xy=[0.0, 0.0], hole_est_err=[0, 0], start_xy=[0.025, 0.0], ft_bias=np.zeros(3), motor_gain=1.0)
    env.reset(seed=0, overrides=ov)
    rec = []
    for t in range(steps):
        tip = env.tip_pos()
        # 상면 위에서 하강, 접촉 후 lead 를 target/kp 로 유지
        if tip[2] > env.hole_top_z + 0.002:
            a = np.array([0, 0, -1.0])
        else:
            want_lead = -target_force_z / c.kp
            cur_lead = env.x_d[2] - env.data.qpos[2]
            a = np.array([0, 0, np.clip((want_lead - cur_lead) / c.max_delta, -1, 1)])
        obs, r, term, trunc, info = env.step(a)
        rec.append(dict(oracle=obs["priv_contact_force"].tolist(), meas=obs["priv_ft_measured"].tolist(),
                        est=obs["priv_ft_estimated"].tolist(), raw=env._raw_ft().tolist(), tipz=float(tip[2])))
    return rec


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="runs/check_env")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    report = {}
    env = PegInsertEnv(EnvConfig(ft_noise_std=0.0, ft_bias_std=0.0, motor_noise_std=0.0, motor_gain_err=0.0), force_mode="measured")
    report["nq"], report["nu"], report["nsensordata"] = int(env.model.nq), int(env.model.nu), int(env.model.nsensordata)
    report["policy_hz"] = 1.0 / (env.cfg.physics_dt * env.cfg.substeps)

    # (a) 자유공간 정지: 원 센서 = 펙 무게 성분만, 보정 후 ≈ 0
    env.reset(seed=0, overrides=dict(ft_bias=np.zeros(3), motor_gain=1.0))
    for _ in range(10):
        obs, *_ = env.step(np.zeros(3))
    report["free_raw_ft"] = env._raw_ft().tolist()
    report["free_meas_ft"] = obs["priv_ft_measured"].tolist()
    report["free_est_ft"] = obs["priv_ft_estimated"].tolist()
    report["free_oracle"] = obs["priv_contact_force"].tolist()
    report["peg_weight_N"] = env.peg_mass * 9.81

    # (b) 정적 누르기: 오라클(펙이 받는 접촉력, +z 기대), 측정, 추정 비교
    rec = press_test(env, target_force_z=15.0)
    last = rec[-5:]
    report["press_target_N"] = 15.0
    report["press_oracle_mean"] = np.mean([r["oracle"] for r in last], 0).tolist()
    report["press_meas_mean"] = np.mean([r["meas"] for r in last], 0).tolist()
    report["press_est_mean"] = np.mean([r["est"] for r in last], 0).tolist()
    report["press_tipz"] = rec[-1]["tipz"]

    # (c) 성공 판정: 정답 위치에서 수직 하강 → 성공해야 함. 벽 위 → 성공이면 안 됨
    env.reset(seed=1, overrides=dict(hole_xy=[0.01, -0.01], start_xy=[0.01, -0.01], hole_est_err=[0, 0]))
    ok_steps, succ = 0, False
    for t in range(env.cfg.max_steps):
        obs, r, term, trunc, info = env.step(np.array([0, 0, -0.5]))
        if term:
            succ = True; ok_steps = t + 1; break
    report["aligned_descent_success"] = succ
    report["aligned_descent_steps"] = ok_steps
    report["aligned_descent_peak_force"] = env.ep_stats["max_contact_force"]
    env.reset(seed=1, overrides=dict(hole_xy=[0.0, 0.0], start_xy=[0.025, 0.0], hole_est_err=[0, 0]))
    succ2 = False
    for t in range(150):
        obs, r, term, trunc, info = env.step(np.array([0, 0, -0.5]))
        succ2 |= term
    report["on_wall_success(should be False)"] = succ2
    report["on_wall_depth"] = info["depth"]
    report["on_wall_peak_force(lead clip => <= kp*max_lead)"] = env.ep_stats["max_contact_force"]

    # (d) 속도: 정책 스텝/초
    env.reset(seed=2)
    t0 = time.perf_counter()
    for _ in range(200):
        env.step(np.random.uniform(-1, 1, 3))
    report["policy_steps_per_sec"] = 200 / (time.perf_counter() - t0)

    # (e) 렌더링
    try:
        import imageio.v2 as imageio
        img = env.render("front")
        imageio.imwrite(os.path.join(args.out, "render_front.png"), img)
        report["render_ok"] = True
    except Exception as e:  # 렌더링 실패는 보고만
        report["render_ok"] = False
        report["render_error"] = repr(e)

    # 누르기 시계열 그림
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 1, figsize=(6, 3))
    t = np.arange(len(rec)) * 0.05
    ax.plot(t, [r["oracle"][2] for r in rec], label="oracle Fz (peg)")
    ax.plot(t, [r["meas"][2] for r in rec], "--", label="measured F/T z (comp.)")
    ax.plot(t, [r["est"][2] for r in rec], ":", label="momentum observer z")
    ax.set_xlabel("time [s]"); ax.set_ylabel("N"); ax.legend(); ax.grid(alpha=.3)
    fig.tight_layout(); fig.savefig(os.path.join(args.out, "press_test.png"), dpi=120)

    with open(os.path.join(args.out, "check_env.json"), "w", encoding="utf-8") as f:
        json.dump(report, f, indent=2)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
