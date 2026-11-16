"""학습된 정책(변경 없음) + 보정 제어기로 test 평가. 결과는 별도 run(kind=filter_eval)으로 기록되고 부모 학습 run 을 참조한다.

  python scripts/eval_filtered.py --experiment EXP-012 --base_run runs/EXP-002/<run_id> --filter cbf --f_lim 25 --gamma 0.3 --force_source measured_ft
  --filter: lead_limit | cbf
"""
import argparse, json, os, sys
from pathlib import Path
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import yaml
from casil.envs.peg_insert import EnvConfig
from casil.expman.run import RunContext
from casil.expman.provenance import REPO_ROOT, rel
from casil.eval.runner import evaluate
from casil.policies.bc_mlp import load_infer_checkpoint, BCPolicyRunner, FORCE_ENV_MODE
from casil.control.filters import FilteredPolicy, LeadLimit, DiscreteCBF, ContactSpeedLimit, VelocityCBF, AdaptiveVelocityCBF


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--experiment", required=True)
    ap.add_argument("--base_run", required=True)
    ap.add_argument("--filter", choices=["lead_limit", "cbf", "contact_speed", "vel_cbf", "adaptive_vel_cbf"], required=True)
    ap.add_argument("--mu_max", type=float, default=0.8)
    ap.add_argument("--fz_margin", type=float, default=1.0)
    ap.add_argument("--xy_clear_min", type=float, default=0.0, help="adaptive_vel_cbf: μ̂ 갱신 허용 최소 구멍 추정 거리 (축별 최대, m)")
    ap.add_argument("--split", choices=["val", "test"], default="test",
                    help="val = test 전 안전 점검(eval_purpose=pre_test_safety_check), test = 최종 평가")
    ap.add_argument("--resume_run", default=None, help="같은 run 에 평가를 추가 (val 점검 후 test 를 같은 run 에 기록)")
    ap.add_argument("--v_max", type=float, default=0.02)
    ap.add_argument("--dxy_max", type=float, default=0.001)
    ap.add_argument("--lead_xy_max", type=float, default=0.006)
    ap.add_argument("--f_lim", type=float, default=25.0)
    ap.add_argument("--gamma", type=float, default=0.3)
    ap.add_argument("--mu_min", type=float, default=0.0, help="vel_cbf 의 Coulomb 마찰 하한 (0 이면 자유운동 모델)")
    ap.add_argument("--force_source", default="measured_ft", choices=["measured_ft", "proprio_impedance_model"])
    ap.add_argument("--n", type=int, default=100)
    ap.add_argument("--videos", default="0,1,2")
    a = ap.parse_args()
    base = Path(a.base_run)
    bman = json.loads((base / "manifest.json").read_text(encoding="utf-8"))
    if bman["status"] != "completed":
        sys.exit("부모 run 이 completed 가 아님")
    ck_rel = bman["best_checkpoint"]["checkpoint"]
    model, ck = load_infer_checkpoint(REPO_ROOT / ck_rel)
    env_cfg = EnvConfig()
    if a.filter == "lead_limit":
        flt = LeadLimit(env_cfg, a.f_lim)
        params = dict(type="simple_limit", f_lim_axis_N=a.f_lim, force_source="proprio_impedance_model")
        ctrl_force, cbf = "proprio_impedance_model", "simple_limit"
    elif a.filter == "vel_cbf":
        flt = VelocityCBF(env_cfg, a.v_max, a.gamma, mu_min=a.mu_min)
        params = dict(type="velocity_cbf", v_max_mps=a.v_max, gamma=a.gamma, contact_fz_N=1.5, force_source="measured_ft",
                      model="impedance free-motion ZOH, mass 1.1 kg, 8 intra-step samples, exact projection (Dykstra fallback)")
        if a.mu_min > 0:
            params.update(mu_min=a.mu_min, v_stick_mps=flt.v_stick,
                          model="impedance ZOH + Coulomb friction mu_min*Fz_meas as effective lead (slide: -s*v_hat, stick: soft-threshold), "
                                "mass 1.1 kg, 8 intra-step samples, exact projection (Dykstra fallback)")
        ctrl_force, cbf = "measured_ft", "analytic_cbf"
    elif a.filter == "adaptive_vel_cbf":
        flt = AdaptiveVelocityCBF(env_cfg, a.v_max, a.gamma, mu_min=a.mu_min, mu_max=a.mu_max, fz_margin=a.fz_margin,
                                  xy_clear_min=a.xy_clear_min)
        params = dict(type="adaptive_velocity_cbf", v_max_mps=a.v_max, gamma=a.gamma, contact_fz_N=1.5, force_source="measured_ft",
                      mu_min=a.mu_min, mu_max=a.mu_max, fz_margin_N=a.fz_margin, z_surface_min_m=flt.z_surface_min, v_stick_mps=flt.v_stick, n_settle=flt.n_settle,
                      model="impedance ZOH + Coulomb friction mu_hat*Fz_meas; mu_hat = monotone static-friction lower bound "
                            "Kp*min(|L_cmd|,|lead|)/(max Fz + margin) from stuck steps on surface, clip [mu_min, mu_max]")
        if a.xy_clear_min > 0:
            params.update(xy_clear_min_m=a.xy_clear_min, revision="1: update only where max(|dx|,|dy|) to hole estimate >= xy_clear_min")
        ctrl_force, cbf = "measured_ft", "analytic_cbf"
    elif a.filter == "contact_speed":
        flt = ContactSpeedLimit(env_cfg, a.dxy_max, a.lead_xy_max)
        params = dict(type="contact_speed_limit", dxy_max_m=a.dxy_max, lead_xy_max_m=a.lead_xy_max, contact_fz_N=1.5, force_source="measured_ft")
        ctrl_force, cbf = "measured_ft", "simple_limit"
    else:
        flt = DiscreteCBF(env_cfg, a.f_lim, a.gamma, a.force_source)
        params = dict(type="analytic_cbf", f_lim_axis_N=a.f_lim, gamma=a.gamma, force_source=a.force_source,
                      model="F_{k+1}=F_k-Kp*dx_d (blocked, per-axis), QP=box clip")
        ctrl_force, cbf = a.force_source, "analytic_cbf"
    axes = dict(bman["axes"], controller_force_input=ctrl_force, cbf=cbf)
    cfg = dict(axes=axes, parent=dict(run_id=bman["run_id"], experiment_id=bman["experiment_id"], checkpoint=ck_rel,
                                      grad_step=ck["grad_step"], selection=bman["best_checkpoint"]),
               controller=params, data_manifest=bman.get("data"), checkpoint_selection_rule="부모 run 의 validation 기준 선택을 그대로 사용 (필터 설정은 test 로 고르지 않음)")
    with RunContext(a.experiment, cfg, seed=bman["train_seed"], kind="filter_eval", resume_dir=a.resume_run) as run:
        run.update_counters(grad_steps=bman["counters"]["grad_steps"], env_interactions=bman["counters"].get("env_interactions", 0),
                            train_wall_s=bman["counters"].get("train_wall_s"), inherited_from=bman["run_id"])
        fi = ck["policy_force_input"]
        pol = FilteredPolicy(BCPolicyRunner(model, fi, obs_keys=ck.get("obs_keys")), flt)
        eid = f"{run.run_id}__{a.split}__{ck['grad_step']:07d}"
        if (run.dir / "evals" / eid).exists():
            sys.exit(f"이미 존재하는 평가: {eid} (덮어쓰지 않음)")
        purpose = "final_test" if a.split == "test" else "pre_test_safety_check"
        sm = evaluate(pol, force_mode=FORCE_ENV_MODE[fi], out_dir=run.dir / "evals" / eid, eval_id=eid, run_id=run.run_id,
                      experiment_id=a.experiment, checkpoint_id=Path(ck_rel).name, checkpoint_step=ck["grad_step"], split=a.split,
                      n_episodes=a.n, eval_purpose=purpose, video_episodes=tuple(int(v) for v in a.videos.split(",") if v) if a.split == "test" else (),
                      video_dir=run.dir / "videos", extra_config=dict(controller=params, parent_run=bman["run_id"]))
    print(json.dumps(sm, ensure_ascii=False))


if __name__ == "__main__":
    main()
