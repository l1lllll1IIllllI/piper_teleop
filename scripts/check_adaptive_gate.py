"""적응형 속도 CBF test 진입 조건 점검 (사전 고정 기준, registry.yaml EXP-023..028).
(a) val 위반 에피소드 비율 ≤ 0.03 : eval_episodes.csv 원본에서
(b) 모든 스텝 μ̂ ≤ 실제 μ : val 초기조건을 closed-loop 재실행 (특권 μ 는 사후 비교에만), 재실행 결과가 CSV 와 일치하는지도 확인
  python scripts/check_adaptive_gate.py val EXP-023 EXP-024 EXP-025
"""
import os, sys, glob, json, csv
from multiprocessing import Pool
import numpy as np
import yaml
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
SPLIT = sys.argv[1] if len(sys.argv) > 1 else "val"
EXPS = sys.argv[2:] or ["EXP-023", "EXP-024", "EXP-025"]


def job(run_dir):
    from casil.envs.peg_insert import PegInsertEnv, EnvConfig
    from casil.policies.bc_mlp import load_infer_checkpoint, BCPolicyRunner, FORCE_ENV_MODE
    from casil.control.filters import FilteredPolicy, AdaptiveVelocityCBF
    cfg_r = yaml.safe_load(open(f"{run_dir}/config_resolved.yaml", encoding="utf-8"))
    p = cfg_r["controller"]
    model, ck = load_infer_checkpoint(f"{ROOT}/{cfg_r['parent']['checkpoint']}")
    ecfg = EnvConfig()
    env = PegInsertEnv(ecfg, force_mode=FORCE_ENV_MODE[ck["policy_force_input"]])
    flt = AdaptiveVelocityCBF(ecfg, p["v_max_mps"], p["gamma"], mu_min=p["mu_min"], mu_max=p["mu_max"], fz_margin=p["fz_margin_N"],
                              xy_clear_min=p.get("xy_clear_min_m", 0.0))
    pol = FilteredPolicy(BCPolicyRunner(model, ck["policy_force_input"], obs_keys=ck.get("obs_keys")), flt)
    ev = glob.glob(f"{run_dir}/evals/*__{SPLIT}__*/eval_episodes.csv")[0]
    rows = list(csv.DictReader(open(ev, encoding="utf-8")))
    out = []
    for r in rows:
        obs = env.reset(seed=int(r["env_seed"])); pol.reset()
        mu = env.friction; mus = []; succ = 0; peak = 0.0
        for t in range(ecfg.max_steps):
            a = pol.act(obs)
            mus.append(pol.last_controller["mu_hat"])
            obs, _, term, trunc, info = env.step(a)
            succ |= int(info["success"])
            if term or trunc:
                break
        out.append(dict(mu=mu, mu_hat_max=max(mus), ratio=max(mus) / mu, updates=flt.n_updates, success=succ,
                        csv_success=int(r["success"]), viol=int(float(r["viol_steps"]) > 0),
                        viol_rerun=int(env.ep_stats["viol_steps"] > 0)))
    return run_dir, out


if __name__ == "__main__":
    runs = sorted(d for e in EXPS for d in glob.glob(f"{ROOT}/runs/{e}/*")
                  if glob.glob(f"{d}/evals/*__{SPLIT}__*/eval_episodes.csv"))
    with Pool(9) as pool:
        res = pool.map(job, runs)
    by_exp = {}
    for d, out in res:
        by_exp.setdefault(d.replace("\\", "/").split("/runs/")[1].split("/")[0], []).extend(out)
    for e, out in sorted(by_exp.items()):
        A = lambda k: np.array([o[k] for o in out], dtype=float)
        mu = A("mu"); hi = mu >= 0.55
        viol = A("viol").mean()
        match = np.mean((A("success") == A("csv_success")) & (A("viol") == A("viol_rerun")))
        print(f"{e} [{SPLIT}] n={len(out)} 위반 {viol:.3f} (기준 ≤0.03 → {'PASS' if viol <= 0.03 else 'FAIL'}) | "
              f"μ̂/μ 최대 {A('ratio').max():.3f} (기준 ≤1 → {'PASS' if A('ratio').max() <= 1 + 1e-9 else 'FAIL'}) | "
              f"성공 {A('csv_success').mean():.3f} (μ<.55 {A('csv_success')[~hi].mean():.3f}, μ≥.55 {A('csv_success')[hi].mean():.3f}) | "
              f"μ̂ 갱신 에피소드 {np.mean(A('updates') > 0):.2f}, μ≥.55 에서 μ̂/μ 중앙값 {np.median(A('ratio')[hi]):.2f} | 재실행 일치 {match:.3f}")
