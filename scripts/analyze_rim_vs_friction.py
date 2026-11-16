"""전제 검증: μ̂ 갱신 순간(EXP-023 설정, val 재실행)에서 '가장자리 걸림'(정답 |F_t|/F_n > μ) 과 '마찰 정지' 를
제어기가 볼 수 있는 측정량만으로 구별할 수 있는가. 측정량: 측정 F_xy 와 −L 사이 각도, |F_xy,meas|/(Kp|L|), |F_xy,meas|/F_z,meas,
구멍 추정 위치까지 거리. 각 특징의 AUC (0.5 = 구별 불가)."""
import os, sys, glob, csv
import numpy as np, yaml
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from casil.envs.peg_insert import PegInsertEnv, EnvConfig
from casil.policies.bc_mlp import load_infer_checkpoint, BCPolicyRunner, FORCE_ENV_MODE
from casil.control.filters import FilteredPolicy, AdaptiveVelocityCBF


def auc(pos, neg):
    pos, neg = np.asarray(pos), np.asarray(neg)
    if len(pos) == 0 or len(neg) == 0:
        return np.nan
    return float(np.mean([(p > n) + 0.5 * (p == n) for p in pos for n in neg]))


ecfg = EnvConfig(); feats = {"rim": [], "fric": []}
for run_dir in sorted(glob.glob(f"{ROOT}/runs/EXP-023/*")):
    p = yaml.safe_load(open(f"{run_dir}/config_resolved.yaml", encoding="utf-8")); c = p["controller"]
    model, ck = load_infer_checkpoint(f"{ROOT}/{p['parent']['checkpoint']}")
    env = PegInsertEnv(ecfg, force_mode=FORCE_ENV_MODE[ck["policy_force_input"]])
    flt = AdaptiveVelocityCBF(ecfg, c["v_max_mps"], c["gamma"], mu_min=c["mu_min"], mu_max=c["mu_max"], fz_margin=c["fz_margin_N"])
    pol = FilteredPolicy(BCPolicyRunner(model, ck["policy_force_input"], obs_keys=ck.get("obs_keys")), flt)
    rows = list(csv.DictReader(open(glob.glob(f"{run_dir}/evals/*__val__*/eval_episodes.csv")[0], encoding="utf-8")))
    for r in rows:
        obs = env.reset(seed=int(r["env_seed"])); pol.reset(); mu = env.friction; n_prev = 0
        for t in range(ecfg.max_steps):
            a = pol.act(obs)
            if flt.n_updates > n_prev:   # 이번 스텝에서 갱신됨
                n_prev = flt.n_updates
                pc, Fm, L = obs["priv_contact_force"], obs["force"], obs["setpoint_lead"][:2]
                Fxy = Fm[:2]; nL = np.linalg.norm(L); nF = np.linalg.norm(Fxy)
                cosang = float(Fxy @ (-L) / (nF * nL + 1e-12))     # 측정 횡력이 −L 방향이면 +1  (env 부호: 펙이 받는 힘)
                rim = np.linalg.norm(pc[:2]) / max(pc[2], 1e-6) > mu + 0.02
                feats["rim" if rim else "fric"].append(dict(
                    ang_deg=np.degrees(np.arccos(np.clip(cosang, -1, 1))), mag_ratio=nF / (ecfg.kp * nL + 1e-12),
                    xy_over_z=nF / max(Fm[2], 1e-6), dist_mm=float(np.max(np.abs(obs["tip_rel_hole_est"][:2]))) * 1e3,
                    fz=Fm[2], lead_mm=nL * 1e3))
            obs, _, term, trunc, _ = env.step(a)
            if term or trunc:
                break
print(f"갱신 순간: 가장자리 걸림 {len(feats['rim'])}, 마찰 정지 {len(feats['fric'])}")
for k in ("ang_deg", "mag_ratio", "xy_over_z", "dist_mm", "fz", "lead_mm"):
    R = [f[k] for f in feats["rim"]]; Fr = [f[k] for f in feats["fric"]]
    q = lambda x: np.round(np.percentile(x, [10, 50, 90]), 2) if len(x) else "-"
    a_ = auc(R, Fr)
    print(f"{k:10s} 걸림 p10/50/90 {q(R)} | 마찰 {q(Fr)} | AUC {a_:.2f} (구별력 |AUC−0.5| = {abs(a_ - 0.5):.2f})")
