"""스크립트 전문가 성능 탐색 (시연 생성 전 확인용)."""
import argparse, os, sys, json
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from casil.envs.peg_insert import PegInsertEnv, EnvConfig
from casil.experts.scripted import ScriptedInserter

ap = argparse.ArgumentParser()
ap.add_argument("--n", type=int, default=50)
ap.add_argument("--seed0", type=int, default=100000)
args = ap.parse_args()

env = PegInsertEnv(EnvConfig(), force_mode="measured")
ex = ScriptedInserter(env.cfg)
res = []
for i in range(args.n):
    obs = env.reset(seed=args.seed0 + i)
    ex.reset()
    modes = []
    for t in range(env.cfg.max_steps):
        a = ex.act(obs)
        modes.append(ex.mode_name)
        obs, r, term, trunc, info = env.step(a)
        if term or trunc:
            break
    res.append(dict(success=info["success"], steps=info["t"], peak=env.ep_stats["max_contact_force"],
                    viol=env.ep_stats["viol_steps"], depth=info["depth"], last_mode=modes[-1],
                    est_err=float(np.linalg.norm(env.hole_est[:2] - env.hole_pos[:2]))))
s = np.array([r["success"] for r in res])
print(json.dumps(dict(success_rate=float(s.mean()), safe_success=float(np.mean([r["success"] and r["viol"] == 0 for r in res])),
                      steps_mean=float(np.mean([r["steps"] for r in res if r["success"]] or [0])),
                      peak_p50=float(np.median([r["peak"] for r in res])), peak_max=float(np.max([r["peak"] for r in res])),
                      fail_modes={m: sum(1 for r in res if not r["success"] and r["last_mode"] == m) for m in ScriptedInserter.NAMES}), indent=1))
for r in res:
    if not r["success"]:
        print(r)
