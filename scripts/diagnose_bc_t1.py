"""BC 실패 진단: held-out 실패 seed 를 다시 실행하며 다리를 놓쳤는지, 언제·어떤 상태에서 놓쳤는지 기록.
다리 '놓침' = 그리퍼 TCP 와 다리 몸체 축 거리 > 3 cm (시뮬레이터 특권 정보 — 진단용으로만 사용).

  python scripts/diagnose_bc_t1.py --run mlp_h3_c16_s1 --tag heldout_ens
→ <run>/eval_<tag>/diagnosis.json
"""
import argparse, csv, json, os, sys
from multiprocessing import Pool
import numpy as np
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)


def diag(args):
    seed, ckpt = args
    import torch; torch.set_num_threads(1)
    from casil.tasks.t1_twist_leg import T1Task, T1Config
    from casil.envs.bimanual_utter import BimanualUtterEnv, SceneSpec
    from casil.policies.bc import BCRunner
    task = T1Task(T1Config(mode="full"), env=BimanualUtterEnv(scene=SceneSpec(gripper_force=20.0)))
    env = task.env; m, d = env.model, env.data
    leg = m.body(f"leg{task.cfg.leg}").id
    log = []
    orig = env.step
    st = dict(k=0)

    def step(n=1):
        for _ in range(n):
            orig(1); st["k"] += 1
            if st["k"] % 20 == 0 and hasattr(task, "t0"):
                p = env.tcp_pose("L")[0]
                R = d.xmat[leg].reshape(3, 3); c = d.xpos[leg]
                r = p - c; dist = np.linalg.norm(r - R[:, 2] * (r @ R[:, 2]))       # TCP ↔ 다리 축 거리
                log.append((d.time - task.t0, dist, float(d.ctrl[env.grip["L"]]), float(d.qpos[task.j7["L"]]),
                            float(np.degrees(np.arccos(np.clip(R[2, 2], -1, 1)))), bool(task.thread.engaged),
                            float(p[2] - task.info["hole_est"][2] - task.grasp_offset())))
    env.step = step
    BCRunner(ckpt, temporal_ens=0.1).run(task, seed)
    L = np.array(log, dtype=float)
    lost = np.where(L[:, 1] > 0.03)[0]
    out = dict(seed=seed, engaged=bool(task.thread.engaged), lost=bool(len(lost)))
    if len(lost):
        i = lost[0]
        w = L[max(0, i - 50):i + 1]                   # 놓치기 전 1 s
        out.update(t_lost=float(L[i, 0]), grip_cmd_before_mm=[round(x * 1e3, 1) for x in w[::10, 2]],
                   grip_open_cmd_max_before_mm=float(w[:, 2].max() * 1e3), leg_tilt_deg_at_lost=float(L[i, 4]),
                   tip_height_rel_mm_before=float(w[0, 6] * 1e3))
    out["leg_tilt_deg_max"] = float(L[:, 4].max())
    out["grip_cmd_max_mm"] = float(L[:, 2].max() * 1e3)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", default="mlp_h3_c16_s1")
    ap.add_argument("--tag", default="heldout_ens")
    a = ap.parse_args()
    rd = os.path.join(ROOT, "experiments", "exp004_bc_t1", a.run)
    rows = list(csv.DictReader(open(os.path.join(rd, f"eval_{a.tag}", "episodes.csv"), encoding="utf-8")))
    fail = [int(r["seed"]) for r in rows if r["success"] != "True"]
    ok = [int(r["seed"]) for r in rows if r["success"] == "True"][:6]           # 비교용 성공 6 개
    with Pool(12) as p:
        res = p.map(diag, [(s, os.path.join(rd, "model.pt")) for s in fail + ok])
    out = dict(fail=res[:len(fail)], success_sample=res[len(fail):])
    json.dump(out, open(os.path.join(rd, f"eval_{a.tag}", "diagnosis.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    for r in res:
        print(("실패 " if r["seed"] in fail else "성공 ") + json.dumps(r, ensure_ascii=False))


if __name__ == "__main__":
    main()
