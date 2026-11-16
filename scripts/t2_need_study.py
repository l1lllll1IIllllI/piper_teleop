"""T2 필요성 측정: 상판-바닥 마찰 μ 를 낮추면 한 팔 스크립트 전문가(상판 지지 없음)가 실패하는가, 상판은 얼마나 밀리고 도는가.
→ results/t2_need/<시각>/ (episodes.csv, summary.json)

  python scripts/t2_need_study.py --mus 0.8 0.5 0.3 0.2 0.1 --seeds 0 20
seed 0–19 = 개발 seed (held-out 100000+ 은 쓰지 않음). μ 는 상판과 바닥 geom 모두에 같은 값 (접촉 μ = 둘 중 큰 값).
"""
import argparse, csv, json, os, sys, time
from multiprocessing import Pool
import numpy as np
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)


def one(args):
    mu, seed, support, depth = args
    from casil.tasks.t1_twist_leg import T1Task, T1Config, run_episode
    from casil.envs.bimanual_utter import BimanualUtterEnv, SceneSpec
    task = T1Task(T1Config(mode="full", support=support, press_depth=depth), env=BimanualUtterEnv(scene=SceneSpec(gripper_force=20.0, floor_friction=mu, top_friction=mu)))
    try:
        r = run_episode(seed, task=task)
    except Exception as e:
        return dict(mu=mu, seed=seed, support=support, success=False, error=repr(e)[:200])
    return dict(mu=mu, seed=seed, support=support, support_force_N=r.get("support_force_N"), error="", **{k: r[k] for k in ("success", "engaged", "locked", "damaged", "phase", "top_shift_mm", "top_rot_deg",
                                                                  "peak_thread_tau", "regrasps")})


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mus", type=float, nargs="+", default=[0.8, 0.5, 0.3, 0.2, 0.1])
    ap.add_argument("--seeds", type=int, nargs=2, default=[0, 20])
    ap.add_argument("--procs", type=int, default=12)
    ap.add_argument("--support", action="store_true", help="T2: 다른 팔로 상판 누르기")
    ap.add_argument("--press_depth", type=float, default=0.006)
    a = ap.parse_args()
    out = os.path.join(ROOT, "results", "t2_need", time.strftime("%Y%m%d-%H%M%S"))
    jobs = [(mu, s, a.support, a.press_depth) for mu in a.mus for s in range(*a.seeds)]
    with Pool(a.procs) as p:
        rows = p.map(one, jobs)
    os.makedirs(out)
    keys = sorted({k for r in rows for k in r})
    with open(os.path.join(out, "episodes.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, keys); w.writeheader(); w.writerows(rows)
    summ = {}
    for mu in a.mus:
        R = [r for r in rows if r["mu"] == mu]
        rot = [r["top_rot_deg"] for r in R if "top_rot_deg" in r]
        sh = [r["top_shift_mm"] for r in R if "top_shift_mm" in r]
        sf = [r["support_force_N"] for r in R if r.get("support_force_N") is not None]
        summ[str(mu)] = dict(n=len(R), support_force_N_median=float(np.median(sf)) if sf else None, success=sum(r["success"] for r in R), engaged=sum(bool(r.get("engaged")) for r in R),
                             errors=sum(bool(r["error"]) for r in R),
                             top_rot_deg_median=float(np.median(rot)) if rot else None, top_rot_deg_max=float(np.max(rot)) if rot else None,
                             top_shift_mm_median=float(np.median(sh)) if sh else None, top_shift_mm_max=float(np.max(sh)) if sh else None)
    json.dump(dict(seeds=a.seeds, support=a.support, press_depth=a.press_depth, summary=summ), open(os.path.join(out, "summary.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print(out); print(json.dumps(summ, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
