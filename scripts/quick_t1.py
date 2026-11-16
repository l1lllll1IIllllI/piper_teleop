"""T1 하위 과제 빠른 점검 (개발용, runs/ 에 기록하지 않음): 병렬로 여러 seed 실행 후 요약.

  python scripts/quick_t1.py --mode insert --seeds 0-11
"""
import argparse, os, sys, json
from multiprocessing import Pool
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def one(args):
    mode, seed, grip = args
    from casil.tasks.t1_twist_leg import run_episode, T1Config, T1Task
    from casil.envs.bimanual_utter import BimanualUtterEnv, SceneSpec
    try:
        task = T1Task(T1Config(mode=mode), env=BimanualUtterEnv(scene=SceneSpec(gripper_force=grip)))
        return run_episode(seed, task=task)
    except Exception as e:                                   # 실패도 결과로 남김
        return dict(seed=seed, mode=mode, success=False, error=repr(e))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", default="insert")
    ap.add_argument("--seeds", default="0-11")
    ap.add_argument("--procs", type=int, default=12)
    ap.add_argument("--grip", type=float, default=10.0, help="그리퍼 조임력 상한 N (민감도 분석)")
    a = ap.parse_args()
    lo, hi = (int(v) for v in a.seeds.split("-"))
    with Pool(a.procs) as p:
        rs = p.map(one, [(a.mode, s, a.grip) for s in range(lo, hi + 1)])
    keys = ["seed", "success", "phase", "expert_inserted", "engaged", "locked", "damaged", "search_steps", "regrasps",
            "t_engaged", "t_locked", "turns", "peak_thread_tau", "hole_est_err_mm", "error"]
    for r in rs:
        print(json.dumps({k: (round(r[k], 3) if isinstance(r.get(k), float) else r.get(k)) for k in keys if k in r}, ensure_ascii=False))
    sr = np.mean([r["success"] for r in rs])
    print(f"== {a.mode} (grip {a.grip} N): 성공 {sum(r['success'] for r in rs)}/{len(rs)} ({sr:.2f}), 손상 {sum(bool(r.get('damaged')) for r in rs)}, "
          f"오류 {sum('error' in r for r in rs)}")
    if any("insert_judgement_correct" in r for r in rs):
        print("   전문가 삽입 판단 정확도", np.mean([r["insert_judgement_correct"] for r in rs if "insert_judgement_correct" in r]))


if __name__ == "__main__":
    main()
