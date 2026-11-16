"""T1 하위 과제 스크립트 전문가 기준선 평가 → results/t1/<이름>_<시각>/ (episodes.csv, summary.json, config.json).

  python scripts/eval_t1.py --mode full --grip 20 --n 50
- 평가 seed 는 개발(디버깅)에 쓴 0–11 과 겹치지 않게 seed0=100000 부터 (개발 split 과 분리)
- 성공률은 Wilson 95% 신뢰구간. 실험 관리 체계(runs/, EXPERIMENTS.csv)는 펙 과제 스키마라 아직 연결하지 않음 — 별도 폴더에 기록
"""
import argparse, os, sys, json, csv, time
from datetime import datetime
from multiprocessing import Pool
import numpy as np
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)


def one(args):
    mode, seed, grip, extra = args
    from casil.tasks.t1_twist_leg import run_episode, T1Config, T1Task, ScriptedTwister
    from casil.envs.bimanual_utter import BimanualUtterEnv, SceneSpec
    try:
        task = T1Task(T1Config(mode=mode), env=BimanualUtterEnv(scene=SceneSpec(gripper_force=grip)))
        return run_episode(seed, task=task, expert=ScriptedTwister(tight_extra_deg=extra))
    except Exception as e:
        return dict(seed=seed, mode=mode, success=False, error=repr(e))


def wilson(k, n, z=1.96):
    if n == 0:
        return (np.nan, np.nan)
    p = k / n
    den = 1 + z * z / n
    c = (p + z * z / (2 * n)) / den
    h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return (max(0.0, c - h), min(1.0, c + h))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", required=True, choices=["insert", "twist", "full"])
    ap.add_argument("--grip", type=float, default=20.0)
    ap.add_argument("--n", type=int, default=50)
    ap.add_argument("--seed0", type=int, default=100000)
    ap.add_argument("--procs", type=int, default=12)
    ap.add_argument("--extra_deg", type=float, default=0.0, help="전문가 조임 감지 후 추가 회전 (기본 0 = 이전 동작)")
    a = ap.parse_args()
    from casil.expman.provenance import code_fingerprint
    name = f"{a.mode}_grip{int(a.grip)}N_n{a.n}" + (f"_extra{a.extra_deg:g}deg_seed{a.seed0}" if a.extra_deg else "")
    out = os.path.join(ROOT, "results", "t1", f"{name}_{datetime.now():%Y%m%d-%H%M%S}")
    os.makedirs(out, exist_ok=False)
    w0 = time.time()
    with Pool(a.procs) as p:
        rs = p.map(one, [(a.mode, a.seed0 + i, a.grip, a.extra_deg) for i in range(a.n)])
    cols = sorted({k for r in rs for k in r})
    with open(os.path.join(out, "episodes.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        for r in rs:
            w.writerow({k: ("" if r.get(k) is None else r.get(k)) for k in cols})
    k = sum(bool(r["success"]) for r in rs)
    ok = [r for r in rs if r["success"]]
    summ = dict(mode=a.mode, gripper_force_N=a.grip, n=a.n, seeds=[a.seed0, a.seed0 + a.n - 1],
                success=k, success_rate=k / a.n, success_wilson95=wilson(k, a.n),
                damaged=sum(bool(r.get("damaged")) for r in rs), errors=sum("error" in r for r in rs),
                t_engaged_mean_s=float(np.mean([r["t_engaged"] for r in ok if r.get("t_engaged") is not None])) if ok else None,
                t_locked_mean_s=float(np.mean([r["t_locked"] for r in ok if r.get("t_locked") is not None])) if ok and a.mode != "insert" else None,
                regrasps_mean=float(np.mean([r.get("regrasps", 0) for r in ok])) if ok else None,
                insert_judgement_accuracy=float(np.mean([r["insert_judgement_correct"] for r in rs if "insert_judgement_correct" in r]))
                if any("insert_judgement_correct" in r for r in rs) else None,
                failure_phases={ph: sum(1 for r in rs if not r["success"] and r.get("phase") == ph)
                                for ph in sorted({r.get("phase") for r in rs if not r["success"]}, key=str)},
                wall_s=time.time() - w0)
    json.dump(summ, open(os.path.join(out, "summary.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=str)
    json.dump(dict(args=vars(a), code_fingerprint=code_fingerprint(), note="스크립트 전문가 기준선 (특권 정보는 평가에만 사용)"),
              open(os.path.join(out, "config.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=str)
    print(json.dumps(summ, ensure_ascii=False, default=str))
    print("저장:", out)


if __name__ == "__main__":
    main()
