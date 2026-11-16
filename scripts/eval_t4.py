"""T4(실제 구멍 4 개, 팔마다 2 개, 두 팔 동시) 스크립트 전문가 평가 → results/t4/<이름>_<시각>/ (episodes.jsonl, summary.json, config.json).

  python scripts/eval_t4.py --n 48 --seed0 0          # 개발 seed
- ⚠️ 다리 공급·넣기 실패 다리 치우기는 오라클 (casil/tasks/t4_four_legs.py 머리말). 성공 = 다리 4 개 모두 잠김 & 손상 없음 ≠ 테이블 조립 완료
- 성공률은 Wilson 95% 신뢰구간. 구멍별(가까운/먼 × 왼/오른) 잠김률도 기록
"""
import argparse, os, sys, json, time
from datetime import datetime
from multiprocessing import Pool
import numpy as np
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from scripts.eval_t1 import wilson


def one(args):
    seed, sim, kw, supply, t4kw = args
    from casil.tasks.t4_four_legs import run_episode, T4Config
    try:
        return run_episode(seed, T4Config(simultaneous=sim, expert_kw=kw, supply_mode=supply, **t4kw))
    except Exception as e:
        return dict(seed=seed, success=False, error=repr(e))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=48)
    ap.add_argument("--seed0", type=int, default=0)
    ap.add_argument("--procs", type=int, default=12)
    ap.add_argument("--sequential", action="store_true", help="두 팔을 차례로 (기본: 동시)")
    ap.add_argument("--expert_kw", default="{}", help='ScriptedTwister 추가 인자 JSON, 예: {"tip_bias_k": 1.5}')
    ap.add_argument("--tag", default="", help="결과 폴더 이름 접미사")
    ap.add_argument("--supply", default="oracle", choices=["oracle", "pick"], help="다리 공급: 오라클 순간 배치 | 바닥 집기+지그")
    ap.add_argument("--t4_kw", default="{}", help='T4Config 추가 인자 JSON, 예: {"grasp_off_bias": 0.001}')
    ap.add_argument("--perception", default="oracle_noise", choices=["oracle_noise", "camera"], help="구멍·다리 추정: 참값+잡음 | 깊이 카메라")
    ap.add_argument("--cam_kw", default="{}", help='DepthCamConfig 인자 JSON, 예: {"noise_1m": 0.002}')
    a = ap.parse_args()
    kw = json.loads(a.expert_kw); t4kw = json.loads(a.t4_kw)
    t4kw.update(perception=a.perception, cam_kw=json.loads(a.cam_kw))
    from casil.expman.provenance import code_fingerprint
    from casil.tasks.t4_four_legs import T4Config
    name = f"t4_{'seq' if a.sequential else 'sim'}_n{a.n}_seed{a.seed0}" + (f"_{a.tag}" if a.tag else "")
    out = os.path.join(ROOT, "results", "t4", f"{name}_{datetime.now():%Y%m%d-%H%M%S}")
    os.makedirs(out, exist_ok=False)
    w0 = time.time()
    with Pool(a.procs) as p:
        rs = p.map(one, [(a.seed0 + i, not a.sequential, kw, a.supply, t4kw) for i in range(a.n)])
    with open(os.path.join(out, "episodes.jsonl"), "w", encoding="utf-8") as f:
        for r in rs:
            f.write(json.dumps(r, ensure_ascii=False, default=str) + "\n")
    ok = [r for r in rs if "error" not in r]
    k = sum(bool(r["success"]) for r in rs)
    holes = {}
    for r in ok:
        for p in r["per_leg"]:
            far = p["hole"] in (2, 3)
            key = f"{p['arm']}_{'far' if far else 'near'}"
            h = holes.setdefault(key, dict(locked=0, engaged=0, n=0))
            h["locked"] += p["locked"]; h["engaged"] += p["engaged"]; h["n"] += 1
    for h in holes.values():
        h["locked_wilson95"] = wilson(h["locked"], h["n"])
    summ = dict(n=a.n, seeds=[a.seed0, a.seed0 + a.n - 1], simultaneous=not a.sequential,
                success=k, success_rate=k / a.n, success_wilson95=wilson(k, a.n),
                n_locked_hist={i: sum(r.get("n_locked") == i for r in ok) for i in range(5)},
                per_hole=holes, supply=a.supply, perception=a.perception,
                pick_failed=sum(x.get("phase") == "pick_failed" for r in ok for arm in r["log"] for x in r["log"][arm]),
                percep_failed=sum(bool(r.get("percep", {}).get("fail")) for r in ok),
                hole_err_mm_mean=float(np.mean([e for r in ok for e in r.get("percep", {}).get("hole_err_mm", [])])) if a.perception == "camera" else None,
                leg_tip_err_mm_mean=float(np.mean([v for r in ok for k, v in r.get("percep", {}).items() if k.endswith("_tip_err_mm")])) if a.perception == "camera" and a.supply == "pick" else None,
                damaged=sum(bool(r.get("damaged")) for r in ok), errors=len(rs) - len(ok),
                t_all_locked_mean_s=float(np.mean([r["t_all_locked"] for r in ok if r["t_all_locked"] is not None])) if k else None,
                sim_time_mean_s=float(np.mean([r["sim_time_s"] for r in ok])) if ok else None,
                episodes_with_arm_arm_contact=sum(r["arm_arm_steps"] > 0 for r in ok),
                episodes_with_arm_top_contact=sum(r["arm_top_steps"] > 0 for r in ok),
                episodes_with_arm_other_leg_contact=sum(r["arm_other_leg_steps"] > 0 for r in ok),
                top_shift_mm_max=float(max(r["top_shift_mm"] for r in ok)) if ok else None,
                top_rot_deg_max=float(max(r["top_rot_deg"] for r in ok)) if ok else None,
                wall_s=time.time() - w0)
    json.dump(summ, open(os.path.join(out, "summary.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=str)
    note = ("기술 정책(BC) 이 넣기+조이기+놓기 구간을 대신함 (casil.policies.skill_bc). 집기·운반·실패 다리 치우기 = T4 그대로 (치우기 = 오라클)"
            if t4kw.get("skill_policy") else "스크립트 전문가 기준선. 다리 공급·실패 다리 치우기 = 오라클")
    json.dump(dict(args=vars(a), t4config=vars(T4Config(expert_kw=kw, supply_mode=a.supply, **t4kw)), code_fingerprint=code_fingerprint(), note=note),
              open(os.path.join(out, "config.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=str)
    print(json.dumps(summ, ensure_ascii=False, indent=1, default=str))
    print("저장:", out)


if __name__ == "__main__":
    main()
