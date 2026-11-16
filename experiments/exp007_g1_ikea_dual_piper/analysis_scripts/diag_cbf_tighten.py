"""CBF 필터가 조이기에 주는 영향 계측 (exp007, 2026-11-12, val seed 만).

diag_final_tighten.run 을 그대로 써서 (계측은 읽기만) 조건 × seed 를 병렬 실행하고 스트로크 단위로 요약한다.
    diag_cbf_tighten.py --conds base cbf base_grip cbf_grip --seeds 810001 ... --out results/exp007/diag_cbf
조건
    base      : 규약 v2 실행기 (abs_height) + 필터 관찰 모드 (명령을 바꾸지 않음)
    cbf       : + CBF 필터 (r 3 mm, z 3 mm, e 12°)
    cbf_lag   : + 작업공간 추종 장벽 (m 5 mm)
    cbf_closed / cbf_open : 필터를 손을 쥔 동안만 / 놓은 동안만 적용 (구간별 영향 분리)
    *_grip    : 같은 구성에 그리퍼 kp 1250 N/m · 힘 상한 25 N (2026-11-11 분석의 진단 조건 — 기본값 아님, 마찰 전달 한계를 없앤 경우)
출력: <out>/<cond>/policy_<seed>.json (결과 + 스트로크), <out>/summary.json
"""
import argparse
import json
import multiprocessing as mp
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, ROOT); sys.path.insert(0, HERE)

GRIP = dict(gripper_kp=1250.0, gripper_force=25.0)
_ex = lambda **cbf: dict(abs_height=True, cbf=cbf)
CONDS = {
    "base": dict(executor=_ex(active=False)),
    "cbf": dict(executor=_ex(active=True)),
    "cbf_lag": dict(executor=_ex(active=True, m_mm=5.0)),
    "cbf_closed": dict(executor=_ex(active=True, when="closed")),          # 손을 쥔 동안만 필터
    "cbf_open": dict(executor=_ex(active=True, when="open")),              # 손을 놓은 동안만 필터
    "cbf_closed_grip": dict(executor=_ex(active=True, when="closed"), sim=GRIP),
    "base_grip": dict(executor=_ex(active=False), sim=GRIP),
    "cbf_grip": dict(executor=_ex(active=True), sim=GRIP),
    "cbf_lag_grip": dict(executor=_ex(active=True, m_mm=5.0), sim=GRIP),
}


def job(args):
    cond, seed, ckpt, max_sec, out = args
    import diag_final_tighten as D
    res, R, F = D.run(seed, "policy", ckpt, max_sec, 10, CONDS[cond])
    d = os.path.join(out, cond)
    os.makedirs(d, exist_ok=True)
    row = dict(cond=cond, seed=seed, **{k: res.get(k) for k in ("success", "tight", "tight_static", "t_tight", "turns", "leg_tilt_deg", "top_moved_mm", "n_lock",
                                                              "final_preload", "n_release", "reason", "sec")})
    if R is not None:
        S = D.strokes(R, F)
        res["strokes"] = S
        c = lambda n: R[:, D.COLS.index(n)]
        seated = c("seated") > 0.5
        row["t_seat"] = float(c("t")[seated][0]) if seated.any() else None
        cl = [s for s in S if s["closed"]]
        pre = [s for s in cl if not s["seated0"]]; post = [s for s in cl if s["seated0"]]
        med = lambda v: float(np.median(v)) if len(v) else None
        row.update(n_stroke_pre=len(pre), n_stroke_post=len(post),
                   dphi_pre_med=med([s["dphi_deg"] for s in pre]), dpsi_pre_med=med([s["dpsi_deg"] for s in pre]),
                   squeeze_pre_med=med([s["squeeze"] for s in pre]), squeeze_post_med=med([s["squeeze"] for s in post]),
                   squeeze_post_max=float(max((s["squeeze"] for s in post), default=np.nan)),
                   tau_fing_post_max=float(max((s["max_tau_fing"] for s in post), default=np.nan)),
                   tau_seat_post_max=float(max((s["max_tau_seat"] for s in post), default=np.nan)),
                   n_unlock=int(sum(e["kind"] == "unlock" for e in res["lock_events"])))
        np.savez_compressed(os.path.join(d, f"policy_{seed}.npz"), rows=R, frames=F, cols=np.array(D.COLS))
    with open(os.path.join(d, f"policy_{seed}.json"), "w", encoding="utf-8") as f:
        json.dump(dict(result=res, overrides=CONDS[cond]), f, ensure_ascii=False, indent=1, default=float)
    print(json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in row.items()}, ensure_ascii=False), flush=True)
    return row


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--conds", nargs="+", required=True, choices=sorted(CONDS))
    ap.add_argument("--seeds", type=int, nargs="+", required=True)
    ap.add_argument("--ckpt", default=os.path.join(ROOT, "runs", "exp007v2h_hand_mlp_s0", "best.pt"))
    ap.add_argument("--max_sec", type=float, default=230.0)
    ap.add_argument("--workers", type=int, default=20)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    assert all(810000 <= s < 820000 for s in a.seeds), "val seed 만"
    os.makedirs(a.out, exist_ok=True)
    jobs = [(c, s, a.ckpt, a.max_sec, a.out) for s in a.seeds for c in a.conds]
    with mp.Pool(min(a.workers, len(jobs))) as pool:
        rows = pool.map(job, jobs, chunksize=1)
    summ = {}
    for c in a.conds:
        R = [r for r in rows if r["cond"] == c and r.get("reason") is None]
        g = lambda k: [r[k] for r in R if r.get(k) is not None and not (isinstance(r[k], float) and np.isnan(r[k]))]
        med = lambda k: float(np.median(g(k))) if g(k) else None
        summ[c] = dict(overrides=CONDS[c], n_started=len(R), success=int(sum(bool(r["success"]) for r in R)), tight_static=int(sum(bool(r["tight_static"]) for r in R)),
                       fail_seeds=[r["seed"] for r in R if not r["success"]], n_unlock_total=int(sum(r.get("n_unlock", 0) for r in R)),
                       **{f"{k}_median": med(k) for k in ("t_seat", "t_tight", "n_stroke_pre", "n_stroke_post", "dphi_pre_med", "dpsi_pre_med", "squeeze_pre_med",
                                                         "squeeze_post_med", "squeeze_post_max", "tau_fing_post_max", "tau_seat_post_max", "leg_tilt_deg", "top_moved_mm")})
        print(c, json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in summ[c].items() if k != "overrides"}, ensure_ascii=False))
    p = os.path.join(a.out, "summary.json")
    old = json.load(open(p, encoding="utf-8")) if os.path.exists(p) else dict(conds={}, rows=[])
    old["conds"].update(summ)
    old["rows"] = [r for r in old["rows"] if (r["cond"], r["seed"]) not in {(x["cond"], x["seed"]) for x in rows}] + rows
    json.dump(old, open(p, "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
    print("saved", p)
