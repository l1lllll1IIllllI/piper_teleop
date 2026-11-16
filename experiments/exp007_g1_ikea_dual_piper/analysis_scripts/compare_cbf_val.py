"""CBF 필터 val 짝 비교: 같은 seed·같은 정책·같은 실행기에서 기준(관찰 모드)과 필터 구성의 결과·장벽 통계.

    compare_cbf_val.py <기준.json> <필터.json> [<필터2.json> ...] --out results/exp007/cbf_val_compare_<이름>.json
기준 파일은 --cbf monitor 로 돌린 것 (명령을 바꾸지 않으므로 필터 없는 실행과 같은 결과 + 같은 통계).
성공 수는 짝 부호 검정, 연속 지표는 seed 별 차이의 중앙값과 '줄어든 seed 수' (둘 다 시작 가능한 seed 만).
"""
import argparse
import json
import math
import os

import numpy as np


def sign_test(b, c):
    n = b + c
    if n == 0:
        return 1.0
    return min(1.0, 2 * sum(math.comb(n, i) for i in range(0, min(b, c) + 1)) / 2 ** n)


def load(p):
    J = json.load(open(p, encoding="utf-8"))
    return J["summary"], {e["seed"]: e for e in J["episodes"]}


METRICS = [("closed", "axis_cmd_mm", "max"), ("closed", "axis_meas_mm", "max"), ("closed", "axis_meas_mm", "p95"), ("closed", "axis_meas_mm", "mean"),
           ("open", "axis_cmd_mm", "max"), ("open", "axis_meas_mm", "max"), ("open", "axis_meas_mm", "p95"), ("open", "axis_meas_mm", "mean"),
           ("closed", "z_cmd_mm", "max"), ("open", "z_cmd_mm", "max"), ("open", "z_meas_mm", "max"), ("open", "z_meas_mm", "p95"),
           ("all", "err_deg", "max"), ("all", "err_deg", "mean")]
SCALARS = ["t_tight", "top_moved_mm", "leg_tilt_deg", "turns"]

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("base")
    ap.add_argument("variants", nargs="+")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    sb, B = load(a.base)
    out = dict(base=dict(file=os.path.basename(a.base), success=sb["success"], n=sb["n"], wilson95=sb["wilson95"], t_tight_med=sb["t_tight_med"]), variants=[])
    for p in a.variants:
        sv, V = load(p)
        seeds = sorted(set(B) & set(V))
        ok_b = {s: bool(B[s].get("success")) for s in seeds}; ok_v = {s: bool(V[s].get("success")) for s in seeds}
        only_b = [s for s in seeds if ok_b[s] and not ok_v[s]]; only_v = [s for s in seeds if ok_v[s] and not ok_b[s]]
        run = [s for s in seeds if "cbf" in B[s] and "cbf" in V[s]]             # 둘 다 시작된 seed
        row = dict(file=os.path.basename(p), executor=sv["executor"], success=sv["success"], n=sv["n"], wilson95=sv["wilson95"], t_tight_med=sv["t_tight_med"],
                   paired=dict(both=sum(ok_b[s] and ok_v[s] for s in seeds), only_base=only_b, only_variant=only_v,
                               neither=[s for s in seeds if not ok_b[s] and not ok_v[s]], sign_test_p=sign_test(len(only_b), len(only_v))),
                   n_started=len(run), damaged=sv["damaged"], n_release=int(sum(V[s].get("n_release", 0) for s in run)),
                   filter_counts={k: int(sum(V[s]["cbf"][k] for s in run)) for k in ("ticks", "modified", "corrected", "shrunk", "hold", "qp_fail", "exit_axis", "exit_z", "exit_err")},
                   base_exit_counts={k: int(sum(B[s]["cbf"][k] for s in run)) for k in ("ticks", "exit_axis", "exit_z", "exit_err")},
                   slow_frac_max=float(max(V[s]["cbf"]["slow_frac"] for s in run)), metrics={}, scalars={})
        for ph, m, st in METRICS:
            xb = np.array([B[s]["cbf"][ph][m][st] for s in run]); xv = np.array([V[s]["cbf"][ph][m][st] for s in run])
            row["metrics"][f"{ph}.{m}.{st}"] = dict(base_median=float(np.median(xb)), variant_median=float(np.median(xv)), base_max=float(xb.max()), variant_max=float(xv.max()),
                                                    diff_median=float(np.median(xv - xb)), n_lower=int(np.sum(xv < xb)), n_higher=int(np.sum(xv > xb)),
                                                    sign_test_p=sign_test(int(np.sum(xv < xb)), int(np.sum(xv > xb))))
        for k in SCALARS:
            ss = [s for s in run if B[s].get(k) is not None and V[s].get(k) is not None]
            xb = np.array([B[s][k] for s in ss]); xv = np.array([V[s][k] for s in ss])
            row["scalars"][k] = dict(n=len(ss), base_median=float(np.median(xb)), variant_median=float(np.median(xv)), base_max=float(xb.max()), variant_max=float(xv.max()),
                                     diff_median=float(np.median(xv - xb)), n_lower=int(np.sum(xv < xb)), n_higher=int(np.sum(xv > xb)),
                                     sign_test_p=sign_test(int(np.sum(xv < xb)), int(np.sum(xv > xb))))
        out["variants"].append(row)
        print(f"\n== {row['file']}  success {row['success']}/{row['n']} (base {sb['success']}/{sb['n']})  only_base {only_b} only_variant {only_v} p={row['paired']['sign_test_p']:.3f}")
        print("   filter", row["filter_counts"], "base exits", row["base_exit_counts"], "slow_frac_max", round(row["slow_frac_max"], 3), "release", row["n_release"])
        for k, v in {**row["metrics"], **row["scalars"]}.items():
            print(f"   {k:28s} median {v['base_median']:8.2f} -> {v['variant_median']:8.2f}   max {v['base_max']:8.2f} -> {v['variant_max']:8.2f}   lower/higher {v['n_lower']:2d}/{v['n_higher']:2d}  p={v['sign_test_p']:.4f}")
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    json.dump(out, open(a.out, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print("saved", a.out)
