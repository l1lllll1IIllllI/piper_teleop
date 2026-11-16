"""안전층 평가 폴더 요약: 성공·손상·실패 유형 + 안전층 통계(개입 비율, 최대 추정 힘/토크, 보정량) + (특권) 구간별 나사 최대 토크·축력 분포.
  python t4_safety_summ.py <folder-substring> [<substring> ...]
필터 없는 기존 폴더(safety_* 없음)도 받되 peak_* 가 없으면 '-' 로 표시 (2026-11-02 이전 결과).
"""
import sys, json, glob, os
from collections import Counter
import numpy as np

root = r"C:\Users\PC\Desktop\Claude\casil\results\t4"


def fail_type(p, lg):
    if lg is None:
        return "no_log"
    ph = lg.get("phase")
    if ph == "pick_failed":
        return "pick_failed"
    if ph == "damaged":
        return "damaged"
    if p["locked"]:
        return f"{ph}_locked" if ph != "done" else "ok"
    return f"{ph}_{'engaged' if p['engaged'] else 'not_engaged'}"


for sub in sys.argv[1:]:
    for d in sorted(glob.glob(os.path.join(root, f"*{sub}*"))):
        s = json.load(open(os.path.join(d, "summary.json"), encoding="utf-8"))
        eps = [json.loads(l) for l in open(os.path.join(d, "episodes.jsonl"), encoding="utf-8")]
        ft, inter, steps, maxF, maxT, corr, ptau, pforce, intervened_legs = Counter(), 0, 0, [], [], [], [], [], 0
        n_legs = 0
        for e in eps:
            for p in e["per_leg"]:
                lg = next((x for x in e["log"].get(p["arm"], []) if x.get("hole") == p["hole"]), None)
                t = fail_type(p, lg)
                if t != "ok":
                    ft[t] += 1
                if lg is None:
                    continue
                n_legs += 1
                if "safety_steps" in lg:
                    inter += lg["safety_intervened"]; steps += lg["safety_steps"]; intervened_legs += int(lg["safety_intervened"] > 0)
                    corr.append(lg.get("safety_mean_corr_rad", 0.0))
                    if "safety_max_force" in lg: maxF.append(lg["safety_max_force"])
                    if "safety_max_tau" in lg: maxT.append(lg["safety_max_tau"])
                if "peak_tau" in lg:
                    ptau.append(lg["peak_tau"]); pforce.append(lg["peak_force"])
        name = os.path.basename(d)
        print(f"{name}\n  성공 {s['success']}/{s['n']} 손상 {s['damaged']} 집기실패 {s['pick_failed']} | 실패유형 {dict(ft)}")
        tl = s.get("t_all_locked_mean_s")
        print(f"  다른다리 접촉 에피소드 {s['episodes_with_arm_other_leg_contact']} 상판 이동 최대 {s['top_shift_mm_max']:.1f} mm 전부잠김 평균 {'-' if tl is None else f'{tl:.0f} s'}")
        if steps:
            print(f"  안전층: 개입 스텝 {inter}/{steps} ({100 * inter / steps:.1f} %), 개입 있는 구간 {intervened_legs}/{n_legs}, 평균 보정 {np.mean(corr):.5f} rad"
                  + (f", 추정 힘 최대 {max(maxF):.1f} N (구간 최대의 중앙 {np.median(maxF):.1f})" if maxF else "")
                  + (f", 손목 토크 최대 {max(maxT):.2f} N·m (중앙 {np.median(maxT):.2f})" if maxT else ""))
        if ptau:
            pt, pf = np.array(ptau), np.array(pforce)
            print(f"  나사(특권) 최대 토크: max {pt.max():.2f} p95 {np.percentile(pt, 95):.2f} 중앙 {np.median(pt):.2f} N·m (> 1.0: {(pt > 1.0).sum()} 구간) | "
                  f"최대 축력: max {pf.max():.0f} p95 {np.percentile(pf, 95):.0f} 중앙 {np.median(pf):.0f} N (> 50: {(pf > 50).sum()})")
        else:
            print("  나사(특권) 최대 토크·축력: - (기록 없음)")
