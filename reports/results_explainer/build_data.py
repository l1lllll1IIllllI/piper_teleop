"""설명 페이지용 데이터 뽑기: results/exp007/*.json → page.html 의 /*DATA*/ 자리에 넣어 index.html 을 만든다 (수치를 손으로 옮기지 않음)."""
import json, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
R = os.path.abspath(os.path.join(HERE, "..", "..", "results", "exp007"))
L = lambda f: json.load(open(os.path.join(R, f), encoding="utf-8"))

# 1) 오차 예산: 받는 폭 w × 손목 보정 × 구멍 오차 δ — 관측 성공 / 30 과 예측 확률
P = L("insert_budget_pred_v1.json")
budget = [dict(w=r["w_mm"], comp={None: "none", "[5]": "j6", "[3, 4, 5]": "wrist"}.get(str(r["comp"]) if r["comp"] is not None else None, str(r["comp"])),
               d=r["delta_mm"], s=r["success"], n=r["n"], p=round(r["p_pred"], 4), g=bool(r["guaranteed"])) for r in P["rows"]]
bsum = P["summary"]

# 2) Bloom 형 기준선 비교 (성공 / 30)
J = L("insert_bloom_val_v1.json")
def name(b):
    f = b.get("fun", {})
    if b["method"] != "funnel_trust":
        return b["method"]
    return f"bloom_{f['mode']}_g{f['gamma_c']:g}" if f.get("kind") == "bloom" else "ours"
bloom = []
for b in J["episodes"]:
    m = name(b)
    if m in ("none_trust", "ours", "bloom_funnel_g20", "bloom_funnel_g1", "bloom_plane_g20"):
        E = b["episodes"]
        F = [r["funnel"] for r in E if r.get("ok") and "funnel" in r]
        m0 = sorted(r["mouth0_mm"]["t"] for r in E if r.get("ok") and "mouth0_mm" in r)
        bloom.append(dict(comp="wrist" if "comp" in b else "none", e=b["e_mm"], m=m, s=int(sum(r["success"] for r in E)), n=len(E),
                          exit_ep=int(sum((f["exit_funnel"] + f["exit_depth"]) > 0 for f in F)) if m != "none_trust" else None,
                          t_mouth=round(m0[len(m0) // 2], 2) if m0 else None))

# 3) 실시간: 시뮬 시간 vs 실시간 (같은 seed), 단독 시간 측정
RT = L("insert_rt_val_v1.json")
rt = []
for s in RT["conditions"]:
    rt.append(dict(comp="wrist" if "comp" in s else "none", filt=s["method"] == "funnel_trust", qp=s.get("fun", {}).get("qp"), mode="rt" if s.get("rt") else "sim",
                   s=s["success"], n=s["n"], gap_p99=(s.get("realtime") or {}).get("gap_ms_p99_max"), filt_p99=(s.get("realtime") or {}).get("ms_filter_p99_max")))
bench = []
for f, tag in (("rt_bench_v1.json", None), ("rt_bench_tracker_v1.json", None)):
    for x in L(f)["runs"]:
        bench.append(dict(qp=x["qp"], load=x["load"], sw=x["switch_ms"], gap_p99=round(x["right"]["gap_ms_p99"], 2), gap_max=round(x["right"]["gap_ms_max"], 1),
                          left_gap_p99=round(x["left"]["gap_ms_p99"], 2), filt_p99=round(x["right"]["ms_filter"]["p99"], 2),
                          track_med=round(x["track_ms"]["med"], 1) if "track_ms" in x else None))
# 4) 새 seed 재비교 (확인용 810060–810149, 90 개, 손목 보정 없음): 지금 설정 · Bloom 형 깔때기 γ20 · 후보 둘 — base 와 짝 비교 (McNemar 정확 검정)
from math import comb
def mcn(a, b):
    n = a + b
    return 1.0 if n == 0 else min(1.0, 2 * sum(comb(n, i) for i in range(min(a, b) + 1)) / 2 ** n)
FB = {}
for f in ("insert_combine_check_sel_v1.json", "insert_combine_check2_sel_v1.json"):
    for b in L(f)["episodes"]:
        if not b.get("comp"):
            FB.setdefault((b["e_mm"], b["variant"]), {}).update({r["seed"]: r for r in b["episodes"]})
fresh = []
for e in (2, 4, 6):
    base = FB[(e, "base")]
    for v in ("base", "bloom20", "t_b25", "t_above20"):
        E = FB[(e, v)]
        a = sum(base[k]["success"] and not E[k]["success"] for k in E); b = sum(E[k]["success"] and not base[k]["success"] for k in E)
        fresh.append(dict(e=e, m=v, s=int(sum(r["success"] for r in E.values())), n=len(E), only_base=a, only_this=b, p=round(mcn(a, b), 3),
                          exit_ep=int(sum((r["funnel"]["exit_funnel"] + r["funnel"]["exit_depth"]) > 0 for r in E.values() if r.get("ok")))))
fresh_seeds = sorted(FB[(2, "base")])
# 5) 원인 가리기 (val 30, 손목 보정 없음): 사영·걸음 제한·오차 상자를 끈 상태의 {목적함수} × {FK 확인} 2 × 2 와 주요 단일 변경
AB = {}
for f in ("insert_ablate_val_v1.json", "insert_ablate2_val_v1.json", "insert_ablate3_val_v1.json", "insert_ablate3b_val_v1.json", "insert_ablate3c_val_v1.json"):
    for b in L(f)["episodes"]:
        AB.setdefault((b["e_mm"], b["variant"]), b["episodes"])
ladder = {v: [int(sum(r["success"] for r in AB[(e, v)])) for e in (2, 4, 6)] + [int(sum((r["funnel"]["exit_funnel"] + r["funnel"]["exit_depth"]) > 0 for r in AB[(6, v)] if r.get("ok")))]
          for v in ("base", "no_slide", "obj_task", "no_verify", "task_noslide", "all3", "all3_nover", "all3_task", "bloom_like", "bloom20")}

data = dict(fresh=fresh, fresh_n=len(fresh_seeds), fresh_seeds=[fresh_seeds[0], fresh_seeds[-1]], ladder=ladder, budget=budget, budget_summary=dict(mae=round(bsum["mae"], 3), g_s=bsum["guaranteed_success"], g_n=bsum["guaranteed_trials"],
                                               v_p95={"none": round(bsum["calib_v_p95_mm"]["None"], 2), "j6": round(bsum["calib_v_p95_mm"]["[5]"], 2), "wrist": round(bsum["calib_v_p95_mm"]["[3, 4, 5]"], 2)}),
            bloom=bloom, rt=rt, bench=bench)
html = open(os.path.join(HERE, "page.html"), encoding="utf-8").read().replace("/*DATA*/", "const DATA = " + json.dumps(data, ensure_ascii=False) + ";")
open(os.path.join(HERE, "index.html"), "w", encoding="utf-8").write(html)
print("ok", len(budget), len(bloom), len(rt), len(bench))
