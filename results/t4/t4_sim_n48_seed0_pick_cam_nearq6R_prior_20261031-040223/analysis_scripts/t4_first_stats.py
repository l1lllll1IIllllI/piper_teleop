"""R 가까운 첫 누르기 끝−구멍 통계 (새 추적 2 파일 + 이전 q6R 추적 zero 변형). python t4_first_stats.py"""
import os, json
import numpy as np
sp = os.path.dirname(__file__)
rows = []
for f in ("t4_rnear_trace_4_8_14_2_etc7.json", "t4_rnear_trace_3_16_19_26_etc8.json"):
    for r in json.load(open(os.path.join(sp, f))):
        pr = [s for s in r["traces"][0]["samples"] if s["kind"] == "press"]
        rows.append((r["seed"], "new", pr[0]["tip_m_hole"], len(pr), r["r_near"]["locked"]))
for r in json.load(open(os.path.join(sp, "t4_near_trace_zero_b_x_0_12_q6R.json"))):
    if r["var"] != "zero":
        continue
    for tr in r["traces"]:
        if tr["arm"] == "R":
            pr = [s for s in tr["samples"] if s["kind"] == "press"]
            rows.append((r["seed"], "q6R_zero", pr[0]["tip_m_hole"], len(pr), tr["ev"].get("expert_inserted")))
a = np.array([x[2] for x in rows])
print("n", len(rows), "첫 누르기 끝−구멍 평균", np.round(a.mean(0), 2), "sd", np.round(a.std(0), 2))
near0 = [x for x in rows if np.linalg.norm(x[2]) < 1.5]
far = [x for x in rows if np.linalg.norm(x[2]) >= 1.5]
print("|첫|<1.5 mm:", len(near0), [(x[0], x[2]) for x in near0])
b = np.array([x[2] for x in far])
print("|첫|>=1.5 mm:", len(far), "평균", np.round(b.mean(0), 2), "sd", np.round(b.std(0), 2), "범위 x", np.round([b[:, 0].min(), b[:, 0].max()], 1), "y", np.round([b[:, 1].min(), b[:, 1].max()], 1))
