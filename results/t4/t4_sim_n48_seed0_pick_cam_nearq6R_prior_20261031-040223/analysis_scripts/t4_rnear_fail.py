"""R 가까운 구멍(hole 1) 실패 vs 성공 비교 (nearq6R 실행들). python t4_rnear_fail.py folder [folder...]"""
import sys, json, os
import numpy as np
rows = []
for d in sys.argv[1:]:
    for r in map(json.loads, open(os.path.join(d, "episodes.jsonl"), encoding="utf-8")):
        p = [q for q in r["per_leg"] if q["hole"] == 1][0]
        x = [q for q in r["log"]["R"] if q["hole"] == 1][0]
        l0 = [q for q in r["log"]["L"] if q["hole"] == 0][0]
        pe = r["percep"]
        g = x.get
        rows.append(dict(seed=r["seed"], locked=p["locked"], engaged=p["engaged"], phase=g("phase"), ins=g("expert_inserted"),
                         tight=g("tight_detected"), rg=g("regrasps") or 0, ss=g("search_steps") or 0, dur=x["t_end"] - x["t_start"],
                         herr=pe["hole_err_mm"][1], lerr=g("pick_leg_est_err_mm") or -1, tipoff=g("pick_tip_offset_hand_mm"),
                         hang=(x["pick_hang_m"] - x["pick_hang_expected_m"]) * 1000 if g("pick_hang_m") else None,
                         gap=g("pick_finger_gap_closed") or -1, carry=g("carry_ik_pe_mm") or -1, t_start=x["t_start"],
                         L0=(l0["t_start"], l0["t_end"], l0["phase"]), top=r["top_shift_mm"], other=r["arm_other_leg_steps"],
                         otherN=r["arm_other_leg_maxN"], legxy=x["pick_leg_true_xy"]))
fail = [q for q in rows if not q["locked"]]
ok = [q for q in rows if q["locked"]]
print(f"R near: locked {len(ok)} / failed {len(fail)}")
for q in sorted(fail, key=lambda q: (q["phase"], q["seed"])):
    print(f"  seed {q['seed']:6d} {q['phase']:14s} eng={int(q['engaged'])} ins={int(bool(q['ins']))} tight={int(bool(q['tight']))} rg={q['rg']} ss={q['ss']:3d} "
          f"dur={q['dur']:5.1f} herr={q['herr']:.2f} lerr={q['lerr']:.2f} tipoff={q['tipoff']} hang={q['hang'] if q['hang'] is None else round(q['hang'],2)} "
          f"gap={q['gap']:.4f} carry={q['carry']:.2f} top={q['top']:.1f} other={q['other']} ({q['otherN']:.1f}N) legxy={q['legxy']} L0={q['L0']} t0={q['t_start']:.0f}")
def stat(name, f):
    a = [f(q) for q in ok if f(q) is not None]; b = [f(q) for q in fail if f(q) is not None and q["phase"] == "insert_failed"]
    if a and b:
        print(f"{name:10s} 성공 평균 {np.mean(a):6.2f} (sd {np.std(a):5.2f})  넣기실패 평균 {np.mean(b):6.2f} (sd {np.std(b):5.2f})")
stat("herr", lambda q: q["herr"]); stat("lerr", lambda q: q["lerr"]); stat("tipoff_x", lambda q: q["tipoff"][0] if q["tipoff"] else None)
stat("tipoff_y", lambda q: q["tipoff"][1] if q["tipoff"] else None); stat("hang", lambda q: q["hang"]); stat("gap", lambda q: q["gap"] * 1000)
stat("carry", lambda q: q["carry"]); stat("ss", lambda q: q["ss"]); stat("rg", lambda q: q["rg"]); stat("top", lambda q: q["top"])
stat("other", lambda q: q["other"]); stat("leg_x", lambda q: q["legxy"][0]); stat("leg_y", lambda q: q["legxy"][1])
stat("t_start", lambda q: q["t_start"])
print("성공 중 search_steps 분포:", sorted(q["ss"] for q in ok))
print("성공 중 regrasps 분포:", sorted(q["rg"] for q in ok))
