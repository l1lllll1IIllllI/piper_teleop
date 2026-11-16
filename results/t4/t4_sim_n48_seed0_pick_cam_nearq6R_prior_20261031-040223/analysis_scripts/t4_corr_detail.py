"""조이기·놓기 동안 corr, 손−다리 xy: python t4_corr_detail.py json seed"""
import sys, json
import numpy as np
rs = json.load(open(sys.argv[1])); seed = int(sys.argv[2])
r = [r for r in rs if r["seed"] == seed][0]
tw = [s for s in r["traces"][0]["samples"] if s["kind"] == "twist"]
t_next = tw[0]["t"]
for i, s in enumerate(tw):
    if s["t"] < t_next and not (i > 0 and s["label"] != tw[i - 1]["label"]) and not (s["label"] >= 3 and s["t"] >= t_next - 0.9):
        continue
    t_next = s["t"] + (1.0 if s["label"] < 3 else 0.1)
    hm = (np.array(s["hand_xy"]) - np.array(s["leg_xy"])) * 1e3
    print(f"L{s['label']} t {s['t']:6.2f} q6 {s['q6']:6.3f} lock {int(s['locked'])} grip {s['grip']:.4f} z {s['hand_z']:.4f} corr {s['corr']} 손−다리 {np.round(hm, 1).tolist()} tau_w {s['tau_wrist']:.3f}")
print("final", r["traces"][0]["final"], "r_near", r["r_near"]["locked"], "other", r["other_leg"])
