"""조이기 샘플을 0.5 s 간격으로: python t4_twist_detail.py json seed [step_s]"""
import sys, json
rs = json.load(open(sys.argv[1]))
seed = int(sys.argv[2]); step = float(sys.argv[3]) if len(sys.argv) > 3 else 0.5
r = [r for r in rs if r["seed"] == seed][0]
tr = r["traces"][0]
tw = [s for s in tr["samples"] if s["kind"] == "twist"]
t_next = tw[0]["t"]
for i, s in enumerate(tw):
    show = s["t"] >= t_next or (i > 0 and s["label"] != tw[i - 1]["label"])
    if not show:
        continue
    t_next = s["t"] + step
    print(f"L{s['label']} t {s['t']:6.2f} q6 {s['q6']:6.3f}/{s['q6_cmd']:6.3f} phi {s['phi']:7.3f} d {s['depth']:6.2f} eng {int(s['engaged'])} seat {int(s['seated'])} "
          f"lock {int(s['locked'])} tau {s['tau']:7.3f} tw {s['tau_wrist']:6.3f} grip {s['grip']:.4f} z {s['hand_z']:.4f}")
