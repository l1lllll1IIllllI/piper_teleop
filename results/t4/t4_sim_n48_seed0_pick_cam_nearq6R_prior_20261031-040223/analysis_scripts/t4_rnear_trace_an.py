"""t4_rnear_trace.py 결과 분석. python t4_rnear_trace_an.py json [detail]"""
import sys, json
import numpy as np
rs = json.load(open(sys.argv[1]))
detail = len(sys.argv) > 2
for r in rs:
    tr = r["traces"][0] if r["traces"] else None
    print(f"\n=== seed {r['seed']} n_locked {r['n_locked']} R near {r['r_near']['locked']} (eng {r['r_near']['engaged']}, seated {r['r_near']['seated']}) other_leg {r['other_leg']}")
    if tr is None:
        print("  (추적 없음)"); continue
    ev = tr["ev"]
    print(f"  구멍 추정 오차 (est−true) mm {tr['hole_err_mm']}  ev: phase {ev.get('phase')} inserted {ev.get('expert_inserted')} ss {ev.get('search_steps')} probes {ev.get('probes')} "
          f"rg {ev.get('regrasps')} tight {ev.get('tight_detected')} t_tight {ev.get('t_tight')} tip_bias {ev.get('tip_bias_mm')}  final {tr['final']}  q6_hi {tr['q6_hi']:.2f}")
    ins = [s for s in tr["samples"] if s["kind"] in ("align", "descend", "press")]
    presses = [s for s in ins if s["kind"] == "press"]
    if presses:
        d = [np.linalg.norm(s["tip_m_hole"]) for s in presses]
        print(f"  넣기: 누르기 {len(presses)} 회, 첫 누르기 끝−구멍 {presses[0]['tip_m_hole']} (|{d[0]:.1f}|), 최소 |끝−구멍| {min(d):.1f} mm (회 {int(np.argmin(d))}), "
              f"마지막 {presses[-1]['tip_m_hole']}, 끝 dz 첫 {presses[0]['tip_dz']} / 마지막 {presses[-1]['tip_dz']}, t 끝 {presses[-1]['t']:.1f}")
        if detail:
            for s in ins:
                print(f"    {s['kind']:7s} t {s['t']:6.2f} cmd−est {s['cmd_m_est']} hand−cmd {s['hand_m_cmd']} tip−hole {s['tip_m_hole']} dz {s['tip_dz']} tilt {s['tcp_tilt_off']} corr {s['corr']} q6 {s['q6']} eng {int(s['engaged'])}")
    tw = [s for s in tr["samples"] if s["kind"] == "twist"]
    if tw:
        t0 = tw[0]["t"]
        regr = [s["t"] for i, s in enumerate(tw) if s["label"] == 2 and (i == 0 or tw[i - 1]["label"] != 2)]
        lock_on = [s for i, s in enumerate(tw) if s["locked"] and (i == 0 or not tw[i - 1]["locked"])]
        lock_off = [(tw[i - 1], s) for i, s in enumerate(tw) if not s["locked"] and i > 0 and tw[i - 1]["locked"]]
        seat_on = [s["t"] for i, s in enumerate(tw) if s["seated"] and (i == 0 or not tw[i - 1]["seated"])]
        print(f"  조이기 시작 t {t0:.1f}, 끝 t {tw[-1]['t']:.1f}; 재파지 t {np.round(regr, 1).tolist()}; seated t {np.round(seat_on, 1).tolist()}; "
              f"phi {tw[0]['phi']:.2f} → {tw[-1]['phi']:.2f} ({(tw[-1]['phi'] - tw[0]['phi']) / (2 * np.pi):.2f} 바퀴); 깊이 {tw[0]['depth']} → {tw[-1]['depth']} mm")
        for s in lock_on:
            print(f"    잠김 ON  t {s['t']} q6 {s['q6']} (cmd {s['q6_cmd']}, hi {tr['q6_hi']:.2f}) label {s['label']} grip {s['grip']} tau_wrist {s['tau_wrist']}")
        for a, b in lock_off:
            print(f"    잠김 OFF t {b['t']} (직전 tau weld {a['tau']}, q6 {a['q6']}→{b['q6']}, label {a['label']}→{b['label']}, grip {a['grip']}→{b['grip']}, hand_z {a['hand_z']}→{b['hand_z']})")
        if detail:
            for s in tw:
                print(f"    L{s['label']} t {s['t']:6.2f} q6 {s['q6']:6.3f}/{s['q6_cmd']:6.3f} phi {s['phi']:7.3f} d {s['depth']:6.2f} eng {int(s['engaged'])} seat {int(s['seated'])} lock {int(s['locked'])} "
                      f"tau {s['tau']:7.3f} tw {s['tau_wrist']:6.3f} grip {s['grip']} z {s['hand_z']}")
