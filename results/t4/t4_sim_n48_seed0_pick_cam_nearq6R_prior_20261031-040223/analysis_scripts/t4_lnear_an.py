"""t4_lnear_trace 결과 분석: L h0 누르기마다 실제구멍−추정구멍(상판 이동), 끝−구멍; R h1 단계 시각; L 넣기 동안 상판 이동 최대.
  python t4_lnear_an.py json [detail]"""
import sys, json
import numpy as np
rs = json.load(open(sys.argv[1]))
detail = len(sys.argv) > 2
for r in rs:
    L0 = [q for q in r["per_leg"] if q["hole"] == 0][0]; R1 = [q for q in r["per_leg"] if q["hole"] == 1][0]
    ph = r["phases"]
    def ev(arm, hole, kind):
        v = [p["t"] for p in ph if p["arm"] == arm and p["hole"] == hole and p["kind"] == kind]
        return v[0] if v else None
    end = [p for p in ph if p["arm"] == "L" and p["hole"] == 0 and p["kind"] == "end"]
    evL = end[0]["ev"] if end else {}
    herr = end[0]["hole_err_mm"] if end else None
    lo = [x for x in r["log"]["L"] if x["hole"] == 0][0]
    top = np.array(r["top"]) if r["top"] else np.zeros((0, 5))
    def top_in(t0, t1):
        m = (top[:, 0] >= t0) & (top[:, 0] <= t1)
        if not m.any():
            return None
        s = top[m]
        return dict(shift_max=round(float(np.max(np.hypot(s[:, 1], s[:, 2]))), 2), yaw_max=round(float(np.max(np.abs(s[:, 3]))), 3),
                    shift_range=np.round([s[:, 1].min(), s[:, 1].max(), s[:, 2].min(), s[:, 2].max()], 2).tolist())
    tL0, tL1 = lo["t_start"], lo["t_end"]
    tw_R = ev("R", 1, "label1"); rel_R = ev("R", 1, "label3"); end_R = ev("R", 1, "end")
    tw_L = ev("L", 0, "label1")
    print(f"\n=== seed {r['seed']} [{r['var']}] n_locked {r['n_locked']}  L0 locked {L0['locked']} ({lo['phase']}, ss {lo['search_steps']})  R1 locked {R1['locked']} "
          f"| L h0 추정오차 {herr} | L 넣기 {tL0:.1f}–{(tw_L if tw_L else tL1):.1f}  R h1 조이기 {tw_R}–{rel_R} 끝 {end_R}  최종 상판 {r['top_shift_mm']:.2f} mm {r['top_rot_deg']:.3f}°")
    print(f"  상판 이동(L 넣기 동안) {top_in(tL0, tw_L if tw_L else tL1)}   (R 조이기 동안) {top_in(tw_R, rel_R) if tw_R and rel_R else None}")
    pr = r["presses"]
    if pr:
        drift = np.array([p["hole_now_m_est"] for p in pr]); tip = np.array([p["tip_m_hole"] for p in pr])
        print(f"  L 누르기 {len(pr)}: 실제구멍−추정구멍 첫 {drift[0].tolist()} → 마지막 {drift[-1].tolist()} (최대 |.| {np.max(np.hypot(*drift.T)):.2f} mm); "
              f"끝−구멍 첫 {tip[0].tolist()} 최소 |.| {np.min(np.hypot(*tip.T)):.2f} @ {int(np.argmin(np.hypot(*tip.T)))}  tip_bias {evL.get('tip_bias_mm')} probes {evL.get('probes')}")
        if detail:
            for p in pr:
                print(f"    t {p['t']:6.2f} cmd−est {p['cmd_m_est']} 구멍이동 {p['hole_now_m_est']} 끝−구멍 {p['tip_m_hole']} 끝−추정 {p['tip_m_est']} dz {p['tip_dz']} tilt {p['tilt_off']} corr {p['corr']}")
