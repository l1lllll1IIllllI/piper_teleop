"""넣기 성공 직전(마지막 누르기) 손−추정구멍, 끝−실제구멍, 손 기울기: 조이기 미끄러짐(seed 2 등) vs 정상 비교. python t4_offaxis.py json..."""
import sys, json
import numpy as np
for f in sys.argv[1:]:
    for r in json.load(open(f)):
        tr = r["traces"][0] if r["traces"] else None
        if tr is None:
            continue
        pr = [s for s in tr["samples"] if s["kind"] == "press"]
        tw = [s for s in tr["samples"] if s["kind"] == "twist"]
        if not pr:
            continue
        last = pr[-1]
        hand_m_est = np.add(last["cmd_m_est"], last["hand_m_cmd"])
        turns = (tw[-1]["phi"] - tw[0]["phi"]) / (2 * np.pi) if tw else None
        print(f"seed {r['seed']:6d} R near locked {str(r['r_near']['locked']):5s} 누르기 {len(pr):2d} 마지막: 손−추정구멍 {np.round(hand_m_est, 1).tolist()} "
              f"끝−구멍 {last['tip_m_hole']} 손기울기×off {last['tcp_tilt_off']} corr {last['corr']} dz {last['tip_dz']}  조이기 바퀴 {None if turns is None else round(turns, 2)}")
