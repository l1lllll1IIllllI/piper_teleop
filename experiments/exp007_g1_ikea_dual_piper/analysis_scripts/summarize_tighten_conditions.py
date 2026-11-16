"""diag_final_tighten.py 조건별 디렉터리(기준·개입)를 한 표로 요약: 성공·조임, 실패 종류(끝 상태 기준), seat 이후 스트로크 수, 잠금 예압.

실패 종류 (우선순위 순, 모두 기록에서 계산 — 추정 아님):
  success            평가 기준 성공 (tight ∧ 손상 없음 ∧ 기울기 < 10° ∧ 상판 이동 < 10 mm)
  damaged            나사 손상
  tight_but_criteria tight 지만 기울기/상판 이동 기준 초과
  teleop_released    끝 5 초 동안 teleop 경고가 계속 켜져 있고 툴이 안 돎 (piper_teleop 안전 로직이 추종을 해제한 채 끝남)
  grasp_lost         끝 5 초 동안 닫힌 손가락 사이에 다리가 없음 (닫힌 구간 손가락 벌림 중앙값 < 0.2 — 다리를 쥐면 벌림 ≈ 0.56)
  seat_stall         seat 에 닿았지만(스프링 토크 최대 ≥ 0.3) 끝까지 잠기지 않음
  no_seat            seat 에 닿지 못함
사용: summarize_tighten_conditions.py --mode policy --cond 이름=디렉터리 ... --json out.json
"""
import argparse
import glob
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from analyze_final_tighten import episode, load  # noqa: E402


def classify(res, D, F):
    t = D["t"]
    last = t >= t[-1] - 5.0
    fl = F[:, 0] >= t[-1] - 5.0
    gate = np.interp(t, F[:, 0], F[:, 3]) > 0.5
    if res["success"]:
        return "success"
    if res["damaged"]:
        return "damaged"
    if res["tight"]:
        return "tight_but_criteria"
    if F[fl, 4].mean() > 0.95 and np.ptp(D["psi_tool"][last]) < np.radians(0.5):
        return "teleop_released"
    cl = last & gate
    if cl.sum() > 20 and np.median(D["grip_open"][cl]) < 0.2:
        return "grasp_lost"
    if D["tau_seat"].max() >= 0.3:
        return "seat_stall"
    return "seat_stall_low" if (D["seated"] > 0.5).any() else "no_seat"


def condition(d, mode):
    eps = {}
    for p in sorted(glob.glob(os.path.join(d, f"{mode}_*.npz"))):
        sd = int(os.path.basename(p).split("_")[1].split(".")[0])
        J = json.load(open(p[:-4] + ".json", encoding="utf-8"))
        res = J["result"]
        D, F = load(p)
        ev = episode(p)
        st = ev["post_seat_strokes"]
        locks = [e for e in res.get("lock_events", []) if e["kind"] == "lock"]
        tt = J.get("overrides", {}).get("thread", {}).get("tau_tight", 0.4)
        e = dict(cls=classify(res, D, F), success=bool(res["success"]), tight=bool(res["tight"]), tight_static=res.get("tight_static"),
                 t_seat=ev["t_seat"], t_tight=res.get("t_tight"), sec=res["sec"], leg_tilt_deg=res["leg_tilt_deg"], top_moved_mm=res["top_moved_mm"],
                 max_tau_seat_spring=ev["max_tau_seat"], n_nearseat_strokes=len(st),
                 n_lock=len(locks), n_unlock=sum(1 for x in res.get("lock_events", []) if x["kind"] == "unlock"),
                 n_lock_low_preload=sum(1 for x in locks if not (x["preload"] >= 0.9 * tt)),
                 lock_preloads=[round(x["preload"], 4) for x in locks], lock_omegas=[round(x["omega"], 3) for x in locks],
                 final_preload=res.get("final_preload"), squeeze_max=float(D["squeeze"].max()),
                 squeeze_p50_closed_seated=float(np.median(D["squeeze"][(D["seated"] > 0.5) & (D["grip_open"] < 0.8)])) if (D["seated"] > 0.5).any() else None)
        if "tcp_h" in D:
            i = int(np.argmax(D["seated"] > 0.5)) if (D["seated"] > 0.5).any() else None
            e.update(tcp_h_start_mm=float(1000 * D["tcp_h"][0]), tcp_h_seat_mm=None if i is None else float(1000 * D["tcp_h"][i]),
                     tcp_h_max_mm=float(1000 * D["tcp_h"].max()), tcp_h_end_mm=float(1000 * D["tcp_h"][-1]))
        eps[sd] = e
    n = len(eps)
    cls = {}
    for e in eps.values():
        cls[e["cls"]] = cls.get(e["cls"], 0) + 1
    ok = [e for e in eps.values() if e["success"]]
    summ = dict(n=n, success=len(ok), tight=sum(e["tight"] for e in eps.values()),
                tight_static=sum(bool(e["tight_static"]) for e in eps.values()) if all(e["tight_static"] is not None for e in eps.values()) else None,
                success_and_static=sum(bool(e["tight_static"]) for e in ok) if all(e["tight_static"] is not None for e in eps.values()) else None,
                classes=dict(sorted(cls.items())),
                strokes_to_lock_success=sorted(e["n_nearseat_strokes"] for e in ok),
                t_tight_median=float(np.median([e["t_tight"] for e in ok])) if ok else None,
                seat_to_tight_median=float(np.median([e["t_tight"] - e["t_seat"] for e in ok if e["t_seat"] is not None])) if ok else None,
                n_lock_events=sum(e["n_lock"] for e in eps.values()), n_unlock_events=sum(e["n_unlock"] for e in eps.values()),
                n_lock_low_preload=sum(e["n_lock_low_preload"] for e in eps.values()))
    return summ, eps


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", default="policy")
    ap.add_argument("--cond", nargs="+", required=True, help="이름=디렉터리")
    ap.add_argument("--json")
    a = ap.parse_args()
    out = {}
    for c in a.cond:
        name, d = c.split("=", 1)
        summ, eps = condition(d, a.mode)
        out[name] = dict(dir=d, mode=a.mode, summary=summ, episodes=eps)
        print(f"== {name} ({a.mode}) n={summ['n']} 성공={summ['success']} tight={summ['tight']} 정적 예압 기준 tight={summ['tight_static']} "
              f"(성공 중 {summ['success_and_static']})")
        print("   종류:", summ["classes"])
        print("   성공 에피소드의 seat 근처 스트로크 수:", summ["strokes_to_lock_success"])
        print(f"   t_tight 중앙 {summ['t_tight_median']}, seat→tight 중앙 {summ['seat_to_tight_median']}, 잠금 {summ['n_lock_events']} (예압 부족 {summ['n_lock_low_preload']}), 해제 {summ['n_unlock_events']}")
        for sd, e in eps.items():
            h = f" 높이 seat/최대/끝 {e['tcp_h_seat_mm'] or float('nan'):.0f}/{e['tcp_h_max_mm']:.0f}/{e['tcp_h_end_mm']:.0f}mm" if "tcp_h_max_mm" in e else ""
            print(f"   {sd} {e['cls']:18s} strokes={e['n_nearseat_strokes']:2d} maxτspring={e['max_tau_seat_spring']:.3f} 잠금 예압={e['lock_preloads']} ω={e['lock_omegas']} "
                  f"squeeze(seat,닫힘 중앙)={e['squeeze_p50_closed_seated'] if e['squeeze_p50_closed_seated'] is None else round(e['squeeze_p50_closed_seated'], 1)}{h}")
    if a.json:
        with open(a.json, "w", encoding="utf-8") as f:
            json.dump(out, f, ensure_ascii=False, indent=1, default=float)
