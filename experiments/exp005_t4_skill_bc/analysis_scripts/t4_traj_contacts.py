"""t4_traj_record.py 기록의 '다른 다리' 접촉을 사건으로 묶어 요약 (진단, 특권).
사건 = 같은 (팔, 다리) 접촉 행이 0.1 s 이내 간격으로 이어진 묶음. 사건마다 단계(1 집기·운반 / 2 기술 구간 / 0 다리 없음), 그 팔이 다루던 다리,
팔 링크, 지속 시간, 최대 법선력, 접촉 직전 0.2 s 의 TCP 속도(최대), 닿은 다리가 그 시각에 이미 잠겼는지.
  python t4_traj_contacts.py 라벨=폴더 [라벨=폴더 ...]
"""
import json, os, sys, glob
import numpy as np

PH = {0: "다리없음", 1: "집기·운반", 2: "기술구간"}


def events(z, j):
    t = z["t"]; cons = j["contacts"]
    tl = {p["leg"]: p["t_locked"] for p in j["result"]["per_leg"]}
    out, cur = [], {}
    for c in cons:
        key = (c[1], c[3])
        e = cur.get(key)
        if e is not None and c[0] - e["t1"] <= 0.1:
            e["t1"] = c[0]; e["fmax"] = max(e["fmax"], c[4]); e["links"].add(c[2]); e["n"] += 1
        else:
            if e is not None:
                out.append(e)
            cur[key] = dict(arm=c[1], leg=c[3], t0=c[0], t1=c[0], fmax=c[4], links={c[2]}, phase=c[5], n=1)
    out += list(cur.values())
    for e in out:
        a = e["arm"]; i0 = np.searchsorted(t, e["t0"])
        w = (t >= e["t0"] - 0.2) & (t <= e["t0"])
        p = z[f"tcp_{a}"][w]; tt = t[w]
        v = np.linalg.norm(np.diff(p, axis=0), axis=1) / np.maximum(np.diff(tt), 1e-6) if len(p) > 1 else np.array([np.nan])
        e["v_pre"] = float(np.nanmax(v)) if len(v) else float("nan")
        e["cur"] = int(z[f"cur_{a}"][min(i0, len(t) - 1)])
        t_lock = tl.get(e["leg"])
        e["touched_locked"] = t_lock is not None and t_lock <= e["t0"]
        e["dur"] = e["t1"] - e["t0"]
    return sorted(out, key=lambda e: e["t0"])


def main():
    for item in sys.argv[1:]:
        lab, folder = item.split("=", 1)
        allv = []
        for f in sorted(glob.glob(os.path.join(folder, "seed*.json"))):
            seed = int(os.path.basename(f)[4:-5])
            j = json.load(open(f, encoding="utf-8")); z = dict(np.load(f[:-5] + ".npz"))
            r = j["result"]
            ev = events(z, j)
            print(f"[{lab}] seed {seed}: 성공 {r['success']} 잠김 {r['n_locked']} | 원 지표 다른다리 {r['arm_other_leg_steps']} 스텝 최대 {r['arm_other_leg_maxN']:.1f} N | 사건 {len(ev)}")
            for e in ev:
                allv.append(e)
                print(f"    t {e['t0']:6.2f}–{e['t1']:6.2f} ({e['dur']:.2f} s, {e['n']} 행) {e['arm']} 팔 [{PH[e['phase']]}, 쥔 다리 {e['cur']}] → 다리 {e['leg']}"
                      f"{' (잠김)' if e['touched_locked'] else ''}  링크 {sorted(e['links'])}  최대 {e['fmax']:.1f} N  직전 TCP 속도 최대 {e['v_pre']:.3f} m/s")
        if allv:
            from collections import Counter
            print(f"  [{lab}] 합계 사건 {len(allv)}: 단계 {dict(Counter(PH[e['phase']] for e in allv))}, 잠긴 다리 {sum(e['touched_locked'] for e in allv)}, "
                  f"힘 중앙 {np.median([e['fmax'] for e in allv]):.1f} N, 직전 속도 중앙 {np.nanmedian([e['v_pre'] for e in allv]):.3f} m/s")


if __name__ == "__main__":
    main()
