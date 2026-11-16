"""exp006 A: 단일 Piper · 같은 높이 작업면에서 '어디에, 어떤 기울기로 구멍을 두면 동축 파지로 넣고 돌릴 수 있는가' 탐색.

  python reach_sweep.py --out results/single_arm_reach/<이름> [--cam d405_assumed|none] [--limits conservative|mjcf|sdk] [--procs 22]
                        [--L_out 0.40,0.46] [--quick]

탐색 축 (모두 가정 범위 — 실측 배치가 아님):
  - 다리 길이 L_out (완전 체결 때 구멍 입구 면 → 자유단): 0.40 (UTTER 급: 높이 0.429 ✅ − 상판 두께 0.018–0.030 ⚠️),
    0.46 (FLISAT·MAMMUT 급: 높이 0.48 ✅ − 상판 두께 0.015–0.035 ⚠️)
  - 결합축 기울기 e (수평에서 아래로): 90° = 상판 뒤집어 바닥에 (d = −z), 0° = 상판 세워 구멍이 베이스 반대쪽을 향함 (d = 수평 바깥),
    그 사이 = 기울인 지그. d 의 수평 성분은 베이스에서 구멍으로 가는 방향.
  - e < 90°: 구멍 방위각 0/30/60°, 베이스 축에서 수평 거리 0.30–1.00 m, 높이 0.05–0.30 m
  - e = 90°: 구멍 (x 0.05–0.60, y 0–0.40), 높이 = 상판 두께
판정 (casil/single_arm/reach.py): pre·mouth·seated 세 자세 IK(2 mm, 3°) + 정적 충돌 없음 + 다리·고정물이 작업면 위 → feasible,
  feasible 이면 입구·체결 자세에서 한 번 쥐고 연속 회전 가능한 최소 각 → 1 바퀴당 재파지 수.
"""
import argparse, json, os, sys, time, platform
from multiprocessing import Pool
import numpy as np
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path.insert(0, ROOT)


def stool_points(L_outs, splays, quick=False):
    """의자를 뒤집어 작업면에 놓은 경우 (2026-11-03, FLISAT·MAMMUT 의자). 다리는 상판에 수직이 아니라 splay 만큼 바깥으로 기움 ⚠️ 각도 미측정.
    다리 윗끝이 기우는 방향 lean: toward (베이스 쪽) / away (베이스 반대) / side (옆). 삽입 방향 d = −z·cos s − w·sin s."""
    pts = []
    for L in L_outs:
        for s in splays:
            leans = ("toward", "away", "side") if s > 0 else ("none",)
            for lean in leans:
                for x in np.round(np.arange(0.05, 0.601, 0.10 if quick else 0.05), 3):
                    for y in np.round(np.arange(0.0, 0.401, 0.10 if quick else 0.05), 3):
                        r = np.array([x, y]); rh = r / np.linalg.norm(r)
                        w = {"toward": -rh, "away": rh, "side": np.array([-rh[1], rh[0]]), "none": np.zeros(2)}[lean]
                        sr = np.radians(s)
                        d = [float(-w[0] * np.sin(sr)), float(-w[1] * np.sin(sr)), float(-np.cos(sr))]
                        pts.append(dict(L_out=L, el=int(90 - s), lean=lean, az=float(np.degrees(np.arctan2(y, x))), r=float(np.hypot(x, y)),
                                        mode="top_flipped", hole=[float(x), float(y), None], d=d))
    return pts


def points(L_outs, quick=False):
    pts = []
    for L in L_outs:
        for el in (0, 15, 30, 45, 60, 75):
            for az in ((0,) if quick else (0, 30, 60)):
                for r in np.round(np.arange(0.30, 1.001, 0.10 if quick else 0.05), 3):
                    for z in ((0.10, 0.20) if quick else (0.05, 0.10, 0.15, 0.20, 0.30)):
                        a, e = np.radians(az), np.radians(el)
                        hole = [r * np.cos(a), r * np.sin(a), z]
                        d = [np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), -np.sin(e)]
                        pts.append(dict(L_out=L, el=el, az=az, r=float(r), mode="top_on_edge", hole=hole, d=d))
        for x in np.round(np.arange(0.05, 0.601, 0.10 if quick else 0.05), 3):
            for y in np.round(np.arange(0.0, 0.401, 0.10 if quick else 0.05), 3):
                pts.append(dict(L_out=L, el=90, az=float(np.degrees(np.arctan2(y, x))), r=float(np.hypot(x, y)), mode="top_flipped",
                                hole=[float(x), float(y), 0.025], d=[0, 0, -1]))
    return pts


def work(arg):
    pt, cam, limits, fxkw = arg
    import warnings; warnings.filterwarnings("ignore")
    from casil.single_arm.reach import evaluate_hole, Fixture, LegGeom, ReachCfg, fixture_bottom_z
    fx = Fixture(mode=pt["mode"], **fxkw)
    if pt["hole"][2] is None:                      # 뒤집은 상판: 구멍 입구 = 상판 두께 높이
        pt = dict(pt, hole=[pt["hole"][0], pt["hole"][1], fx.top_t])
    leg = LegGeom(L_out=pt["L_out"])
    if pt["mode"] != "top_flipped" and fixture_bottom_z(fx, pt["hole"], pt["d"]) < 0:
        return dict(pt=pt, skipped="fixture_below_surface", feasible=False)
    t = time.time()
    r = evaluate_hole(fx, leg, pt["hole"], pt["d"], ReachCfg(cam=cam, limits=limits))
    r.pop("cfg"); r.pop("fixture"); r.pop("leg")
    feas = all(r[k]["reach_free"] for k in ("pre", "mouth", "seated")) and r["leg_surface_clearance_m"] >= 0 and r["fixture_bottom_z_m"] >= 0
    return dict(pt=pt, res=r, feasible=bool(feas), secs=round(time.time() - t, 2))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--cam", default="d405_assumed")
    ap.add_argument("--limits", default="conservative")
    ap.add_argument("--L_out", default="0.40,0.46")
    ap.add_argument("--procs", type=int, default=22)
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--shape", choices=["general", "stool"], default="general")
    ap.add_argument("--splay", default="0,10,20", help="stool: 다리 기울기 (°, 가정 범위)")
    ap.add_argument("--fixture", default="", help="Fixture 치수, 예 top_x=0.26,top_y=0.26,top_t=0.025,inset=0.04 (JSON 도 가능)")
    a = ap.parse_args()
    out = a.out if os.path.isabs(a.out) else os.path.join(ROOT, a.out)
    assert not os.path.exists(out), out
    # "top_x=0.26,top_y=0.26,…" (PowerShell 이 JSON 따옴표를 벗기므로 기본 형식) 또는 JSON
    fxkw = json.loads(a.fixture) if a.fixture.strip().startswith("{") else {k: float(v) for k, v in (p.split("=") for p in a.fixture.split(",") if p)}
    os.makedirs(out)
    Ls = [float(x) for x in a.L_out.split(",")]
    pts = stool_points(Ls, [float(s) for s in a.splay.split(",")], a.quick) if a.shape == "stool" else points(Ls, a.quick)
    json.dump(dict(args=vars(a), n_points=len(pts), started=time.strftime("%Y-%m-%d %H:%M:%S"), python=platform.python_version(),
                   note="가정 범위 탐색 — 실측 배치 아님. casil/single_arm/reach.py 의 판정 기준 참조"),
              open(os.path.join(out, "config.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    t0 = time.time(); n = 0
    with Pool(a.procs) as pool, open(os.path.join(out, "points.jsonl"), "w", encoding="utf-8") as f:
        for r in pool.imap_unordered(work, [(p, a.cam, a.limits, fxkw) for p in pts], chunksize=1):
            f.write(json.dumps(r, ensure_ascii=False) + "\n"); n += 1
            if n % 100 == 0:
                print(f"{n}/{len(pts)} {time.time() - t0:.0f}s", flush=True)
    rows = [json.loads(l) for l in open(os.path.join(out, "points.jsonl"), encoding="utf-8")]
    summ = {}
    combos = sorted({(r["pt"]["L_out"], r["pt"]["el"], r["pt"].get("lean", "")) for r in rows})
    for L, el, lean in combos:
        if True:
            sel = [r for r in rows if r["pt"]["L_out"] == L and r["pt"]["el"] == el and r["pt"].get("lean", "") == lean]
            fe = [r for r in sel if r["feasible"]]
            arcs = [r["res"]["twist_arc_min_deg"] for r in fe]
            best = max(fe, key=lambda r: r["res"]["twist_arc_min_deg"], default=None)
            summ[f"L{L:.2f}_el{el}" + (f"_{lean}" if lean else "")] = dict(n=len(sel), feasible=len(fe), arc_max=max(arcs, default=0), arc_median=float(np.median(arcs)) if arcs else 0,
                                            best_point=None if best is None else dict(hole=best["pt"]["hole"], d=np.round(best["pt"]["d"], 3).tolist(),
                                                                                     arc=best["res"]["twist_arc_min_deg"],
                                                                                     regrasps_per_turn=best["res"]["regrasps_per_turn"]),
                                            cam_hole_center_visible=sum(1 for r in fe if (r["res"].get("camera_pre") or {}).get("hole_center", {}) and r["res"]["camera_pre"]["hole_center"]["visible"]),
                                            cam_near_rim_visible=sum(1 for r in fe if (r["res"].get("camera_pre") or {}).get("near_rim", {}) and r["res"]["camera_pre"]["near_rim"]["visible"]))
    json.dump(dict(summary=summ, secs=round(time.time() - t0)), open(os.path.join(out, "summary.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print(json.dumps(summ, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
