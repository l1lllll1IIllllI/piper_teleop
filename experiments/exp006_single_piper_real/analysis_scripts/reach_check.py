"""exp006 A: 실측(또는 후보) 배치 하나를 검사. 하드웨어와 통신하지 않는다 (운동학·정적 충돌만).

  python reach_check.py <layout.json> [--out result.json]

layout.json 예 (spec/layout_template.json):
  {"product": "UTTER", "fixture": {"mode": "top_on_edge", "top_x": 0.419, "top_y": 0.581, "top_t": 0.025, "inset": 0.045},
   "leg": {"L_out": 0.404, "leg_r": 0.02, "seat_depth": 0.018, "grip_depth": 0.02, "pre_gap": 0.015},
   "holes": [{"name": "h0", "hole": [0.9, 0.0, 0.15], "d": [1, 0, 0]}],
   "cam": "d405_assumed", "limits": "conservative",
   "measured": {"hole": false, "leg": false, "fixture": false}}
measured 의 각 항목이 false 면 출력에 '가정값으로 계산' 을 표시한다.
"""
import argparse, json, os, sys
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path.insert(0, ROOT)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("layout")
    ap.add_argument("--out")
    a = ap.parse_args()
    import warnings; warnings.filterwarnings("ignore")
    from casil.single_arm.reach import evaluate_hole, Fixture, LegGeom, ReachCfg
    L = json.load(open(a.layout, encoding="utf-8"))
    fx, leg = Fixture(**L["fixture"]), LegGeom(**L["leg"])
    cfg = ReachCfg(cam=L.get("cam", "none"), limits=L.get("limits", "conservative"))
    meas = L.get("measured", {})
    unmeasured = [k for k in ("hole", "leg", "fixture") if not meas.get(k, False)]
    out = dict(layout=L, assumed_not_measured=unmeasured, holes=[])
    for h in L["holes"]:
        r = evaluate_hole(fx, leg, h["hole"], h["d"], cfg)
        feas = all(r[k]["reach_free"] for k in ("pre", "mouth", "seated")) and r["leg_surface_clearance_m"] >= 0 and r["fixture_bottom_z_m"] >= 0
        r.update(name=h.get("name"), feasible=bool(feas))
        out["holes"].append(r)
        cam = r.get("camera_pre") or {}
        print(f"{h.get('name')}: 가능={feas}  pre/mouth/seated={[r[k]['reach_free'] for k in ('pre', 'mouth', 'seated')]}  "
              f"한 번에 회전 {r['twist_arc_min_deg']}°  1바퀴당 재파지 {r['regrasps_per_turn']}  "
              f"카메라(구멍 중심/가까운 가장자리) {[(cam.get(x) or {}).get('visible') for x in ('hole_center', 'near_rim')]}")
    if unmeasured:
        print("⚠️ 가정값으로 계산한 항목:", ", ".join(unmeasured))
    if a.out:
        assert not os.path.exists(a.out), a.out
        json.dump(out, open(a.out, "w", encoding="utf-8"), ensure_ascii=False, indent=1)


if __name__ == "__main__":
    main()
