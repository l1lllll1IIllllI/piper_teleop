"""exp006 C: 운동학 전문가 기준선 에피소드 생성 (사람 영상 없이, 같은 robot_plan 검사·기록).

  python expert_baseline.py --out <에피소드 폴더> --n 20 [--layout spec/layout_template.json --hole 0] [--turns 3]

출력: ep_kinexp_s<seed>.npz (casil/single_arm/demo_dataset.save_episode), manifest.json.
분할 그룹 = 시드 5 개 묶음 (expert_b<seed//5>) — build_demo_dataset.py 가 그룹 단위로 나눔.
⚠️ 물리·접촉 시뮬이 아니다 (planned_kinematic). 배치·치수는 가정값.
"""
import argparse, json, os, sys, time
from multiprocessing import Pool
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path.insert(0, ROOT)


def layout_from_json(path, hole_idx):
    from casil.single_arm.robot_plan import Layout
    from casil.single_arm.reach import Fixture, LegGeom
    L = json.load(open(path, encoding="utf-8"))
    h = L["holes"][hole_idx]
    return Layout(hole=tuple(h["hole"]), d=tuple(h["d"]), fixture=Fixture(**L["fixture"]), leg=LegGeom(**L["leg"]),
                  name=f"{os.path.basename(path)}:{h.get('name', hole_idx)}", measured=all(L.get("measured", {}).values()) if L.get("measured") else False)


def work(arg):
    seed, layout_path, hole, turns, out = arg
    import warnings; warnings.filterwarnings("ignore")
    from casil.single_arm.kin_expert import expert_leg_traj, ExpertCfg
    from casil.single_arm.robot_plan import Planner, RobotCfg
    from casil.single_arm.demo_dataset import save_episode
    lay = layout_from_json(layout_path, hole)
    lt = expert_leg_traj(seed, ExpertCfg(turns=turns, seat_depth=lay.leg.seat_depth))
    t = time.time()
    plan = Planner(lay, RobotCfg()).plan(lt)
    ep = f"kinexp_s{seed}"
    save_episode(os.path.join(out, f"ep_{ep}.npz"), ep, plan,
                 dict(source_type="kinematic_expert", source_id=f"seed{seed}", split_group=f"expert_b{seed // 5}", layout=lay.name,
                      layout_measured=lay.measured, license="자체 생성", obs_source="planned_kinematic", turns_assumed=turns))
    return dict(ep=ep, usable=plan.get("usable"), excluded=plan.get("excluded_reasons"), secs=round(time.time() - t, 1),
                regrasps=(plan.get("summary") or {}).get("robot_regrasps"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--n", type=int, default=20)
    ap.add_argument("--layout", default=os.path.join(ROOT, "experiments", "exp006_single_piper_real", "spec", "layout_template.json"))
    ap.add_argument("--hole", type=int, default=0)
    ap.add_argument("--turns", type=float, default=3.0)
    ap.add_argument("--procs", type=int, default=8)
    a = ap.parse_args()
    out = a.out if os.path.isabs(a.out) else os.path.join(ROOT, a.out)
    assert not os.path.exists(out), out
    os.makedirs(out)
    with Pool(a.procs) as p:
        rs = p.map(work, [(s, a.layout, a.hole, a.turns, out) for s in range(a.n)])
    json.dump(dict(args=vars(a), episodes=rs, note="운동학 전문가 — 물리·접촉 검증 아님, 가정 배치"), open(os.path.join(out, "manifest.json"), "w", encoding="utf-8"),
              ensure_ascii=False, indent=1)
    print(f"usable {sum(bool(r['usable']) for r in rs)}/{len(rs)}", [r for r in rs if not r["usable"]][:3])


if __name__ == "__main__":
    main()
