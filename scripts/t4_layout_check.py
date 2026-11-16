"""T4(구멍 4 개, 팔마다 2 개) 배치 검사 (2026-10-29): 상판 중심 x 별로 각 구멍에서 '다리를 쥔 자세'가 IK 로 되고 충돌이 없는가.

reach_holes.py 는 IK 만 봤고 충돌(팔 링크·받침대·상판·다른 팔)을 보지 않았음 → 여기서 정적 충돌 검사 추가.
각 (상판 x, 구멍, yaw) 에서 TCP 높이 3 개(접근 0.46, 끼우기 시작 0.42, 완전 체결 0.39 m — 다리 끝 기준 +5 cm·+1.2 cm·−1.8 cm)
모두 IK 성공(위치 < 2 mm, 자세 < 3°)이고 접촉 침투 > 1 mm 인 쌍이 없으면 통과.
다리는 해당 높이에 세워 놓고 손가락을 닫은 상태. 무시하는 접촉: 상판-바닥, 다리-상판(끼움), 다리-쥔 손가락.
다른 팔은 HOME. 마지막에 두 팔 동시 자세(각자 통과한 첫 yaw) 조합의 팔-팔·팔-다른 다리 충돌도 검사.
경로(자세 사이 이동) 충돌은 미검사 — 정적 자세만.
  python scripts/t4_layout_check.py [--arm_y 0.35 0.36] [--tip_dz 0.05 0.012 -0.018] → results/t4_layout/<시각>/summary.json
첫 실행(20261029-134152, arm_y 0.35, 접근 +5 cm): 먼 구멍은 상판 x ≤ 0.21 에서만 통과, 실패는 전부 접근 높이 IK.
 상판-받침대 침투는 0.5 mm(< 허용 1 mm)라 '충돌 없음'으로 나왔지만 간격이 사실상 0 → 받침대 간격 열(top_pedestal_gap_m) 추가.
"""
import argparse, json, os, sys, time
from datetime import datetime
from multiprocessing import Pool
import numpy as np
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

CXS = np.round(np.arange(0.17, 0.311, 0.01), 3)
YAWS = np.radians(np.arange(0, 360, 30))
TIP_DZ = (0.05, 0.012, -0.018)      # 다리 끝 높이 − 구멍 입구 높이
PEN_TOL = 0.001


def make(cx, arm_y):
    from casil.envs.bimanual_utter import BimanualUtterEnv, SceneSpec
    env = BimanualUtterEnv(scene=SceneSpec(top_center=(cx, 0.0), arm_y=arm_y))
    return env


def holes_world(env):
    cx, cy = env.sc.top_center
    return [np.array([cx + hx, cy - hy, env.u.top_t]) for hx, hy in env.u.holes_xy()]   # 뒤집힌 상판: body y → 세계 −y


def place(env, a, q, tip, leg):
    m, d = env.model, env.data
    d.qpos[env.qadr[a]] = q
    lq = m.jnt_qposadr[m.joint(f"leg{leg}_free").id]
    d.qpos[lq:lq + 7] = [*tip, 1, 0, 0, 0]
    d.qpos[m.jnt_qposadr[m.joint(f"{a}/joint7").id]] = env.u.leg_r
    d.qpos[m.jnt_qposadr[m.joint(f"{a}/joint8").id]] = -env.u.leg_r


def collisions(env, held):
    """침투 > PEN_TOL 인 접촉 쌍 (무시 목록 제외). held = {팔: 다리 번호}."""
    import mujoco
    m, d = env.model, env.data
    mujoco.mj_forward(m, d)
    bad = set()
    for i in range(d.ncon):
        c = d.contact[i]
        if c.dist > -PEN_TOL:
            continue
        n1 = m.body(m.geom_bodyid[c.geom1]).name or m.geom(c.geom1).name
        n2 = m.body(m.geom_bodyid[c.geom2]).name or m.geom(c.geom2).name
        g1, g2 = m.geom(c.geom1).name, m.geom(c.geom2).name
        n1 = g1 if n1 == "world" else n1
        n2 = g2 if n2 == "world" else n2
        pair = tuple(sorted((n1, n2)))
        if pair == ("floor", "top") or ("top" in pair and any(p.startswith("leg") for p in pair)):
            continue
        if any(p.startswith("leg") for p in pair):
            leg = [p for p in pair if p.startswith("leg")][0]
            other = [p for p in pair if p != leg][0]
            if any(other.startswith(f"{a}/link7") or other.startswith(f"{a}/link8") for a, l in held.items() if leg == f"leg{l}"):
                continue
            if other == "floor":
                continue
        bad.add(pair)
    return sorted(bad)


def check_cx(args):
    from casil.envs.bimanual_utter import HOME_Q, ARMS, down_rot
    cx, arm_y, tip_dz = args
    env = make(cx, arm_y)
    m, d = env.model, env.data
    holes = holes_world(env)
    off = env.u.total_h - env.u.top_t - 0.02             # 스터드 끝 → TCP (T1Task.grasp_offset 과 같음)
    ped = m.geom("L_pedestal")
    ped_x, ped_y = ped.size[0], arm_y - ped.size[1]       # 받침대 x 반폭, 안쪽 면 |y|
    x_overlap = cx - env.u.top_x / 2 < ped_x
    gap = (ped_y - env.u.top_y / 2) if x_overlap else None   # 상판이 받침대 앞까지 나와 있지 않으면 None
    # 상판 단독(팔 HOME, 다리 치움) 충돌: 받침대와 겹치는지
    env.reset()
    for l in range(4):
        lq = m.jnt_qposadr[m.joint(f"leg{l}_free").id]
        d.qpos[lq:lq + 7] = [1.2, -0.15 + 0.1 * l, env.u.leg_r, np.cos(np.pi / 4), 0, np.sin(np.pi / 4), 0]
    static = collisions(env, {})
    res = dict(cx=float(cx), arm_y=float(arm_y), top_pedestal_gap_m=gap, top_static_collisions=[list(p) for p in static], holes={})
    first_q = {}
    for h, hp in enumerate(holes):
        a = "L" if hp[1] > 0 else "R"
        rows, n_ok = [], 0
        for yaw in YAWS:
            env.reset()
            for l in range(4):
                lq = m.jnt_qposadr[m.joint(f"leg{l}_free").id]
                d.qpos[lq:lq + 7] = [1.2, -0.15 + 0.1 * l, env.u.leg_r, np.cos(np.pi / 4), 0, np.sin(np.pi / 4), 0]
            ok, why, qs = True, None, []
            q0 = HOME_Q
            for dz in tip_dz:
                tip = hp + [0, 0, dz]
                q, pe, re = env.ik(a, tip + [0, 0, off], down_rot(yaw), q0=q0, restarts=4)
                if pe > 2e-3 or re > np.radians(3):
                    ok, why = False, f"IK dz={dz}"; break
                place(env, a, q, tip, 0)
                col = collisions(env, {a: 0})
                if col:
                    ok, why = False, f"충돌 dz={dz}: {col}"; break
                qs.append(q); q0 = q
            n_ok += ok
            rows.append(dict(yaw_deg=int(round(np.degrees(yaw))), ok=ok, why=why))
            if ok and h not in first_q:
                first_q[h] = (a, qs[1])
        res["holes"][f"hole{h} {a} ({hp[0]:.3f},{hp[1]:.3f})"] = dict(arm=a, n_ok=n_ok, yaws=rows)
    # 두 팔 동시: 각 팔 담당 구멍 쌍 조합 (끼우기 시작 자세)
    pairs = {}
    for hl, (al, ql) in first_q.items():
        for hr, (ar, qr) in first_q.items():
            if al != "L" or ar != "R":
                continue
            env.reset()
            place(env, "L", ql, holes[hl] + [0, 0, tip_dz[1]], 0)
            place(env, "R", qr, holes[hr] + [0, 0, tip_dz[1]], 1)
            for l in (2, 3):
                lq = m.jnt_qposadr[m.joint(f"leg{l}_free").id]
                d.qpos[lq:lq + 7] = [1.2, -0.15 + 0.1 * l, env.u.leg_r, np.cos(np.pi / 4), 0, np.sin(np.pi / 4), 0]
            pairs[f"L@hole{hl}+R@hole{hr}"] = [list(p) for p in collisions(env, {"L": 0, "R": 1})]
    res["both_arms"] = pairs
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--arm_y", type=float, nargs="+", default=[0.35])
    ap.add_argument("--tip_dz", type=float, nargs=3, default=list(TIP_DZ), help="접근·끼우기 시작·완전 체결 (다리 끝 − 구멍 입구, m)")
    a = ap.parse_args()
    out = os.path.join(ROOT, "results", "t4_layout", f"{datetime.now():%Y%m%d-%H%M%S}")
    os.makedirs(out, exist_ok=False)
    w0 = time.time()
    with Pool(12) as p:
        R = p.map(check_cx, [(cx, ay, tuple(a.tip_dz)) for ay in a.arm_y for cx in CXS])
    summ = dict(note=__doc__.strip().splitlines()[0], args=vars(a), pen_tol_m=PEN_TOL, wall_s=None,
                table=[dict(arm_y=r["arm_y"], cx=r["cx"], gap_mm=None if r["top_pedestal_gap_m"] is None else round(r["top_pedestal_gap_m"] * 1e3, 1),
                            top_static=len(r["top_static_collisions"]),
                            **{k.split()[0]: v["n_ok"] for k, v in r["holes"].items()},
                            both_arms_collisions=sum(len(v) > 0 for v in r["both_arms"].values()),
                            both_arms_pairs=len(r["both_arms"])) for r in R])
    summ["wall_s"] = time.time() - w0
    json.dump(R, open(os.path.join(out, "detail.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    json.dump(summ, open(os.path.join(out, "summary.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    for r in summ["table"]:
        print(r)
    print("저장:", out)


if __name__ == "__main__":
    main()
