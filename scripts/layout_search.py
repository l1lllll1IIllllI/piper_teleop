"""양팔 배치 탐색: '세운 다리를 위에서 잡고 손목으로 돌릴 수 있는 위치(명당)'가 넓고 두 팔이 공유하는 배치를 찾는다.

  python scripts/layout_search.py
배치 후보: 팔 간격 절반 arm_y × 베이스 높이 arm_z × 안쪽 회전 arm_yaw_in.
각 배치에서 L 팔 기준 작업면 격자점(x 0.15–0.55, y −0.30–0.30, 5 cm/10 cm)마다 TCP 를 다리 윗끝 높이(체결 후)−2 cm 에 두고
위에서 잡기 자세로 yaw 12개(30° 간격) IK → 모두 성공(위치 < 2 mm, 자세 < 3°)이면 '한 번 잡고 한 바퀴' 가능 점.
R 팔은 대칭이므로 (x, −y) 의 L 결과로 판단. 공유 명당 = 두 팔 모두 가능한 점 (한 팔이 상판을 옮기고 다른 팔이 조이는 전략).
바닥 다리 집기: 팔 바깥쪽 바닥(다리 놓을 곳 후보)에서 위에서 잡기 IK 성공 여부.
근사: yaw 별 독립 IK(경로 연속성·자기충돌 미검사), 30° 간격.
"""
import os, sys, json, itertools
from multiprocessing import Pool
import numpy as np
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

XS = np.round(np.arange(0.15, 0.551, 0.05), 3)
YS = np.round(np.arange(-0.30, 0.301, 0.10), 3)
YAWS = np.radians(np.arange(0, 360, 30))


def ok(env, pos, R):
    _, pe, re = env.ik("L", pos, R, restarts=4)
    return pe < 2e-3 and re < np.radians(3)


def evaluate(cfg):
    from casil.envs.bimanual_utter import BimanualUtterEnv, SceneSpec, down_rot
    arm_y, arm_z, yaw_deg = cfg
    env = BimanualUtterEnv(scene=SceneSpec(arm_y=arm_y, arm_z=arm_z, arm_yaw_in=np.radians(yaw_deg)))
    u = env.u
    z_tcp = u.top_t + u.leg_len + u.stud_len - u.thread.seat_depth - 0.02
    full = {}
    for x, y in itertools.product(XS, YS):
        full[(x, y)] = all(ok(env, [x, y, z_tcp], down_rot(a)) for a in YAWS)
    shared = [(x, y) for (x, y), v in full.items() if v and full.get((x, round(-y, 3)), False)]
    # 바닥 다리 집기 (L 팔 바깥쪽 후보 3곳, 다리 축 x 방향 → 손가락 닫힘축 y)
    picks = [(px, arm_y + 0.10) for px in (0.15, 0.25, 0.35)]
    pick_ok = [ok(env, [px, py, u.leg_r + 0.018], down_rot(np.pi / 2)) for px, py in picks]
    return dict(arm_y=arm_y, arm_z=arm_z, arm_yaw_in_deg=yaw_deg,
                n_full_L=int(sum(full.values())), n_shared=len(shared), shared=[[float(a), float(b)] for a, b in shared],
                full_L=[[float(x), float(y)] for (x, y), v in full.items() if v], floor_pick_ok=[bool(v) for v in pick_ok])


def main():
    cfgs = list(itertools.product((0.25, 0.35), (0.15, 0.30, 0.40), (0, 30)))
    with Pool(min(12, len(cfgs))) as p:
        res = p.map(evaluate, cfgs)
    res.sort(key=lambda r: (-r["n_shared"], -r["n_full_L"]))
    for r in res:
        print(f"arm_y {r['arm_y']:.2f} (간격 {2 * r['arm_y']:.2f} m) arm_z {r['arm_z']:.2f} yaw_in {r['arm_yaw_in_deg']:>2}° | "
              f"L 한바퀴 가능 점 {r['n_full_L']:2d}/{len(XS) * len(YS)} | 공유 명당 {r['n_shared']:2d} {r['shared'][:6]} | 바닥 집기 {r['floor_pick_ok']}")
    os.makedirs(os.path.join(ROOT, "reports"), exist_ok=True)
    json.dump(res, open(os.path.join(ROOT, "reports", "layout_search.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)


if __name__ == "__main__":
    main()
