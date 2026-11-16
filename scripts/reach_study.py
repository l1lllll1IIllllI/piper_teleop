"""도달성 분석: 다리를 상판 구멍에 세운 상태에서 '한 번 잡고 돌릴 수 있는 각도'를 팔 베이스 높이·파지 방식별로 계산.

  python scripts/reach_study.py
- 위에서 잡기(top-down): TCP 접근축 −z, 다리 윗끝 근처(끝에서 2 cm 아래)를 잡고 손목(joint6 포함)으로 돌림
- 옆에서 잡기(side): TCP 접근축 수평, 다리 축 위 높이 h 를 잡고 손 전체를 다리 축 둘레로 yaw 회전
각 yaw(5° 간격)에서 IK 위치오차 < 2 mm·자세오차 < 3° 인 연속 구간의 최대 길이 = 한 번 잡고 돌릴 수 있는 최대 각도 (근사, 경로상 자기충돌 미검사).
"""
import os, sys, json
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from casil.envs.bimanual_utter import BimanualUtterEnv, SceneSpec, down_rot


def side_rot(yaw):
    z = np.array([np.cos(yaw), np.sin(yaw), 0.0])          # 접근축 (손 → 다리 축)
    y = np.array([-np.sin(yaw), np.cos(yaw), 0.0])         # 손가락 닫힘축 (수평)
    return np.stack([np.cross(y, z), y, z], 1)


def max_arc(ok, step_deg):
    ok = list(ok); n = len(ok)
    if all(ok):
        return 360.0
    best = cur = 0
    for v in ok + ok:                                       # 원형 연속
        cur = cur + 1 if v else 0
        best = max(best, min(cur, n))
    return best * step_deg


def main():
    step = 5
    yaws = np.radians(np.arange(0, 360, step))
    res = []
    for arm_z in (0.0, 0.15, 0.30):
        env = BimanualUtterEnv(scene=SceneSpec(arm_z=arm_z))
        m, d = env.model, env.data
        u = env.u
        leg_top = u.top_t + u.leg_len + u.stud_len - u.thread.seat_depth   # 체결 후 다리 윗끝 높이
        for h in (0, 2):                                     # L 팔 쪽 구멍 2개 (R 은 대칭)
            hp = d.site_xpos[m.site(f"hole{h}").id].copy()
            row = dict(arm_z=arm_z, hole=h, hole_xy=np.round(hp[:2], 3).tolist())
            ok = [all(e < tol for e, tol in zip(env.ik("L", [hp[0], hp[1], leg_top - 0.02], down_rot(y), restarts=6)[1:],
                                                 (0.002, np.radians(3)))) for y in yaws]
            row["topdown_arc_deg"] = max_arc(ok, step)
            for hh in (0.15, 0.30):
                ok = [all(e < tol for e, tol in zip(env.ik("L", [hp[0], hp[1], u.top_t + hh], side_rot(y), restarts=6)[1:],
                                                     (0.002, np.radians(3)))) for y in yaws]
                row[f"side_h{int(hh * 100)}cm_arc_deg"] = max_arc(ok, step)
            res.append(row)
            print(json.dumps(row, ensure_ascii=False), flush=True)
    os.makedirs("reports", exist_ok=True)
    json.dump(res, open("reports/reach_study.json", "w", encoding="utf-8"), ensure_ascii=False, indent=1)


if __name__ == "__main__":
    main()
