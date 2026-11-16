"""양팔 UTTER 장면 검증 (결과는 runs/ 에 기록하지 않음).

  python tests/test_bimanual_env.py
1) 모델 컴파일·물리 옵션  2) 2 s 자세 유지(드리프트)·팔끼리 충돌 없음  3) 초기 상태에 나사 맞물림 없음
4) 바닥에 누운 다리를 위에서 잡아 10 cm 들어올리기 (바닥 설치 시 위에서-잡기 자세는 TCP 높이 ~0.12 m 이하에서만 도달 — reach_study 참조) (IK + position 액추에이터 + 그리퍼 마찰)
"""
import os, sys
import numpy as np
import mujoco
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from casil.envs.bimanual_utter import BimanualUtterEnv, down_rot, ARMS


def main():
    checks = {}
    env = BimanualUtterEnv()
    m, d = env.model, env.data
    checks["컴파일·elliptic cone·impratio 10·dt 1 ms"] = (m.opt.cone == mujoco.mjtCone.mjCONE_ELLIPTIC and m.opt.impratio == 10
                                                         and abs(m.opt.timestep - 0.001) < 1e-12)
    p0 = {a: env.tcp_pose(a)[0] for a in ARMS}
    env.step(2000)
    drift = max(np.linalg.norm(env.tcp_pose(a)[0] - p0[a]) for a in ARMS)
    arm_contacts = sum(1 for c in d.contact[:d.ncon]
                       if "/" in (m.body(m.geom_bodyid[c.geom1]).name) and "/" in (m.body(m.geom_bodyid[c.geom2]).name))
    print(f"2) 자세 유지 드리프트 {drift * 1e3:.2f} mm, 팔-팔 접촉 {arm_contacts}")
    checks["2 s 자세 유지 드리프트 < 1 mm, 팔끼리 접촉 0"] = drift < 1e-3 and arm_contacts == 0
    checks["초기 상태 나사 맞물림 없음"] = env.thread_status() == []
    # 4) 다리 0 집어 들기 (L 팔)
    leg = m.body("leg0").id
    mid = d.site_xpos[m.site("leg0_mid").id].copy()
    R = down_rot(np.pi / 2)                  # 손가락 닫힘축 = 세계 y (x 방향으로 누운 다리를 가로질러)
    z0 = d.xpos[leg][2]
    # 손가락 끝은 TCP 보다 30 mm 더 나가므로 TCP = 다리 중심 + 18 mm (손가락 끝 ≈ 바닥 위 5 mm, 패드가 다리 적도를 덮음)
    rel = []
    for k, (z, grip, secs) in enumerate(((mid[2] + 0.08, 0.035, 1.5), (mid[2] + 0.018, 0.035, 1.0), (mid[2] + 0.018, 0.0, 1.0),
                                         (mid[2] + 0.10, 0.0, 1.5), (mid[2] + 0.10, 0.0, 1.0))):
        q, pe, re = env.ik("L", [mid[0], mid[1], z], R)
        assert pe < 2e-3 and re < np.radians(3), (z, pe, re)
        env.move_joints("L", q, secs, grip=grip)
        if k >= 2:   # 닫은 뒤: TCP 대비 다리 중앙 상대 위치
            rel.append(d.site_xpos[m.site("leg0_mid").id] - env.tcp_pose("L")[0])
    lift = d.xpos[leg][2] - z0
    slip = np.linalg.norm(rel[-1] - rel[0])
    tcp_err = np.linalg.norm(env.tcp_pose("L")[0] - [mid[0], mid[1], mid[2] + 0.10])
    print(f"4) 다리 들어올림 {lift * 1e3:.1f} mm (TCP 목표 상승 82 mm, 최종 TCP 오차 {tcp_err * 1e3:.1f} mm), 닫은 뒤 손 안 미끄러짐 {slip * 1e3:.1f} mm")
    checks["다리를 잡아 ≥ 70 mm 들어올림, 손 안 미끄러짐 < 5 mm"] = lift > 0.07 and slip < 0.005
    bad = 0
    for k, v in checks.items():
        print(("PASS " if v else "FAIL ") + k)
        bad += not v
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
