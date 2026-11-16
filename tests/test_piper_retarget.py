"""Piper 양팔 리타게팅 IK 단위 검증 (결과는 기록하지 않음).

  python tests/test_piper_retarget.py
정답을 아는 경우로 검증: 관절 공간의 매끄러운 경로 → Piper 순기구학 TCP 자세 = 목표 → 리타게터가 프레임마다 다시 풀기.
1) 위치 오차 ≤ 1 mm, 자세 오차 ≤ 2° (도달 가능한 자세이므로)  2) 연속성: 관절 속도 ≤ 3 rad/s (15.8 fps)
3) 목표 자세를 접근축 기준 180° 돌려 줘도(평행 그리퍼 대칭) 같은 위치·연속성 유지
4) 도달 불가 위치(베이스에서 2 m)는 성공으로 표시하지 않음
"""
import os, sys, json
import numpy as np
import mujoco
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from casil.retarget.piper import PiperRetargeter, rot_err
from casil.envs.bimanual_utter import HOME_Q


def main():
    cfg = json.load(open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "configs", "retarget_piper.json"), encoding="utf-8"))
    rt = PiperRetargeter(cfg); env = rt.env; m = env.model
    checks = {}
    fps, T = 15.79, 60
    tt = np.arange(T) / fps
    for arm in ("L", "R"):
        q_path = HOME_Q + np.outer(np.sin(2 * np.pi * 0.25 * tt), [0.3, -0.25, 0.3, 0.4, 0.3, 0.6])
        q_path[:, 1] = np.clip(q_path[:, 1], 0.2, 3.0); q_path[:, 2] = np.clip(q_path[:, 2], -2.6, -0.2)
        dd = mujoco.MjData(m); dd.qpos[:] = env.data.qpos
        targets = []
        for q in q_path:
            dd.qpos[env.qadr[arm]] = q; mujoco.mj_kinematics(m, dd)
            targets.append((dd.site_xpos[env.tcp[arm]].copy(), dd.site_xmat[env.tcp[arm]].reshape(3, 3).copy()))
        for flip in (False, True):
            q_prev = q_path[0].copy(); qs, pes, res, oks = [], [], [], []
            for k, (p, R) in enumerate(targets):
                Rg = R @ np.diag([-1.0, -1.0, 1.0]) if (flip and k % 2) else R    # 홀수 프레임만 180° 돌린 목표
                q, pe, re, ok = rt._solve(arm, p, Rg, q_prev)
                if ok:
                    q_prev = q
                qs.append(q_prev); pes.append(pe); oks.append(ok)
                dd.qpos[env.qadr[arm]] = q_prev; mujoco.mj_kinematics(m, dd)
                res.append(min(rot_err(dd.site_xmat[env.tcp[arm]].reshape(3, 3), R), rot_err(dd.site_xmat[env.tcp[arm]].reshape(3, 3), R @ np.diag([-1.0, -1.0, 1.0]))))
            vmax = float(np.max(np.abs(np.diff(np.array(qs), axis=0))) * fps)
            tag = f"{arm}{' (180° 섞음)' if flip else ''}"
            print(f"{tag}: 성공 {sum(oks)}/{T}, 위치 오차 최대 {max(pes)*1e3:.3f} mm, 자세 오차 최대 {np.degrees(max(res)):.2f}°, 관절 속도 최대 {vmax:.2f} rad/s")
            checks[f"{tag}: 전부 성공·위치 ≤ 1 mm·자세 ≤ 2°·관절 속도 ≤ 3 rad/s"] = (all(oks) and max(pes) <= 1e-3 and np.degrees(max(res)) <= 2.0 and vmax <= 3.0)
    q, pe, re, ok = rt._solve("L", np.array([2.0, 0.35, 0.5]), None, HOME_Q.copy())
    print(f"도달 불가(2 m): ok={ok}, 위치 오차 {pe:.3f} m")
    checks["도달 불가 위치는 실패로 표시"] = not ok
    bad = 0
    for k, v in checks.items():
        print(("PASS " if v else "FAIL ") + k); bad += not v
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
