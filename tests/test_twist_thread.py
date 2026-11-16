"""트위스트온 나사 모델 단위 검증 (MuJoCo, 결과는 runs/ 에 기록하지 않음).

  python tests/test_twist_thread.py
'손'은 다리에 직접 가하는 외력으로 흉내: 횡 PD + 기울기 PD + 축 방향 누름 + 토크 한계가 있는 회전 속도 제어.
"""
import os, sys
import numpy as np
import mujoco
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from casil.envs.twist_thread import ThreadJoint, ThreadSpec, plate_with_holes_geoms

T, STUD_R, CLR = 0.018, 0.008, 0.0005
Z0 = 0.05   # 상판을 바닥에서 띄워 스터드 끝이 바닥에 닿지 않게 (나사 모델만 시험); 스터드는 체결 시 어깨가 판에서 1 mm 뜨도록 T+1 mm


def build(holes=((0.0, 0.0),), chamfer=0.0):
    plate = plate_with_holes_geoms("top", 0.3, 0.3, T, holes, STUD_R + CLR, chamfer=chamfer, mouth="top")
    return f"""
<mujoco>
  <option timestep="0.001" gravity="0 0 -9.81" cone="elliptic" integrator="implicitfast" jacobian="dense"/>
  <default><geom friction="0.5 0.005 0.0001" solref="0.004 1"/></default>
  <worldbody>
    <geom type="plane" size="1 1 0.01"/>
    <body name="top" pos="0 0 {Z0}">{plate}</body>
    <body name="leg" pos="0 0 {Z0 + T + 0.005}">
      <freejoint name="leg_free"/>
      <geom name="stud" type="cylinder" fromto="0 0 0 0 0 {T + 0.001}" size="{STUD_R}" density="900"/>
      <geom name="leg" type="cylinder" fromto="0 0 {T + 0.001} 0 0 {T + 0.401}" size="0.02" density="900"/>
    </body>
  </worldbody>
  <equality><weld name="lock" body1="top" body2="leg" active="false" solref="0.004 1"/></equality>
  <actuator>
    <!-- 손목 회전 속도 제어 (암시적 감쇠로 안정). 자유관절 회전 gear 는 다리 국소 좌표: −z_local = 삽입 방향 A -->
    <velocity name="twist" joint="leg_free" gear="0 0 0 0 0 -1" kv="2" forcelimited="true" forcerange="-1 1"/>
  </actuator>
</mujoco>"""


def run(lat_target=(0.0, 0.0), push=5.0, omega_ref=0.0, tau_max=0.0, secs=10.0, spec=None, phases=None, released_push_until=None, lock=False, chamfer=0.0, lat_k=3000.0):
    m = mujoco.MjModel.from_xml_string(build(chamfer=chamfer))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    th = ThreadJoint(m, d, "top", "leg", hole_pos=[0, 0, T], hole_axis=[0, 0, -1], hole_ref=[1, 0, 0],
                     stud_tip=[0, 0, 0], stud_axis=[0, 0, -1], stud_ref=[1, 0, 0], spec=spec,
                     lock_eq="lock" if lock else None)
    leg = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "leg")
    A = np.array([0, 0, -1.0])
    vel = np.zeros(6)
    log = []
    released = False
    for k in range(int(secs / m.opt.timestep)):
        t = k * m.opt.timestep
        if phases:
            for t0, kw in phases:
                if t >= t0:
                    omega_ref, tau_max, push = kw.get("omega_ref", omega_ref), kw.get("tau_max", tau_max), kw.get("push", push)
                    released = kw.get("release", False)
        d.xfrc_applied[:] = 0
        mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, leg, vel, 0)
        w, v = vel[:3], vel[3:]
        pos = d.xpos[leg]; R = d.xmat[leg].reshape(3, 3)
        F = np.zeros(3)
        F[:2] = lat_k * (np.array(lat_target) - pos[:2]) - 2 * np.sqrt(lat_k * 0.3) * v[:2]          # 횡 PD (손이 위치를 잡음)
        F += push * A                                                        # 축 방향 누름
        z = R[:, 2]; tilt = np.cross(z, np.array([0, 0, 1.0]))               # 다리 축을 수직으로
        tau = 3.0 * tilt - 0.05 * (w - (w @ A) * A)
        m.actuator_forcerange[0] = (-tau_max, tau_max)                      # 회전 속도 제어 (토크 한계)
        d.ctrl[0] = omega_ref
        if released:                                                          # 손을 놓음 (외력·회전 토크 없음)
            F[:] = 0; tau[:] = 0; m.actuator_forcerange[0] = (0, 0)
            if released_push_until is not None and t < released_push_until:
                F[0] = 1.0                                                    # 놓은 직후 옆에서 1 N (손가락 스침 흉내)
        d.xfrc_applied[leg, :3] += F
        d.xfrc_applied[leg, 3:] += tau
        st = th.apply(m.opt.timestep)
        mujoco.mj_step(m, d)
        if k % 20 == 0:
            log.append(dict(t=t, tilt=float(np.degrees(np.arccos(np.clip(R[2, 2], -1, 1)))), **{k_: st[k_] for k_ in ("depth", "turns", "engaged", "seated", "tight", "damaged", "f_axial", "tau")}))
    return th, log


def main():
    checks = {}
    # 1) 회전 없이 20 N 으로 누르기 → 첫 나사산 이후로 들어가지 않음
    th, log = run(push=20.0, omega_ref=0.0, tau_max=1.0, secs=2.0)   # 손이 회전은 붙잡고 누르기만
    s = th.spec
    dmax = max(r["depth"] for r in log)
    dss = np.mean([r["depth"] for r in log if r["t"] > 1.5])     # 낙하 충격 과도 이후 정상 상태
    print(f"1) 누르기만: 정상 깊이 {dss * 1e3:.2f} mm (start {s.start_depth * 1e3:.1f} + F/k {(20 + 4.4) / s.k_ax * 1e3:.2f} mm), "
          f"최대(낙하 충격 포함) {dmax * 1e3:.2f} mm, 회전 {log[-1]['turns']:.3f}")
    checks["회전 없이 누르면 정상 상태 깊이 ≤ start_depth + F/k + 0.5 mm, 회전 < 0.02"] = (
        dss <= s.start_depth + 24.4 / s.k_ax + 0.0005 and abs(log[-1]["turns"]) < 0.02)
    # 2) 조이기 (토크 한계 1.0 N·m) → 피치만큼 전진, 완전 체결, 조임 판정, 손상 없음
    th, log = run(push=5.0, omega_ref=3.0, tau_max=1.0, secs=10.0)
    eng = [r for r in log if r["engaged"] and not r["seated"]]
    slope = np.polyfit([r["turns"] for r in eng], [r["depth"] for r in eng], 1)[0] if len(eng) > 10 else np.nan
    print(f"2) 조이기: 깊이/회전 기울기 {slope * 1e3:.2f} mm/회전 (피치 {s.pitch * 1e3:.1f}), 최종 깊이 {log[-1]['depth'] * 1e3:.2f} mm, "
          f"회전 {log[-1]['turns']:.2f}, seated {log[-1]['seated']}, tight {log[-1]['tight']}, damaged {log[-1]['damaged']}, peak τ {th.peak_tau:.2f} N·m")
    checks["깊이/회전 = 피치 (±10 %)"] = abs(slope / s.pitch - 1) < 0.10
    checks["완전 체결·조임 판정·손상 없음"] = log[-1]["seated"] and log[-1]["tight"] and not log[-1]["damaged"]
    checks["최종 깊이 ≈ seat_depth (±1 mm)"] = abs(log[-1]["depth"] - s.seat_depth) < 0.001
    # 2b) 조인 뒤 손을 놓아도 풀리지 않음 (정지마찰·예압 유지)
    th, log = run(push=5.0, omega_ref=3.0, tau_max=1.0, secs=12.0, phases=[(9.0, dict(omega_ref=0.0, tau_max=0.0, push=0.0, release=True))])
    t9 = [r for r in log if 8.9 < r["t"] < 9.0][0]
    print(f"2b) 조인 뒤 놓기: 9 s 회전 {t9['turns']:.3f} tight {t9['tight']} → 12 s 회전 {log[-1]['turns']:.3f} tight {log[-1]['tight']}")
    print("    (알려진 한계 — 검사 항목 아님: 정지마찰이 없어 체결 후 손을 떼면 일부 풀릴 수 있음. weld 잠금으로 해결 예정)")
    # 2c) weld 잠금: 조인 뒤 놓아도 유지 / 과토크 손상 / 풀면 해제
    th, log = run(push=5.0, omega_ref=3.0, tau_max=1.0, secs=12.0, lock=True,
                  phases=[(9.0, dict(omega_ref=0.0, tau_max=0.0, push=0.0, release=True))])
    t9 = [r for r in log if 8.9 < r["t"] < 9.0][0]
    print(f"2c) 잠금: 9 s 회전 {t9['turns']:.3f} tight {t9['tight']} → 12 s 회전 {log[-1]['turns']:.3f} tight {log[-1]['tight']}, 잠금 횟수 {th.lock_count}")
    checks["잠금: 조인 뒤 손을 놓아도 풀림 < 0.005 회전, 조임 유지"] = abs(log[-1]["turns"] - t9["turns"]) < 0.005 and log[-1]["tight"]
    th, log = run(push=5.0, omega_ref=3.0, tau_max=5.0, secs=10.0, lock=True)
    print(f"3b) 잠금 + 과토크 5 N·m: damaged {th.damaged}, peak τ {th.peak_tau:.2f}")
    checks["잠금 중 과토크 → 손상 판정"] = th.damaged
    th, log = run(push=0.0, omega_ref=3.0, tau_max=1.0, secs=20.0, lock=True, phases=[(9.0, dict(omega_ref=-3.0, tau_max=1.0, push=-6.0))])
    print(f"4b) 잠금 후 풀기: 최종 engaged {log[-1]['engaged']}, 잠금 해제됨 {not th.locked}")
    checks["잠금 후 반대로 돌리면 해제되고 빠져나옴"] = (not th.locked) and (not log[-1]["engaged"])
    # 3) 과토크 (5 N·m) → 손상
    th, log = run(push=5.0, omega_ref=3.0, tau_max=5.0, secs=10.0)
    print(f"3) 과토크: damaged {th.damaged}, peak τ {th.peak_tau:.2f} N·m")
    checks["체결 후 토크 한계 5 N·m 로 계속 돌리면 손상 판정"] = th.damaged
    # 4) 조인 뒤 반대로 돌리며 6 N 으로 들어 올리기 → 풀림 (들지 않으면 자중으로 첫 나사산에 다시 걸림 — 실물과 같은 거동)
    th, log = run(push=0.0, omega_ref=3.0, tau_max=1.0, secs=20.0, phases=[(9.0, dict(omega_ref=-3.0, tau_max=1.0, push=-6.0))])
    d9 = [r for r in log if 8.9 < r["t"] < 9.0][0]["depth"]
    print(f"4) 풀기: 9 s 깊이 {d9 * 1e3:.2f} mm → 20 s 깊이 {log[-1]['depth'] * 1e3:.2f} mm, engaged {log[-1]['engaged']}")
    checks["반대로 돌리면 빠져나옴 (맞물림 해제)"] = (not log[-1]["engaged"]) and log[-1]["depth"] < d9 - 0.01
    # 5) 횡 3 mm 어긋남 (틈새 0.5 mm) → 판에 막혀 맞물림 없음
    th, log = run(lat_target=(0.02, 0.0), push=20.0, omega_ref=3.0, tau_max=1.0, secs=3.0)
    print(f"5) 어긋남 20 mm (스터드가 판 위): 최대 깊이 {max(r['depth'] for r in log) * 1e3:.2f} mm, engaged {any(r['engaged'] for r in log)}")
    checks["구멍과 어긋나면 맞물리지 않음"] = not any(r["engaged"] for r in log)
    # 5b) 1 바퀴 조인 뒤(약 8 mm 물림) 손을 놓고 옆에서 1 N 으로 잠깐 밀기 → 나사산이 동축으로 붙잡아 기울기 작게 유지
    th, log = run(push=5.0, omega_ref=3.0, tau_max=1.0, secs=6.0, phases=[(2.2, dict(omega_ref=0.0, tau_max=0.0, release=True))], released_push_until=2.7)
    tilt_max = max(r["tilt"] for r in log if r["t"] > 2.3)
    print(f"5b) 물린 뒤 손 놓기: 깊이 {log[-1]['depth'] * 1e3:.1f} mm, 놓은 뒤 최대 기울기 {tilt_max:.2f}°, engaged {log[-1]['engaged']}")
    checks["물린 다리는 손을 놓아도 기울기 < 3° 유지"] = tilt_max < 3.0 and log[-1]["engaged"]
    # 5c) 모따기 1.5 mm: 손 횡 강성 3000 N/m 로 1.9 mm 어긋나게 눌러도 자기정렬해 맞물림 / 모따기 없으면 안 맞물림
    #     (더 순응적인 손이나 더 작은 어긋남에서는 날카로운 모서리에서도 미끄러져 들어감 — 구별되는 조건으로 고정)
    eng = {}
    for ch in (0.0, 0.0015):
        th, log = run(lat_target=(0.0019, 0.0), push=8.0, omega_ref=0.0, tau_max=1.0, secs=2.0, chamfer=ch, lat_k=3000.0)
        eng[ch] = any(r["engaged"] for r in log)
    print(f"5c) 1.9 mm 어긋남 + 손 3000 N/m: 모따기 0 → engaged {eng[0.0]}, 모따기 1.5 mm → engaged {eng[0.0015]}")
    checks["모따기 있으면 1.9 mm 어긋남도 자기정렬해 맞물림 (없으면 안 맞물림)"] = eng[0.0015] and not eng[0.0]
    # 6) 구멍 4개 판 생성
    holes = [(sx * 0.11, sy * 0.11) for sx in (-1, 1) for sy in (-1, 1)]
    m = mujoco.MjModel.from_xml_string(build(holes))
    n_top = sum(1 for g in range(m.ngeom) if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "").startswith("top_"))
    print(f"6) 구멍 4개 판: 박스 {n_top}개")
    checks["구멍 4개 판 = 박스 21개로 컴파일"] = n_top == 21
    bad = 0
    for k, v in checks.items():
        print(("PASS " if v else "FAIL ") + k)
        bad += not v
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
