"""Piper 관절 응답 측정 (능동) — 작은 계단·왕복을 명령하고 100 Hz 로 명령·보낸 값·실제 관절각을 기록 (2026-11-16).

무엇을 재나 (시뮬에서 가정한 값을 실물 값으로 바꾸려는 것):
    - 정상 오차·이력 (계단에서 멈춘 뒤 '명령 − 실제'. 같은 자리에 + 쪽에서 왔을 때와 − 쪽에서 왔을 때의 차이 = 이력 폭)
      시뮬 가정: 손목 마찰 0.3 N·m ÷ 위치 이득 10 N·m/rad → J6 ±1.7° (J4·J5 는 시뮬 서보 적분이 있어 시간이 지나면 줄어듦)
    - 움직이는 동안의 지연·추종 오차 (원본 속도 제한 경로를 5–30 °/s 로 왕복)
    - 위 둘을 다리 끝 오차 (mm) 로 환산 → 오차 예산의 ε (시뮬: 보정 없음 6.0 · 손목 세 관절 보정 1.4 mm) 을 실물 값으로 바꿀 근거
명령 경로: 원본 PiperArm (연결·enable·MIT 추종·_send 그대로) + rt_hooks 의 기록 자리 (필터 없음). 즉 원본 teleop 과 같은 100 Hz 속도 제한 루프로 움직인다.
    --comp wrist 일 때만 서보로 보내는 값에 손목 보정 (servo_comp, 시뮬에서 고른 비례 4 · 한도 4°) 을 더한다 (기본 끔).

백엔드
    dry  (기본) : 연결 없음, 실제값 = 명령값. 절차·기록·안전 검사가 도는지만 봄.
    sim         : MuJoCo Piper (casil 시뮬, 손목 마찰 --sim-friction). 정답을 아는 장면이라 분석 스크립트 검증용.
    hw          : 실제 Piper (Linux SocketCAN, piper_sdk). --backend hw 와 확인 입력 'MOVE' 가 둘 다 있어야 움직인다. ⚠️ 작성자는 hw 를 돌려 본 적 없음.

안전 (hw)
    - 한 번에 한 관절만, 지금 자세 q0 에서 ±진폭 (최대 5°), 속도 최대 30 °/s. q0 가 관절 한계에서 진폭 + 3° 안쪽이 아니면 시작하지 않음.
    - 50 Hz 감시: |실제 − 명령| > --abort-err-deg (기본 8°) 이거나 모터 오류 플래그가 뜨면 정지 (hold) 후 종료. Ctrl+C 도 정지.
    - 그리퍼에는 아무 명령도 보내지 않음. 끝나면 q0 로 돌아와 원본 stop() (모터 enable 유지, 마지막 자세 유지).
    - 비상: 원본과 같이 팔 전원/비상정지 버튼을 손 닿는 곳에. 이 스크립트의 emergency_stop 은 원본 PiperArm.emergency_stop (팔이 감쇠하며 내려감).

예 (hw):   python wrist_response.py --backend hw --can can0 --joints 4,5,6 --out runs/wrist_hw_001.npz
예 (sim):  python wrist_response.py --backend sim --out runs/wrist_sim_check.npz
분석:      python analyze_measure.py wrist runs/wrist_hw_001.npz
"""
from __future__ import annotations

import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import hw_common as H  # noqa: E402

SAFE_AMP_MAX_DEG = 5.0
SAFE_VEL_MAX_DEG = 30.0
LIMIT_MARGIN_DEG = 3.0
STAIR_VEL_DEG = 10.0


def plan(q0, joints, amps_deg, speeds_deg, dwell, cycles):
    """측정 구간 목록. 각 구간: 목표 자세 (q0 에서 한 관절만 바꿈), 속도, 도착 뒤 머무는 시간, 이름표.
    계단 (stair): 0 → +A → 0 → −A → 0 (각 자리에서 dwell) — '0 에 + 쪽에서 옴' 과 '− 쪽에서 옴' 의 정상 오차 차이가 이력.
    왕복 (ramp): 0 → +A_max → −A_max → 0 을 속도 v 로 (머묾 0.3 s) — 지연·움직이는 동안 오차."""
    segs = []
    amax = max(amps_deg)
    for j in joints:
        for A in amps_deg:
            for c in range(cycles):
                for tag, off in (("+A", A), ("0<+", 0.0), ("-A", -A), ("0<-", 0.0)):
                    tgt = q0.copy()
                    tgt[j] += np.deg2rad(off)
                    segs.append(dict(kind="stair", joint=int(j), amp_deg=float(A), cycle=c, tag=tag, target=tgt, vel_deg=STAIR_VEL_DEG, dwell=float(dwell)))
        for v in speeds_deg:
            for c in range(cycles):
                for tag, off in (("+A", amax), ("-A", -amax), ("0", 0.0)):
                    tgt = q0.copy()
                    tgt[j] += np.deg2rad(off)
                    segs.append(dict(kind="ramp", joint=int(j), amp_deg=float(amax), vel_deg=float(v), cycle=c, tag=tag, target=tgt, dwell=0.3))
    return segs


def check_plan(q0, segs, jmin, jmax):
    """모든 목표가 관절 한계에서 LIMIT_MARGIN_DEG 안쪽인지. 문제 목록 반환 (비면 통과)."""
    bad = []
    m = np.deg2rad(LIMIT_MARGIN_DEG)
    for i, s in enumerate(segs):
        t = s["target"]
        if np.any(t < jmin + m) or np.any(t > jmax - m):
            j = int(np.argmax(np.maximum(jmin + m - t, t - (jmax - m))))
            bad.append(f"구간 {i} ({s['kind']} J{s['joint'] + 1} {s['tag']}): J{j + 1} 목표 {np.degrees(t[j]):.1f}° 가 한계 [{np.degrees(jmin[j]):.0f}, {np.degrees(jmax[j]):.0f}]° 에서 {LIMIT_MARGIN_DEG}° 안쪽이 아님")
    return bad


def make_measure_class(base):
    """기록 행마다 지금 구간 번호를 함께 남기는 하위 클래스 (원본 _send·연결은 그대로)."""

    class Measured(base):
        seg = -1

        def _tick_hooked(self, t_wall=0.0, gap=0.0):
            super()._tick_hooked(t_wall, gap)
            if self.log_on:
                self.seg_rows.append(self.seg)

    return Measured


class Abort(Exception):
    pass


def run_segments(arm, segs, wait, read_meas, faults, abort_err_deg, log, id_offset=0):
    """구간을 차례로 실행. wait(dt) = 시간을 dt 만큼 보냄 (실시간: sleep, sim: 시뮬 진행). 감시는 wait 사이에.
    id_offset: 기록에 남는 구간 번호 = id_offset + i (READY 로 옮기는 준비 구간은 음수로 남겨 분석에서 빠지게)."""
    lim = np.deg2rad(abort_err_deg)
    for i, s in enumerate(segs):
        arm.seg = id_offset + i
        arm.set_target(s["target"], max_vel_deg=s["vel_deg"])
        dist = float(np.max(np.abs(s["target"] - arm.q_cmd)))
        t_need = dist / np.deg2rad(s["vel_deg"]) + 2.0
        t, arrived, t_arr = 0.0, False, None
        while True:
            wait(0.02)
            t += 0.02
            qm, qc = read_meas(), arm.q_cmd
            e = float(np.max(np.abs(qm - qc)))
            if e > lim:
                raise Abort(f"구간 {i}: |실제 − 명령| {np.degrees(e):.1f}° > {abort_err_deg}°")
            f = faults()
            if f:
                raise Abort(f"구간 {i}: 모터 오류 {f}")
            if not arrived and arm.at_target(0.01):
                arrived, t_arr = True, t
            if arrived and t - t_arr >= s["dwell"]:
                break
            if not arrived and t > t_need:
                raise Abort(f"구간 {i}: {t_need:.1f} s 안에 명령이 목표에 닿지 않음")
        if log and (i % 8 == 0 or i == len(segs) - 1):
            jn = f"J{s['joint'] + 1}" if s["joint"] >= 0 else "전체"
            print(f"  {i + 1}/{len(segs)} {s['kind']} {jn} {s['tag']} {s.get('amp_deg', 0):.0f}° {s['vel_deg']:.0f}°/s  최대 |실제−명령| {np.degrees(e):.2f}°")


def main(argv=None, input_fn=input):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0], formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("--backend", choices=["dry", "sim", "hw"], default="dry")
    ap.add_argument("--can", default="can0", help="hw: CAN 이름")
    ap.add_argument("--joints", default="4,5,6", help="1 부터 센 관절 번호, 쉼표 (기본 손목 4,5,6)")
    ap.add_argument("--amps", default="2,4", help=f"계단 진폭 (°, 쉼표, 최대 {SAFE_AMP_MAX_DEG})")
    ap.add_argument("--speeds", default="5,15,30", help=f"왕복 속도 (°/s, 쉼표, 최대 {SAFE_VEL_MAX_DEG})")
    ap.add_argument("--dwell", type=float, default=1.5, help="계단에서 머무는 시간 (s)")
    ap.add_argument("--cycles", type=int, default=2)
    ap.add_argument("--comp", choices=["none", "wrist"], default="none", help="서보로 보내는 값의 손목 보정 (기본 끔)")
    ap.add_argument("--abort-err-deg", type=float, default=8.0)
    ap.add_argument("--start-deg", default=None, help="dry·sim: 시작 자세 (°, 6 개 쉼표). 기본: dry = 원본 READY, sim = 시뮬 HOME")
    ap.add_argument("--goto", choices=["none", "ready"], default="none",
                    help="측정 전에 원본 teleop 의 READY 자세로 옮김 (원본 'r' 키와 같은 set_target · 같은 속도 SLOW_MOVE_VEL_DEG). 끝나도 그 자세에 머묾")
    ap.add_argument("--sim-friction", type=float, default=0.3, help="sim: 손목 관절 마찰 (N·m, 시뮬 기본 0.3)")
    ap.add_argument("--note", default="", help="기록에 남길 메모 (쥔 물건, 자세 등)")
    ap.add_argument("--out", required=True, help=".npz (있으면 거부)")
    a = ap.parse_args(argv)
    H.refuse_overwrite(a.out)

    joints = [int(s) - 1 for s in a.joints.split(",")]
    amps = [float(s) for s in a.amps.split(",")]
    speeds = [float(s) for s in a.speeds.split(",")]
    assert all(0 <= j < 6 for j in joints), joints
    if max(amps) > SAFE_AMP_MAX_DEG or min(amps) <= 0:
        raise SystemExit(f"진폭은 0 초과 {SAFE_AMP_MAX_DEG}° 이하만")
    if max(speeds) > SAFE_VEL_MAX_DEG or min(speeds) <= 0:
        raise SystemExit(f"속도는 0 초과 {SAFE_VEL_MAX_DEG}°/s 이하만")

    up = H.load_upstream()
    from casil.teleop_sim.rt_hooks import HookedPiperArm
    sim = phys = None
    if a.backend == "sim":
        from casil.teleop_sim import mj_kin
        from casil.teleop_sim.replay import HOME_Q
        from casil.teleop_sim.rt_hooks import HookedMujocoPiperArm
        from casil.teleop_sim.scene import ARMS, DualPiperSim, SimSpec
        sim = DualPiperSim(SimSpec(wrist_frictionloss=a.sim_friction))
        K = mj_kin.make(up)
        q0 = HOME_Q.copy() if a.start_deg is None else np.deg2rad([float(s) for s in a.start_deg.split(",")])
        sim.reset({x: q0 for x in ARMS}, {x: 1.0 for x in ARMS}, settle_steps=300)
        arm = make_measure_class(HookedMujocoPiperArm)(sim, "R", K)
        arm.seg_rows = []
        arm.start_sim_time(q0)
        q0 = arm.q_cmd
        jmin, jmax = K.JOINT_MIN, K.JOINT_MAX
        n_sub = int(round(arm.command_dt / sim.model.opt.timestep))

        def wait(dt):
            for _ in range(int(round(dt / arm.command_dt))):
                arm._tick_hooked(sim.time, arm.command_dt)
                sim.step(n_sub)
        read_meas, faults = (lambda: sim.q("R")), (lambda: {})
    else:
        PK = up.piper_kin
        jmin, jmax = PK.JOINT_MIN, PK.JOINT_MAX
        arm = make_measure_class(HookedPiperArm)(can_name=a.can, dry_run=a.backend == "dry", follow=True)
        arm.seg_rows = []

        def wait(dt):
            time.sleep(dt)
        read_meas, faults = arm.read_joints, arm.motor_faults

    comp = None
    if a.comp == "wrist":
        from casil.teleop_sim.servo_comp import EncoderCompensator
        comp = EncoderCompensator(joints=(3, 4, 5), kp=4.0, ki=0.0, lim_deg=4.0, dt=arm.command_dt, q_min=jmin, q_max=jmax)
        arm.send_comp = comp

    meta = dict(script="wrist_response.py", backend=a.backend, can=a.can if a.backend == "hw" else None, joints_1based=[j + 1 for j in joints],
                amps_deg=amps, speeds_deg=speeds, dwell=a.dwell, cycles=a.cycles, comp=a.comp, abort_err_deg=a.abort_err_deg,
                sim_friction=a.sim_friction if a.backend == "sim" else None, note=a.note, goto=a.goto, argv=sys.argv if argv is None else argv)
    if a.backend in ("dry", "hw"):
        if a.backend == "hw":
            ready_txt = (f"먼저 원본 READY 자세 {list(up.teleop.ROBOTS['piper'].ready_deg)}° 로 {up.teleop.SLOW_MOVE_VEL_DEG:.0f}°/s 로 옮깁니다 (원본 teleop 'r' 키와 같음) — 경로에 걸릴 것이 없는지 확인. "
                         if a.goto == "ready" else "")
            ok = H.confirm_motion([
                ready_txt + f"실제 Piper ({a.can}) 를 움직입니다. 관절 {[j + 1 for j in joints]} 를 하나씩, {'READY' if a.goto == 'ready' else '지금'} 자세에서 ±{max(amps)}° 까지, 최대 {max(speeds)}°/s.",
                "주변에 사람·물건이 없고, 비상정지·전원 스위치가 손 닿는 곳에 있는지 확인하세요.",
                f"손목 보정: {a.comp}.  멈춤 조건: |실제−명령| > {a.abort_err_deg}° 또는 모터 오류, Ctrl+C.",
            ], input_fn=input_fn)
            if not ok:
                raise SystemExit("취소함 — 아무 명령도 보내지 않음")
        arm.connect()
        if a.backend == "dry":
            q_start = np.deg2rad(up.teleop.ROBOTS["piper"].ready_deg) if a.start_deg is None else np.deg2rad([float(s) for s in a.start_deg.split(",")])
            arm.start(initial_q=q_start)
        else:
            arm.start()                                     # 원본: 지금 관절각에서 시작 (움직이지 않음)
        time.sleep(0.2)
        q0 = arm.q_cmd

    if a.goto == "ready":
        q_ready = np.clip(np.deg2rad(up.teleop.ROBOTS["piper"].ready_deg), jmin, jmax)
        print(f"READY 로 이동: {np.round(np.degrees(q0), 1)} → {np.round(np.degrees(q_ready), 1)} (°)")
        try:
            run_segments(arm, [dict(kind="goto", joint=-1, tag="ready", target=q_ready, vel_deg=float(up.teleop.SLOW_MOVE_VEL_DEG), dwell=1.0)],
                         wait, read_meas, faults, a.abort_err_deg, log=True, id_offset=-1000)
        except (Abort, KeyboardInterrupt) as e:
            arm.hold()
            if a.backend in ("dry", "hw"):
                time.sleep(0.3)
                arm.stop()
            raise SystemExit(f"READY 이동 중 정지: {e}")
        q0 = arm.q_cmd

    segs = plan(q0, joints, amps, speeds, a.dwell, a.cycles)
    bad = check_plan(q0, segs, jmin, jmax)
    if bad:
        if a.backend in ("dry", "hw"):
            arm.stop()
        raise SystemExit("시작 자세가 한계에 가까워 측정하지 않음:\n  " + "\n  ".join(bad[:5]) +
                         ("\n  → 팔이 접힌 휴식 자세라면 --goto ready 로 원본 READY 자세에서 재세요." if a.goto == "none" else ""))
    meta.update(q0_deg=np.degrees(q0), n_segments=len(segs), est_duration_s=float(sum(np.radians(2 * max(amps)) / np.radians(s["vel_deg"]) + s["dwell"] for s in segs)))
    print(f"시작 자세 (°): {np.round(np.degrees(q0), 2)}  구간 {len(segs)} 개, 약 {meta['est_duration_s']:.0f} s")

    reason = "done"
    t0 = time.time()
    try:
        run_segments(arm, segs, wait, read_meas, faults, a.abort_err_deg, log=True)
    except Abort as e:
        reason = "abort: " + str(e)
        print("!!! " + reason)
        arm.hold()
    except KeyboardInterrupt:
        reason = "abort: Ctrl+C"
        print("!!! Ctrl+C — 정지")
        arm.hold()
    finally:
        if a.backend in ("dry", "hw"):
            time.sleep(0.3)
            arm.stop()                                       # 원본 stop: 명령 전송만 중단, 모터 enable 유지
    meta.update(reason=reason, wall_s=time.time() - t0, timing=arm.timing_summary(), comp_summary=comp.summary() if comp is not None else None)
    L = arm.log_arrays()
    seg_rows = np.array(arm.seg_rows, int)
    n = min(len(seg_rows), len(L["t"]))
    seg_tab = dict(seg_kind=np.array([s["kind"] for s in segs]), seg_joint=np.array([s["joint"] for s in segs]), seg_tag=np.array([s["tag"] for s in segs]),
                   seg_amp=np.array([s["amp_deg"] for s in segs]), seg_vel=np.array([s["vel_deg"] for s in segs]), seg_cycle=np.array([s["cycle"] for s in segs]),
                   seg_target=np.array([s["target"] for s in segs]))
    H.save_record(a.out, meta, t=L["t"][:n], gap=L["gap"][:n], q_cmd=L["q_cmd"][:n], q_send=L["q_send"][:n], q_meas=L["q_meas"][:n], seg=seg_rows[:n], **seg_tab)
    print(f"저장: {a.out}  ({n} 주기, {reason})")
    return 0 if reason == "done" else 2


if __name__ == "__main__":
    sys.exit(main())
