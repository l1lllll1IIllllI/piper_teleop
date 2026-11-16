"""실시간 자리 (rt_hooks) 의 시간 측정 — 실기 기구학 (원본 piper_kin, 실제 DH) · dry-run (CAN 없음, 하드웨어 명령 없음) (exp007, 2026-11-15).

구성: 원본 PiperArm 을 상속한 HookedPiperArm 두 대 (100 Hz 스레드 둘). 오른팔에 깔때기 필터 + 손목 세 관절 보정, 왼팔은 자리 없음.
메인 스레드 30 Hz: 원본 piper_kin.ik (DLS) 로 '다리 끝이 구멍 쪽으로 곧게 내려가는' 목표를 풀어 set_target (teleop 한 프레임의 IK 부하 흉내).
부하 (--load gil): 순수 파이썬으로 계속 도는 스레드 하나 추가 (MediaPipe·화면 그리기 등이 GIL 을 잡는 최악 쪽 흉내 — 실제 부하의 크기는 모름).
dry-run 이라 q_meas = q_cmd (서보 지연 없음) — 이 측정은 '시간' 만 본다 (꽂기 성공과 무관).

    python bench_rt_hooks.py --sec 20 --out results/exp007/rt_bench_v1.json
"""
import argparse
import json
import os
import sys
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, ROOT)

from casil.teleop_sim.funnel_filter import FunnelCommandFilter  # noqa: E402
from casil.teleop_sim.rt_hooks import HookedPiperArm  # noqa: E402
from casil.teleop_sim.servo_comp import EncoderCompensator  # noqa: E402
from casil.teleop_sim.upstream import fingerprint, load  # noqa: E402

FUNNEL = dict(rb_mm=1.0, slope=0.5, height_mm=25.0, slope_top=3.0, depth_mm=4.0, tilt_deg=6.0, wrist_w=4.0, step_frac=0.2, e_deg=12.0, gamma=0.2, cart_slide=True)
COMP_WRIST_P = dict(joints=(3, 4, 5), kp=4.0, ki=0.0, lim_deg=4.0)


def run(qp, load_kind, sec, switch_ms):
    up = load()
    K, spec = up.piper_kin, up.teleop.ROBOTS["piper"]
    tcp = spec.tcp_offset
    q0 = np.deg2rad(spec.ready_deg).astype(float)
    T0 = K.fk(q0, tcp)
    o_tip = np.array([0.0, 0.0, 0.06])                                   # 툴 z 로 60 mm 앞 다리 끝 (가정)
    s0 = T0[:3, 3] + T0[:3, :3] @ o_tip
    hole = s0 + np.array([0.004, 0.0, -0.040])                           # 옆 4 mm · 아래 40 mm
    F = FunnelCommandFilter(K, tcp, qp=qp, **FUNNEL)
    F.set_task(hole[:2], hole[2], o_tip, axis_tool=T0[:3, :3].T @ np.array([0.0, 0.0, 1.0]))
    comp = EncoderCompensator(dt=0.01, q_min=K.JOINT_MIN, q_max=K.JOINT_MAX, **COMP_WRIST_P)
    R = HookedPiperArm(can_name="dry_R", dry_run=True, cmd_filter=F, send_comp=comp)
    L = HookedPiperArm(can_name="dry_L", dry_run=True)
    old = sys.getswitchinterval()
    if switch_ms is not None:
        sys.setswitchinterval(switch_ms / 1000.0)
    stop = threading.Event()
    burn = vt = None
    track_ms = []
    if load_kind == "tracker":
        # 원본 HumanTracker (MediaPipe 손 인식 + 깊이) 를 가상 카메라 프레임으로 메인 스레드에서 매 프레임 — 실제 추적 부하에 가까운 쪽 (렌더링 포함)
        from casil.teleop_sim.virtual_realsense import R_PALM_TO_CAM, VirtualTracker
        vt = VirtualTracker(sides=("right",))
        w0 = np.array([vt.cam.cam_pos[0] - 0.75, 0.05, vt.cam.cam_pos[2] - 0.12])
    if load_kind == "gil":
        def burner():
            x = 0
            while not stop.is_set():
                for i in range(2000):
                    x = (x * 31 + i) % 1000003
        burn = threading.Thread(target=burner, daemon=True); burn.start()
    R.start(initial_q=q0); L.start(initial_q=q0)
    ik_ms, late = [], []
    t0 = time.perf_counter()
    k = 0
    q_seed = q0.copy()
    while True:
        target_t = t0 + k / 30.0
        now = time.perf_counter()
        if now < target_t:
            time.sleep(target_t - now)
        late.append(max(0.0, now - target_t))
        t = time.perf_counter() - t0
        if t > sec:
            break
        if vt is not None:
            c0 = time.perf_counter()
            vt.track(w0 + np.array([0.0, 0.02 * np.sin(t), -0.01 * t / sec]), R_PALM_TO_CAM)
            track_ms.append(1000 * (time.perf_counter() - c0))
        # 조작자: 다리 끝을 (구멍 축 위로 곧게 = 조준 오차 4 mm) 20 mm/s 로 내림, 입구 아래 6 mm 까지
        Tt = T0.copy()
        Tt[2, 3] -= min(0.020 * t, 0.046)
        c0 = time.perf_counter()
        q_ik, pe, re = K.ik(Tt, q_seed, tcp)
        ik_ms.append(1000 * (time.perf_counter() - c0))
        if pe < 0.04:
            R.set_target(q_ik); q_seed = q_ik
        L.set_target(q0)
        k += 1
    R.stop(); L.stop(); stop.set()
    sys.setswitchinterval(old)
    if vt is not None:
        vt.close()
    tip = F.tip(R.q_cmd) - hole
    S = dict(qp=qp, load=load_kind, sec=sec, switch_ms=switch_ms, right=R.timing_summary(), left=L.timing_summary(),
             main_ik_ms=dict(med=float(np.median(ik_ms)), p99=float(np.percentile(ik_ms, 99)), max=float(max(ik_ms))),
             main_late_ms_p99=float(1000 * np.percentile(late, 99)), main_late_ms_max=float(1000 * max(late)),
             filter=F.summary(), tip_end_mm=[float(1000 * v) for v in tip])
    if track_ms:
        S["track_ms"] = dict(med=float(np.median(track_ms)), p99=float(np.percentile(track_ms, 99)), max=float(max(track_ms)), frames=len(track_ms))
    return S


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--sec", type=float, default=20.0)
    ap.add_argument("--out", required=True)
    ap.add_argument("--loads", default="none,gil", help="none | gil | tracker (쉼표로 여럿)")
    ap.add_argument("--switch", default="none,1", help="파이썬 스레드 전환 간격 ms (none = 기본 5 ms)")
    a = ap.parse_args()
    if os.path.exists(a.out):
        raise SystemExit(f"이미 있음: {a.out}")
    fp = fingerprint()
    res = []
    for load_kind in a.loads.split(","):
        for switch_ms in [None if s == "none" else float(s) for s in a.switch.split(",")]:
            for qp in ("hildreth", "exact"):
                S = run(qp, load_kind, a.sec, switch_ms)
                r = S["right"]
                print(f"qp {qp:8s} load {load_kind:4s} switch {str(switch_ms):4s} | 오른팔 간격 med {r['gap_ms_med']:.2f} p99 {r['gap_ms_p99']:.2f} max {r['gap_ms_max']:.1f} ms"
                      f" >15ms {r['gap_over_15ms']} | 필터 p99 {r['ms_filter']['p99']:.2f} max {r['ms_filter']['max']:.2f} | 주기 계산 p99 {r['ms_total']['p99']:.2f}"
                      f" 예산 초과 {r['n_over_budget']} | 왼팔 간격 p99 {S['left']['gap_ms_p99']:.2f} | IK p99 {S['main_ik_ms']['p99']:.1f} ms"
                      f" | 끝 다리 끝 {S['tip_end_mm']} 이탈 {S['filter']['exit_funnel']}" + (f" | 추적 med {S['track_ms']['med']:.1f} p99 {S['track_ms']['p99']:.1f} ms" if "track_ms" in S else ""), flush=True)
                res.append(S)
    assert fingerprint() == fp
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    json.dump(dict(note="dry-run (하드웨어 명령 없음) · 원본 piper_kin · q_meas = q_cmd · 부하 'gil' 은 가정 (실제 추적기 부하 아님)",
                   upstream_fingerprint=fp, runs=res), open(a.out, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print("saved", a.out)
