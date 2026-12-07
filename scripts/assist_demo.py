"""
교시 보조를 이어 붙인 UTTER 시뮬레이션을 창 없이 돌려 기록한다 (teleop.py --demo utter 와 같은 경로: 가짜 조작자 → teleop → 시뮬레이션)

    MUJOCO_GL=egl ~/teleop_env/bin/python scripts/assist_demo.py --assist --hand-noise 0 --out outputs/assist_demo/run.npz
    MUJOCO_GL=egl ~/teleop_env/bin/python scripts/assist_demo.py --assist --hand-noise 0 --video outputs/assist_demo/run.mp4

    --assist           교시 보조 켬 (부품 읽기 → 명령 융합)
    --hand-noise SEED  가짜 조작자의 손 자세에 실제 손 추정 오차를 더함
    --jobs N           끼울 다리 수 (기본 1. 다리 하나에 시뮬레이션 시간 약 2 분)

여기서 나오는 수치는 이어 붙인 것이 도는지를 보는 것이다. 직접 만든 시뮬레이션이므로 방법의 평가로 쓰지 않는다 (sim_assist.py 의 설명).
카메라를 쓰는 실행은 한 번에 10 개까지만 병렬로 돌린다.
"""

import argparse
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

import sim_assist            # noqa: E402
import sim_mujoco as SM      # noqa: E402
import sim_utter as U        # noqa: E402
import teleop                # noqa: E402


def build(extra, jobs, offset="off"):
    """teleop.main 의 인자 처리를 그대로 거쳐 DualTeleop + 가짜 조작자 + 시뮬레이션을 만든다 (teleop.run_demo 와 같은 준비, 창만 없음)"""

    cap, argv, orig = {}, sys.argv, teleop.run_demo
    sys.argv, teleop.run_demo = ["teleop.py", "--demo", "utter", *extra], lambda args, tracker: cap.update(args=args, op=tracker)
    try:
        teleop.main()
    finally:
        sys.argv, teleop.run_demo = argv, orig
    args, op = cap["args"], cap["op"]
    op.realtime, op.n_jobs = False, jobs
    args.sim, args.dry_run = False, True
    if args.base_sep is None and args.right_base is None:
        args.base_sep = teleop.SIM_BASE_SEP
    d = teleop.DualTeleop(args, tracker=op)
    ready = {a.side: np.deg2rad(a.spec.ready_deg) for a in d.arms}
    for a in d.arms:
        a.arm._q_cmd, a.arm._q_target = ready[a.side].copy(), ready[a.side].copy()
    d.sim = SM.InlineSim([(a.side, a.K, a.spec.tcp_offset) for a in d.arms], d.base_T, ready, frame_dt=op.dt, scene="utter")
    op.feedback = d.sim.snapshot
    helper = sim_assist.SimAssist(d, op, d.sim.sim, assist=args.assist, mode=args.assist_mode, noise_seed=args.hand_noise, offset=offset)
    return d, op, helper


def truth(s, op, d):
    """참값으로 본 지금 상태: 다루는 다리의 끝이 소켓 축에서 벗어난 양 (mm), 기울기 (deg), 축 방향 남은 거리 (mm), TCP 가 다리 축에서 벗어난 양 (mm), 툴 축과 다리 축의 각 (deg)"""

    if op.job >= op.n_jobs:
        return [np.nan] * 5
    leg, side = U.LEGS[op.job], U.LEG_SIDE[op.job]
    L, S = s["legs"][leg], s["sockets"][leg]
    e = L["tip"] - S["engage"]
    ax = float(e @ S["axis"])
    tcp, z = s["tcp"][side], s["tool_R"][side][:, 2]
    r = tcp - L["near"]
    return [float(np.linalg.norm(e - ax * S["axis"]) * 1e3), float(np.degrees(np.arccos(np.clip(L["axis"] @ S["axis"], -1, 1)))), ax * 1e3,
            float(np.linalg.norm(r - (r @ L["axis"]) * L["axis"]) * 1e3), float(np.degrees(np.arccos(np.clip(abs(z @ L["axis"]), 0, 1))))]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--assist", action="store_true")
    ap.add_argument("--assist-mode", default="split")
    ap.add_argument("--hand-noise", type=int, default=None)
    ap.add_argument("--jobs", type=int, default=1)
    ap.add_argument("--offset", choices=["off", "track", "freeze"], default="off", help="명령 자세와 측정 자세의 차이를 다루는 방식 (assist.Assist 의 offset)")
    ap.add_argument("--seconds", type=float, default=200.0)
    ap.add_argument("--out", default=None, help="기록 (npz)")
    ap.add_argument("--video", default=None, help="영상 (mp4)")
    ap.add_argument("--video-step", type=int, default=3, help="몇 프레임마다 한 장 (30 Hz 기준). 3 이면 4 배속")
    a = ap.parse_args()

    extra = ["--assist-mode", a.assist_mode] + (["--assist"] if a.assist else []) + (["--hand-noise", str(a.hand_noise)] if a.hand_noise is not None else [])
    d, op, helper = build(extra, a.jobs, a.offset)
    rec = None
    if a.video:
        from assist_video import Recorder
        rec = Recorder(a.video, d, op, helper, fps=30)

    rows, phases, t0, shown = [], [], time.time(), 0
    names = [x.side for x in d.arms]
    for n in range(1, int(a.seconds * 30)):
        _, st = op.read()
        d.prestep(st)
        if n == 15:
            for arm in d.arms:
                arm.engage(st[arm.side])
        helper.tick(n, st)
        for arm in d.arms:
            arm.step(st[arm.side])
            for _ in range(3):
                arm.arm._advance()
        d.update_sim()
        s = d.sim.snapshot()
        side = U.LEG_SIDE[min(op.job, op.n_jobs - 1)]
        info = helper.assist.info[side] if helper.assist is not None else {}
        rows.append([n / 30.0, op.job, len(phases), *truth(s, op, d), info.get("p", 0.0), info.get("prior", 0.0), info.get("aim", 0.0),
                     info.get("moved_mm", 0.0), info.get("moved_deg", 0.0), len(s["engaged"]), max(s["turns"].values()),
                     float(d.arms[names.index(side)].engaged)])
        if not phases or phases[-1][1] != op.phase:
            phases.append((n / 30.0, op.phase, info.get("label", "")))
        for t, part, ph in op.log[shown:]:
            print(f"  {t:6.1f} s  {part:5s} {ph:13s} {helper.assist.text(side) if helper.assist is not None else ''}", flush=True)
        shown = len(op.log)
        if rec is not None and n % a.video_step == 0:
            rec.frame(n / 30.0, rows[-1][3:8])
        if op.job >= op.n_jobs or not all(arm.engaged for arm in d.arms if n > 15):
            break
    if rec is not None:
        rec.close()

    R = np.array(rows)
    chk = U.check(d.sim.sim)["legs"]
    print(f"\n끝: 시뮬레이션 {n / 30:.1f} s, 걸린 시간 {time.time() - t0:.0f} s.  추종 유지: {[bool(arm.engaged) for arm in d.arms]}")
    for i in range(a.jobs):
        v = chk[U.LEGS[i]]
        print(f"  {U.LEGS[i]}: {'조임 완료' if v['ok'] else '미완성'} — {v['turns']:.2f} 바퀴, 옆 {v['xy_mm']:.1f} mm, 기울기 {v['tilt_deg']:.1f} deg, 깊이 오차 {v['depth_mm']:.1f} mm")
    ph = np.array([p[1] for p in phases])[np.minimum(R[:, 2].astype(int) - 1, len(phases) - 1)]
    for name, sel, cols in (("집기 직전 (onto): TCP 가 다리 축에서 벗어난 양 mm / 툴 축과 다리 축의 각 deg", ph == "onto", (6, 7)),
                            ("맞추기 (approach): 다리 끝이 소켓 축에서 벗어난 양 mm / 기울기 deg", ph == "approach", (3, 4)),
                            ("조이기 (spin): 다리 끝이 소켓 축에서 벗어난 양 mm / 기울기 deg", ph == "spin", (3, 4))):
        if sel.sum():
            x, y = R[sel, cols[0]], R[sel, cols[1]]
            print(f"  {name}: 중앙값 {np.median(x):.1f} / {np.median(y):.1f},  95 % 값 {np.percentile(x, 95):.1f} / {np.percentile(y, 95):.1f}   ({sel.sum() / 30:.1f} s)")
    if helper.assist is not None and helper.reads:
        rd = np.array([(r[2], r[3], r[4]) for r in helper.reads])
        for k in (1, 2):
            m = rd[:, 0] == k
            if m.sum():
                print(f"  부품 읽기 ({k} 시점, {m.sum()} 번): 방향 오차 중앙값 {np.median(rd[m, 1]):.2f} deg (95 %: {np.percentile(rd[m, 1], 95):.2f}), "
                      f"옆 위치 {np.median(rd[m, 2]):.2f} mm (95 %: {np.percentile(rd[m, 2], 95):.2f})   ← 시뮬레이션 카메라 (잡음 · 보정 오차 없음)")
        on = R[:, 8] > 0.5
        print(f"  보조가 걸린 시간 (p > 0.5): {on.sum() / 30:.1f} s / {len(R) / 30:.1f} s.  그동안 고친 양 중앙값 {np.median(R[on, 11]) if on.any() else 0:.1f} mm, {np.median(R[on, 12]) if on.any() else 0:.1f} deg")
    if a.out:
        os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
        np.savez(a.out, rows=R, cols=np.array(["t", "job", "phase_i", "tip_lat_mm", "tilt_deg", "axial_mm", "tcp_lat_mm", "tool_tilt_deg", "p", "prior", "aim",
                                               "moved_mm", "moved_deg", "n_engaged", "turns", "following"]),
                 phases=np.array([(f"{t:.2f}", p, lb) for t, p, lb in phases]), reads=np.array([(r[0], r[2], r[3], r[4]) for r in helper.reads] or np.zeros((0, 4))),
                 read_names=np.array([r[1] for r in helper.reads]), ok=np.array([chk[U.LEGS[i]]["ok"] for i in range(a.jobs)]))


if __name__ == "__main__":
    main()
