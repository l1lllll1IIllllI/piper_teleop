"""
녹화를 교시 프로그램에 그대로 넣어 로봇 목표가 어떻게 나오는지 본다 (카메라와 로봇 없이, dry-run)

    ~/teleop_env/bin/python benchmarks/replay_teleop.py teleop_logs/rgbd_<...> arm full twist

회전 모드마다: 녹화의 손 추정 → Mapping → IK → 명령 관절각까지 실제 코드로 돌리고, 왼팔과 오른팔의 툴 축을 기록한다.
    axis_jitter_deg   명령 툴 축과 그것을 0.5 초 창으로 평활한 것 사이 각도의 RMS (프레임 사이 흔들림)
    pitch_range_deg   툴 축 내림각 (수평 0, 수직 아래 90) 의 최소~최대 → 접근 방향을 얼마나 바꿀 수 있었나
    ignored_pct       목표가 버려진 프레임 비율 (도달 불가, 작업 공간 밖 등)
    tilt_limit_pct    요청한 툴 방향을 로봇이 6 deg 넘게 못 따라간 프레임 비율
정답이 없으므로 "의도한 방향과 같은가" 는 알 수 없다.
"""

import json
import sys

import numpy as np

sys.path.insert(0, ".")
import piper_kin as K                           # noqa: E402
import teleop                                   # noqa: E402
from human_tracker import HumanTracker          # noqa: E402
from rgbd_io import ReplaySource                # noqa: E402


def make(tracker, rot):
    argv, sys.argv = sys.argv, ["teleop.py", "--dry-run", "--rot", rot, "--no-arm-collision"]
    cap = {}

    class Stop(Exception):
        pass

    def fake(args, tracker=None):
        cap["args"] = args
        raise Stop

    orig, teleop.DualTeleop = teleop.DualTeleop, fake
    try:
        teleop.main()
    except Stop:
        pass
    finally:
        teleop.DualTeleop, sys.argv = orig, argv
    return teleop.DualTeleop(cap["args"], tracker=tracker)


def smooth(D, t, win=0.5):
    out = np.full_like(D, np.nan)
    for i in range(len(D)):
        m = np.abs(t - t[i]) <= win / 2
        v = D[m].mean(axis=0)
        out[i] = v / np.linalg.norm(v)
    return out


def run(rec, rot):
    tr = HumanTracker(source=ReplaySource(rec))
    d = make(tr, rot)
    ready = np.deg2rad(teleop.ROBOTS["piper"].ready_deg)
    for a in d.arms:
        a.arm._q_cmd, a.arm._q_target = ready.copy(), ready.copy()
    log = {a.side: dict(t=[], z=[], p=[], ignored=[], tilt=[], src=[]) for a in d.arms}
    t_prev = None
    while True:
        fr = tr.grab()
        if fr is None:
            break
        _, states = tr.process(fr)
        d.prestep(states)
        n_sub = 3 if t_prev is None else int(np.clip(round((fr.t - t_prev) / 0.01), 1, 20))
        t_prev = fr.t
        for a in d.arms:
            st = states[a.side]
            if not a.engaged:
                a.engage(st)
            q_before = a.arm.q_target.copy()
            a.step(st)
            for _ in range(n_sub):
                a.arm._advance()
            if a.engaged:
                T = K.fk(a.arm.q_cmd, 0.13)
                L = log[a.side]
                L["t"].append(fr.t); L["z"].append(T[:3, 2]); L["p"].append(T[:3, 3])
                L["ignored"].append("무시" in a.warn or "불가" in a.warn)
                L["tilt"].append(a.tool_tilt_short > teleop.TOOL_TILT_WARN_DEG)
                L["src"].append(st.extra.get("forearm_src", ""))
    tr.close()

    out = {}
    for side, L in log.items():
        if len(L["t"]) < 10:
            out[side] = None
            continue
        t = np.array(L["t"]); Z = np.array(L["z"])
        res = np.degrees(np.arccos(np.clip(np.sum(Z * smooth(Z, t), axis=1), -1, 1)))
        pitch = np.degrees(np.arctan2(-Z[:, 2], np.hypot(Z[:, 0], Z[:, 1])))
        P = np.array(L["p"])
        out[side] = dict(frames=len(t), axis_jitter_deg=float(np.sqrt(np.mean(res ** 2))),
                         axis_jitter_p95=float(np.percentile(res, 95)),
                         pitch_range_deg=[float(pitch.min()), float(pitch.max())],
                         ignored_pct=float(100 * np.mean(L["ignored"])), tilt_limit_pct=float(100 * np.mean(L["tilt"])),
                         forearm_depth_pct=float(100 * np.mean([s == "depth" for s in L["src"]])),
                         tcp_range_cm=[float(v) for v in (P.max(axis=0) - P.min(axis=0)) * 100])
    return out


if __name__ == "__main__":
    rec, modes = sys.argv[1], sys.argv[2:] or ["arm", "full", "twist"]
    res = {m: run(rec, m) for m in modes}
    json.dump(res, open(f"{rec.rstrip('/')}/replay_teleop.json", "w"), indent=1)
    print("\n모드   팔     툴 축 흔들림 RMS / 95%   내림각 범위        목표 버림   방향 한계   아래팔 Depth 사용")
    for m in modes:
        for side in ("left", "right"):
            r = res[m][side]
            if r is None:
                print(f"{m:6s} {side:5s}  (추종 구간 없음)")
                continue
            print("%-6s %-5s   %5.1f / %5.1f deg        %+4.0f ~ %+4.0f deg     %4.1f %%     %4.1f %%      %4.0f %%" % (
                m, side, r["axis_jitter_deg"], r["axis_jitter_p95"], *r["pitch_range_deg"], r["ignored_pct"],
                r["tilt_limit_pct"], r["forearm_depth_pct"]))
