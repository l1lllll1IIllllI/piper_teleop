"""
녹화에서 "접근 방향" 으로 쓸 수 있는 신호들의 안정성 비교 (카메라와 로봇 없이)

    ~/teleop_env/bin/python benchmarks/analyze_direction_signals.py teleop_logs/rgbd_<...>

비교하는 방향 신호 (모두 body frame 의 단위벡터)
    hand_axis      손가락 방향 (손바닥 Landmark 로 만든 R_hand 의 첫째 축, 필터 후)
    palm_normal    손바닥 법선 (R_hand 의 셋째 축, 필터 후)
    forearm_depth  팔꿈치 → 손목 (Pose 2D 점을 Depth 로 올린 3D 점, 필터 후)
    forearm_world  팔꿈치 → 손목 (MediaPipe Pose 의 world landmark, 필터 없음)

정답 (Ground Truth) 이 없으므로 정확도는 알 수 없다. 재는 것은 떨림이다:
    jitter = 각 신호와, 그 신호를 0.5 초 창으로 평활한 것 사이의 각도 (deg) 의 RMS
    → 사람이 의도한 느린 움직임은 빠지고 프레임 사이의 흔들림만 남는다. 빠른 동작 구간에서는 실제 움직임도 섞인다.
"""

import json
import sys

import numpy as np

sys.path.insert(0, ".")
from human_tracker import HumanTracker          # noqa: E402
from rgbd_io import ReplaySource                # noqa: E402


def unit(v):
    n = np.linalg.norm(v)
    return v / n if n > 1e-9 else None


def smooth_dirs(D, t, win=0.5):
    out = np.full_like(D, np.nan)
    for i in range(len(D)):
        m = (np.abs(t - t[i]) <= win / 2) & np.isfinite(D[:, 0])
        if m.sum() >= 3 and np.isfinite(D[i, 0]):
            out[i] = unit(D[m].mean(axis=0))
    return out


def ang(a, b):
    return np.degrees(np.arccos(np.clip(np.sum(a * b, axis=1), -1.0, 1.0)))


def main():
    rec = sys.argv[1]
    src = ReplaySource(rec)
    tr = HumanTracker(source=src)
    names = ["hand_axis", "palm_normal", "forearm_depth", "forearm_world"]
    data = {s: {n: [] for n in names} for s in tr.sides}
    extra = {s: dict(t=[], palm=[], grip=[], jump=[], reset=[], valid=[]) for s in tr.sides}

    while True:
        fr = tr.grab()
        if fr is None:
            break
        _, states = tr.process(fr)
        for s in tr.sides:
            st = states[s]
            nan = np.full(3, np.nan)
            ok = bool(st.hand_valid)
            data[s]["hand_axis"].append(st.R_hand[:, 0] if ok else nan)
            data[s]["palm_normal"].append(st.R_hand[:, 2] if ok else nan)
            fd = unit(st.wrist - st.elbow) if getattr(st, "arm_valid", False) and st.wrist is not None else None
            data[s]["forearm_depth"].append(fd if fd is not None else nan)
            fw = tr.s[s].forearm_cam
            data[s]["forearm_world"].append(tr.C @ fw if fw is not None else nan)
            e = extra[s]
            e["t"].append(fr.t)
            e["palm"].append(st.palm if ok else nan)
            e["grip"].append(st.grip_ratio if ok else np.nan)
            e["jump"].append(bool(st.extra.get("rot_jump")))
            e["reset"].append(bool(st.extra.get("rot_reset")))
            e["valid"].append(ok)
    tr.close()

    out = {}
    for s in tr.sides:
        t = np.array(extra[s]["t"]); t -= t[0]
        palm = np.array(extra[s]["palm"], dtype=float)
        sig = {n: np.array(data[s][n], dtype=float) for n in names}
        res = {n: ang(sig[n], smooth_dirs(sig[n], t)) for n in names}
        speed = np.r_[0, np.linalg.norm(np.diff(palm, axis=0), axis=1) / np.maximum(np.diff(t), 1e-3)]
        # 손바닥 법선이 위 (+Z) 를 향하는 정도: +1 손바닥이 위, −1 아래
        up = sig["palm_normal"][:, 2]
        rows = []
        for a in np.arange(0, t[-1], 5.0):
            m = (t >= a) & (t < a + 5.0)
            row = dict(t0=float(a), valid_pct=float(100 * np.mean(np.array(extra[s]["valid"])[m])),
                       palm_speed_cm_s=float(np.nanmedian(speed[m]) * 100),
                       jumps=int(np.sum(np.array(extra[s]["jump"])[m])), resets=int(np.sum(np.array(extra[s]["reset"])[m])),
                       palm_up_min=float(np.nanmin(up[m])) if np.isfinite(up[m]).any() else None,
                       palm_up_max=float(np.nanmax(up[m])) if np.isfinite(up[m]).any() else None,
                       forearm_down_deg=None)
            fz = sig["forearm_depth"][m][:, 2]
            if np.isfinite(fz).any():
                row["forearm_down_deg"] = [float(np.degrees(np.arcsin(-np.nanmax(fz)))), float(np.degrees(np.arcsin(-np.nanmin(fz))))]
            for n in names:
                r = res[n][m]
                r = r[np.isfinite(r)]
                row[n] = dict(avail_pct=float(100 * np.mean(np.isfinite(sig[n][m][:, 0]))),
                              jitter_rms=float(np.sqrt(np.mean(r ** 2))) if len(r) else None)
            rows.append(row)
        out[s] = rows

    json.dump(out, open(f"{rec.rstrip('/')}/direction_signals.json", "w"), indent=1)
    for s in tr.sides:
        print(f"\n[{s}]  5 초 구간마다. jitter = 0.5 초 평활 대비 흔들림 RMS (deg), 괄호 = 신호가 나온 비율 %")
        print("  t   속도cm/s  hand_axis   palm_normal  forearm_depth forearm_world  jump/reset  손바닥위(-1~1)  아래팔 내림각")
        for r in out[s]:
            f = lambda n: ("%5.1f(%3.0f)" % (r[n]["jitter_rms"], r[n]["avail_pct"])) if r[n]["jitter_rms"] is not None else "   - (%3.0f)" % r[n]["avail_pct"]
            pu = "%+.1f~%+.1f" % (r["palm_up_min"], r["palm_up_max"]) if r["palm_up_min"] is not None else "   -   "
            fd = "%+3.0f~%+3.0f" % tuple(r["forearm_down_deg"]) if r["forearm_down_deg"] else "   -  "
            print("  %2.0f   %5.1f   %s  %s   %s   %s    %2d/%d      %s     %s" % (
                r["t0"], r["palm_speed_cm_s"], f("hand_axis"), f("palm_normal"), f("forearm_depth"), f("forearm_world"),
                r["jumps"], r["resets"], pu, fd))


if __name__ == "__main__":
    main()
