"""실제 사람 조종 기록에서 '손을 뻗어 멈추는 동작' (reach) 을 잘라 낸다 (exp007, 2026-11-16).

입력: hw_measure/teleop_logged.py 가 남긴 npz (원본 piper_teleop 을 RealSense + MediaPipe 로 실제 사람이 조종한 기록, PiPER 100 Hz q_cmd).
q_cmd 를 원본 piper_kin (DH) 로 TCP 위치로 바꾸고 30 Hz 로 다시 표본화 → 속도로 움직임 구간을 나눈다.
camera 매핑 (기본) 은 TCP 이동 = 손 이동 × gain (PRISM, 느리면 작아짐) 이므로, 이 궤적은 '사람 손 → 원본 teleop (추적기·필터·IK·속도 제한)' 을 거친
로봇 쪽 움직임이다. 즉 사람 손 그 자체는 아니고, 실제 사람의 속도·멈칫거림·떨림 + 실제 추적기 잡음이 들어간 명령 궤적이다.

구간: 속도 > V_ON 에서 시작, V_OFF 아래로 HOLD_S 동안 머물면 끝. 순 이동 ≥ MIN_DISP. 끝 뒤 TAIL_S 를 붙여 멈춘 뒤의 떨림까지 담는다.
저장: 구간마다 궤적 (끝점 기준 상대 위치, m, 30 Hz) + 메타.

    python extract_human_reaches.py <npz ...> --out results/exp007/human_reaches_teleop_v1.npz
"""
import argparse
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, ROOT)

FPS = 30.0
V_ON, V_OFF = 0.015, 0.005       # m/s
HOLD_S, TAIL_S, PRE_S = 0.4, 1.0, 0.2
MIN_DISP, MIN_DUR = 0.030, 0.4   # m, s
TCP = 0.13


def tcp_traj(K, t, q):
    """100 Hz q → 30 Hz TCP 위치 (base 좌표)."""
    P = np.array([K.fk(qi, TCP)[:3, 3] for qi in q])
    tt = np.arange(t[0], t[-1], 1.0 / FPS)
    return tt, np.stack([np.interp(tt, t, P[:, i]) for i in range(3)], 1)


def segments(p):
    v = np.r_[0.0, np.linalg.norm(np.diff(p, axis=0), axis=1) * FPS]
    k = 3
    v = np.convolve(v, np.ones(k) / k, mode="same")
    hold, tail, pre = int(HOLD_S * FPS), int(TAIL_S * FPS), int(PRE_S * FPS)
    out, i, n = [], 0, len(p)
    while i < n:
        if v[i] <= V_ON:
            i += 1
            continue
        s = i
        j, quiet = i, 0
        while j < n and quiet < hold:
            quiet = quiet + 1 if v[j] < V_OFF else 0
            j += 1
        e = j - quiet                                  # 멈춘 순간
        if j >= n and quiet < hold:                    # 기록 끝까지 안 멈춤
            break
        a, b = max(s - pre, 0), min(e + tail, n)
        end = p[e:min(e + hold, n)].mean(0)
        if np.linalg.norm(p[a] - end) >= MIN_DISP and (e - s) / FPS >= MIN_DUR:
            out.append((a, s, e, b))
        i = j
    return out, v


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("npz", nargs="+")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    from casil.teleop_sim.upstream import load
    K = load().piper_kin
    trajs, meta = [], []
    for f in a.npz:
        z = np.load(f, allow_pickle=True)
        key = [k[:-2] for k in z.files if k.endswith("_t")][0]
        t, q = z[key + "_t"], z[key + "_q_cmd"]
        tt, p = tcp_traj(K, t, q)
        segs, v = segments(p)
        for a_, s, e, b in segs:
            end = p[e:min(e + int(HOLD_S * FPS), len(p))].mean(0)
            tr = p[a_:b] - end
            trajs.append(tr)
            seg_v = v[s:e]
            meta.append(dict(src=os.path.basename(f), t0=float(tt[a_] - tt[0]), n=int(b - a_), i_start=int(s - a_), i_stop=int(e - a_),
                             disp_mm=float(1000 * np.linalg.norm(tr[0])), dz_mm=float(-1000 * tr[0, 2]),
                             dur_s=float((e - s) / FPS), v_peak_mm_s=float(1000 * seg_v.max()), v_mean_mm_s=float(1000 * seg_v.mean()),
                             jitter_after_mm=float(1000 * np.sqrt(np.mean(np.sum(tr[e - a_:] ** 2, 1))))))
        print(f"{os.path.basename(f)}: {len(tt) / FPS:.0f} s, 구간 {len(segs)} 개")
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    np.savez(a.out, trajs=np.array(trajs, dtype=object), meta=json.dumps(meta, ensure_ascii=False))
    M = meta
    q = lambda k: np.percentile([m[k] for m in M], [10, 50, 90]).round(1).tolist()
    print(json.dumps(dict(n=len(M), disp_mm=q("disp_mm"), dur_s=q("dur_s"), v_peak_mm_s=q("v_peak_mm_s"), jitter_after_mm=q("jitter_after_mm"),
                          down=int(sum(m["dz_mm"] > 0 for m in M))), ensure_ascii=False))
    print("저장:", a.out)


if __name__ == "__main__":
    main()
