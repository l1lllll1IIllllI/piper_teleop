"""diag_final_tighten.py 기록 분석: seat 이후 잡은 구간(스트로크)별로 무엇이 조임을 막는지.

에피소드별: seat 도달 시각, 잠금/해제 횟수, 최종 상태. seat 이후 스트로크별: 손 yaw 명령 변화, 툴 회전 Δψ, 다리 회전 Δφ, 미끄러짐,
최대 seat 토크, 손가락 토크 최대, 쥐는 힘, 마찰 한계 추정(μ·N·r), 손목(joint6) 추종 오차·서보 토크, 축력.
사용: analyze_final_tighten.py <dir> [--mode policy|expert] [--detail seed ...] [--json out.json]
"""
import argparse
import glob
import json
import os

import numpy as np

MU_PAD, LEG_R = 1.0, 0.02        # 패드 마찰계수(max(패드 1.0, 다리 0.6)), 다리 반지름 — scene 모델 값


def load(path):
    z = np.load(path, allow_pickle=False)
    cols = [str(c) for c in z["cols"]]
    R, F = z["rows"], z["frames"]
    return {c: R[:, i] for i, c in enumerate(cols)}, F


def segments(mask):
    out, i, n = [], 0, len(mask)
    while i < n:
        j = i
        while j < n and mask[j] == mask[i]:
            j += 1
        out.append((i, j, bool(mask[i])))
        i = j
    return out


def episode(path):
    D, F = load(path)
    t = D["t"]
    gate = np.interp(t, F[:, 0], F[:, 3]) > 0.5
    ycmd = np.interp(t, F[:, 0], F[:, 1])
    ccmd = np.interp(t, F[:, 0], F[:, 2]) > 0.5
    seated, locked = D["seated"] > 0.5, D["locked"] > 0.5
    lk = np.diff(locked.astype(int))
    i_seat = int(np.argmax(seated)) if seated.any() else None
    ev = dict(t_seat=None if i_seat is None else float(t[i_seat]), n_lock=int((lk > 0).sum()), n_unlock=int((lk < 0).sum()),
              t_lock=[float(x) for x in t[1:][lk > 0]], t_unlock=[float(x) for x in t[1:][lk < 0]],
              end_locked=bool(locked[-1]), end_seated=bool(seated[-1]), t_end=float(t[-1]),
              max_tau_seat=float(D["tau_seat"].max()), top_moved_mm=float(D["top_moved_mm"][-1]),
              max_turns=float(D["turns"].max()), end_turns=float(D["turns"][-1]))
    # 해제 순간: 손이 잡고 있었나, 손가락 토크(양수 = 조이는 방향)
    ev["unlock_ctx"] = [dict(t=float(t[k + 1]), gate_closed=bool(gate[k + 1]), cmd_closed=bool(ccmd[k + 1]),
                             tau_fing=float(D["tau_fing"][max(0, k - 2):k + 2].min()), tau_lock=float(D["tau_thread"][max(0, k - 2):k + 2].max()),
                             squeeze=float(D["squeeze"][k])) for k in np.where(lk < 0)[0]]
    strokes = []
    for i, j, cl in segments(gate):
        if not cl or j - i < 5:
            continue
        s = slice(i, j)
        nearseat = (D["turns"][s].max() >= 1.80) or seated[s].any() or locked[s].any()
        if not nearseat:
            continue
        k = i + int(np.argmax(D["tau_seat"][s]))
        strokes.append(dict(
            t0=float(t[i]), dur=float(t[j - 1] - t[i]), turns0=float(D["turns"][i]), turns1=float(D["turns"][j - 1]),
            dyaw_cmd=float(np.degrees(ycmd[j - 1] - ycmd[i])), dpsi=float(np.degrees(D["psi_tool"][j - 1] - D["psi_tool"][i])),
            dphi=float(np.degrees(np.nan_to_num(D["phi"][j - 1] - D["phi"][i]))),
            max_tau_seat=float(D["tau_seat"][s].max()), max_tau_fing=float(D["tau_fing"][s].max()), tau_fing_at=float(D["tau_fing"][k]),
            squeeze_at=float(D["squeeze"][k]), cap_at=float(MU_PAD * D["squeeze"][k] * LEG_R),
            qerr6_max=float(np.degrees(np.abs(D["qerr6"][s]).max())), act6_max=float(np.abs(D["act6"][s]).max()),
            f_ax_max=float(np.abs(D["f_ax"][s]).max()), fric_at=float(D["frictionloss"][k]), locked=bool(locked[s].any())))
    ev["post_seat_strokes"] = strokes
    return ev


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("dir")
    ap.add_argument("--mode", default="policy")
    ap.add_argument("--detail", type=int, nargs="*", default=[])
    ap.add_argument("--json")
    a = ap.parse_args()
    out = {}
    for p in sorted(glob.glob(os.path.join(a.dir, f"{a.mode}_*.npz"))):
        sd = int(os.path.basename(p).split("_")[1].split(".")[0])
        res = json.load(open(p[:-4] + ".json", encoding="utf-8"))["result"]
        ev = episode(p)
        ev["success"], ev["tight"], ev["damaged"] = res["success"], res["tight"], res["damaged"]
        ev["top_moved_mm"] = res["top_moved_mm"]          # 평가와 같은 기준(초기화 때의 구멍 위치)
        out[sd] = ev
        st = ev["post_seat_strokes"]
        f = lambda v: "  -  " if v is None else f"{v:5.1f}"
        print(f"{sd} ok={int(ev['success'])} tight={int(ev['tight'])} dmg={int(ev['damaged'])} t_seat={f(ev['t_seat'])} t_end={ev['t_end']:5.1f} "
              f"lock/unlock={ev['n_lock']}/{ev['n_unlock']} maxτseat={ev['max_tau_seat']:.3f} top={ev['top_moved_mm']:.1f}mm "
              f"nearseat strokes={len(st)} " + (f"medΔψ={np.median([s['dpsi'] for s in st]):.1f}° medΔφ={np.median([s['dphi'] for s in st]):.1f}° "
                                              f"med cmd={np.median([s['dyaw_cmd'] for s in st]):.1f}° maxτfing={max(s['max_tau_fing'] for s in st):.3f}" if st else ""))
        if sd in a.detail:
            for u in ev["unlock_ctx"]:
                print("    unlock", {k: (round(v, 3) if isinstance(v, float) else v) for k, v in u.items()})
            for s in st:
                print("    ", " ".join(f"{k}={v:.3f}" if isinstance(v, float) else f"{k}={v}" for k, v in s.items()))
    if a.json:
        with open(a.json, "w", encoding="utf-8") as f:
            json.dump(out, f, ensure_ascii=False, indent=1)
