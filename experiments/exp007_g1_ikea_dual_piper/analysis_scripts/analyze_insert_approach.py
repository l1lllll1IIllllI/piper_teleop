"""공개 G1 데이터의 '다리 꽂기' 접근이 블록 간에 얼마나 일관적인지 (exp007, 2026-11-13) — 꽂기 보조(깔때기 장벽·Lyapunov 함수)에 쓸 수 있는지 판단용.

물체 자세가 데이터에 없으므로 블록마다 기준(구멍 축)을 데이터에서 만든다:
  꽂기 라벨 뒤 첫 '쥔 채 돌리기' 구간에서 오른손목(관절 FK)이 도는 축 a 와 그 축 위의 점 c (g1_data.rotation_axis, fit_fixed_point)
  → 다 꽂힌 다리의 중심선 = 구멍 축.
꽂기 중 다리 중심선은 손이 다리를 단단히 쥐고 있다고 보고 (가정 1) 손 좌표에 고정된 직선으로 둔다. 그 직선을 정하는 방법 2 가지:
  same    : 돌리기 잡기가 꽂기 라벨 끝보다 2 s 이상 앞에서 시작 (놓지 않고 꽂고 바로 돌림) → 돌리기 구간에서 맞춘 손 좌표 직선 그대로.
  regrasp : 꽂은 뒤 손을 놓고 다시 잡아 돌림 → 놓는 순간 다리가 구멍 축과 일치한다고 보고 (가정 2) 그 순간의 손 좌표에서 본 구멍 축을 다리 중심선으로.
지표 (기준 시각 = same 은 꽂기 라벨 끝, regrasp 는 놓는 순간):
  기울기 θ(t) = 다리 방향과 a 의 각, 옆 어긋남 δ(t) = 두 직선(다리 중심선·구멍 축) 사이 거리, 높이 h(t) = 잡은 점의 축 방향 좌표 − 기준 시각 값.
모든 블록: 손목 위치·방향을 꽂기 라벨 끝(k0) 기준으로 본 접근 경로 (골반 좌표 — 로봇이 선 위치·방향 차이가 섞임).

실행 (casil .venv, 파생 npz 만 읽음): python -I analyze_insert_approach.py --out results/exp007/g1_insert_approach_v1.json
곡선 원자료는 공개 데이터 파생물이므로 datasets_public/derived/g1_insert_approach_v1.npz 에 저장.
"""
import argparse
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, ROOT)
from casil.teleop_sim.g1_data import DEFAULT_NPZ, G1FK, G1Blocks, fit_fixed_point, grip_closed_mask, rotation_axis, rotvec_of  # noqa: E402

FPS = 30
PRE = 8.0                                   # 기준 시각 앞 몇 초를 볼지
TAU = np.round(np.arange(-PRE, 0.0001, 0.1), 1)
H_BINS = [-20, 0, 5, 10, 20, 40, 80, 160, 320]   # mm, 기준 시각 높이 위로
SAME_MIN_SEC = 2.0                          # 돌리기 잡기가 라벨 끝보다 이만큼 앞에서 시작했으면 same
GRASP_MIN_SEC = 1.0                         # regrasp: 꽂기 잡기 최소 길이


def runs_of(mask):
    out, i, n = [], 0, len(mask)
    while i < n:
        if not mask[i]:
            i += 1
            continue
        j = i
        while j < n and mask[j]:
            j += 1
        out.append((i, j))
        i = j
    return out


def resample(t_rel, v):
    """t_rel 오름차순 (s, 기준 시각 = 0), v (T,) → TAU 격자 (범위 밖 NaN)."""
    out = np.full(len(TAU), np.nan)
    if len(t_rel) < 2:
        return out
    ok = (TAU >= t_rel[0] - 1e-9) & (TAU <= t_rel[-1] + 1e-9)
    out[ok] = np.interp(TAU[ok], t_rel, v)
    return out


def q(v, ps=(50, 75, 90)):
    v = np.asarray(v, float); v = v[np.isfinite(v)]
    return dict(n=int(len(v)), **{f"p{p}": (float(np.percentile(v, p)) if len(v) else None) for p in ps})


def line_metrics(p, R, o, ell, c, ax, h0=None):
    """손 좌표 직선 (점 o, 방향 ell) 과 구멍 축 (c, ax): 기울기 θ(°), 직선 사이 거리 δ(m), 잡은 점 옆 거리(m), 축 방향 좌표(m)."""
    g = p + np.einsum("tij,j->ti", R, o)
    u = np.einsum("tij,j->ti", R, ell)
    rel = g - c
    s_ax = rel @ ax
    d_pt = np.linalg.norm(rel - np.outer(s_ax, ax), axis=1)
    nrm = np.cross(u, ax); nn = np.linalg.norm(nrm, axis=1)
    d_ln = np.where(nn > 1e-3, np.abs(np.einsum("ti,ti->t", rel, nrm)) / np.maximum(nn, 1e-9), d_pt)
    th = np.degrees(np.arccos(np.clip(u @ ax, -1, 1)))
    return th, d_ln, d_pt, s_ax


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--curves", default=os.path.join(os.path.dirname(DEFAULT_NPZ), "g1_insert_approach_v1.npz"))
    ap.add_argument("--n_blocks", type=int, default=None)
    ap.add_argument("--min_rot_deg", type=float, default=15.0)
    ap.add_argument("--max_rms_mm", type=float, default=15.0, help="고정점 맞춤 잔차 상한 (기준 축의 품질) — 이 값이 분석의 위치 분해능 한계")
    ap.add_argument("--max_spread_deg", type=float, default=10.0)
    a = ap.parse_args()
    D, fk = G1Blocks(), G1FK()
    N = len(D) if a.n_blocks is None else min(a.n_blocks, len(D))
    rows, C = [], dict(wr_d=[], wr_ang=[], wr_dp=[], theta=[], delta=[], dpt=[], h=[], mode=[], block=[])
    cnt = dict(blocks=N, no_rotate=0, starts_with_rotate=0, no_twist_run=0, small_rotation=0, bad_fit=0, fit_ok=0, same=0, regrasp=0, no_insert_grasp=0)
    nan = np.full(len(TAU), np.nan)
    for i in range(N):
        b = D.get(i)
        ph = b["phase"]
        if not (ph == 1).any():
            cnt["no_rotate"] += 1; continue
        k0 = int(np.argmax(ph == 1))
        if k0 < 5:
            cnt["starts_with_rotate"] += 1; continue
        # 돌리기 구간: 기존 분석과 같은 판정 (조이기 라벨 구간의 손 명령 분위수 기준 히스테리시스). 첫 구간만 씀.
        closed = grip_closed_mask(b, "R", phase=1)
        run = next(((s, e) for s, e in runs_of(closed) if e - s >= 15), None)
        hc = b["hand_cmd"][:, 1].astype(float)
        lo_, hi_ = np.percentile(hc[ph == 1], [10, 90])
        thr = (lo_ + hi_) / 2 + 0.15 * (hi_ - lo_) if hi_ - lo_ >= 0.4 else 2.25
        cm = hc < thr                                                          # 같은 문턱으로 본 '닫힘' (꽂기 라벨 구간 포함)
        a0 = max(0, k0 - int(2 * PRE * FPS))
        e_fk = k0 + 1 if run is None else max(run[1], k0 + 1)
        p, R = fk.wrist_poses(b["q"][a0:e_fk])["R"]
        ik0 = k0 - a0
        w0 = max(0, ik0 - int(PRE * FPS))
        dp = p[w0:ik0 + 1] - p[ik0]
        ang = np.array([np.linalg.norm(rotvec_of(R[j] @ R[ik0].T)) for j in range(w0, ik0 + 1)])
        t_w = (np.arange(w0, ik0 + 1) - ik0) / FPS
        row = dict(block=i, episode=b["episode"], insert_sec=k0 / FPS, fit_ok=False, mode=None)
        C["block"].append(i)
        C["wr_d"].append(resample(t_w, np.linalg.norm(dp, axis=1))); C["wr_ang"].append(resample(t_w, np.degrees(ang)))
        C["wr_dp"].append(np.stack([resample(t_w, dp[:, k]) for k in range(3)], 1))
        th_c, de_c, dpt_c, h_c, mode = nan, nan, nan, nan, 0
        if run is None:
            cnt["no_twist_run"] += 1
        else:
            s, e = run
            gs = s                                                             # 돌리기 잡기가 실제로 시작된 프레임 (라벨 앞쪽으로 거슬러)
            while gs > 0 and cm[gs - 1]:
                gs -= 1
            ts, te = s - a0, e - a0
            ax, rot, spread = rotation_axis(R[ts:te])
            if ax is None or rot < np.deg2rad(a.min_rot_deg):
                cnt["small_rotation"] += 1
            else:
                o, c, rms = fit_fixed_point(p[ts:te], R[ts:te])
                row.update(rot_deg=float(np.degrees(rot)), fit_rms_mm=1000 * rms, axis_spread_deg=spread)
                if 1000 * rms > a.max_rms_mm or spread > a.max_spread_deg:
                    cnt["bad_fit"] += 1
                else:
                    cnt["fit_ok"] += 1
                    if ax[2] < 0:
                        ax = -ax                                               # 축은 위쪽(골반 +z)을 향하게
                    row.update(fit_ok=True, axis_vs_root_z_deg=float(np.degrees(np.arccos(np.clip(ax[2], -1, 1)))),
                               twist_grasp_start_rel_label_sec=(gs - k0) / FPS, twist_run_start_rel_label_sec=(s - k0) / FPS)
                    j0 = j1 = None
                    if (k0 - gs) / FPS >= SAME_MIN_SEC:                        # 놓지 않고 꽂고 돌림
                        mode, j0, j1 = 1, max(gs - a0, 0), ik0
                        o_l, ell = o, R[ts].T @ ax
                    else:
                        r = gs - 1                                             # 돌리기 잡기 직전까지 거슬러 올라가 마지막으로 닫혀 있던 프레임 = 놓는 순간
                        while r >= a0 and not cm[r]:
                            r -= 1
                        g0 = r
                        while g0 > a0 and cm[g0 - 1]:
                            g0 -= 1
                        if r >= a0 and (r - g0) / FPS >= GRASP_MIN_SEC:
                            mode, j0, j1 = 2, g0 - a0, r - a0
                            pa = c + ((p[j1] - c) @ ax) * ax                   # 놓는 순간 손목에서 가장 가까운 구멍 축 위의 점
                            o_l, ell = R[j1].T @ (pa - p[j1]), R[j1].T @ ax
                            row.update(release_rel_label_sec=(r - k0) / FPS, regrasp_gap_sec=(gs - r) / FPS)
                        else:
                            cnt["no_insert_grasp"] += 1
                    if mode:
                        cnt["same" if mode == 1 else "regrasp"] += 1
                        j0 = max(j0, j1 - int(PRE * FPS))
                        th, d_ln, d_pt, s_ax = line_metrics(p[j0:j1 + 1], R[j0:j1 + 1], o_l, ell, c, ax)
                        hh = s_ax - s_ax[-1]
                        tr = (np.arange(j0, j1 + 1) - j1) / FPS
                        th_c, de_c, dpt_c, h_c = resample(tr, th), resample(tr, 1000 * d_ln), resample(tr, 1000 * d_pt), resample(tr, 1000 * hh)
                        hs = np.convolve(hh, np.ones(5) / 5, mode="same") if len(hh) >= 5 else hh
                        row.update(mode="same" if mode == 1 else "regrasp", grasp_sec=float(-tr[0]),
                                   end_theta_deg=float(th[-1]), end_delta_mm=float(1000 * d_ln[-1]),
                                   h_min_mm=float(1000 * hh.min()), h_max_mm=float(1000 * hh.max()), theta_max_deg=float(th.max()), delta_max_mm=float(1000 * d_ln.max()),
                                   n_rise_5mm=int(np.sum(np.diff((hs - np.minimum.accumulate(hs) > 0.005).astype(int)) == 1)))
        C["theta"].append(th_c); C["delta"].append(de_c); C["dpt"].append(dpt_c); C["h"].append(h_c); C["mode"].append(mode)
        rows.append(row)
        if (i + 1) % 300 == 0:
            print(i + 1, cnt, flush=True)
    A = {k: np.array(v) for k, v in C.items()}
    os.makedirs(os.path.dirname(a.curves), exist_ok=True)
    np.savez_compressed(a.curves, tau=TAU, **A, meta=json.dumps(dict(source=D.meta["source"], revision=D.meta["revision"], license=D.meta["license"],
                                                                     attribution=D.meta["attribution"],
                                                                     note="analyze_insert_approach.py 출력. TAU 격자: 손목 곡선은 꽂기 라벨 끝 기준, θ·δ·h 는 mode 1(same) 라벨 끝 · 2(regrasp) 놓는 순간 기준"), ensure_ascii=False))
    at = lambda tau: int(np.argmin(np.abs(TAU - tau)))
    R_ok = [r for r in rows if r["fit_ok"]]
    summ = dict(source=D.meta["source"], revision=D.meta["revision"], license=D.meta["license"], counts=cnt,
                params=dict(pre_sec=PRE, min_rot_deg=a.min_rot_deg, max_rms_mm=a.max_rms_mm, max_spread_deg=a.max_spread_deg, same_min_sec=SAME_MIN_SEC, grasp_min_sec=GRASP_MIN_SEC),
                insert_sec=q([r["insert_sec"] for r in rows], (10, 50, 90)),
                fit=dict(rms_mm_all_runs=q([r["fit_rms_mm"] for r in rows if "fit_rms_mm" in r], (10, 50, 90)), rms_mm=q([r["fit_rms_mm"] for r in R_ok]),
                         rot_deg=q([r["rot_deg"] for r in R_ok]), axis_vs_root_z_deg=q([r["axis_vs_root_z_deg"] for r in R_ok]),
                         twist_grasp_start_rel_label_sec=q([r["twist_grasp_start_rel_label_sec"] for r in R_ok], (10, 50, 90))))
    summ["wrist_by_time"] = {str(t): dict(dist_mm=q(1000 * A["wr_d"][:, at(t)]), ang_deg=q(A["wr_ang"][:, at(t)])) for t in (-6, -4, -3, -2, -1, -0.5, -0.2)}
    summ["wrist_direction"] = {}
    for tau in (-2, -1, -0.5):
        v = -A["wr_dp"][:, at(tau)]                                        # tau 시점 → 라벨 끝 까지의 이동 (골반 좌표)
        n = np.linalg.norm(v, axis=1); ok = np.isfinite(n) & (n > 0.005)
        u = v[ok] / n[ok, None]
        mean = u.mean(0); md = mean / max(np.linalg.norm(mean), 1e-9)
        summ["wrist_direction"][str(tau)] = dict(n=int(ok.sum()), frac_moved_over_5mm=float(ok.sum() / np.isfinite(n).sum()), mean_resultant_length=float(np.linalg.norm(mean)),
                                                 mean_dir_root=md.round(3).tolist(), angle_to_mean_deg=q(np.degrees(np.arccos(np.clip(u @ md, -1, 1)))),
                                                 down_component=q(-u[:, 2], (10, 50, 90)))
    for name, sel in (("same", A["mode"] == 1), ("regrasp", A["mode"] == 2), ("both", A["mode"] > 0)):
        Rm = [r for r in rows if r["mode"] in (("same", "regrasp") if name == "both" else (name,))]
        g = dict(n=int(sel.sum()), grasp_sec=q([r["grasp_sec"] for r in Rm], (10, 50, 90)), theta_max_deg=q([r["theta_max_deg"] for r in Rm]),
                 delta_max_mm=q([r["delta_max_mm"] for r in Rm]), h_max_mm=q([r["h_max_mm"] for r in Rm], (10, 50, 90)), h_min_mm=q([r["h_min_mm"] for r in Rm], (10, 50, 90)),
                 frac_with_rise_5mm=float(np.mean([r["n_rise_5mm"] > 0 for r in Rm])) if Rm else None)
        if name == "regrasp":
            g.update(release_rel_label_sec=q([r["release_rel_label_sec"] for r in Rm], (10, 50, 90)), regrasp_gap_sec=q([r["regrasp_gap_sec"] for r in Rm], (10, 50, 90)))
        if name == "same":
            g.update(end_theta_deg=q([r["end_theta_deg"] for r in Rm]), end_delta_mm=q([r["end_delta_mm"] for r in Rm]))
        g["by_time"] = {str(t): dict(theta_deg=q(A["theta"][sel, at(t)]), delta_mm=q(A["delta"][sel, at(t)]), h_mm=q(A["h"][sel, at(t)], (10, 50, 90))) for t in (-6, -4, -3, -2, -1, -0.5, -0.2, 0)}
        hh, dd, tt = A["h"][sel].ravel(), A["delta"][sel].ravel(), A["theta"][sel].ravel()
        bid = np.repeat(np.arange(int(sel.sum())), len(TAU))
        g["funnel_by_height"] = []
        for lo, hi in zip(H_BINS[:-1], H_BINS[1:]):
            m = np.isfinite(hh) & (hh >= lo) & (hh < hi)
            g["funnel_by_height"].append(dict(h_mm=[lo, hi], n_blocks=int(len(np.unique(bid[m]))), delta_mm=q(dd[m]), theta_deg=q(tt[m])))
        V = A["delta"][sel] ** 2 + A["h"][sel] ** 2                         # 후보 V = δ² + h² (mm²): 끝으로 갈수록 줄어드는가
        mono = {}
        for tau in (-4, -3, -2, -1, -0.5):
            x, y = V[:, at(tau)], V[:, at(0)]
            ok = np.isfinite(x) & np.isfinite(y)
            mono[str(tau)] = dict(n=int(ok.sum()), frac_V_larger_than_end=float(np.mean(x[ok] > y[ok])) if ok.any() else None, sqrtV_mm=q(np.sqrt(x[ok])))
        dV = np.diff(V[:, at(-3):], axis=1)
        g["monotonic"] = dict(by_time=mono, frac_steps_decreasing_last3s=float(np.mean(dV[np.isfinite(dV)] < 0)) if np.isfinite(dV).any() else None)
        summ[name] = g
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    json.dump(summ, open(a.out, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    json.dump(rows, open(a.out.replace(".json", "_blocks.json"), "w", encoding="utf-8"), ensure_ascii=False)
    print(json.dumps({k: summ[k] for k in ("counts", "insert_sec", "fit")}, ensure_ascii=False, indent=1))
    print("saved", a.out, a.curves)
