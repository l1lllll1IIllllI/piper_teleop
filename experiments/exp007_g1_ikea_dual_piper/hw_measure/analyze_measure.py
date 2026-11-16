"""실물 측정 기록 분석 (2026-11-16). 기록 파일은 wrist_response.py · teleop_logged.py · hand_tracking.py 가 만든 .npz.

    python analyze_measure.py wrist  runs/wrist_hw_001.npz  [--tcp 0.13 --tip-tool-mm 0,0,155]  [--out summary.json]
    python analyze_measure.py teleop runs/teleop_log_001.npz [...]
    python analyze_measure.py hand   runs/hand_001.npz      [--out ...]

모든 수치는 기록에서 계산한 값이며 정답(Ground Truth) 이 무엇인지 각 항목에 적는다:
    wrist / teleop : '명령 관절각 q_cmd' vs '엔코더가 읽은 관절각 q_meas' — 엔코더 자체 오차·링크 휨은 못 봄 (같은 센서).
                     다리 끝 오차는 원본 piper_kin (DH) 로 두 관절각을 다리 끝 점으로 바꿔 뺀 값 (기구학 모델 오차는 양쪽에 같이 들어가 대부분 상쇄).
    hand           : 손등에 붙인 ArUco 표식의 카메라 자세 (PnP) 를 기준으로 삼음 — 같은 카메라라 독립 센서는 아님. 표식 자체 오차는
                     PnP 깊이와 depth 센서 깊이의 차이로 따로 보고한다.
"""
from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import hw_common as H  # noqa: E402

DEG = np.degrees


SPEED_BINS = ((0, 2), (2, 10), (10, 30), (30, 60), (60, np.inf))     # 명령 다리 끝 속도 (mm/s)


def tip_eps(K, qc, qm, t, tcp, o, still_mm_s=2.0):
    """다리 끝 '실제 − 명령' 벡터 d 에서 정지 편향 b (정지 행의 중앙값) 를 뺀 크기 — 오차 예산의 ε 에 대응.
    이유: 꽂기에서는 다리를 쥔 뒤 다리 끝을 한 번 재서 (시뮬의 o_tip) 상수 편향은 빠진다. 단 정지 위치가 접근 방향마다 다르면 (이력) 그 차이는 남는다.
    반환: 속도 구간별 p50·p95 (3D 전체, 편향 뺀 3D, 편향 뺀 수평 xy), 편향, 정지 덩어리별 편향 크기 (이력이 크면 서로 다름)."""
    pc, pm = H.tip_points(K, qc, tcp, o), H.tip_points(K, qm, tcp, o)
    d = 1000 * (pm - pc)
    v = 1000 * np.linalg.norm(np.gradient(pc, t, axis=0), axis=1)
    still = v < still_mm_s
    if still.sum() < 10:
        return dict(error="정지 구간이 거의 없음")
    b = np.median(d[still], axis=0)
    idx = np.flatnonzero(still)
    groups = [g for g in np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1) if len(g) >= 100]
    var, varxy = np.linalg.norm(d - b, axis=1), np.linalg.norm((d - b)[:, :2], axis=1)
    bins = {}
    for lo, hi in SPEED_BINS:
        s = (v >= lo) & (v < hi)
        if s.sum() >= 20:
            bins[f"{lo:g}-{hi:g}"] = dict(n=int(s.sum()), raw3d=H.pct(np.linalg.norm(d[s], axis=1), (50, 95)), eps3d=H.pct(var[s], (50, 95)), eps_xy=H.pct(varxy[s], (50, 95)))
    return dict(bias_mm=b.tolist(), bias_norm_mm=float(np.linalg.norm(b)), still_chunk_bias_norm_mm=[float(np.linalg.norm(np.median(d[g], axis=0))) for g in groups],
                cmd_tip_speed_mm_s=H.pct(v, (50, 90, 99)), by_speed=bins, still=dict(eps3d=H.pct(var[still], (50, 95))), moving=dict(eps3d=H.pct(var[~still], (50, 95))))


# ------------------------------------------------------------------ wrist
def _dwell_rows(seg, i, q_cmd, target, frac_last=0.5):
    """구간 i 에서 명령이 목표에 닿은 뒤의 행들 중 뒤쪽 frac_last 비율 (정상 상태)."""
    idx = np.flatnonzero(seg == i)
    if idx.size == 0:
        return idx
    arr = idx[np.max(np.abs(q_cmd[idx] - target), axis=1) < 1e-4]
    if arr.size < 4:
        return arr[:0]
    return arr[int(len(arr) * (1 - frac_last)):]


def best_lag(x_cmd, x_meas, dt, max_s=0.3):
    """x_meas(t) ≈ x_cmd(t − τ) 인 τ (주기 단위 탐색). (τ s, 그때 RMS, τ=0 RMS)."""
    best = (0.0, np.inf)
    r0 = float(np.sqrt(np.mean((x_meas - x_cmd) ** 2)))
    for k in range(0, int(max_s / dt) + 1):
        r = float(np.sqrt(np.mean((x_meas[k:] - x_cmd[:len(x_cmd) - k]) ** 2)))
        if r < best[1]:
            best = (k * dt, r)
    return best[0], best[1], r0


def analyze_wrist(path, tcp=0.13, tip_tool_mm=(0.0, 0.0, 155.0)):
    meta, R = H.load_record(path)
    qc, qm, seg = R["q_cmd"], R["q_meas"], R["seg"]
    dt = float(np.median(np.diff(R["t"]))) if len(R["t"]) > 2 else 0.01
    kinds, joints, tags, amps, vels, tgts = R["seg_kind"], R["seg_joint"], R["seg_tag"], R["seg_amp"], R["seg_vel"], R["seg_target"]
    out = dict(file=os.path.basename(path), backend=meta.get("backend"), comp=meta.get("comp"), reason=meta.get("reason"), ticks=int(len(qc)), dt=dt,
               ground_truth="엔코더 관절각 (q_meas) 대 명령 (q_cmd). 엔코더 자체 오차·링크 휨은 포함 안 됨", joints={})
    for j in sorted(set(int(x) for x in joints)):
        J = dict(stair={}, ramp={})
        for A in sorted(set(float(a) for a, k, jj in zip(amps, kinds, joints) if k == "stair" and jj == j)):
            ss = {}
            for tag in ("+A", "0<+", "-A", "0<-"):
                vals = []
                for i in np.flatnonzero((kinds == "stair") & (joints == j) & (amps == A) & (tags == tag)):
                    rows = _dwell_rows(seg, i, qc, tgts[i])
                    if rows.size:
                        vals.append(float(DEG(np.mean(qm[rows, j] - qc[rows, j]))))
                ss[tag] = dict(mean_deg=float(np.mean(vals)) if vals else None, each_deg=vals)
            h = None if ss["0<+"]["mean_deg"] is None or ss["0<-"]["mean_deg"] is None else ss["0<+"]["mean_deg"] - ss["0<-"]["mean_deg"]
            J["stair"][f"{A:g}"] = dict(steady_err_deg=ss, hysteresis_deg=h)   # 실제 − 명령. 이력 = (0 에 + 쪽에서 옴) − (− 쪽에서 옴)
        for v in sorted(set(float(x) for x, k, jj in zip(vels, kinds, joints) if k == "ramp" and jj == j)):
            ids = np.flatnonzero((kinds == "ramp") & (joints == j) & (vels == v))
            rows = np.flatnonzero(np.isin(seg, ids))
            if rows.size < 10:
                continue
            tau, r_tau, r0 = best_lag(qc[rows, j], qm[rows, j], dt)
            mv = np.abs(np.gradient(qc[rows, j], dt)) > 0.5 * np.deg2rad(v)
            e = DEG(np.abs(qm[rows, j] - qc[rows, j]))
            J["ramp"][f"{v:g}"] = dict(lag_s=tau, rms_deg_at_lag=float(DEG(r_tau)), rms_deg=float(DEG(r0)),
                                       err_moving_deg=H.pct(e[mv]), err_all_deg=H.pct(e))
        mine = np.isin(seg, np.flatnonzero(joints == j))
        others = [k for k in range(6) if k != j]
        J["other_joints_err_deg_max"] = float(DEG(np.max(np.abs(qm[mine][:, others] - qc[mine][:, others])))) if mine.any() else None
        out["joints"][f"J{j + 1}"] = J
    # 다리 끝 (툴 좌표 점) 오차 — 한 번에 한 관절만 움직였으므로 관절별 기여
    K = H.piper_kin()
    o = np.asarray(tip_tool_mm, float) / 1000.0
    pc, pm = H.tip_points(K, qc, tcp, o), H.tip_points(K, qm, tcp, o)
    d3, dxy = 1000 * np.linalg.norm(pm - pc, axis=1), 1000 * np.linalg.norm((pm - pc)[:, :2], axis=1)
    tip = dict(tcp_m=tcp, tip_tool_mm=list(tip_tool_mm), note="원본 piper_kin 의 DH 로 계산한 '툴 좌표 점' (쥔 다리 끝 자리) 의 실제 − 명령")
    for j in sorted(set(int(x) for x in joints)):
        mine = np.isin(seg, np.flatnonzero(joints == j))
        st = np.isin(seg, np.flatnonzero((joints == j) & (kinds == "stair")))
        tip[f"J{j + 1}"] = dict(all_3d_mm=H.pct(d3[mine]), all_xy_mm=H.pct(dxy[mine]), stair_3d_mm=H.pct(d3[st]))
    tip["whole_run_3d_mm"] = H.pct(d3)
    ok = seg >= 0                                                              # READY 로 옮기는 준비 구간 (음수) 은 뺌
    tip["eps"] = tip_eps(K, qc[ok], qm[ok], R["t"][ok], tcp, o) if ok.sum() > 20 else None
    out["tip"] = tip
    out["timing"] = meta.get("timing")
    return out


# ------------------------------------------------------------------ teleop (수동 기록)
def analyze_teleop(path, tcp=0.13, tip_tool_mm=(0.0, 0.0, 155.0)):
    meta, R = H.load_record(path)
    out = dict(file=os.path.basename(path), reason=meta.get("reason"), ground_truth="엔코더 관절각 대 명령 (같은 팔). 원본 teleop 그대로의 움직임", arms={})
    K = H.piper_kin()
    o = np.asarray(tip_tool_mm, float) / 1000.0
    for name in meta.get("arms", []):
        qc, qm, t = R[f"{name}_q_cmd"], R[f"{name}_q_meas"], R[f"{name}_t"]
        if len(t) < 10:
            continue
        dt = float(np.median(np.diff(t)))
        v = np.max(np.abs(np.gradient(qc, dt, axis=0)), axis=1)
        moving = v > np.deg2rad(2.0)
        e = DEG(np.abs(qm - qc))
        d3 = 1000 * np.linalg.norm(H.tip_points(K, qm, tcp, o) - H.tip_points(K, qc, tcp, o), axis=1)
        lags = {f"J{j + 1}": best_lag(qc[:, j], qm[:, j], dt)[0] for j in range(6)}
        out["arms"][name] = dict(seconds=float(t[-1] - t[0]), moving_frac=float(moving.mean()), lag_s=lags,
                                 joint_err_deg={f"J{j + 1}": H.pct(e[:, j]) for j in range(6)},
                                 tip_3d_mm_all=H.pct(d3), tip_3d_mm_moving=H.pct(d3[moving]), tip_3d_mm_still=H.pct(d3[~moving]),
                                 gap_ms=H.pct(1000 * R[f"{name}_gap"][1:]), eps=tip_eps(K, qc, qm, t, tcp, o))
    out["tip_def"] = dict(tcp_m=tcp, tip_tool_mm=list(tip_tool_mm))
    return out


# ------------------------------------------------------------------ hand
def fit_offset(P_marker, R_marker, P_track):
    """P_track ≈ P_marker + R_marker · o 인 o (표식 좌표, 고정) 최소제곱. 반환 o."""
    A = np.concatenate(list(R_marker), axis=0)                  # (3n, 3)
    b = (P_track - P_marker).reshape(-1)
    o, *_ = np.linalg.lstsq(A, b, rcond=None)
    return o


def fit_rot_offset(R_marker, R_track):
    """R_track ≈ R_marker · R0 인 R0 (평균 후 직교화)."""
    M = sum(Rm.T @ Rt for Rm, Rt in zip(R_marker, R_track))
    U, _, Vt = np.linalg.svd(M)
    R0 = U @ Vt
    if np.linalg.det(R0) < 0:
        U[:, -1] *= -1
        R0 = U @ Vt
    return R0


def frame_lag(a, b, dt, max_frames=10):
    """속도 a(t) (기준), b(t) (추적기) — b 가 a 보다 늦은 프레임 수 k 를 상관 최대로, 포물선 보간. 반환 (s, 상관)."""
    a, b = a - a.mean(axis=0), b - b.mean(axis=0)
    cs = []
    for k in range(0, max_frames + 1):
        x, y = a[:len(a) - k], b[k:]
        cs.append(float(np.sum(x * y) / (np.sqrt(np.sum(x * x) * np.sum(y * y)) + 1e-12)))
    k = int(np.argmax(cs))
    sub = 0.0
    if 0 < k < len(cs) - 1:
        c0, c1, c2 = cs[k - 1], cs[k], cs[k + 1]
        den = c0 - 2 * c1 + c2
        sub = 0.5 * (c0 - c2) / den if abs(den) > 1e-12 else 0.0
    return (k + sub) * dt, cs[k]


def analyze_hand(path, train_frac=0.5, static_mm_s=5.0):
    """손바닥 점 두 가지 (원본 raw palm_cam, teleop 이 쓰는 필터된 palm 을 카메라 좌표로 되돌린 palm_filt_cam) 각각."""
    meta, R = H.load_record(path)
    out = {}
    for key in ("palm_cam", "palm_filt_cam"):
        if key in R:
            out[key] = _analyze_hand_key(meta, R, path, key, train_frac, static_mm_s)
    return out


def _analyze_hand_key(meta, R, path, key, train_frac, static_mm_s):
    """앞 train_frac 로 고정 오프셋 (o, R0) 을 맞추고, 뒤쪽 (맞추는 데 안 쓴 구간) 에서 오차를 잰다 — 맞춘 데이터로 재면 낙관적이므로."""
    t = R["t"]
    both = R["hand_valid"].astype(bool) & R["marker_ok"].astype(bool) & np.all(np.isfinite(R[key]), axis=1)
    out = dict(file=os.path.basename(path), frames=int(len(t)), phase=meta.get("phase"), marker_mm=meta.get("marker_mm"),
               ground_truth="손등 ArUco 표식의 PnP 자세 (같은 카메라 — 독립 센서 아님). 고정 오프셋은 앞 구간으로 맞춤 → 상수 편향은 이 측정에서 안 보임",
               hand_valid_frac=float(R["hand_valid"].mean()) if len(t) else None, marker_ok_frac=float(R["marker_ok"].mean()) if len(t) else None,
               hand_lost_when_marker_seen=float(np.mean(~R["hand_valid"].astype(bool)[R["marker_ok"].astype(bool)])) if R["marker_ok"].any() else None)
    idx = np.flatnonzero(both)
    if idx.size < 20:
        out["error"] = "손과 표식이 함께 보인 프레임이 20 개 미만"
        return out
    Pm, Rm, Pt = R["marker_t"][idx], R["marker_R"][idx], R[key][idx]
    ntr = int(len(idx) * train_frac)
    o = fit_offset(Pm[:ntr], Rm[:ntr], Pt[:ntr])
    gt = Pm + np.einsum("nij,j->ni", Rm, o)
    err = Pt - gt
    te = slice(ntr, None)
    e_te = 1000 * err[te]
    out.update(offset_marker_mm=(1000 * o).tolist(), n_train=ntr, n_test=int(len(idx) - ntr),
               pos_err_test_mm=dict(norm=H.pct(np.linalg.norm(e_te, axis=1)), x_cam=H.pct(np.abs(e_te[:, 0])), y_cam=H.pct(np.abs(e_te[:, 1])),
                                    z_cam_depth=H.pct(np.abs(e_te[:, 2])), mean_xyz=e_te.mean(axis=0).tolist()),
               pos_err_train_mm_norm=H.pct(1000 * np.linalg.norm(err[:ntr], axis=1)))
    if "R_hand_cam" in R:
        Rt = R["R_hand_cam"][idx]
        R0 = fit_rot_offset(Rm[:ntr], Rt[:ntr])
        ang = np.array([np.degrees(np.arccos(np.clip((np.trace((Rm[i] @ R0).T @ Rt[i]) - 1) / 2, -1, 1))) for i in range(len(idx))])
        out["rot_err_test_deg"] = H.pct(ang[te])
    # 정지 구간 떨림: 기준 속도 < static_mm_s 인 연속 프레임 (0.5 s 이상) 에서 표준편차
    tt = t[idx]
    if len(tt) > 3:
        v_gt = np.linalg.norm(np.gradient(gt, tt, axis=0), axis=1) * 1000
        still = v_gt < static_mm_s
        sd_t, sd_g = [], []
        start = None
        for k in range(len(still) + 1):
            if k < len(still) and still[k]:
                start = k if start is None else start
            elif start is not None:
                if tt[k - 1] - tt[start] >= 0.5:
                    sd_t.append(1000 * np.std(Pt[start:k], axis=0)); sd_g.append(1000 * np.std(gt[start:k], axis=0))
                start = None
        if sd_t:
            out["static_jitter_mm"] = dict(windows=len(sd_t), tracker_std_xyz_med=np.median(sd_t, axis=0).tolist(), marker_std_xyz_med=np.median(sd_g, axis=0).tolist())
        # 지연: 기준·추적기 속도의 상관 (프레임 간격이 일정한 연속 구간만)
        dt = float(np.median(np.diff(tt)))
        if np.mean(np.diff(tt) < 1.5 * dt) > 0.9 and len(tt) > 30:
            out["latency_s"], out["latency_corr"] = frame_lag(np.gradient(gt, axis=0), np.gradient(Pt, axis=0), dt)
    if "marker_depth_t" in R:
        dz = 1000 * (R["marker_depth_t"][idx][:, 2] - Pm[:, 2])
        ok = np.isfinite(dz)
        out["marker_pnp_vs_depth_z_mm"] = dict(abs=H.pct(np.abs(dz[ok])), mean=float(np.mean(dz[ok])) if ok.any() else None,
                                               note="표식 중심의 깊이: PnP − depth 센서. 기준(표식) 자체의 불확실성 가늠용")
    return out


def main(argv=None):
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")         # Windows 콘솔 (cp949) 에서도 기호 출력
    except Exception:
        pass
    ap = argparse.ArgumentParser(description="실물 측정 기록 분석")
    ap.add_argument("kind", choices=["wrist", "teleop", "hand"])
    ap.add_argument("files", nargs="+")
    ap.add_argument("--tcp", type=float, default=0.13, help="flange → TCP (m), 원본 teleop 의 PiPER 값 0.13")
    ap.add_argument("--tip-tool-mm", default="0,0,155", help="TCP 기준 툴 좌표의 다리 끝 (mm). 시뮬 꽂기의 쥔 점 → 다리 끝 155 mm")
    ap.add_argument("--out", default=None, help="요약 JSON (있으면 거부)")
    a = ap.parse_args(argv)
    tip = tuple(float(s) for s in a.tip_tool_mm.split(","))
    res = []
    for f in a.files:
        if a.kind == "wrist":
            res.append(analyze_wrist(f, a.tcp, tip))
        elif a.kind == "teleop":
            res.append(analyze_teleop(f, a.tcp, tip))
        else:
            res.append(analyze_hand(f))
    txt = json.dumps(res if len(res) > 1 else res[0], ensure_ascii=False, indent=1, default=H._jsonable)
    if a.out:
        H.refuse_overwrite(a.out)
        open(a.out, "w", encoding="utf-8").write(txt)
    print(txt)


if __name__ == "__main__":
    main()
