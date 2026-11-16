"""사람 손 3D 궤적 → 구멍 좌표계 '다리 궤적' (2026-11-02, exp006 C). 로봇 실행 계획은 casil/single_arm/robot_plan.py.

입력: exp002 형식 human_data.npz (casil/video/hand_extract.py + scripts/process_ikea_video.py 출력: 손 21 관절·손목 7D(카메라 좌표),
      신뢰도, 결측, 깊이 A(MoGe)/B(손 크기)) + 테이크 라벨(annotations.json) + 보정(calib.SceneCalib).
원칙
- 사람 팔 관절각을 복사하지 않는다. 손목 자세 → (보정) 구멍 좌표 → '쥔 다리' 자세 → (robot_plan) Piper 동축 파지.
- 물체 자세 추정기는 아직 없다 (human_data object_pose = missing). 대신 '강체 파지 가정':
    나사가 맞물린 순간(라벨 thread_engaged) 다리 끝 = 구멍 입구, 다리 축 = 결합축 → 그 순간의 손→다리 변환을 고정해 같은 파지 구간 전체에 적용.
    사람이 손을 고쳐 잡으면(regrasp) 다리는 구멍에 멈춰 있다고 보고, 다음 파지의 손→다리 변환을 그 시점에 다시 정한다.
- 맞물린 뒤에는 다리가 물리적으로 축에 묶여 있으므로 (축 둘레 회전 θ, 축 방향 진행 p) 2 자유도로 투영한다.
  투영 전 추정 다리의 축 이탈(끝 횡 거리·축 각도)을 '구속 잔차' 로 기록 → 손 추정·보정 품질의 자기 일관성 지표 (정답 대비 정확도 아님).
- 결측: 짧은 결측(≤ max_interp_s)만 보간하고 표시, 긴 결측은 비워 둠. 핵심 구간(insert·engage·twist)에 긴 결측이 있으면 에피소드 제외 표시.
- 힘·토크는 영상에서 추정하지 않는다.
"""
from __future__ import annotations
from dataclasses import dataclass, field, asdict
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from scipy.ndimage import gaussian_filter1d
from casil.single_arm.calib import se3, inv, quat_wxyz_to_R
from casil.single_arm.video_io import PHASE_LABELS

# 프레임 품질 비트
F_MISSING, F_LOWCONF, F_DEPTH, F_JUMP, F_INTERP, F_LONGGAP, F_UNCAL, F_RESID, F_NOLABEL = 1, 2, 4, 8, 16, 32, 64, 128, 256
FLAG_NAMES = {F_MISSING: "missing", F_LOWCONF: "low_conf", F_DEPTH: "depth_inconsistent", F_JUMP: "jump", F_INTERP: "interpolated",
              F_LONGGAP: "long_gap", F_UNCAL: "uncalibrated", F_RESID: "constraint_residual", F_NOLABEL: "no_label"}
IN_HAND = {"transport", "align", "insert", "engage", "twist", "seat_check"}
KEY_PHASES = {"insert", "engage", "twist"}


@dataclass
class V2PConfig:                          # 초기값 ⚠️ 실영상으로 조정 전
    side: str = "right"
    conf_min: float = 0.5
    depth_ratio_flag: float = 0.25        # |A−B|/A 이 이보다 크면 표시
    depth_ratio_invalid: float = 0.5      # 이보다 크면 무효
    jump_speed: float = 3.0               # m/s, 사람 손목 속도로 비현실적 → 검출 오류(좌우 뒤바뀜 등)
    max_interp_s: float = 0.2
    smooth_sigma_s: float = 0.08
    grasp_lookup_s: float = 0.15          # 파지 변환을 정할 때 허용하는 가장 가까운 유효 프레임 거리
    resid_tip_flag_m: float = 0.01        # 맞물린 뒤 추정 다리 끝이 축에서 1 cm 넘게 벗어나면 표시
    resid_ang_flag_deg: float = 10.0
    start_radius_m: float = 0.10          # 로봇 구간 시작: 다리 끝이 구멍에서 이 거리 안
    seat_depth: float = 0.018             # ⚠️ 제품별 실측 필요


@dataclass
class HandTraj:
    t: np.ndarray
    pos_cam: np.ndarray        # (T,3) 손목
    R_cam: np.ndarray          # (T,3,3)
    conf: np.ndarray
    valid: np.ndarray
    depth_ratio: np.ndarray
    aperture: np.ndarray       # 엄지 끝–검지 끝 (m, 카메라 좌표 축척 전)
    side: str
    source: dict = field(default_factory=dict)


def hand_from_human_data(path, side="right"):
    z = np.load(path, allow_pickle=True)
    p7 = z[f"{side}_hand_pose7"]
    J = z[f"{side}_hand_3d"]
    T = len(z["timestamp"])
    R = np.full((T, 3, 3), np.nan)
    for k in range(T):
        if np.isfinite(p7[k]).all():
            R[k] = quat_wxyz_to_R(p7[k, 3:])
    dA, dB = z[f"depth_A_{side}"], z[f"depth_B_{side}"]
    with np.errstate(invalid="ignore", divide="ignore"):
        ratio = np.abs(dA - dB) / dA
    ap = np.linalg.norm(J[:, 4] - J[:, 8], axis=1)
    t = z["timestamp"].astype(float); t = t - t[0]
    return HandTraj(t, p7[:, :3].astype(float), R, z[f"{side}_conf"].astype(float), z[f"{side}_valid"].astype(bool) & np.isfinite(p7).all(1),
                    ratio, ap, side, dict(file=str(path), camera_K=z["camera_K"].tolist(), up_cam=z["gravity_up_cam"].tolist(),
                                          missing_fields=z["missing_fields"].tolist()))


def quality(h: HandTraj, c: V2PConfig):
    """프레임 품질 비트와 사용 가능 마스크 (보간 전)."""
    T = len(h.t)
    f = np.zeros(T, np.uint16)
    f[~h.valid] |= F_MISSING
    f[h.valid & (h.conf < c.conf_min)] |= F_LOWCONF
    dr = np.nan_to_num(h.depth_ratio, nan=np.inf)
    f[h.valid & (dr > c.depth_ratio_flag)] |= F_DEPTH
    use = h.valid & (h.conf >= c.conf_min) & (dr <= c.depth_ratio_invalid)
    idx = np.where(use)[0]
    for a, b in zip(idx, idx[1:]):
        v = np.linalg.norm(h.pos_cam[b] - h.pos_cam[a]) / max(h.t[b] - h.t[a], 1e-6)
        if v > c.jump_speed:
            f[b] |= F_JUMP; use[b] = False
    return f, use


def fill_gaps(t, P, R, use, max_gap):
    """짧은 결측만 보간 (위치 선형, 회전 slerp). 반환 (P, R, ok, interp, longgap). 시작·끝의 결측은 보간하지 않음."""
    P, R = P.copy(), R.copy()
    ok = use.copy(); interp = np.zeros(len(t), bool); longgap = np.zeros(len(t), bool)
    idx = np.where(use)[0]
    if len(idx) == 0:
        longgap[:] = True
        return P, R, ok, interp, longgap
    longgap[:idx[0]] = True; longgap[idx[-1] + 1:] = True
    for a, b in zip(idx, idx[1:]):
        if b - a <= 1:
            continue
        if t[b] - t[a] <= max_gap:
            ts = t[a + 1:b]
            w = ((ts - t[a]) / (t[b] - t[a]))[:, None]
            P[a + 1:b] = (1 - w) * P[a] + w * P[b]
            sl = Slerp([t[a], t[b]], Rotation.from_matrix(np.stack([R[a], R[b]])))
            R[a + 1:b] = sl(ts).as_matrix()
            ok[a + 1:b] = True; interp[a + 1:b] = True
        else:
            longgap[a + 1:b] = True
    return P, R, ok, interp, longgap


def smooth_poses(t, P, R, ok, sigma_s, seg_id=None):
    """유효 프레임 열에서만 가우시안 평활. 긴 결측 양쪽과 seg_id 가 바뀌는 곳(쥔 구간 ↔ 손 뗀 구간)은 따로 —
    손을 뗐다 다시 쥘 때의 큰 이동이 파지 구간 자세에 섞이지 않게 (섞이면 다시 쥘 때마다 파지 변환이 틀어져 누적, 합성 시험 2026-11-02)."""
    if sigma_s <= 0:
        return P, R
    P, R = P.copy(), R.copy()
    dt = np.median(np.diff(t)) if len(t) > 1 else 1.0
    sig = sigma_s / dt
    idx = np.where(ok)[0]
    cut = np.diff(idx) > 1
    if seg_id is not None:
        cut |= seg_id[idx[1:]] != seg_id[idx[:-1]]
    runs = np.split(idx, np.where(cut)[0] + 1)
    from scipy.signal import savgol_filter
    win = int(2 * round(2 * sig) + 1)                       # 창 ≈ 4σ, 홀수
    for r in runs:
        if len(r) < max(5, win):
            continue
        # Savitzky–Golay(2차, 끝단 다항 맞춤): 가우시안 + nearest 는 구간 끝에서 과거 쪽으로 치우쳐(100°/s 회전에 ≈ 4°)
        # 그 치우침이 다음 파지 변환으로 넘어가 누적됨 (합성 시험 2026-11-02)
        P[r] = savgol_filter(P[r], win, 2, axis=0, mode="interp")
        Rf = savgol_filter(R[r].reshape(len(r), 9), win, 2, axis=0, mode="interp").reshape(-1, 3, 3)
        for k, i in enumerate(r):
            U, _, Vt = np.linalg.svd(Rf[k]); R[i] = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt
    return P, R


def phases_from_annotations(t, ann):
    """프레임별 단계 이름 (라벨 없으면 'unlabeled'), 사건 시각 dict."""
    ph = np.array(["unlabeled"] * len(t), dtype=object)
    if ann is None:
        return ph, {}
    for s in ann.get("segments", []):
        ph[(t >= s["t0"]) & (t < s["t1"])] = s["label"]
    ev = {}
    for e in ann.get("events", []):
        ev.setdefault(e["type"], []).append(float(e["t"]))
    return ph, ev


@dataclass
class LegTraj:
    """구멍 좌표계 다리 궤적. 다리 좌표: 원점 = 스터드 끝, z = 다리 축 (끝 쪽 = 삽입 방향)."""
    t: np.ndarray                  # 원 영상 시각 (s)
    T_leg: np.ndarray              # (N,4,4), NaN = 모름
    phase: np.ndarray              # 단계 이름 (object)
    origin: np.ndarray             # human_core | human_pause | expert
    flags: np.ndarray              # uint16
    engaged: np.ndarray            # bool
    theta: np.ndarray              # 축 둘레 누적 회전 (rad, 맞물린 뒤), 그 전 NaN
    progress: np.ndarray           # 축 방향 진행 p (m, 맞물린 뒤)
    source_type: str
    info: dict = field(default_factory=dict)


def leg_traj_from_hand(h: HandTraj, calib, ann, c: V2PConfig) -> LegTraj:
    info = dict(config=asdict(c), calibration=calib.mode, depth_scale=calib.s, assumptions=[
        "강체 파지: 파지 구간 안에서 손→다리 변환 일정", "맞물림 순간 다리 끝 = 구멍 입구, 다리 축 = 결합축",
        "사람이 손을 고쳐 잡는 동안 다리는 구멍에 정지", "물체 자세 추정 없음 (손으로부터 유도)"], excluded_reasons=[])
    flags, use = quality(h, c)
    P, R, ok, interp, longgap = fill_gaps(h.t, h.pos_cam, h.R_cam, use, c.max_interp_s)
    flags[interp] |= F_INTERP; flags[longgap] |= F_LONGGAP
    ph, ev = phases_from_annotations(h.t, ann)
    inh = np.array([p in IN_HAND for p in ph])
    seg_id = np.r_[0, np.cumsum(inh[1:] != inh[:-1])]
    P, R = smooth_poses(h.t, P, R, ok, c.smooth_sigma_s, seg_id)
    if not calib.calibrated:
        flags |= F_UNCAL
        info["excluded_reasons"].append("uncalibrated: 마커 보정 없음 — 로봇 데이터 생성 금지")
    if ann is None:
        flags |= F_NOLABEL
        info["excluded_reasons"].append("no_annotations: 단계·맞물림 라벨 없음 — 다리 궤적을 유도할 수 없음")
    N = len(h.t)
    Th = np.full((N, 4, 4), np.nan)
    for k in np.where(ok)[0]:
        Th[k] = calib.pose(P[k], R[k])
    out = LegTraj(h.t, np.full((N, 4, 4), np.nan), ph, np.array(["human_core"] * N, dtype=object), flags, np.zeros(N, bool),
                  np.full(N, np.nan), np.full(N, np.nan), "human_video", info)
    if info["excluded_reasons"] or "thread_engaged" not in ev:
        if "thread_engaged" not in ev and ann is not None:
            info["excluded_reasons"].append("no_thread_engaged_event")
        return out
    in_hand = np.array([p in IN_HAND for p in ph])
    runs = []
    k = 0
    while k < N:
        if in_hand[k]:
            j = k
            while j + 1 < N and in_hand[j + 1]:
                j += 1
            runs.append((k, j)); k = j + 1
        else:
            k += 1
    te = ev["thread_engaged"][0]
    ie = int(np.argmin(np.abs(h.t - te)))
    r0 = next((i for i, (a, b) in enumerate(runs) if a <= ie <= b), None)
    if r0 is None:
        info["excluded_reasons"].append("thread_engaged 시각이 손에 쥔 구간 밖")
        return out

    def nearest_ok(i, lo=0, hi=None):
        """파지 변환용 프레임: 실제 관측(use, 보간 아님)이고 [lo, hi] 파지 구간 안에서 i 에 가장 가까운 것.
        (보간 프레임을 쓰면 손을 다시 쥐는 순간의 '반쯤 떨어진' 자세가 파지 변환에 들어감 — 합성 시험 2026-11-02)"""
        hi = N - 1 if hi is None else hi
        cand = np.array([x for x in np.where(use)[0] if lo <= x <= hi])
        if not len(cand):
            return None
        j = cand[np.argmin(np.abs(h.t[cand] - h.t[i]))]
        return j if abs(h.t[j] - h.t[i]) <= c.grasp_lookup_s else None

    j = nearest_ok(ie, *runs[r0])
    if j is None:
        info["excluded_reasons"].append("맞물림 순간 손 추정 없음 — 파지 변환을 정할 수 없음")
        return out
    T_hand_leg = inv(Th[j])                                              # 맞물림 순간 T_H_leg = I
    info["grasps"] = [dict(run=[int(runs[r0][0]), int(runs[r0][1])], calib_frame=int(j))]
    leg = out.T_leg
    for k in range(runs[r0][0], runs[r0][1] + 1):
        if ok[k]:
            leg[k] = Th[k] @ T_hand_leg
    for r in range(r0 + 1, len(runs)):                                    # 이후 파지: 직전 파지 끝 다리 자세에서 다시 정함
        a_prev_end = runs[r - 1][1]
        last = next((i for i in range(a_prev_end, runs[r - 1][0] - 1, -1) if np.isfinite(leg[i]).all()), None)
        a = runs[r][0]
        j = nearest_ok(a, *runs[r])
        if last is None or j is None:
            info["excluded_reasons"].append(f"파지 {r} 변환을 정할 수 없음 (결측)")
            break
        for i in range(a_prev_end + 1, a):                                # 손 뗀 동안 다리 정지
            leg[i] = leg[last]; out.origin[i] = "human_pause"
        T_hand_leg = inv(Th[j]) @ leg[last]
        info["grasps"].append(dict(run=[int(a), int(runs[r][1])], calib_frame=int(j)))
        for k in range(a, runs[r][1] + 1):
            if ok[k]:
                leg[k] = Th[k] @ T_hand_leg
    # 시작: 맞물림 구간 안에서 다리 끝이 구멍 start_radius 안에 처음 든 프레임
    first = next((k for k in range(runs[r0][0], ie + 1) if np.isfinite(leg[k]).all() and np.linalg.norm(leg[k][:3, 3]) <= c.start_radius_m), ie)
    leg[:first] = np.nan
    # 맞물린 뒤 2 자유도 투영 + 구속 잔차
    out.engaged[ie:] = True
    th_raw = np.full(N, np.nan); res_tip = np.full(N, np.nan); res_ang = np.full(N, np.nan)
    for k in range(ie, N):
        if not np.isfinite(leg[k]).all():
            continue
        tip, Rl = leg[k][:3, 3], leg[k][:3, :3]
        res_tip[k] = np.hypot(tip[0], tip[1])
        res_ang[k] = np.degrees(np.arccos(np.clip(Rl[2, 2], -1, 1)))
        th_raw[k] = np.arctan2(Rl[1, 0], Rl[0, 0])
        out.progress[k] = float(np.clip(tip[2], 0.0, c.seat_depth))
    good = np.isfinite(th_raw)
    if good.any():
        th = th_raw.copy(); th[good] = np.unwrap(th_raw[good]); out.theta = th
    bad = (res_tip > c.resid_tip_flag_m) | (res_ang > c.resid_ang_flag_deg)
    out.flags[np.nan_to_num(bad, nan=0).astype(bool)] |= F_RESID
    for k in range(ie, N):
        if np.isfinite(out.theta[k]):
            out.T_leg[k] = se3(Rotation.from_euler("z", out.theta[k]).as_matrix(), [0, 0, out.progress[k]])
        else:
            out.T_leg[k] = np.nan
    keep_until = max((b for a, b in runs[r0:]), default=ie)
    out.T_leg[keep_until + 1:] = np.nan
    info["constraint_residual"] = dict(tip_mm_median=float(np.nanmedian(res_tip) * 1000) if np.isfinite(res_tip).any() else None,
                                       tip_mm_max=float(np.nanmax(res_tip) * 1000) if np.isfinite(res_tip).any() else None,
                                       axis_deg_median=float(np.nanmedian(res_ang)) if np.isfinite(res_ang).any() else None,
                                       note="자기 일관성 지표 (다리는 물리적으로 축에 묶여 있어야 함). 정답 대비 정확도 아님")
    win = np.isfinite(out.T_leg).all(axis=(1, 2)) | (out.origin == "human_pause")
    lo, hi = (np.where(win)[0][[0, -1]] if win.any() else (0, -1))
    key = np.array([p in KEY_PHASES for p in ph])
    if np.any(longgap[lo:hi + 1] & key[lo:hi + 1]):
        info["excluded_reasons"].append("key_phase_long_gap: 넣기·맞물림·돌리기 구간에 긴 결측")
    info["window"] = [int(lo), int(hi)]
    info["turns_estimated"] = float((np.nanmax(out.theta) - np.nanmin(out.theta)) / (2 * np.pi)) if np.isfinite(out.theta).any() else None
    return out


def flag_summary(flags):
    return {name: int(np.sum((flags & b) > 0)) for b, name in FLAG_NAMES.items()}
