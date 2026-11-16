"""촬영 테이크 품질 검사 (2026-11-02, exp006 B). 실제 영상이 없어 기준값은 '초기값' 이다 — 첫 실촬영 뒤 조정하고 바꾼 이력을 남긴다.

검사 항목 (각각 value · threshold · status ∈ pass / warn / fail / skip):
  meta        필수 메타데이터 (video_io.REQUIRED_META), split_group·scale_reference 기록 여부
  timing      타임스탬프 단조 증가, 중앙 간격 vs 명목 fps, 끊김(간격 > 1.5 × 중앙) 수·최장, 시간 출처
  sync        RGB–깊이 시각 차 (깊이가 있을 때)
  image       표본 프레임의 흐림(라플라시안 분산), 어두운/포화 화소 비율
  depth       유효 깊이 비율(0 아님 & 범위 안), 중앙 깊이
  marker      ArUco/AprilTag/ChArUco 검출 — 처음 marker_window_s 동안 검출 비율(축척·좌표 기준), 전 구간 마커 중심 이동(카메라 고정 확인)
  hands       (선택, MediaPipe) 표본 프레임 손 검출 비율, 최장 미검출 구간
  annotations 라벨 이름·시간 범위·구간 겹침, 필수 사건(full_seat 또는 abort)
최종 status: fail 이 하나라도 있으면 reject, warn 만 있으면 usable_with_warnings, 아니면 usable.
이 검사는 '데이터로 쓸 수 있는가' 만 본다. 조립 성공·추정 정확도는 판정하지 않는다 (정답 없음).
"""
from __future__ import annotations
import json, os, time
from dataclasses import dataclass, asdict
import numpy as np
import cv2
from casil.single_arm.video_io import load_take, get_path, REQUIRED_META, PHASE_LABELS, EVENT_TYPES

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
MP_MODEL = os.path.join(ROOT, "models", "mediapipe", "hand_landmarker.task")


@dataclass
class QCConfig:                                  # 초기값 ⚠️ 실촬영 전 — 근거는 각 주석
    sample_every_s: float = 0.5
    max_gap_factor: float = 1.5                  # 간격 > 1.5 × 중앙 간격 = 끊김
    max_gaps_warn: int = 3
    longest_gap_fail_s: float = 0.5              # 0.5 s 넘게 끊기면 삽입·회전 순간을 놓칠 수 있음
    fps_tol: float = 0.1                         # 실측 fps 가 명목과 10 % 넘게 다르면 경고
    sync_warn_s: float = 0.02                    # RGB–깊이 20 ms (30 fps 프레임 간격의 약 2/3)
    sync_fail_s: float = 0.05
    blur_warn: float = 50.0                      # 라플라시안 분산 (회색조). 낮을수록 흐림. 해상도·장면에 따라 다름
    blur_frac_fail: float = 0.3                  # 표본의 30 % 넘게 흐리면 fail
    dark_px: int = 15
    sat_px: int = 250
    bad_px_frac_warn: float = 0.25
    depth_min_m: float = 0.1
    depth_max_m: float = 2.0
    depth_valid_warn: float = 0.6
    depth_valid_fail: float = 0.3
    marker_dict: str = "DICT_APRILTAG_36h11"
    marker_window_s: float = 5.0                 # 촬영 시작 5 s 동안 기준 마커가 보여야 함 (capture_guide)
    marker_detect_warn: float = 0.8
    marker_drift_warn_px: float = 3.0            # 고정 카메라에서 마커 중심이 3 px 넘게 움직이면 카메라 흔들림 의심
    hands: bool = False
    hand_detect_warn: float = 0.7
    hand_missing_warn_s: float = 1.0


def _st(ok, warn=False):
    return "pass" if ok else ("warn" if warn else "fail")


def check_meta(take):
    missing = [k for k in REQUIRED_META if get_path(take.meta, k) in (None, "", [])]
    split = get_path(take.meta, "split_group")
    return dict(missing=missing, status="pass" if not missing else "fail",
                note=None if split is None else f"split_group={split} (분할은 video_split 도구가 그룹 단위로)")


def check_timing(take, c: QCConfig):
    t = take.t_rgb
    out = dict(n_frames=take.n_frames, time_source=take.time_source, duration_s=float(t[-1] - t[0]) if len(t) > 1 else 0.0)
    if len(t) < 3:
        out.update(status="fail", reason="프레임 3 개 미만"); return out
    dt = np.diff(t)
    mono = bool(np.all(dt > 0))
    med = float(np.median(dt))
    gaps = dt > c.max_gap_factor * med
    fps_nom = get_path(take.meta, "camera.fps_nominal")
    fps_meas = 1.0 / med if med > 0 else 0.0
    out.update(monotonic=mono, median_dt_s=med, fps_measured=fps_meas, fps_nominal=fps_nom,
               n_gaps=int(gaps.sum()), longest_gap_s=float(dt.max()),
               gap_times_s=[round(float(t[i]), 3) for i in np.where(gaps)[0][:20]])
    st = "pass"
    if not mono or out["longest_gap_s"] > c.longest_gap_fail_s:
        st = "fail"
    elif out["n_gaps"] > c.max_gaps_warn or (fps_nom and abs(fps_meas - fps_nom) / fps_nom > c.fps_tol) or take.time_source == "nominal_fps":
        st = "warn"
    if take.time_source == "container_pts":
        out["note"] = "장치 시각이 아니라 컨테이너 표시 시각 — 휴대폰 가변 프레임률이면 실제 촬영 간격과 다를 수 있음"
    out["status"] = st
    return out


def check_sync(take, c: QCConfig):
    if take.t_depth is None:
        return dict(status="skip", reason="깊이 시각 없음" if take.has_depth else "깊이 없음")
    d = np.abs(take.t_depth - take.t_rgb)
    d = d[np.isfinite(d)]
    if not len(d):
        return dict(status="fail", reason="깊이 시각 모두 비어 있음")
    p95 = float(np.percentile(d, 95))
    return dict(median_s=float(np.median(d)), p95_s=p95, max_s=float(d.max()),
                status="fail" if p95 > c.sync_fail_s else ("warn" if p95 > c.sync_warn_s else "pass"))


def _detector(name):
    a = cv2.aruco
    return a.ArucoDetector(a.getPredefinedDictionary(getattr(a, name)), a.DetectorParameters())


def run_qc(take_dir, cfg: QCConfig | None = None):
    c = cfg or QCConfig()
    t0 = time.time()
    take = load_take(take_dir)
    rep = dict(take_dir=take.root, take_id=take.meta.get("take_id"), checked_at=time.strftime("%Y-%m-%d %H:%M:%S"),
               qc_config=asdict(c), checks={})
    ck = rep["checks"]
    ck["meta"] = check_meta(take)
    ck["timing"] = check_timing(take, c)
    ck["sync"] = check_sync(take, c)
    dur = float(take.t_rgb[-1]) if take.n_frames else 0.0
    med_dt = ck["timing"].get("median_dt_s") or (1 / 30)
    stride = max(1, int(round(c.sample_every_s / med_dt)))
    det = _detector(c.marker_dict)
    hand_lm = None
    if c.hands:
        from mediapipe.tasks import python as mpt
        from mediapipe.tasks.python import vision
        import mediapipe as mp
        hand_lm = vision.HandLandmarker.create_from_options(vision.HandLandmarkerOptions(
            base_options=mpt.BaseOptions(model_asset_path=MP_MODEL), running_mode=vision.RunningMode.VIDEO, num_hands=2))
    blur, bad, dvalid, dmed, mk_t, mk_hit, mk_ctr, hand_t, hand_n = [], [], [], [], [], [], [], [], []
    for fr in take.frames(stride=stride, with_depth=take.has_depth):
        g = cv2.cvtColor(fr.rgb, cv2.COLOR_RGB2GRAY)
        blur.append(float(cv2.Laplacian(g, cv2.CV_64F).var()))
        bad.append(float(np.mean((g < c.dark_px) | (g > c.sat_px))))
        if fr.depth_m is not None:
            v = (fr.depth_m > c.depth_min_m) & (fr.depth_m < c.depth_max_m)
            dvalid.append(float(v.mean()))
            if v.any():
                dmed.append(float(np.median(fr.depth_m[v])))
        corners, ids, _ = det.detectMarkers(g)
        mk_t.append(fr.t); mk_hit.append(ids is not None and len(ids) > 0)
        if ids is not None and len(ids):
            mk_ctr.append((int(ids.flatten()[0]), np.asarray(corners[0]).reshape(-1, 2).mean(0)))
        if hand_lm is not None:
            import mediapipe as mp
            res = hand_lm.detect_for_video(mp.Image(image_format=mp.ImageFormat.SRGB, data=np.ascontiguousarray(fr.rgb)), int(fr.t * 1000))
            hand_t.append(fr.t); hand_n.append(len(res.hand_landmarks))
    blur = np.array(blur); bad = np.array(bad)
    blurry = float(np.mean(blur < c.blur_warn)) if len(blur) else 1.0
    ck["image"] = dict(n_sampled=len(blur), blur_median=float(np.median(blur)) if len(blur) else None, blurry_frac=blurry,
                       bad_px_frac_median=float(np.median(bad)) if len(bad) else None,
                       status="fail" if blurry > c.blur_frac_fail else ("warn" if blurry > 0 or (len(bad) and np.median(bad) > c.bad_px_frac_warn) else "pass"))
    if take.has_depth:
        dv = float(np.median(dvalid)) if dvalid else 0.0
        ck["depth"] = dict(valid_frac_median=dv, depth_median_m=float(np.median(dmed)) if dmed else None,
                           aligned_to_color=get_path(take.meta, "camera.depth_aligned_to_color"),
                           status="fail" if dv < c.depth_valid_fail else ("warn" if dv < c.depth_valid_warn else "pass"))
    else:
        ck["depth"] = dict(status="skip", reason="깊이 없음 (RGB 전용 — 축척은 기준 마커·자로만)")
    mk_t = np.array(mk_t); mk_hit = np.array(mk_hit, bool)
    win = mk_t <= c.marker_window_s
    rate0 = float(mk_hit[win].mean()) if win.any() else 0.0
    drift = None
    if mk_ctr:
        first_id = mk_ctr[0][0]
        pts = np.array([p for i, p in mk_ctr if i == first_id])
        drift = float(np.max(np.linalg.norm(pts - pts[0], axis=1))) if len(pts) > 1 else 0.0
    ref = get_path(take.meta, "scale_reference.type")
    st = "pass" if rate0 >= c.marker_detect_warn else "warn"
    if drift is not None and drift > c.marker_drift_warn_px and get_path(take.meta, "camera.mount") == "static":
        st = "warn"
    if rate0 == 0 and ref in ("apriltag", "charuco", "aruco"):
        st = "fail"
    ck["marker"] = dict(dict_name=c.marker_dict, detect_rate_first_window=rate0, detect_rate_all=float(mk_hit.mean()) if len(mk_hit) else 0.0,
                        center_drift_px=drift, scale_reference=ref, status=st)
    if hand_lm is not None:
        hn = np.array(hand_n); ht = np.array(hand_t)
        miss = hn == 0
        longest, cur, start = 0.0, 0, None
        for k in range(len(miss)):
            if miss[k]:
                start = ht[k] if start is None else start
                longest = max(longest, ht[k] - start + c.sample_every_s)
            else:
                start = None
        rate = float(np.mean(hn > 0)) if len(hn) else 0.0
        ck["hands"] = dict(detect_rate=rate, both_hands_rate=float(np.mean(hn >= 2)) if len(hn) else 0.0, longest_missing_s=float(longest),
                           status="warn" if rate < c.hand_detect_warn or longest > c.hand_missing_warn_s else "pass",
                           note="미검출 구간은 annotations 의 hand_occluded 사건과 대조할 것 (가림 기록 누락 확인)")
    else:
        ck["hands"] = dict(status="skip", reason="--hands 꺼짐")
    ck["annotations"] = check_annotations(take, dur)
    sts = [v["status"] for v in ck.values()]
    rep["status"] = "reject" if "fail" in sts else ("usable_with_warnings" if "warn" in sts else "usable")
    rep["secs"] = round(time.time() - t0, 2)
    return rep


def check_annotations(take, dur):
    a = take.annotations
    if a is None:
        return dict(status="warn", reason="annotations.json 없음 — 구간 라벨 없이는 학습 데이터로 못 씀 (촬영 직후 작성)")
    errs, warns = [], []
    segs = sorted(a.get("segments", []), key=lambda s: s.get("t0", 0))
    for s in segs:
        if s.get("label") not in PHASE_LABELS:
            errs.append(f"알 수 없는 구간 라벨 {s.get('label')}")
        if not (0 <= s.get("t0", -1) < s.get("t1", -1) <= dur + 1e-3):
            errs.append(f"구간 시간 범위 오류 {s}")
        if s.get("source", "human_demo") not in ("human_demo", "annotator_added"):
            errs.append(f"구간 source 는 human_demo / annotator_added: {s}")
    for s0, s1 in zip(segs, segs[1:]):
        if s1["t0"] < s0["t1"] - 1e-6:
            errs.append(f"구간 겹침 {s0['label']}→{s1['label']} @ {s1['t0']}")
    evs = a.get("events", [])
    for e in evs:
        if e.get("type") not in EVENT_TYPES:
            errs.append(f"알 수 없는 사건 {e.get('type')}")
        if not (0 <= e.get("t", -1) <= dur + 1e-3):
            errs.append(f"사건 시각 범위 오류 {e}")
    types = {e.get("type") for e in evs}
    if not types & {"full_seat", "abort"}:
        warns.append("full_seat 또는 abort 사건 없음 — 체결 끝 여부 미기록")
    for k in ("hand_occluded", "hole_occluded", "out_of_view"):
        if (f"{k}_start" in types) != (f"{k}_end" in types):
            warns.append(f"{k} 시작/끝 짝 없음")
    if a.get("outcome") not in ("full_seat", "partial", "failed", "aborted"):
        warns.append("outcome 미기록 (full_seat / partial / failed / aborted)")
    return dict(n_segments=len(segs), n_events=len(evs), errors=errs, warnings=warns,
                status="fail" if errs else ("warn" if warns else "pass"))
