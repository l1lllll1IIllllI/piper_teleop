"""손 추적 오차 측정 — 원본 HumanTracker (RealSense + MediaPipe) 를 그대로 돌리고, 손등에 붙인 ArUco 표식을 기준으로 기록 (2026-11-16).

기준 (Ground Truth) 과 한계
    - 기준 = 손등에 단단히 붙인 ArUco 표식의 카메라 자세 (OpenCV solvePnP, IPPE_SQUARE). 같은 RealSense 컬러 영상이라 '독립 센서' 는 아니지만
      MediaPipe·depth 와는 다른 계산이다. 표식 중심의 depth 센서 깊이도 함께 남겨 PnP 와의 차이 (= 기준 자체의 불확실성) 를 보고한다.
    - 표식 → 손바닥 점의 고정 오프셋은 모름 → 분석에서 앞 절반으로 맞추고 뒤 절반에서 오차를 잰다. 그래서 '상수 편향' 은 이 측정으로 안 보이고,
      움직임에 따라 변하는 오차 (깊이 흔들림·떨림·지연·자세 의존 오차) 만 보인다.
    - 원본 파일은 고치지 않는다. depth 프레임은 tracker.align 을 감싸 원본이 처리한 같은 프레임을 엿봐서 얻는다.
무엇을 남기나 (프레임마다): 손바닥 점 (원본 raw palm_cam, teleop 이 쓰는 필터된 palm 을 카메라 좌표로 되돌린 값), 손 방향 R_hand_cam,
    표식 자세 (R, t), 표식 중심 depth 점, 재투영 오차. 영상은 기본으로 저장하지 않음 (--save-video 로만).

절차 (안내서 HW_MEASURE_GUIDE.md): 표식 인쇄 → 실제 한 변 길이를 자로 재서 --marker-mm → 손등에 붙임 → phase 별로 기록
    static (5 자리 × 5 s 정지) · slow (20 cm 안에서 천천히 30 s) · teleop (평소 조종 빠르기 30 s).
    python hand_tracking.py --make-marker runs/aruco_4x4_id0.png               (인쇄용 그림)
    python hand_tracking.py --phase slow --marker-mm 40.0 --out runs/hand_slow_001.npz
    python analyze_measure.py hand runs/hand_slow_001.npz
⚠️ 작성자는 실제 RealSense 로 돌려 본 적 없음 (이 PC 에 카메라·pyrealsense2 없음). 표식 검출·자세 계산과 분석은 합성 영상·합성 궤적으로만 시험.
"""
from __future__ import annotations

import argparse
import os
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import hw_common as H  # noqa: E402

DICTS = {"4X4_50": cv2.aruco.DICT_4X4_50, "5X5_50": cv2.aruco.DICT_5X5_50, "6X6_50": cv2.aruco.DICT_6X6_50}


def make_marker_image(path, dict_name="4X4_50", marker_id=0, px=800, border_px=100):
    """인쇄용 표식 그림 (흰 여백 포함). 인쇄 뒤 검은 사각형 한 변을 자로 재서 --marker-mm 로 줄 것."""
    D = cv2.aruco.getPredefinedDictionary(DICTS[dict_name])
    m = cv2.aruco.generateImageMarker(D, marker_id, px)
    img = cv2.copyMakeBorder(m, border_px, border_px, border_px, border_px, cv2.BORDER_CONSTANT, value=255)
    cv2.imwrite(path, img)
    return img


class MarkerDetector:
    def __init__(self, K, dist, size_m, dict_name="4X4_50", marker_id=0):
        D = cv2.aruco.getPredefinedDictionary(DICTS[dict_name])
        P = cv2.aruco.DetectorParameters()
        P.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.det = cv2.aruco.ArucoDetector(D, P)
        self.K, self.dist, self.id = np.asarray(K, float), np.asarray(dist, float), int(marker_id)
        h = size_m / 2.0
        self.obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)      # IPPE_SQUARE 의 꼭짓점 순서

    def __call__(self, img):
        """반환 dict(ok, R (3,3), t (3,), center_px (2,), reproj_px) — 표식 좌표: 중심 원점, z = 표식 면 법선 (카메라 쪽 반대)."""
        gray = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.det.detectMarkers(gray)
        if ids is None or self.id not in ids.ravel():
            return dict(ok=False)
        c = corners[int(np.flatnonzero(ids.ravel() == self.id)[0])].reshape(4, 2).astype(np.float32)
        ok, rvec, tvec = cv2.solvePnP(self.obj, c, self.K, self.dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            return dict(ok=False)
        proj, _ = cv2.projectPoints(self.obj, rvec, tvec, self.K, self.dist)
        err = float(np.sqrt(np.mean(np.sum((proj.reshape(4, 2) - c) ** 2, axis=1))))
        R, _ = cv2.Rodrigues(rvec)
        return dict(ok=True, R=R, t=tvec.ravel(), center_px=c.mean(axis=0), reproj_px=err, corners=c)


class AlignTap:
    """원본 tracker.align 을 감싸 처리한 프레임을 하나 남겨 둠 (원본 동작은 그대로)."""

    def __init__(self, align):
        self.align, self.last = align, None

    def process(self, frames):
        out = self.align.process(frames)
        self.last = out
        return out


def intr_to_K(intr):
    K = np.array([[intr.fx, 0, intr.ppx], [0, intr.fy, intr.ppy], [0, 0, 1.0]])
    return K, np.asarray(list(intr.coeffs)[:5], float)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0], formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("--make-marker", default=None, help="인쇄용 표식 PNG 만 만들고 끝")
    ap.add_argument("--dict", default="4X4_50", choices=list(DICTS))
    ap.add_argument("--id", type=int, default=0)
    ap.add_argument("--marker-mm", type=float, default=None, help="인쇄한 표식 검은 사각형 한 변 (자로 잰 값, mm)")
    ap.add_argument("--side", choices=["left", "right"], default="right")
    ap.add_argument("--phase", default="slow", help="기록 이름표 (static | slow | teleop 등)")
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--camera-pitch", type=float, default=None, help="원본 HumanTracker 인자 (생략 = IMU)")
    ap.add_argument("--palm", choices=["region", "plane", "patch"], default="region", help="원본 HumanTracker 의 palm_method")
    ap.add_argument("--no-show", action="store_true")
    ap.add_argument("--save-video", default=None, help="컬러 영상 저장 (.mp4) — 얼굴이 찍힐 수 있으니 필요할 때만")
    ap.add_argument("--note", default="")
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    if a.make_marker:
        H.refuse_overwrite(a.make_marker)
        make_marker_image(a.make_marker, a.dict, a.id)
        print(f"표식 그림: {a.make_marker} — 여백 포함 100 % 크기로 인쇄한 뒤 검은 사각형 한 변을 자로 재서 --marker-mm 에 주세요")
        return 0
    if a.out is None or a.marker_mm is None:
        raise SystemExit("--out 과 --marker-mm 가 필요합니다")
    H.refuse_overwrite(a.out)
    H.load_upstream(real_tracker=True)
    import human_tracker as HT
    tr = HT.HumanTracker(sides=(a.side,), camera_pitch_deg=a.camera_pitch, palm_method=a.palm)
    tap = AlignTap(tr.align)
    tr.align = tap
    K, dist = intr_to_K(tr.intr)
    det = MarkerDetector(K, dist, a.marker_mm / 1000.0, a.dict, a.id)
    vw = None
    if a.save_video:
        H.refuse_overwrite(a.save_video)
        vw = cv2.VideoWriter(a.save_video, cv2.VideoWriter_fourcc(*"mp4v"), 30, (tr.width, tr.height))
    rec = {k: [] for k in ("t", "hand_valid", "palm_cam", "palm_filt_cam", "R_hand_cam", "marker_ok", "marker_t", "marker_R", "marker_depth_t", "reproj_px")}
    nan3, nanR = np.full(3, np.nan), np.full((3, 3), np.nan)
    print(f"{a.seconds:.0f} s 기록 ({a.phase}). 화면 창에서 q 로 먼저 끝낼 수 있음")
    t0 = time.perf_counter()
    try:
        while time.perf_counter() - t0 < a.seconds:
            color, states = tr.read()
            st = states[a.side]
            depth_m = np.asanyarray(tap.last.get_depth_frame().get_data()).astype(np.float32) * tr.depth_scale
            m = det(color)
            rec["t"].append(st.t - t0 if st.t else time.perf_counter() - t0)
            rec["hand_valid"].append(bool(st.hand_valid))
            rec["palm_cam"].append(st.palm_cam if st.hand_valid else nan3)
            rec["palm_filt_cam"].append(tr.C.T @ st.palm if st.hand_valid and st.palm is not None else nan3)
            rec["R_hand_cam"].append(st.R_hand_cam if st.hand_valid else nanR)
            rec["marker_ok"].append(bool(m["ok"]))
            rec["marker_t"].append(m["t"] if m["ok"] else nan3)
            rec["marker_R"].append(m["R"] if m["ok"] else nanR)
            pd = tr._point3d(depth_m, *m["center_px"]) if m["ok"] else None          # 원본의 depth → 3D 와 같은 계산 (중심 9×9 중앙값)
            rec["marker_depth_t"].append(pd if pd is not None else nan3)
            rec["reproj_px"].append(m.get("reproj_px", np.nan))
            if vw is not None:
                vw.write(color)
            if not a.no_show:
                img = color.copy()
                tr.draw(img, states)
                if m["ok"]:
                    cv2.polylines(img, [m["corners"].astype(np.int32)], True, (0, 255, 255), 2)
                    cv2.drawFrameAxes(img, K, dist, cv2.Rodrigues(m["R"])[0], m["t"], a.marker_mm / 1000.0)
                cv2.putText(img, f"{a.phase} {time.perf_counter() - t0:4.1f}/{a.seconds:.0f}s hand {st.hand_valid} marker {m['ok']}", (8, 20),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
                cv2.imshow("hand_tracking (q: stop)", img)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
    except KeyboardInterrupt:
        pass
    finally:
        if vw is not None:
            vw.release()
        cv2.destroyAllWindows()
        tr.close()
    arrays = {k: np.array(v) for k, v in rec.items()}
    meta = dict(script="hand_tracking.py", phase=a.phase, side=a.side, marker_mm=a.marker_mm, dict=a.dict, marker_id=a.id, palm_method=a.palm,
                camera=dict(width=tr.width, height=tr.height, K=K, dist=dist, pitch_deg=tr.camera_pitch_deg, tilt_source=tr.tilt_source),
                body_C=tr.C, note=a.note, frames=len(rec["t"]))
    H.save_record(a.out, meta, **arrays)
    print(f"저장: {a.out}  ({len(rec['t'])} 프레임, 손 {np.mean(arrays['hand_valid']):.0%}, 표식 {np.mean(arrays['marker_ok']):.0%})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
