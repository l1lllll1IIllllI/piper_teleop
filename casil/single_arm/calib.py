"""좌표·축척 보정 (2026-11-02, exp006 C). 손의 2D 좌표를 보정 없이 로봇 3D 로 쓰지 않기 위한 층.

좌표계 사슬:  카메라 C  →(T_tag_cam: AprilTag PnP)→  마커 tag  →(T_tag_hole: 자·캘리퍼 실측, take.json scene_frame)→  구멍 H
  구멍 좌표계 H: 원점 = 구멍 입구 중심, z = 결합축 d (스터드가 들어가는 방향), x·y = 축 둘레 임의 기준 (frame_from_axis).
로봇 쪽:  H →(T_base_hole: 배치 실측 또는 reach 레이아웃)→ 로봇 베이스.  사람 장면과 로봇 장면은 '구멍' 으로만 연결된다.
깊이 축척: 단안 추정 깊이(MoGe-2)는 축척 오차가 있다 → 같은 프레임에서 마커 PnP 거리 / 추정 깊이 비로 s 를 구해 카메라 좌표 위치에 곱한다.
  RGB-D 실측 깊이면 s = 1. 마커가 없으면 보정 불가 → 'uncalibrated' 로 표시하고 로봇 데이터를 만들지 않는다 (개발 확인용만).
"""
from __future__ import annotations
import numpy as np
import cv2
from casil.single_arm.reach import frame_from_axis


def se3(R=None, p=None):
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    if p is not None:
        T[:3, 3] = p
    return T


def inv(T):
    Ti = np.eye(4); Ti[:3, :3] = T[:3, :3].T; Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def quat_wxyz_to_R(q):
    w, x, y, z = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def hole_frame(hole, d, ref_yaw=0.0):
    """구멍 좌표계 → 부모 좌표계 변환 (원점 hole, z = d)."""
    return se3(frame_from_axis(d, ref_yaw), np.asarray(hole, float))


def tag_object_points(size):
    s = size / 2
    return np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float64)    # OpenCV ArUco 모서리 순서 (왼위·오위·오아·왼아)


def estimate_tag_pose(gray_frames, K, tag_size, dict_name="DICT_APRILTAG_36h11", tag_id=None, dist=None):
    """고정 카메라 여러 프레임에서 마커 자세 (카메라 좌표 → 반환 T_cam_tag). 프레임별 IPPE 해의 위치 중앙값·회전은 중앙 프레임 해.
    반환 dict(T_cam_tag, n_used, reproj_px_median, pos_spread_mm) 또는 None (검출 없음)."""
    a = cv2.aruco
    prm = a.DetectorParameters()
    prm.cornerRefinementMethod = a.CORNER_REFINE_SUBPIX        # 기본(NONE)은 정수 화소 모서리 → 68 px 마커에서 위치 12 mm 오차 (합성 시험 2026-11-02)
    det = a.ArucoDetector(a.getPredefinedDictionary(getattr(a, dict_name)), prm)
    Km = np.array([[K["fx"], 0, K["cx"]], [0, K["fy"], K["cy"]], [0, 0, 1.0]])
    D = np.zeros(5) if dist is None else np.asarray(dist, float)
    obj = tag_object_points(tag_size)
    sols = []
    for g in gray_frames:
        corners, ids, _ = det.detectMarkers(g)
        if ids is None:
            continue
        for c, i in zip(corners, ids.flatten()):
            if tag_id is not None and int(i) != tag_id:
                continue
            img = np.asarray(c, np.float64).reshape(4, 2)
            ok, rvec, tvec = cv2.solvePnP(obj, img, Km, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok:
                continue
            proj, _ = cv2.projectPoints(obj, rvec, tvec, Km, D)
            err = float(np.mean(np.linalg.norm(proj.reshape(4, 2) - img, axis=1)))
            R, _ = cv2.Rodrigues(rvec)
            sols.append((se3(R, tvec.flatten()), err))
            break
    if not sols:
        return None
    P = np.array([s[0][:3, 3] for s in sols])
    med = np.median(P, 0)
    k = int(np.argmin(np.linalg.norm(P - med, axis=1)))
    T = sols[k][0].copy(); T[:3, 3] = med
    return dict(T_cam_tag=T, n_used=len(sols), reproj_px_median=float(np.median([s[1] for s in sols])),
                pos_spread_mm=float(1000 * np.max(np.linalg.norm(P - med, axis=1))))


def depth_scale_from_tag(T_cam_tag, est_depth_at_tag_center):
    """단안 추정 깊이의 축척 보정 s = (마커 PnP 광축 거리) / (같은 화소의 추정 깊이). 여러 프레임이면 중앙값을 넘길 것."""
    return float(T_cam_tag[2, 3] / est_depth_at_tag_center)


class SceneCalib:
    """카메라 좌표 손 자세 → 구멍 좌표계.  mode: 'tag' (보정됨) | 'uncalibrated' (중력 정렬만, 로봇 데이터 생성 금지)."""

    def __init__(self, mode, T_cam_tag=None, T_tag_hole=None, depth_scale=1.0, up_cam=None, origin_cam=None, info=None):
        self.mode, self.s, self.info = mode, float(depth_scale), info or {}
        if mode == "tag":
            assert T_cam_tag is not None and T_tag_hole is not None
            self.T_hole_cam = inv(T_tag_hole) @ inv(T_cam_tag)
        elif mode == "uncalibrated":
            up = np.asarray(up_cam, float); up /= np.linalg.norm(up)
            R = frame_from_axis(-up, 0.0)                    # z = 아래(중력) — 수직 삽입을 가정한 표시용 좌표일 뿐
            self.T_hole_cam = inv(se3(R, np.asarray(origin_cam, float)))
        else:
            raise ValueError(mode)

    @property
    def calibrated(self):
        return self.mode == "tag"

    def pose(self, p_cam, R_cam):
        """카메라 좌표 (위치 m, 회전) → 구멍 좌표 4×4. 위치에 깊이 축척 s 적용."""
        return self.T_hole_cam @ se3(R_cam, self.s * np.asarray(p_cam, float))
