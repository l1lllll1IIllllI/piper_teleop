"""단안 RGB 영상 → 양손 3D 궤적 (Windows 네이티브 베이스라인: MediaPipe Hand Landmarker + MoGe-2 metric 깊이).

좌표계
- 카메라 좌표: x 오른쪽, y 아래, z 앞 (m). 내부 파라미터는 주어지면 사용(IKEA ASM ColorIns.txt), 없으면 MoGe-2 추정.
- 손 관절 21 개 (MediaPipe 순서 = MANO/OpenPose 손 순서와 같음: 0 손목, 4 엄지 끝, 5 검지 뿌리, 8 검지 끝, 9 중지 뿌리, 17 새끼 뿌리).

3D 복원 (프레임·손마다)
- 2D: MediaPipe 이미지 좌표 관절 (자동 관심 영역을 잘라 확대해 검출 → 원본 좌표로 되돌림)
- 손 모양: MediaPipe world landmarks (미터, 손 중심 원점, 카메라 축 정렬로 가정 — 재투영 오차로 확인해 기록)
- 깊이 A (주): MoGe-2 metric 깊이 맵의 손목 주변 중앙값 → 손목 = 광선 × 깊이, 나머지 관절 = 손목 + (world_j − world_wrist)
- 깊이 B (교차 확인): world landmarks 를 2D 관절에 맞추는 평행이동(선형 최소제곱) → 손 크기 기반 깊이
- |A − B| 를 신뢰도 지표로 기록 (정답 아님)
중력: MoGe 점군에서 위쪽을 향한 가장 큰 평면(RANSAC) 의 법선 = 위 방향.
결측·미구현: 검출 안 된 손은 NaN, 물체 자세·접촉은 이 베이스라인에서 추정하지 않음(missing 으로 기록).
"""
from __future__ import annotations
import math
from dataclasses import dataclass, field
from pathlib import Path
import numpy as np
import cv2

ROOT = Path(__file__).resolve().parents[2]
MP_MODEL = ROOT / "models" / "mediapipe" / "hand_landmarker.task"
MOGE_MODEL = ROOT / "models" / "moge2" / "model.pt"


@dataclass
class ExtractConfig:
    stride: int = 2                     # 처리 프레임 간격 (25 fps → 12.5 fps)
    roi_margin: float = 0.30            # 자동 관심 영역 여유 (비율)
    roi_upscale_to: int = 1280          # 관심 영역 긴 변을 이 크기로 확대해 검출 (작은 손 대응)
    moge_width: int = 960               # MoGe-2 입력 폭 (속도)
    det_conf: float = 0.3
    track_conf: float = 0.3
    depth_patch: int = 4                # 깊이 맵 손목 주변 반경 (MoGe 입력 해상도 픽셀)
    swap_guard_m: float = 0.10          # 좌우 라벨이 직전 위치와 반대로 붙으면 위치 기준으로 교정하는 임계
    handedness_mirrored: bool = False   # MediaPipe 라벨 반전 여부 (정답 손목으로 확인해 설정)


def auto_roi(video_path, n_samples=120, thresh_pct=93.0):
    """프레임 차이 에너지 상위 (100−thresh_pct)% 픽셀 중 가장 큰 연결 덩어리(사람·손)의 경계 상자.
    (상위 10% 는 잡음까지 들어가 화면 전체, 상위 2% 는 한 순간의 손 주변만 — IKEA ASM 에서 상위 7% + 여유 30% 가 작업 영역 전체를 덮음, 2026-10-28)"""
    cap = cv2.VideoCapture(str(video_path))
    N = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    idx = np.linspace(0, N - 2, n_samples).astype(int)
    acc = None
    for i in idx:
        cap.set(cv2.CAP_PROP_POS_FRAMES, int(i)); ok1, a = cap.read(); ok2, b = cap.read()
        if not (ok1 and ok2):
            continue
        dlt = cv2.absdiff(cv2.cvtColor(a, cv2.COLOR_BGR2GRAY), cv2.cvtColor(b, cv2.COLOR_BGR2GRAY)).astype(np.float32)
        acc = dlt if acc is None else acc + dlt
    cap.release()
    acc = cv2.GaussianBlur(acc, (0, 0), 15)
    mask = (acc > np.percentile(acc, thresh_pct)).astype(np.uint8)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(mask)
    k = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    x, y, w, h = stats[k, :4]
    return int(x), int(y), int(x + w), int(y + h)


class MoGe2:
    def __init__(self, path=MOGE_MODEL, device="cuda"):
        import torch
        from moge.model.v2 import MoGeModel
        self.torch = torch
        self.model = MoGeModel.from_pretrained(str(path)).to(device).eval()
        self.device = device

    def infer(self, rgb, fov_x_deg=None):
        t = self.torch.tensor(rgb / 255.0, dtype=self.torch.float32, device=self.device).permute(2, 0, 1)
        with self.torch.no_grad():
            out = self.model.infer(t, fov_x=fov_x_deg)
        return {k: (v.cpu().numpy() if hasattr(v, "cpu") else v) for k, v in out.items()}


def fit_up_plane(points, mask, rng, iters=300, tol=0.02, sub=20000):
    """MoGe 점군(카메라 좌표)에서 '위쪽'을 향한 가장 큰 평면 → 위 방향 법선 (카메라 y 아래 → 위는 -y 쪽)."""
    P = points[mask & np.isfinite(points).all(-1)]
    if len(P) < 500:
        return None, 0.0
    P = P[rng.choice(len(P), min(sub, len(P)), replace=False)]
    best_n, best_c = None, 0
    for _ in range(iters):
        a, b, c = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(b - a, c - a); nn = np.linalg.norm(n)
        if nn < 1e-9:
            continue
        n /= nn
        if n[1] > 0:
            n = -n                                   # 위(−y) 쪽을 향하게
        if n[1] > -0.5:                              # 수평면 후보만 (벽 제외)
            continue
        cnt = int(np.sum(np.abs((P - a) @ n) < tol))
        if cnt > best_c:
            best_n, best_c = n, cnt
    return best_n, best_c / len(P)


@dataclass
class HandTrack:
    side: str
    last_wrist: np.ndarray | None = None


class HandExtractor:
    def __init__(self, cfg: ExtractConfig | None = None, intrinsics=None):
        import mediapipe as mp
        from mediapipe.tasks import python as mpt
        from mediapipe.tasks.python import vision
        self.mp, self.vision = mp, vision
        self.cfg = cfg or ExtractConfig()
        opts = vision.HandLandmarkerOptions(base_options=mpt.BaseOptions(model_asset_path=str(MP_MODEL)),
                                            running_mode=vision.RunningMode.VIDEO, num_hands=2,
                                            min_hand_detection_confidence=self.cfg.det_conf,
                                            min_hand_presence_confidence=self.cfg.det_conf,
                                            min_tracking_confidence=self.cfg.track_conf)
        self.lm = vision.HandLandmarker.create_from_options(opts)
        self.K = intrinsics                       # dict fx, fy, cx, cy (원본 해상도) 또는 None
        self.moge = MoGe2()
        self.rng = np.random.default_rng(0)

    def detect(self, rgb_full, roi, ts_ms):
        x0, y0, x1, y1 = roi
        crop = rgb_full[y0:y1, x0:x1]
        s = self.cfg.roi_upscale_to / max(crop.shape[:2])
        crop = cv2.resize(crop, None, fx=s, fy=s, interpolation=cv2.INTER_LINEAR)
        res = self.lm.detect_for_video(self.mp.Image(image_format=self.mp.ImageFormat.SRGB, data=np.ascontiguousarray(crop)), ts_ms)
        hands = []
        for k in range(len(res.hand_landmarks)):
            uv = np.array([[p.x * crop.shape[1] / s + x0, p.y * crop.shape[0] / s + y0] for p in res.hand_landmarks[k]])
            W = np.array([[p.x, p.y, p.z] for p in res.hand_world_landmarks[k]])
            cat = res.handedness[k][0]
            label = cat.category_name.lower()
            if self.cfg.handedness_mirrored:
                label = {"left": "right", "right": "left"}[label]
            hands.append(dict(uv=uv, W=W, label=label, score=float(cat.score)))
        return hands

    def lift(self, hand, depth, scale_depth, K):
        """손 하나를 3D 로: 깊이 A(MoGe) 와 깊이 B(손 크기 PnP)."""
        fx, fy, cx, cy = K["fx"], K["fy"], K["cx"], K["cy"]
        uv, W = hand["uv"], hand["W"]
        # 깊이 A: 손목 주변 MoGe 깊이 중앙값
        u, v = uv[0] * scale_depth
        r = self.cfg.depth_patch
        H, Wd = depth.shape
        ui, vi = int(round(u)), int(round(v))
        patch = depth[max(0, vi - r):min(H, vi + r + 1), max(0, ui - r):min(Wd, ui + r + 1)]
        patch = patch[np.isfinite(patch) & (patch > 0)]
        dA = float(np.median(patch)) if patch.size else np.nan
        ray = np.array([(uv[0, 0] - cx) / fx, (uv[0, 1] - cy) / fy, 1.0])
        J_A = ray * dA + (W - W[0]) if np.isfinite(dA) else np.full((21, 3), np.nan)
        # 깊이 B: (X_j + t) 투영 = uv_j → t 에 대한 선형 최소제곱 (x: fx(Xx+tx) = (u−cx)(Xz+tz))
        A, b = [], []
        for j in range(21):
            X = W[j]; uu, vv = uv[j, 0] - cx, uv[j, 1] - cy
            A.append([fx, 0, -uu]); b.append(uu * X[2] - fx * X[0])
            A.append([0, fy, -vv]); b.append(vv * X[2] - fy * X[1])
        t, *_ = np.linalg.lstsq(np.array(A), np.array(b), rcond=None)
        J_B = W + t
        proj = lambda J: np.stack([fx * J[:, 0] / J[:, 2] + cx, fy * J[:, 1] / J[:, 2] + cy], 1)
        reproj_B = float(np.mean(np.linalg.norm(proj(J_B) - uv, axis=1)))
        reproj_A = float(np.mean(np.linalg.norm(proj(J_A) - uv, axis=1))) if np.isfinite(dA) else np.nan
        return J_A, dict(depth_A=dA, depth_B=float(J_B[0, 2]), reproj_A_px=reproj_A, reproj_B_px=reproj_B)

    def run(self, video_path, roi=None, start_s=0.0, dur_s=None, progress=None):
        cfg = self.cfg
        cap = cv2.VideoCapture(str(video_path))
        fps = cap.get(cv2.CAP_PROP_FPS); N = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
        Wimg, Himg = int(cap.get(3)), int(cap.get(4))
        f0 = int(start_s * fps); f1 = N if dur_s is None else min(N, f0 + int(dur_s * fps))
        roi = roi or auto_roi(video_path)
        rw, rh = roi[2] - roi[0], roi[3] - roi[1]
        roi = (max(0, int(roi[0] - cfg.roi_margin * rw)), max(0, int(roi[1] - cfg.roi_margin * rh)),
               min(Wimg, int(roi[2] + cfg.roi_margin * rw)), min(Himg, int(roi[3] + cfg.roi_margin * rh)))
        K = self.K
        fov_x = None if K is None else math.degrees(2 * math.atan(Wimg / (2 * K["fx"])))
        frames = list(range(f0, f1, cfg.stride))
        T = len(frames)
        out = dict(frames=np.array(frames), t=np.array(frames) / fps, joints={s: np.full((T, 21, 3), np.nan) for s in ("left", "right")},
                   uv={s: np.full((T, 21, 2), np.nan) for s in ("left", "right")}, score={s: np.full(T, np.nan) for s in ("left", "right")},
                   depth_A={s: np.full(T, np.nan) for s in ("left", "right")}, depth_B={s: np.full(T, np.nan) for s in ("left", "right")},
                   reproj_A={s: np.full(T, np.nan) for s in ("left", "right")}, reproj_B={s: np.full(T, np.nan) for s in ("left", "right")},
                   label_fixed={s: np.zeros(T, bool) for s in ("left", "right")}, up=[], plane_frac=[], roi=roi, fps=fps / cfg.stride,
                   src_fps=fps, size=(Wimg, Himg), K_src="given" if K is not None else "moge")
        tracks = {"left": HandTrack("left"), "right": HandTrack("right")}
        cap.set(cv2.CAP_PROP_POS_FRAMES, f0)
        fi = f0
        for k, fr in enumerate(frames):
            while fi < fr:
                cap.grab(); fi += 1
            ok, bgr = cap.read(); fi += 1
            if not ok:
                break
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            sd = cfg.moge_width / Wimg
            mo = self.moge.infer(cv2.resize(rgb, None, fx=sd, fy=sd, interpolation=cv2.INTER_AREA), fov_x)
            if K is None:                                    # MoGe 정규화 내부 파라미터 → 원본 픽셀
                Kn = mo["intrinsics"]
                K = dict(fx=float(Kn[0, 0] * Wimg), fy=float(Kn[1, 1] * Himg), cx=float(Kn[0, 2] * Wimg), cy=float(Kn[1, 2] * Himg))
            if k % 10 == 0:
                n, frac = fit_up_plane(mo["points"], mo["mask"] if "mask" in mo else np.ones(mo["depth"].shape, bool), self.rng)
                if n is not None:
                    out["up"].append(n); out["plane_frac"].append(frac)
            hands = self.detect(rgb, roi, int(fr * 1000 / fps))
            lifted = []
            for h in hands:
                J, info = self.lift(h, mo["depth"], sd, K)
                lifted.append((h, J, info))
            # 좌우 일관성: 두 손이 모두 보이면 라벨과 직전 위치가 어긋날 때 위치 기준으로 교정
            if len(lifted) == 2 and lifted[0][0]["label"] == lifted[1][0]["label"]:
                a, b = lifted
                if all(tracks[s].last_wrist is not None for s in tracks) and np.isfinite(a[1][0]).all() and np.isfinite(b[1][0]).all():
                    dab = np.linalg.norm(a[1][0] - tracks["left"].last_wrist) + np.linalg.norm(b[1][0] - tracks["right"].last_wrist)
                    dba = np.linalg.norm(a[1][0] - tracks["right"].last_wrist) + np.linalg.norm(b[1][0] - tracks["left"].last_wrist)
                    a[0]["label"], b[0]["label"] = ("left", "right") if dab <= dba else ("right", "left")
                else:
                    a[0]["label"], b[0]["label"] = ("left", "right") if a[0]["uv"][0, 0] > b[0]["uv"][0, 0] else ("right", "left")
                for h_, _, _ in (a, b):
                    out["label_fixed"][h_["label"]][k] = True
            for h, J, info in lifted:
                s = h["label"]
                if np.isnan(out["score"][s][k]) or h["score"] > out["score"][s][k]:
                    out["joints"][s][k] = J; out["uv"][s][k] = h["uv"]; out["score"][s][k] = h["score"]
                    out["depth_A"][s][k] = info["depth_A"]; out["depth_B"][s][k] = info["depth_B"]
                    out["reproj_A"][s][k] = info["reproj_A_px"]; out["reproj_B"][s][k] = info["reproj_B_px"]
                    if np.isfinite(J[0]).all():
                        tracks[s].last_wrist = J[0]
            if progress is not None:
                progress(k, T)
        cap.release()
        out["K"] = K
        out["T"] = len(out["t"])
        return out
