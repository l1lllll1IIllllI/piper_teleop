"""깊이 카메라(시뮬 RealSense) 한 장으로 상판 구멍 4 개 중심과 바닥에 눕힌 다리의 스터드 끝·축을 추정 (T4 오라클 추정 대체).

입력 = 보정된 핀홀 카메라의 깊이 영상 (MuJoCo 렌더; 내·외부 파라미터는 모델값 = '보정 완료' 가정 ⚠️) + 부품 치수(UtterSpec).
출력은 모두 로봇(세계) 좌표. RGB 는 쓰지 않음 (실기 이식 시 깊이만 필요).
- 상판: 높이 top_t 근처 점들로 평면 최소제곱 → 평면 위 영역을 닫힘 연산으로 메운 뒤 '평면보다 깊은' 화소 덩어리 = 구멍 입구 투영
  (입구 밖 화소는 상판면, 안 화소는 구멍 벽·바닥이라 항상 더 깊음). 각 화소 광선을 평면과 교차 → 평균 = 구멍 중심.
  비스듬히 볼 때 입구 먼 쪽 가장자리는 벽 깊이가 얕아 잡음이 있으면 상판면으로 오분류됨 → 중심이 가까운 쪽으로 치우침.
  보정: 입구 폭(2·(hole_half+chamfer)) 을 알고 있으므로 시선 방향 성분은 '가까운 가장자리 + 반폭' 으로 잡음 (near_edge 방식).
- 다리: 바닥 위 z ∈ [8, 47] mm, 다리 영역(x ≥ 0.12, |y| ≥ 0.38 — 받침대·지그·상판 밖) 화소의 연결 성분. 윗마루(z > 28 mm) 점 PCA → 축.
  스터드 끝 = 몸통 먼 끝(+x 쪽, 가려지지 않음) + stud_len. 가까운 끝(팔 쪽)은 받침대에 가려질 수 있어 쓰지 않음.
- 깊이 잡음 모델(옵션): σ = noise_1m · z² (D435 류 스테레오 ⚠️ 가정), 화소 독립 정규. 중앙값 필터 후 사용.
"""
from dataclasses import dataclass
import numpy as np
import mujoco
from scipy import ndimage


@dataclass
class DepthCamConfig:
    camera: str = "realsense"
    w: int = 1280
    h: int = 720                        # D435 깊이 1280×720, 세로 화각 58° (모델 fovy 58)
    noise_1m: float = 0.0               # 깊이 잡음 σ (m) @ 1 m, ∝ z²  (0 = 이상 깊이)
    median: int = 3                     # 중앙값 필터 창 (0 = 없음)
    # 상판
    top_z_band: float = 0.012           # 평면 후보: |z − top_t| < band
    plane_tol: float = 0.004            # 평면 위 판정 |dz|
    hole_deeper: float = 0.006          # 구멍 판정: 평면보다 이만큼 깊음
    close_px: int = 31                  # 상판 영역 메우기 닫힘 커널 (구멍 투영 폭(≈ 16 px)보다 큼)
    hole_min_px: int = 20
    hole_ext_slack: float = 0.012       # 덩어리 평면 폭이 입구 폭 + 이 값보다 크면 구멍 아님
    hole_center: str = "near_edge"      # "centroid" | "near_edge"
    # 다리
    leg_zmin: float = 0.008
    leg_zmax: float = 0.047
    leg_x: tuple = (0.12, 0.72)
    leg_y: tuple = (0.38, 0.75)         # |y|
    leg_min_px: int = 150
    ridge_band: float = 0.006           # 윗마루 띠 = 꼭대기(2 leg_r) 아래 이 두께 (> 스터드 윗면 leg_r+stud_r 보다 위)
    end_pct: float = 99.5               # 먼 끝 = 축 투영 상위 백분위 (잡음 이상점 무시)


def intrinsics(model, cam_id, w, h):
    fy = h / 2 / np.tan(np.radians(model.cam_fovy[cam_id]) / 2)
    return fy, fy, w / 2, h / 2         # fx, fy, cx, cy (MuJoCo: 정사각 화소, 주점 = 중앙)


class DepthPartEstimator:
    """env(BimanualUtterEnv) 의 카메라로 깊이를 렌더해 구멍·다리를 추정. 사이트(구멍 표시·TCP)는 렌더에서 제외."""

    def __init__(self, env, cfg=None, rng=None):
        self.env, self.cfg = env, cfg or DepthCamConfig()
        self.rng = rng or np.random.default_rng(0)
        m = env.model
        self.cam_id = m.camera(self.cfg.camera).id
        self.rend = mujoco.Renderer(m, self.cfg.h, self.cfg.w)
        self.rend.enable_depth_rendering()
        self.opt = mujoco.MjvOption()
        self.opt.sitegroup[:] = 0
        self.K = intrinsics(m, self.cam_id, self.cfg.w, self.cfg.h)

    # ---------------- 영상 → 점군
    def depth(self):
        self.rend.update_scene(self.env.data, camera=self.cam_id, scene_option=self.opt)
        d = self.rend.render().astype(np.float64)
        if self.cfg.noise_1m > 0:
            d = d + self.rng.normal(0, 1, d.shape) * self.cfg.noise_1m * d ** 2
        if self.cfg.median > 1:
            d = ndimage.median_filter(d, size=self.cfg.median)
        return d

    def rays(self):
        """화소 광선 (세계 좌표 단위벡터, 깊이 1 당 변위) 와 카메라 원점."""
        fx, fy, cx, cy = self.K
        h, w = self.cfg.h, self.cfg.w
        u, v = np.meshgrid(np.arange(w) + 0.5, np.arange(h) + 0.5)
        dirs_cam = np.stack([(u - cx) / fx, -(v - cy) / fy, -np.ones_like(u)], -1)   # 깊이 1 당 (카메라 −z 가 시선)
        R = self.env.data.cam_xmat[self.cam_id].reshape(3, 3)
        t = self.env.data.cam_xpos[self.cam_id]
        return dirs_cam @ R.T, t

    def cloud(self, d):
        dirs, t = self.rays()
        return t + dirs * d[..., None]

    # ---------------- 상판 구멍
    def holes(self, P, d, top_t, hole_mouth_half, holes_body_xy):
        """반환: (centers[4] 세계 xyz 또는 None, info). holes_body_xy = UtterSpec.holes_xy() (상판 뒤집힘 → 세계 y 부호 반전)."""
        c = self.cfg
        z = P[..., 2]
        cand = np.abs(z - top_t) < c.top_z_band
        info = dict(n_plane=int(cand.sum()))
        if cand.sum() < 500:
            return None, info | dict(fail="no_top")
        A = np.c_[P[cand][:, :2], np.ones(cand.sum())]
        coef, *_ = np.linalg.lstsq(A, z[cand], rcond=None)      # z = a x + b y + c0
        for _ in range(2):                                      # 이상점 제거 후 재적합
            dz = z - (P[..., 0] * coef[0] + P[..., 1] * coef[1] + coef[2])
            on = cand & (np.abs(dz) < c.plane_tol)
            A = np.c_[P[on][:, :2], np.ones(on.sum())]
            coef, *_ = np.linalg.lstsq(A, z[on], rcond=None)
        dz = z - (P[..., 0] * coef[0] + P[..., 1] * coef[1] + coef[2])
        on = np.abs(dz) < c.plane_tol
        region = ndimage.binary_closing(on, structure=np.ones((c.close_px, c.close_px)), border_value=0)
        region = ndimage.binary_fill_holes(region)
        deeper = region & ~on & (dz < -c.hole_deeper)
        lab, n = ndimage.label(deeper, structure=np.ones((3, 3)))
        n_plane_px = int(on.sum())
        info |= dict(plane=coef.tolist(), n_plane_px=n_plane_px, n_blobs=int(n))
        if n == 0:
            return None, info | dict(fail="no_holes")
        dirs, t = self.rays()
        nrm = np.array([-coef[0], -coef[1], 1.0]); nrm /= np.linalg.norm(nrm)
        p0 = np.array([0, 0, coef[2]])
        view = np.array([P[on][:, 0].mean(), P[on][:, 1].mean(), 0.0]) - t; view[2] = 0; view /= np.linalg.norm(view)   # 시선 수평 방향
        cents, rejected = [], []
        for k in range(1, n + 1):
            pix = lab == k
            if pix.sum() < c.hole_min_px:
                continue
            D = dirs[pix]
            s = ((p0 - t) @ nrm) / (D @ nrm)                     # 광선-평면 교차
            Q = t + D * s[:, None]
            ctr = Q.mean(0)
            ext = float(np.ptp(Q[:, :2], axis=0).max())
            if ext > 2 * hole_mouth_half + c.hole_ext_slack:       # 구멍 입구보다 큰 덩어리 (상판 모서리·옆면 등)
                rejected.append((np.round(ctr, 4).tolist(), int(pix.sum()), round(ext, 4)))
                continue
            if c.hole_center == "near_edge":
                # 비스듬히 보면 입구 먼 쪽 가장자리는 벽이 얕게 보여 상판면으로 분류됨 → 덩어리가 카메라 쪽으로 줄어듦.
                #  시선 방향(이 구멍 → 카메라, 평면 투영) 성분 = 가까운 가장자리 + 반폭 (가장자리 화소 중심은 평균 반 화소 안쪽 → 반 발자국 보정).
                #  가로 성분 = 양끝(2·98 백분위) 중점 (양쪽 가장자리 모두 선명, 반 화소 치우침 상쇄)
                vw = ctr - t; vw[2] = 0; vw /= np.linalg.norm(vw)
                acr = np.array([-vw[1], vw[0], 0.0])
                along, across = (Q - ctr) @ vw, (Q - ctr) @ acr
                Dn = D / np.linalg.norm(D, axis=1, keepdims=True)
                foot = np.linalg.norm(Q - t, axis=1) / self.K[1] / np.abs(Dn @ nrm)    # 화소 발자국 (평면 위, 시선 방향)
                near = np.percentile(along, 2.0) - 0.5 * float(np.median(foot))
                mid_across = 0.5 * (np.percentile(across, 2.0) + np.percentile(across, 98.0))
                ctr = ctr + vw * (near + hole_mouth_half) + acr * mid_across
            cents.append((ctr, int(pix.sum())))
        info |= dict(rejected=rejected)
        if len(cents) < 4:
            return None, info | dict(fail=f"n_holes_{len(cents)}", blobs=[(np.round(q, 4).tolist(), npx) for q, npx in cents])
        # 기대 배치(4 구멍 직사각형)에 맞춤: 각 검출을 구멍 0 으로 가정 → 상판 중심 → 나머지 세 구멍 검출 → 잔차 최소 조합
        exp_rel = [np.array([hx, -hy]) for hx, hy in holes_body_xy]
        cs = np.array([q for q, _ in cents])
        best = None
        for j0 in range(len(cs)):
            center = cs[j0, :2] - exp_rel[0]
            sel, res = [], 0.0
            for e in exp_rel:
                dd = np.linalg.norm(cs[:, :2] - (center + e), axis=1)
                j = int(dd.argmin()); sel.append(j); res += dd[j]
            if len(set(sel)) == 4 and (best is None or res < best[0]):
                best = (res, sel)
        if best is None or best[0] > 0.03:
            return None, info | dict(fail="match", blobs=[(np.round(q, 4).tolist(), npx) for q, npx in cents])
        out = [cs[j] for j in best[1]]
        info |= dict(hole_px=[cents[j][1] for j in best[1]], n_holes_detected=len(cs), match_res_mm=round(best[0] * 1e3, 2))
        return out, info

    # ---------------- 눕힌 다리
    def legs(self, P, stud_len, leg_len, leg_r):
        """반환: 리스트 [(tip_xyz, axis_unit(스터드→다리 방향), info)] (양쪽 모두, |y| 큰 순 아님 — 호출자가 분류)."""
        c = self.cfg
        x, y, z = P[..., 0], P[..., 1], P[..., 2]
        mask = (z > c.leg_zmin) & (z < c.leg_zmax) & (x > c.leg_x[0]) & (x < c.leg_x[1]) & (np.abs(y) > c.leg_y[0]) & (np.abs(y) < c.leg_y[1])
        lab, n = ndimage.label(mask, structure=np.ones((3, 3)))
        out = []
        for k in range(1, n + 1):
            pix = lab == k
            if pix.sum() < c.leg_min_px:
                continue
            Q = P[pix]
            ridge = Q[Q[:, 2] > 2 * leg_r - c.ridge_band]      # 윗마루 띠 (스터드 윗면 z = leg_r + stud_r 는 제외)
            if len(ridge) < 30:
                continue
            mu = ridge[:, :2].mean(0)
            _, _, vt = np.linalg.svd(ridge[:, :2] - mu, full_matrices=False)
            u = vt[0]
            if u[0] > 0:                        # 축 = 스터드 → 다리 윗끝 방향: 눕힌 다리는 윗끝이 팔 쪽(−x)
                u = -u
            for _ in range(2):                  # 축 기준 가로 평균이 0 이 되게 재적합 (기울어진 첫 축에서 띠가 비대칭일 수 있음)
                n2 = np.array([-u[1], u[0]])
                tt, lat = (ridge[:, :2] - mu) @ u, (ridge[:, :2] - mu) @ n2
                (slope, off), *_ = np.linalg.lstsq(np.c_[tt, np.ones_like(tt)], lat, rcond=None)
                mu = mu + n2 * off
                u = u + n2 * slope; u /= np.linalg.norm(u)
            # 화소 밀도 치우침: 카메라를 향한 면은 화소당 면적이 작아 점이 더 촘촘 → 평균이 카메라 쪽으로 (띠 6 mm 에서 2.4 mm).
            #  띠의 가로 양끝(2·98 백분위) 중점은 밀도와 무관 → 그만큼 축을 옮김
            n2 = np.array([-u[1], u[0]])
            lat = (ridge[:, :2] - mu) @ n2
            mu = mu + n2 * 0.5 * (np.percentile(lat, 2.0) + np.percentile(lat, 98.0))
            # 가로 치우침: 윗마루 띠가 너무 두꺼우면(z 하한 낮음) 카메라 반대쪽 면이 잘려 평균이 카메라 쪽으로 쏠림 (0.028: 5 mm).
            #  반지름 r 로 각 점을 축까지 되돌리는 보정은 카메라 반대쪽인데 보이는 점(고도 45° 에서 꼭대기 아래 ~45° 까지)을
            #  잘못 뒤집어 반대로 3~4 mm 치우침 → 대신 띠를 꼭대기 아래 ridge_band 로 얇게 (양쪽 면이 다 보이는 범위) 하고 평균만 씀
            tproj = (ridge[:, :2] - mu) @ u
            t_far = np.percentile(tproj, 100 - c.end_pct)       # 먼 끝 = 스터드 쪽 (가장 작은 투영)
            t_near = np.percentile(tproj, c.end_pct)
            body_far = mu + u * t_far
            tip = np.r_[body_far - u * stud_len, leg_r]
            axis = np.r_[u, 0.0]
            out.append((tip, axis, dict(px=int(pix.sum()), n_ridge=int(len(ridge)), seen_len=float(t_near - t_far),
                                       full=bool(abs((t_near - t_far) - leg_len) < 0.03), y_mean=float(Q[:, 1].mean()))))
        return out

    def estimate(self, u, top_t=None):
        """한 장 찍어 구멍 4 개 + 다리들. u = UtterSpec. 반환 dict(holes=[xyz]*4|None, legs=[(tip, axis, info)], hole_info)."""
        d = self.depth()
        P = self.cloud(d)
        holes, hinfo = self.holes(P, d, u.top_t if top_t is None else top_t, u.stud_r + u.clearance + u.hole_chamfer, u.holes_xy())
        legs = self.legs(P, u.stud_len, u.leg_len, u.leg_r)
        return dict(holes=holes, legs=legs, hole_info=hinfo)
