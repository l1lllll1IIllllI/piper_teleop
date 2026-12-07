"""
depth 점에 원기둥을 직접 맞춰 축을 얻는다 (mesh 나 CAD 없이)

왜: 구속 (축을 나란히, 축을 겹치게) 에 필요한 것은 부품의 자세 전체가 아니라 축 하나다.
    무늬 없는 원기둥은 mesh 추적이 어렵다고 알려져 있어 (HO-Cap 논문의 한계 절), 축을 직접 맞추는 길을 따로 둔다.

입력은 한 카메라의 depth 와 부품 영역 mask 뿐이다. 로봇 손 위치, 부품 치수, 부품 이름을 쓰지 않는다.
반지름은 모르면 같이 추정하고 (radius=None), 알면 고정한다.
"""

import cv2
import numpy as np
from scipy.optimize import least_squares


def unit(v):
    return v / max(np.linalg.norm(v), 1e-12)


def point_map(depth_m, K):
    """depth (H, W, m) → 카메라 좌표 점 (H, W, 3). depth 0 은 무효"""

    H, W = depth_m.shape
    u, v = np.meshgrid(np.arange(W), np.arange(H))
    x = (u - K[0, 2]) / K[0, 0] * depth_m
    y = (v - K[1, 2]) / K[1, 1] * depth_m
    return np.dstack([x, y, depth_m])


def masked_points(depth_m, K, mask, step=2, max_jump=0.01):
    """
    mask 안의 점과 법선. 법선은 좌우 · 상하로 step 픽셀 떨어진 점의 차로 만든다 (카메라를 향하는 쪽)
    return: P (n, 3), N (n, 3), 법선을 못 구한 점은 N 이 nan
    """

    ok = mask & (depth_m > 0)
    Pm = point_map(depth_m, K)
    H, W = depth_m.shape
    N = np.full((H, W, 3), np.nan)

    s = step
    c = (slice(s, H - s), slice(s, W - s))
    l, r = (slice(s, H - s), slice(0, W - 2 * s)), (slice(s, H - s), slice(2 * s, W))
    t, b = (slice(0, H - 2 * s), slice(s, W - s)), (slice(2 * s, H), slice(s, W - s))
    good = ok[c] & ok[l] & ok[r] & ok[t] & ok[b]
    for nb in (l, r, t, b):
        good &= np.abs(depth_m[nb] - depth_m[c]) < max_jump
    n = np.cross(Pm[r] - Pm[l], Pm[b] - Pm[t])
    ln = np.linalg.norm(n, axis=2)
    good &= ln > 1e-12
    n = n / np.maximum(ln, 1e-12)[..., None]
    n[np.sum(n * Pm[c], axis=2) > 0] *= -1.0          # 카메라 (원점) 쪽을 향하게
    n[~good] = np.nan
    N[c] = n

    return Pm[ok], N[ok]


def _plane_basis(d):
    a = np.array([1.0, 0.0, 0.0]) if abs(d[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    e1 = unit(np.cross(d, a))
    return e1, np.cross(d, e1)


def _axis_from_normals(N, iters=5):
    """옆면의 법선은 축에 수직 → 법선들의 분산이 가장 작은 방향이 축. 끝면 (법선이 축과 나란한 점) 은 반복하며 뺀다"""

    w = np.ones(len(N))
    d = None
    for _ in range(iters):
        C = (N * w[:, None]).T @ N
        d = np.linalg.eigh(C)[1][:, 0]
        w = (np.abs(N @ d) < 0.5).astype(float)
        if w.sum() < 10:
            break
    return d


def _circle_init(P, N, d, radius):
    """축에 수직인 평면에서 중심 (과 반지름). 법선이 있으면 p − r n = c 를 선형으로 푼다"""

    e1, e2 = _plane_basis(d)
    q = np.column_stack([P @ e1, P @ e2])
    if N is not None and len(N) >= 10:
        side = np.abs(N @ d) < 0.5
        qn, nn = q[: len(N)][side], np.column_stack([N @ e1, N @ e2])[side]
        nn = nn / np.maximum(np.linalg.norm(nn, axis=1), 1e-9)[:, None]
        if len(qn) >= 10:
            if radius is None:
                # [I, n] [c; r] = q
                A = np.zeros((2 * len(qn), 3)); A[0::2, 0] = 1; A[1::2, 1] = 1
                A[0::2, 2], A[1::2, 2] = nn[:, 0], nn[:, 1]
                sol = np.linalg.lstsq(A, qn.reshape(-1), rcond=None)[0]
                if 0.003 < sol[2] < 0.5:
                    return e1, e2, sol[:2], sol[2]
            else:
                return e1, e2, np.median(qn - radius * nn, axis=0), radius
    # 법선 없이: 대수 원 맞춤 (Kasa)
    A = np.column_stack([2 * q, np.ones(len(q))])
    sol = np.linalg.lstsq(A, (q ** 2).sum(1), rcond=None)[0]
    r = np.sqrt(max(sol[2] + sol[0] ** 2 + sol[1] ** 2, 1e-8))
    return e1, e2, sol[:2], (r if radius is None else radius)


def fit_cylinder(P, N=None, radius=None, huber=0.003, max_points=4000, rng=None):
    """
    점 P (n, 3) 에 원기둥을 맞춘다. N: 법선 (n, 3, nan 허용) 또는 None. radius: 알면 고정 (m)
    return: dict(axis=단위벡터, point=축 위의 점 (점들의 중심에서 가장 가까운 곳), radius, rms, n) 또는 None
    """

    if len(P) < 30:
        return None
    rng = np.random.default_rng(0) if rng is None else rng
    if len(P) > max_points:
        idx = rng.choice(len(P), max_points, replace=False)
        P, N = P[idx], (None if N is None else N[idx])

    Nv = None
    if N is not None:
        okn = np.isfinite(N).all(axis=1)
        # 법선이 있는 점을 앞으로 (초기값 계산에서 P 와 N 의 앞부분이 짝이 맞게)
        P = np.concatenate([P[okn], P[~okn]])
        Nv = N[okn]

    cen = np.median(P, axis=0)
    inits = []
    if Nv is not None and len(Nv) >= 30:
        inits.append(_axis_from_normals(Nv))
    inits.append(np.linalg.eigh(np.cov((P - cen).T))[1][:, 2])      # 보이는 면이 길쭉하면 가장 긴 방향이 축

    best = None
    for d0 in inits:
        e1, e2, c2, r0 = _circle_init(P, Nv, d0, radius)

        def unpack(x):
            d = unit(d0 + x[0] * e1 + x[1] * e2)
            c = (c2[0] + x[2]) * e1 + (c2[1] + x[3]) * e2
            r = radius if radius is not None else r0 * np.exp(x[4])
            return d, c, r

        def res(x):
            d, c, r = unpack(x)
            X = P - c
            return np.linalg.norm(X - np.outer(X @ d, d), axis=1) - r

        x0 = np.zeros(4 if radius is not None else 5)
        sol = least_squares(res, x0, loss="soft_l1", f_scale=huber, max_nfev=60)
        d, c, r = unpack(sol.x)
        e = res(sol.x)
        cost = float(np.mean(np.minimum(np.abs(e), 3 * huber)))
        if best is None or cost < best[0]:
            best = (cost, d, c, r, e)

    cost, d, c, r, e = best
    c = c - (c @ d) * d                                  # 축 위의 점 중 원점에서 가장 가까운 것
    point = c + ((cen - c) @ d) * d                      # 점들의 중심 높이로 옮김
    inl = np.abs(e) < 3 * huber
    return dict(axis=d, point=point, radius=float(r), rms=float(np.sqrt(np.mean(e[inl] ** 2))) if inl.any() else np.nan,
                inlier=float(inl.mean()), n=int(len(P)))


def axis_errors(fit, axis_gt, center_gt):
    """(방향 오차 deg, 옆 방향 위치 오차 m): 참값 축 위의 점 center_gt 에서 추정 축까지의 수직 거리"""

    d = fit["axis"]
    ang = np.degrees(np.arccos(np.clip(abs(float(d @ unit(axis_gt))), 0.0, 1.0)))
    x = center_gt - fit["point"]
    lat = float(np.linalg.norm(x - (x @ d) * d))
    return ang, lat


# ============================================================
# 윤곽선 + depth 로 축 맞추기
# ============================================================
# 왜: depth 점만으로 맞추면 (fit_cylinder) 방향이 5 deg 쯤 틀린다. 점은 많지만 휘어진 면 · 가장자리에서 depth 가 한쪽으로 치우치기 때문이다.
#     원기둥의 윤곽 (영상에서 나란한 두 변) 은 mask 에서 픽셀보다 잘게 읽히고, 그 두 변을 지나는 시선은 원기둥에 접한다.
#       윤곽  →  영상 평면 안의 방향과 옆 위치 (시선과 축 사이의 거리 = 반지름)
#       depth →  카메라에서의 거리와, 영상 평면 밖으로 기운 정도 (가운데 능선 근처의 점만 쓴다)
#     반지름은 같이 추정한다 (부품 치수를 넣지 않는다).
# 윤곽 중 쓰지 않는 것: 다른 물체 (손, gripper) 가 앞을 가려 생긴 경계, 영상 가장자리에 걸린 경계, 끝면의 둥근 경계.

SIL_SIGMA_PX = 0.7          # 윤곽 한 점의 위치 불확실도 (픽셀)
DEPTH_SIGMA = 0.004         # depth 한 점의 불확실도 (m). 이웃 점끼리 오차가 비슷하므로 점을 솎아서 쓴다
OCCLUDER_GAP = 0.015        # 경계 바깥이 안쪽보다 이만큼 가까우면 가려서 생긴 경계로 본다 (m)


def boundary_points(mask, depth_m):
    """
    mask 의 경계 → 점 (n, 2) (x, y, 픽셀 경계선 위), 바깥쪽 법선 (n, 2), 쓸 수 있는가 (n,)
    쓸 수 없는 경계: 영상 가장자리, 바깥에 더 가까운 물체가 있는 곳 (가려서 생긴 경계)
    """

    m8 = mask.astype(np.uint8)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(m8, 8)
    if n < 2:
        return None
    area = stats[1:, cv2.CC_STAT_AREA]
    big = 1 + np.flatnonzero(area >= 0.1 * area.max())    # 가운데를 쥐면 영역이 둘로 갈라진다 → 큰 덩어리는 모두 쓴다
    m8 = np.isin(lab, big).astype(np.uint8)
    cs = cv2.findContours(m8, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]
    c = np.concatenate([x.reshape(-1, 2) for x in cs if len(x) >= 8]).astype(np.float64)
    if len(c) < 20:
        return None
    g = cv2.GaussianBlur(m8.astype(np.float32), (0, 0), 1.5)
    gx, gy = cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3), cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3)
    xi, yi = c[:, 0].astype(int), c[:, 1].astype(int)
    nrm = -np.column_stack([gx[yi, xi], gy[yi, xi]]).astype(np.float64)
    ln = np.linalg.norm(nrm, axis=1)
    nrm = nrm / np.maximum(ln, 1e-9)[:, None]
    pts = c + 0.5 * nrm                                   # 경계 픽셀의 중심 → 픽셀 사이의 경계선
    H, W = mask.shape

    def sample(q):
        x, y = np.clip(np.round(q[:, 0]).astype(int), 0, W - 1), np.clip(np.round(q[:, 1]).astype(int), 0, H - 1)
        return depth_m[y, x]

    d_in = np.stack([sample(pts - k * nrm) for k in (2, 3, 4)])
    d_in = np.where(d_in > 0, d_in, np.nan)
    d_in = np.nanmedian(np.where(np.isfinite(d_in).any(axis=0), d_in, 0.0), axis=0)
    d_out = np.stack([sample(pts + k * nrm) for k in (2, 3, 4)])
    d_out = np.where(d_out > 0, d_out, np.inf).min(axis=0)
    occluded = (d_in > 0) & np.isfinite(d_out) & (d_out < d_in - OCCLUDER_GAP)
    border = (pts[:, 0] < 3) | (pts[:, 1] < 3) | (pts[:, 0] > W - 4) | (pts[:, 1] > H - 4)
    return pts, nrm, (ln > 1e-6) & ~occluded & ~border, m8.astype(bool)


def fit_axis_silhouette(depth_m, K, mask, max_sil=300, max_depth=300):
    """
    윤곽선과 depth 로 원기둥 꼴 부품의 축을 맞춘다. 반지름은 같이 추정한다.
    return: dict(axis, point (축 위, 부품 가운데 높이), radius, sigma_dir (rad), sigma_lat (m), n_sil, n_depth, sil_frac, rms) 또는 None

    sigma_dir, sigma_lat 는 맞춤의 Jacobian 에서 나온 불확실도 (방향, 부품 가운데에서의 옆 위치). 믿을 수 있는 값인지는 따로 재야 한다.
    """

    b = boundary_points(mask, depth_m)
    if b is None:
        return None
    pts, nrm, usable, m = b
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]

    # depth 점: 윤곽에서 먼 가운데 쪽 (능선 근처) 만
    dist = cv2.distanceTransform(m.astype(np.uint8), cv2.DIST_L2, 5)
    core = m & (depth_m > 0) & (dist > 0.4 * dist.max())
    ys, xs = np.nonzero(core)
    if len(xs) < 20:
        return None
    z = depth_m[ys, xs]
    med = np.median(z)
    keep = np.abs(z - med) < 0.15                        # 뒤 배경이 섞인 점 제거
    xs, ys, z = xs[keep], ys[keep], z[keep]
    P = np.column_stack([(xs - cx) / fx * z, (ys - cy) / fy * z, z])
    rng = np.random.default_rng(0)
    if len(P) > max_depth:
        P = P[rng.choice(len(P), max_depth, replace=False)]
    p0 = np.median(P, axis=0)
    Z0 = p0[2]

    # 초기값: 영상에서 길쭉한 방향 (mask 의 주축) 을 3 차원으로, depth 점의 주축
    my, mx = np.nonzero(m)
    q = np.column_stack([mx, my]).astype(np.float64)
    a2 = np.linalg.eigh(np.cov((q - q.mean(axis=0)).T))[1][:, 1]
    ray0 = unit(np.array([(q[:, 0].mean() - cx) / fx, (q[:, 1].mean() - cy) / fy, 1.0]))
    d_img = unit(np.array([a2[0] / fx, a2[1] / fy, 0.0]))
    d_img = unit(d_img - (d_img @ ray0) * ray0)          # 시선에 수직인 (영상 평면 안의) 방향
    inits = [d_img, np.linalg.eigh(np.cov((P - p0).T))[1][:, 2]]

    rays = np.column_stack([(pts[:, 0] - cx) / fx, (pts[:, 1] - cy) / fy, np.ones(len(pts))])
    rays = rays / np.linalg.norm(rays, axis=1)[:, None]
    sig_s = SIL_SIGMA_PX * Z0 / fx

    def project_dir(c, d):
        """축의 영상 안 방향 (단위 2 차원)"""
        a, bb = c - 0.02 * d, c + 0.02 * d
        if a[2] < 0.05 or bb[2] < 0.05:
            return None
        v = np.array([fx * (bb[0] / bb[2] - a[0] / a[2]), fy * (bb[1] / bb[2] - a[1] / a[2])])
        return v / max(np.linalg.norm(v), 1e-9)

    best = None
    for d0 in inits:
        e1, e2 = _plane_basis(d0)
        # 반지름 초기값: mask 의 반폭
        perp = np.array([-a2[1], a2[0]])
        r0 = float(np.clip(np.percentile(np.abs((q - q.mean(axis=0)) @ perp), 95) * Z0 / fx, 0.004, 0.3))
        c0 = p0 + r0 * unit(p0)                          # 보이는 면에서 반지름만큼 뒤

        def unpack(x):
            d = unit(d0 + x[0] * e1 + x[1] * e2)
            return d, c0 + x[2] * e1 + x[3] * e2, r0 * np.exp(x[4])

        x = np.zeros(5)
        side = None
        for it in range(3):                               # 변 / 끝면 구분을 고쳐 가며 다시 맞춘다
            d, c, r = unpack(x)
            av = project_dir(c, d)
            if av is None:
                break
            side = usable & (np.abs(nrm @ av) < 0.5)
            # 끝면 근처의 변은 뺀다 (둥글게 말린 모서리)
            t = (pts - np.array([fx * c[0] / c[2] + cx, fy * c[1] / c[2] + cy])) @ av
            if side.sum() >= 10:
                lo, hi = np.percentile(t[side], [5, 95])
                side &= (t > lo + 0.05 * (hi - lo)) & (t < hi - 0.05 * (hi - lo))
            if side.sum() < 12:
                side = None
                break
            idx = np.flatnonzero(side)
            if len(idx) > max_sil:
                idx = idx[np.linspace(0, len(idx) - 1, max_sil).astype(int)]
            U = rays[idx]

            def res(xx, U=U):
                d, c, r = unpack(xx)
                w = np.cross(U, d)
                ws = np.linalg.norm(w, axis=1)
                rs = (np.abs(w @ c) / np.maximum(ws, 1e-9) - r) / sig_s
                X = P - c
                rd = (np.linalg.norm(X - np.outer(X @ d, d), axis=1) - r) / DEPTH_SIGMA
                return np.concatenate([rs, rd])

            sol = least_squares(res, x, loss="soft_l1", f_scale=2.0, max_nfev=40)
            x = sol.x
        if side is None:
            continue
        e = res(x)
        n_s = len(U)
        cost = float(np.mean(np.minimum(np.abs(e), 6.0)))
        if best is None or cost < best[0]:
            best = (cost, unpack(x), sol.jac, e, n_s, float(side.sum()) / max(len(pts), 1))

    if best is None:
        return None
    cost, (d, c, r), J, e, n_s, frac = best
    # 불확실도: (J^T J)^-1 x 잔차의 크기 (σ 로 나눈 잔차이므로 1 근처여야 함)
    try:
        s2 = max(1.0, float(np.median(np.abs(e)) / 0.6745) ** 2)
        cov = np.linalg.inv(J.T @ J + 1e-12 * np.eye(5)) * s2
        sig_dir, sig_lat = float(np.sqrt((cov[0, 0] + cov[1, 1]) / 2)), float(np.sqrt((cov[2, 2] + cov[3, 3]) / 2))
    except np.linalg.LinAlgError:
        sig_dir, sig_lat = np.inf, np.inf
    point = c + ((p0 - c) @ d) * d
    return dict(axis=d, point=point, radius=float(r), sigma_dir=sig_dir, sigma_lat=sig_lat, n_sil=int(n_s), n_depth=int(len(P)), sil_frac=frac,
                rms=float(np.sqrt(np.mean(np.minimum(e ** 2, 36.0)))))


# ============================================================
# 회전체 (높이에 따라 반지름이 바뀌는 부품) 의 축 맞추기
# ============================================================
# fit_axis_silhouette 는 반지름이 일정한 원기둥을 가정하고, 윤곽 중 "옆 변" 만 골라 쓴다. 병, 끝이 가늘어지는 다리, 턱이 있는 부품은
# 반지름이 높이에 따라 바뀌고, 짧은 부품은 끝면의 둥근 윤곽 (타원) 이 축의 기울기를 알려 주는 가장 정확한 단서다.
# 여기서는 부품을 "양 끝이 평평하게 막힌 회전체" 로 본다: 축, 양 끝의 높이 h_lo · h_hi, 높이별 반지름 r(h) (마디 몇 개를 직선으로 이은 것).
#   g(x) = max( 축까지의 거리 - r(높이),  h_lo - 높이,  높이 - h_hi )      안쪽은 음수, 표면에서 0, 바깥은 양수
#   윤곽   그 픽셀을 지나는 시선이 부품을 스친다:  시선 위에서 g 의 최솟값 = 0      (옆 변과 끝면의 윤곽을 가리지 않고 모두 쓴다)
#   depth  표면의 점:  g(점) = 0                                                    (옆면과 끝면을 가리지 않고 모두 쓴다)
# 반지름 · 길이 같은 치수는 넣지 않는다. 원기둥은 마디가 모두 같은 경우다.

SOR_KNOTS = 8
SOR_SMOOTH = 0.004          # 이웃 마디의 반지름 차이에 주는 약한 제약 (m). 자료가 없는 마디가 튀지 않게


def fit_axis_sor(depth_m, K, mask, knots=SOR_KNOTS, max_sil=240, max_depth=300, n_t=25):
    """
    윤곽선과 depth 로 회전체의 축을 맞춘다. 높이별 반지름과 양 끝의 위치도 같이 추정한다.
    return: dict(axis, point (축 위, 부품 가운데 높이), radius (마디의 중앙값), length, profile (h, r), sigma_dir, sigma_lat, n_sil, n_depth, rms, cost) 또는 None
    """

    b = boundary_points(mask, depth_m)
    if b is None:
        return None
    pts, nrm, usable, m = b
    if usable.sum() < 20:
        return None
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]

    me = cv2.erode(m.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)      # 윤곽에서 2 픽셀 안쪽까지 (가장자리의 섞인 depth 제거)
    P, N = masked_points(depth_m, K, me)
    if len(P) < 30:
        return None
    keep = np.abs(P[:, 2] - np.median(P[:, 2])) < 0.15
    P, N = P[keep], N[keep]
    p0 = np.median(P, axis=0)
    Z0 = p0[2]
    has_n = np.isfinite(N).all(axis=1)
    Pd = P[np.linspace(0, len(P) - 1, min(len(P), max_depth)).astype(int)]

    my, mx = np.nonzero(m)
    q = np.column_stack([mx, my]).astype(np.float64)
    qc = q.mean(axis=0)
    ev = np.linalg.eigh(np.cov((q - qc).T))[1]
    ray0 = unit(np.array([(qc[0] - cx) / fx, (qc[1] - cy) / fy, 1.0]))

    def lift(a2):
        d = unit(np.array([a2[0] / fx, a2[1] / fy, 0.0]))
        return unit(d - (d @ ray0) * ray0)

    # 초기값 후보: 영상에서 긴 방향 · 짧은 방향 (납작한 부품은 짧은 쪽이 축이다), 시선 방향 (위에서 본 경우), depth 법선에서 구한 방향
    inits = [lift(ev[:, 1]), lift(ev[:, 0]), ray0]
    if has_n.sum() >= 30:
        inits.append(_axis_from_normals(N[has_n]))

    idx = np.flatnonzero(usable)
    if len(idx) > max_sil:
        idx = idx[np.linspace(0, len(idx) - 1, max_sil).astype(int)]
    U = np.column_stack([(pts[idx, 0] - cx) / fx, (pts[idx, 1] - cy) / fy, np.ones(len(idx))])
    U = U / np.linalg.norm(U, axis=1)[:, None]
    sig_s = SIL_SIGMA_PX * Z0 / fx
    half = 0.5 * np.percentile(np.linalg.norm(q - qc, axis=1), 98) * Z0 / fx          # 부품의 대략적인 반 크기 (m)
    span = np.linspace(-1.0, 1.0, n_t) * 2.2 * half
    ar = np.arange(len(U))

    def g_of(X, dd, h_lo, h_hi, rk):
        h = X @ dd
        rho = np.linalg.norm(X - h[..., None] * dd, axis=-1)
        grid = np.linspace(h_lo, h_hi, knots)
        return np.maximum(rho - np.interp(h, grid, rk), np.maximum(h_lo - h, h - h_hi))

    best = None
    for d0 in inits:
        e1, e2 = _plane_basis(d0)
        hh = (P - p0) @ d0
        lo0, hi0 = np.percentile(hh, [1, 99])
        rad0 = np.linalg.norm((P - p0) - np.outer(hh, d0), axis=1)
        r0 = float(np.clip(np.percentile(rad0, 90), 0.003, 0.3))
        c0 = p0 + 0.7 * r0 * unit(p0) if abs(d0 @ ray0) < 0.7 else p0          # 옆에서 보면 축은 보이는 면보다 뒤에 있다
        L0 = max(hi0 - lo0, 0.005)

        def unpack(xx):
            dd = unit(d0 + xx[0] * e1 + xx[1] * e2)
            cc = c0 + xx[2] * e1 + xx[3] * e2
            return dd, cc, lo0 + xx[4] * L0, hi0 + xx[5] * L0, r0 * np.exp(xx[6:])

        def res(xx):
            dd, cc, h_lo, h_hi, rk = unpack(xx)
            if h_hi - h_lo < 1e-3:
                h_hi = h_lo + 1e-3
            tc = U @ (cc + 0.5 * (h_lo + h_hi) * dd)                      # 시선 위에서 부품 가운데에 가장 가까운 곳
            T = tc[:, None] + span[None, :]
            g = g_of(T[:, :, None] * U[:, None, :] - cc, dd, h_lo, h_hi, rk)
            k = np.clip(g.argmin(axis=1), 1, n_t - 2)
            g0, g1, g2 = g[ar, k - 1], g[ar, k], g[ar, k + 1]
            den = g0 - 2 * g1 + g2
            gm = np.where(den > 1e-9, g1 - (g0 - g2) ** 2 / (8 * np.maximum(den, 1e-9)), np.minimum(g1, np.minimum(g0, g2)))   # 세 점으로 최솟값을 다듬는다
            rs = gm / sig_s
            rd = g_of(Pd - cc, dd, h_lo, h_hi, rk) / DEPTH_SIGMA
            return np.concatenate([rs, rd, np.diff(rk) / SOR_SMOOTH])

        try:
            sol = least_squares(res, np.zeros(6 + knots), loss="soft_l1", f_scale=2.0, max_nfev=50)
        except ValueError:
            continue
        e = res(sol.x)[: len(U) + len(Pd)]
        cost = float(np.mean(np.minimum(np.abs(e), 6.0)))
        if best is None or cost < best[0]:
            best = (cost, unpack(sol.x), sol.jac, e)

    if best is None:
        return None
    cost, (d, c, h_lo, h_hi, rk), J, e = best
    try:
        s2 = max(1.0, float(np.median(np.abs(e)) / 0.6745) ** 2)
        cov = np.linalg.inv(J.T @ J + 1e-12 * np.eye(J.shape[1])) * s2
        sig_dir, sig_lat = float(np.sqrt((cov[0, 0] + cov[1, 1]) / 2)), float(np.sqrt((cov[2, 2] + cov[3, 3]) / 2))
    except np.linalg.LinAlgError:
        sig_dir, sig_lat = np.inf, np.inf
    return dict(axis=d, point=c + 0.5 * (h_lo + h_hi) * d, radius=float(np.median(rk)), length=float(h_hi - h_lo), profile=(np.linspace(h_lo, h_hi, knots), rk),
                sigma_dir=sig_dir, sigma_lat=sig_lat, n_sil=int(len(U)), n_depth=int(len(Pd)), rms=float(np.sqrt(np.mean(np.minimum(e ** 2, 36.0)))), cost=cost)


if __name__ == "__main__":

    # 합성 시험: 카메라 앞 0.7 m 에 놓은 원기둥 (지름 40 mm, 길이 250 mm) 을 depth 로 그려 맞춘다
    rng = np.random.default_rng(1)
    K = np.array([[380.0, 0, 320], [0, 380.0, 240], [0, 0, 1]])
    H, W = 480, 640
    out = []
    for trial in range(40):
        d = unit(rng.normal(size=3)); d[2] *= 0.4; d = unit(d)
        c = np.array([rng.uniform(-0.1, 0.1), rng.uniform(-0.1, 0.1), rng.uniform(0.6, 0.8)])
        R, L = 0.020, 0.25
        u, v = np.meshgrid(np.arange(W), np.arange(H))
        ray = np.dstack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones((H, W))])
        # 광선과 원기둥의 교점 (가까운 쪽)
        rp = ray - (ray @ d)[..., None] * d
        cp = c - (c @ d) * d
        a = (rp ** 2).sum(2); b = -2 * (rp @ cp); cc = cp @ cp - R ** 2
        disc = b ** 2 - 4 * a * cc
        t = np.where(disc > 0, (-b - np.sqrt(np.maximum(disc, 0))) / (2 * a), 0.0)
        h = (ray * t[..., None] - c) @ d
        depth = np.where((disc > 0) & (np.abs(h) < L / 2), t, 0.0)       # ray 의 z 성분이 1 이라 t 가 곧 depth
        mask = depth > 0
        # 가림: 가운데 40 % 를 지움 (손으로 쥔 것처럼)
        mask &= ~(np.abs(h) < 0.2 * L / 2 * 2)
        band = (disc > 0) & (np.abs(h) < 0.2 * L / 2 * 2)
        depth = depth + rng.normal(0, 0.002, depth.shape) * (depth > 0)
        depth = np.where(band, t - 0.05, depth)                        # 가리는 것 (손) 은 부품보다 5 cm 앞에 있다
        P, N = masked_points(depth, K, mask)
        for name, rad in (("free", None), ("known", R)):
            f = fit_cylinder(P, N, radius=rad)
            ang, lat = axis_errors(f, d, c)
            out.append((name, ang, lat * 1000, f["radius"] * 1000, len(P)))
        f = fit_axis_silhouette(depth, K, mask)
        if f is not None:
            ang, lat = axis_errors(f, d, c)
            out.append(("sil", ang, lat * 1000, f["radius"] * 1000, f["n_sil"]))
        f = fit_axis_sor(depth, K, mask)
        if f is not None:
            ang, lat = axis_errors(f, d, c)
            out.append(("sor", ang, lat * 1000, f["radius"] * 1000, f["n_sil"]))
    for name in ("free", "known", "sil", "sor"):
        a = np.array([o[1:] for o in out if o[0] == name])
        print(f"{name:6s} angle median {np.median(a[:, 0]):.2f} deg (max {a[:, 0].max():.2f}), "
              f"lateral median {np.median(a[:, 1]):.2f} mm (max {a[:, 1].max():.2f}), radius median {np.median(a[:, 2]):.1f} mm, points {int(np.median(a[:, 3]))}")
