"""
부품 읽기 실행부 (구조 문서 그림 1 의 ③): 카메라 영상의 부품 영역 (mask) → 부품의 축 (공통 좌표)

    한 시점   윤곽 + depth 로 회전체의 축을 맞춘다 (open_eval/axis_fit.fit_axis_sor). 치수 · CAD 는 넣지 않는다
    두 시점   시점마다 "카메라 중심 + 그 시점에서 읽은 축" 이 만드는 평면을 구하고, 두 평면이 만나는 선을 축으로 한다.
              한 시점으로는 카메라 쪽 · 반대쪽 기울기를 읽지 못하지만 (T-LESS: 3.7 deg), 영상 평면 안의 방향은 0.3 deg 로 읽는다.
              평면은 그 "영상 평면 안의 방향" 만 쓰므로 두 평면을 합치면 0.6 deg · 0.3 mm 가 된다 (open_eval/eval_part_axis_tless.py)

입력은 영역 (mask) 이다. 영역을 누가 따는지 (SAM 2.1, 시뮬레이션의 렌더러) 는 이 파일이 모른다.
읽은 축의 불확실도는 맞춤이 스스로 낸 값이 아니라 T-LESS 에서 잰 값을 쓴다 (맞춤의 값은 실제 오차를 가려내지 못했다: 순위 상관 +0.16).
그 값은 부품이 혼자 놓여 있고 카메라 사이의 자세를 정확히 아는 조건에서 잰 것이다. 손이 쥔 부품, 보정 오차가 있는 카메라에서는 재지 않았다.
"""

import os
import sys
from dataclasses import dataclass

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "open_eval"))
from axis_fit import fit_axis_sor      # noqa: E402

# T-LESS 회전 대칭 부품 11 종, 직접 딴 mask (2026-12-05). (옆 위치 m, 방향 rad) 의 중앙값
SIGMA_TWO_VIEW = (0.0004, np.deg2rad(0.7))      # 두 시점, 방위 차 30 ~ 90 deg
SIGMA_ONE_VIEW = (0.0010, np.deg2rad(3.7))      # 한 시점, 옆에서 봄 (|cos| < 0.35). 방향 오차의 거의 전부가 카메라 쪽 기울기
MAX_VIEW_COS = 0.7                              # 시선이 축과 이보다 나란한 시점은 쓰지 않는다 (평가한 범위의 끝. 축 방향으로 보면 읽지 못한다)
MIN_PLANE_ANGLE = np.deg2rad(25.0)              # 두 평면이 이보다 나란하면 합치지 않는다 (평가한 방위 차의 아래 끝이 30 deg)
MIN_MASK_PX = 400                               # 영역이 이보다 작으면 읽지 않는다
CROP_MARGIN = 24                                # 부품 영역 둘레로 이만큼 여유를 두고 잘라서 맞춘다 (픽셀). 가린 물체와의 depth 차이를 보려면 바깥 몇 픽셀이 필요하다


def unit(v):
    v = np.asarray(v, dtype=float)
    return v / max(np.linalg.norm(v), 1e-12)


@dataclass
class View:
    """카메라 한 대의 한 장면"""

    depth: np.ndarray          # (H, W) m
    K: np.ndarray              # (3, 3) 내부 변수
    T: np.ndarray              # (4, 4) 공통 좌표 ← 카메라 (x 오른쪽, y 아래, z 앞)
    masks: dict                # 부품 이름 → (H, W) bool
    name: str = ""


@dataclass
class PartAxis:
    """읽은 부품 하나: 축 위의 양 끝 (공통 좌표, m) 과 불확실도"""

    name: str
    a: np.ndarray
    b: np.ndarray
    n_views: int
    sigma_lat: float
    sigma_tilt: float
    t: float = 0.0

    @property
    def dir(self):
        return unit(self.b - self.a)

    @property
    def mid(self):
        return 0.5 * (self.a + self.b)

    @property
    def length(self):
        return float(np.linalg.norm(self.b - self.a))


def crop(view, name):
    """부품 하나가 있는 곳만 잘라 낸 View (잘라 낸 만큼 주점을 옮김). 영역이 없거나 너무 작으면 None. 맞춤이 빨라지고, 다른 프로세스로 넘기기에 작다"""

    mask = view.masks.get(name)
    if mask is None or mask.sum() < MIN_MASK_PX:
        return None
    v, u = np.nonzero(mask)
    x0, y0 = max(int(u.min()) - CROP_MARGIN, 0), max(int(v.min()) - CROP_MARGIN, 0)
    x1, y1 = min(int(u.max()) + CROP_MARGIN + 1, mask.shape[1]), min(int(v.max()) + CROP_MARGIN + 1, mask.shape[0])
    Kc = view.K.copy()
    Kc[0, 2] -= x0
    Kc[1, 2] -= y0
    return View(depth=view.depth[y0:y1, x0:x1].copy(), K=Kc, T=view.T, masks={name: mask[y0:y1, x0:x1].copy()}, name=view.name)


def read_view(view, name):
    """한 시점에서 읽은 축 (공통 좌표): dict(o 카메라 중심, p 축 위의 점, d 방향, cos 시선과 축이 나란한 정도, rays 영역 꼭짓점의 시선, radius) 또는 None"""

    view = crop(view, name)
    if view is None:
        return None
    mask, depth, Kc = view.masks[name], view.depth, view.K
    f = fit_axis_sor(depth, Kc, mask)
    if f is None:
        return None
    R, o = view.T[:3, :3], view.T[:3, 3]
    p, d = R @ f["point"] + o, R @ f["axis"]
    # 영역의 바깥 꼭짓점들을 지나는 시선 (공통 좌표). 부품이 축을 따라 어디서 어디까지 보이는지 재는 데 쓴다
    cs, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    px = np.concatenate([c.reshape(-1, 2) for c in cs]).astype(float)
    rays = np.column_stack([px, np.ones(len(px))]) @ np.linalg.inv(Kc).T @ R.T
    return dict(o=o, p=p, d=d, cos=abs(float(unit(p - o) @ d)), rays=rays, radius=float(f["radius"]), view=view.name)


def extent(x, d, r):
    """
    시점 r 에서 부품이 선 (x, d) 을 따라 보이는 범위 (lo, hi). 영역의 바깥 꼭짓점마다 그 시선이 선과 가장 가까워지는 곳을 구해 양 끝을 잡는다.
    끝면의 테두리는 축 위의 끝점보다 반지름 x cot (시선과 축의 각) 만큼 바깥에 보이므로 그만큼 안으로 들인다.
    끝이 가려진 시점에서는 실제보다 짧게 나온다 → 여러 시점의 범위를 합쳐 쓴다 (ends)
    """

    w = r["rays"] / np.linalg.norm(r["rays"], axis=1, keepdims=True)
    c = w @ d
    q = r["o"] - x
    s = (q @ d - (w @ q) * c) / np.maximum(1.0 - c * c, 1e-6)
    cot = r["cos"] / np.sqrt(max(1.0 - r["cos"] ** 2, 1e-6))
    return float(s.min() + r["radius"] * cot), float(s.max() - r["radius"] * cot)


def ends(x, d, rs):
    """선 (x, d) 위의 양 끝: 시점마다 보이는 범위를 합친 것"""

    e = np.array([extent(x, d, r) for r in rs])
    return x + e[:, 0].min() * d, x + e[:, 1].max() * d


def merge_two(r1, r2):
    """두 시점의 평면이 만나는 선. 돌려주는 것: (선 위의 한 점, 방향) 또는 None (두 평면이 거의 나란함)"""

    n1 = unit(np.cross(r1["p"] - r1["o"], r1["d"]))
    n2 = unit(np.cross(r2["p"] - r2["o"], r2["d"]))
    d = np.cross(n1, n2)
    if np.linalg.norm(d) < np.sin(MIN_PLANE_ANGLE):
        return None
    d = unit(d)
    if d @ r1["d"] < 0:
        d = -d
    mid = 0.5 * (r1["p"] + r2["p"])
    x = np.linalg.solve(np.stack([n1, n2, d]), np.array([n1 @ r1["o"], n2 @ r2["o"], d @ mid]))      # 두 평면 위, 축 방향으로는 두 시점의 가운데
    return x, d


def read_part_job(args):
    """read_part 를 다른 프로세스에서 부를 때 쓰는 꼴: (views, name, t)"""

    return read_part(*args)


def read_part(views, name, t=0.0):
    """여러 시점에서 부품 하나를 읽는다 → PartAxis 또는 None. 쓸 수 있는 시점이 둘이면 합치고, 하나면 그 시점의 값을 그대로 쓴다"""

    area = lambda v: int(v.masks[name].sum()) if name in v.masks else 0
    rs = []
    for v in sorted(views, key=area, reverse=True):     # 부품이 크게 보이는 시점부터. 합칠 수 있는 짝이 나오면 나머지 시점은 맞추지 않는다 (맞춤 한 번에 약 0.4 s)
        r = read_view(v, name)
        if r is None or r["cos"] >= MAX_VIEW_COS:
            continue
        for q in rs:
            line = merge_two(q, r)
            if line is not None:
                return PartAxis(name, *ends(*line, [q, r]), 2, *SIGMA_TWO_VIEW, t=t)
        rs.append(r)
    if rs:
        r = min(rs, key=lambda x: x["cos"])              # 한 시점뿐이면 가장 옆에서 본 것
        return PartAxis(name, *ends(r["p"], r["d"], [r]), 1, *SIGMA_ONE_VIEW, t=t)
    return None
