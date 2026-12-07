"""
가상 로봇 겹쳐 그리기 (ghost): 카메라 화면의 사람 손 위치에 로봇 팔 모델을 그린다

왜: 2026-11-27 기록에서 추종 프레임의 최대 18 % 가 로봇이 낼 수 없는 툴 방향 요구, 최대 20 % 가 바닥 한계였다.
    조작자는 자기 손이 로봇에게 불가능한 자세를 요구하는지 볼 방법이 없었다 (소리와 옆 패널의 글자뿐).
    → 로봇을 "손에 쥐고 있는 것처럼" 화면에 그려, 관절 한계와 손-로봇 어긋남을 손 옆에서 바로 보이게 한다.

어떻게: 상대 위치 매핑 (camera) 은  p_robot = p_ref + M (h − h_ref) · s  이다 (h: body frame 손바닥, M: mirror).
    s = 1 로 두고 거꾸로 풀면 로봇 base 좌표의 점 x 가 놓일 카메라 좌표가 정해진다:

        x_cam = Cᵀ ( h_ref + Mᵀ (x − p_ref) )            (C: 카메라 → body 회전)

    즉 추종을 시작한 순간 로봇 그리퍼 끝이 손바닥에 오도록 가상 base 를 놓고, 다음 추종 시작까지 고정한다
    (실제 로봇의 base 가 고정이므로). 손이 요구하는 위치와 그리퍼 끝이 벌어지면 로봇이 못 따라가고 있다는 뜻이다
    (지연, 작업 공간·관절 한계, 정밀 배율). 기준을 다시 잡은 뒤에는 손과 그리퍼 끝이 화면에서 떨어져 있을 수 있다.

그리는 것은 명령 관절각의 기구학 모델일 뿐이다. 실제 로봇의 위치를 잰 것이 아니고, 로봇을 움직이지도 않는다.
가림 (occlusion) 은 처리하지 않는다: 몸 뒤에 있어야 할 링크도 반투명으로 위에 그려진다.
"""

import cv2
import numpy as np

import collision

ALPHA = 0.60                     # 링크 몸통을 겹쳐 그리는 불투명도 (가운데 선은 불투명)
BONE_PX = 3                      # 가운데 선 굵기
NEAR_Z = 0.08                    # 카메라에서 이보다 가까운 (또는 뒤의) 점은 그리지 않음 (m)
LIMIT_WARN_DEG = 15.0            # 관절 한계까지 이보다 가까우면 주황
LIMIT_STOP_DEG = 5.0             # 이보다 가까우면 빨강
GAP_SHOW_M = 0.02                # 손바닥 ↔ 가상 그리퍼 끝이 이보다 벌어지면 선으로 표시
GAP_BAD_M = 0.06                 # 이보다 벌어지면 빨강

COL_FOLLOW = (230, 200, 60)      # BGR. 추종 중
COL_PREVIEW = (170, 170, 170)    # 추종 전 (손에 붙여 미리 보기)
COL_HOLD = (60, 160, 255)        # 멈춤 / 경고
COL_OK, COL_WARN, COL_STOP = (90, 220, 90), (40, 170, 255), (50, 50, 255)


def base_to_cam(x_base, C, palm_ref, p_ref, mirror=None):
    """로봇 base 좌표의 점 (..., 3) → 카메라 좌표 (m). palm_ref: 기준 손바닥 (body frame), p_ref: 그때의 TCP (base frame)"""

    M = np.eye(3) if mirror is None else mirror
    d = (np.asarray(x_base, dtype=float) - p_ref) @ M           # 행벡터 × M = Mᵀ × 열벡터
    return (palm_ref + d) @ C                                   # 행벡터 × C = Cᵀ × 열벡터


def project(p_cam, intr):
    """카메라 좌표 (3,) → 픽셀 (u, v). 카메라 뒤 / 너무 가까우면 None. 렌즈 왜곡은 무시 (D435 컬러는 왜곡 계수 0)"""

    if p_cam[2] < NEAR_Z:
        return None
    return (intr.fx * p_cam[0] / p_cam[2] + intr.ppx, intr.fy * p_cam[1] / p_cam[2] + intr.ppy)


def limit_margin_deg(K, q):
    """관절마다 가까운 쪽 한계까지 남은 각 (deg)"""

    return np.rad2deg(np.minimum(q - K.JOINT_MIN, K.JOINT_MAX - q))


def limit_color(margin_deg):

    if margin_deg < LIMIT_STOP_DEG:
        return COL_STOP
    if margin_deg < LIMIT_WARN_DEG:
        return COL_WARN
    return COL_OK


def ghost_geometry(K, q, tcp_offset, C, palm_ref, p_ref, mirror=None):
    """
    return dict
        caps    [(a_cam, b_cam, 반지름 m)]   링크 capsule (collision.arm_capsules 와 같은 모델)
        joints  [(p_cam, 관절 번호 0~5)]     관절 축 위치
        tcp     그리퍼 끝 (카메라 좌표)
    """

    to_cam = lambda x: base_to_cam(x, C, palm_ref, p_ref, mirror)
    caps = [(to_cam(a), to_cam(b), r) for a, b, r in collision.arm_capsules(K, q, tcp_offset)]
    frames = K.fk_frames(q)
    # 관절 i 의 축은 frame i−1 의 원점을 지난다고 보고 표시 (J1: base, 표시 위치일 뿐 정확한 축 위치는 아님)
    origins = [np.zeros(3)] + [T[:3, 3] for T in frames[:-1]]
    joints = [(to_cam(o), i) for i, o in enumerate(origins)]
    tcp = to_cam(K.fk(q, tcp_offset)[:3, 3])
    return dict(caps=caps, joints=joints, tcp=tcp)


def draw(img, intr, geo, margins_deg, color=COL_FOLLOW, want_cam=None, label=None, alpha=ALPHA):
    """
    img 에 가상 팔을 반투명으로 그림 (img 를 바꿈). 그린 것이 있으면 True

    margins_deg: 관절별 한계 여유 (deg) → 관절 표시 색
    want_cam: 손이 요구하는 그리퍼 끝 위치 (카메라 좌표). 주면 X 로 표시하고 그리퍼 끝과의 거리를 선과 숫자로 표시
    """

    layer = img.copy()
    drawn = False

    for a, b, r in geo["caps"]:
        pa, pb = project(a, intr), project(b, intr)
        if pa is None or pb is None:
            continue
        z = 0.5 * (a[2] + b[2])
        thick = int(np.clip(2.0 * r * intr.fx / z, 2, 80))
        cv2.line(layer, (int(pa[0]), int(pa[1])), (int(pb[0]), int(pb[1])), color, thick, cv2.LINE_AA)
        drawn = True

    if not drawn:
        return False
    cv2.addWeighted(layer, alpha, img, 1.0 - alpha, 0.0, dst=img)
    for a, b, r in geo["caps"]:                          # 가운데 선: 정면에서 보면 몸통이 서로 겹쳐 덩어리로 보여서 뼈대를 따로 그림
        pa, pb = project(a, intr), project(b, intr)
        if pa is not None and pb is not None:
            cv2.line(img, (int(pa[0]), int(pa[1])), (int(pb[0]), int(pb[1])), color, BONE_PX, cv2.LINE_AA)

    # 관절: 위치가 겹치는 관절 (J1/J2, J4/J5) 은 반지름을 달리해 겹쳐 그림. 한계에 가까운 관절만 번호를 씀
    seen = []
    for p, i in geo["joints"]:
        px = project(p, intr)
        if px is None:
            continue
        c = (int(px[0]), int(px[1]))
        n_same = sum(1 for s in seen if abs(s[0] - c[0]) + abs(s[1] - c[1]) < 6)
        seen.append(c)
        col = limit_color(margins_deg[i])
        cv2.circle(img, c, 6 + 5 * n_same, col, 2 if n_same else -1, cv2.LINE_AA)
        if margins_deg[i] < LIMIT_WARN_DEG:
            cv2.putText(img, f"J{i + 1} {margins_deg[i]:.0f}", (c[0] + 10, c[1] + 5 + 14 * n_same),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 2, cv2.LINE_AA)

    tip = project(geo["tcp"], intr)
    if tip is not None:
        tc = (int(tip[0]), int(tip[1]))
        cv2.drawMarker(img, tc, color, cv2.MARKER_CROSS, 14, 2, cv2.LINE_AA)
        if label:
            cv2.putText(img, label, (tc[0] + 10, tc[1] + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2, cv2.LINE_AA)
        if want_cam is not None:
            gap = float(np.linalg.norm(want_cam - geo["tcp"]))
            hp = project(want_cam, intr)
            if gap > GAP_SHOW_M and hp is not None:
                col = COL_STOP if gap > GAP_BAD_M else COL_WARN
                hc = (int(hp[0]), int(hp[1]))
                cv2.drawMarker(img, hc, col, cv2.MARKER_TILTED_CROSS, 12, 2, cv2.LINE_AA)
                cv2.line(img, tc, hc, col, 2, cv2.LINE_AA)
                cv2.putText(img, f"{gap * 100:.0f} cm", ((tc[0] + hc[0]) // 2 + 6, (tc[1] + hc[1]) // 2),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 2, cv2.LINE_AA)
    return True


# ------------------------------------------------------------
# 옆에서 본 그림 (inset)
# ------------------------------------------------------------

SIDE_PLOT_W = 190                # 옆에서 본 그림의 폭 (px)
SIDE_BARS_W = 66                 # 그 오른쪽, 관절별 한계 여유 막대의 폭 (px)
SIDE_SIZE = (SIDE_PLOT_W + SIDE_BARS_W, 150)     # 상자 전체 폭, 높이 (px)
BAR_FULL_DEG = 60.0              # 막대가 가득 차는 여유 (deg). 이보다 여유가 크면 더 구분하지 않음
SIDE_X_RANGE = (-0.12, 0.66)     # 그리는 범위: base 축에서의 수평 거리 (m)
SIDE_Z_TOP = 0.62                # 위쪽 끝 (m, base 바닥면 = 0)


def draw_side(img, origin, K, q, tcp_offset, ws_min, ws_max, desk_edge=None, want=None, color=COL_FOLLOW, title=""):
    """
    팔을 옆에서 본 그림을 img 의 origin (왼쪽 위 px) 에 그림. 가로축 = base 축에서의 수평 거리, 세로축 = 높이

    정면 카메라에서는 팔이 카메라 쪽으로 뻗어 있어 겹쳐 그린 팔의 앞뒤·위아래 여유가 안 보인다 → 옆에서 본 그림으로 보충.
    J1 로 팔이 돌아가도 팔이 놓인 수직면에서 본 모양이므로 좌우 위치는 이 그림에 나오지 않는다.

    ws_min / ws_max: TCP 허용 범위 (base frame). ws_min[2] = 작업면 높이
    desk_edge: 로봇이 놓인 책상의 앞 가장자리 (m). None 이면 책상 면을 그림 폭 전체로 그림
    want: 사람 손이 요구하는 TCP 위치 (base frame, 배율 1 기준). 로봇 TCP 와 벌어지면 못 따라가는 중
    """

    w, h = SIDE_SIZE
    ox, oy = origin
    if img[oy:oy + h, ox:ox + w].shape[:2] != (h, w):            # 화면 밖으로 나가는 위치
        return
    full, img = img, (img[oy:oy + h, ox:ox + w] * 0.35).astype(np.uint8)   # 상자 안에서만 그림 (배경은 어둡게)
    x0, y0 = 0, 0
    wp = SIDE_PLOT_W
    z_lo = min(float(ws_min[2]), 0.0) - 0.06
    sx = wp / (SIDE_X_RANGE[1] - SIDE_X_RANGE[0])
    sz = h / (SIDE_Z_TOP - z_lo)
    k = min(sx, sz)

    def px(rho, z):
        return (int(x0 + (rho - SIDE_X_RANGE[0]) * k), int(y0 + h - (z - z_lo) * k))

    def rho_z(p):
        return float(np.hypot(p[0], p[1])), float(p[2])

    cv2.rectangle(img, (x0, y0), (x0 + w - 1, y0 + h - 1), (120, 120, 120), 1)

    # 로봇이 놓인 책상 면 (z = 0), 작업면 (TCP 최저 높이), TCP 앞뒤 범위
    edge = SIDE_X_RANGE[1] if desk_edge is None else desk_edge
    cv2.line(img, px(SIDE_X_RANGE[0], 0.0), px(edge, 0.0), (150, 150, 150), 2)
    if desk_edge is not None:
        cv2.line(img, px(edge, 0.0), px(edge, z_lo), (150, 150, 150), 2)
    cv2.line(img, px(SIDE_X_RANGE[0] if desk_edge is None else edge, ws_min[2]), px(SIDE_X_RANGE[1], ws_min[2]), (60, 60, 200), 1)
    for xr in (ws_min[0], ws_max[0]):
        cv2.line(img, px(xr, max(ws_min[2], z_lo)), px(xr, min(ws_max[2], SIDE_Z_TOP)), (90, 90, 90), 1)

    frames = K.fk_frames(q)
    pts = [np.zeros(3)] + [T[:3, 3] for T in frames] + [K.fk(q, tcp_offset)[:3, 3]]
    pp = [px(*rho_z(p)) for p in pts]
    for a, b in zip(pp[:-1], pp[1:]):
        cv2.line(img, a, b, color, 3, cv2.LINE_AA)
    margins = limit_margin_deg(K, q)
    worst = int(np.argmin(margins))
    seen = []
    for i in range(6):                                           # 관절 i 표시 위치: frame i−1 원점 (J1 은 base)
        c = pp[i]
        n_same = sum(1 for s in seen if abs(s[0] - c[0]) + abs(s[1] - c[1]) < 4)
        seen.append(c)
        cv2.circle(img, c, 3 + 3 * n_same, limit_color(margins[i]), 1 if n_same else -1, cv2.LINE_AA)
    cv2.circle(img, pp[-1], 4, (255, 255, 255), -1, cv2.LINE_AA)

    if want is not None:
        wc = px(*rho_z(want))
        gap = float(np.linalg.norm(np.asarray(want) - pts[-1]))
        if gap > GAP_SHOW_M:
            col = COL_STOP if gap > GAP_BAD_M else COL_WARN
            cv2.drawMarker(img, wc, col, cv2.MARKER_TILTED_CROSS, 9, 2, cv2.LINE_AA)
            cv2.line(img, pp[-1], wc, col, 1, cv2.LINE_AA)

    tool_z = frames[-1][:3, 2]
    pitch = np.rad2deg(np.arcsin(np.clip(-tool_z[2], -1.0, 1.0)))   # 툴이 수평에서 아래로 숙인 각
    cv2.putText(img, f"{title} tilt {pitch:.0f}", (x0 + 5, y0 + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (230, 230, 230), 1, cv2.LINE_AA)
    cv2.putText(img, f"J{worst + 1} {margins[worst]:.0f} deg left", (x0 + 5, y0 + 30), cv2.FONT_HERSHEY_SIMPLEX, 0.42,
                limit_color(margins[worst]), 1, cv2.LINE_AA)

    # 관절 6 개의 한계 여유를 막대로 (가장 가까운 관절 하나만 적으면 나머지가 얼마나 남았는지 알 수 없었음)
    cv2.line(img, (wp, 0), (wp, h - 1), (120, 120, 120), 1)
    top, bot = 20, h - 30
    cv2.putText(img, "limit", (wp + 6, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (200, 200, 200), 1, cv2.LINE_AA)
    for i in range(6):
        bx = wp + 5 + i * 10
        col = limit_color(margins[i])
        fill = float(np.clip(margins[i] / BAR_FULL_DEG, 0.0, 1.0))
        cv2.rectangle(img, (bx, top), (bx + 6, bot), (80, 80, 80), 1)
        cv2.rectangle(img, (bx, int(bot - fill * (bot - top))), (bx + 6, bot), col, -1)
        cv2.putText(img, str(i + 1), (bx, bot + 12), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (220, 220, 220), 1, cv2.LINE_AA)
    for dy, d in ((LIMIT_WARN_DEG, COL_WARN), (LIMIT_STOP_DEG, COL_STOP)):       # 주황 / 빨강으로 바뀌는 높이
        yy = int(bot - dy / BAR_FULL_DEG * (bot - top))
        cv2.line(img, (wp + 3, yy), (w - 2, yy), d, 1)
    cv2.putText(img, f"min {margins[worst]:.0f}", (wp + 5, h - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.38, limit_color(margins[worst]), 1, cv2.LINE_AA)
    full[oy:oy + h, ox:ox + w] = img
