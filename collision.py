"""
양팔 사이 충돌 검사 (기구학 모델만 사용, 센서 없음)

각 팔을 capsule (선분 + 반지름) 여러 개로 근사하고, 두 팔의 capsule 쌍마다 표면 사이 거리를 구한다.

    clearance = min over (i, j) [ dist(선분 i, 선분 j) − r_i − r_j ]      (m, 음수면 모델상 겹침)

선분의 끝점은 관절 좌표계 원점 (base → J1 → 팔꿈치 → 손목 → flange → Gripper 끝) 이다.
반지름은 매뉴얼 치수도의 폭 (팔 97 mm, Gripper 145 mm) 에서 잡은 근사값이고 실측한 값이 아니다.
케이블, 잡은 물체, 카메라 마운트는 모델에 없다. 이 검사는 보조 수단이며 충돌이 없음을 보장하지 않는다.
"""

import numpy as np

LINK_RADIUS = 0.055          # 팔 link (m). 치수도의 팔 폭 97 mm 의 절반 + 여유
TOOL_RADIUS = 0.075          # flange → Gripper 끝 (m). 치수도의 Gripper 폭 145 mm 의 절반
TOOL_EXTRA = 0.01            # TCP 보다 Gripper 끝이 더 나와 있는 길이 (m). 치수도 140 mm − tcp_offset 130 mm
# Gripper 를 몸통과 손가락 두 구간으로 나눔. 한 덩어리 (반지름 75 mm) 로 보면 두 그리퍼 끝이 18 cm 안으로 못 들어와
# 한 팔이 상판을 잡고 다른 팔이 다리를 끼우는 작업이 막힌다 (2026-11-27 양팔 기록: 프레임의 18 % 가 "other arm" 으로 거부, 그때 TCP 간 0.18 m)
FINGER_LEN = 0.10            # 끝에서 이 길이는 손가락 구간. 2026-11-27 사용자가 잰 값 "대략 10 cm" (정밀 측정 아님)
FINGER_RADIUS = 0.045        # 손가락이 최대 (70 mm) 로 벌어졌을 때의 반폭 35 mm + 손가락 두께 여유


def segment_distance(p1, q1, p2, q2):
    """선분 p1–q1 과 p2–q2 사이의 최단 거리 (m). 길이 0 인 선분 (점) 도 처리"""

    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a, e, f = d1 @ d1, d2 @ d2, d2 @ r
    eps = 1e-12

    if a <= eps and e <= eps:
        return float(np.linalg.norm(r))
    if a <= eps:
        s, t = 0.0, np.clip(f / e, 0.0, 1.0)
    else:
        c = d1 @ r
        if e <= eps:
            s, t = np.clip(-c / a, 0.0, 1.0), 0.0
        else:
            b = d1 @ d2
            den = a * e - b * b
            s = np.clip((b * f - c * e) / den, 0.0, 1.0) if den > eps else 0.0
            t = (b * s + f) / e
            if t < 0.0:
                s, t = np.clip(-c / a, 0.0, 1.0), 0.0
            elif t > 1.0:
                s, t = np.clip((b - c) / a, 0.0, 1.0), 1.0

    return float(np.linalg.norm((p1 + s * d1) - (p2 + t * d2)))


def arm_capsules(K, q, tcp_offset, T_base=None):
    """
    팔 하나의 capsule 목록 [(끝점 a, 끝점 b, 반지름)]. 좌표는 공통 좌표계 (T_base: 이 팔 base 의 4x4, None 이면 단위행렬)

    K: 기구학 모듈 (fk_frames), q: 관절각 (rad, 6)
    """

    T_base = np.eye(4) if T_base is None else T_base
    frames = K.fk_frames(q)
    pts = [np.zeros(3)] + [T[:3, 3] for T in frames]
    tool_end = frames[-1][:3, 3] + frames[-1][:3, 2] * (tcp_offset + TOOL_EXTRA)

    caps = []
    for a, b in zip(pts[:-1], pts[1:]):
        if np.linalg.norm(b - a) > 1e-6:                 # 원점이 겹치는 좌표계 (J1/J2, J4/J5) 는 건너뜀
            caps.append((a, b, LINK_RADIUS))
    finger_start = tool_end - frames[-1][:3, 2] * FINGER_LEN
    caps.append((pts[-1], finger_start, TOOL_RADIUS))            # 그리퍼 몸통 (손목 카메라 포함)
    caps.append((finger_start, tool_end, FINGER_RADIUS))         # 손가락

    R, p = T_base[:3, :3], T_base[:3, 3]
    return [(R @ a + p, R @ b + p, r) for a, b, r in caps]


def clearance(caps_a, caps_b):
    """두 팔의 capsule 표면 사이 최소 거리 (m). 음수면 모델상 겹침"""

    return min(segment_distance(a1, b1, a2, b2) - r1 - r2 for a1, b1, r1 in caps_a for a2, b2, r2 in caps_b)


def base_transform(x=0.0, y=0.0, z=0.0, yaw_deg=0.0):
    """base 의 위치 (m) 와 수직축 회전 (deg) → 4x4"""

    c, s = np.cos(np.deg2rad(yaw_deg)), np.sin(np.deg2rad(yaw_deg))
    T = np.eye(4)
    T[:3, :3] = [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
    T[:3, 3] = [x, y, z]
    return T
