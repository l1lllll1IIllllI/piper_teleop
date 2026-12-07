"""손 방향 (비틀기) 과 다섯 손가락 펴짐 추정: 합성 landmark 로 확인"""

import numpy as np

import human_tracker as h


def flat_hand():
    """오른손, 손가락 방향 +x, 손등이 +z 를 향하는 납작한 손의 landmark 21 개 (m)"""

    P = np.zeros((21, 3))
    mcp_y = {1: -0.035, 5: -0.03, 9: -0.01, 13: 0.01, 17: 0.03}     # 엄지쪽이 -y
    for chain in h.FINGER_CHAINS:
        base = chain[0]
        x0 = 0.03 if base == 1 else 0.09
        for k, idx in enumerate(chain):
            P[idx] = [x0 + 0.03 * k, mcp_y[base], 0.0]
    return P


def fist():
    P = flat_hand()
    for a, b, c, d in h.FINGER_CHAINS:                               # 마디를 말아 넣음: 끝이 MCP 근처로
        P[b] = P[a] + [0.03, 0.0, -0.005]
        P[c] = P[b] + [0.0, 0.0, -0.03]
        P[d] = P[c] + [-0.03, 0.0, 0.0]
    return P


def rot(axis, deg):
    a = np.deg2rad(deg)
    k = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K


def twist_of(R, R0):
    """R0 대비 손가락 축 둘레 회전각 (deg)"""
    dR = R @ R0.T
    x = R0[:, 0]
    rv = np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]])
    ang = np.arccos(np.clip((np.trace(dR) - 1) / 2, -1, 1))
    n = np.linalg.norm(rv)
    return 0.0 if n < 1e-9 else float(np.degrees(ang * np.dot(rv / n, x)))


def test_knuckle_and_palm_frames_agree_on_a_clean_hand():

    P = flat_hand()
    for side in ("right", "left"):
        for deg in (0, 30, -60, 100):
            Q = P @ rot([1, 0, 0], deg).T
            Rk, Rp = h.hand_frame(Q, side, "knuckle"), h.hand_frame(Q, side, "palm")
            assert np.allclose(Rk, Rp, atol=1e-6)
            assert np.allclose(Rk.T @ Rk, np.eye(3), atol=1e-9) and np.linalg.det(Rk) > 0.99


def test_knuckle_and_palm_frames_are_equally_sensitive_to_landmark_noise():
    """
    손가락이 카메라를 향하는 자세에서 landmark 에 잡음을 넣으면 두 방식의 비틀기 오차가 같다
    (관절 선 방식으로 바꾸면 나아질 것이라는 가설이 틀렸음을 남겨 둠 → 기본값은 이전 방식 그대로)
    """

    to_cam = rot([0, 1, 0], 90)
    rng = np.random.default_rng(0)
    err = {"knuckle": [], "palm": []}
    for true_twist in (-60, -20, 0, 20, 60):
        clean = flat_hand() @ rot([1, 0, 0], true_twist).T @ to_cam.T
        ref = flat_hand() @ to_cam.T
        for _ in range(200):
            Q = clean.copy()
            Q[0, :2] += rng.normal(0, 0.015, 2)
            Q[:, 2] += rng.normal(0, 0.004, 21)
            for m in err:
                e = twist_of(h.hand_frame(Q, "right", m), h.hand_frame(ref, "right", m)) - true_twist
                err[m].append((e + 180) % 360 - 180)
    rms = {m: float(np.sqrt(np.mean(np.square(v)))) for m, v in err.items()}
    assert abs(rms["knuckle"] - rms["palm"]) < 0.5, rms
    assert h.HAND_LATERAL == "palm"


def test_hand_openness_spans_fist_to_flat():

    assert h.hand_openness(flat_hand()) == 1.0
    assert h.hand_openness(fist()) == 0.0
    half = flat_hand()                                               # 마디마다 45 deg 씩 굽힘
    for a, b, c, d in h.FINGER_CHAINS:
        seg, ang, p = 0.03, 0.0, half[a].copy()
        for idx in (b, c, d):
            ang += np.deg2rad(45.0)
            p = p + seg * np.array([np.cos(ang), 0.0, -np.sin(ang)])
            half[idx] = p
    v = h.hand_openness(half)
    assert 0.2 < v < 0.8, v
    # 손 크기와 방향에 무관
    assert h.hand_openness(1.3 * flat_hand() @ rot([0.3, 1, 0.2], 70).T) == 1.0


def test_ray_rotation_maps_optical_axis_to_ray():
    rng = np.random.default_rng(0)
    assert np.allclose(h.ray_rotation(np.array([0.0, 0.0, 1.0])), np.eye(3))
    for _ in range(20):
        ray = h.unit(np.array([rng.uniform(-0.7, 0.7), rng.uniform(-0.4, 0.4), 1.0]))
        R = h.ray_rotation(ray)
        assert np.allclose(R @ R.T, np.eye(3), atol=1e-9) and np.isclose(np.linalg.det(R), 1.0)
        assert np.allclose(R @ np.array([0.0, 0.0, 1.0]), ray, atol=1e-9)
        # 가장 작은 회전: 회전각 = 광축과 시선 사이의 각
        assert np.isclose(np.arccos((np.trace(R) - 1) / 2), np.arccos(ray[2]), atol=1e-9)


def test_to_camera_axes_undoes_the_crop_view_rotation():
    """잘라 낸 영상 기준으로 본 손 (시선이 z 축) 을 카메라 축 기준으로 되돌리는가. 영상 가운데에서는 아무것도 바꾸지 않는가"""
    from types import SimpleNamespace
    intr = SimpleNamespace(fx=610.0, fy=610.0, ppx=424.0, ppy=240.0)
    rng = np.random.default_rng(1)
    for _ in range(20):
        P_cam = rng.normal(0, 0.05, (21, 3))                       # 카메라 축 기준의 참 keypoint (손목 기준 상대 위치)
        px = np.array([rng.uniform(0, 848), rng.uniform(0, 480)])
        ray = h.unit(np.array([(px[0] - intr.ppx) / intr.fx, (px[1] - intr.ppy) / intr.fy, 1.0]))
        P_crop = P_cam @ h.ray_rotation(ray)                      # 시선이 z 축인 좌표로 본 것 (R^T p)
        P_back, off = h.to_camera_axes(P_crop, px, intr)
        assert np.allclose(P_back, P_cam, atol=1e-9)
        assert np.isclose(off, np.degrees(np.arccos(ray[2])))
        assert np.allclose(h.hand_frame(P_back, "right"), h.ray_rotation(ray) @ h.hand_frame(P_crop, "right"), atol=1e-9)
    P_mid, off = h.to_camera_axes(P_cam, (intr.ppx, intr.ppy), intr)
    assert np.allclose(P_mid, P_cam) and off == 0.0
    _, off_edge = h.to_camera_axes(P_cam, (848.0, 240.0), intr)
    assert 34.0 < off_edge < 35.5                                  # 848 x 480, fx 610 의 가로 가장자리
