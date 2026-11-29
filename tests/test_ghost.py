"""가상 로봇 겹쳐 그리기 (ghost.py): 좌표 변환과 그리기"""

from types import SimpleNamespace

import numpy as np

import ghost
import human_tracker as h
import piper_kin as K

INTR = SimpleNamespace(fx=617.0, fy=617.0, ppx=424.0, ppy=240.0)
TCP = 0.13
Q_READY = np.deg2rad([0.0, 60.0, -55.0, 0.0, 45.0, 0.0])


def camera_C(pitch_deg=10.0):
    """아래로 pitch_deg 숙인 카메라의 카메라 → body 회전"""
    a = np.deg2rad(pitch_deg)
    up = np.array([0.0, -np.cos(a), -np.sin(a)])
    return h.body_rotation(up)


def test_tcp_sits_on_palm_at_reference():
    C = camera_C()
    palm_cam = np.array([0.05, 0.02, 0.80])
    palm_ref = C @ palm_cam
    p_ref = K.fk(Q_READY, TCP)[:3, 3]
    geo = ghost.ghost_geometry(K, Q_READY, TCP, C, palm_ref, p_ref)
    assert np.allclose(geo["tcp"], palm_cam, atol=1e-9)


def test_robot_motion_maps_like_the_hand_mapping():
    """로봇 TCP 가 base 좌표로 d 만큼 움직이면, 화면의 가상 TCP 는 손이 body 좌표로 d 움직인 곳에 있어야 한다 (매핑의 역)"""
    C = camera_C(4.0)
    palm_ref = C @ np.array([0.0, 0.0, 0.9])
    p_ref = np.array([0.30, 0.0, 0.25])
    d = np.array([0.10, -0.05, 0.08])                        # 앞, 오른쪽, 위
    x_cam = ghost.base_to_cam(p_ref + d, C, palm_ref, p_ref)
    assert np.allclose(C @ x_cam, palm_ref + d, atol=1e-9)
    assert x_cam[2] < 0.9                                    # 앞 (카메라 쪽) 으로 갔으니 카메라에 가까워짐
    assert x_cam[1] < 0.0                                    # 위로 갔으니 화면에서 위 (카메라 y 는 아래가 +)

    M = np.diag([1.0, -1.0, 1.0])                            # mirror: 좌우 반전
    x_m = ghost.base_to_cam(p_ref + d, C, palm_ref, p_ref, M)
    assert np.allclose(C @ x_m, palm_ref + M @ d, atol=1e-9)


def test_project_and_near_plane():
    assert np.allclose(ghost.project(np.array([0.0, 0.0, 1.0]), INTR), (424.0, 240.0))
    assert ghost.project(np.array([0.1, 0.0, 0.01]), INTR) is None
    assert ghost.project(np.array([0.1, 0.0, -0.5]), INTR) is None


def test_limit_margin_and_color():
    q = np.deg2rad([0.0, 60.0, -55.0, 0.0, 68.0, 110.0])     # J5 한계 70, J6 한계 120
    m = ghost.limit_margin_deg(K, q)
    assert abs(m[4] - 2.0) < 1e-6 and abs(m[5] - 10.0) < 1e-6
    assert ghost.limit_color(m[4]) == ghost.COL_STOP
    assert ghost.limit_color(m[5]) == ghost.COL_WARN
    assert ghost.limit_color(m[0]) == ghost.COL_OK


def test_draw_changes_image_and_survives_points_behind_camera():
    C = camera_C()
    img = np.zeros((480, 848, 3), np.uint8)
    palm_cam = np.array([0.0, 0.0, 0.8])
    p_ref = K.fk(Q_READY, TCP)[:3, 3]
    geo = ghost.ghost_geometry(K, Q_READY, TCP, C, C @ palm_cam, p_ref)
    assert ghost.draw(img, INTR, geo, ghost.limit_margin_deg(K, Q_READY), palm_cam=palm_cam + [0.1, 0.0, 0.0], label="PiPER")
    assert img.any()

    img2 = np.zeros((480, 848, 3), np.uint8)                 # 손이 카메라 바로 앞: 팔 전체가 카메라 뒤 → 그리지 않음
    geo2 = ghost.ghost_geometry(K, Q_READY, TCP, C, C @ np.array([0.0, 0.0, -1.0]), p_ref)
    assert not ghost.draw(img2, INTR, geo2, ghost.limit_margin_deg(K, Q_READY))
    assert not img2.any()


def test_draw_side_stays_inside_its_box():
    img = np.full((480, 848, 3), 200, np.uint8)
    w, hh = ghost.SIDE_SIZE
    ghost.draw_side(img, (8, 300), K, Q_READY, TCP, np.array([0.10, -0.40, -0.08]), np.array([0.55, 0.40, 0.55]),
                    desk_edge=0.15, want=np.array([0.50, 0.0, 0.30]), title="R")
    box = img[300:300 + hh, 8:8 + w]
    assert (box != 200).any()
    outside = img.copy()
    outside[300:300 + hh, 8:8 + w] = 200
    assert (outside == 200).all()
    ghost.draw_side(img, (800, 400), K, Q_READY, TCP, np.zeros(3), np.ones(3))   # 화면 밖으로 나가는 위치: 조용히 건너뜀
