"""Residual Copilot 환경에 넣을 융합 계산 (open_eval/rc_fusion.py). Isaac 없이 숫자만 확인한다"""

import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "open_eval"))

import rc_fusion as RC      # noqa: E402

DOWN_QUAT = np.array([0.0, 1.0, 0.0, 0.0])        # 손끝 z 축이 아래를 향하는 자세 (x 축 둘레 180 deg)


def tilt_quat(deg, axis=(0.0, 1.0, 0.0)):
    """DOWN_QUAT 를 세계 좌표의 axis 둘레로 deg 만큼 더 돌린 자세"""
    h = np.deg2rad(deg) / 2
    q = np.array([np.cos(h), *(np.sin(h) * np.asarray(axis))])
    w1, x1, y1, z1 = q
    w2, x2, y2, z2 = DOWN_QUAT
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def apply(base_pos, base_quat, res):
    """환경이 하는 것과 같게 residual 을 base 에 더한 목표 (위치, 회전행렬)"""
    from piper_kin import matrix_from_rotvec
    return base_pos + res[:3] * RC.POS_THRESHOLD, matrix_from_rotvec(res[3:6] * RC.ROT_THRESHOLD) @ RC.quat_to_matrix(base_quat)


def test_tool_axis_points_down_for_the_down_quaternion():
    assert np.allclose(RC.quat_to_matrix(DOWN_QUAT) @ RC.TOOL_AXIS, RC.DOWN)


def test_held_part_is_brought_over_the_fixed_part_and_tool_made_vertical():
    P = RC.Params(close_gripper=0.4)
    fixed = np.array([0.40, 0.05, 0.03])
    tip = np.array([0.404, 0.047, 0.10])                    # 지금 손끝: 받는 부품에서 옆으로 5 mm
    held = tip + np.array([0.0, 0.0, -0.01])                # 쥔 부품은 손끝 바로 아래
    base_pos = tip + np.array([0.003, -0.002, -0.01])       # 조작자 목표: 옆으로 더 어긋나고 4 deg 기운 채 내려감
    base_quat = tilt_quat(4.0)
    res, info = RC.residual(base_pos, base_quat, 0.5, tip, DOWN_QUAT, held, fixed, P)
    assert info["name"] == "held -> fixed" and info["p"] > 0.99
    p, R = apply(base_pos, base_quat, res)
    held_new = p + R @ (RC.quat_to_matrix(DOWN_QUAT).T @ (held - tip))
    # 쥔 부품이 받는 부품의 축 위로. 8.6 mm 어긋남의 7 % 가 남는다: 부품 위치 관측 (2.8 mm) 과 조작자 (10 mm) 를 확실한 정도로 가중한 평균이기 때문
    assert np.linalg.norm((held_new - fixed)[:2]) < 0.001
    assert np.degrees(np.arccos(np.clip((R @ RC.TOOL_AXIS) @ RC.DOWN, -1, 1))) < 0.3
    assert abs(p[2] - base_pos[2]) < 0.001                   # 내려가는 양 (축 방향) 은 조작자 것 그대로
    assert res[6] == 0.0                                     # gripper 는 건드리지 않는다


def test_far_from_the_fixed_part_the_pilot_is_left_alone():
    P = RC.Params(close_gripper=0.4)
    tip = np.array([0.20, -0.20, 0.15])
    res, info = RC.residual(tip, DOWN_QUAT, 0.5, tip, DOWN_QUAT, tip + [0, 0, -0.01], np.array([0.45, 0.10, 0.03]), P)
    assert info["p"] < 1e-3 and np.allclose(res, 0.0, atol=1e-3)


def test_open_gripper_is_centred_on_the_part_to_pick():
    P = RC.Params(close_gripper=0.4)
    held = np.array([0.30, 0.00, 0.02])
    base_pos = held + np.array([0.006, -0.004, 0.05])
    res, info = RC.residual(base_pos, tilt_quat(3.0), 0.0, base_pos, DOWN_QUAT, held, np.array([0.45, 0.1, 0.03]), P)
    assert info["name"] == "tool -> held" and info["p"] > 0.99
    p, R = apply(base_pos, tilt_quat(3.0), res)
    assert np.linalg.norm((p - held)[:2]) < 0.0005


def test_residual_stays_within_the_environment_range():
    P = RC.Params(close_gripper=0.4, sigma_h_pos=0.2, sigma_h_rot=2.0)      # 조작자를 거의 믿지 않을 때도
    tip = np.array([0.30, 0.0, 0.10])
    res, _ = RC.residual(tip + [0.1, 0, 0], tilt_quat(50.0), 0.5, tip, DOWN_QUAT, tip + [0, 0, -0.01], np.array([0.30, 0.0, 0.03]), P)
    assert np.all(np.abs(res) <= 1.0)


def test_feedback_removes_the_gap_between_command_and_actual_and_does_not_wind_up():
    """로봇이 명령에서 옆으로 8 mm 밀려나 있을 때 (힘에 물러나는 제어), 되먹임을 넣으면 실제 쥔 부품이 축 위로 온다. 못 움직이는 경우에도 쌓이는 양은 3 cm 에서 멈춘다"""
    P = RC.Params(close_gripper=0.4)
    fixed = np.array([0.40, 0.05, 0.03])
    base_pos = np.array([0.40, 0.05, 0.10])                 # 조작자 목표는 정확히 축 위
    gap = np.array([0.008, 0.0, 0.0])                       # 실제 = 명령 + gap
    off = np.array([0.0, 0.0, -0.01])                       # 쥔 부품은 손끝 아래 1 cm

    def run(integ, steps=90, stuck=False):
        tip = base_pos + gap
        for _ in range(steps):
            res, _info = RC.residual(base_pos, DOWN_QUAT, 0.5, tip, DOWN_QUAT, tip + off, fixed, P, integ)
            if not stuck:
                tip = base_pos + res[:3] * RC.POS_THRESHOLD + gap
        return np.linalg.norm((tip + off - fixed)[:2])

    assert run(None) > 0.007                                # 되먹임이 없으면 8 mm 가 그대로 남는다
    assert run(np.zeros(7)) < 0.0005                        # 되먹임: 6 s 뒤 0.5 mm 안
    integ = np.zeros(7)
    run(integ, steps=600, stuck=True)                       # 부품이 걸려 실제가 전혀 안 움직이는 경우
    assert np.all(np.abs(integ[:3]) <= RC.POS_THRESHOLD + 1e-12)
