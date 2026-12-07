"""명령 융합 (fusion.py, 구조 문서 식 4 ~ 7) 의 성질. 로봇이나 카메라 없이 돈다"""

import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import fusion as F          # noqa: E402
import piper_kin as K       # noqa: E402

RNG = np.random.default_rng(0)
Q_MID = np.deg2rad([10.0, 80.0, -70.0, 15.0, 35.0, -20.0])       # 한계와 특이 자세에서 먼 자세


def rand_rot():
    return K.matrix_from_rotvec(RNG.normal(0, 1.0, 3))


def hand_L(view=(1.0, 0.0, 0.0)):
    return F.hand_precision(rand_rot(), view)


def insert_case(tilt_deg=6.0, off=0.012):
    """구멍 축은 base 의 z 축 (점 c). 쥔 부품은 조금 기울고 옆으로 벗어나 있다"""
    c, z = np.array([0.30, 0.05, 0.10]), np.array([0.0, 0.0, 1.0])
    d = K.matrix_from_rotvec(np.deg2rad(tilt_deg) * F.unit([1.0, -0.5, 0.0])) @ z
    a = c + np.array([off, -0.5 * off, 0.04])                     # 부품 끝
    p_tool = a + 0.15 * d + np.array([0.01, 0.0, 0.0])            # 툴은 부품 끝에서 떨어져 있다 (지렛대)
    return p_tool, a, d, c, z


def test_no_assist_returns_human_command():
    u_h, L = RNG.normal(0, 0.01, 6), hand_L()
    con = F.axis_constraint(*insert_case(), sigma_lateral=0.003, sigma_tilt=np.deg2rad(3))
    assert np.allclose(F.fuse(u_h, L, [], 1.0)[0], u_h)
    assert np.allclose(F.fuse(u_h, L, [con], 0.0)[0], u_h)
    assert F.assist_gain(0.0, 1.0) == 0.0 and F.assist_gain(0.8, 0.5) == 0.4 and F.assist_gain(2.0, 1.0) == 1.0


def test_hand_precision_is_weakest_along_view_and_about_finger_axis():
    R = rand_rot()
    view = F.unit([1.0, 0.3, -0.2])
    S = np.linalg.inv(F.hand_precision(R, view))
    assert np.allclose(S, S.T) and np.all(np.linalg.eigvalsh(S) > 0)
    assert np.isclose(view @ S[:3, :3] @ view, F.HAND_SIGMA_DEPTH ** 2)
    side = F.plane_basis(view)[0]
    assert np.isclose(side @ S[:3, :3] @ side, F.HAND_SIGMA_LATERAL ** 2)
    assert np.isclose(R[:, 0] @ S[3:, 3:] @ R[:, 0], np.deg2rad(F.HAND_SIGMA_ROT_DEG[0]) ** 2)
    assert np.isclose(np.linalg.inv(F.hand_precision(R, view, scale=2.0))[:3, :3][0, 0], 4 * S[0, 0])


def test_axis_constraint_error_goes_to_zero_when_applied_exactly():
    """구속이 말하는 만큼 (A u = b) 움직이면 실제로 선이 축 위에 겹치는가 — 지렛대와 부호 확인"""
    p_tool, a, d, c, z = insert_case()
    for _ in range(4):                                             # 선형화이므로 몇 번 되풀이
        con = F.axis_constraint(p_tool, a, d, c, z, 0.003, np.deg2rad(3))
        u = np.linalg.lstsq(con.A, con.b, rcond=None)[0]
        R = K.matrix_from_rotvec(u[3:])
        a, d, p_tool = p_tool + u[:3] + R @ (a - p_tool), R @ d, p_tool + u[:3]
    N = F.plane_basis(z)
    assert np.linalg.norm(N @ (a - c)) < 1e-6
    assert np.degrees(np.arccos(np.clip(d @ z, -1, 1))) < 1e-3


def test_human_owned_motion_passes_when_constraint_is_satisfied():
    """축 둘레 회전과 축 방향 이동은, 선이 이미 축 위에 있으면 Σ_h 가 어떻든 그대로 나간다"""
    c, z = np.array([0.3, 0.0, 0.1]), F.unit([0.2, -0.1, 1.0])
    a, d = c + 0.07 * z, z
    p_tool = a + 0.15 * z + np.array([0.02, 0.01, 0.0])
    con = F.axis_constraint(p_tool, a, d, c, z, 0.003, np.deg2rad(3))
    w, slide = np.deg2rad(4.0) * z, 0.006 * z
    u_h = np.concatenate([np.cross(w, p_tool - a) + slide, w])     # 부품 축 둘레로 돌리면서 축 방향으로 민다
    assert np.allclose(con.A @ u_h, 0, atol=1e-12)
    for _ in range(5):
        for mode in ("split", "joint"):
            assert np.allclose(F.fuse(u_h, hand_L(RNG.normal(0, 1, 3)), [con], 1.0, mode)[0], u_h, atol=1e-12)


def test_split_never_moves_human_owned_directions():
    """사람 명령이 무엇이든 (구속을 어기는 요청이어도) 보정은 '옆으로 평행 이동 + 부품 끝 중심 회전' 안에만 있다"""
    p_tool, a, d, c, z = insert_case()
    con = F.axis_constraint(p_tool, a, d, c, z, 0.003, np.deg2rad(3))
    assert np.allclose(con.A @ con.C, np.eye(4), atol=1e-12)
    for _ in range(10):
        u_h = np.concatenate([RNG.normal(0, 0.02, 3), RNG.normal(0, 0.2, 3)])
        u, _ = F.fuse(u_h, hand_L(RNG.normal(0, 1, 3)), [con], 1.0)
        du = u - u_h
        v_tip = du[:3] + np.cross(du[3:], a - p_tool)              # 부품 끝의 이동
        assert abs(v_tip @ z) < 1e-12                              # 축 방향으로 밀지 않는다
        assert abs(du[3:] @ d) < 1e-12                             # 부품 축 둘레로 돌리지 않는다


def test_constraint_wins_when_part_is_certain_or_hand_is_lost():
    geo = insert_case()
    u_h = RNG.normal(0, 0.01, 6)
    R, view = rand_rot(), (1.0, 0.0, 0.0)
    L = F.hand_precision(R, view)
    loose = F.axis_constraint(*geo, sigma_lateral=0.05, sigma_tilt=np.deg2rad(30))
    tight = F.axis_constraint(*geo, sigma_lateral=1e-5, sigma_tilt=1e-5)
    r_loose = np.linalg.norm(F.fuse(u_h, L, [loose])[1]["residual_after"])
    r_tight = np.linalg.norm(F.fuse(u_h, L, [tight])[1]["residual_after"])
    r_none = np.linalg.norm(loose.A @ u_h - loose.b)
    assert r_tight < 1e-4 * r_none and r_tight < r_loose < r_none
    mid = F.axis_constraint(*geo, sigma_lateral=0.003, sigma_tilt=np.deg2rad(3))
    r_seen = np.linalg.norm(F.fuse(u_h, L, [mid])[1]["residual_after"])
    r_lost = np.linalg.norm(F.fuse(u_h, F.hand_precision(R, view, inflate=20.0), [mid])[1]["residual_after"])
    assert r_lost < 0.05 * r_seen


def test_assist_strength_changes_output_continuously_and_monotonically():
    geo = insert_case()
    u_h, L = RNG.normal(0, 0.01, 6), hand_L()
    con = F.axis_constraint(*geo, sigma_lateral=0.003, sigma_tilt=np.deg2rad(3))
    for mode in ("split", "joint"):
        step = []
        for n in (41, 401, 4001):
            us = np.array([F.fuse(u_h, L, [con], b, mode)[0] for b in np.linspace(0, 1, n)])
            res = [((con.A @ u - con.b) @ con.W @ (con.A @ u - con.b)) for u in us]
            assert np.all(np.diff(res) < 0)                        # 구속 오차는 β 가 클수록 작다
            step.append(np.abs(np.diff(us, axis=0)).max())
        total = np.abs(us[-1] - us[0]).max()
        assert step[2] < step[1] < step[0] and step[2] < 0.05 * total   # β 를 잘게 나누면 한 번에 바뀌는 양도 준다 (튀는 곳이 없다)
        # 다만 구속 (σ 3 mm, 3 deg) 이 손 (σ 7 ~ 20 mm, 5 ~ 10 deg) 보다 훨씬 확실해서 β 가 작을 때 대부분 바뀐다: β = 0.1 에서 이미 90 % 넘게
        early = F.fuse(u_h, L, [con], 0.1, mode)[0]
        assert np.linalg.norm(early - us[0]) > 0.9 * np.linalg.norm(us[-1] - us[0])


def test_pick_ignores_axis_sign():
    c, z = np.array([0.3, 0.0, 0.05]), F.unit([1.0, 0.2, 0.0])
    p_tool, d = c + np.array([0.0, 0.01, 0.1]), F.unit([1.0, 0.25, 0.05])
    a = F.axis_constraint(p_tool, p_tool, d, c, z, 0.003, 0.05, sign_free=True)
    b = F.axis_constraint(p_tool, p_tool, d, c, -z, 0.003, 0.05, sign_free=True)
    u_h, L = np.zeros(6), hand_L()
    assert np.allclose(F.fuse(u_h, L, [a])[0], F.fuse(u_h, L, [b])[0], atol=1e-12)


def test_rigid_pair_passes_common_motion_and_removes_relative_drift():
    p_a, R_a = np.array([0.3, 0.2, 0.2]), rand_rot()
    p_rel, R_rel = np.array([0.0, -0.4, 0.02]), rand_rot()
    p_b, R_b = p_a + R_a @ p_rel, R_a @ R_rel
    L = np.zeros((12, 12)); L[:6, :6], L[6:, 6:] = hand_L(), hand_L()
    # 두 손 묶음이 한 덩어리로 움직이는 명령 (점 p_a 둘레 회전 + 이동) 은 그대로 나간다
    v, w = np.array([0.004, -0.002, 0.003]), np.deg2rad([2.0, -1.0, 3.0])
    u_h = np.concatenate([v, w, v + np.cross(w, p_b - p_a), w])
    con = F.rigid_pair_constraint(p_a, R_a, p_b, R_b, p_rel, R_rel, 0.002, np.deg2rad(1))
    assert np.allclose(con.b, 0, atol=1e-12) and np.allclose(con.A @ u_h, 0, atol=1e-12)
    assert np.allclose(F.fuse(u_h, L, [con])[0], u_h, atol=1e-12)
    # b 손이 벗어나 있으면 그 어긋남을 줄이는 쪽으로 명령이 바뀐다
    p_b2, R_b2 = p_b + np.array([0.01, 0.0, -0.005]), K.matrix_from_rotvec(np.deg2rad([0.0, 4.0, 0.0])) @ R_b
    con = F.rigid_pair_constraint(p_a, R_a, p_b2, R_b2, p_rel, R_rel, 1e-5, 1e-5)
    assert np.allclose(con.A @ con.C, np.eye(6), atol=1e-9)
    u, info = F.fuse(np.zeros(12), L, [con])
    assert np.linalg.norm(info["residual_after"]) < 1e-3 * np.linalg.norm(info["residual_before"])
    Ra, Rb = K.matrix_from_rotvec(u[3:6]), K.matrix_from_rotvec(u[9:])
    pa, pb = p_a + u[:3], p_b2 + u[6:9]
    assert np.linalg.norm(pb - pa - Ra @ R_a @ p_rel) < 1e-3       # 선형화 오차 안에서 상대 위치가 돌아온다
    assert np.linalg.norm(K.rotvec_from_matrix((Rb @ R_b2) @ (Ra @ R_a @ R_rel).T)) < 1e-2


def test_fuse_ik_matches_closed_form_away_from_limits():
    J, _ = K.jacobian(Q_MID)
    u_h, L = np.concatenate([RNG.normal(0, 0.002, 3), RNG.normal(0, 0.01, 3)]), hand_L()
    con = F.axis_constraint(*insert_case(tilt_deg=1.0, off=0.002), sigma_lateral=0.003, sigma_tilt=np.deg2rad(3))
    for mode in ("split", "joint"):
        dq, info = F.fuse_ik(J, Q_MID, u_h, L, [con], 1.0, K.JOINT_MIN, K.JOINT_MAX, np.full(6, 1.0), damping=1e-6, mode=mode)
        assert not info["at_limit"].any()
        assert np.allclose(info["u_star"], F.fuse(u_h, L, [con], 1.0, mode)[0])
        assert np.allclose(info["u_out"], info["u_star"], atol=1e-6)
        assert np.allclose(dq, np.linalg.solve(J, info["u_star"]), atol=1e-5)


def test_fuse_ik_respects_limits_and_spends_them_on_the_constraint():
    """
    속도 한계로 요청을 다 못 낼 때: 한계를 넘지 않고, 모자란 만큼을 모든 방향에서 똑같이 줄이지 않는다.
    한계 없이 푼 답을 한계에 맞게 통째로 줄인 것 (흔한 방법) 과 비교해, 구속 오차 (각자의 σ 로 나눈 값) 가 작아야 한다.
    구속이 절대 우선은 아니다: 가중 최소제곱이라 구속도 자기 σ 의 한두 배까지는 양보한다.
    """
    J, T = K.jacobian(Q_MID)
    p_tool, R_tool = T[:3, 3], T[:3, :3]
    z = R_tool[:, 2]                                               # 쥔 부품은 툴의 접근 방향으로 뻗어 있다
    c = p_tool + 0.15 * z + F.plane_basis(z)[0] * 0.004            # 구멍 축이 4 mm 옆에 있다
    con = F.axis_constraint(p_tool, p_tool + 0.15 * z, z, c, z, sigma_lateral=0.001, sigma_tilt=np.deg2rad(1))
    u_h = np.concatenate([0.03 * F.plane_basis(z)[1], np.deg2rad(15.0) * z])     # 사람은 옆으로 크게 움직이면서 축 둘레로 돌리라고 한다
    L = F.hand_precision(R_tool, (1.0, 0.0, 0.0))
    dq_max = np.full(6, np.deg2rad(60.0) / 30.0)                   # 60 deg/s, 30 Hz
    dq, info = F.fuse_ik(J, Q_MID, u_h, L, [con], 1.0, K.JOINT_MIN, K.JOINT_MAX, dq_max)
    assert np.all(np.abs(dq) <= dq_max + 1e-9) and info["at_limit"].any()
    assert np.all(Q_MID + dq >= K.JOINT_MIN - 1e-9) and np.all(Q_MID + dq <= K.JOINT_MAX + 1e-9)
    assert np.linalg.norm(info["shortfall"]) > 0

    dq_free = np.linalg.solve(J, info["u_star"])
    dq_scaled = dq_free * min(1.0, (dq_max / np.abs(dq_free)).min())
    in_sigma = lambda dq_: np.sqrt(np.diag(con.W)) * (con.A @ J @ dq_ - con.b)   # 구속 오차 / σ
    assert np.linalg.norm(in_sigma(dq)) < 0.5 * np.linalg.norm(in_sigma(dq_scaled))
    assert np.abs(in_sigma(dq)[:2]).max() < 0.5                    # 옆으로 4 mm 어긋난 것은 거의 다 고친다 (통째로 줄이면 3.5 mm 가 남는다)
    assert np.linalg.norm(in_sigma(dq)) < 2.0

    # 관절이 한계에 붙어 있으면 그 바깥으로는 나가지 않는다
    q = Q_MID.copy(); q[4] = K.JOINT_MAX[4]
    Jq, _ = K.jacobian(q)
    dq, info = F.fuse_ik(Jq, q, np.concatenate([np.zeros(3), np.deg2rad([5.0, 5.0, 5.0])]), hand_L(), [], 0.0, K.JOINT_MIN, K.JOINT_MAX, dq_max)
    assert dq[4] <= 1e-12


def test_joint_form_leaks_into_axial_direction_and_split_does_not():
    """
    문서의 식 (5) 그대로 (joint) 의 성질: 손 오차가 큰 방향 (depth) 이 구속 축과 비스듬하면, 옆으로 맞추는 보정이 축 방향 (사람이 맡는 방향) 에도 섞인다.
    depth 방향이 축과 나란하거나 수직이면 섞이지 않는다. split 은 어느 경우에도 섞이지 않는다.
    """
    z = np.array([0.0, 0.0, 1.0])
    c = np.array([0.3, 0.0, 0.1])
    a = c + np.array([0.0, 0.0, 0.05])                             # 부품 끝은 이미 축 위에 있다
    con = F.axis_constraint(a, a, z, c, z, sigma_lateral=0.002, sigma_tilt=np.deg2rad(2))
    u_h = np.array([0.030, 0.0, 0.0, 0.0, 0.0, 0.0])               # 사람 (또는 손 추정의 흔들림) 이 옆으로 30 mm 를 요청
    for view, leak in (((1.0, 0.0, 0.0), False), ((0.0, 0.0, 1.0), False), ((1.0, 0.0, 1.0), True)):
        L = F.hand_precision(np.eye(3), view)
        uj, us = F.fuse(u_h, L, [con], 1.0, "joint")[0], F.fuse(u_h, L, [con], 1.0, "split")[0]
        assert abs(uj[0]) < 0.004 and abs(us[0]) < 0.004           # 옆으로는 둘 다 거의 다 막는다
        assert abs(us[2]) < 1e-12                                  # split 은 축 방향으로 밀지 않는다
        assert (abs(uj[2]) > 0.015) == leak                        # joint 는 비스듬할 때 축 방향으로 15 mm 넘게 민다
