"""casil/single_arm/reach.py 검증 (2026-11-02, exp006). pytest 없이도 실행: python tests/test_single_arm_reach.py"""
import os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from casil.single_arm.reach import (SingleArmScene, Fixture, LegGeom, ReachCfg, frame_from_axis, evaluate_hole,
                                    fixture_bottom_z, HOME_Q, LIMITS_SDK)


def test_frame_from_axis():
    for d in ([0, 0, -1], [1, 0, 0], [0.6, 0.0, -0.8], [0.3, 0.4, 0.0]):
        d = np.asarray(d, float) / np.linalg.norm(d)
        for yaw in (0.0, 1.0, -2.5):
            R = frame_from_axis(d, yaw)
            assert np.allclose(R.T @ R, np.eye(3), atol=1e-9)
            assert abs(np.linalg.det(R) - 1) < 1e-9
            assert np.allclose(R[:, 2], d, atol=1e-9)


def test_limits_and_tcp():
    sc = SingleArmScene(Fixture(), LegGeom(), [0.3, 0, 0.025], [0, 0, -1], ReachCfg())
    lim = sc.lim
    assert np.allclose(lim[5], [-2.09439, 2.09439])              # 손목 회전은 SDK ±120° 가 더 좁음
    assert np.all(lim[:, 0] >= LIMITS_SDK[:, 0] - 1e-9) and np.all(lim[:, 1] <= LIMITS_SDK[:, 1] + 1e-9)
    p, R = sc._fk(HOME_Q)
    l5 = sc.dd.xpos[sc.m.body("arm/link5").id]
    assert np.allclose(p - R[:, 2] * 0.196, l5, atol=2e-3)       # 빠른 기각에 쓰는 손목 중심 정의
    # 베이스가 작업면 높이: link2(어깨) 높이 0.123
    assert abs(sc.dd.xpos[sc.m.body("arm/link2").id][2] - 0.123) < 1e-6


def test_ik_roundtrip():
    sc = SingleArmScene(Fixture(), LegGeom(), [0.3, 0, 0.025], [0, 0, -1], ReachCfg())
    rng = np.random.default_rng(1)
    n_ok = 0
    for _ in range(10):
        qt = rng.uniform(sc.lim[:, 0] * 0.6, sc.lim[:, 1] * 0.6)
        pt, Rt = sc._fk(qt)
        q, pe, re = sc.ik(pt, Rt, HOME_Q, iters=300)
        if pe < 2e-3 and re < 3:
            n_ok += 1
    assert n_ok >= 8, n_ok                                        # 한 출발점만 쓰므로 일부 실패 허용


def test_collision_detects_floor():
    sc = SingleArmScene(Fixture(), LegGeom(), [0.3, 0, 0.025], [0, 0, -1], ReachCfg())
    q = np.array([0, 2.6, -0.3, 0, 0, 0])                        # 팔을 앞으로 눕혀 손이 작업면 아래로
    p, _ = sc._fk(q)
    assert p[2] < 0
    c = sc.collisions(q, 0.0)
    assert c["arm_env"] > 0


def test_horizontal_case_and_twist_bound():
    r = evaluate_hole(Fixture(mode="top_on_edge"), LegGeom(), [0.90, 0, 0.15], [1, 0, 0], ReachCfg())
    assert r["mouth"]["reach_free"] and r["seated"]["reach_free"]
    assert 0 < r["twist_arc_min_deg"] <= 240 + 5                  # joint6 ±120° 안에서만 돌 수 있음 (다른 관절 보상 1 걸음 여유)
    assert r["fixture_bottom_z_m"] >= 0


def test_vertical_utter_unreachable_same_height():
    r = evaluate_hole(Fixture(), LegGeom(L_out=0.404), [0.30, 0.0, 0.025], [0, 0, -1], ReachCfg(), with_twist=False)
    assert not r["mouth"]["reach_kin"]


def test_camera_view():
    sc = SingleArmScene(Fixture(mode="top_on_edge"), LegGeom(), [0.90, 0, 0.15], [1, 0, 0], ReachCfg(cam="d405_assumed"))
    q = HOME_Q
    c, R6 = sc.cam_center(q, -1.0)                                # 다리를 멀리 (p 음수 → 다리 뒤로) — 가림 없음 확인용
    sc.dd.mocap_pos[0] = [5, 5, 1]
    front = c + R6[:, 2] * 0.3
    v = sc.camera_view(q, -100.0, front)                          # p=−100 → 다리가 멀리 있음
    assert v["in_fov"] and v["in_range"] and v["visible"], v
    back = c - R6[:, 2] * 0.3
    assert not sc.camera_view(q, -100.0, back)["visible"]


def test_fixture_bottom():
    fx = Fixture(mode="top_on_edge", inset=0.045)
    assert fixture_bottom_z(fx, [0.9, 0, 0.15], [1, 0, 0]) > 0
    assert fixture_bottom_z(fx, [0.9, 0, 0.02], [1, 0, 0]) < 0    # 구멍이 너무 낮으면 상판이 작업면을 뚫음


if __name__ == "__main__":
    for k, f in list(globals().items()):
        if k.startswith("test_"):
            f(); print("ok", k)
