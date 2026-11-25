"""공식 PiPER 모델을 쓰는 MuJoCo 동역학 시뮬레이션. 모델을 받지 않았으면 건너뜀 (scripts/fetch_piper_mujoco_model.sh)"""

import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.dirname(__file__))

import piper_kin as K            # noqa: E402
import sim_mujoco as SM          # noqa: E402
import teleop                    # noqa: E402
import test_dual_piper as T      # noqa: E402
from demo_tracker import DemoTracker   # noqa: E402

pytestmark = pytest.mark.skipif(not SM.available(), reason="공식 PiPER MuJoCo 모델이 없음")


def test_model_kinematics_match_code_after_offset():
    """구형 URDF 기반 모델 + joint2/3 영점 보정 = 우리 FK (신형 DH). 남는 차이는 모델의 link6 옆 방향 offset 1.4 mm"""
    bt = {"left": np.eye(4)}
    sim = SM.PiperSim(["left"], bt)
    rng = np.random.default_rng(0)
    for _ in range(200):
        q = rng.uniform(K.JOINT_MIN, K.JOINT_MAX)
        sim.data.qpos[sim.qadr["left"]] = q + SM.JOINT_OFFSET
        sim.mj.mj_forward(sim.model, sim.data)
        p, R = sim.flange_pose("left")
        Tq = K.fk(q)
        assert np.linalg.norm(p - Tq[:3, 3]) < 0.0016
        assert np.allclose(R, Tq[:3, :3], atol=1e-4)


def run_demo(seconds):
    d = T.make_dual("--base-sep", "0.5", "--rot", "twist")       # 실제 실행의 기본 회전 모드
    tr = DemoTracker(realtime=False)
    ready = np.deg2rad(teleop.ROBOTS["piper"].ready_deg)
    for a in d.arms:
        a.arm._q_cmd = ready.copy()
        a.arm._q_target = ready.copy()
    d.sim = SM.InlineSim([(a.side, a.K, a.spec.tcp_offset) for a in d.arms], d.base_T, {a.side: ready for a in d.arms})
    log = []
    for n in range(1, int(seconds * 30)):
        _, st = tr.read()
        d.prestep(st)
        if n == 15:
            for a in d.arms:
                a.engage(st[a.side])
        for a in d.arms:
            a.step(st[a.side])
            for _ in range(3):
                a.arm._advance()
        d.update_sim()
        sim = d.sim.sim
        log.append(dict(t=n / 30 - 1.5, cube=sim.object_pos("cube_red").copy(), gap=sim.finger_gap("left"),
                        err=d.sim.tracking_error_deg("left"), clear=d.clearance, j6=sim.joints("left")[5]))
    return log


def at(log, t):
    return min(log, key=lambda r: abs(r["t"] - t))


def test_demo_grasps_lifts_twists_and_places_the_block():
    log = run_demo(31.0)
    start = at(log, 0.0)["cube"]
    assert at(log, 7.4)["gap"] < 0.040                       # 손가락이 상자 (폭 30 mm) 에 닿아 멈춤
    assert at(log, 9.8)["cube"][2] > 0.15                    # 들어 올림
    assert abs(at(log, 11.0)["j6"] - at(log, 9.5)["j6"]) > np.deg2rad(40)   # 손목 비틀기가 J6 로 전달
    assert at(log, 12.6)["cube"][2] > 0.15                   # 비트는 동안 놓치지 않음
    end = at(log, 19.5)
    assert end["cube"][2] == pytest.approx(0.03, abs=0.005)  # 다시 작업대 위
    assert np.linalg.norm(end["cube"][:2] - start[:2]) < 0.03
    assert end["gap"] > 0.065                                # 손가락 열림
    assert min(r["clear"] for r in log if r["clear"] is not None) > 0.02    # 접근 구간에서 충돌 검사가 멈춤
    assert max(r["err"] for r in log) < 10.0                 # 시뮬레이션 팔이 명령을 따라감 (모델의 제어기 기준)
