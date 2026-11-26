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


# ------------------------------------------------------------ 가구 조립 (소형 탁자)

def run_assembly(seconds=120.0):
    import sim_furniture as F
    from demo_assembly import AssemblyOperator

    d = T.make_dual("--base-sep", "0.5", "--rot", "full")
    op = AssemblyOperator(realtime=False)
    d.tracker = op
    ready = np.deg2rad(teleop.ROBOTS["piper"].ready_deg)
    for a in d.arms:
        a.arm._q_cmd = ready.copy()
        a.arm._q_target = ready.copy()
    d.sim = SM.InlineSim([(a.side, a.K, a.spec.tcp_offset) for a in d.arms], d.base_T, {a.side: ready for a in d.arms},
                         scene="table")
    op.feedback = d.sim.snapshot
    for n in range(1, int(seconds * 30)):
        _, st = op.read()
        d.prestep(st)
        if n == 15:
            for a in d.arms:
                a.engage(st[a.side])
        for a in d.arms:
            a.step(st[a.side])
            for _ in range(3):
                a.arm._advance()
        d.update_sim()
        if op.done:
            break
    return d, op, n / 30, F.check(d.sim.sim)


def test_snap_rule_needs_alignment_and_release():
    import sim_furniture as F

    sim = SM.PiperSim(["left"], {"left": np.eye(4)}, scene="table")

    def drop(name, idx, dx):
        j = sim.model.joint(name)
        p = F.socket_world(idx) + [dx, 0.0, F.LEG_HALF + 0.03]
        sim.data.qpos[j.qposadr[0]:j.qposadr[0] + 7] = [*p, 1, 0, 0, 0]
        sim.data.qvel[j.dofadr[0]:j.dofadr[0] + 6] = 0
        sim.step(1.5)
        return name in sim.assembly.connected

    assert drop("leg1", 0, 0.0)                              # 맞게 내려오면 체결
    assert not drop("leg3", 2, 0.012)                        # 12 mm 어긋나면 벽에 걸려 체결되지 않음


def test_assembly_demo_seats_all_four_legs():
    """판정은 체결 표시가 아니라 실제 자세로 한다 (표시만 믿었다가 상판이 튕겨 나간 결과를 성공으로 본 적이 있음)"""
    d, op, t, res = run_assembly()
    assert op.done and t < 110.0
    assert res["ok"], res
    assert res["top_shift_mm"] < 10.0 and res["top_tilt_deg"] < 1.0
    for leg in res["legs"].values():
        assert leg["xy_mm"] < 2.0 and abs(leg["z_mm"]) < 1.0 and leg["tilt_deg"] < 1.0


# ------------------------------------------------------------ IKEA UTTER (돌려 끼우는 다리)

def test_utter_thread_needs_turning_not_pushing():
    """나사 관절: 맞물린 다리는 20 N 으로 밀어도 들어가지 않고, 돌리면 끝까지 (TURNS 바퀴) 들어가 조여진다. 저절로 풀리지 않는다"""
    import mujoco
    import sim_utter as U

    sim = SM.PiperSim(["left"], {"left": np.eye(4)}, scene="utter")
    m, d = sim.model, sim.data
    p, a = sim.utter.socket(0)
    j = m.joint("leg1")
    d.qpos[j.qposadr[0]:j.qposadr[0] + 7] = [*(p - a * U.LEG_LEN / 2), *U._quat(sim.utter.top_R())]
    mujoco.mj_forward(m, d)
    sim.step(0.3)
    assert "leg1" in sim.utter.engaged
    b = m.body("leg1").id

    for _ in range(500):                                   # 1 초 동안 축 방향 20 N
        d.xfrc_applied[b, :3] = 20 * a
        sim.step_once()
    _, tip, _ = sim.utter.leg_ends("leg1")
    assert abs(sim.utter.turns("leg1")) < 0.01 and (tip - p) @ a < 0.002

    d.xfrc_applied[b] = 0
    for _ in range(6000):                                  # 축 둘레 0.3 N·m
        d.xfrc_applied[b, 3:] = 0.3 * a
        sim.step_once()
    d.xfrc_applied[b] = 0
    sim.step(2.0)
    r = U.check(sim)["legs"]["leg1"]
    assert r["ok"] and r["turns"] == pytest.approx(U.TURNS, abs=0.01) and abs(r["depth_mm"]) < 0.5


@pytest.mark.xfail(reason="실측 치수 (28 cm 상판, 281 mm 다리) 로 바꾼 뒤 carry 단계에서 팔이 도달하지 못함. 배치와 조작 순서 재조정 필요", strict=False)
def test_utter_demo_screws_in_first_leg():
    """가짜 조작자가 teleop 경로로 다리 하나를 집어 소켓에 물리고, J6 로 여러 번 나눠 돌려 끝까지 조인다"""
    import sim_utter as U
    from demo_utter import UtterOperator

    d = T.make_dual("--base-sep", "0.5", "--rot", "full")
    op = UtterOperator(realtime=False, n_jobs=1)
    d.tracker = op
    ready = np.deg2rad(teleop.ROBOTS["piper"].ready_deg)
    for a in d.arms:
        a.arm._q_cmd = ready.copy()
        a.arm._q_target = ready.copy()
    d.sim = SM.InlineSim([(a.side, a.K, a.spec.tcp_offset) for a in d.arms], d.base_T, {a.side: ready for a in d.arms},
                         scene="utter")
    op.feedback = d.sim.snapshot
    for n in range(1, 90 * 30):
        _, st = op.read()
        d.prestep(st)
        if n == 15:
            for a in d.arms:
                a.engage(st[a.side])
        for a in d.arms:
            a.step(st[a.side])
            for _ in range(3):
                a.arm._advance()
        d.update_sim()
        if op.job >= 1:
            break
    r = U.check(d.sim.sim)["legs"]["leg1"]
    assert r["ok"], r
    assert [p for _, _, p in op.log].count("spin") >= 3          # 한 번에 160 deg 씩 여러 번 나눠 돌림


@pytest.mark.parametrize("scene", ["blocks", "table", "utter"])
def test_empty_gripper_closes_and_reopens(scene):
    """빈손으로 닫았다가 다시 열 수 있어야 한다 (손가락이 서로를 지나쳐 끼어 열리지 않던 버그)"""
    ready = np.deg2rad(teleop.ROBOTS["piper"].ready_deg)
    sim = SM.PiperSim(["left"], {"left": np.eye(4)}, {"left": ready}, scene=scene)
    for k in range(3):
        sim.command("left", ready, 0.0)
        sim.step(1.0)
        closed = sim.finger_gap("left")
        sim.command("left", ready, 1.0)
        sim.step(1.0)
        opened = sim.finger_gap("left")
        assert -0.001 < closed < 0.006, (k, closed)
        assert opened > 0.065, (k, opened)
