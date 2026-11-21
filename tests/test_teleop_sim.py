"""exp007 teleop_sim 부품 단위 시험 (빠른 것만)."""
import os
import sys
import threading
import time

import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from casil.teleop_sim.upstream import fingerprint, load  # noqa: E402

up = load()


def test_upstream_loaded_from_external_unmodified():
    fp = fingerprint()
    assert {"teleop.py", "arm_base.py", "piper_kin.py"} <= set(fp)
    assert up.teleop.__file__.startswith(up.dir)


def test_mj_kin_jacobian_matches_finite_difference():
    from casil.teleop_sim import mj_kin
    K = mj_kin.make(up)
    rng = np.random.default_rng(0)
    for _ in range(5):
        q = rng.uniform(K.JOINT_MIN, K.JOINT_MAX)
        J, T = K.jacobian(q, mj_kin.TCP_OFFSET)
        eps = 1e-6
        for i in range(6):
            dq = np.zeros(6); dq[i] = eps
            T2 = K.fk(q + dq, mj_kin.TCP_OFFSET)
            assert np.allclose((T2[:3, 3] - T[:3, 3]) / eps, J[:3, i], atol=1e-4)


def test_mj_kin_ik_roundtrip():
    from casil.teleop_sim import mj_kin
    K = mj_kin.make(up)
    q = np.deg2rad([5, 77, -28, -1, -24, 1])
    T = K.fk(q, mj_kin.TCP_OFFSET)
    q2, pe, re = K.ik(T, q + 0.05, mj_kin.TCP_OFFSET)
    assert pe < 1e-3 and re < 1e-2


def test_fast_ik_matches_reference():
    """고속 IK (fast_ik: numpy 배치 FK + 원본 규칙 DLS + 정체 시 멈춤) 가 기준 구현(원본 dls_ik + MuJoCo FK)과 같은 해·같은 판정."""
    from casil.teleop_sim import mj_kin
    Kf, Kr = mj_kin.make(up, fast=True), mj_kin.make(up, fast=False)
    rng = np.random.default_rng(1)
    tcp = mj_kin.TCP_OFFSET
    for c in range(60):
        q_true = rng.uniform(Kr.JOINT_MIN, Kr.JOINT_MAX)
        T = Kr.fk(q_true, tcp)
        if c % 3 == 0:
            T[:3, 3] += rng.normal(0, 0.15, 3)            # 도달 불가 가능 → 재시작 경로
        seed = np.clip(q_true + rng.normal(0, 0.3, 6), Kr.JOINT_MIN, Kr.JOINT_MAX)
        kw = [dict(), dict(rot_weight=0.02), dict(iterations=150, damping=0.005)][c % 3]
        a, b = Kr.ik(T, seed, tcp, **kw), Kf.ik(T, seed, tcp, **kw)
        assert np.abs(a[0] - b[0]).max() < 1e-6 and abs(a[1] - b[1]) < 1e-6
        for th in (1e-3, 0.002, 0.01):
            assert (a[1] > th) == (b[1] > th)


def test_scene_layout_user_spec():
    from casil.teleop_sim.scene import DualPiperSim
    sim = DualPiperSim()
    assert np.allclose(sim.base["L"], [0, 0.2, 0]) and np.allclose(sim.base["R"], [0, -0.2, 0])
    hR, hL = sim.hole_world(sim.hole_R), sim.hole_world(sim.hole_L)
    assert abs(hL[1] - hR[1] - 0.329) < 1e-3            # 짧은 변 구멍 간격 (데이터: 왼손 0.31 m)
    assert abs(hR[0] - sim.sc.near_hole_x) < 1e-3
    assert abs(hR[2] - sim.sc.utter.top_t) < 1e-3          # 가구도 바닥 위 (z=0 에 놓인 상판의 윗면)
    assert abs(sim.sc.utter.thread.seat_depth - (0.002 + 2.0 * 0.006)) < 1e-9


def test_leg_does_not_self_screw_when_released():
    """손을 뗀 맞물린 다리는 아래로 20 N 눌러도 스스로 돌아 들어가지 않아야 함 (정지마찰 없을 때 20 s 에 0.72 회, 2026-11-10)."""
    from casil.teleop_sim import mj_kin
    from casil.teleop_sim import replay as RP
    from casil.teleop_sim.scene import DualPiperSim
    K = mj_kin.make(up)
    sim = DualPiperSim()
    init = RP.init_episode(sim, K, up, RP.StatTwist(1, cycles=3), np.random.default_rng(1))
    sim.set_cmd("R", init["q0"]["R"] + np.deg2rad([0, -15, 0, 0, 0, 0]), grip_ratio=1.0)
    sim.step(3000)
    t0 = sim.threads[0].last.get("turns", 0.0)
    sim.leg_push = 20.0
    sim.step(10000)
    assert abs(sim.threads[0].last.get("turns", 0.0) - t0) < 0.01


def test_sim_tick_matches_upstream_loop():
    """MujocoPiperArm.tick (시뮬 시간) 과 원본 StreamingArm._loop (스레드) 의 명령 수열 비교."""
    from casil.teleop_sim import mj_kin
    from casil.teleop_sim.sim_arm import MujocoPiperArm

    class FakeSim:
        def __init__(self):
            self.sent = []

        def q(self, a):
            return np.zeros(6)

        def set_cmd(self, a, q, g=None):
            self.sent.append(np.array(q))

        def gripper_opening(self, a):
            return 0.0

    K = mj_kin.make(up)
    target = np.deg2rad([30, 40, -20, 10, 5, -15])
    s1 = FakeSim(); a1 = MujocoPiperArm(s1, "R", K)
    a1.start_sim_time(np.zeros(6)); a1.set_target(target)
    for _ in range(80):
        a1.tick()
    s2 = FakeSim(); a2 = MujocoPiperArm(s2, "R", K)
    a2.set_target(np.zeros(6))
    a2.start(np.zeros(6)); a2.set_target(target)
    time.sleep(0.9); a2.stop()
    n = min(len(s1.sent), len(s2.sent))
    assert n > 50
    # 스레드 쪽은 set_target 전 몇 주기가 0 일 수 있음 → 각 수열의 최종값과 단조 증가 폭(주기당 최대 이동)이 같아야 함
    step = np.deg2rad(60) * 0.01
    for seq in (s1.sent, s2.sent):
        d = np.max(np.abs(np.diff(np.array(seq), axis=0)), axis=1)
        assert np.all(d <= step + 1e-9)
    assert np.allclose(s1.sent[-1], target) and np.allclose(s2.sent[-1], target)


def test_close_gate_waits_for_settle():
    from casil.teleop_sim.replay import CLOSE_MAX_WAIT, CloseGate

    class A:
        q_target = np.zeros(6)
        q_cmd = np.full(6, np.deg2rad(10))

    g = CloseGate(False)
    assert g(True, A, 0.0) == (False, False)               # 아직 이동 중 → 열린 채
    assert g(True, A, CLOSE_MAX_WAIT + 0.01) == (True, True)   # 최대 대기 후 닫힘
    A.q_cmd = np.zeros(6)
    assert g(False, A, 1.0) == (False, True)               # 도착해 있으면 바로 열림


def test_abs_height_open_target_ignores_adopted_height_error():
    """연 동안 목표 높이: 기존 = 직전 기준(닫는 순간 측정 자세) 높이 그대로, abs_height = 시작 높이. 닫힌 동안은 둘 다 기준 높이 유지."""
    from casil.teleop_sim import replay as RP
    from casil.teleop_sim.scene import DualPiperSim
    ex = RP.HandExecutor(DualPiperSim(), 1, {}, abs_height=True)
    assert ex.ok
    tele = ex.tele["R"]
    tele.ref["T"] = tele.ref["T"].copy()
    tele.ref["T"][2, 3] += 0.05                              # 닫는 순간 측정 자세에 실린 높이 오차 50 mm 를 흉내
    mk = lambda: RP.HumanState(t=0.0, hand_valid=True, palm=ex.palm.copy(), R_hand=np.eye(3), grip_ratio=1.0)
    z_of = lambda st: tele.ref["T"][2, 3] + (st.palm[2] - tele.ref["palm"][2])
    legacy = RP.concentric_palm(tele, ex.sim, mk(), ex.o_tool, closed=False, hole_fixed=ex.hole)
    fixed = RP.concentric_palm(tele, ex.sim, mk(), ex.o_tool, closed=False, hole_fixed=ex.hole, z_open=ex.z0)
    held = RP.concentric_palm(tele, ex.sim, mk(), ex.o_tool, closed=True, hole_fixed=ex.hole, z_open=ex.z0)
    assert abs(z_of(legacy) - (ex.z0 + 0.05)) < 1e-9
    assert abs(z_of(fixed) - ex.z0) < 1e-9
    assert abs(z_of(held) - (ex.z0 + 0.05)) < 1e-9


def test_hand_executor_reengages_after_teleop_release():
    """원본 teleop 이 추종을 해제하면: recover=False 는 끝까지 해제 상태, recover=True 는 손을 열고 RECOVER_WAIT 뒤 다시 engage 해서 계속 따라감."""
    from casil.teleop_sim import replay as RP
    from casil.teleop_sim.scene import DualPiperSim
    sim = DualPiperSim()
    for recover in (False, True):
        ex = RP.HandExecutor(sim, 1, {}, recover=recover)
        assert ex.ok
        tele = ex.tele["R"]
        for _ in range(5):
            ex.step(0.0, True)
        tele.disengage("시험용 해제")
        n = int(round((ex.RECOVER_WAIT + 0.5) * RP.FPS))
        for _ in range(n):
            ex.step(0.0, True)
        if not recover:
            assert not tele.engaged and ex.n_release == 0
            continue
        assert tele.engaged and ex.n_release == 1 and ex.n_reengage == 1
        assert ex.release_log[0]["reason"] == "시험용 해제"
        q0 = sim.q("R")
        for k in range(45):                                   # 다시 따라가는지: 손을 연 채 수직축으로 돌리면 팔이 움직여야 함
            ex.step(np.deg2rad(-0.5 * k), False)
        assert tele.engaged and np.max(np.abs(sim.q("R") - q0)) > np.deg2rad(3)


def test_cbf_qp_matches_closed_form():
    """제약 1 개 + 상자: 해 = 반공간 사영 뒤 상자 안이면 닫힌 꼴과 같아야 함. 모순된 제약은 ok=False."""
    from casil.teleop_sim.cbf_filter import solve_qp
    x0 = np.array([1.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    a = np.array([[-1.0, -1.0, 0, 0, 0, 0]])                 # −x1 − x2 ≥ 0
    x, ok = solve_qp(x0, a, np.zeros(1), np.full(6, -2.0), np.full(6, 2.0))
    assert ok and np.allclose(x, [0.5, -0.5, 0, 0, 0, 0], atol=1e-7)
    x, ok = solve_qp(x0, a, np.zeros(1), np.array([0.8, -2, -2, -2, -2, -2.0]), np.full(6, 2.0))   # 상자가 x1 ≥ 0.8 을 강제
    assert ok and np.allclose(x, [0.8, -0.8, 0, 0, 0, 0], atol=1e-6)
    _, ok = solve_qp(x0, a, np.ones(1), np.zeros(6), np.full(6, 2.0))                               # x ≥ 0 이면 −x1 − x2 ≥ 1 불가
    assert not ok


def _cbf_twist_case(K, tcp, turn_deg=-40.0):
    """옆 잡기 자세에서 '잡은 점 g 를 지나는 수직축' 둘레로 툴을 돌린 목표 (조이기 한 스트로크와 같은 종류의 이동)."""
    from casil.teleop_sim.replay import global_ik, side_rot
    rz = up.teleop.rot_z
    p = np.array([0.34, 0.15, 0.19])
    o = np.array([0.004, 0.0, 0.012])
    az = np.arctan2(p[1], p[0])
    T0 = np.eye(4); T0[:3, :3] = rz(np.deg2rad(-turn_deg / 2)) @ side_rot(az); T0[:3, 3] = p
    q0 = global_ik(K, T0, tcp, np.random.default_rng(0))
    assert q0 is not None
    g0 = p + T0[:3, :3] @ o
    Tt = np.eye(4); Tt[:3, :3] = rz(np.deg2rad(turn_deg / 2)) @ side_rot(az); Tt[:3, 3] = g0 - Tt[:3, :3] @ o
    qt, pe, re = K.ik(Tt, q0, tcp, iterations=150, damping=0.005)
    assert pe < 1e-3 and re < 1e-2
    return q0, qt, o, g0


def _cbf_run(F, q0, qt, q_meas=None, ticks=1000, step=np.deg2rad(60) * 0.01):
    q = q0.copy()
    for _ in range(ticks):
        dq = qt - q
        m = np.max(np.abs(dq))
        if m > step:
            dq = dq * step / m
        q = q + F(q, dq, q if q_meas is None else q_meas, step)
    return q


def test_cbf_filter_keeps_command_in_tube_and_band():
    """원본 명령(관절 공간 직선)은 축 관·높이 띠를 벗어나고, 필터를 켜면 매 주기 실제 FK 기준으로 안에 머물면서 목표에 도달."""
    from casil.teleop_sim import mj_kin
    from casil.teleop_sim.cbf_filter import CbfCommandFilter
    K, tcp = mj_kin.make(up), mj_kin.TCP_OFFSET
    q0, qt, o, g0 = _cbf_twist_case(K, tcp)
    res = {}
    for active in (False, True):
        F = CbfCommandFilter(K, tcp, active=active, r_mm=3.0, z_mm=3.0, e_deg=12.0, gamma=0.2)
        F.set_task(g0[:2], o, qt, True)
        q = _cbf_run(F, q0, qt)
        X = F.trace()
        res[active] = dict(d=1000 * X[:, 2].max(), z=1000 * np.abs(X[:, 4]).max(), s=F.summary(), left=np.degrees(np.max(np.abs(q - qt))))
    assert res[False]["d"] > 6.0 or res[False]["z"] > 6.0             # 시험이 의미 있으려면 원본이 띠를 넘어야 함
    assert res[False]["s"]["modified"] == 0 and res[False]["left"] < 1e-6
    s = res[True]["s"]
    assert res[True]["d"] <= 3.0 + 0.5 + 1e-6 and res[True]["z"] <= 3.0 + 1e-6     # 관 반경은 목표의 IK 오차 + 0.5 mm 까지 넓어질 수 있음
    assert s["exit_axis"] == 0 and s["exit_z"] == 0 and s["hold"] == 0 and s["modified"] > 0
    assert res[True]["left"] < 0.05                                    # 목표 도달 (관절 0.05° 이내)


def test_cbf_tracking_error_barrier_stops_command_when_arm_is_blocked():
    """실제 팔이 막혀 안 움직이면(q_meas 고정) 명령은 e_max 에서 멈춤. 원본은 목표까지 그대로 감 (→ 15° 넘으면 teleop 이 해제)."""
    from casil.teleop_sim import mj_kin
    from casil.teleop_sim.cbf_filter import CbfCommandFilter
    K, tcp = mj_kin.make(up), mj_kin.TCP_OFFSET
    q0, qt, o, g0 = _cbf_twist_case(K, tcp)
    assert np.degrees(np.max(np.abs(qt - q0))) > 20
    out = {}
    for active in (False, True):
        F = CbfCommandFilter(K, tcp, active=active, r_mm=1e4, z_mm=1e4, e_deg=12.0, gamma=0.2)     # 기하 장벽은 사실상 끔
        F.set_task(g0[:2], o, qt, True)
        q = _cbf_run(F, q0, qt, q_meas=q0)
        out[active] = np.degrees(np.max(np.abs(q - q0)))
    assert out[False] > 20
    assert 11.5 < out[True] <= 12.0 + 1e-6


def test_cbf_lag_barrier_keeps_command_near_measured_point():
    """작업공간 추종 장벽(m_mm): 실제 팔이 안 움직이면 명령의 잡은 점은 실제 잡은 점에서 수평 m, 높이 m 안에 머묾 (관절은 그 안에서 계속 돌 수 있음)."""
    from casil.teleop_sim import mj_kin
    from casil.teleop_sim.cbf_filter import CbfCommandFilter
    K, tcp = mj_kin.make(up), mj_kin.TCP_OFFSET
    q0, qt, o, g0 = _cbf_twist_case(K, tcp)
    C = {c: i for i, c in enumerate(CbfCommandFilter.COLS)}
    out = {}
    for m_mm in (None, 5.0):
        F = CbfCommandFilter(K, tcp, active=True, r_mm=1e4, z_mm=1e4, e_deg=360.0, gamma=0.2, m_mm=m_mm)
        F.set_task(g0[:2], o, qt, True)
        _cbf_run(F, q0, qt, q_meas=q0)
        X = F.trace()
        out[m_mm] = (1000 * np.hypot(X[:, C["x_cmd"]] - X[:, C["x_meas"]], X[:, C["y_cmd"]] - X[:, C["y_meas"]]).max(),
                     1000 * np.abs(X[:, C["z_cmd"]] - X[:, C["z_meas"]]).max(), F.summary())
    assert out[None][0] > 10 or out[None][1] > 10
    assert out[5.0][0] <= 5.0 + 1e-6 and out[5.0][1] <= 5.0 + 1e-6
    assert out[5.0][2]["exit_lag"] == 0 and out[5.0][2]["hold"] == 0


def test_hand_executor_cbf_monitor_is_noninvasive():
    """관찰 모드(active=False)는 명령을 바꾸지 않음: 필터 없는 실행과 관절 궤적이 같음. 켜면 명령 경로의 축 이탈이 관 안."""
    from casil.teleop_sim import replay as RP
    from casil.teleop_sim.scene import DualPiperSim
    sim = DualPiperSim()
    Q = {}
    for name, kw in (("off", {}), ("mon", dict(cbf=dict(active=False))), ("on", dict(cbf=dict(active=True)))):
        ex = RP.HandExecutor(sim, 1, {}, abs_height=True, **kw)
        assert ex.ok
        for k in range(45):
            ex.step(np.deg2rad(-1.0 * k), True)
        for k in range(30):
            ex.step(np.deg2rad(-45.0 + 1.5 * k), False)
        Q[name] = sim.q("R").copy()
        if name == "on":
            s = ex.cbf.summary()
            assert s["exit_axis"] == 0 and s["exit_z"] == 0 and s["exit_err"] == 0
    assert np.array_equal(Q["off"], Q["mon"])


def _funnel_case(K, tcp, aim_mm=8.0):
    """옆 잡기 자세, 다리 끝이 구멍 축에서 20 mm 옆·입구 위 40 mm. 목표 = 다리 끝이 축에서 aim_mm 옆·입구 아래 6 mm 가 되는 평행이동."""
    from casil.teleop_sim.replay import global_ik, side_rot
    p = np.array([0.34, -0.02, 0.22])
    o = np.array([0.142, 0.0, 0.054])                          # 툴 좌표의 다리 끝 (꽂기 시험에서 잰 값과 같은 크기)
    T0 = np.eye(4); T0[:3, :3] = side_rot(np.arctan2(p[1], p[0])); T0[:3, 3] = p
    q0 = global_ik(K, T0, tcp, np.random.default_rng(0))
    assert q0 is not None
    tip0 = p + T0[:3, :3] @ o
    hole = tip0 + np.array([0.020, 0.0, -0.040])               # 구멍 축 xy, 입구 높이
    Tt = T0.copy(); Tt[:3, 3] = p + (hole + np.array([aim_mm / 1000, 0.0, -0.006]) - tip0)
    qt, pe, re = K.ik(Tt, q0, tcp, iterations=150, damping=0.005)
    assert pe < 1e-3 and re < 1e-2
    return q0, qt, o, hole, T0[:3, :3].T @ np.array([0.0, 0.0, 1.0])


def test_funnel_filter_keeps_command_tip_inside_and_slides_into_tube():
    """원본 명령은 조준 오차 8 mm 그대로 입구 아래로 내려가고(깔때기 밖), 필터를 켜면 명령의 다리 끝이 매 주기 깔때기 안에 머물면서
    벽을 따라 미끄러져 반경 r_b 의 관 안으로 들어가고, 입구 아래 d_max 에서 멈춘다."""
    from casil.teleop_sim import mj_kin
    from casil.teleop_sim.funnel_filter import FunnelCommandFilter
    K, tcp = mj_kin.make(up), mj_kin.TCP_OFFSET
    q0, qt, o, hole, ax = _funnel_case(K, tcp)
    C = {c: i for i, c in enumerate(FunnelCommandFilter.COLS)}
    res = {}
    for active in (False, True):
        F = FunnelCommandFilter(K, tcp, active=active, rb_mm=1.0, slope=0.5, height_mm=25.0, slope_top=3.0, depth_mm=4.0)
        F.set_task(hole[:2], hole[2], o, ax)
        q = _cbf_run(F, q0, qt, ticks=1500)
        s = F.tip(q) - hole
        res[active] = dict(d=1000 * np.hypot(s[0], s[1]), a=1000 * s[2], s=F.summary(), left=np.degrees(np.max(np.abs(q - qt))))
    assert res[False]["left"] < 1e-6 and res[False]["s"]["modified"] == 0
    assert res[False]["d"] > 7.0 and res[False]["a"] < -5.0 and res[False]["s"]["margin_cmd_mm_min"] < -5.0     # 원본은 깔때기를 크게 벗어남
    s = res[True]["s"]
    assert s["exit_funnel"] == 0 and s["exit_depth"] == 0 and s["margin_cmd_mm_min"] > -1e-6 and s["modified"] > 0
    assert res[True]["d"] <= 1.0 + 1e-6 and -4.0 - 1e-6 <= res[True]["a"] < 0.0       # 관 안, 입구 아래, 깊이 한도 안


def test_shrunk_funnel_erosion_certifies_eps_ball_and_eps0_is_identity():
    """축소 깔때기 ρ_ε(a) = ρ(a − ε) − ε (2026-11-15): (1) eps 0 이면 원래 반경과 같음, (2) ρ_ε 안의 점에서 반경 ε 공 안 어디로 옮겨도
    원래 깔때기 F 안 (무작위 2 만 점 — 명제 2 의 기하 부분), (3) ε ≥ r_b 이면 실현 불가 표시, (4) 필터를 돌리면 명령 끝점이 ρ_ε 관 (r_b − ε) 안에 섬."""
    from casil.teleop_sim import mj_kin
    from casil.teleop_sim.funnel_filter import FunnelCommandFilter
    K, tcp = mj_kin.make(up), mj_kin.TCP_OFFSET
    kw = dict(rb_mm=2.0, slope=0.5, height_mm=25.0, slope_top=3.0, depth_mm=4.0)
    F0, F = FunnelCommandFilter(K, tcp, **kw), FunnelCommandFilter(K, tcp, eps_mm=0.8, **kw)
    for a in np.linspace(-0.01, 0.05, 61):
        assert F0.radius(a) == F0.radius_nominal(a)
    rng = np.random.default_rng(0)
    eps = 0.0008
    a = rng.uniform(-0.006, 0.045, 20000)
    r_in = np.array([F.radius(x)[0] for x in a]) * np.sqrt(rng.uniform(0, 1, a.size))      # ρ_ε 안의 점 (축에서 거리)
    th = rng.uniform(-np.pi, np.pi, a.size)
    u = rng.normal(size=(a.size, 3)); u *= (eps * rng.uniform(0, 1, a.size) ** (1 / 3) / np.linalg.norm(u, axis=1))[:, None]
    p = np.column_stack([r_in * np.cos(th), r_in * np.sin(th), a]) + u                      # ε 공 안으로 옮긴 '실제' 점
    margin = np.array([F.radius_nominal(z)[0] for z in p[:, 2]]) - np.hypot(p[:, 0], p[:, 1])
    assert margin.min() >= -1e-12
    assert F.feasible and not FunnelCommandFilter(K, tcp, eps_mm=2.0, **kw).feasible
    assert abs(F.radius(-0.002)[0] - (0.002 - eps)) < 1e-12
    q0, qt, o, hole, ax = _funnel_case(K, tcp)
    F.set_task(hole[:2], hole[2], o, ax)
    q = _cbf_run(F, q0, qt, ticks=1500)
    s = F.tip(q) - hole
    S = F.summary()
    assert S["exit_funnel"] == 0 and S["margin_cmd_mm_min"] > -1e-6 and S["eps_mm"] == 0.8 and S["feasible"]
    assert np.hypot(s[0], s[1]) <= 0.0012 + 1e-6 and s[2] < 0.0


def test_funnel_filter_never_descends_when_aim_is_too_far():
    """조준 오차가 크면 (미끄러지는 조건 밖) 명령의 다리 끝은 깔때기 안에 머문 채 입구 아래로 내려가지 않음 — 판에 눌러 닿지 않게 하는 쪽.
    v2 (작업공간 사영): 벽을 따라 미끄러지는 조건이 깨지는 높이에서 선다 — 조준 16 mm 는 입구 바로 위 (≈ 2 mm), 30 mm 는 윗벽 (≈ 27 mm).
    여유 허용값 1e-7 m: 벽에서 서 있는 동안 주기마다 검증 허용오차만큼의 수치 흐름이 쌓임 (실측 −1.8e-9 m, exit 는 0)."""
    from casil.teleop_sim import mj_kin
    from casil.teleop_sim.funnel_filter import FunnelCommandFilter
    K, tcp = mj_kin.make(up), mj_kin.TCP_OFFSET
    for aim, a_lo, a_hi in ((16.0, 0.0005, 0.006), (30.0, 0.020, 0.035)):
        q0, qt, o, hole, ax = _funnel_case(K, tcp, aim_mm=aim)
        F = FunnelCommandFilter(K, tcp, active=True, rb_mm=1.0, slope=0.5, height_mm=25.0, slope_top=3.0, depth_mm=4.0)
        F.set_task(hole[:2], hole[2], o, ax)
        q = _cbf_run(F, q0, qt, ticks=1500)
        s = F.tip(q) - hole
        d, a = np.hypot(s[0], s[1]), s[2]
        S = F.summary()
        assert a_lo < a < a_hi and d <= F.radius(a)[0] + 1e-7 and S["exit_funnel"] == 0 and S["a_cmd_mm_min"] > 0.5, (aim, d, a, S["a_cmd_mm_min"])


def test_funnel_cart_slide_reaches_tube_centre_from_far_start_and_v1_stalls():
    """멀리 (옆 30 mm · 위 45 mm) 서 조준 오차 0 으로 곧게 내려오는 명령: v2 (cart_slide) 는 관 중심 (d < 0.2 mm) · 깊이 한도까지 가고,
    v1 (QP 만) 은 윗벽에서 선다 (관절 공간 국소 최소 — 2026-11-14 평가에서 '곧게 내려감' 조작자 실패 12/30 의 원인)."""
    from casil.teleop_sim import mj_kin
    from casil.teleop_sim.funnel_filter import FunnelCommandFilter
    from casil.teleop_sim.replay import global_ik, side_rot
    K, tcp = mj_kin.make(up), mj_kin.TCP_OFFSET
    p, o = np.array([0.34, -0.02, 0.22]), np.array([0.142, 0.0, 0.054])
    T0 = np.eye(4); T0[:3, :3] = side_rot(np.arctan2(p[1], p[0])); T0[:3, 3] = p
    q0 = global_ik(K, T0, tcp, np.random.default_rng(0))
    tip0 = p + T0[:3, :3] @ o
    hole = tip0 - np.array([0.030, 0.0, 0.045])
    Tt = T0.copy(); Tt[:3, 3] = p + (hole + np.array([0.0, 0.0, -0.006]) - tip0)
    qt, pe, re = K.ik(Tt, q0, tcp, iterations=150, damping=0.005)
    assert pe < 1e-3 and re < 1e-2
    out = {}
    for cs in (True, False):
        F = FunnelCommandFilter(K, tcp, active=True, rb_mm=1.0, slope=0.5, height_mm=25.0, slope_top=3.0, depth_mm=4.0, cart_slide=cs)
        F.set_task(hole[:2], hole[2], o, T0[:3, :3].T @ np.array([0.0, 0.0, 1.0]))
        s = F.tip(_cbf_run(F, q0, qt, ticks=900)) - hole
        S = F.summary()
        assert S["exit_funnel"] == 0 and S["exit_depth"] == 0 and S["hold"] == 0 and S["qp_fail"] == 0
        out[cs] = (1000 * np.hypot(s[0], s[1]), 1000 * s[2], S["slid"])
    assert out[True][0] < 0.2 and abs(out[True][1] + 4.0) < 0.01 and out[True][2] > 0, out
    assert out[False][0] > 15.0 and out[False][1] > 20.0 and out[False][2] == 0, out


def test_hand_executor_start_takes_over_without_reset():
    """HandExecutor(start=) 는 시뮬을 리셋하지 않고 지금 상태에서 이어받는다 (꽂기 → 조이기): 만들 때 qpos 가 그대로이고, engage 되고,
    한 프레임 step 이 물리를 1/30 s 만 진행한다. 기본 (start=None) 은 예전처럼 init_episode 로 리셋."""
    from casil.teleop_sim.replay import HandExecutor
    from casil.teleop_sim.scene import ARMS, DualPiperSim
    sim = DualPiperSim()
    env = dict(top_jitter=(0.004, -0.003), g_sim=None, bias_extra_deg=0.0, leg_yaw=0.2)
    ex1 = HandExecutor(sim, 810001, env)
    assert ex1.ok
    for _ in range(10):
        ex1.step(0.0, True)
    q_before, t_data = sim.data.qpos.copy(), float(sim.data.time)
    start = dict(q0={a: np.array(ex1.arms[a].q_cmd, float) for a in ARMS}, grip0={"R": 0.0, "L": 0.0}, hole=np.array(ex1.hole, float))
    sim.t0 = float(sim.data.time)
    ex2 = HandExecutor(sim, 810001, {}, start=start)
    assert ex2.ok and np.array_equal(sim.data.qpos, q_before) and float(sim.data.time) == t_data
    assert sim.threads[0].engaged and np.allclose(ex2.hole, ex1.hole)
    ex2.step(0.0, True)
    assert abs(sim.time - 1 / 30) < 2e-3
    tip, ax, _ = sim.leg_pose()
    assert np.degrees(np.arccos(np.clip(ax[2], -1, 1))) < 3.0 and sim.threads[0].engaged


def test_funnel_tip_bias_moves_barrier_point():
    from casil.teleop_sim import mj_kin
    from casil.teleop_sim.funnel_filter import FunnelCommandFilter
    K, tcp = mj_kin.make(up), mj_kin.TCP_OFFSET
    q0, qt, o, hole, ax = _funnel_case(K, tcp)
    F = FunnelCommandFilter(K, tcp)
    F.set_task(hole[:2], hole[2], o, ax)
    s0 = F.tip(q0)
    _, d0, z0 = F._geom(q0)
    assert abs(d0 - np.linalg.norm(s0[:2] - hole[:2])) < 1e-12 and abs(d0 - 0.020) < 1e-3      # 시작 IK 허용 오차 1 mm
    F.set_tip_bias([hole[0] - s0[0], hole[1] - s0[1], -0.010])  # 다리 끝이 실제로는 구멍 축 위·10 mm 아래에 있다고 보정
    _, d1, z1 = F._geom(q0)
    assert d1 < 1e-12 and abs((z0 - z1) - 0.010) < 1e-12


def test_visual_operator_careful_waits_and_hand_lead_is_bounded():
    """careful: 옆으로 20 mm 어긋난 동안은 내려가지 않음. trust: 내려감. 다리 끝이 안 움직이면 손 변위는 lead_max 에서 멈춤."""
    from casil.teleop_sim.insert_task import VisualOperator
    tip = np.array([0.020, 0.0, 0.040])
    out = {}
    for name, appr in (("careful", 4.0), ("trust", 0.0)):
        op = VisualOperator(0, np.array([0.0, 0.0, -0.006]), approach=appr)
        for _ in range(300):
            d = op.step(tip)
        out[name] = d
    assert out["careful"][2] > -1e-9 and out["careful"][0] < -0.010
    assert out["trust"][2] < -0.005
    assert all(np.linalg.norm(d) <= 0.015 + 1e-9 for d in out.values())


def test_scene_wrist_friction_option_only_changes_wrist_joints():
    from casil.teleop_sim.scene import ARM_JOINTS, SimSpec, build_model
    m0, _ = build_model(SimSpec())
    m1, _ = build_model(SimSpec(wrist_frictionloss=0.03))
    for a in ("L", "R"):
        for k, j in enumerate(ARM_JOINTS):
            d = m0.jnt_dofadr[m0.joint(f"{a}/{j}").id]
            assert m0.dof_frictionloss[d] == 0.3                          # 모델 기본값 그대로
            assert m1.dof_frictionloss[d] == (0.03 if k >= 3 else 0.3)


def test_insert_rollout_monitor_is_noninvasive_and_filter_keeps_command_inside():
    """꽂기 한 에피소드: 관찰 모드(active=False)는 필터 없는 실행과 관절 궤적이 같음. 켜면 명령의 다리 끝이 깔때기를 나가지 않음."""
    from casil.teleop_sim.insert_task import rollout_insert
    from casil.teleop_sim.scene import DualPiperSim
    sim = DualPiperSim()
    env = dict(top_jitter=(0.004, -0.003), leg_yaw=0.3, start_xy=(0.015, 0.012), h0=0.035)
    op = dict(t_total=4.0, approach=0.0)
    out = {}
    for name, fk in (("off", None), ("mon", dict(active=False)), ("on", dict(active=True))):
        r, _ = rollout_insert(sim, 3, env, aim_xy=(0.006, 0.0), op_kw=op, funnel=fk)
        assert r["ok"]
        out[name] = (r, sim.q("R").copy())
    assert np.array_equal(out["off"][1], out["mon"][1])
    assert out["mon"][0]["funnel"]["modified"] == 0
    f = out["on"][0]["funnel"]
    assert f["exit_funnel"] == 0 and f["exit_depth"] == 0 and f["margin_cmd_mm_min"] > -1e-6 and f["modified"] > 0


def test_wrist_camera_bias_delay_occlusion_and_single_axis():
    """손목 카메라 흉내: 치우침 크기, delay 프레임 뒤에 (측정, 그때의 기구학 값) 이 짝으로 나옴, 입구 가까이에서는 측정 없음, 한 대일 때 보이는 축."""
    from casil.teleop_sim.insert_task import WristCamera
    cam = WristCamera(1, (1.0, 0.0), sigma_mm=0.0, bias_mm=1.0, delay=2, occl_mm=5.0, axes="tangential")
    assert abs(np.linalg.norm(cam.bias) - 0.001) < 1e-12 and np.allclose(cam.t_hat, [0.0, 1.0])
    r = np.array([0.003, -0.002])
    assert cam.push(r, 0.020, np.full(2, 0.0)) is None and cam.push(r, 0.020, np.full(2, 1.0)) is None      # 아직 delay 만큼 안 쌓임
    z, kin = cam.push(r, 0.020, np.full(2, 2.0))
    assert np.allclose(z, r + cam.bias) and np.allclose(kin, 0.0)                                         # 2 프레임 전의 짝
    assert cam.push(r, 0.001, np.full(2, 3.0)) is not None and cam.push(r, 0.001, np.full(2, 4.0)) is not None   # 가려지기 전 프레임들이 아직 나옴
    assert cam.push(r, 0.020, np.full(2, 5.0)) is None and cam.n_occl == 1 and cam.n_meas == 3              # 가려진 프레임 차례 — 측정 없음
    a = WristCamera(5, (0.3, 0.4), sigma_mm=0.5, bias_mm=0.0)
    for _ in range(400):
        a.push(r, 0.02, np.zeros(2))
    Z = np.array([z for z, _ in a.buf])
    assert np.all(np.abs(Z.mean(0) - r) < 1.5e-4) and np.all(np.abs(Z.std(0) - 5e-4) < 1e-4)


def test_funnel_recover_pulls_estimated_tip_back_inside():
    """바깥 측정으로 다리 끝 추정이 깔때기 밖으로 나오면 (set_tip_bias): recover = 0 은 제자리 (더 나빠지지 않게만), recover > 0 은 명령을 움직여
    추정이 다시 안으로 들어오게 함. 원본 명령은 '가만히' (목표 = 현재)."""
    from casil.teleop_sim import mj_kin
    from casil.teleop_sim.funnel_filter import FunnelCommandFilter
    K, tcp = mj_kin.make(up), mj_kin.TCP_OFFSET
    q0, qt, o, hole, ax = _funnel_case(K, tcp, aim_mm=0.0)
    out = {}
    for rec in (0.0, 0.02):
        F = FunnelCommandFilter(K, tcp, active=True, rb_mm=1.0, slope=0.5, height_mm=25.0, slope_top=3.0, depth_mm=4.0, recover=rec)
        F.set_task(hole[:2], hole[2], o, ax)
        assert F._geom(q0)[0][0] > 0                               # 시작은 깔때기 안 (옆 20 mm · 위 40 mm)
        # 측정: 실제 다리 끝은 +x 로 100 mm (구멍 축 반대편 80 mm — 그 높이의 깔때기 반경 58.5 mm 밖)
        F.set_tip_bias(np.array([0.100, 0.0, 0.0]))
        h0 = F._geom(q0)[0][0]
        q = _cbf_run(F, q0, q0.copy(), ticks=600)
        out[rec] = (h0, F._geom(q)[0][0], np.degrees(np.max(np.abs(q - q0))), F.summary())
    assert out[0.0][0] < 0 and abs(out[0.0][1] - out[0.0][0]) < 1e-9 and out[0.0][2] < 1e-9 and out[0.0][3]["recovered"] == 0, out[0.0][:3]
    # 되돌림은 남은 거리에 비례해 줄어드므로 경계에 바깥에서 다가감: 600 주기 뒤 장벽 값이 처음의 1e-4 배 안 (−2.98 → −1.8e-5)
    assert out[0.02][0] < 0 and out[0.02][1] > 1e-4 * out[0.02][0] and out[0.02][2] > 0.1 and out[0.02][3]["recovered"] > 0, out[0.02][:3]
    assert out[0.02][3]["hold"] == 0 and out[0.02][3]["qp_fail"] == 0


def test_insert_camera_removes_initial_hole_error_from_funnel_centre():
    """꽂기 한 에피소드, 깔때기 중심이 3 mm 틀린 채 시작: 이상적인 카메라 (잡음·지연·가림 없음) 를 켜면 필터가 보는 다리 끝 (명령 기구학 + δ − 중심) 이
    '실제 다리 끝 − 실제 구멍 + (명령과 실제 관절각의 기구학 차이)' 와 같아진다 — 처음의 구멍 위치 오차가 지워짐 (δ 값 자체는 쥘 때의 서보 오차가
    섞여 있어 오차 벡터와 같지 않음). 명령은 깔때기를 나가지 않으며, 카메라 없이는 δ 가 0 으로 남는다."""
    from casil.teleop_sim.insert_task import InsertExecutor, rollout_insert
    from casil.teleop_sim.scene import DualPiperSim
    sim = DualPiperSim()
    env = dict(top_jitter=(0.004, -0.003), leg_yaw=0.3, start_xy=(0.015, 0.012), h0=0.035)
    eps = np.array([0.003, 0.0])
    cam = dict(sigma_mm=0.0, bias_mm=0.0, delay=0, occl_mm=-100.0, axes="both", ref="meas", tau=0.3)
    keep = []
    r, _ = rollout_insert(sim, 3, env, aim_xy=(0.0, 0.0), op_kw=dict(t_total=4.0, approach=0.0), funnel=dict(active=True, recover=0.02), axis_err=eps,
                          camera=cam, ex_out=keep)
    assert r["ok"] and r["camera"]["n_meas"] == 120 and r["camera"]["n_occl"] == 0          # 조작 구간 4 s × 30 Hz (정착 구간에는 카메라 없음)
    ex = keep[0]
    F, q_cmd, q_meas = ex.funnel, ex.arms["R"].q_cmd, sim.q("R")
    est = F.tip(q_cmd)[:2] + ex.delta[:2] - F.c_xy                                   # 필터가 보는 다리 끝 (깔때기 중심 기준)
    true_rel = (sim.leg_pose()[0] - sim.hole_world(sim.hole_R))[:2]
    want = true_rel + (F.tip(q_cmd) - F.tip(q_meas))[:2]
    e_cam, e_raw = np.linalg.norm(est - want), np.linalg.norm((F.tip(q_cmd)[:2] - F.c_xy) - want)
    # 4 s 짜리 짧은 에피소드라 끝에서도 팔이 조금 움직여 저역 통과 (0.3 s) 가 덜 따라감 (실측 0.83 mm). 보정이 없었다면 구멍 오차 3 mm + 쥘 때의 오차
    assert e_cam < 1.5e-3 and e_raw > 3e-3 and e_raw > 3 * e_cam, (e_cam, e_raw)
    assert r["funnel"]["exit_funnel"] == 0 and r["funnel"]["hold"] == 0 and r["funnel"]["qp_fail"] == 0
    r0, _ = rollout_insert(sim, 3, env, aim_xy=(0.0, 0.0), op_kw=dict(t_total=4.0, approach=0.0), funnel=dict(active=True), axis_err=eps, ex_out=keep)
    assert "camera" not in r0 and np.allclose(keep[-1].delta, 0.0)


def test_encoder_compensator_integrates_selected_joints_clamps_and_uses_delayed_reading():
    """엔코더 기준 보정: 고른 관절만 ki·dt·오차 씩 쌓임, 한도에서 멈춤, 오차 부호가 바뀌면 풀림, delay 주기 전의 읽기를 씀, 보내는 값은 관절 한도 안."""
    from casil.teleop_sim.servo_comp import EncoderCompensator
    q = np.deg2rad([10.0, 20.0, -30.0, 5.0, 15.0, 40.0])
    low = q - np.deg2rad(0.5)                                              # 모든 관절이 0.5° 덜 감
    C = EncoderCompensator(joints=(5,), ki=10.0, lim_deg=1.0, dt=0.01)
    out = C(q, low)
    assert np.array_equal(out[:5], q[:5]) and abs(np.degrees(out[5] - q[5]) - 0.05) < 1e-12        # 10 /s × 0.01 s × 0.5°
    for _ in range(100):
        out = C(q, low)
    assert abs(np.degrees(out[5] - q[5]) - 1.0) < 1e-9 and C.summary()["saturated"] > 0            # 한도 1°
    out = C(q, q + np.deg2rad(0.5))
    assert abs(np.degrees(out[5] - q[5]) - 0.95) < 1e-9
    D = EncoderCompensator(joints=(0, 5), ki=10.0, lim_deg=4.0, dt=0.01, delay=2)
    b = [np.degrees(D(q, m) - q) for m in (q, low, low, low)]              # 읽기 0 번만 오차 0 — 2 주기 늦게 반영
    assert np.allclose(b[0], 0) and np.allclose(b[1], 0) and np.allclose(b[2], 0) and np.allclose(b[3], [0.05, 0, 0, 0, 0, 0.05])
    L = EncoderCompensator(joints=(5,), ki=10.0, dt=0.01, q_min=q - 1.0, q_max=q)
    assert np.array_equal(L(q, low), q)                                    # 관절 한도를 넘겨 보내지 않음
    P = EncoderCompensator(joints=(5,), kp=4.0, ki=0.0, lim_deg=1.5, dt=0.01)
    assert abs(np.degrees(P(q, q - np.deg2rad(0.25))[5] - q[5]) - 1.0) < 1e-9          # 비례 항: 4 × 0.25°
    assert abs(np.degrees(P(q, low)[5] - q[5]) - 1.5) < 1e-9 and np.array_equal(P(q, low)[:5], q[:5])      # 한도 1.5° (4 × 0.5° = 2°)


def test_send_comp_removes_joint6_lag_and_leaves_q_cmd():
    """시뮬 서보의 joint6 (적분 없음 · 이득 10 N·m/rad · 마찰 0.3 N·m): 1 °/s 로 천천히 돌리면 서보 토크가 마찰보다 작아 느리게 따라옴 (0.7° 뒤처짐).
    보내는 값 보정 (send_comp: 비례 4 + 적분 5) 을 켜면 뒤처짐이 없어지고, 팔의 q_cmd (필터·teleop 이 보는 값) 는 보정과 무관하게 같은 수열."""
    from casil.teleop_sim import mj_kin
    from casil.teleop_sim.replay import HOME_Q
    from casil.teleop_sim.scene import ARMS, DualPiperSim
    from casil.teleop_sim.servo_comp import EncoderCompensator
    from casil.teleop_sim.sim_arm import MujocoPiperArm
    K = mj_kin.make(up)
    sim = DualPiperSim()
    q0 = np.array(HOME_Q, float)
    err, cmd = {}, {}
    for name in ("off", "on"):
        sim.reset({a: HOME_Q for a in ARMS}, {a: 1.0 for a in ARMS})
        arm = MujocoPiperArm(sim, "R", K)
        if name == "on":
            arm.send_comp = EncoderCompensator(joints=(5,), kp=4.0, ki=5.0, lim_deg=4.0, dt=arm.command_dt)
        arm.start_sim_time(q0.copy())
        E = []
        for k in range(1, 301):                                            # 3 s
            qt = q0.copy(); qt[5] += np.deg2rad(0.01 * k)
            arm.set_target(qt); arm.tick(); sim.step(10)
            E.append(np.degrees(arm.q_cmd - sim.q("R")))
        err[name], cmd[name] = np.array(E)[100:], arm.q_cmd.copy()
    assert np.array_equal(cmd["off"], cmd["on"])
    assert err["off"][:, 5].mean() > 0.5 and np.abs(err["on"][:, 5]).max() < 0.15 and abs(err["on"][:, 5].mean()) < 0.05, (err["off"][:, 5].mean(), np.abs(err["on"][:, 5]).max())
    assert np.abs(err["on"][:, :5]).max() < 0.2


def test_insert_rollout_servo_comp_reduces_joint6_error_before_contact():
    """꽂기 한 에피소드 (깔때기 켬): servo_comp 를 주면 닿기 전 joint6 의 명령–실제 차이 (중앙값) 가 줄고 요약이 붙음. 명령은 깔때기를 나가지 않음."""
    from casil.teleop_sim.insert_task import rollout_insert
    from casil.teleop_sim.scene import DualPiperSim
    sim = DualPiperSim()
    env = dict(top_jitter=(0.004, -0.003), leg_yaw=0.3, start_xy=(0.015, 0.012), h0=0.035)
    op = dict(t_total=4.0, approach=0.0)
    r0, _ = rollout_insert(sim, 3, env, aim_xy=(0.004, 0.0), op_kw=op, funnel=dict(active=True))
    r1, _ = rollout_insert(sim, 3, env, aim_xy=(0.004, 0.0), op_kw=op, funnel=dict(active=True), servo_comp=dict(joints=(5,), kp=4.0, ki=5.0, lim_deg=4.0))
    assert r0["ok"] and r1["ok"] and "servo_comp" not in r0 and r1["servo_comp"]["joints"] == [5]
    assert r1["q_err_deg_med"][5] < 0.5 * r0["q_err_deg_med"][5], (r0["q_err_deg_med"], r1["q_err_deg_med"])
    assert r1["funnel"]["exit_funnel"] == 0 and r1["funnel"]["hold"] == 0 and r1["funnel"]["qp_fail"] == 0


def test_hand_executor_servo_comp_option_attaches_to_right_arm_only():
    """HandExecutor(servo_comp=): 기본은 보정 없음 (send_comp None). 주면 오른팔에만 붙고, 서보로 간 값 (sim.q_ref) = 보정기가 마지막에 보낸 값."""
    from casil.teleop_sim.replay import HandExecutor
    from casil.teleop_sim.scene import DualPiperSim
    sim = DualPiperSim()
    ex0 = HandExecutor(sim, 1, {})
    assert ex0.ok and ex0.comp is None and ex0.arms["R"].send_comp is None and ex0.arms["L"].send_comp is None
    ex = HandExecutor(sim, 1, {}, servo_comp=dict(joints=(5,), kp=4.0, ki=5.0, lim_deg=4.0))
    assert ex.ok and ex.arms["R"].send_comp is ex.comp and ex.arms["L"].send_comp is None
    for k in range(15):
        ex.step(np.deg2rad(-1.0 * k), True)
    assert ex.comp.n > 0 and np.array_equal(sim.q_ref["R"], ex.comp.last_sent)
    d = ex.comp.last_sent - ex.arms["R"].q_cmd
    assert np.allclose(d[:5], 0.0) and abs(d[5]) <= np.deg2rad(4.0) + 1e-12


def test_virtual_hand_camera_projection_and_depth_match_ground_truth():
    """가상 손·카메라: 참값 랜드마크를 핀홀 식으로 투영한 픽셀이 화면 안이고, 그 픽셀의 렌더 깊이가 랜드마크의 카메라 거리보다 손 두께 (≤ 25 mm) 만큼만 가까움.
    손을 body Y (+30 mm) · Z (−40 mm) 로 옮기면 투영 픽셀이 fx·Δ/z 만큼 (오른쪽 · 아래) 움직임."""
    from casil.teleop_sim.virtual_hand import FX, H, W, VirtualHandCam
    from casil.teleop_sim.virtual_realsense import R_PALM_TO_CAM
    vc = VirtualHandCam()
    w0 = np.array([vc.cam_pos[0] - 0.75, 0.05, vc.cam_pos[2] - 0.12])
    vc.set_pose(w0, R_PALM_TO_CAM)
    color, depth = vc.render()
    assert color.shape == (H, W, 3) and depth.shape == (H, W) and color.dtype == np.uint8
    L = vc.landmarks_body()
    pc = vc.to_cam(L)
    uv = vc.project(pc)
    assert np.all((uv[:, 0] > 0) & (uv[:, 0] < W) & (uv[:, 1] > 0) & (uv[:, 1] < H))
    for i in (0, 5, 9, 13, 17):                                             # 손바닥 기준점: 관절 중심은 표면보다 안쪽
        z_r = float(depth[int(round(uv[i, 1])), int(round(uv[i, 0]))])
        assert 0.0 <= pc[i, 2] - z_r < 0.025, (i, pc[i, 2], z_r)
    vc.set_pose(w0 + np.array([0.0, 0.03, -0.04]), R_PALM_TO_CAM)
    uv2 = vc.project(vc.to_cam(vc.landmarks_body()))
    d = (uv2 - uv)[0]
    assert abs(d[0] - FX * 0.03 / pc[0, 2]) < 0.5 and abs(d[1] - FX * 0.04 / pc[0, 2]) < 0.5, d


def test_upstream_human_tracker_runs_unmodified_on_virtual_camera_and_tracks_displacement():
    """원본 human_tracker.HumanTracker (파일 그대로) 가 가상 카메라 프레임으로 돈다: 손바닥이 카메라를 향한 0.75 m 거리의 손에서 대부분의 프레임이 유효하고,
    옆 25 mm · 아래 40 mm 이동의 추적 변위가 참값과 3 mm 안. 원본 파일 지문은 그대로 (읽기만 함)."""
    from casil.teleop_sim.virtual_realsense import R_PALM_TO_CAM, VirtualTracker
    fp0 = fingerprint()
    vt = VirtualTracker(sides=("right",))
    from casil.teleop_sim.upstream import upstream_dir
    want = os.path.realpath(os.path.join(upstream_dir(), "human_tracker.py"))   # 폴더 이름은 PC 마다 다름 (CASIL_PIPER_TELEOP)
    assert os.path.realpath(vt.ht.__file__) == want, (vt.ht.__file__, want)
    assert "pyrealsense2" not in sys.modules, sys.modules["pyrealsense2"]   # 실제 카메라 라이브러리는 불러오지 않음
    w0 = np.array([vt.cam.cam_pos[0] - 0.75, 0.05, vt.cam.cam_pos[2] - 0.12])
    d = np.array([0.0, 0.025, -0.040])
    n = 71
    traj = [np.zeros(3)] * 30 + [d * (i + 1) / n for i in range(n)] + [d] * 30
    P, V = [], []
    for p in traj:
        states, truth, _ = vt.track(w0 + p, R_PALM_TO_CAM)
        st = states["right"]
        V.append(bool(st.hand_valid)); P.append(st.palm if st.hand_valid else np.full(3, np.nan))
    vt.close()
    P, V = np.array(P), np.array(V)
    assert V.mean() > 0.9, V.mean()
    got = np.nanmean(P[-15:], 0) - np.nanmean(P[10:30], 0)
    assert np.linalg.norm(got - d) < 0.003, (got, d)
    assert fingerprint() == fp0


def test_solve_qp_exact_closed_form_kkt_and_infeasible():
    """Goldfarb–Idnani (solve_qp_exact, 2026-11-15): 닫힌 꼴 시험과 같은 답, 실현 가능하게 만든 무작위 문제 (거의 평행한 행 포함) 에서 ok 이고 KKT 성립
    (실현 가능 + x − x0 = 능동 제약 법선의 음 아닌 결합), 모순이면 ok=False."""
    from scipy.optimize import nnls
    from casil.teleop_sim.cbf_filter import solve_qp_exact
    x0 = np.array([1.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    a = np.array([[-1.0, -1.0, 0, 0, 0, 0]])
    x, ok = solve_qp_exact(x0, a, np.zeros(1), np.full(6, -2.0), np.full(6, 2.0))
    assert ok and np.allclose(x, [0.5, -0.5, 0, 0, 0, 0], atol=1e-12)
    x, ok = solve_qp_exact(x0, a, np.zeros(1), np.array([0.8, -2, -2, -2, -2, -2.0]), np.full(6, 2.0))
    assert ok and np.allclose(x, [0.8, -0.8, 0, 0, 0, 0], atol=1e-12)
    _, ok = solve_qp_exact(x0, a, np.ones(1), np.zeros(6), np.full(6, 2.0))
    assert not ok
    rng = np.random.default_rng(3)
    for i in range(400):
        m = int(rng.integers(1, 4))
        A = rng.standard_normal((m, 6))
        if m > 1 and i % 3 == 0:
            A[1] = A[0] + 1e-4 * rng.standard_normal(6)
        lo, hi = -rng.uniform(0.0, 1.0, 6), rng.uniform(0.0, 1.0, 6)
        if i % 5 == 0:
            lo[0] = hi[0] = 0.0
        xf = rng.uniform(lo, hi)
        b = A @ xf - rng.uniform(0.0, 0.05, m)                     # xf 가 실현 가능한 점
        xq = 2.0 * rng.standard_normal(6)
        x, ok = solve_qp_exact(xq, A, b, lo, hi)
        assert ok, i
        G = np.vstack([A, np.eye(6), -np.eye(6)]); c = np.r_[b, lo, -hi]
        s = (G @ x - c) / np.linalg.norm(G, axis=1)
        assert s.min() >= -1e-9, (i, s.min())
        act = s < 1e-8
        lam, res = nnls(G[act].T, x - xq) if act.any() else (None, np.linalg.norm(x - xq))
        assert res < 1e-7, (i, res)


class _EchoSim:
    """시험용 대역 장면: 관절각 = 마지막으로 보낸 값 (결정적). time 은 0."""
    time = 0.0

    def __init__(self, q0):
        self.sent, self.last = [], np.array(q0, float)

    def q(self, a):
        return self.last.copy()

    def set_cmd(self, a, q, g=None):
        self.last = np.array(q, float); self.sent.append(self.last.copy())

    def gripper_opening(self, a):
        return 0.0


def test_hooked_loop_tick_matches_sim_tick_with_and_without_hooks():
    """rt_hooks 의 한 주기 (_tick_hooked — 실시간 스레드가 매 주기 부르는 것) 가 시뮬 시간 MujocoPiperArm.tick 과 같은 값을 보냄:
    자리 없음 (원본 _loop 계산) 과 깔때기 필터 + 손목 보정을 단 경우 둘 다 비트 단위로 같음. 보정이 예외를 내면 q_cmd 를 그대로 보냄."""
    from casil.teleop_sim import mj_kin
    from casil.teleop_sim.funnel_filter import FunnelCommandFilter
    from casil.teleop_sim.rt_hooks import HookedMujocoPiperArm
    from casil.teleop_sim.servo_comp import EncoderCompensator
    from casil.teleop_sim.sim_arm import MujocoPiperArm
    K, tcp = mj_kin.make(up), mj_kin.TCP_OFFSET
    q0, qt, o, hole, ax = _funnel_case(K, tcp)
    for hooks in (False, True):
        out = []
        for cls in (MujocoPiperArm, HookedMujocoPiperArm):
            s = _EchoSim(q0)
            arm = cls(s, "R", K)
            arm.start_sim_time(q0); arm.set_target(qt)
            if hooks:
                F = FunnelCommandFilter(K, tcp, qp="exact"); F.set_task(hole[:2], hole[2], o, ax)
                arm.cmd_filter = F
                arm.send_comp = EncoderCompensator(joints=(3, 4, 5), kp=4.0, ki=0.0, lim_deg=4.0, q_min=K.JOINT_MIN, q_max=K.JOINT_MAX)
            for _ in range(300):
                arm.tick() if cls is MujocoPiperArm else arm._tick_hooked()
            out.append((np.array(s.sent), arm.q_cmd))
        assert len(out[0][0]) == 300 and np.array_equal(out[0][0], out[1][0]) and np.array_equal(out[0][1], out[1][1])
        if hooks:
            assert F.summary()["modified"] > 0
    s = _EchoSim(q0)
    arm = HookedMujocoPiperArm(s, "R", K)
    arm.start_sim_time(q0); arm.set_target(qt)

    def bad(q, qm):
        raise RuntimeError("comp boom")
    arm.send_comp = bad
    for _ in range(5):
        arm._tick_hooked()
    assert np.array_equal(s.sent[-1], arm.q_cmd) and arm.n_comp_err == 5 and "comp boom" in arm.last_err


def test_hooked_piper_arm_dry_run_thread_rate_limit_and_filter_error_holds():
    """원본 PiperArm 을 상속한 HookedPiperArm 을 dry-run (CAN 없음, 보내지 않음) 으로 스레드 실행: 약 100 Hz 로 돌고, 주기당 이동 ≤ 원본 속도 한도,
    목표 도달. 필터가 예외를 내면 매 주기 정지 (q_cmd 그대로) 하고 횟수·사유를 남김."""
    from casil.teleop_sim.rt_hooks import HookedPiperArm
    q0 = np.deg2rad(up.teleop.ROBOTS["piper"].ready_deg).astype(float)
    target = q0 + np.deg2rad([10.0, 0, 0, 0, 0, 0])
    arm = HookedPiperArm(can_name="can_test", dry_run=True)
    arm.start(initial_q=q0); arm.set_target(target)
    time.sleep(0.6); arm.stop()
    L, S = arm.log_arrays(), arm.timing_summary()
    assert 40 <= len(L["t"]) <= 70 and S["n_filter_err"] == 0, len(L["t"])
    assert np.all(np.abs(np.diff(L["q_cmd"], axis=0)).max(1) <= np.deg2rad(60.0) * 0.01 + 1e-12)
    assert np.allclose(arm.q_cmd, target)

    def bad(*a):
        raise RuntimeError("filter boom")
    arm2 = HookedPiperArm(dry_run=True, cmd_filter=bad)
    arm2.start(initial_q=q0); arm2.set_target(target)
    time.sleep(0.2); arm2.stop()
    assert np.array_equal(arm2.q_cmd, q0) and arm2.n_filter_err > 5 and "filter boom" in arm2.last_err


def test_bloom_baseline_linear_cbf_qp_constraints_and_plane_cutout():
    """Bloom 형 기준선: (1) 장벽에서 먼 자유 공간에서는 명령을 안 바꿈, (2) 고친 명령이 선형 CBF 조건 ∇h·dq ≥ −γ_c·dt·h 와 속도 상자를 지킴
    (실제 FK 확인은 없으므로 비선형 장벽값은 확인하지 않음), (3) 'plane' 은 구멍 반경 안에서 제약이 없고 밖에서는 높이 한 줄."""
    from casil.teleop_sim import mj_kin
    from casil.teleop_sim.bloom_baseline import BloomBaselineFilter
    K, tcp = mj_kin.make(up), mj_kin.TCP_OFFSET
    q0, qt, o, hole, ax = _funnel_case(K, tcp)
    geo = dict(rb_mm=2.0, slope=0.5, height_mm=25.0, slope_top=3.0, depth_mm=4.0, tilt_deg=6.0)
    step = np.deg2rad(60) * 0.01
    F = BloomBaselineFilter(K, tcp, gamma_c=20.0, mode="funnel", **geo)
    F.set_task(hole[:2], hole[2] - 0.5, o, ax)                       # 구멍을 0.5 m 아래로 → 위쪽 사발이 넓어 장벽이 멀다
    dq_nom = np.clip(qt - q0, -step, step)
    assert np.array_equal(F(q0, dq_nom, q0, step), dq_nom)
    F = BloomBaselineFilter(K, tcp, gamma_c=20.0, mode="funnel", **geo)
    F.set_task(hole[:2], hole[2], o, ax)
    q, n_mod = q0.copy(), 0
    for _ in range(600):
        dq_nom = qt - q
        m = np.max(np.abs(dq_nom))
        if m > step:
            dq_nom = dq_nom * step / m
        h, A = F._rows(q)
        dq = F(q, dq_nom, q, step)
        n_mod += int(np.max(np.abs(dq - dq_nom)) > 1e-9)
        assert np.all(A @ dq >= -20.0 * 0.01 * h - 1e-9) and np.all(np.abs(dq) <= step + 1e-12)
        q = q + dq
    assert n_mod > 0
    P = BloomBaselineFilter(K, tcp, gamma_c=20.0, mode="plane", **geo)
    s0 = F.tip(q0)
    P.set_task(s0[:2], hole[2], o, ax)                              # 다리 끝이 구멍 축 위 → 벽 없음
    assert len(P._rows(q0)[0]) == 0
    P.set_task(s0[:2] + np.array([0.01, 0.0]), hole[2], o, ax)        # 축에서 10 mm 옆 → 높이 한 줄
    h, A = P._rows(q0)
    assert len(h) == 1 and abs(h[0] - (s0[2] - hole[2])) < 1e-12


def test_bloom_baseline_meas_state_uses_measured_joints():
    """Bloom 형 기준선 state='meas' (2026-11-17): (1) q_meas = q 이면 'cmd' 와 같은 걸음, (2) q_meas ≠ q 이면 고친 걸음이
    실측 상태의 선형 CBF 조건 ∇h(q_meas)·dq ≥ −γ_c·dt·h(q_meas) 를 지키고 'cmd' 와 다른 걸음을 냄, (3) 요약에 state 가 남음."""
    from casil.teleop_sim import mj_kin
    from casil.teleop_sim.bloom_baseline import BloomBaselineFilter
    K, tcp = mj_kin.make(up), mj_kin.TCP_OFFSET
    q0, qt, o, hole, ax = _funnel_case(K, tcp)
    geo = dict(rb_mm=2.0, slope=0.5, height_mm=25.0, slope_top=3.0, depth_mm=4.0, tilt_deg=6.0)
    step = np.deg2rad(60) * 0.01
    C = BloomBaselineFilter(K, tcp, gamma_c=20.0, mode="funnel", state="cmd", **geo)
    M = BloomBaselineFilter(K, tcp, gamma_c=20.0, mode="funnel", state="meas", **geo)
    for F in (C, M):
        F.set_task(hole[:2], hole[2], o, ax)
    q, n_diff, n_act = q0.copy(), 0, 0
    lag = np.zeros(6)
    for _ in range(600):
        dq_nom = qt - q
        m = np.max(np.abs(dq_nom))
        if m > step:
            dq_nom = dq_nom * step / m
        assert np.allclose(C(q, dq_nom, q, step), M(q, dq_nom, q, step), atol=1e-12)
        qm = q - lag                                                  # 서보가 늦게 따라오는 실측 상태
        h, A = M._rows(qm)
        dq = M(q, dq_nom, qm, step)
        assert np.all(A @ dq >= -20.0 * 0.01 * h - 1e-9) and np.all(np.abs(dq) <= step + 1e-12)
        n_act += int(np.max(np.abs(dq - dq_nom)) > 1e-9)
        n_diff += int(np.max(np.abs(dq - C(q, dq_nom, qm, step))) > 1e-9)
        lag = 0.8 * lag + dq                                         # 대략 지연 몇 주기
        q = q + dq
    assert n_act > 0 and n_diff > 0
    assert M.summary()["state"] == "meas" and C.summary()["state"] == "cmd"


def test_funnel_filter_task_objective_and_no_verify_options():
    """원인 가리기 2 차 선택 (2026-11-16): objective='task' · verify=False 일 때 (1) 고친 명령이 선형 조건 ∇h·dq ≥ rhs 와 상자를 지키고,
    (2) 같은 입력에서 관절 가중 목적의 해보다 ‖J(dq − dq_nom)‖² + λ‖·‖² 가 크지 않음 (같은 제약 집합의 최적), (3) 기본값은 objective='joint', verify=True."""
    from casil.teleop_sim import mj_kin
    from casil.teleop_sim.funnel_filter import FunnelCommandFilter
    K, tcp = mj_kin.make(up), mj_kin.TCP_OFFSET
    q0, qt, o, hole, ax = _funnel_case(K, tcp)
    geo = dict(rb_mm=2.0, slope=0.5, height_mm=25.0, slope_top=3.0, depth_mm=4.0, tilt_deg=6.0, cart_slide=False, step_frac=None, qp="exact")
    step = np.deg2rad(60) * 0.01
    D = FunnelCommandFilter(K, tcp, **geo)
    assert D.objective == "joint" and D.verify is True and D.summary()["objective"] == "joint"
    T = FunnelCommandFilter(K, tcp, objective="task", verify=False, **geo)
    W = FunnelCommandFilter(K, tcp, verify=False, **geo)
    for F in (T, W):
        F.set_task(hole[:2], hole[2], o, ax)
    q, n_mod, n_better = q0.copy(), 0, 0
    for _ in range(600):
        dq_nom = qt - q
        m = np.max(np.abs(dq_nom))
        if m > step:
            dq_nom = dq_nom * step / m
        h, _, _, A = T._geom(q, grad=True)
        rhs = np.where(h >= 0, -T.gamma * h, 0.0)
        dq, dw = T(q, dq_nom, q, step), W(q, dq_nom, q, step)
        assert np.all(A @ dq >= rhs - 1e-7) and np.all(np.abs(dq) <= step + 1e-12)
        if np.max(np.abs(dq - dq_nom)) > 1e-9:
            n_mod += 1
            J, _ = K.jacobian(q, tcp)
            cost = lambda x: float(np.sum((J @ (x - dq_nom)) ** 2) + 1e-6 * np.sum((x - dq_nom) ** 2))
            assert cost(dq) <= cost(dw) + 1e-12
            n_better += int(cost(dq) < cost(dw) - 1e-12)
        q = q + dq
    assert n_mod > 0 and n_better > 0
    assert T.n["corrected"] == 0 and T.n["shrunk"] == 0 and T.summary()["verify"] is False


def test_funnel_filter_weak_slide_options_reduce_to_existing_modes():
    """약한 사영 선택 (2026-11-16): slide_frac 1 · slide_above None = 기본 (사영) 과 같고, slide_frac 0 · slide_above 아주 높음 = cart_slide False 와 같음.
    slide_frac 0.5 는 둘 다와 다르되 장벽 확인 (명령 이탈 0) 은 그대로."""
    from casil.teleop_sim import mj_kin
    from casil.teleop_sim.funnel_filter import FunnelCommandFilter
    K, tcp = mj_kin.make(up), mj_kin.TCP_OFFSET
    q0, qt, o, hole, ax = _funnel_case(K, tcp)
    geo = dict(rb_mm=2.0, slope=0.5, height_mm=25.0, slope_top=3.0, depth_mm=4.0, tilt_deg=6.0, qp="exact", objective="task")
    step = np.deg2rad(60) * 0.01
    Fs = dict(ref=FunnelCommandFilter(K, tcp, **geo), one=FunnelCommandFilter(K, tcp, slide_frac=1.0, **geo),
              off=FunnelCommandFilter(K, tcp, cart_slide=False, **geo), zero=FunnelCommandFilter(K, tcp, slide_frac=0.0, **geo),
              high=FunnelCommandFilter(K, tcp, slide_above_mm=1e4, **geo), half=FunnelCommandFilter(K, tcp, slide_frac=0.5, **geo))
    for F in Fs.values():
        F.set_task(hole[:2], hole[2], o, ax)
    q, n_diff = q0.copy(), 0
    for _ in range(400):
        dq_nom = qt - q
        m = np.max(np.abs(dq_nom))
        if m > step:
            dq_nom = dq_nom * step / m
        D = {k: F(q, dq_nom, q, step) for k, F in Fs.items()}
        assert np.array_equal(D["ref"], D["one"]) and np.array_equal(D["off"], D["zero"]) and np.array_equal(D["off"], D["high"])
        n_diff += int(np.max(np.abs(D["half"] - D["ref"])) > 1e-9 and np.max(np.abs(D["half"] - D["off"])) > 1e-9)
        q = q + D["half"]
    s = Fs["half"].summary()
    assert n_diff > 0 and s["exit_funnel"] == 0 and s["exit_depth"] == 0 and s["slide_frac"] == 0.5


def test_dual_piper_teleop_builds_two_pipers_and_restores_side_robot():
    """원본 DualTeleop 를 Piper 두 대로 (CAN 이름 따로) 만들고, 원본 모듈의 SIDE_ROBOT 은 그대로 남음. dry-run connect 로 두 팔 스레드가 돎. 원본 파일 지문 그대로."""
    import types
    from casil.teleop_sim.rt_hooks import HookedPiperArm, dual_piper_teleop
    fp0 = fingerprint()
    T = up.teleop
    args = types.SimpleNamespace(pos_scale=1.0, rot="twist", no_adaptive=False, grip="binary", mirror=False, map="camera", abs_origin_z=0.3,
                                 dry_run=True, arms="both")

    class Tr:
        def arm_length(self, side):
            return None, ""
    arms = {"left": HookedPiperArm(can_name="can_left", dry_run=True), "right": HookedPiperArm(can_name="can_right", dry_run=True)}
    D = dual_piper_teleop(args, arms, Tr())
    assert T.SIDE_ROBOT == {"left": "piper", "right": "milly"}
    assert [a.side for a in D.arms] == ["left", "right"] and [a.spec.name for a in D.arms] == ["PiPER", "PiPER"]
    assert [a.arm.can_name for a in D.arms] == ["can_left", "can_right"] and all(a.spec.K is up.piper_kin for a in D.arms)
    D.connect()
    time.sleep(0.2)
    for a in D.arms:
        a.arm.stop()
    assert all(len(a.arm.rows) >= 10 for a in D.arms)
    assert fingerprint() == fp0



def test_replay_operator_ends_at_aim_and_keeps_human_scale():
    """사람 궤적 재생 (human_operator.ReplayOperator): 끝점 = 조준점, 마지막 D 구간만 쓰고 크기는 거의 그대로 (2026-11-16)."""
    from casil.teleop_sim.human_operator import ReplayOperator
    rng = np.random.default_rng(0)
    t = np.linspace(0, 1, 60)[:, None]
    traj = (1 - t) * np.array([0.10, 0.02, 0.05]) + 0.001 * rng.normal(size=(60, 3))     # 끝점 근처로 오는 손 (10 cm 넘게 뻗음)
    traj = np.vstack([traj - traj[-1], np.zeros((12, 3)), np.full((20, 3), 0.05)])       # 멈춘 뒤 HOLD, 그 뒤 다시 움직인 꼬리 (잘려야 함)
    start, aim = np.array([0.02, -0.01, 0.04]), np.array([0.003, 0.0, -0.006])
    op = ReplayOperator(traj, aim, i_stop=59)
    d = [op.step(start) for _ in range(op.n)]
    assert np.linalg.norm(start + d[-1] - aim) < 1e-9
    assert len(op.path) == op.info["frames"] < 72 and not op.info["scaled"]
    assert 0.85 < op.info["scale"] <= 1.0                                                   # 크기를 바꾸지 않음 (한 프레임 걸음 이내)
    step_h = np.linalg.norm(np.diff(traj[:60], axis=0), axis=1).mean()
    step_p = np.linalg.norm(np.diff(op.path, axis=0), axis=1)[:-12].mean()
    assert abs(step_p / step_h - 1) < 0.2                                                   # 사람 속도 유지
    short = ReplayOperator(traj[50:] - traj[71], aim, i_stop=9)                            # D 보다 짧은 궤적 → 늘림 표시
    short._plan(start)
    assert short.info["scaled"] and np.linalg.norm(start + short.path[-1] - aim) < 1e-9


def test_speed_governor_caps_tip_speed_near_hole_only():
    """구멍 근처 속도 제한 (speed_governor.SpeedGovernor, 2026-11-17): 입구 가까이에서 다리 끝 명령 속도 ≤ 상한, 멀면 그대로, 방향은 유지."""
    from casil.teleop_sim import mj_kin
    from casil.teleop_sim.cbf_filter import _skew
    from casil.teleop_sim.funnel_filter import FunnelCommandFilter
    from casil.teleop_sim.speed_governor import SpeedGovernor
    K = mj_kin.make(load())
    q = np.deg2rad([0.0, 60.0, -55.0, 0.0, 45.0, 0.0])
    o = np.array([0.0, 0.0, 0.155])
    inner = FunnelCommandFilter(K, mj_kin.TCP_OFFSET, active=False)
    T = K.fk(q, mj_kin.TCP_OFFSET)
    tip = T[:3, 3] + T[:3, :3] @ o
    dq = np.deg2rad([0.3, 0.3, -0.3, 0.2, 0.2, 0.2])            # 한 주기 걸음 (다리 끝 수 mm)
    J, T = K.jacobian(q, mj_kin.TCP_OFFSET)
    Js = J[:3] - _skew(T[:3, :3] @ o) @ J[3:]
    for dist, capped in ((0.010, True), (0.200, False)):
        inner.set_task(tip[:2] + [dist, 0.0], tip[2] - 0.001, o)
        g = SpeedGovernor(inner, v_near_mm_s=30.0, dt=0.01)
        out = g(q, dq, q, step=1.0)
        v = np.linalg.norm(Js @ out) / 0.01
        if capped:
            assert v <= 0.030 + 1e-9 and g.n_gov == 1
            assert abs(np.dot(out, dq) / (np.linalg.norm(out) * np.linalg.norm(dq)) - 1) < 1e-12
        else:
            assert np.allclose(out, dq) and g.n_gov == 0
    assert "governor" in g.summary() and g.o is inner.o           # 안쪽 필터 속성은 그대로 보임

if __name__ == "__main__":
    # 모든 test_* 가 정의된 뒤에 실행되도록 파일 맨 끝에 둠 (예전에는 중간에 있어 그 아래 테스트가 빠졌음)
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from run_tests import run_namespace
    sys.exit(1 if run_namespace(globals()) else 0)
