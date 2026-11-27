"""카메라·로봇 없이 도는 검사: 양팔 PiPER 구성, CAN 선택, 100 Hz 명령의 목표 보간"""

import argparse
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import piper_kin as K                                   # noqa: E402
import teleop                                           # noqa: E402
from human_tracker import HumanState                    # noqa: E402
from piper_arm import PiperArm, resolve_piper_cans      # noqa: E402


# ------------------------------------------------------------ 목표 보간

def run_ramp(interp, vel_deg_s, vision_hz=20.0, dur=3.0):
    """관절 1 이 등속으로 움직이는 목표를 vision_hz 로 갱신 → 100 Hz 명령 속도 (deg/s), 마지막 지연 (deg)"""

    arm = PiperArm(dry_run=True, interp=interp)
    dt = arm.command_dt
    per = int(round(1.0 / vision_hz / dt))
    cmd = []
    for k in range(int(dur / dt)):
        if k % per == 0:
            arm.set_target(np.deg2rad([vel_deg_s * k * dt, 0, 0, 0, 0, 0]), now=k * dt)
        cmd.append(np.rad2deg(arm._advance()[0][0]))
    v = np.diff(cmd)[per * 4:] / dt
    return v, vel_deg_s * (len(cmd) - 1) * dt - cmd[-1]


@pytest.mark.parametrize("vel", [2.0, 5.0, 10.0, 30.0])
def test_interp_removes_staircase(vel):
    v, lag = run_ramp(True, vel)
    assert np.mean(np.abs(v) < 1e-9) == 0.0             # 멈추는 tick 없음
    assert v.max() < 1.3 * vel and v.min() > 0.7 * vel  # 명령 속도가 목표 속도 근처
    assert lag < vel * 0.11                              # 지연은 갱신 간격 두 개 (100 ms) 정도까지


def test_no_interp_is_baseline_staircase():
    v, _ = run_ramp(False, 5.0)
    assert np.mean(np.abs(v) < 1e-9) > 0.7              # baseline: tick 의 80 % 가 정지
    assert v.max() == pytest.approx(25.0, rel=0.01)     # 순간 속도는 목표의 5 배


def test_interp_respects_velocity_limit():
    v, _ = run_ramp(True, 200.0)
    assert v.max() <= 60.0 + 1e-6


def test_slow_pose_move_not_interpolated():
    arm = PiperArm(dry_run=True)
    arm.set_target(np.deg2rad([30, 0, 0, 0, 0, 0]), max_vel_deg=20.0)
    q1 = np.rad2deg(arm._advance()[0][0])
    assert q1 == pytest.approx(0.2)                     # 20 deg/s × 10 ms


# ------------------------------------------------------------ CAN 선택

TWO = [("can0", "1-2:1.0"), ("can1", "1-5:1.0")]


def test_can_auto_two_adapters_by_port_order():
    assert resolve_piper_cans(["left", "right"], {"left": "auto", "right": "auto"}, {}, "x", TWO) == \
        {"left": "can0", "right": "can1"}


def test_can_pinned_by_usb_port():
    ports = {"left": "1-5:1.0", "right": "1-2:1.0"}
    assert resolve_piper_cans(["left", "right"], {"left": "auto", "right": "auto"}, ports, "x", TWO) == \
        {"left": "can1", "right": "can0"}


def test_can_explicit_and_remaining():
    assert resolve_piper_cans(["left", "right"], {"left": "can1", "right": "auto"}, {}, "x", TWO) == \
        {"left": "can1", "right": "can0"}


def test_can_two_arms_one_adapter_fails():
    with pytest.raises(RuntimeError):
        resolve_piper_cans(["left", "right"], {"left": "auto", "right": "auto"}, {}, "x", TWO[:1])


def test_can_single_arm_two_adapters_must_be_explicit():
    with pytest.raises(RuntimeError):
        resolve_piper_cans(["right"], {"right": "auto"}, {}, "x", TWO)


def test_can_same_interface_rejected():
    with pytest.raises(RuntimeError):
        resolve_piper_cans(["left", "right"], {"left": "can0", "right": "can0"}, {}, "x", TWO)


# ------------------------------------------------------------ 양팔 dry-run

class FakeTracker:
    palm_method = "region"

    def arm_length(self, side):
        return None, ""


def make_dual(*extra):
    argv = sys.argv
    sys.argv = ["teleop.py", "--dry-run", "--rot", "off", *extra]
    try:
        ap_main = teleop.main
        # main() 의 인자 정의를 그대로 쓰기 위해 DualTeleop 생성 직전까지만 실행
        captured = {}

        class Stop(Exception):
            pass

        def fake_dual(args, tracker=None):
            captured["args"] = args
            raise Stop

        orig = teleop.DualTeleop
        teleop.DualTeleop = fake_dual
        try:
            ap_main()
        except Stop:
            pass
        finally:
            teleop.DualTeleop = orig
    finally:
        sys.argv = argv
    return teleop.DualTeleop(captured["args"], tracker=FakeTracker())


def hand(t, palm):
    return HumanState(t=t, hand_valid=True, palm=np.array(palm, dtype=float), R_hand=np.eye(3), grip_ratio=1.0)


def test_dual_piper_dry_run_follows_each_hand_independently():
    d = make_dual()
    assert [type(a.arm).__name__ for a in d.arms] == ["PiperArm", "PiperArm"]
    assert [a.arm.name for a in d.arms] == ["PiPER-L", "PiPER-R"]
    assert all(a.spec.name == "PiPER" for a in d.arms)

    ready = np.deg2rad(teleop.ROBOTS["piper"].ready_deg)
    for a in d.arms:
        a.arm._q_cmd = ready.copy()
        a.arm._q_target = ready.copy()

    p0 = {"left": [0.5, 0.2, 0.0], "right": [0.5, -0.2, 0.0]}
    for a in d.arms:
        a.engage(hand(0.0, p0[a.side]))
        assert a.engaged, a.warn

    tcp0 = K.fk(ready, 0.13)[:3, 3]
    # 왼손만 +x 로 5 cm, 1 초 동안 (20 Hz). 오른손은 정지
    for k in range(1, 41):
        t = k * 0.05
        dx = min(t, 1.0) * 0.05
        for a in d.arms:
            p = np.array(p0[a.side]) + ([dx, 0, 0] if a.side == "left" else [0, 0, 0])
            a.step(hand(t, p))
            for i in range(5):
                a.arm._advance()

    tcp = {a.side: K.fk(a.arm.q_cmd, 0.13)[:3, 3] for a in d.arms}
    assert np.linalg.norm(tcp["left"] - (tcp0 + [0.05, 0, 0])) < 0.002      # 왼팔: 5 cm 이동 (오차 2 mm 이내)
    assert np.linalg.norm(tcp["right"] - tcp0) < 1e-6                       # 오른팔: 그대로


# ------------------------------------------------------------ 정밀 모드 (이산 스케일 + 기준 재설정)

def start_left(d, p0=(0.5, 0.2, 0.0)):
    ready = np.deg2rad(teleop.ROBOTS["piper"].ready_deg)
    a = d.arms[0]
    a.arm._q_cmd = ready.copy()
    a.arm._q_target = ready.copy()
    a.engage(hand(0.0, p0))
    assert a.engaged, a.warn
    return a, np.array(p0, dtype=float), K.fk(ready, 0.13)[:3, 3]


def drive(a, t0, p_from, p_to, speed, settle=1.0):
    """손을 p_from → p_to 로 speed (m/s) 로 옮기고 settle 초 정지. 끝 시각을 돌려줌"""
    p_from, p_to = np.array(p_from, dtype=float), np.array(p_to, dtype=float)
    dur = np.linalg.norm(p_to - p_from) / speed
    n = int(round((dur + settle) / 0.05))
    for k in range(1, n + 1):
        s = min(k * 0.05 / dur, 1.0) if dur > 0 else 1.0
        a.step(hand(t0 + k * 0.05, p_from + s * (p_to - p_from)))
        for _ in range(5):
            a.arm._advance()
    return t0 + n * 0.05


def tcp_of(a):
    return K.fk(a.arm.q_cmd, 0.13)[:3, 3]


def round_trip_error(*extra):
    d = make_dual(*extra)
    a, p0, tcp0 = start_left(d)
    out = p0 + [0.0, 0.0, 0.10]
    t = drive(a, 0.0, p0, out, 0.25, settle=0.5)          # 빠르게 10 cm 올리고
    drive(a, t, out, p0, 0.03, settle=1.0)                # 느리게 되돌림
    return np.linalg.norm(tcp_of(a) - tcp0)


def test_default_scaling_is_path_independent():
    assert round_trip_error() < 0.001


def test_adaptive_gain_is_path_dependent():
    """이전 기본값이 왜 바뀌었는지 남겨 두는 대조 시험"""
    assert round_trip_error("--adaptive") > 0.02


def test_precision_mode_scales_and_does_not_jump():
    d = make_dual()
    a, p0, tcp0 = start_left(d)
    states = lambda t, p: {"left": hand(t, p), "right": hand(t, [0.5, -0.2, 0.0])}

    p1 = p0 + [0.0, 0.0, 0.05]
    t = drive(a, 0.0, p0, p1, 0.10)
    tcp1 = tcp_of(a)
    assert np.linalg.norm(tcp1 - (tcp0 + [0, 0, 0.05])) < 0.002

    d.set_precision(True, states(t, p1))                   # 전환: 로봇은 그 자리
    t = drive(a, t, p1, p1, 0.10, settle=0.5)
    assert np.linalg.norm(tcp_of(a) - tcp1) < 1e-4

    p2 = p1 + [0.0, 0.0, 0.05]                             # 손 5 cm → 로봇 1 cm (x0.2)
    t = drive(a, t, p1, p2, 0.10)
    tcp2 = tcp_of(a)
    assert np.linalg.norm(tcp2 - (tcp1 + [0, 0, 0.01])) < 0.001

    t = drive(a, t, p2, p1, 0.02)                          # 정밀 모드 안에서 왕복 → 제자리
    assert np.linalg.norm(tcp_of(a) - tcp1) < 0.001

    d.set_precision(False, states(t, p1))                  # 해제: 다시 그 자리, 이후 1:1
    t = drive(a, t, p1, p1 + [0.0, 0.0, 0.02], 0.10)
    assert np.linalg.norm(tcp_of(a) - (tcp1 + [0, 0, 0.02])) < 0.002


def test_precision_mode_ignored_in_absolute_mapping():
    d = make_dual()
    d.o.mapping = "absolute"
    d.set_precision(True, {})
    assert d.o.precision is False


# ------------------------------------------------------------ 회전: SO(3) 필터와 full 모드

from human_tracker import OneEuro, OneEuroSO3, orthonormalize, so3_exp, so3_log   # noqa: E402


def ang_deg(Ra, Rb):
    return np.degrees(np.linalg.norm(so3_log(Ra.T @ Rb)))


def test_so3_log_exp_roundtrip():
    rng = np.random.default_rng(0)
    for _ in range(500):
        v = rng.normal(size=3)
        v *= rng.uniform(0, np.pi - 1e-3) / np.linalg.norm(v)
        assert np.allclose(so3_log(so3_exp(v)), v, atol=1e-7)
    v = np.array([0.0, np.pi, 0.0])                         # 180°
    assert ang_deg(so3_exp(so3_log(so3_exp(v))), so3_exp(v)) < 1e-3


def run_rot_filters(R_seq, t):
    f_new, f_old = OneEuroSO3(1.5, 0.4), OneEuro(1.5, 0.3)
    new = [f_new(R, ti) for R, ti in zip(R_seq, t)]
    old = [orthonormalize(f_old(R.ravel(), ti).reshape(3, 3)) for R, ti in zip(R_seq, t)]
    return new, old


def test_so3_filter_static_jitter_and_validity():
    rng = np.random.default_rng(1)
    t = np.arange(0, 10, 0.05)
    R0 = so3_exp(np.array([0.3, -0.8, 1.1]))
    R_seq = [R0 @ so3_exp(rng.normal(0, np.deg2rad(2.0), 3)) for _ in t]
    new, old = run_rot_filters(R_seq, t)
    raw = np.sqrt(np.mean([ang_deg(R0, R) ** 2 for R in R_seq[40:]]))
    rms_new = np.sqrt(np.mean([ang_deg(R0, R) ** 2 for R in new[40:]]))
    rms_old = np.sqrt(np.mean([ang_deg(R0, R) ** 2 for R in old[40:]]))
    assert rms_new < 0.6 * raw                             # 떨림 감소
    assert abs(rms_new - rms_old) < 0.3 * rms_old          # 이전 필터와 같은 수준 (세기를 맞췄는지)
    for R in new:
        assert np.allclose(R @ R.T, np.eye(3), atol=1e-9) and np.linalg.det(R) > 0


def test_so3_filter_tracks_large_rotation():
    """한 축으로 300° 를 60°/s 로 돌려도 지연이 일정하고 축이 틀어지지 않음"""
    t = np.arange(0, 5, 0.05)
    axis = np.array([1.0, 2.0, -1.0]) / np.sqrt(6.0)
    R_seq = [so3_exp(axis * np.deg2rad(60.0) * ti) for ti in t]
    new, _ = run_rot_filters(R_seq, t)
    lag = [ang_deg(a, b) for a, b in zip(new[40:], R_seq[40:])]
    assert max(lag) < 6.0                                  # 60°/s 에서 100 ms 미만의 지연
    v = so3_log(new[60])
    assert np.linalg.norm(np.cross(v / np.linalg.norm(v), axis)) < 1e-6


def hand_R(t, palm, R):
    return HumanState(t=t, hand_valid=True, palm=np.array(palm, dtype=float), R_hand=R, grip_ratio=1.0)


def rot_follow(d, rv_deg, move=(0.0, 0.0, 0.0), dur=2.0):
    """왼손을 rv_deg (회전벡터, deg) 만큼 돌리며 move 만큼 옮김. (기준 툴 자세, 최종 툴 자세) 를 돌려줌"""
    ready = np.deg2rad(teleop.ROBOTS["piper"].ready_deg)
    a = d.arms[0]
    a.arm._q_cmd = ready.copy()
    a.arm._q_target = ready.copy()
    p0 = np.array([0.5, 0.2, 0.0])
    a.engage(hand_R(0.0, p0, np.eye(3)))
    assert a.engaged, a.warn
    T0 = K.fk(ready, 0.13)
    rv = np.deg2rad(np.array(rv_deg, dtype=float))
    n = int(dur / 0.05) + 30
    for k in range(1, n + 1):
        s = min(k * 0.05 / dur, 1.0)
        a.step(hand_R(k * 0.05, p0 + s * np.array(move), so3_exp(s * rv)))
        for _ in range(5):
            a.arm._advance()
    return a, T0, K.fk(a.arm.q_cmd, 0.13)


@pytest.mark.parametrize("rv_deg", [(20, 0, 0), (0, 20, 0), (0, 0, 20), (10, -8, 8), (2, 0, 0)])
def test_full_rotation_is_one_to_one(rv_deg):
    d = make_dual("--rot", "full")
    a, T0, T1 = rot_follow(d, rv_deg)
    want = so3_exp(np.deg2rad(np.array(rv_deg, dtype=float))) @ T0[:3, :3]
    assert ang_deg(want, T1[:3, :3]) < 0.5, a.warn         # 2° 같은 작은 회전도 전달 (deadband 없음)
    assert np.linalg.norm(T1[:3, 3] - T0[:3, 3]) < 0.002   # 회전만 했으면 TCP 위치는 그대로


def test_full_rotation_independent_of_translation():
    d = make_dual("--rot", "full")
    a, T0, T1 = rot_follow(d, (0, 0, 0), move=(0.0, 0.08, 0.0))
    assert ang_deg(T0[:3, :3], T1[:3, :3]) < 0.5, a.warn    # 옆으로 옮기기만 하면 툴 방향은 그대로
    assert np.linalg.norm(T1[:3, 3] - (T0[:3, 3] + [0, 0.08, 0])) < 0.002


def test_twist_mode_passes_only_one_axis():
    """이전 기본 모드의 한계를 남겨 두는 대조 시험: 손가락 축이 아닌 회전은 전달되지 않음"""
    d = make_dual("--rot", "twist")
    a, T0, T1 = rot_follow(d, (0, 20, 0))
    assert ang_deg(T0[:3, :3], T1[:3, :3]) < 1.0


def test_ik_refine_removes_rest_bias():
    """rest 항(J4 → 0)이 만드는 TCP 오차: 보정 전 수 mm, 보정 후 0.1 mm 수준"""
    err = {}
    for refine in (False, True):
        teleop.IK_REFINE = refine
        try:
            d = make_dual("--rot", "full")
            a, T0, T1 = rot_follow(d, (0, 0, 0), move=(0.0, 0.08, 0.0))
        finally:
            teleop.IK_REFINE = True
        err[refine] = np.linalg.norm(T1[:3, 3] - (T0[:3, 3] + [0, 0.08, 0])) * 1e3
    assert err[False] > 2.0 and err[True] < 0.3, err


# ------------------------------------------------------------ 연결 전 확인

class FakePiper:
    """piper_sdk 인터페이스 대역: 어떤 함수가 불렸는지만 기록"""

    def __init__(self, can_name):
        self.calls = []
        FakePiper.last = self

    def GetArmStatus(self):
        st = type("S", (), {})()
        st.arm_status = type("A", (), dict(ctrl_mode=0x02, arm_status=0x00))()      # teaching mode 로 보고
        return st

    def __getattr__(self, name):
        def f(*a, **k):
            self.calls.append(name)
            return True
        return f


def test_connect_sends_nothing_when_user_declines(monkeypatch):
    import piper_sdk
    from piper_arm import PiperArm

    monkeypatch.setattr(piper_sdk, "C_PiperInterface_V2", FakePiper)
    monkeypatch.setattr("time.sleep", lambda s: None)
    arm = PiperArm("can9", confirm_fn=lambda msg: False)
    with pytest.raises(RuntimeError, match="취소"):
        arm.connect()
    assert FakePiper.last.calls == ["ConnectPort", "DisconnectPort"]                # 모드 전환, enable, disable 없음
    assert arm.piper is None


# ------------------------------------------------------------ 양팔 충돌 검사

import collision   # noqa: E402


def test_segment_distance_known_cases():
    P = lambda *v: np.array(v, dtype=float)
    assert collision.segment_distance(P(0, 0, 0), P(1, 0, 0), P(0, 1, 0), P(1, 1, 0)) == pytest.approx(1.0)    # 평행
    assert collision.segment_distance(P(0, 0, 0), P(1, 0, 0), P(0.5, -1, 0.3), P(0.5, 1, 0.3)) == pytest.approx(0.3)  # 엇갈림
    assert collision.segment_distance(P(0, 0, 0), P(1, 0, 0), P(2, 0, 0), P(3, 0, 0)) == pytest.approx(1.0)    # 일직선
    assert collision.segment_distance(P(0, 0, 0), P(0, 0, 0), P(0, 3, 4), P(0, 3, 4)) == pytest.approx(5.0)    # 점과 점
    rng = np.random.default_rng(0)
    for _ in range(200):                                     # 촘촘한 표본과 비교
        a, b, c, d = rng.uniform(-1, 1, (4, 3))
        s = np.linspace(0, 1, 201)
        A = a + s[:, None] * (b - a)
        B = c + s[:, None] * (d - c)
        brute = np.min(np.linalg.norm(A[:, None] - B[None], axis=2))
        got = collision.segment_distance(a, b, c, d)
        assert got <= brute + 1e-9 and brute - got < 0.01


def test_clearance_changes_with_base_separation():
    ready = np.deg2rad(teleop.ROBOTS["piper"].ready_deg)
    c = {}
    for sep in (0.17, 0.5, 0.8):
        A = collision.arm_capsules(K, ready, 0.13)
        B = collision.arm_capsules(K, ready, 0.13, collision.base_transform(y=-sep))
        c[sep] = collision.clearance(A, B)
    assert c[0.5] == pytest.approx(0.5 - 2 * collision.TOOL_RADIUS, abs=0.03)      # 같은 자세로 나란히: 간격 − 지름
    assert c[0.8] - c[0.5] == pytest.approx(0.3, abs=1e-6)
    assert c[0.17] < teleop.ARM_CLEARANCE_M


def test_arm_stops_before_reaching_other_arm():
    d = make_dual("--rot", "off", "--base-sep", "0.5")
    ready = np.deg2rad(teleop.ROBOTS["piper"].ready_deg)
    for a in d.arms:
        a.arm._q_cmd = ready.copy()
        a.arm._q_target = ready.copy()
    p0 = {"left": np.array([0.5, 0.2, 0.0]), "right": np.array([0.5, -0.2, 0.0])}
    for a in d.arms:
        a.engage(hand(0.0, p0[a.side]))
    left, right = d.arms
    c0 = d.pair_clearance(left, left.arm.q_target)

    # 왼손을 오른쪽 (−Y) 으로 45 cm: 막지 않으면 오른팔을 지나침
    for k in range(1, 201):
        t = k * 0.05
        y = -min(t / 6.0, 1.0) * 0.45
        left.step(hand(t, p0["left"] + [0, y, 0]))
        right.step(hand(t, p0["right"]))
        for a in d.arms:
            for _ in range(5):
                a.arm._advance()

    c_end = d.pair_clearance(left, left.arm.q_cmd)
    moved = (K.fk(left.arm.q_cmd, 0.13)[:3, 3] - K.fk(ready, 0.13)[:3, 3])[1]
    assert c0 > 0.2
    assert c_end >= teleop.ARM_CLEARANCE_M - 1e-3                    # 최소 거리 밖에서 멈춤
    assert c_end < teleop.ARM_CLEARANCE_M + 0.03                     # 그 직전까지는 따라감
    assert -0.45 < moved < -0.15
    assert "other arm" in left.warn
    assert np.allclose(right.arm.q_cmd, ready, atol=1e-6)            # 오른팔은 그대로

    # 손을 되돌리면 다시 따라옴 (막힌 채로 남지 않음)
    for k in range(1, 81):
        t = 10.0 + k * 0.05
        left.step(hand(t, p0["left"] + [0, -0.45 * (1 - min(k / 60.0, 1.0)), 0]))
        for _ in range(5):
            left.arm._advance()
    assert d.pair_clearance(left, left.arm.q_cmd) > 0.15


def test_moving_away_is_allowed_when_already_close():
    d = make_dual("--rot", "off", "--base-sep", "0.17")              # 준비 자세에서 이미 최소 거리 안쪽
    ready = np.deg2rad(teleop.ROBOTS["piper"].ready_deg)
    for a in d.arms:
        a.arm._q_cmd = ready.copy()
        a.arm._q_target = ready.copy()
    left = d.arms[0]
    assert d.pair_clearance(left, ready) < teleop.ARM_CLEARANCE_M
    q_away = ready.copy(); q_away[0] += np.deg2rad(10)               # 왼팔이 왼쪽으로
    q_toward = ready.copy(); q_toward[0] -= np.deg2rad(10)
    assert d.pair_problem(left, q_away) == ""
    assert "other arm" in d.pair_problem(left, q_toward)


def test_real_bimanual_requires_base_layout(monkeypatch):
    args = make_dual().args
    args.dry_run, args.base_sep, args.right_base, args.no_arm_collision = False, None, None, False
    d = make_dual()
    with pytest.raises(SystemExit):
        d.setup_pair_check(args)


# ------------------------------------------------------------ 양팔 묶음 모드 (상대 정밀, 강체 연결)

P0 = {"left": np.array([0.5, 0.2, 0.0]), "right": np.array([0.5, -0.2, 0.0])}


def start_both(*extra):
    d = make_dual("--base-sep", "0.5", *extra)
    ready = np.deg2rad(teleop.ROBOTS["piper"].ready_deg)
    for a in d.arms:
        a.arm._q_cmd = ready.copy()
        a.arm._q_target = ready.copy()
        a.engage(hand(0.0, P0[a.side]))
        assert a.engaged, a.warn
    return d, K.fk(ready, 0.13)


def run_both(d, t0, traj, dur, settle=1.0, R=None, on_tick=None):
    """traj(s) → {side: 손 위치 변화}, s 는 0→1. 끝 시각과 마지막 states 를 돌려줌"""
    n = int(round((dur + settle) / 0.05))
    states = None
    for k in range(1, n + 1):
        s = min(k * 0.05 / dur, 1.0)
        off = traj(s)
        Rk = np.eye(3) if R is None else R(s)
        states = {sd: HumanState(t=t0 + k * 0.05, hand_valid=True, palm=P0[sd] + off[sd],
                                 R_hand=Rk if sd == "left" else np.eye(3), grip_ratio=1.0) for sd in P0}
        d.prestep(states)
        for a in d.arms:
            a.step(states[a.side])
        for _ in range(5):
            for a in d.arms:
                a.arm._advance()
            if on_tick:
                on_tick()
    return t0 + n * 0.05, states


def tcps(d):
    return {a.side: K.fk(a.arm.q_cmd, 0.13)[:3, 3] for a in d.arms}


def still(d):
    return {sd: HumanState(t=0.0, hand_valid=True, palm=P0[sd].copy(), R_hand=np.eye(3), grip_ratio=1.0) for sd in P0}


def test_rel_fine_separates_common_and_relative_motion():
    d, T0 = start_both()
    d.set_rel_fine(True, still(d))
    y = np.array([0.0, 1.0, 0.0]); z = np.array([0.0, 0.0, 1.0])

    # 두 손이 같이 위로 4 cm → 두 TCP 도 4 cm (공통 성분은 그대로)
    t, _ = run_both(d, 0.0, lambda s: {"left": 0.04 * s * z, "right": 0.04 * s * z}, 1.0)
    p = tcps(d)
    for sd in P0:
        assert np.linalg.norm(p[sd] - (T0[:3, 3] + 0.04 * z)) < 0.002

    # 이어서 두 손을 서로 5 cm 씩 가까이 (사이 거리 10 cm 감소) → 두 TCP 사이는 2 cm 만 감소 (x0.2), 가운데는 그대로
    base = {sd: 0.04 * z for sd in P0}
    t, _ = run_both(d, t, lambda s: {"left": base["left"] - 0.05 * s * y, "right": base["right"] + 0.05 * s * y}, 1.0)
    q = tcps(d)
    assert (q["left"] - p["left"])[1] == pytest.approx(-0.01, abs=0.001)
    assert (q["right"] - p["right"])[1] == pytest.approx(+0.01, abs=0.001)
    assert np.linalg.norm((q["left"] + q["right"]) / 2 - (p["left"] + p["right"]) / 2) < 0.001

    # 한 손만 6 cm 움직이면: 공통 3 cm + 차이 3 cm·0.2 → 움직인 쪽 3.6 cm, 가만히 있던 쪽 2.4 cm
    b2 = {"left": base["left"] - 0.05 * y, "right": base["right"] + 0.05 * y}
    run_both(d, t, lambda s: {"left": b2["left"] + 0.06 * s * z, "right": b2["right"]}, 1.0)
    r = tcps(d)
    assert (r["left"] - q["left"])[2] == pytest.approx(0.036, abs=0.001)
    assert (r["right"] - q["right"])[2] == pytest.approx(0.024, abs=0.001)


def rel_noise_std(fine):
    """두 손에 서로 무관한 3 mm 노이즈 → 두 TCP 사이 벡터의 흔들림 (mm)"""
    d, _ = start_both()
    if fine:
        d.set_rel_fine(True, still(d))
    rng = np.random.default_rng(3)
    rel = []
    for k in range(1, 201):
        states = {sd: HumanState(t=k * 0.05, hand_valid=True, palm=P0[sd] + rng.normal(0, 0.003, 3),
                                 R_hand=np.eye(3), grip_ratio=1.0) for sd in P0}
        d.prestep(states)
        for a in d.arms:
            a.step(states[a.side])
            for _ in range(5):
                a.arm._advance()
        p = tcps(d)
        rel.append(p["right"] - p["left"])
    return float(np.linalg.norm(np.std(rel[20:], axis=0)) * 1e3)


def test_rel_fine_reduces_relative_jitter():
    plain, fine = rel_noise_std(False), rel_noise_std(True)
    assert fine < 0.3 * plain, (plain, fine)                 # 차이 성분 x0.2 → 상대 흔들림도 약 1/5


def test_rel_fine_toggle_and_single_reanchor_do_not_jump():
    d, _ = start_both()
    z = np.array([0.0, 0.0, 1.0])
    t, st = run_both(d, 0.0, lambda s: {"left": 0.05 * s * z, "right": np.zeros(3)}, 1.0)
    p = tcps(d)
    d.set_rel_fine(True, st)                                  # 켜는 순간
    off = {"left": 0.05 * z, "right": np.zeros(3)}
    t, st = run_both(d, t, lambda s: off, 0.2, settle=0.5)
    assert all(np.linalg.norm(tcps(d)[sd] - p[sd]) < 1e-4 for sd in P0)

    t, st = run_both(d, t, lambda s: {"left": off["left"], "right": 0.04 * s * z}, 1.0)
    p = tcps(d)
    d.arms[0].reanchor(st["left"])                            # 한 팔만 기준을 다시 잡아도 (손가락 동작 뒤 등)
    off2 = {"left": off["left"], "right": 0.04 * z}
    t, st = run_both(d, t, lambda s: off2, 0.2, settle=0.5)
    assert all(np.linalg.norm(tcps(d)[sd] - p[sd]) < 1e-4 for sd in P0)

    d.set_rel_fine(False, st)                                 # 끄는 순간
    run_both(d, t, lambda s: off2, 0.2, settle=0.5)
    assert all(np.linalg.norm(tcps(d)[sd] - p[sd]) < 1e-4 for sd in P0)


def rel_pose(d):
    L, R = d.arms
    return np.linalg.inv(d.world_tcp(L, L.arm.q_cmd)) @ d.world_tcp(R, R.arm.q_cmd)


def lock_tracking_errors():
    d, T0 = start_both("--rot", "full")
    d.set_lock(True, still(d))
    assert d.o.lock and d.arms[1].follower
    rel0 = d.lock_rel.copy()
    err = dict(pos=0.0, rot=0.0)

    def on_tick():
        E = np.linalg.inv(rel0) @ rel_pose(d)
        err["pos"] = max(err["pos"], np.linalg.norm(E[:3, 3]))
        err["rot"] = max(err["rot"], ang_deg(np.eye(3), E[:3, :3]))

    # 왼손: 위로 5 cm, 앞으로 −3 cm, 수직축 15° 회전. 오른손은 제멋대로 10 cm 움직임 (무시되어야 함)
    move = np.array([-0.03, 0.0, 0.05])
    run_both(d, 0.0, lambda s: {"left": s * move, "right": np.array([0.0, 0.10 * s, -0.05 * s])}, 2.0,
             R=lambda s: so3_exp(np.deg2rad([0.0, 0.0, 15.0 * s])), on_tick=on_tick)

    L = d.arms[0]
    assert np.linalg.norm(K.fk(L.arm.q_cmd, 0.13)[:3, 3] - (T0[:3, 3] + move)) < 0.002      # 이끄는 팔은 손을 따라감
    E = np.linalg.inv(rel0) @ rel_pose(d)
    assert np.linalg.norm(E[:3, 3]) < 2e-4 and ang_deg(np.eye(3), E[:3, :3]) < 0.05          # 멈춘 뒤 상대 자세 오차
    assert err["pos"] < 0.003 and err["rot"] < 0.5, err                                      # 움직이는 동안 (100 Hz 마다)
    return err


def test_lock_keeps_relative_pose_while_leader_moves_and_rotates():
    lock_tracking_errors()


def test_lock_stops_both_arms_when_follower_cannot_follow():
    d, _ = start_both()
    d.set_lock(True, still(d))
    L, R = d.arms
    z = np.array([0.0, 0.0, 1.0])
    t, _ = run_both(d, 0.0, lambda s: {"left": 0.02 * s * z, "right": np.zeros(3)}, 0.5)
    qL, qR = L.arm.q_target.copy(), R.arm.q_target.copy()

    R.K = type("BadK", (), dict(vars(K), ik=staticmethod(lambda T, q, tcp, **kw: (q, 0.05, 0.0))))   # 따라가는 팔 IK 가 5 cm 못 미침
    run_both(d, t, lambda s: {"left": (0.02 + 0.05 * s) * z, "right": np.zeros(3)}, 1.0)
    assert np.allclose(L.arm.q_target, qL) and np.allclose(R.arm.q_target, qR)               # 둘 다 그대로
    assert "연결 유지 불가" in L.warn


def test_unlock_does_not_jump_and_disengage_unlocks():
    d, _ = start_both()
    d.set_lock(True, still(d))
    z = np.array([0.0, 0.0, 1.0])
    t, st = run_both(d, 0.0, lambda s: {"left": 0.04 * s * z, "right": 0.08 * s * z}, 1.0)
    p = tcps(d)
    d.set_lock(False, st)
    off = {"left": 0.04 * z, "right": 0.08 * z}
    t, st = run_both(d, t, lambda s: off, 0.2, settle=0.5)
    assert all(np.linalg.norm(tcps(d)[sd] - p[sd]) < 1e-4 for sd in P0)                      # 풀 때 그 자리

    d.set_lock(True, st)
    d.arms[1].disengage("test")
    d.prestep(st)
    assert d.o.lock is False and d.arms[0].commit_fn is None


def test_lock_requires_base_layout():
    d = make_dual()
    d.set_lock(True, {})
    assert d.o.lock is False


# ------------------------------------------------------------ MuJoCo 화면 모델

def test_sim_model_matches_fk_and_follows_commands():
    from sim_view import SimView

    d, _ = start_both()
    sim = SimView([(a.side, a.K, a.spec.tcp_offset) for a in d.arms], d.base_T)       # 창은 열지 않음
    rng = np.random.default_rng(0)
    for _ in range(100):                                    # 모델의 TCP = 코드의 FK
        for a in d.arms:
            q = rng.uniform(K.JOINT_MIN, K.JOINT_MAX)
            sim.set(a.side, q)
            sim.forward()
            assert np.linalg.norm(sim.tcp(a.side) - d.world_tcp(a, q)[:3, 3]) < 1e-5

    d.sim = sim                                             # 손을 움직이면 화면의 팔도 같은 만큼
    z = np.array([0.0, 0.0, 1.0])
    d.update_sim()
    p0 = {a.side: sim.tcp(a.side) for a in d.arms}
    run_both(d, 0.0, lambda s: {"left": 0.05 * s * z, "right": np.zeros(3)}, 1.0)
    d.update_sim()
    assert np.linalg.norm(sim.tcp("left") - (p0["left"] + 0.05 * z)) < 0.002
    assert np.linalg.norm(sim.tcp("right") - p0["right"]) < 1e-5


# ------------------------------------------------------------ 회전 모드 arm (아래팔 방향 = 접근 축)

from human_tracker import fuse_forearm   # noqa: E402


def dirv(pitch_down_deg, az_deg=0.0):
    p, a = np.deg2rad(pitch_down_deg), np.deg2rad(az_deg)
    return np.array([np.cos(p) * np.cos(a), np.cos(p) * np.sin(a), -np.sin(p)])


def pitch_of(z):
    return float(np.degrees(np.arctan2(-z[2], np.hypot(z[0], z[1]))))


def arm_mode_run(forearm_fn, move=(0.0, 0.0, 0.0), twist_deg=0.0, dur=2.0, settle=1.5):
    """왼팔: 손을 move 만큼 옮기며 아래팔 방향을 forearm_fn(s) 로 바꿈 (s: 0→1). (기준 툴 자세, 최종 툴 자세, 팔) 반환"""
    d = make_dual("--rot", "arm")
    ready = np.deg2rad(teleop.ROBOTS["piper"].ready_deg)
    a = d.arms[0]
    a.arm._q_cmd, a.arm._q_target = ready.copy(), ready.copy()
    p0 = np.array([0.5, 0.2, 0.0])

    def st(t, s):
        h = HumanState(t=t, hand_valid=True, palm=p0 + s * np.array(move), grip_ratio=1.0,
                       R_hand=so3_exp(np.deg2rad([s * twist_deg, 0.0, 0.0])))
        h.forearm = forearm_fn(s)
        return h

    a.engage(st(0.0, 0.0))
    assert a.engaged, a.warn
    n = int((dur + settle) / 0.05)
    for k in range(1, n + 1):
        a.step(st(k * 0.05, min(k * 0.05 / dur, 1.0)))
        for _ in range(5):
            a.arm._advance()
    return K.fk(ready, 0.13), K.fk(a.arm.q_cmd, 0.13), a


def test_snap_axis_is_continuous_and_snaps():
    for p, want in ((90.0, 90.0), (84.0, 90.0), (5.0, 0.0), (45.0, 45.0), (70.0, 70.0), (78.0, 82.0 - 2 * 4.0 + 4.0)):
        got = pitch_of(teleop.snap_axis(dirv(p, 20.0), 8.0))
        if p in (90.0, 84.0, 5.0, 45.0, 70.0):
            assert got == pytest.approx(want, abs=1e-6), (p, got)
    ps = np.linspace(0.0, 90.0, 901)
    out = np.array([pitch_of(teleop.snap_axis(dirv(p, 20.0), 8.0)) for p in ps])
    assert np.all(np.diff(out) >= -1e-9) and np.max(np.abs(np.diff(out))) < 0.25      # 단조 증가, 튀는 곳 없음
    z = teleop.snap_axis(dirv(84.0, 20.0), 8.0)
    assert np.allclose(z, [0, 0, -1], atol=1e-9)


def test_fuse_forearm_prefers_depth_unless_it_disagrees():
    fw = dirv(30.0)
    assert fuse_forearm(dirv(35.0), fw)[1] == "depth"
    assert fuse_forearm(dirv(70.0), fw)[1] == "pose"          # Depth 가 40 deg 다르면 튄 것으로 봄
    assert fuse_forearm(None, fw)[1] == "pose"
    assert fuse_forearm(dirv(35.0), None)[1] == "depth"
    assert fuse_forearm(None, None) == (None, "")


def test_arm_mode_raising_forearm_levels_the_tool():
    """아래팔을 20 deg 들면 툴 축은 30 deg 올라간다 (45 → 15 deg 아래). 손을 앞으로 10 cm 내민 곳에서"""
    T0, T1, a = arm_mode_run(lambda s: dirv(30.0 - 20.0 * s), move=(0.10, 0.0, 0.05))
    assert pitch_of(T0[:3, 2]) == pytest.approx(45.0, abs=0.1)
    assert pitch_of(T1[:3, 2]) == pytest.approx(15.0, abs=1.0), a.warn
    assert np.linalg.norm(T1[:3, 3] - (T0[:3, 3] + [0.10, 0, 0.05])) < 0.003


def test_arm_mode_near_base_keeps_safety_tilt_and_says_so():
    """base 가까이 (준비 위치) 에서는 손목이 base 에 닿지 않게 툴을 34 deg 보다 눕히지 않는다. 그 사실을 화면에 알린다"""
    T0, T1, a = arm_mode_run(lambda s: dirv(30.0 - 20.0 * s))
    assert 30.0 < pitch_of(T1[:3, 2]) < 38.0
    assert "tool direction limit" in a.warn


def test_arm_mode_reaches_vertical_grasp_low_and_snaps():
    """손을 15 cm 내리고 아래팔을 28 deg 내리면 (툴 87 deg → snap) 정확히 수직 아래로 잡는 자세가 된다"""
    T0, T1, a = arm_mode_run(lambda s: dirv(30.0 + 28.0 * s), move=(0.0, 0.0, -0.15), dur=3.0)
    assert np.linalg.norm(T1[:3, 3] - (T0[:3, 3] + [0, 0, -0.15])) < 0.004, a.warn
    assert pitch_of(T1[:3, 2]) > 89.0, (pitch_of(T1[:3, 2]), a.warn)


def test_arm_mode_twist_turns_about_tool_axis_only():
    T0, T1, a = arm_mode_run(lambda s: dirv(30.0), twist_deg=40.0)
    assert ang_deg(T0[:3, :3] @ so3_exp(np.deg2rad([0.0, 0.0, 40.0 - 3.0])), T1[:3, :3]) < 1.0, a.warn     # deadband 3 deg
    assert np.degrees(np.arccos(np.clip(T0[:3, 2] @ T1[:3, 2], -1, 1))) < 0.5                         # 축은 그대로


def test_arm_mode_holds_axis_when_forearm_is_lost():
    T0, T1, a = arm_mode_run(lambda s: dirv(30.0 - 20.0 * s) if s < 0.5 else None, move=(0.10, 0.0, 0.05))
    assert pitch_of(T1[:3, 2]) == pytest.approx(30.0, abs=2.0)        # 절반 (10 deg × 1.5) 까지 가서 유지


def test_arm_mode_reports_tool_direction_limit():
    """준비 높이 (25 cm) 에서는 수직 아래가 안 된다 → 조용히 안 따라오지 않고 화면에 알림"""
    T0, T1, a = arm_mode_run(lambda s: dirv(30.0 + 30.0 * s))
    assert pitch_of(T1[:3, 2]) < 85.0
    assert "tool direction limit" in a.warn or "도달" in a.warn


def test_engage_countdown_anchors_at_end_not_at_keypress():
    """SPACE 를 누른 순간이 아니라 카운트다운이 끝난 순간의 손 상태로 engage 한다. SPACE 를 다시 누르면 취소"""

    import time
    import types
    import teleop

    calls = []
    arm = types.SimpleNamespace(side="left", engaged=False)
    arm.engage = lambda st: calls.append(st)
    d = teleop.DualTeleop.__new__(teleop.DualTeleop)
    d.arms, d.engage_at, d.engage_sides, d.msg = [arm], None, [], ""
    d.args = types.SimpleNamespace(engage_delay=0.2)

    d.request_engage(["left"], {"left": "at_keyboard"})
    d.tick_countdown({"left": "moving"})
    assert calls == [] and d.engage_at is not None
    time.sleep(0.25)
    d.tick_countdown({"left": "at_work_pose"})
    assert calls == ["at_work_pose"] and d.engage_at is None

    d.request_engage(["left"], {"left": "a"})
    d.cancel_countdown("canceled")
    time.sleep(0.25)
    d.tick_countdown({"left": "b"})
    assert calls == ["at_work_pose"]

    d.args.engage_delay = 0.0                     # 0 = 이전처럼 즉시
    d.request_engage(["left"], {"left": "now"})
    assert calls[-1] == "now"


def test_hold_at_actual_stops_pushing_when_blocked():
    """걸려서 실제 관절이 명령을 못 따라간 상태에서 hold(at_actual=True) 는 명령을 실제 위치로 되돌린다"""

    import numpy as np
    from arm_base import StreamingArm

    class Blocked(StreamingArm):
        name = "fake"
        actual = np.deg2rad([0.0, 60.0, -55.0, 0.0, -20.0, 0.0])

        def _read_joints_hw(self):
            return self.actual.copy()

    arm = Blocked(np.deg2rad([-150.0, 0, -170, -100, -70, -120]), np.deg2rad([150.0, 180, 0, 100, 70, 120]))
    cmd = np.deg2rad([0.0, 60.0, -55.0, 0.0, 1.0, 0.0])          # J5 명령이 실제보다 21 deg 앞섬
    arm._q_cmd, arm._q_target = cmd.copy(), cmd.copy()

    arm.hold()                                                    # 기본: 명령 위치 유지 (계속 밀게 됨)
    assert np.allclose(arm.q_cmd, cmd)

    arm.hold(at_actual=True)
    assert np.allclose(arm.q_cmd, Blocked.actual) and np.allclose(arm.q_target, Blocked.actual)


def test_raw_accel_to_up_matches_measured_tilt():
    """sysfs 가속도계 원시값 → 기울기. 2026-11-27 실측: 카메라를 약 10 deg 숙이기 전 (-21,-935,-46) / 후 (-41,-923,113)"""

    import human_tracker as h

    before, _ = h.camera_tilt_deg(h.raw_accel_to_up([-21, -935, -46]))
    after, _ = h.camera_tilt_deg(h.raw_accel_to_up([-41, -923, 113]))
    assert -4.0 < before < -2.0 and 6.0 < after < 8.0          # 숙이면 pitch 가 + 로 커진다
    level, roll = h.camera_tilt_deg(h.raw_accel_to_up([0, -981, 0]))
    assert abs(level) < 1e-6 and abs(roll) < 1e-6


def test_desk_edge_check_blocks_gripper_going_below_desk_inside_the_edge():
    """작업물이 로봇 책상보다 낮을 때: 책상 면 아래로 내려간 그리퍼는 가장자리 (base 앞 0.15 m) 보다 충분히 앞에 있어야 한다"""

    import dataclasses

    base = teleop.ROBOTS["piper"]
    spec = dataclasses.replace(base, ws_min=base.ws_min.copy(), ws_max=base.ws_max.copy(), desk_edge=0.15)
    spec.ws_min[2] = -0.08
    K = spec.K
    R = np.array([[0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]])
    R[:, 0] = np.cross(R[:, 1], R[:, 2])                         # 툴 축 = 바로 아래

    def q_at(x, z):
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = [x, 0.0, z]
        for seed in ([0, 94.5, -66.5, 0, 66.9, 0], [0, 100, -60, 0, 50, 0], [0, 120, -60, 0, 30, 0]):
            q, pe, re = K.ik(T, np.deg2rad(seed), spec.tcp_offset, iterations=300)
            if pe < 0.003 and np.degrees(re) < 1.0:
                return q
        raise AssertionError(f"IK 실패 x={x} z={z}")

    assert teleop.pose_problem(spec, q_at(0.30, 0.06)) == ""                 # 책상 면 위: 어디든 가능
    assert teleop.pose_problem(spec, q_at(0.19, 0.06)) == ""
    assert teleop.pose_problem(spec, q_at(0.30, -0.06)) == ""                # 책상 면 아래, 가장자리에서 15 cm 앞: 가능
    assert "desk edge" in teleop.pose_problem(spec, q_at(0.19, -0.06))       # 책상 면 아래, 가장자리 바로 앞 4 cm: 거부
    assert "below table" in teleop.pose_problem(spec, q_at(0.30, -0.12))     # 가구 면보다 아래: 거부
    assert teleop.pose_problem(base, q_at(0.30, 0.06)) == ""                 # 옵션을 안 쓰면 이전과 같음
