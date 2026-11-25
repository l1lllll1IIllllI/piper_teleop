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

        def fake_dual(args):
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
