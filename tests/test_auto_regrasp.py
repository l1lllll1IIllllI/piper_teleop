"""닫은 그리퍼로 계속 돌리기 + J6 한계에서 자동 다시 잡기 (dry-run, 가짜 손 입력)"""

import numpy as np

import teleop
from human_tracker import HumanState
from tests.test_dual_piper import make_dual

DT = 0.04


def rot_x(deg):
    a = np.deg2rad(deg)
    c, s = np.cos(a), np.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])          # 손가락 축 (R_hand 의 첫 열) 둘레 = 비틀기


def run(d, arm, t, seconds, twist_deg, grip, palm=(0.5, 0.2, 0.0), log=None):
    for _ in range(int(seconds / DT)):
        t += DT
        st = HumanState(t=t, hand_valid=True, palm=np.array(palm, dtype=float), R_hand=rot_x(twist_deg), grip_ratio=grip)
        arm.step(st)
        for _ in range(4):                       # 100 Hz 명령 스레드가 하는 일
            arm.arm._advance()
        if log is not None:
            q = arm.arm.q_cmd
            log.append((t, np.rad2deg(q).copy(), arm.arm._gripper_ratio, None if arm.ratchet is None else arm.ratchet["phase"],
                        arm.K.fk(q, arm.spec.tcp_offset)[:3, 3].copy()))
    return t


def start(*extra):
    d = make_dual("--rot", "twist", "--arms", "left", *extra)
    arm = d.arms[0]
    ready = np.deg2rad(teleop.ROBOTS["piper"].ready_deg)
    arm.arm._q_cmd, arm.arm._q_target = ready.copy(), ready.copy()
    t = 0.0
    arm.engage(HumanState(t=t, hand_valid=True, palm=np.array([0.5, 0.2, 0.0]), R_hand=np.eye(3), grip_ratio=1.0))
    assert arm.engaged
    t = run(d, arm, t, 0.5, 0.0, 1.0)            # 열린 손, 가만히
    t = run(d, arm, t, 1.0, 0.0, 0.2)            # 쥠 (손가락이 움직이는 동안 팔 고정 → 기준 재설정)
    assert arm.grip_closed
    return d, arm, t


def test_holding_a_twist_with_closed_gripper_turns_more_than_three_revolutions():

    d, arm, t = start()
    log = []
    for k in range(1, 15):                       # 0.56 초에 걸쳐 70 deg 까지 비틂
        t = run(d, arm, t, DT, 5.0 * k, 0.2, log=log)
    t = run(d, arm, t, 75.0, 70.0, 0.2, log=log) # 비튼 채 유지 (150 deg 한 stroke 에 약 7 초: 돌리기 4 초 + 다시 잡기 3 초)

    assert arm.ratchet_count >= 4, arm.ratchet_count
    assert arm.turned_deg > 3.5 * 360.0, arm.turned_deg

    q = np.array([r[1] for r in log])
    phase = [r[3] for r in log]
    grip = [r[2] for r in log]
    tcp = np.array([r[4] for r in log])

    # J1~J5 와 TCP 위치는 그 자리 (툴 축 둘레로만 돈다)
    assert np.max(np.abs(q[:, :5] - q[0, :5])) < 1.0
    assert np.max(np.linalg.norm(tcp - tcp[0], axis=1)) < 0.003

    # 다시 잡는 동안 그리퍼가 열렸다가 닫힌다. 되감기는 열린 상태에서만
    assert any(p == "rewind" for p in phase)
    for p, g in zip(phase, grip):
        if p == "rewind":
            assert g == 1.0
    assert grip[-1] == 0.0 or phase[-1] is not None

    # 되감기 구간 밖에서는 J6 이 한 방향으로만, 튀지 않고 진행 (다시 잡은 뒤 목표와 관절이 이어진다)
    d6 = np.diff(q[:, 5])
    outside = np.array([a is None and b is None for a, b in zip(phase[:-1], phase[1:])])
    turning = d6[outside]
    sign = np.sign(turning[np.argmax(np.abs(turning))])
    assert np.all(turning * sign > -0.5), "다시 잡은 뒤 J6 이 반대로 감"
    assert np.max(np.abs(turning)) < 60.0 * DT * 4 + 1.0, "J6 이 튐"


def test_open_gripper_twist_is_one_to_one_only():
    """열린 그리퍼로 비튼 채 있어도 계속 돌지 않는다 (방향 맞추기는 1:1)"""

    d = make_dual("--rot", "twist", "--arms", "left")
    arm = d.arms[0]
    ready = np.deg2rad(teleop.ROBOTS["piper"].ready_deg)
    arm.arm._q_cmd, arm.arm._q_target = ready.copy(), ready.copy()
    arm.engage(HumanState(t=0.0, hand_valid=True, palm=np.array([0.5, 0.2, 0.0]), R_hand=np.eye(3), grip_ratio=1.0))
    t = run(d, arm, 0.0, 0.5, 0.0, 1.0)
    for k in range(1, 15):
        t = run(d, arm, t, DT, 5.0 * k, 1.0)
    t = run(d, arm, t, 10.0, 70.0, 1.0)
    j6 = np.rad2deg(arm.arm.q_cmd[5])
    assert arm.ratchet_count == 0 and arm.turned_deg == 0.0
    assert 55.0 < abs(j6) < 80.0, j6               # 손 70 deg (deadband 만큼 작음) ↔ J6 약 70 deg


def test_auto_regrasp_can_be_disabled():

    d, arm, t = start("--no-auto-regrasp")
    for k in range(1, 15):
        t = run(d, arm, t, DT, 5.0 * k, 0.2)
    t = run(d, arm, t, 15.0, 70.0, 0.2)
    assert arm.ratchet_count == 0
    assert abs(np.rad2deg(arm.arm.q_cmd[5])) > 110.0     # J6 한계에서 멈춤 (이전 동작)


def test_hand_mode_gripper_is_proportional_to_five_finger_openness():
    """[hand] 주먹 = 닫힘, 다 폄 = 최대, 사이값은 비례. 작은 떨림은 무시"""

    d = make_dual("--rot", "twist", "--arms", "left")
    arm = d.arms[0]
    assert d.o.grip_mode == "hand"
    ready = np.deg2rad(teleop.ROBOTS["piper"].ready_deg)
    arm.arm._q_cmd, arm.arm._q_target = ready.copy(), ready.copy()
    mk = lambda t, o: HumanState(t=t, hand_valid=True, palm=np.array([0.5, 0.2, 0.0]), R_hand=np.eye(3), grip_ratio=1.0, hand_open=o)
    arm.engage(mk(0.0, 1.0))

    out = {}
    t = 0.0
    for target in (1.0, 0.5, 0.52, 0.0, 0.5, 1.0):
        for _ in range(30):                      # 천천히 바꿔 "손가락 움직이는 중" 고정에 걸리지 않게
            t += DT
            arm.step(mk(t, target))
        out.setdefault(target, []).append(arm.arm._gripper_ratio)

    assert out[1.0][0] == 1.0 and out[0.0][0] == 0.0
    assert abs(out[0.5][0] - 0.5) < 0.01                      # (0.5 - 0.15) / 0.7
    assert out[0.52][0] == out[0.5][0]                        # deadband 안의 변화는 그대로
    assert arm.grip_closed is False
    for _ in range(30):
        t += DT
        arm.step(mk(t, 0.1))
    assert arm.arm._gripper_ratio == 0.0 and arm.grip_closed is True


def test_yield_moves_command_toward_where_the_wrist_is_pushed():
    """
    닿으면 물러지기: 닫은 그리퍼에서 J5 가 명령보다 6 deg 밀린 채면 J5 명령이 그쪽으로 옮겨 가 오차가 deadband 까지 줄고,
    한계 (12 deg) 를 넘지 않고, J6 과 밀리지 않은 관절은 그대로. 그리퍼를 열면 원래 명령으로 돌아간다
    """

    d, arm, t = start()
    d.o.dry_run = False                                   # 실제 로봇 경로 (팔 객체는 dry-run 그대로: 아무것도 보내지 않음)
    assert d.o.yield_on
    pushed = {"deg": np.array([0.0, 0.0, 0.0, 0.0, 6.0, 0.0])}     # 외력: 실제 J5 가 처음 명령보다 6 deg 아래에 붙잡힘
    q_hold = arm.arm.q_cmd.copy()
    arm.arm.read_joints = lambda: q_hold - np.deg2rad(pushed["deg"])
    arm.arm.motor_faults = lambda: {}

    t = run(d, arm, t, 6.0, 0.0, 0.2)
    y = np.rad2deg(arm.yield_q)
    assert -4.5 < y[4] < -3.5, y                          # 6 deg 밀림 - deadband 2 deg = 4 deg 만큼 물러남
    assert np.all(np.abs(np.delete(y, 4)) < 0.2), y       # 다른 관절과 J6 은 그대로
    err = np.rad2deg(arm.arm.q_cmd - arm.arm.read_joints())
    assert abs(err[4]) < 2.5                              # 미는 힘 (오차) 이 deadband 근처까지 줄었다

    pushed["deg"] = np.zeros(6)
    t = run(d, arm, t, 8.0, 0.0, 1.0)                     # 손을 폄 → 원래 명령으로
    assert np.max(np.abs(np.rad2deg(arm.yield_q))) < 0.5


def test_yield_is_limited():
    """크게 밀려도 손목은 12 deg 까지만 물러난다 (15 deg 넘게 밀리면 걸림 보호가 추종을 풀므로 그 아래에서 확인)"""

    d, arm, t = start()
    d.o.dry_run = False
    q_hold = arm.arm.q_cmd.copy()
    arm.arm.read_joints = lambda: q_hold - np.deg2rad([0.0, 0.0, 0.0, 0.0, 14.5, 0.0])
    arm.arm.motor_faults = lambda: {}
    t = run(d, arm, t, 14.0, 0.0, 0.2)
    assert arm.engaged
    assert -12.01 <= np.rad2deg(arm.yield_q[4]) <= -11.0


def test_yield_can_be_disabled():

    d, arm, t = start("--no-yield")
    d.o.dry_run = False
    q_hold = arm.arm.q_cmd.copy()
    arm.arm.read_joints = lambda: q_hold - np.deg2rad([0.0, 0.0, 0.0, 0.0, 6.0, 0.0])
    arm.arm.motor_faults = lambda: {}
    t = run(d, arm, t, 4.0, 0.0, 0.2)
    assert np.max(np.abs(arm.yield_q)) == 0.0


def rot_y(deg):
    a = np.deg2rad(deg)
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])       # +deg: 손가락 방향 (+x) 이 아래 (-z) 로 숙여짐


def test_pitch_mode_tilts_tool_with_hand_and_stops_exactly_at_vertical_and_level():
    """[pitch] 손을 숙이면 툴이 더 숙여지고 정확히 수직에서 멈춘다. 손을 들면 정확히 수평에서 멈춘다. TCP 위치는 그대로"""

    d = make_dual("--rot", "pitch", "--arms", "left", "--table-z", "0.01")
    arm = d.arms[0]
    K = arm.K
    start_q = np.deg2rad(teleop.ready_pose_for_pitch(arm.spec, 90.0))      # 수직을 낼 수 있는 낮은 자세 (TCP 높이 약 0.10 m) 에서 시작
    arm.arm._q_cmd, arm.arm._q_target = start_q.copy(), start_q.copy()
    down = lambda q: np.degrees(np.arcsin(np.clip(-K.fk(q, arm.spec.tcp_offset)[2, 2], -1.0, 1.0)))
    p0 = K.fk(start_q, arm.spec.tcp_offset)[:3, 3]
    assert abs(down(start_q) - 90.0) < 1.0

    def hold(t, deg, sec):
        for _ in range(int(sec / DT)):
            t += DT
            arm.step(HumanState(t=t, hand_valid=True, palm=np.array([0.5, 0.2, 0.0]), R_hand=rot_y(deg), grip_ratio=1.0))
            for _ in range(4):
                arm.arm._advance()
        return t

    arm.engage(HumanState(t=0.0, hand_valid=True, palm=np.array([0.5, 0.2, 0.0]), R_hand=np.eye(3), grip_ratio=1.0))
    assert arm.engaged
    t = hold(0.0, 0.0, 1.0)
    assert abs(down(arm.arm.q_cmd) - 90.0) < 1.0                           # 손이 그대로면 툴도 그대로

    t = hold(t, -20.0, 3.0)                                                # 손을 20 deg 듦 → 툴 (20 - 5) × 1.5 = 22.5 deg 덜 숙임
    assert abs(down(arm.arm.q_cmd) - 67.5) < 3.0
    assert np.linalg.norm(K.fk(arm.arm.q_cmd, arm.spec.tcp_offset)[:3, 3] - p0) < 0.01     # 그리퍼 끝은 그 자리

    t = hold(t, 60.0, 4.0)                                                 # 크게 숙임 → 정확히 수직에서 멈춤 (넘어가지 않음)
    assert abs(down(arm.arm.q_cmd) - 90.0) < 1.0
    assert abs(np.rad2deg(arm.pitch_d)) < 0.5

    t = hold(t, -80.0, 6.0)                                                # 크게 듦 → 명령은 수평 (0 deg) 에서 멈춤
    assert abs(np.rad2deg(arm.pitch_d) + 90.0) < 1.0
