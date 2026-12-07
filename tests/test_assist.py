"""교시 보조 실행부 (assist.py) 와 부품 읽기 실행부 (part_reader.py) 의 성질. 로봇 · 카메라 · 시뮬레이션 없이 계산만 확인한다"""

import os
import sys
import types

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import assist as A            # noqa: E402
import fusion                 # noqa: E402
import part_reader as PR      # noqa: E402
import piper_kin as K         # noqa: E402
import teleop                 # noqa: E402

SIG = PR.SIGMA_TWO_VIEW


class FakeArm:
    """Assist 가 쓰는 것만 가진 팔: 기구학, 직전 목표 관절각, gripper 상태, 이동 배율"""

    side, K = "left", K

    def __init__(self):
        self.spec = teleop.ROBOTS["piper"]
        self.q_ik = np.deg2rad(self.spec.ready_deg)
        self.grip_closed = False
        self.gain = 1.0
        self.o = types.SimpleNamespace(mirror=np.eye(3))
        self.assist_fn = None
        self.sag = np.zeros(6)                         # 측정 관절각 - 명령 관절각 (rad)
        self.arm = types.SimpleNamespace(q_cmd=self.q_ik.copy(), read_joints=lambda: self.arm.q_cmd + self.sag)

    def tool(self):
        return K.fk(self.q_ik, self.spec.tcp_offset)


def hand(t=0.0):
    return types.SimpleNamespace(R_hand=np.eye(3), t=t)


def moved(T, dp=(0, 0, 0), rv=(0, 0, 0)):
    T2 = T.copy()
    T2[:3, 3] += np.asarray(dp, dtype=float)
    T2[:3, :3] = K.matrix_from_rotvec(np.asarray(rv, dtype=float)) @ T[:3, :3]
    return T2


def part_on_tool_axis(arm, lateral=(0.0, 0.0, 0.0), length=0.28):
    """툴 축 (z) 을 따라 TCP 앞에 놓인 부품. lateral 만큼 옆으로 옮겨 둘 수 있다"""

    T = arm.tool()
    a = T[:3, 3] + 0.05 * T[:3, 2] + np.asarray(lateral, dtype=float)
    return PR.PartAxis("part", a, a + length * T[:3, 2], 2, *SIG, t=0.0)


def pick_setup(belief=0.9, offset="off"):
    arm = FakeArm()
    s = A.Assist([arm], {"left": np.eye(4)}, offset=offset)
    s.set_step({"pick": belief, "idle": 1.0 - belief})
    return arm, s


def line_error(T, part):
    """툴 원점이 부품 축에서 벗어난 거리 (m), 툴 축과 부품 축의 각 (deg)"""

    r = T[:3, 3] - part.a
    return (float(np.linalg.norm(r - (r @ part.dir) * part.dir)),
            float(np.degrees(np.arccos(min(1.0, abs(T[:3, 2] @ part.dir))))))


# ------------------------------------------------------------ 식 (6) 을 바꾼 까닭

def test_scaling_W_by_step_belief_does_not_switch_the_assist_off():
    """구조 문서의 식 (5)-(6) 대로 단계 믿음을 W 에 곱하면, 믿음이 0.02 여도 구속 쪽으로 거의 다 끌려간다 (축이 손보다 수천 배 확실하므로)"""

    arm = FakeArm()
    T = arm.tool()
    p = part_on_tool_axis(arm, lateral=0.03 * T[:3, 0])
    c = fusion.axis_constraint(T[:3, 3], T[:3, 3], T[:3, 2], p.mid, p.dir, *SIG, sign_free=True)
    L_h = fusion.hand_precision(np.eye(3), [1.0, 0.0, 0.0])
    full, _ = fusion.fuse(np.zeros(6), L_h, [c], beta=1.0)
    weak, _ = fusion.fuse(np.zeros(6), L_h, [c], beta=0.02)
    assert np.linalg.norm(full[:3]) > 0.029
    assert np.linalg.norm(weak[:3]) > 0.95 * np.linalg.norm(full[:3])


# ------------------------------------------------------------ 구속이 맞을 확률

def test_probability_is_high_on_the_axis_and_low_far_from_it():
    arm = FakeArm()
    T = arm.tool()
    L_h = fusion.hand_precision(np.eye(3), [1.0, 0.0, 0.0])
    s0 = A.Assist([arm], {"left": np.eye(4)}).sigma0(arm)
    probs = []
    for off in (0.0, 0.01, 0.05, 0.15, 0.30):
        p = part_on_tool_axis(arm, lateral=off * T[:3, 1])
        c = fusion.axis_constraint(T[:3, 3], T[:3, 3], T[:3, 2], p.mid, p.dir, *SIG, sign_free=True)
        probs.append(A.constraint_probability(0.9, np.zeros(6), L_h, c, s0)[0])
    assert probs[0] > 0.99 and probs[1] > 0.99
    assert probs[-1] < 1e-3
    assert all(a >= b - 1e-12 for a, b in zip(probs, probs[1:]))          # 멀어질수록 낮아진다


def test_step_belief_widens_or_narrows_the_capture_range():
    arm = FakeArm()
    T = arm.tool()
    L_h = fusion.hand_precision(np.eye(3), [1.0, 0.0, 0.0])
    s0 = A.Assist([arm], {"left": np.eye(4)}).sigma0(arm)
    p = part_on_tool_axis(arm, lateral=0.035 * T[:3, 1])
    c = fusion.axis_constraint(T[:3, 3], T[:3, 3], T[:3, 2], p.mid, p.dir, *SIG, sign_free=True)
    pr = [A.constraint_probability(b, np.zeros(6), L_h, c, s0)[0] for b in (0.02, 0.5, 0.98)]
    assert pr[0] < pr[1] < pr[2]
    assert pr[0] < 0.5 < pr[2]                                            # 같은 손 위치라도 단계 믿음에 따라 걸리고 안 걸림


# ------------------------------------------------------------ 융합 (Assist.apply)

def test_no_step_belief_or_no_parts_leaves_the_command_alone():
    arm = FakeArm()
    s = A.Assist([arm], {"left": np.eye(4)})
    T_h = moved(arm.tool(), dp=(0.01, 0.02, 0.0))
    assert np.allclose(s.apply(arm, T_h, hand()), T_h)                    # 단계 판단이 없음
    s.set_step({"pick": 0.9})
    assert np.allclose(s.apply(arm, T_h, hand()), T_h)                    # 읽은 부품이 없음


def test_near_the_axis_the_tool_is_pulled_onto_it():
    arm, s = pick_setup()
    T = arm.tool()
    part = part_on_tool_axis(arm)
    s.set_axes([part], [], {"left": T}, 0.0)
    T_h = moved(T, dp=0.012 * T[:3, 0] + 0.008 * T[:3, 1], rv=np.deg2rad(6.0) * T[:3, 1])       # 손 추정 오차 크기의 어긋남
    lat0, ang0 = line_error(T_h, part)
    T_s = s.apply(arm, T_h, hand())
    lat1, ang1 = line_error(T_s, part)
    assert lat0 > 0.012 and ang0 > 5.0
    assert lat1 < 0.0005 and ang1 < 0.2
    assert s.info["left"]["p"] > 0.99 and "part" in s.info["left"]["label"]


def test_far_from_the_axis_the_command_passes_through():
    arm, s = pick_setup(belief=0.99)
    T = arm.tool()
    s.set_axes([part_on_tool_axis(arm)], [], {"left": T}, 0.0)
    T_h = moved(T, dp=0.25 * T[:3, 1])
    T_s = s.apply(arm, T_h, hand())
    assert np.linalg.norm(T_s[:3, 3] - T_h[:3, 3]) < 1e-4                 # 단계 믿음이 0.99 여도 손이 축에서 멀면 끌려가지 않는다
    assert s.info["left"]["p"] < 1e-3


def test_motion_along_and_about_the_axis_is_left_to_the_human():
    arm, s = pick_setup()
    T = arm.tool()
    s.set_axes([part_on_tool_axis(arm)], [], {"left": T}, 0.0)
    T_h = moved(T, dp=0.02 * T[:3, 2], rv=np.deg2rad(20.0) * T[:3, 2])    # 축을 따라 20 mm, 축 둘레로 20 deg
    T_s = s.apply(arm, T_h, hand())
    assert np.allclose(T_s, T_h, atol=1e-6)


def test_other_step_makes_the_same_geometry_a_weak_candidate():
    arm, s = pick_setup()
    T = arm.tool()
    s.set_axes([part_on_tool_axis(arm)], [], {"left": T}, 0.0)
    T_h = moved(T, dp=0.035 * T[:3, 1])
    s.set_step({"pick": 0.98, "idle": 0.02})
    on = np.linalg.norm(s.apply(arm, T_h, hand())[:3, 3] - T_h[:3, 3])
    s.set_step({"pick": 0.02, "idle": 0.98})
    off = np.linalg.norm(s.apply(arm, T_h, hand())[:3, 3] - T_h[:3, 3])
    assert on > 0.02 and off < 0.5 * on


def test_old_reading_is_not_used():
    arm, s = pick_setup()
    T = arm.tool()
    s.set_axes([part_on_tool_axis(arm)], [], {"left": T}, 0.0)
    T_h = moved(T, dp=0.01 * T[:3, 1])
    assert np.allclose(s.apply(arm, T_h, hand(t=A.MAX_AGE + 0.1)), T_h)


def test_held_part_is_aligned_with_the_receiver():
    arm = FakeArm()
    s = A.Assist([arm], {"left": np.eye(4)})
    s.set_step({"insert": 0.9, "idle": 0.1})
    T = arm.tool()
    part = part_on_tool_axis(arm)                                         # 툴 축을 따라 쥔 부품 (TCP 앞 5 cm 부터)
    part.a = T[:3, 3] - 0.03 * T[:3, 2]                                   # 쥔 쪽 끝은 TCP 뒤 3 cm
    arm.grip_closed = True
    tip = part.b
    rec = A.Receiver("hole", tip + 0.010 * T[:3, 0], K.matrix_from_rotvec(np.deg2rad(4.0) * T[:3, 1]) @ T[:3, 2], *SIG, t=0.0)
    s.set_axes([part], [rec], {"left": T}, 0.0)
    assert s.held["left"] is not None and s.held["left"].name == "part"
    T_s = s.apply(arm, T.copy(), hand())                                  # 사람은 "그대로 있어라" 를 냄
    h = s.held["left"]
    root, tip2 = T_s[:3, :3] @ h.root + T_s[:3, 3], T_s[:3, :3] @ h.tip + T_s[:3, 3]
    e = tip2 - rec.point
    lat = np.linalg.norm(e - (e @ rec.dir) * rec.dir)
    ang = np.degrees(np.arccos(min(1.0, PR.unit(tip2 - root) @ rec.dir)))
    assert lat < 0.0008 and ang < 0.5                                     # 10 mm · 4 deg 어긋남이 한 번에 줄어듦 (선형으로 본 오차만 남음)
    arm.grip_closed = False                                               # 손을 벌리면 쥔 부품으로 보지 않는다
    s.apply(arm, T.copy(), hand())
    assert s.held["left"] is None


def test_tracking_the_measured_pose_puts_the_actual_tool_on_the_axis():
    """offset="track": 팔이 명령에서 처져 있으면 (측정 관절각 ≠ 명령 관절각), 실제 툴이 축 위에 오도록 명령을 그만큼 반대로 낸다. 기본값 (off) 은 처진 채로 둔다"""

    arm, s = pick_setup()
    T = arm.tool()
    part = part_on_tool_axis(arm)
    s.set_axes([part], [], {"left": T}, 0.0)
    arm.sag = np.deg2rad([0.0, -1.5, 0.0, 0.0, 0.0, 0.0])
    assert np.allclose(s.apply(arm, T.copy(), hand()), T, atol=1e-6)      # off: 명령은 이미 축 위 → 그대로 (실제 툴은 3 mm 벗어난 채)

    arm, s = pick_setup(offset="track")
    T = arm.tool()
    part = part_on_tool_axis(arm)
    s.set_axes([part], [], {"left": T}, 0.0)
    arm.sag = np.deg2rad([0.0, -1.5, 0.0, 0.0, 0.0, 0.0])                 # 어깨 관절이 1.5 deg 처짐
    actual = lambda q: K.fk(q + arm.sag, arm.spec.tcp_offset)
    assert line_error(actual(arm.q_ik), part)[0] > 0.0025                 # 명령은 축 위인데 실제 툴은 3 mm 벗어나 있음
    T_s = s.apply(arm, T.copy(), hand())                                  # 사람은 "그대로 있어라" 를 냄
    q, pe, _ = K.ik(T_s, arm.q_ik, arm.spec.tcp_offset)
    assert pe < 1e-4
    lat, ang = line_error(actual(q), part)
    assert lat < 0.0008 and ang < 0.3


# ------------------------------------------------------------ teleop 연결

def test_teleop_keeps_its_position_limits_after_fusion():
    """융합이 목표를 작업 공간 밖 · 지금 명령에서 먼 곳으로 보내도 teleop 의 한계가 그 뒤에 걸린다"""

    sys.path.insert(0, os.path.dirname(__file__))
    import test_dual_piper as T

    d = T.make_dual("--base-sep", "0.5", "--rot", "full")
    arm = d.arms[0]
    q = np.deg2rad(arm.spec.ready_deg)
    arm.arm._q_cmd, arm.arm._q_target = q.copy(), q.copy()
    p0 = K.fk(q, arm.spec.tcp_offset)[:3, 3]
    p = arm.bound_position(p0 + np.array([0.0, 0.0, 1.0]))
    assert np.linalg.norm(p - p0) <= teleop.MAX_LEAD_M + 1e-9
    assert np.all(p <= arm.spec.ws_max + 1e-9)

    seen = []

    def push_up(a, T_h, st):
        seen.append(T_h[:3, 3].copy())
        T2 = T_h.copy()
        T2[2, 3] += 1.0
        return T2

    arm.assist_fn = push_up
    st = T.hand(0.0, np.array([0.3, 0.0, 0.3]))
    arm.engage(st)
    assert arm.engaged
    arm.step(T.hand(0.1, np.array([0.3, 0.10, 0.3])))                     # 손을 옆으로 10 cm
    # 융합은 사람이 가리키는 곳을 그대로 본다 (앞서가는 거리 3 cm 로 자른 것이 아니라). 자른 것을 보면 손이 멀어져도 구속이 풀리지 않는다
    assert abs(np.linalg.norm(seen[-1] - p0) - 0.10) < 1e-6
    assert np.linalg.norm(arm.last_target[:3, 3] - p0) <= teleop.MAX_LEAD_M + 1e-6


# ------------------------------------------------------------ 부품 읽기: 두 시점 합치기

def test_two_view_planes_meet_on_the_axis_even_when_each_view_misreads_depth_tilt():
    a, d = np.array([0.5, 0.1, 0.2]), PR.unit([0.8, 0.2, -0.5])
    views = []
    for o in (np.array([0.5, 0.1, 1.4]), np.array([0.5, 0.9, 0.6])):
        w = PR.unit(a - o)
        tilt = K.matrix_from_rotvec(np.deg2rad(8.0) * PR.unit(np.cross(w, d)))      # 카메라 쪽으로 8 deg 기운 채 읽음 (한 시점의 오차 방향)
        d_bad = tilt @ d
        assert abs(np.degrees(np.arccos(d_bad @ d)) - 8.0) < 1e-6
        ends = np.array([a - 0.14 * d, a + 0.14 * d])
        rays = ends - o
        views.append(dict(o=o, p=a + 0.02 * w, d=d_bad, cos=abs(float(w @ d)), rays=rays, radius=0.0, view=""))
    x, dd = PR.merge_two(*views)
    assert np.degrees(np.arccos(min(1.0, abs(dd @ d)))) < 1e-6
    off = x - a
    assert np.linalg.norm(off - (off @ d) * d) < 1e-9
    e0, e1 = PR.ends(x, dd, views)
    assert abs(np.linalg.norm(e1 - e0) - 0.28) < 1e-6


def test_parallel_planes_are_not_merged():
    a, d = np.array([0.5, 0.0, 0.2]), np.array([1.0, 0.0, 0.0])
    mk = lambda o: dict(o=np.asarray(o, dtype=float), p=a, d=d, cos=0.0, rays=np.zeros((1, 3)), radius=0.0, view="")
    assert PR.merge_two(mk([0.5, 0.0, 1.0]), mk([0.5, 0.05, 1.2])) is None
