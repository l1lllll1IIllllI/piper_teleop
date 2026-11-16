"""바닥에 눕힌 다리 집어 세우기 (스크립트 기술, 2026-10-29). T4 의 오라클 공급을 대체.

순서: 눕힌 다리 윗끝 근처를 위에서 잡음(손가락 닫힘축 ⟂ 다리 축) → 느슨하게 쥔 채(~5 N) 곧게 들어 올림 →
 다리가 손가락 닫힘축을 중심으로 손 안에서 돌아 아래로 매달림(중력 피벗) → 정렬 지그 위로 옮김 →
 느슨하게 쥔 채 내려 스터드를 깔때기에 넣고 손을 깔때기 중심 위에서 조금 더 내림(다리가 손가락 사이로 밀려 올라감) →
 꽉 쥠 → 손 높이 − 지그 안 스터드 끝 높이(설계값) = 쥔 길이(grasp offset) 측정 → 들어 올림.
- 중력 피벗만으로는 마찰 때문에 1–5° 기운 채 멈춤 (스터드 끝 25 mm 어긋남, scratch pivot_test) → 지그 필요.
  스터드가 깔때기 중심에 묶이고 손(쥔 점)이 그 바로 위에 있으면 마찰과 무관하게 다리가 수직 (기하 구속).
- 인식 가정 ⚠️: 눕힌 다리의 스터드 끝 위치·축 방향은 카메라 추정값(T4 에서 참값 + 잡음)으로 받음. 지그 위치는 실기 보정값(정확)으로 가정.
- 쥔 상태 판정은 엔코더(손 높이)와 그리퍼 손가락 간격만 사용 (특권 정보 없음). 진단용 참값은 ev 에 따로 기록.
"""
from dataclasses import dataclass
import numpy as np
from casil.envs.bimanual_utter import down_rot, HOME_Q


@dataclass
class PickConfig:
    grasp_from_stud: float = 0.37       # 잡는 점 = 스터드 끝에서 다리 축 따라 (매달린 뒤 TCP−스터드 끝 ≈ 이 값 + 0.024, 시뮬 측정)
    z_grasp: float = 0.038              # 잡을 때 TCP 높이 (다리 축 0.020 + 0.018: 손가락 끝이 바닥에 안 닿게, layout_search 와 같음)
    pivot_force: float = 5.0            # N, 들어 올리기·지그 넣기 동안 쥐는 힘 (20 N 이면 30° 에서 멈춤, 3 N 이면 축 방향 미끄러짐)
    lift_z: float = 0.46
    lift_time: float = 3.0
    swing_settle: float = 1.5
    move_time: float = 2.0
    seat_time: float = 2.0
    seat_press: float = 0.010           # 스터드가 지그에 앉은 높이보다 손을 더 내리는 양
    carry_z: float = 0.48
    hang_tol: float = 0.006             # 측정 쥔 길이가 예상 ± 이 값을 벗어나면 정렬 실패로 판정
    open_ctrl: float = 0.035            # 잡기 전 손가락 벌림 (한쪽, m). 다리 반지름 0.02 — 좁힐수록 옆 줄 다리를 안 침
    post_release_lift: float = 0.08     # 시작 시 곧게 들어 올리는 높이 (m)


def _smooth(s):
    return 3 * s * s - 2 * s ** 3


class LegPicker:
    def __init__(self, env, step, arm, ctrl_dt=0.02, cfg: PickConfig | None = None):
        """step(n): 시뮬 n 스텝 진행 (T4 에서는 Lockstep 프록시)."""
        self.env, self.step, self.a, self.dt = env, step, arm, ctrl_dt
        self.cfg = cfg or PickConfig()
        self.n = int(round(ctrl_dt / env.model.opt.timestep))

    def _wait(self, secs):
        self.step(max(1, int(round(secs / self.env.model.opt.timestep))))

    def _cart(self, p0, p1, R, secs, grip):
        """직선 보간 이동. 반환: 마지막 IK (위치 오차 m, 자세 오차 rad)."""
        env, a = self.env, self.a
        n = max(1, int(round(secs / self.dt)))
        pe = re = 0.0
        for i in range(n):
            p = p0 + (p1 - p0) * _smooth((i + 1) / n)
            q, pe, re = env._ik_once(a, p, R, env.q_ref[a] if env.q_ref[a] is not None else env.data.qpos[env.qadr[a]].copy())
            env.set_target(a, q, grip=grip, integrate=True)
            self.step(self.n)
        return pe, re

    def _joint(self, q1, secs, grip):
        env, a = self.env, self.a
        q0 = env.q_ref[a].copy() if env.q_ref[a] is not None else env.data.qpos[env.qadr[a]].copy()
        n = max(1, int(round(secs / self.dt)))
        for i in range(n):
            env.set_target(a, q0 + (q1 - q0) * _smooth((i + 1) / n), grip=grip, integrate=True)
            self.step(self.n)

    def grip_ctrl(self, force):
        u = self.env.u
        return max(0.0, u.leg_r - force / self.env.sc.gripper_kp)

    def run(self, stud_tip_est, axis_est, jig_xy, ev, retreat_xy=None):
        """stud_tip_est: 눕힌 다리 스터드 끝 (xyz, 추정), axis_est: 스터드→윗끝 방향 (수평 단위벡터, 추정).
        retreat_xy: 주어지면 곧게 든 뒤 그 xy 로 직교 이동한 다음에 관절 보간 (세워 둔 다리 옆을 관절 보간으로 지나면 손 몸체가 100 N 으로 밂).
        반환: 측정한 쥔 길이 (TCP − 스터드 끝, m) 또는 실패 시 None. ev 에 단계·진단 기록."""
        env, a, c, sc = self.env, self.a, self.cfg, self.env.sc
        d = np.asarray(axis_est, float)[:2]; d /= np.linalg.norm(d)
        g = np.asarray(stud_tip_est, float)[:2] + d * c.grasp_from_stud
        yaw = np.arctan2(d[0], -d[1])                       # 닫힘축 (cos, sin) ⟂ 다리 축
        R = None
        q_pre = None
        for y in (yaw, yaw + np.pi):                       # 손가락 대칭 → 두 yaw 중 IK 되는 쪽
            Rt = down_rot(y)
            q, pe, re = env.ik(a, np.r_[g, 0.15], Rt, q0=HOME_Q)
            if pe < 2e-3 and re < np.radians(3):
                R, q_pre = Rt, q
                break
        if R is None:
            ev["pick_fail"] = "ik"
            return None
        self.R = R                                          # 운반(T4 supply)에서 같은 손 방향 유지용
        self.tip_offset_hand = None
        open_ = c.open_ctrl
        p_now, R_now = env.tcp_pose(a)
        # 현재 → 곧게 위로 (직교, 현재 손 방향 유지: 다리를 놓은 직후 바로 관절 보간으로 돌면 손가락이 세워 둔 다리를 스침 — scratch t4_pick_trace)
        #  → 잡을 점 위 (관절 보간)
        self._cart(p_now, p_now + [0, 0, c.post_release_lift], R_now, 0.8, open_)
        p_now = env.tcp_pose(a)[0]
        if retreat_xy is not None:
            self._cart(p_now, np.r_[retreat_xy, p_now[2]], R_now, 1.5, open_)
            p_now = env.tcp_pose(a)[0]
        q_up, _, _ = env._ik_once(a, np.r_[p_now[:2], max(p_now[2], 0.25)], R, env.data.qpos[env.qadr[a]].copy())
        self._joint(q_up, 1.0, open_)
        self._joint(q_pre, 1.5, open_)
        self._wait(0.3)
        pe, re = self._cart(np.r_[g, 0.15], np.r_[g, c.z_grasp], R, 1.0, open_)
        self._wait(0.3)
        ev["pick_grasp_ik_err"] = [round(pe * 1e3, 2), round(float(np.degrees(re)), 2)]
        if pe > 3e-3 or re > np.radians(5):
            # 도달 한계(바깥 줄 |y| 0.6, z 0.04)에서 IK 가 손 방향을 포기해 닫힘축이 30–50° 돌아감 → 손가락이 다리 위에 얹히거나 빈손 (scratch pick_dbg2)
            ev["pick_fail"] = "ik_grasp"
            return None
        piv = self.grip_ctrl(c.pivot_force)
        env.set_target(a, env.q_ref[a], grip=piv, integrate=True)
        self._wait(0.8)
        j7 = env.model.jnt_qposadr[env.model.joint(f"{a}/joint7").id]
        gap = ev["pick_finger_gap"] = float(env.data.qpos[j7])
        if gap > env.u.leg_r + 0.003:                        # 손가락이 다리 반지름보다 많이 벌어짐 = 다리 위에 얹힘
            ev["pick_fail"] = "grasp"
            return None
        if gap < piv + (env.u.leg_r - piv) / 2:               # 명령값(빈손)과 다리 반지름(쥠)의 중간 아래 = 빈손
            ev["pick_fail"] = "miss"
            return None
        self._cart(np.r_[g, c.z_grasp], np.r_[g, c.lift_z], R, c.lift_time, piv)
        self._wait(c.swing_settle)
        jig = np.asarray(jig_xy, float)
        self._cart(np.r_[g, c.lift_z], np.r_[jig, c.lift_z], R, c.move_time, piv)
        self._wait(1.0)
        # 지그 안 스터드 끝 높이(설계값): 다리 몸통(반지름 r)이 45° 경사에 닿는 높이 − 스터드 길이
        u = env.u
        z_tip_seat = (sc.jig_t - sc.jig_chamfer) + (u.leg_r - sc.jig_hole_half) - u.stud_len
        hang_nom = c.grasp_from_stud + 0.024
        z_seat = z_tip_seat + hang_nom - c.seat_press
        self._cart(np.r_[jig, c.lift_z], np.r_[jig, z_seat], R, c.seat_time, piv)
        self._wait(0.5)
        env.set_target(a, env.q_ref[a], grip=0.0, integrate=True)
        self._wait(0.5)
        ev["pick_finger_gap_closed"] = float(env.data.qpos[j7])
        if ev["pick_finger_gap_closed"] < env.u.leg_r - 0.006:   # 꽉 쥐었는데 닫혀 버림 = 도중에 놓침 (빈손이면 쥔 길이 측정도 거짓 통과하므로 먼저 검사)
            ev["pick_fail"] = "lost"
            self._cart(env.tcp_pose(a)[0], np.r_[jig, c.carry_z], R, 1.5, 0.035)
            return None
        p_seat, R_seat = env.tcp_pose(a)
        hang = float(p_seat[2] - z_tip_seat)
        ev["pick_hang_m"] = hang
        # 손 좌표계 다리 치우침: 지그에 앉은 다리 축 = 지그 중심(보정값), 손 위치 = 엔코더 → 손가락 패드 폭 방향으로 치우쳐 잡힌 양
        #  (T4 R 먼 구멍 −3.5~−4.4 mm → 넣기 실패; 전문가가 task.info["tip_offset_hand"] 로 보정)
        self.tip_offset_hand = (R_seat.T @ np.r_[jig - p_seat[:2], 0.0])[:2]
        ev["pick_tip_offset_hand_mm"] = np.round(self.tip_offset_hand * 1e3, 2).tolist()
        ev["pick_hang_expected_m"] = hang_nom - c.seat_press
        self._cart(env.tcp_pose(a)[0], np.r_[jig, c.carry_z], R, 1.5, 0.0)
        if abs(hang - (hang_nom - c.seat_press)) > c.hang_tol:
            ev["pick_fail"] = "align"
            return None
        return hang
