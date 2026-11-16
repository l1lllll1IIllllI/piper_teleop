"""원본 arm_base.StreamingArm 을 상속한 시뮬 Piper 팔 — 원본 PiperArm 의 _send / _read_joints_hw 자리를 MuJoCo 로.

두 가지 시간 모드
- 실시간 (start()): 원본 StreamingArm._loop 스레드를 그대로 쓴다 (벽시계 100 Hz, 관절 속도 제한, 모든 관절 같은 비율 감속).
- 시뮬 시간 (start_sim_time() + tick()): 데이터 생성·평가용. tick() 은 원본 _loop 한 바퀴의 계산(아래 주석의 줄)을 그대로 옮긴 것.
  두 모드가 같은 명령 수열을 내는지는 tests/test_teleop_sim.py 에서 확인.
"""
from __future__ import annotations

import numpy as np

from casil.teleop_sim.upstream import load

_up = load()
StreamingArm = _up.arm_base.StreamingArm


class MujocoPiperArm(StreamingArm):
    name = "PiPER-sim"
    gripper_col = "gripper_um"

    def __init__(self, sim, arm, kin, max_joint_vel_deg=60.0, command_dt=0.01, gripper_max_um=70000):
        super().__init__(kin.JOINT_MIN, kin.JOINT_MAX, dry_run=False, max_joint_vel_deg=max_joint_vel_deg, command_dt=command_dt)
        self.sim, self.a = sim, arm
        self.gripper_max_um = gripper_max_um
        self.sent = 0
        self.cmd_filter = None      # 선택: 명령 필터 (cbf_filter.CbfCommandFilter). None = 원본과 같은 계산. 이 클래스에서는 시뮬 시간 tick() 에만 적용 (실시간은 rt_hooks.HookedMujocoPiperArm)
        self.send_comp = None       # 선택: 보내는 값 보정 (servo_comp.EncoderCompensator). None = q_cmd 를 그대로 보냄. 위와 같음

    # ---- 원본 PiperArm 과 같은 자리
    def connect(self):
        return None

    def _read_joints_hw(self):
        return self.sim.q(self.a)

    def _send(self, q, gripper_ratio):
        self.sim.set_cmd(self.a, q, gripper_ratio)
        self.sent += 1

    def gripper_value(self):
        return int(self.sim.gripper_opening(self.a) * self.gripper_max_um)

    def gripper_text(self):
        return f"gripper {self.gripper_value() / 1000:.1f} mm"

    # ---- 시뮬 시간 모드
    def start_sim_time(self, initial_q=None):
        q0 = self.read_joints() if initial_q is None else np.asarray(initial_q, float)
        with self._lock:
            self._q_cmd = q0.copy()
            self._q_target = q0.copy()
        self._running = False

    def tick(self):
        """원본 StreamingArm._loop 의 한 주기 (sleep 제외)."""
        with self._lock:
            step = self._max_vel * self.command_dt                      # 원본: step = self._max_vel * self.command_dt
            dq = self._q_target - self._q_cmd                           #       dq = self._q_target - self._q_cmd
            m = np.max(np.abs(dq))                                      #       m = np.max(np.abs(dq))
            if m > step:                                                #       if m > step: dq *= step / m
                dq *= step / m
            if self.cmd_filter is not None:                             # (원본에 없음) 속도 제한된 dq 를 필터가 고침
                dq = self.cmd_filter(self._q_cmd, dq, self.sim.q(self.a), step, self.sim.time)
            self._q_cmd = self._q_cmd + dq                              #       self._q_cmd = self._q_cmd + dq
            q = self._q_cmd.copy()
            grip = self._gripper_ratio
        if self.send_comp is not None:                                  # (원본에 없음) 서보로 보내는 값만 보정 — q_cmd 는 그대로
            q = self.send_comp(q, self.sim.q(self.a))
        self._send(q, grip)                                           #       if not self.dry_run: self._send(q, grip)
