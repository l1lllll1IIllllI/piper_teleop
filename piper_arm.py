"""
PiPER 로봇팔 인터페이스 (실시간 교시용)

- 100 Hz 제어 스레드, 관절 속도 제한 (arm_base.StreamingArm)
- follow=True (기본): ModeCtrl 의 MIT 모드 (0xAD) — 펌웨어가 경로를 다시 계획하지 않고 명령 위치를 바로 따라감
  (Milly 의 move_mit 스트리밍과 같은 방식: 이 스레드의 속도 제한 경로가 그대로 로봇 경로)
  follow=False: MOVE J (명령마다 펌웨어가 속도 비율로 경로를 다시 계획 → 지연·뭉개짐, 이전 방식)
- 종료(stop) 시 모터 enable 유지 → 마지막 위치에서 정지 (팔이 떨어지지 않음)
"""

import glob
import os
import time

import numpy as np

import piper_kin as K
from arm_base import StreamingArm


def find_can_by_usb_product(keyword):
    """USB 제품 이름에 keyword 가 들어간 CAN 인터페이스 이름 (예: candleLight → can1), 없으면 None"""

    for net in sorted(glob.glob("/sys/class/net/can*")):
        dev = os.path.realpath(os.path.join(net, "device"))
        for d in (dev, os.path.dirname(dev)):
            try:
                with open(os.path.join(d, "product")) as f:
                    if keyword.lower() in f.read().lower():
                        return os.path.basename(net)
            except OSError:
                pass

    return None


def list_can_by_usb_product(keyword):
    """USB 제품 이름에 keyword 가 들어간 CAN 인터페이스 전부: [(이름, USB 포트 경로)] — USB 포트 경로 순

    USB 포트 경로 (예: 1-2.3:1.0) 는 꽂은 포트가 같으면 재부팅해도 같음 (can0/can1 이름은 꽂힌 순서에 따라 바뀜)
    """

    found = []
    for net in sorted(glob.glob("/sys/class/net/can*")):
        dev = os.path.realpath(os.path.join(net, "device"))
        for d in (dev, os.path.dirname(dev)):
            try:
                with open(os.path.join(d, "product")) as f:
                    if keyword.lower() in f.read().lower():
                        found.append((os.path.basename(net), os.path.basename(dev)))
                        break
            except OSError:
                pass

    return sorted(found, key=lambda x: x[1])


# 양팔 PiPER: 어댑터가 둘 다 candleLight 라 제품 이름으로는 구분 못 함 → USB 포트 경로로 고정 (scripts/check_can.sh 로 확인)
#   2026-11-26 확인: 왼팔 전원만 껐을 때 3-5.4.1 쪽 (can0) 프레임이 끊김. 허브의 다른 포트에 꽂으면 다시 확인할 것
PIPER_USB_PORT = {"left": "3-5.4.1:1.0", "right": "3-5.4.2:1.0"}
PIPER_CAN_USB = "candleLight"


def resolve_piper_cans(sides, requested, usb_ports, keyword, cans=None):
    """
    양팔 PiPER 의 CAN 이름 결정 → {side: can 이름}
    sides: 쓰는 팔 ("left", "right"), requested: {side: "auto" 또는 can 이름}
    usb_ports: {side: USB 포트 경로 또는 ""} — 적어 두면 그 포트의 어댑터를 그 팔로 고정
    auto 이고 포트도 안 적었으면: 어댑터가 하나면 그것, 둘이면 USB 포트 경로 순으로 left, right
    """

    cans = list_can_by_usb_product(keyword) if cans is None else cans
    out = {}
    for side in sides:
        if requested.get(side, "auto") != "auto":
            out[side] = requested[side]
        elif usb_ports.get(side):
            match = [n for n, port in cans if port == usb_ports[side]]
            if not match:
                raise RuntimeError(f"{side} PiPER: USB 포트 {usb_ports[side]} 에 {keyword} 어댑터가 없음 (찾은 것: {cans})")
            out[side] = match[0]

    free = [n for n, _ in cans if n not in out.values()]
    todo = [sd for sd in ("left", "right") if sd in sides and sd not in out]
    if len(todo) == 2 and len(free) < 2:
        raise RuntimeError(f"양팔 PiPER 에는 {keyword} USB-CAN 어댑터가 2개 필요함 (찾은 것: {cans})")
    if len(todo) == 1 and len(free) != 1 and len(sides) == 2:
        raise RuntimeError(f"{todo[0]} PiPER 의 CAN 을 정할 수 없음 → --{todo[0]}-can 으로 지정 (찾은 것: {cans})")
    if len(todo) == 1 and len(free) > 1:
        raise RuntimeError(f"{keyword} 어댑터가 {len(free)}개 → 어느 것이 {todo[0]} 팔인지 --{todo[0]}-can 으로 지정 (찾은 것: {cans})")
    for sd, n in zip(todo, free):
        out[sd] = n
    for sd in todo:
        out.setdefault(sd, "can0")

    if len(set(out.values())) != len(out):
        raise RuntimeError(f"두 팔이 같은 CAN 을 가리킴: {out}")
    return out


class PiperArm(StreamingArm):

    name = "PiPER"
    gripper_col = "gripper_um"

    def __init__(
        self,
        can_name="can0",
        dry_run=False,
        speed_percent=50,
        follow=True,
        max_joint_vel_deg=60.0,
        command_dt=0.01,
        gripper_effort=1000,
        gripper_max_um=70000,
        interp=True,
        name="PiPER",
        confirm_fn="ask",
    ):

        super().__init__(K.JOINT_MIN, K.JOINT_MAX, dry_run, max_joint_vel_deg, command_dt, interp)
        self.name = name
        # 제어 명령을 보내기 전에 부르는 확인 함수 (문구 → bool). 기본은 터미널에서 y 를 받아야 진행
        self.confirm_fn = (lambda msg: input(msg).strip().lower() == "y") if confirm_fn == "ask" else confirm_fn

        self.can_name = can_name
        self.follow = follow
        self.speed_percent = 100 if follow else int(speed_percent)
        self.mit_mode = 0xAD if follow else 0x00
        self.gripper_effort = int(gripper_effort)
        self.gripper_max_um = int(gripper_max_um)

        self.piper = None

    # ========================================================
    # CONNECT / ENABLE (test_piper_connect.py 와 같은 절차)
    # ========================================================

    def connect(self):

        if self.dry_run:
            print(f"[DRY-RUN] {self.name} 에 연결하지 않습니다.")
            return

        from piper_sdk import C_PiperInterface_V2

        print(f"{self.name}: {self.can_name} 연결")
        self.piper = C_PiperInterface_V2(self.can_name)
        self.piper.ConnectPort()
        time.sleep(1.0)

        status = self.piper.GetArmStatus()

        # 여기까지는 조회만 했음. 아래부터 모드 전환과 enable 명령을 보내므로 사람이 먼저 확인
        teaching = status.arm_status.ctrl_mode == 0x02
        print(f"\n=== {self.name} ({self.can_name}) 에 제어 명령을 보내기 전 확인 ===")
        print(f"    현재: 제어 모드 {status.arm_status.ctrl_mode}, 팔 상태 {status.arm_status.arm_status}")
        print("    계속하면 CAN 제어 모드 전환 → 모터 enable 을 보냅니다 (enable 되면 현재 자세에서 힘을 받음).")
        print("    - 팔 주변에 사람과 장애물이 없고, 전원 플러그를 바로 뽑을 수 있는 위치인가")
        print("    - 전원을 끊으면 팔이 떨어지므로 받칠 수 있는가")
        if teaching:
            print("    [주의] Teaching mode 감지: 해제 과정에서 모터를 disable 하므로 팔이 영점(접힌 자세)이 아니면 떨어집니다.")
            print("           매뉴얼: 모드 전환은 영점 자세에서만. 팔을 영점으로 옮기거나 손으로 받친 뒤 진행하세요.")
        if self.confirm_fn is not None and not self.confirm_fn(f"    {self.name} 에 제어 명령을 보낼까요? [y/N] "):
            self.piper.DisconnectPort()
            self.piper = None
            raise RuntimeError(f"{self.name}: 사용자가 연결을 취소함 (로봇에 제어 명령을 보내지 않았음)")

        if teaching:
            print("Teaching mode detected → 해제")
            self.piper.EmergencyStop(0x01)
            time.sleep(1.0)
            self.piper.DisableArm(7)
            time.sleep(1.0)
            self.piper.EmergencyStop(0x02)
            time.sleep(1.0)

        if self.piper.GetArmStatus().arm_status.arm_status == 0x01:
            print("Emergency stop detected → 해제")
            self.piper.EmergencyStop(0x02)
            time.sleep(1.0)

        for _ in range(20):
            self.piper.ModeCtrl(0x01, 0x01, self.speed_percent, self.mit_mode)
            time.sleep(0.1)
            if self.piper.GetArmStatus().arm_status.ctrl_mode == 0x01:
                break
        else:
            raise RuntimeError(f"PiPER CAN control mode 진입 실패 ({self.can_name}: 팔 전원 / CAN 선 확인)")

        # 모터 드라이버 오류 (충돌/과전류/스톨 등) → 확인 후 해제
        faults = self.motor_faults()
        if faults:
            print("\n!!! PiPER 모터 드라이버 오류:")
            for j, flags in faults.items():
                print(f"    {j}: {', '.join(flags)}")
            print("    그리퍼/손목이 로봇 몸체나 작업대에 걸려 있지 않은지 먼저 확인하세요.")
            print("    해제하면 해당 모터가 현재 위치에서 다시 힘을 받습니다 (움직이지 않음).")
            if input("    오류를 해제하고 enable 할까요? [y/N] ").strip().lower() != "y":
                raise RuntimeError("사용자가 오류 해제를 취소함")
            for j in faults:
                self.piper.JointConfig(int(j[1:]), 0x00, 0x00, 500, 0xAE)
                time.sleep(0.1)
            time.sleep(0.5)

        t0 = time.time()
        while not self.piper.EnablePiper():
            if time.time() - t0 > 5.0:
                faults = self.motor_faults()
                detail = "; ".join(f"{j}: {', '.join(f)}" for j, f in faults.items()) or "오류 플래그 없음"
                raise RuntimeError(f"PiPER 모터 enable 실패 (5초 초과) — {detail}")
            time.sleep(0.05)

        # 그리퍼 enable
        self.piper.GripperCtrl(0, self.gripper_effort, 0x01, 0)
        time.sleep(0.2)

        status = self.piper.GetArmStatus()
        if status.arm_status.arm_status != 0x00:
            raise RuntimeError(f"PiPER arm status 가 NORMAL 이 아님: {status.arm_status}")

        print(f"PiPER ready (CAN control, enabled, {'MIT follow' if self.follow else 'MOVE J ' + str(self.speed_percent) + '%'})")

    # ========================================================
    # FEEDBACK
    # ========================================================

    def _read_joints_hw(self):

        if self.piper is None:
            return self.q_cmd

        j = self.piper.GetArmJointMsgs().joint_state

        return np.deg2rad([
            j.joint_1 / 1000.0,
            j.joint_2 / 1000.0,
            j.joint_3 / 1000.0,
            j.joint_4 / 1000.0,
            j.joint_5 / 1000.0,
            j.joint_6 / 1000.0,
        ])

    FAULT_FLAGS = [
        ("collision_status", "collision"),
        ("stall_status", "stall"),
        ("driver_overcurrent", "overcurrent"),
        ("driver_error_status", "driver error"),
        ("driver_overheating", "driver overheat"),
        ("motor_overheating", "motor overheat"),
        ("voltage_too_low", "low voltage"),
    ]

    def motor_faults(self):

        if self.dry_run or self.piper is None:
            return {}

        ls = self.piper.GetArmLowSpdInfoMsgs()
        faults = {}

        for j in range(1, 7):
            foc = getattr(ls, f"motor_{j}").foc_status
            flags = [name for attr, name in self.FAULT_FLAGS if getattr(foc, attr, False)]
            if flags:
                faults[f"J{j}"] = flags

        return faults

    def read_gripper_um(self):

        if self.dry_run or self.piper is None:
            with self._lock:
                return int((self._gripper_ratio or 0.0) * self.gripper_max_um)

        return self.piper.GetArmGripperMsgs().gripper_state.grippers_angle

    def gripper_text(self):

        return f"gripper {self.read_gripper_um() / 1000:.1f} mm"

    def gripper_value(self):

        return self.read_gripper_um()

    # ========================================================
    # COMMAND
    # ========================================================

    def _send(self, q, gripper_ratio):

        cmd = np.round(np.rad2deg(q) * 1000.0).astype(int)
        self.piper.ModeCtrl(0x01, 0x01, self.speed_percent, self.mit_mode)
        self.piper.JointCtrl(*[int(c) for c in cmd])
        if gripper_ratio is not None:
            self.piper.GripperCtrl(int(gripper_ratio * self.gripper_max_um), self.gripper_effort, 0x01, 0)

    def emergency_stop(self):
        """PiPER 비상정지 (모터가 감쇠하며 천천히 내려감). 재시작 시 프로그램 재실행 필요"""

        self._running = False
        if not self.dry_run and self.piper is not None:
            self.piper.EmergencyStop(0x01)
        print(f"!!! {self.name} EMERGENCY STOP 전송")

    def stop(self):
        """명령 전송만 중단. 모터는 enable 상태로 마지막 위치 유지 (팔이 떨어지지 않음)"""

        super().stop()
