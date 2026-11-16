"""장치 백엔드 (2026-11-03, exp006 D). Python 3.8.

- FakePiper: 시험용 가짜 팔 (1차 지연 위치 서보). PC·Xavier 어디서나 하드웨어 없이 실행기·통신을 시험.
- PiperSDKReader: **읽기 전용**. piper_sdk 로 관절·그리퍼·모터 정보를 읽어 rad·m 로 변환한다. 어떤 쓰기 명령도 보내지 않는다
  (EnableArm·MotionCtrl·JointCtrl·GripperCtrl·MasterSlaveConfig 호출 없음). 피드백이 slave 모드에서만 온다는 README 안내가 있으나
  모드 설정도 쓰기 명령이므로 이 코드는 하지 않는다 — 현장에서 사용자가 확인.
- 실제 이동 명령 전송 백엔드는 구현하지 않았다 (지시: 하드웨어 연결 전 명령 미전송, 실이동은 현장 확인 뒤 별도 단계).
  send() 는 모든 백엔드에서 dry_run 기록만 하며, can_command = False.

단위 (piper_sdk piper_interface_v2.py 문서, 2026-11-03 확인):
  관절 피드백 joint_1..6 = 0.001°, 그리퍼 grippers_angle = 0.001 mm, grippers_effort = 0.001 N·m,
  HighSpd effort = '고정 계수로 환산한 토크' 0.001 N/m (문서 표기 그대로 — 단위 표기가 섞여 있어 미확정 ⚠️), current = 0.001 A.
  → effort 는 손목(관절) 쪽 추정값이다. 나사(다리) 체결 토크가 아니다.
속성 이름: GetArmJointMsgs().joint_state.joint_N, GetArmGripperMsgs().gripper_state.grippers_angle 는 문서로 확인.
  GetArmHighSpdInfoMsgs() 의 motor_N.effort 접근 경로는 확인하지 못함 ⚠️ — 실패하면 flags 에 기록하고 effort = None.
  PC 에 piper_sdk 가 없어 이 클래스는 실행해 보지 못했다 (Xavier 현장 확인 항목).
"""
import math
import time
import numpy as np

DEG = math.pi / 180.0


class FakePiper(object):
    """가짜 팔: q ← q + (target − q)·(1 − exp(−dt/τ)), 그리퍼 같은 방식. 시험 전용."""
    name = "fake"
    can_command = False

    def __init__(self, q0=None, tau=0.08, clock=time.monotonic):
        self.q = np.array(q0 if q0 is not None else [0.0, 1.57, -1.3485, 0.0, 0.0, 0.0], float)
        self.g = 0.07
        self.tau, self.clock = tau, clock
        self.target, self.gtarget = None, None
        self.t_last = clock()
        self.sent = []

    def read(self):
        t = self.clock()
        dt = max(0.0, t - self.t_last); self.t_last = t
        if self.target is not None:
            a = 1.0 - math.exp(-dt / self.tau)
            self.q = self.q + (self.target - self.q) * a
            self.g = self.g + (self.gtarget - self.g) * a
        return dict(t_mono=t, q=self.q.tolist(), grip=float(self.g), effort=None, flags=[])

    def simulate_command(self, q_target, grip_target):
        """FakePiper 만: 실행기가 dry-run 으로 낸 목표를 가짜 팔에 적용해 폐루프 시험 (실제 장치 아님)."""
        self.target = np.asarray(q_target, float); self.gtarget = float(grip_target)

    def send(self, q_target, grip_target):
        self.sent.append((q_target, grip_target))


class PiperSDKReader(object):
    """piper_sdk 읽기 전용. Linux + CAN 활성화(piper-can activate can0 1000000) 뒤에만 동작. 쓰기 없음."""
    name = "piper_sdk_readonly"
    can_command = False

    def __init__(self, can_name="can0", interface="v2"):
        import piper_sdk as ps                                   # Xavier 에 오프라인 설치 필요
        cls = {"v2": "C_PiperInterface_V2", "v3": "C_PiperInterface_V3", "v1": "C_PiperInterface"}[interface]
        self.piper = getattr(ps, cls)(can_name)
        self.piper.ConnectPort()
        time.sleep(0.03)                                         # README: 펌웨어 버전은 ConnectPort 후 약 0.025 s 뒤
        self.interface = cls
        try:
            self.firmware = self.piper.GetPiperFirmwareVersion()
        except Exception as e:                                   # 버전 조회 실패는 기록만
            self.firmware = "unavailable: %s" % e
        self.sent = []

    def read(self):
        t = time.monotonic()
        j = self.piper.GetArmJointMsgs().joint_state
        q = [getattr(j, "joint_%d" % i) * 0.001 * DEG for i in range(1, 7)]
        flags = []
        grip = None
        try:
            gm = self.piper.GetArmGripperMsgs().gripper_state
            grip = gm.grippers_angle * 1e-6                       # 0.001 mm → m
        except Exception:
            flags.append("gripper_read_failed")
        effort = None
        try:
            hs = self.piper.GetArmHighSpdInfoMsgs()
            effort = [getattr(hs, "motor_%d" % i).effort for i in range(1, 7)]   # SDK 원값 (단위 미확정)
        except Exception:
            flags.append("highspd_read_failed")
        return dict(t_mono=t, q=q, grip=grip if grip is not None else float("nan"), effort=effort, flags=flags)

    def send(self, q_target, grip_target):
        """실제 전송 없음 — 무엇을 보냈을지(SDK 정수 단위)만 기록."""
        self.sent.append(dict(JointCtrl=[int(round(x / DEG * 1000)) for x in q_target],
                              GripperCtrl_angle=int(round(grip_target * 1e6))))


def sdk_units(q_target, grip_target):
    """명령 미리보기용: rad·m → SDK 정수 단위 (JointCtrl 0.001°, GripperCtrl 0.001 mm)."""
    return dict(JointCtrl=[int(round(x / DEG * 1000)) for x in q_target], GripperCtrl_angle=int(round(grip_target * 1e6)))
