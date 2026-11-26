#!/usr/bin/env python3
"""
PiPER Read-only Feedback 점검 (로봇을 움직이지 않음)

    ~/teleop_env/bin/python scripts/check_robot_feedback.py can0
    ~/teleop_env/bin/python scripts/check_robot_feedback.py can0 --query      # firmware 판 조회 포함

이 스크립트가 CAN 으로 보내는 것
    기본: 아무것도 보내지 않는다. 팔이 스스로 내보내는 Feedback 프레임만 듣는다.
    --query: 조회 요청 3 종만 보낸다 (관절 최대 속도, 최대 가속도, firmware 판). 설정을 바꾸거나 움직이는 명령이 아니다.
이 스크립트가 절대 호출하지 않는 것
    EnableArm / EnablePiper / DisableArm / ModeCtrl / JointCtrl / EndPoseCtrl / GripperCtrl / EmergencyStop / JointConfig

확인하는 것
    1. Feedback 수신 주기 (Hz)
    2. 제어 모드, 팔 상태, teaching 상태, 오류 플래그
    3. 관절각 (deg) 과 soft limit 여유
    4. 팔이 보고하는 끝단 자세와 우리 FK (piper_kin.fk) 의 차이 → DH 와 firmware 판이 맞는지
    5. Gripper 개폐 값
    6. (--query) firmware 판 → 신형/구형 DH 판단 (S-V1.6-3 이상이면 신형)
"""

import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import piper_kin as K   # noqa: E402


def main():

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("can", help="CAN 인터페이스 이름 (예: can0). scripts/check_can.sh 로 확인")
    ap.add_argument("--seconds", type=float, default=3.0, help="Feedback 을 듣는 시간")
    ap.add_argument("--query", action="store_true", help="조회 요청 프레임 3 종을 보냄 (firmware 판 확인용)")
    args = ap.parse_args()

    from piper_sdk import C_PiperInterface_V2

    piper = C_PiperInterface_V2(args.can)
    piper.ConnectPort(piper_init=False)          # piper_init=False: 연결할 때 조회 프레임도 보내지 않음
    print(f"[{args.can}] 연결. 전송: {'조회 요청 3 종' if args.query else '없음 (듣기만)'}")

    if args.query:
        piper.PiperInit()                        # SearchAllMotorMaxAngleSpd / SearchAllMotorMaxAccLimit / SearchPiperFirmwareVersion

    q_hist, pose_hist = [], []
    t0 = time.time()
    while time.time() - t0 < args.seconds:
        jm, em = piper.GetArmJointMsgs(), piper.GetArmEndPoseMsgs()
        if jm.time_stamp == 0 or em.time_stamp == 0:
            # 첫 프레임이 오기 전에는 값이 0 → 기록하면 "변화 폭" 이 관절각 크기로 잘못 나옴
            time.sleep(0.02)
            continue
        j, e = jm.joint_state, em.end_pose
        q_hist.append([j.joint_1, j.joint_2, j.joint_3, j.joint_4, j.joint_5, j.joint_6])
        pose_hist.append([e.X_axis, e.Y_axis, e.Z_axis, e.RX_axis, e.RY_axis, e.RZ_axis])
        time.sleep(0.02)

    hz_joint = piper.GetArmJointMsgs().Hz
    hz_pose = piper.GetArmEndPoseMsgs().Hz
    hz_status = piper.GetArmStatus().Hz
    print(f"\n1. Feedback 주기: 관절 {hz_joint:.0f} Hz, 끝단 자세 {hz_pose:.0f} Hz, 상태 {hz_status:.0f} Hz")
    if hz_joint < 1.0 or not q_hist:
        print("   [NOT FOUND] 관절 Feedback 이 오지 않음 → 팔 전원, CAN 선, bitrate (1 Mbps), 인터페이스 이름 확인")
        piper.DisconnectPort()
        return 1

    st = piper.GetArmStatus().arm_status
    print(f"2. 제어 모드 {st.ctrl_mode}, 팔 상태 {st.arm_status}, mode_feed {st.mode_feed}, "
          f"teaching {st.teach_status}, motion {st.motion_status}")
    err = {k: v for k, v in vars(st.err_status).items() if v}
    print(f"   오류 플래그: {err if err else '없음'}")
    en = piper.GetArmEnableStatus()
    print(f"   모터 enable 상태 (J1~J6): {en}")
    if any(en):
        print("   [주의] 일부 모터가 enable 상태임. 이 스크립트는 바꾸지 않음")

    q_deg = np.array(q_hist[-1]) / 1000.0
    moved = np.ptp(np.array(q_hist), axis=0) / 1000.0
    print(f"3. 관절각 (deg): {np.round(q_deg, 2)}")
    print(f"   측정 중 변화 폭 (deg): {np.round(moved, 3)}  (팔을 건드리지 않았다면 0 에 가까워야 함)")
    margin = np.minimum(q_deg - K.JOINT_MIN_DEG, K.JOINT_MAX_DEG - q_deg)
    print(f"   soft limit 여유 (deg): {np.round(margin, 1)}" + ("  [주의] 한계 밖" if np.any(margin < 0) else ""))

    pose = np.array(pose_hist[-1]) / 1000.0      # mm, deg
    T = K.fk(np.deg2rad(q_deg))                  # flange (TCP offset 0)
    d_pos = np.linalg.norm(T[:3, 3] * 1000.0 - pose[:3])
    d_rpy = np.abs(K.matrix_to_rpy_deg(T[:3, :3]) - pose[3:])
    d_rpy = np.minimum(d_rpy, 360.0 - d_rpy)
    print(f"4. 팔이 보고한 끝단: xyz {np.round(pose[:3], 2)} mm, rpy {np.round(pose[3:], 2)} deg")
    print(f"   우리 FK (flange):  xyz {np.round(T[:3, 3] * 1000.0, 2)} mm, rpy {np.round(K.matrix_to_rpy_deg(T[:3, :3]), 2)} deg")
    print(f"   차이: 위치 {d_pos:.2f} mm, 자세 최대 {d_rpy.max():.2f} deg")
    if d_pos < 1.0 and d_rpy.max() < 0.5:
        print("   [OK] FK 가 팔의 보고와 일치 (신형 DH)")
    else:
        print("   [확인 필요] 차이가 큼. 가능한 원인: 구형 firmware (joint2/3 offset 약 2 deg 차이), 팔이 보고하는 점이 flange 가 아님, "
              "자세가 pitch ±90 deg 근처 (rpy 표현 문제)")

    g = piper.GetArmGripperMsgs().gripper_state
    print(f"5. Gripper: 개폐 {g.grippers_angle / 1000.0:.2f} mm, effort {g.grippers_effort / 1000.0:.2f} N·m")

    if args.query:
        time.sleep(0.3)
        fw = piper.GetPiperFirmwareVersion()
        print(f"6. firmware: {fw if isinstance(fw, str) else '응답 없음'}")

    piper.DisconnectPort()
    return 0


if __name__ == "__main__":
    sys.exit(main())
