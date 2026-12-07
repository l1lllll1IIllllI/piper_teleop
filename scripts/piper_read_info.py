#!/usr/bin/env python3
"""
PiPER 한 대의 펌웨어 버전과 그리퍼 / 교시 손잡이 (示教器) 설정값을 읽는다 — 조회만 한다

    python scripts/piper_read_info.py can0

왜: 2026-11-30 새 교시 팔 (master) 의 그리퍼 명령 (0x159) 이 항상 0 mm 로 나왔다.
    잘 되는 교시 팔과 무엇이 다른지 (펌웨어 버전, 손잡이 행정 설정) 를 값으로 비교하려는 것.

보내는 것 (모두 조회. Enable / 동작 / 설정 변경은 보내지 않는다)
    ConnectPort()                  — SDK 가 연결할 때 스스로 보내는 조회 3 가지 (관절 최대 속도, 최대 가속도, 펌웨어 버전 0x4AF)
    ArmParamEnquiryAndConfig(4)    — 그리퍼 / 교시 손잡이 설정값 조회 (0x477 → 응답 0x47E)
    공식 예제 demo/V2/piper_read_firmware.py, V2_piper_read_gripper_param_feedback.py 와 같은 호출.

주의
    - 조회는 받는 팔을 지정하지 않는다 → 그 CAN 의 모든 팔이 답한다. 어느 팔의 값인지 알려면 한 대만 남기고 실행한다.
    - 교시 팔 (master) 상태에서 조회에 답하는지는 이 스크립트를 만들 때 확인하지 못했다. 답이 없으면 "응답 없음" 으로 나온다.
"""

import argparse
import time

import can

STATUS_ID = 0x2A1
CTRL_ID = 0x155
PARAM_FB_ID = 0x47E


def listen(can_name, sec=1.5):
    """{CAN ID: 초당 프레임 수} — 받기만 한다"""

    bus = can.interface.Bus(channel=can_name, interface="socketcan")
    n = {}
    t0 = time.time()
    try:
        while time.time() - t0 < sec:
            m = bus.recv(0.1)
            if m is not None:
                n[m.arbitration_id] = n.get(m.arbitration_id, 0) + 1
    finally:
        bus.shutdown()
    return {k: v / sec for k, v in n.items()}


def main():

    ap = argparse.ArgumentParser()
    ap.add_argument("can_name")
    args = ap.parse_args()

    rate = listen(args.can_name)
    fb, ctrl = rate.get(STATUS_ID, 0.0), rate.get(CTRL_ID, 0.0)
    print(f"{args.can_name}: 상태 피드백 {fb:.0f} Hz (출력 팔 약 {fb / 200.0:.1f} 대), 교시 팔 제어 프레임 {ctrl:.0f} Hz")
    if fb > 300.0 or (fb > 1.0 and ctrl > 1.0):
        print("  ※ 팔이 두 대 이상 연결되어 있습니다. 아래 값이 어느 팔의 것인지 구분되지 않습니다.")

    from piper_sdk import C_PiperInterface_V2

    piper = C_PiperInterface_V2(args.can_name)
    piper.ConnectPort()                       # 연결하면서 펌웨어 버전 조회를 보냄
    time.sleep(0.5)

    fw = piper.GetPiperFirmwareVersion()
    print("펌웨어 버전: " + (fw if isinstance(fw, str) else "응답 없음"))

    # 응답 프레임 (0x47E) 을 직접 센다 → SDK 의 초기값과 실제 응답을 구분
    bus = can.interface.Bus(channel=args.can_name, interface="socketcan")
    raw = None
    try:
        t0 = time.time()
        while time.time() - t0 < 1.5 and raw is None:
            piper.ArmParamEnquiryAndConfig(4)
            t1 = time.time()
            while time.time() - t1 < 0.1:
                m = bus.recv(0.05)
                if m is not None and m.arbitration_id == PARAM_FB_ID:
                    raw = bytes(m.data)
                    break
    finally:
        bus.shutdown()

    if raw is None:
        print("그리퍼 / 교시 손잡이 설정: 응답 없음")
    else:
        print(f"그리퍼 / 교시 손잡이 설정 (0x47E = {raw.hex()})")
        print(f"  행정 비율 (teaching_range_per): {raw[0]} %   ← 교시 손잡이 → 출력 팔 그리퍼 비율, 100 ~ 200")
        print(f"  최대 행정 (max_range_config):   {raw[1]} mm  ← 70 = 작은 그리퍼, 100 = 큰 그리퍼, 0 = 무효")
        print(f"  손잡이 마찰 (teaching_friction): {raw[2]}     ← 1 ~ 10 (펌웨어 V1.5-8 이후)")


if __name__ == "__main__":
    main()
