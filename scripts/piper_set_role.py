#!/usr/bin/env python3
"""
PiPER 한 대의 역할을 바꾼다: master (교시 입력 팔, 0xFA) / slave (동작 출력 팔, 0xFC)

    python scripts/piper_set_role.py can0 master          # 확인만 (아무것도 보내지 않음)
    python scripts/piper_set_role.py can0 master --send   # 실제로 보냄

보내는 것: piper_sdk 공식 예제 (demo/V2/piper_set_master.py, piper_set_slave.py) 와 같은
    MasterSlaveConfig(0xFA 또는 0xFC, 0, 0, 0)   — CAN ID 0x470 한 프레임. Enable / 동작 명령은 보내지 않는다.

주의
    - 0x470 은 받는 팔을 지정하지 않는다 → 그 CAN 에 연결된 모든 팔의 역할이 바뀐다.
      그래서 보내기 전에 버스를 듣고, 팔이 정확히 한 대일 때만 보낸다 (상태 피드백 0x2A1 이 약 200 Hz = 한 대).
    - 역할은 팔에 저장되는 설정으로 보인다 (SDK 주석 기준. 전원을 껐다 켠 뒤에도 유지되는지는 이 스크립트로 확인하지 않음).
    - master 로 바꾼 팔은 teleop.py 로 제어할 수 없다. 되돌리려면 같은 방법으로 slave 를 보낸다.
    - master 팔은 손으로 움직이는 팔이다. 힘이 풀려 내려올 수 있으니 팔을 받친 상태에서 보낸다.
"""

import argparse
import sys
import time

import can

STATUS_ID = 0x2A1                 # 팔 상태 피드백 (한 대당 약 200 Hz)
CTRL_IDS = (0x151, 0x155, 0x156, 0x157)   # master 팔 또는 PC 가 보내는 제어 프레임
ROLE = {"master": 0xFA, "slave": 0xFC}
WAIT_SEC = 10.0                   # master 팔의 프레임을 기다리는 시간


def listen(can_name, sec=2.0, wait=0.0):
    """{CAN ID: 초당 프레임 수} — 받기만 한다. wait > 0 이면 첫 프레임을 그만큼 기다린 뒤 sec 동안 센다"""

    bus = can.interface.Bus(channel=can_name, interface="socketcan")
    n = {}
    t0, t_first = time.time(), None
    try:
        while True:
            now = time.time()
            if t_first is None and now - t0 > max(wait, sec):
                break
            if t_first is not None and now - t_first > sec:
                break
            m = bus.recv(0.1)
            if m is not None:
                if t_first is None:
                    t_first = time.time()
                n[m.arbitration_id] = n.get(m.arbitration_id, 0) + 1
    finally:
        bus.shutdown()
    return {k: v / sec for k, v in n.items()}


def describe(rate):

    n_arm = rate.get(STATUS_ID, 0.0) / 200.0
    ctrl = sum(rate.get(i, 0.0) for i in CTRL_IDS)
    return n_arm, ctrl


def main():

    ap = argparse.ArgumentParser()
    ap.add_argument("can_name")
    ap.add_argument("role", choices=list(ROLE))
    ap.add_argument("--send", action="store_true", help="실제로 설정 프레임을 보냄 (없으면 확인만)")
    args = ap.parse_args()

    rate = listen(args.can_name)
    n_arm, ctrl = describe(rate)
    print(f"{args.can_name}: 상태 피드백 0x2A1 {rate.get(STATUS_ID, 0.0):.0f} Hz (팔 약 {n_arm:.1f} 대), 제어 프레임 {ctrl:.0f} Hz")

    if args.role == "slave" and n_arm < 0.05:
        # master 팔은 피드백을 보내지 않고, 움직일 때만 제어 프레임을 보낸다 → 그 프레임으로 팔이 있는지 확인
        if ctrl <= 1.0:
            print(f"피드백이 없습니다. master 팔을 slave 로 되돌리는 것이면 지금 팔을 조금 움직이세요 (최대 {WAIT_SEC:.0f} 초) ...")
            rate = listen(args.can_name, wait=WAIT_SEC)
            n_arm, ctrl = describe(rate)
        if n_arm > 0.05 or ctrl <= 1.0:
            sys.exit("[중단] master 팔의 제어 프레임만 있는 상태가 아닙니다 (프레임 없음, 또는 다른 팔의 피드백이 있음). 아무것도 보내지 않았습니다.")
        print(f"master 팔 한 대로 봄 (피드백 없음, 제어 프레임 {ctrl:.0f} Hz)")
    else:
        if not 0.8 < n_arm < 1.2:
            sys.exit(f"[중단] 이 CAN 에 피드백을 보내는 팔이 한 대가 아닙니다 (약 {n_arm:.1f} 대). "
                     "역할을 바꿀 팔만 남기고 나머지는 CAN 선을 빼거나 전원을 끈 뒤 다시 실행하세요.")
        if ctrl > 1.0:
            sys.exit("[중단] 이 CAN 에 제어 프레임을 보내는 장치가 있습니다 (master 팔 또는 실행 중인 프로그램). 먼저 분리하세요.")

    if not args.send:
        print(f"확인만 했습니다. 실제로 보내려면 --send 를 붙이세요 → MasterSlaveConfig(0x{ROLE[args.role]:02X}, 0, 0, 0)")
        return

    from piper_sdk import C_PiperInterface_V2

    piper = C_PiperInterface_V2(args.can_name)
    piper.ConnectPort()
    time.sleep(0.2)
    piper.MasterSlaveConfig(ROLE[args.role], 0, 0, 0)
    time.sleep(0.5)
    print(f"보냄: {args.can_name} ← {args.role} (0x{ROLE[args.role]:02X})")

    rate = listen(args.can_name)
    n_arm, ctrl = describe(rate)
    if args.role == "master":
        note = "제어 프레임이 나옴 → master 로 동작 중" if ctrl > 1.0 else "제어 프레임 없음 — 전원을 껐다 켜야 적용될 수 있음"
    else:
        note = "피드백이 나옴 → slave 로 동작 중" if n_arm > 0.8 else "피드백 없음 — 전원을 껐다 켜야 적용될 수 있음"
    print(f"보낸 뒤: 상태 피드백 0x2A1 {rate.get(STATUS_ID, 0.0):.0f} Hz, 제어 프레임 {ctrl:.0f} Hz ({note})")

if __name__ == "__main__":
    main()
