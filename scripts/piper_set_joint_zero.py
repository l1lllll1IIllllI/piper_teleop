#!/usr/bin/env python3
"""
PiPER 관절 하나의 영점을 다시 잡는다 (지금 위치 = 0 deg)

    python scripts/piper_set_joint_zero.py can0 6          # 확인만: 지금 그 관절이 몇 도로 읽히는지 (아무것도 보내지 않음)
    python scripts/piper_set_joint_zero.py can0 6 --send   # 관절을 손으로 0 위치에 맞춘 뒤 Enter → 영점 설정

왜: 2026-11-30 새 팔을 교시 입력 팔 (master) 로 쓰니 J6 이 +1.5 ~ −180 deg 로 읽혔다 (정상은 0 을 중심으로 ±120).
    중심이 약 −90 deg 로 밀려 있어, 따라오는 팔의 손목이 90 deg 돌아가고 −120 deg 한계에서 막혔다.

보내는 것 (piper_sdk 공식 예제 demo/V2/piper_set_joint_zero.py 에서 영점 설정 부분만)
    출력 팔 (slave):  DisableArm(관절)  →  [손으로 맞춤, Enter]  →  JointConfig(관절, 0xAE)
    교시 팔 (master): JointConfig(관절, 0xAE)   (모터가 이미 풀려 있으므로 DisableArm 은 보내지 않음)
    공식 예제가 하는 Enable / 0 자세로 이동 / 다시 Enable 은 보내지 않는다 → 이 스크립트로 팔이 스스로 움직이지 않는다.

주의
    - 팔에 저장되는 변경이다. 틀린 위치에서 보내면 그 관절의 각도와 한계가 그만큼 틀어진다 (같은 방법으로 다시 잡을 수 있음).
    - 0x475 는 받는 팔을 지정하지 않는다 → 그 CAN 에 팔이 한 대만 있을 때만 보낸다.
    - 출력 팔은 DisableArm 뒤 그 관절의 힘이 풀린다. J2, J3 처럼 무게를 받는 관절이면 팔을 받치고 한다.
    - 교시 팔 상태에서 이 명령이 받아들여지는지는 이 스크립트를 만들 때 확인하지 못했다.
      보낸 뒤 읽은 값이 0 근처가 아니면 적용되지 않은 것이다 → 출력 팔로 되돌린 뒤 (piper_set_role.py ... slave) 다시 한다.
"""

import argparse
import struct
import sys
import time

import can

FB_IDS = (0x2A5, 0x2A6, 0x2A7)        # 출력 팔이 보내는 관절 각도 (0.001 deg, 두 관절씩)
CTRL_IDS = (0x155, 0x156, 0x157)      # 교시 팔이 보내는 관절 명령 (같은 형식)
STATUS_ID = 0x2A1
WAIT_SEC = 10.0                       # 교시 팔의 프레임을 기다리는 시간
OK_DEG = 2.0                          # 설정 뒤 이 안으로 읽히면 적용된 것으로 봄


def listen(can_name, sec=1.5, wait=0.0):
    """({CAN ID: 초당 프레임 수}, {CAN ID: 마지막 data}) — 받기만 한다

    wait > 0 이면 첫 프레임이 올 때까지 그만큼 기다린 뒤 sec 동안 센다 (교시 팔은 움직일 때만 프레임을 보내므로).
    """

    bus = can.interface.Bus(channel=can_name, interface="socketcan")
    n, last = {}, {}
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
                last[m.arbitration_id] = bytes(m.data)
    finally:
        bus.shutdown()
    return {k: v / sec for k, v in n.items()}, last


def joints_deg(last, ids):

    if any(i not in last for i in ids):
        return None
    return [v / 1000.0 for i in ids for v in struct.unpack(">ii", last[i])]


def look(can_name, wait=0.0):
    """(역할 'slave' / 'master' / None, 관절 각도 6 개 또는 None, 설명)"""

    rate, last = listen(can_name, wait=wait)
    fb, ctrl = rate.get(STATUS_ID, 0.0), rate.get(CTRL_IDS[0], 0.0)
    if fb > 1.0 and ctrl > 1.0:
        return None, None, "피드백과 제어 프레임이 함께 있음 (교시 팔 + 출력 팔이 같이 연결됨). 영점을 잡을 팔만 남기세요."
    if fb > 300.0:
        return None, None, f"피드백 {fb:.0f} Hz → 출력 팔이 두 대 이상. 영점을 잡을 팔만 남기세요."
    if fb > 1.0:
        return "slave", joints_deg(last, FB_IDS), f"출력 팔 한 대 (피드백 {fb:.0f} Hz)"
    if ctrl > 1.0:
        return "master", joints_deg(last, CTRL_IDS), f"교시 팔 한 대 (제어 프레임 {ctrl:.0f} Hz)"
    return None, None, "프레임이 없음 (전원 / CAN 선 확인. 교시 팔은 교시 중일 때만 프레임을 보냄)"


def main():

    ap = argparse.ArgumentParser()
    ap.add_argument("can_name")
    ap.add_argument("joint", type=int, choices=range(1, 7))
    ap.add_argument("--send", action="store_true", help="실제로 영점 설정을 보냄 (없으면 확인만)")
    args = ap.parse_args()
    j = args.joint

    print(f"{args.can_name} 을 듣는 중 (최대 {WAIT_SEC:.0f} 초). 교시 팔이면 지금 팔을 조금 움직이세요 ...")
    role, q, text = look(args.can_name, wait=WAIT_SEC)
    print(f"{args.can_name}: {text}")
    if role is None or q is None:
        sys.exit("[중단] 아무것도 보내지 않았습니다.")
    print("지금 읽히는 각도 J1..J6 (deg): " + "  ".join(f"{v:7.2f}" for v in q))
    print(f"→ J{j} = {q[j - 1]:.2f} deg. 영점을 설정하면 지금 위치가 0 deg 가 됩니다.")

    if not args.send:
        print("확인만 했습니다. 실제로 보내려면 --send 를 붙이세요.")
        return

    from piper_sdk import C_PiperInterface_V2

    piper = C_PiperInterface_V2(args.can_name)
    piper.ConnectPort()
    time.sleep(0.2)

    if role == "slave":
        print(f"\nJ{j} 모터의 힘을 풉니다 (DisableArm). 무게를 받는 관절이면 팔을 받치세요.")
        if input("계속하려면 Enter, 그만두려면 q: ").strip().lower() == "q":
            sys.exit("그만둠. 아무것도 보내지 않았습니다.")
        piper.DisableArm(j)
        time.sleep(0.3)

    print(f"\nJ{j} 를 손으로 0 위치에 맞추세요 (정렬 표시, 또는 0 deg 인 다른 팔과 같은 방향).")
    while True:
        s = input("맞췄으면 Enter (지금 값 다시 보기 = r, 그만두기 = q): ").strip().lower()
        if s == "q":
            sys.exit(f"그만둠. 영점은 바꾸지 않았습니다.{' J' + str(j) + ' 는 힘이 풀린 상태이니 전원을 껐다 켜세요.' if role == 'slave' else ''}")
        _, q, _ = look(args.can_name, wait=WAIT_SEC if role == "master" else 0.0)
        if q is None:
            print("  값을 읽지 못했습니다 (교시 팔은 교시 중일 때만 프레임을 보냅니다). 다시 시도하세요.")
            continue
        print(f"  지금 J{j} = {q[j - 1]:.2f} deg")
        if s != "r":
            break

    piper.JointConfig(j, 0xAE)
    time.sleep(0.5)
    print(f"보냄: J{j} 영점 설정 (JointConfig({j}, 0xAE))")

    if role == "master":
        print("보낸 뒤 값을 읽습니다. 팔을 조금 움직이세요 (J%d 는 그대로 두고) ..." % j)
    _, q, _ = look(args.can_name, wait=WAIT_SEC if role == "master" else 0.0)
    if q is None:
        print("보낸 뒤 값을 읽지 못했습니다. 전원을 껐다 켠 뒤 확인 모드로 다시 읽어 보세요.")
    elif abs(q[j - 1]) < OK_DEG:
        print(f"보낸 뒤 J{j} = {q[j - 1]:.2f} deg → 적용됨. 전원을 껐다 켠 뒤에도 유지되는지 확인 모드로 한 번 더 읽어 보세요.")
    else:
        print(f"보낸 뒤 J{j} = {q[j - 1]:.2f} deg → 0 근처가 아님 (적용되지 않았거나 전원을 다시 넣어야 함).")
        if role == "master":
            print("  교시 팔 상태에서는 안 받는 것일 수 있습니다 → piper_set_role.py 로 slave 로 되돌린 뒤 다시 하세요.")
    if role == "slave":
        print(f"J{j} 모터는 힘이 풀린 상태입니다. 전원을 껐다 켜면 원래대로 돌아옵니다.")


if __name__ == "__main__":
    main()
