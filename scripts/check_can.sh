#!/usr/bin/env bash
# USB-CAN 어댑터와 SocketCAN 상태 확인 (읽기 전용: 인터페이스를 켜거나 설정을 바꾸지 않는다)
# 출력의 "USB 포트" 값을 teleop.py 의 PIPER_USB_PORT 에 적으면 좌우 팔이 고정된다.
set -u
found=0
for net in /sys/class/net/can*; do
  [ -e "$net" ] || continue
  found=1
  name=$(basename "$net")
  dev=$(readlink -f "$net/device")
  port=$(basename "$dev")
  product=$(cat "$dev/../product" 2>/dev/null || cat "$dev/product" 2>/dev/null || echo "?")
  serial=$(cat "$dev/../serial" 2>/dev/null || echo "?")
  state=$(cat "$net/operstate" 2>/dev/null)
  bitrate=$(ip -details link show "$name" 2>/dev/null | grep -oE 'bitrate [0-9]+' | head -1)
  printf '%-6s USB 포트 %-12s 제품 %-16s serial %-14s 상태 %-6s %s\n' "$name" "$port" "$product" "$serial" "$state" "${bitrate:-bitrate 미설정}"
done
if [ "$found" = 0 ]; then
  echo "[NOT FOUND] CAN 인터페이스 없음. USB-CAN 어댑터 연결과 gs_usb 모듈(lsmod | grep gs_usb)을 확인"
  exit 1
fi
echo
echo "켜는 방법 (sudo 필요, 재부팅/절전 후마다):"
echo "  sudo ip link set <이름> down; sudo ip link set <이름> type can bitrate 1000000; sudo ip link set <이름> up"
if command -v candump >/dev/null; then
  echo "수신 확인 (로봇 전원 ON, 2초간 프레임 수):"
  for net in /sys/class/net/can*; do n=$(basename "$net"); c=$(timeout 2 candump "$n" 2>/dev/null | wc -l); echo "  $n: $c frames"; done
else
  echo "[MISSING] candump (sudo apt install can-utils)"
fi
