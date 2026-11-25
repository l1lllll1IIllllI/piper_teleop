#!/usr/bin/env bash
# PC 환경 조사 스크립트 (읽기 전용: 아무것도 설치하거나 변경하지 않는다)
# 사용법: bash scripts/check_environment.sh [결과를 저장할 파일]
set -u
OUT="${1:-}"
[ -n "$OUT" ] && exec > >(tee "$OUT") 2>&1

section() { printf '\n===== %s =====\n' "$1"; }
have()    { command -v "$1" >/dev/null 2>&1; }
check()   { if have "$1"; then printf '[OK]      %-12s %s\n' "$1" "$(command -v "$1")"; else printf '[MISSING] %s\n' "$1"; fi; }

section "조사 시각"; date -Iseconds

section "OS / Kernel"
(lsb_release -ds 2>/dev/null || grep PRETTY_NAME /etc/os-release); uname -r

section "CPU / RAM / Disk"
lscpu | grep -E 'Model name|^CPU\(s\)'
free -h | sed -n '1,2p'
df -h / | sed -n '1,2p'

section "GPU / NVIDIA Driver"
if have nvidia-smi; then
  nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv,noheader
else
  echo "[MISSING] nvidia-smi"; lspci 2>/dev/null | grep -iE 'vga|3d'
fi

section "Python"
check python3; python3 --version 2>&1
python3 -c "import ensurepip" 2>/dev/null && echo "[OK]      venv(ensurepip)" || echo "[MISSING] python3-venv"
for t in pip3 uv conda; do check "$t"; done

section "개발 도구"
for t in git gh gcc g++ make cmake ninja curl; do check "$t"; done
if have gh; then gh auth status 2>&1 | grep -E 'Logged in|not logged' | sed 's/account .*/account (생략)/'; fi

section "ROS2"
if [ -d /opt/ros ]; then ls /opt/ros; else echo "[MISSING] /opt/ros 없음"; fi

section "USB 장치"
lsusb 2>/dev/null
echo "-- RGB-D 카메라 후보 (Intel RealSense 8086:0b**, Orbbec 2bc5, Azure Kinect 045e:097*)"
lsusb 2>/dev/null | grep -iE '8086:0b|8086:0a|2bc5:|045e:097|realsense|orbbec' || echo "[NOT FOUND] RGB-D 카메라가 인식되지 않음"
ls /dev/video* 2>/dev/null || echo "[NOT FOUND] /dev/video* 없음"

section "CAN"
for t in candump cansend; do check "$t"; done
CAN_IFS=$(ip -br link show type can 2>/dev/null)
if [ -n "$CAN_IFS" ]; then echo "$CAN_IFS"; ip -details link show type can | grep -E 'can[0-9]|bitrate'
else echo "[NOT FOUND] SocketCAN 인터페이스 없음 (USB-CAN 어댑터 미연결 또는 미인식)"; fi
lsmod | grep -E '^(gs_usb|can|can_raw|can_dev)\b' || echo "[INFO] CAN 커널 모듈이 로드되지 않음"

section "Python 패키지 (현재 python3 기준)"
python3 - <<'EOF'
import importlib
for name in ["numpy","scipy","cv2","mediapipe","torch","onnxruntime","pyrealsense2",
             "pyorbbecsdk","can","piper_sdk","pinocchio","mujoco","matplotlib","pytest"]:
    try:
        m = importlib.import_module(name)
        print(f"[OK]      {name:14s} {getattr(m,'__version__','?')}")
    except Exception as e:
        print(f"[MISSING] {name:14s} ({type(e).__name__})")
EOF

section "권한"
echo "groups: $(id -nG)"
sudo -n true 2>/dev/null && echo "[OK] 비밀번호 없는 sudo" || echo "[INFO] sudo는 비밀번호 필요"
