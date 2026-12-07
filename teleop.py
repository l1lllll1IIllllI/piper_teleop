"""
사람 양손 동작 → 양팔 로봇 실시간 교시 (RealSense D435i + MediaPipe)
    왼손  → 왼팔  PiPER (piper_sdk, candleLight CAN)
    오른손 → 오른팔 PiPER (piper_sdk, candleLight CAN — 팔마다 USB-CAN 어댑터 하나)
    (이전 구성 = 오른팔 Milly: --right-robot milly)

실행 예)
    # 1) 로봇 없이 화면/매핑만 확인
    ~/teleop_env/bin/python teleop.py --dry-run

    # 2) 실제 로봇 (CAN 두 개 모두 1 Mbps 로 켠 뒤)
    ~/teleop_env/bin/python teleop.py

    # 로봇 없이 MuJoCo 화면으로: --sim   (카메라만 필요)
    # 카메라도 없이 가짜 손 궤적으로: --demo
    # 한쪽만: --arms left / --arms right   (처음엔 한 팔씩, 어느 CAN 이 어느 팔인지 확인)

키
    SPACE : 양팔 추종 시작/정지 (클러치) — 시작 순간의 손 ↔ 로봇 자세를 기준으로 "상대 이동"
    1 / 2 : 왼팔 / 오른팔만 추종 시작/정지
    r     : READY 자세로 천천히 이동 (추종 정지 상태인 팔만)
    z     : ZERO(접힘) 자세로 천천히 이동 (추종 정지 상태인 팔만)
    g     : 그리퍼 추종 ON/OFF (OFF 이면 현재 그리퍼 유지)
    o     : 손 회전 추종 모드 전환 twist(비틀기만, 기본) → arm(아래팔 방향으로 접근 축 + 비틀기) → yaw → full → off → wrist
    t     : 비틀기 boost ON/OFF (x1.5 + 50° 이상 비튼 채로 있으면 계속 회전 — 나사 돌리기용, 기본 OFF)
    m     : 위치 매핑 전환 camera(카메라 기준 상대) → shoulder(어깨 기준 상대) → absolute(어깨 기준 절대)
    k     : 보정 (추종 정지 상태에서) — 양 어깨 선으로 정면 방향 보정 + [absolute] 팔 길이로 scale, 지금 손 자세 = 지금 툴 자세
    b     : 그리퍼 binary(열림/닫힘) ↔ proportional 전환
    p     : 정밀 모드 ON/OFF — 위치 스케일 × PRECISION_SCALE (기준 재설정 → 로봇은 그 자리, 같은 손 위치 = 같은 로봇 위치)
    a     : 속도 적응 스케일 ON/OFF (기본 OFF: 손을 왕복하면 로봇이 제자리로 돌아오지 않음)
    f     : 상대 정밀 모드 ON/OFF (양팔) — 두 손이 같이 움직인 양은 그대로, 두 손 사이가 변한 양만 × REL_SCALE
    l     : 강체 연결 ON/OFF (양팔) — 두 TCP 의 상대 자세를 지금 값으로 고정, 왼손이 한 쌍을 통째로 움직임 (오른손은 그리퍼만)
    d     : 손바닥 depth 방식 region(기본) → plane(평면 교점) → patch (화면 jitter 비교용)
    [ / ] : 위치 스케일 감소/증가 (정밀 조립 시 작게)
    c     : CSV 기록 시작/정지 (teleop_logs/, 팔마다 파일 하나)
    v     : RGB-D 원본 기록 시작/정지 (teleop_logs/rgbd_<시각>/) — replay_rgbd.py 로 카메라 없이 다시 처리
    x     : 비상정지 (양팔)
    q/ESC : 종료 — PiPER 는 마지막 위치 유지 (Milly 를 쓰면 SDK shutdown: 10초 동안 감쇠 → 팔을 받치거나 먼저 z)
"""

import argparse
import collections
import csv
import os
import subprocess
import time
from dataclasses import dataclass, field

import cv2
import numpy as np

import collision
import ghost
import sim_view
import milly_kin
from rgbd_io import ReplaySource, RgbdRecorder
import demo_recorder
import piper_kin
from human_tracker import HumanTracker
from milly_arm import MillyArm
from piper_arm import PIPER_USB_PORT, PiperArm, find_can_by_usb_product, resolve_piper_cans


# ============================================================
# SETTINGS
# ============================================================

PIPER_CAN = "auto"                # auto: USB 제품 이름이 candleLight 인 CAN (재부팅/절전 후 can0/can1 이름이 바뀌어도 찾음)
PIPER_CAN_USB = "candleLight"
# 양팔 PiPER: 어댑터가 둘 다 candleLight 라 제품 이름으로는 구분 못 함 → USB 포트 경로로 고정
#   scripts/check_can.sh 로 확인한 값 (예: "1-2:1.0") 을 적어 둠. 비워 두면 USB 포트 경로 순으로 left, right
#   값은 piper_arm.PIPER_USB_PORT 한 곳에 둔다 (정책 실행기 run_policy.py 와 같이 씀)
MILLY_PRODUCT_ID = "MILLY_Z4D7"   # 팔에 각인된 ID (motomind-milly-robots 로 확인) — 또는 --milly-id
MILLY_CAN_USB = "usctocan"

# 사람 손 → 로봇
SIDE_ROBOT = {"left": "piper", "right": "piper"}     # 오른팔 Milly: --right-robot milly

# 로봇 속도
ROBOT_SPEED_PERCENT = 50          # PiPER 펌웨어 속도 비율 (ModeCtrl, movej 방식일 때)
PIPER_CTRL = "follow"             # follow: 펌웨어 MIT 고속 추종 (Milly 처럼 명령 위치를 바로 따라감)
                                  # movej: MOVE J (명령마다 펌웨어가 경로를 다시 계획 → 지연, 이전 방식)
MAX_JOINT_VEL_DEG = 60.0          # 추종 중 관절 최대 속도 (deg/s)
SLOW_MOVE_VEL_DEG = 20.0          # r / z 자세 이동 속도 (deg/s)

# Cartesian 매핑
POS_SCALE = 1.0                   # 사람 손 이동량 × POS_SCALE = 로봇 TCP 이동량
MAPPING = "camera"                # camera:   카메라 기준 손바닥 이동량 (클러치 상대 이동)
                                  # shoulder: 어깨 기준 손 위치 (손바닥 - 어깨) 이동량 → 몸이 흔들리거나 기울어도 로봇은 그대로
                                  # absolute: 사람 어깨 = 로봇 base 원점 (ABS_ORIGIN), 로봇 TCP = 원점 + (손바닥 - 어깨) × scale
                                  #           손이 어깨보다 위면 z > 0, 아래면 z < 0 / 앞이면 x > 0 / 왼쪽이면 y > 0
                                  #           같은 손 위치 = 항상 같은 로봇 위치 (클러치해도 안 바뀜, 속도 적응 스케일 없음)
                                  #           손 방향도 k (또는 첫 시작) 때의 손 자세 ↔ 툴 자세로 고정 대응
MAPPINGS = ["camera", "shoulder", "absolute"]
ABS_ORIGIN = np.array([0.0, 0.0, 0.30])  # [absolute] 사람 어깨에 대응하는 로봇 base 좌표 (m) — --abs-origin-z 로 높이 변경
                                         #   z 0.3: 사람은 보통 어깨보다 20~30 cm 아래에서 작업 → 로봇 작업 높이 0~0.1 m
ABS_AUTO_SCALE = True             # [absolute] scale = 로봇 도달 거리 (J2 축 → 그리퍼 끝) / 사람 팔 길이 (어깨 → 손바닥), × --pos-scale
ABS_SCALE_RANGE = (0.5, 1.5)
ABS_BLEND_SEC = 3.0               # [absolute] 시작/기준 재설정 때 로봇 ↔ 대응 자세 차이를 이 시간 동안 천천히 없앰
ROT_SCALE = 1.0

# 속도 적응 스케일 (PRISM 방식): 손이 느리면 작게, 빠르면 크게 → 멀리는 빠르게, 가까이선 정밀하게
#   로봇 이동 = Σ (프레임별 손 이동 × gain),  gain = POS_SCALE × interp(손 속도, [V_SLOW, V_FAST], [G_MIN, 1])
#   경로 의존: 빠르게 내밀고 느리게 되돌리면 로봇이 출발점으로 돌아오지 않음 (20 cm 왕복에 약 12 cm) → 기본 OFF, 정밀 모드(p)를 사용
ADAPTIVE_GAIN = False
# 정밀 모드 (p 키): 로봇 이동 = 기준 + (손 − 기준 손) × POS_SCALE × PRECISION_SCALE. 전환할 때 기준을 다시 잡음 (Vuong et al. 2021 의 dynamic motion scaling)
PRECISION_SCALE = 0.2
# 상대 정밀 모드 (f 키, 양팔): 손 이동을 공통 성분 c = (ΔL + ΔR)/2 와 차이 성분 d = (ΔR − ΔL)/2 로 나눠
#   로봇 왼팔 = s·c − s·REL_SCALE·d,  오른팔 = s·c + s·REL_SCALE·d   (s = 위치 스케일)
#   → 두 부품을 같이 옮기는 동작은 그대로, 서로 맞추는 동작만 정밀하게
REL_SCALE = 0.2
# 강체 연결 (l 키, 양팔): 오른팔 목표 = 왼팔 목표 · (연결 순간의 상대 자세). 한쪽이라도 갈 수 없으면 둘 다 멈춤
LOCK_MAX_POS_ERR_M = 0.001        # 따라가는 팔의 IK 오차가 이보다 크면 그 목표는 둘 다 버림
LOCK_MAX_ROT_ERR_DEG = 0.5
ADAPTIVE_V_SLOW = 0.03            # m/s 이하 → 최소 gain (정밀)
ADAPTIVE_V_FAST = 0.20            # m/s 이상 → gain 1 (그대로)
ADAPTIVE_G_MIN = 0.4               # 기록 분석: 0.25 면 추종 시간 절반 이상이 최소 gain → 손을 너무 크게 움직여야 함
ADAPTIVE_SPEED_WINDOW = 0.15      # 손 속도 계산 구간 (s) — 프레임 단위 떨림이 속도로 잡히지 않게
# 손 회전 추종
#   wrist: 손목 비틀기 → 툴 비틀기 (J6), 손목 꺾기 → 툴 위아래, 손목 좌우 → 툴 좌우
#          꺾기/좌우는 아래팔 기준 손 각도 → 팔을 옮길 때 저절로 같이 돌아가는 손 방향은 빠짐
#   twist: 비틀기만 (이전 wrist 기본) | yaw: base 수직축 회전만 | off: 툴 방향 고정
#   arm  : 접근 축 (Gripper 가 향하는 방향) 은 아래팔 방향을 따르고, 축 둘레 회전은 손 비틀기를 따름.
#          손바닥 방향 추정은 자주 튀고 (실측 85 초에 219 번) 멈춘 손에서도 8 deg 흔들리지만 아래팔은 0.9 deg 였음
#   full : 손 회전 3자유도 전부. 툴 회전 = 기준 대비 손 회전 (같은 축, 같은 각). deadband 와 방위각 따라가기를 쓰지 않음
ROT_MODE = "twist"                # 기본 = 이전과 같은 비틀기만 (꺾기/좌우는 o 로 wrist)
ROT_DEADBAND_DEG = 3.0            # 이보다 작은 손 회전은 무시 (손 추정 떨림 → 손목 관절 비틀림 방지)
ARM_DIR_GAIN = 1.5                # [arm] 아래팔이 기준에서 기운 각 × 이 값 = 툴 축이 기우는 각 (팔을 30 deg 내리면 툴은 45 deg)
ARM_DIR_MAX_RATE_DEG_S = 120.0    # [arm] 툴 축이 도는 속도 한계 (신호가 튀거나 출처가 바뀔 때 휙 돌지 않게)
ARM_SNAP_DEG = 8.0                # [arm] 툴 축이 수직 아래 / 수평에서 이 각 안이면 정확히 그 방향으로 (그 밖 8 deg 에 걸쳐 원래 각으로 복귀)
# [pitch] 손가락 방향이 위아래로 기운 만큼 툴 축의 숙임 각을 바꾼다 (+ 비틀기). 좌우 방향 (yaw) 은 TCP 위치를 따라감
#   숙임 각은 수평 (0 deg) ~ 수직 (90 deg) 사이로 제한 → 손을 충분히 숙이거나 들면 정확히 수직 / 수평에서 멈춘다
#   (2026-11-28: 툴 방향을 시작 자세로 고정하면 "집을 때의 각도" 와 "끼울 때의 각도" 를 같이 낼 수 없었음)
PITCH_GAIN = 1.5                  # 손 숙임 변화 × 이 값 = 툴 숙임 변화 (손 30 deg → 툴 45 deg)
PITCH_DEADBAND_DEG = 5.0          # 이보다 작은 손 숙임 변화는 무시
PITCH_MAX_RATE_DEG_S = 60.0       # 툴 숙임이 바뀌는 속도 한계
PITCH_RANGE_DEG = (0.0, 90.0)     # 툴 숙임 범위 (수평 ~ 수직)
TOOL_TILT_WARN_DEG = 6.0          # 로봇이 낼 수 있는 툴 방향이 목표와 이보다 다르면 화면에 알림
ROT_DEADBAND_FULL_DEG = 0.0       # [full] deadband (--rot-deadband). 0 = 작은 회전도 그대로 전달, 떨림은 SO(3) 필터에 맡김
FOLLOW_AZIMUTH_FULL = False       # [full] 에서는 끔: 켜면 손을 옆으로 옮기기만 해도 툴이 돌아 손 회전과 1:1 대응이 깨짐
# 비틀기: 사람 손목은 ±60~80° 정도라 부족 → 배율 + 한계 근처에서 계속 회전 (위치 + 속도 혼합)
TWIST_BOOST = True                # 그리퍼를 닫은 채 손을 크게 비틀고 있으면 툴이 계속 돌아감 (나사·뚜껑). t 키로 끔 (끄면 1:1 만)
TWIST_BOOST_GAIN = 1.0            # 사람 비틀기 × 배율 = 툴 비틀기 (1.0: 평소 비틀기 느낌은 그대로)
TWIST_RATE_START_DEG = 50.0       # 기준에서 이 이상 비튼 채로 있으면 툴이 계속 돌아감
TWIST_RATE_FULL_DEG = 80.0        # 이만큼 비틀면 최대 속도
TWIST_RATE_MAX_DEG_S = 60.0       # 계속 회전 최대 속도 (툴 deg/s) — 손을 가운데로 돌리면 멈춤, 돌아간 만큼은 유지

# 자동 다시 잡기 (ratchet): 닫은 그리퍼로 계속 돌리다 J6 한계에 닿으면 로봇이 스스로 열기 → J6 되감기 → 닫기 → 이어서 돌림
#   사람은 손을 비튼 채 있기만 하면 된다. 발동 조건은 "그리퍼 닫힘 + J6 한계 + 같은 방향 회전 요구" 뿐이고 물체를 가정하지 않는다
#   되감는 동안 J1~J5 는 그 자리에 고정 (사람 손이 흔들려도 툴 축이 물체에서 벗어나지 않게)
AUTO_REGRASP = True               # --no-auto-regrasp 로 끔
REGRASP_STROKE_DEG = 150.0        # 한 번에 되감는 각 (J6 범위 안에서 가능한 만큼). 시뮬레이션의 scripted 조립은 160 deg stroke 를 씀
REGRASP_VEL_DEG = 90.0            # 되감기 속도 (deg/s)
REGRASP_OPEN_SEC = 0.7            # 그리퍼가 열리기를 기다리는 시간. 실제 PiPER 그리퍼 속도로 확인 필요 (HARDWARE_PENDING)
REGRASP_CLOSE_SEC = 0.7
# 다 조여짐: 닫은 채 돌리는 중 J6 이 명령을 TIGHT_ERR_DEG 넘게 못 따라가는 상태가 TIGHT_SEC 지속 → 더 돌리지 않음 (손을 가운데로 돌리면 해제)
TIGHT_ERR_DEG = 8.0
TIGHT_SEC = 0.4

# 닿으면 물러지기 (yield): 그리퍼를 닫고 있을 때 관절이 명령을 못 따라가면 (= 무언가가 밀고 있음) 그 관절의 명령을 밀리는 쪽으로 조금씩 옮긴다
#   쥔 부품이 상대 부품에 끼워진 상태에서 두 축이 어긋나 있으면 그 힘이 손목 관절의 오차로 나타난다 → 손목이 스스로 축을 따라간다
#   (2026-11-27: 상판을 사람이 왼손으로 잡고 각도를 맞춰 줘야 겨우 조여졌음. 사람 손이 하던 "버티면서 따라가기" 를 로봇 쪽에 넣는 것)
#   물체를 가정하지 않는다. 발동 조건은 "그리퍼 닫힘 + 관절 오차" 뿐. J6 (툴 축 회전) 은 제외: 나사 저항은 조여짐 판정이 본다
YIELD = True                      # --no-yield 로 끔
YIELD_GAIN = 1.5                  # 오차 (deadband 초과분) 1 deg 당 명령을 옮기는 속도 (deg/s)
YIELD_DEADBAND_DEG = 2.0          # 이보다 작은 오차는 무시 (중력 처짐, 추종 지연)
YIELD_MAX_DEG = np.array([4.0, 4.0, 4.0, 12.0, 12.0, 0.0])   # 관절별 최대로 물러나는 양. 손목 (J4, J5) 을 크게
YIELD_RELAX_SEC = 1.5             # 그리퍼를 열면 이 시간 상수로 원래 명령으로 돌아감
YIELD_MOVING_DEG = 3.0            # 명령이 목표를 이만큼 넘게 쫓아가는 중인 관절은 "이동 중 지연" 으로 보고 건너뜀
# 꺾기 / 좌우 (아래팔 기준)
FLEX_GAIN = 1.0                   # 꺾기 (손바닥 쪽/손등 쪽, 사람 ±60°)
DEV_GAIN = 1.5                    # 좌우 (엄지 쪽/새끼 쪽, 사람 범위가 -25 ~ +35° 로 좁음)
WRIST_ANG_DEADBAND_DEG = 5.0      # 아래팔 방향 추정 떨림 (Pose) 이 손보다 커서 비틀기보다 크게
WRIST_ANG_HOLD_SPEED = 0.25       # 손이 이보다 빠르게 이동 중이면 꺾기/좌우 갱신 안 함 (이동 중 Pose 지연)
WRIST_ANG_MAX_RATE_DEG_S = 90.0   # 꺾기/좌우 명령 변화 속도 한계 (추정이 튀거나 갱신이 재개될 때 툴이 휙 돌지 않게)
FOLLOW_AZIMUTH = True             # TCP 가 좌우로 돌아가면 툴 방향도 같이 돌림 (J1 만 돌고 J4/J6 비틀림 없음)
IK_REFINE = True                  # rest 항이 만든 TCP 오차를 rest 없는 IK 로 한 번 더 풀어 없앰 (False = 이전 동작)
IK_REST_WEIGHT = np.array([0.0, 0.0, 0.0, 0.05, 0.0, 0.0])   # J4 를 0 쪽으로 약하게 (손목 특이점에서 J4/J6 꼬임 방지)
WORKSPACE_MIN = np.array([0.10, -0.40, 0.05])   # TCP 허용 범위 (각 로봇 base frame, m). z=0 은 로봇 base 바닥면
#   z 최소값 = 그리퍼 끝이 내려갈 수 있는 최저 높이 (--table-z 로 변경). 부품이 base 와 같은 면에 있으면 0.01 정도,
#   단 로봇별 tcp_offset 이 실제 그리퍼 길이와 맞아야 함 (길이가 더 길면 그만큼 바닥에 부딪힘)
WORKSPACE_MAX = np.array([0.55, 0.40, 0.55])
SIM_BASE_SEP = 0.5                # --sim 에서 base 배치를 주지 않았을 때 쓰는 가정값 (m). 실제 배치가 아님
ARM_CLEARANCE_M = 0.03            # 두 팔 모델 표면 사이 최소 거리. 이보다 가까워지는 목표는 버림 (--arm-clearance)
MIN_RADIUS = 0.12                 # base 축에서 TCP 최소 수평 거리 (자기 충돌 방지)
WS_CUT_WARN_M = 0.02              # 목표가 작업 공간 경계에서 이보다 많이 잘리면 화면과 소리로 알림
IK_REACH_WARN_M = 0.02
IK_REJECT_M = 0.04                # IK 위치 오차가 이 이상이면 (팔이 못 닿는 곳) 해를 버리고 직전 목표 유지
IK_MAX_ROT_GIVE_DEG = 30.0        # 위치 우선 IK 에서 툴 방향이 목표와 이 이상 달라지면 해를 버림
MAX_LEAD_M = 0.03                 # 명령 목표를 현재 로봇 위치에서 이 거리 이내로 (로봇이 늦을 때 관절 보간 경로가 바닥 아래로 지나가는 것 방지)

# 그리퍼
GRIPPER_MAX_UM = 70000            # PiPER 최대 열림 (0.001 mm)
GRIPPER_EFFORT = 1000             # PiPER 0.001 N·m (최대 5000)
GRIP_MODE = "hand"                # hand: 다섯 손가락 펴짐에 비례 (주먹 = 닫힘, 다 폄 = 최대, 사이값 사용) | binary: 엄지-검지 2단계 | proportional: 엄지-검지 비례
HAND_GRIP_LO = 0.15               # [hand] 손 펴짐 (0 주먹 ~ 1 다 폄) 이 이 이하면 그리퍼 완전히 닫힘
HAND_GRIP_HI = 0.85               #        이 이상이면 완전히 열림. 사이는 선형
HAND_GRIP_DEADBAND = 0.04         #        명령이 이보다 적게 바뀌면 그대로 둠 (추정 떨림으로 그리퍼가 떨지 않게)
GRIP_CLOSED_BELOW = 0.35          #        그리퍼 명령이 이 아래면 "쥐고 있음" 으로 봄 (닫은 채 비틀면 계속 회전하는 기능의 조건)
HAND_MOTION_RATE = 1.0            #        손 펴짐 변화 속도 (1/s) 가 이보다 크면 "손가락 움직이는 중" (그동안 팔 고정)
GRIP_CLOSE_THRESH = 0.45          # [binary] grip ratio 가 이 아래로 내려가면 닫힘
GRIP_OPEN_THRESH = 0.70           # [binary] 이 위로 올라가면 열림 (사이 구간은 상태 유지 = 히스테리시스)
GRIP_CLOSE_RATIO = 0.30           # [proportional] 이 이하이면 완전히 닫힘
GRIP_OPEN_RATIO = 1.00            # [proportional] 이 이상이면 완전히 열림

# 손가락을 움직이는 동안 팔 고정 → 손가락이 멈추면 기준 재설정
# (손가락을 오므리면 손 위치/방향 추정이 같이 변해서 잡는 순간 로봇이 밀리는 것 방지)
FINGER_MOTION_RATE = 1.2          # grip ratio 변화 속도 (1/s) 가 이보다 크면 "손가락 움직이는 중"
FINGER_SETTLE_SEC = 0.15          # 이 시간 동안 조용하면 다시 추종
FINGER_FREEZE_MAX_SPEED = 0.10    # 손이 이보다 빠르게 이동 중이면 고정 안 함 (팔을 움직일 때 grip ratio 가 흔들려 이동이 버려지는 것 방지)

# 안전
VIEW_SCALE = 1.5                  # 화면 창 확대 배율 (--view-scale). 848x480 → 1272x720
ENGAGE_COUNTDOWN_SEC = 3.0        # SPACE / 1 / 2 를 누른 뒤 이 시간이 지난 순간의 손 위치를 기준으로 추종 시작 (--engage-delay, 0 = 즉시)
                                  #   키보드를 누르느라 뻗은 손이 기준이 되지 않게: 카운트 동안 손을 작업 자세로 가져감
LOST_HOLD_SEC = 0.3               # 추적 끊김이 이 시간 이상이면 정지 (짧은 끊김은 마지막 목표로 계속)
LOST_DISENGAGE_SEC = 1.0          # 이 시간 이상 끊기면 추종 자동 해제 (다시 SPACE 필요)
TRACKING_ERR_DEG = 15.0           # 명령-실제 관절 오차가 이 이상 지속되면 (충돌/걸림) 추종 해제
TRACKING_ERR_SEC = 0.5
FAULT_CHECK_SEC = 0.2             # 모터 드라이버 오류(충돌/스톨/과전류) 확인 주기
QUIT_CONFIRM_SEC = 3.0            # Milly 가 켜져 있으면 q 를 이 시간 안에 한 번 더 눌러야 종료

# 자기 충돌 방지 (base 기준 m)
WRIST_MIN_RADIUS = 0.06           # 손목 중심(J5)이 base 축에서 이보다 가까우면 거부
BASE_KEEPOUT_RADIUS = 0.10        # 손목~그리퍼 끝 선분이 이 원기둥 안으로 들어오면 거부
BASE_KEEPOUT_HEIGHT = 0.30

# 카메라
CAMERA_PITCH_DEG = None           # None: D435i IMU 로 자동 (권한 없으면 0) | 숫자: 카메라가 아래를 내려다보는 각도 (+)


# ============================================================
# ROBOTS
# ============================================================

@dataclass
class RobotSpec:

    name: str
    K: object                       # 기구학 모듈 (fk, fk_frames, ik, JOINT_MIN/MAX, WRIST_FRAME, WRIST_TO_FLANGE)
    ready_deg: np.ndarray
    zero_deg: np.ndarray
    tcp_offset: float               # flange → 그리퍼 끝 (flange z 방향, m)
    engage_ok: object               # q(rad) → 접힌 자세가 아니면 True
    tool_rz_deg: float = 0.0        # flange 축 → 공통 툴 축 (x: 그리퍼 아래쪽, y: 왼쪽) 회전 [wrist 모드 꺾기/돌리기용]
    ws_min: np.ndarray = field(default_factory=lambda: WORKSPACE_MIN.copy())
    ws_max: np.ndarray = field(default_factory=lambda: WORKSPACE_MAX.copy())
    desk_edge: float = None         # base 중심 → 로봇이 놓인 책상의 앞 가장자리 (m). 작업물이 더 낮은 면에 있을 때 (--table-z < 0) 필요


ROBOTS = {
    # READY: TCP ≈ (0.30, 0, 0.25) m, 툴 45° 아래 (두 로봇 같음)
    "piper": RobotSpec(
        name="PiPER", K=piper_kin,
        ready_deg=np.array([0.0, 60.0, -55.0, 0.0, 45.0, 0.0]),
        zero_deg=np.zeros(6),
        tcp_offset=0.13,
        engage_ok=lambda q: np.rad2deg(q[1]) >= 20.0,      # J2 ≈ 0 은 접힌 자세 (관절 한계에 걸려 손목만 움직임)
    ),
    "milly": RobotSpec(
        name="Milly", K=milly_kin,
        ready_deg=np.array([0.0, -52.0, -45.0, 0.0, 37.0, 0.0]),
        zero_deg=np.zeros(6),
        tcp_offset=0.14,            # 손가락 관절이 flange 에서 0.105 m + 손가락 → 실제 그리퍼 끝까지 재서 맞추기
        engage_ok=lambda q: np.rad2deg(q[1]) <= -20.0,     # J2 ≈ 0 (전부 0) 은 접힌 자세
        tool_rz_deg=-90.0,          # Milly flange x = 왼쪽, y = 툴 위쪽 → PiPER 와 같은 툴 축으로
    ),
}


# ============================================================
# SAFETY CHECK
# ============================================================

DESK_TOP_MARGIN = 0.02            # 그리퍼가 로봇 책상 면 위 이 높이 아래로 내려오면 "책상 면보다 아래" 로 봄
DESK_EDGE_MARGIN = 0.02           # 책상 가장자리와 그리퍼 표면 사이 여유


def pose_problem(spec, q):
    """바닥/로봇 몸체와 부딪힐 자세면 이유 문자열, 괜찮으면 "" """

    K = spec.K
    wrist = K.fk_frames(q)[K.WRIST_FRAME][:3, 3]
    tcp = K.fk(q, spec.tcp_offset)[:3, 3]

    if np.hypot(wrist[0], wrist[1]) < WRIST_MIN_RADIUS:
        return "wrist too close to base"

    for s in np.linspace(0.0, 1.0, 6):
        p = wrist + s * (tcp - wrist)
        if p[2] < spec.ws_min[2]:
            return f"below table z={p[2]:.2f}"
        # 로봇이 놓인 책상 면 (z = 0) 보다 아래로 내려간 부분은 책상 앞 가장자리보다 앞에 있어야 한다 (가장자리에 부딪힘 방지)
        if spec.desk_edge is not None and p[2] < DESK_TOP_MARGIN:
            from_tip = np.linalg.norm(tcp - p)
            r = collision.FINGER_RADIUS if from_tip < collision.FINGER_LEN else collision.TOOL_RADIUS
            if p[0] < spec.desk_edge + r + DESK_EDGE_MARGIN:
                return f"desk edge (x={p[0]:.2f} z={p[2]:+.2f})"
        if np.hypot(p[0], p[1]) < BASE_KEEPOUT_RADIUS and p[2] < BASE_KEEPOUT_HEIGHT:
            return "gripper near base"

    return ""


def ready_pose_for_pitch(spec, pitch_down_deg):
    """
    READY 자세에서 툴 축을 "수평에서 pitch_down_deg 만큼 아래" 로 바꾼 관절각 (deg). 90 = 지면에 수직 (바로 아래), 0 = 수평
    twist 회전 모드에서는 추종 중 툴 방향이 시작 자세의 방향을 유지한다 → 수직으로 시작하면 계속 수직으로 작업한다
    높이는 그대로 두고, 앞뒤 위치는 필요하면 앞으로 옮긴다 (툴을 눕힐수록 손목이 TCP 뒤로 빠져 base 금지 영역에 들어가기 때문)
    """

    K = spec.K
    q0 = np.deg2rad(spec.ready_deg)
    T = K.fk(q0, spec.tcp_offset)
    now = np.arcsin(np.clip(-T[2, 2], -1.0, 1.0))
    R = None
    for sgn in (1.0, -1.0):                                    # base y 축 둘레로 돌려 원하는 기울기가 되는 쪽
        a = sgn * (now - np.deg2rad(pitch_down_deg))
        c, sn = np.cos(a), np.sin(a)
        Rt = np.array([[c, 0.0, sn], [0.0, 1.0, 0.0], [-sn, 0.0, c]]) @ T[:3, :3]
        if abs(np.degrees(np.arcsin(np.clip(-Rt[2, 2], -1.0, 1.0))) - pitch_down_deg) < 0.5 and Rt[0, 2] > -1e-6:
            R = Rt
            break
    if R is None:
        raise SystemExit(f"--ready-pitch {pitch_down_deg}: 이 기울기를 만들 수 없음")
    reach = K.WRIST_TO_FLANGE + spec.tcp_offset
    r_min = BASE_KEEPOUT_RADIUS + 0.01 + reach * np.cos(np.deg2rad(np.clip(pitch_down_deg, 0.0, 90.0))) + 0.06
    seeds = [q0] + [np.deg2rad(v) for v in ([0, 90, -90, 0, 60, 0], [0, 100, -60, 0, 50, 0], [0, 70, -30, 0, -40, 0])]

    def solve(x, z):
        Tn = np.eye(4)
        Tn[:3, :3] = R
        Tn[:3, 3] = [x, 0.0, z]
        for sd in seeds:
            q, pe, re = K.ik(Tn, sd, spec.tcp_offset, iterations=80)
            margin = np.min(np.minimum(np.rad2deg(q) - K.JOINT_MIN_DEG, K.JOINT_MAX_DEG - np.rad2deg(q)))
            if pe < 0.002 and np.degrees(re) < 1.0 and margin >= 3.0 and not pose_problem(spec, q) and spec.engage_ok(q):
                return q
        return None

    # 원래 READY 높이에서 안 되면 (가파른 기울기는 낮은 곳에서만 가능: 수직은 높이 약 0.10 m 이하) 가능한 가장 높은 곳을 찾는다
    # (처음 만든 탐색은 모든 높이·거리 조합을 풀어 35 초가 걸렸고 그동안 아무것도 출력하지 않았음 → 후보를 줄임)
    x0 = max(T[0, 3], r_min)
    xs = [x0] + [x for x in (0.30, 0.25, 0.35, 0.40) if abs(x - x0) > 0.005 and x >= r_min - 0.06]
    for z in np.arange(T[2, 3], 0.065, -0.01):
        for x in xs:
            q = solve(x, z)
            if q is not None:
                if z < T[2, 3] - 0.005 or abs(x - x0) > 0.005:
                    print(f"[!] 툴 {pitch_down_deg:.0f} deg 는 READY 높이에서 낼 수 없어 TCP 를 앞 {x:.2f} m, 높이 {z:.2f} m 로 옮겼습니다 "
                          f"(이 기울기로 닿는 가장 높은 곳)")
                return np.round(np.rad2deg(q), 1)
    raise SystemExit(f"--ready-pitch {pitch_down_deg}: 이 기울기로 갈 수 있는 READY 자세를 찾지 못함")


def adapt_tool_pitch(spec, R, p):
    """
    TCP 가 base 쪽으로 가까이 올수록 툴을 필요한 만큼만 더 수직으로 세움.
    툴이 45° 로 고정이면 손목 중심이 TCP 보다 (J5→TCP 길이)·cos(45°) 만큼 뒤에 있어서
    조금만 뒤로 와도 손목/그리퍼가 base 금지 영역에 들어감 → 손목이 TCP 위로 오도록.
    """

    reach = spec.K.WRIST_TO_FLANGE + spec.tcp_offset
    r = np.hypot(p[0], p[1])

    # 손목 수평 거리 = r - reach·cos(pitch) ≥ BASE_KEEPOUT_RADIUS + 여유 → 필요한 최소 아래 각
    c_raw = (r - BASE_KEEPOUT_RADIUS - 0.01) / reach
    c = np.clip(c_raw, 0.0, 1.0)
    # 여유 3° 는 base 에 가까울 때만 (c_raw 가 1 을 넘어 손목이 금지 영역에서 멀면 0 으로 줄임).
    # 예전에는 멀리 있어도 툴을 3° 아래로 눌러서 수평 자세 (다리를 수평으로 들고 돌리기) 를 만들 수 없었음
    margin = np.deg2rad(3.0) * float(np.clip((1.15 - c_raw) / 0.15, 0.0, 1.0))
    need = np.arccos(c) + margin

    tz = R[:, 2]
    pitch_down = np.arcsin(np.clip(-tz[2], -1.0, 1.0))

    if pitch_down >= need:
        return R

    axis = np.cross(tz, [0.0, 0.0, -1.0])
    if np.linalg.norm(axis) < 1e-6:
        return R

    return piper_kin.matrix_from_rotvec(axis / np.linalg.norm(axis) * (need - pitch_down)) @ R


def robot_reach(spec, n=2000):
    """J2 축(로봇 어깨) → 그리퍼 끝 최대 거리 (m), 관절 한계 안에서 무작위 자세로 계산"""

    K = spec.K
    rng = np.random.default_rng(0)
    q = np.zeros(6)
    sh = K.fk_frames(q)[1][:3, 3]
    best = 0.0
    for _ in range(n):
        q[1:] = rng.uniform(K.JOINT_MIN[1:], K.JOINT_MAX[1:])
        best = max(best, np.linalg.norm(K.fk(q, spec.tcp_offset)[:3, 3] - sh))
    return best


def rot_z(a):

    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def snap_axis(z, snap_deg):
    """
    방향 z 의 내림각 (수평 0, 수직 아래 90 deg) 이 0 또는 90 에서 snap_deg 안이면 정확히 그 각으로.
    그 밖 snap_deg 에 걸쳐서는 원래 각으로 부드럽게 돌아간다 (연속). 방위각은 그대로.
    """

    h = np.hypot(z[0], z[1])
    pitch = np.degrees(np.arctan2(-z[2], h))
    for target in (0.0, 90.0):
        d = pitch - target
        if abs(d) < snap_deg:
            pitch = target
        elif abs(d) < 2 * snap_deg:
            pitch = target + np.sign(d) * (abs(d) - snap_deg) * 2.0
    p = np.deg2rad(pitch)
    if h < 1e-6:                                     # 이미 수직: 방위각이 없음
        return np.array([0.0, 0.0, -np.sin(p)]) if abs(pitch) > 89.9 else z
    return np.array([np.cos(p) * z[0] / h, np.cos(p) * z[1] / h, -np.sin(p)])


def soft_deadband_vec(v, deadband_deg):
    """크기가 deadband 이하이면 0, 넘으면 넘은 만큼만 (연속, 튀지 않음)"""

    n = np.linalg.norm(v)
    db = np.deg2rad(deadband_deg)

    if n <= db:
        return np.zeros_like(v)

    return v * (n - db) / n


# ============================================================
# ONE ARM (사람 손 하나 → 로봇 하나)
# ============================================================

class ArmTeleop:

    def __init__(self, side, spec, arm, opts):

        self.side = side
        self.spec = spec
        self.K = spec.K
        self.arm = arm
        self.o = opts                   # 양팔 공통 옵션 (DualTeleop: pos_scale, rot_mode, adaptive, grip_mode, grip_follow, mirror, dry_run)

        self.arm_axis = None            # [arm] 지금 명령 중인 툴 축 (base 좌표 단위벡터)
        self.tool_tilt_short = 0.0      # 요청한 툴 방향과 실제의 차이 (deg)
        self.t_arm = None
        self.ws_cut = ""                # 작업 공간 경계에서 목표가 잘렸을 때의 알림 문구
        self.pair_check = None          # 양팔 충돌 검사 (DualTeleop 이 넣음): q → 문제 문자열 또는 ""
        self.delta_fn = None            # 상대 정밀 모드: (arm, h) → 기준 대비 로봇 이동량 (스케일 적용 후)
        self.commit_fn = None           # 강체 연결: (arm, q) → 문제 문자열 또는 "" (성공하면 두 팔 목표를 함께 적용)
        self.assist_fn = None           # 교시 보조 (assist.py): (arm, 사람 목표 자세, 손 상태) → 부품 축 구속과 융합한 목표 자세
        self.on_reanchor = None         # 기준을 다시 잡았을 때 알림 (상대 정밀 모드에서 두 팔 기준을 같이 잡기 위해)
        self.follower = False           # 강체 연결에서 따라가는 팔: 손 위치로 목표를 만들지 않음
        self.h_now = None               # 이번 프레임의 손 위치 (DualTeleop.prestep 이 넣음)
        self.gain = 0.0
        self.grip_closed = False
        self.grip_hist = collections.deque(maxlen=4)     # (t, grip_ratio)
        self.finger_moving = False
        self.finger_quiet_since = None

        self.engaged = False
        self.lost_since = None
        self.held = False
        self.err_since = None
        self.fault_check_t = 0.0
        self.track_hist = collections.deque(maxlen=60)   # 최근 약 2초 추적 결과
        self.palm_hist = collections.deque(maxlen=30)    # 최근 약 1초 손바닥 위치 (떨림 표시용)
        self.warn = ""

        self.ref = None
        self.q_ik = None
        self.speed_hist = collections.deque(maxlen=30)   # (t, palm) — 손 이동 속도
        self.hand_speed = 0.0
        self.last_target = None
        self.last_good_p = None
        self.tool_rz = rot_z(np.deg2rad(spec.tool_rz_deg))

        self.cal = None                 # [absolute] dict(R=손 자세, T=툴 자세, ang=손목 각도, scale, arm_len) — k 로 저장
        self.arm_len_fn = None          # side → (사람 팔 길이 m, 출처) — DualTeleop 이 tracker 로 연결
        self.reach = robot_reach(spec)
        self.blend_off = np.zeros(3)
        self.blend_rot = np.zeros(3)
        self.blend_rot_decay = True
        self.blend_t0 = 0.0
        self.twist_extra = 0.0          # 비틀기 속도 모드로 더 돌아간 양 (rad)
        self.twist_step = 0.0
        self.grip_cmd = 1.0             # [hand] 마지막으로 보낸 그리퍼 명령 (0 닫힘 ~ 1 열림)
        self.ratchet = None             # 자동 다시 잡기 진행 상태 (dict: phase, t0, q, dir, done_deg) 또는 None
        self.ratchet_count = 0          # 이번 추종에서 다시 잡은 횟수
        self.turned_deg = 0.0           # 이번 추종에서 닫은 그리퍼로 돌린 누적 각 (deg, 화면·기록용)
        self.tight = False              # 다 조여짐 판정 (손을 가운데로 돌리면 False)
        self.yield_q = np.zeros(6)      # 닿아서 물러난 양 (rad). IK 결과에 더해 명령으로 보냄
        self.t_yield = None
        self.tight_since = None
        self.t_rot = None
        self.t_ang = None
        self.wrist_d = np.zeros(2)      # 아래팔 기준 [꺾기, 좌우] 기준 대비 변화 (rad, 배율 전)
        self.pitch_d = 0.0              # [pitch] 기준 대비 툴 숙임 변화 (rad)
        self.t_pitch = None

        self.rec_file = None
        self.rec_writer = None

    @property
    def label(self):

        return f"{'L' if self.side == 'left' else 'R'}:{self.spec.name}"

    def pos(self, st):
        """매핑에 쓰는 손 위치 — camera: 손바닥 (카메라 기준), shoulder/absolute: 손바닥 - 어깨. 모르면 None"""

        if not st.hand_valid:
            return None
        return st.palm if self.o.mapping == "camera" else st.hand_vec

    def lost_msg(self, st):

        return st.msg or ("shoulder not found" if st.hand_valid else "hand not found")

    def calibrate(self, st):
        """
        [absolute] 위치 scale (로봇 도달 거리 / 사람 팔 길이) + 지금 손 자세 ↔ 로봇 현재 목표 툴 자세 (방향 절대 대응 기준)
        위치 원점은 고정: 사람 어깨 = ABS_ORIGIN (로봇 base)
        """

        if not st.hand_valid:
            return False

        L, src = self.arm_len_fn(self.side) if self.arm_len_fn else (None, "")
        scale = 1.0
        if ABS_AUTO_SCALE and L:
            scale = float(np.clip(self.reach / L, *ABS_SCALE_RANGE))

        self.cal = dict(
            R=st.R_hand.copy(),
            T=self.K.fk(self.arm.q_target, self.spec.tcp_offset),
            ang=None if st.wrist_ang is None else st.wrist_ang.copy(),
            scale=scale,
            arm_len=L,
            src=src,
        )
        print(f"[{self.label}] absolute 보정: 팔 길이 {f'{L:.2f} m ({src})' if L else '측정 못 함'}, "
              f"로봇 도달 {self.reach:.2f} m → scale {scale:.2f} (× pos-scale {self.o.pos_scale:.2f}), 지금 손 자세 = 지금 툴 자세")
        return True

    def abs_point(self, h):
        """사람 어깨 = ABS_ORIGIN, (손바닥 - 어깨) × scale"""

        return self.o.abs_origin + self.o.mirror @ h * (self.cal["scale"] * self.o.pos_scale)

    # --------------------------------------------------------

    def engage(self, st):

        if not st.hand_valid:
            self.warn = "추적이 안 되어 시작할 수 없음"
            return

        if self.pos(st) is None:
            self.warn = "어깨가 안 보여 시작할 수 없음 (shoulder/absolute 매핑)"
            return

        q0 = self.arm.q_cmd

        # 접힌 자세는 관절 한계에 걸려 손목만 움직임 → READY 에서 시작해야 함
        if not self.spec.engage_ok(q0) or pose_problem(self.spec, q0):
            self.warn = "접힌 자세에서는 시작 불가 → r (READY) 이동 후 SPACE"
            return

        if not self.arm.at_target(tol_deg=1.0):
            self.warn = "자세 이동 중 → 끝난 뒤 SPACE"
            return

        if self.o.mapping == "absolute" and self.cal is None:
            self.calibrate(st)
            print(f"[{self.label}] (k 없이 시작 → 지금 저장, 다시 하려면 정지 후 k)")

        self.ratchet, self.ratchet_count, self.turned_deg = None, 0, 0.0
        self.yield_q, self.t_yield = np.zeros(6), None
        self.tight, self.tight_since = False, None
        self.reanchor(st, q0)
        self.engaged = True
        self.lost_since = None
        self.finger_moving = False
        self.warn = ""

    def reanchor(self, st, q=None, keep_rot_offset=False):
        """
        지금 사람 손 ↔ 로봇 목표 자세를 새 기준으로 (로봇은 움직이지 않음)
        [absolute] 기준은 고정 → 로봇 ↔ 대응 자세 차이를 blend 로 (keep_rot_offset: 회전 차이는 줄이지 않고 유지)
        """

        q = self.arm.q_target if q is None else q
        h = self.pos(st)

        self.ref = dict(
            q=q,
            T=self.K.fk(q, self.spec.tcp_offset),
            palm=h.copy(),
            palm_abs=st.palm.copy(),     # body frame 손바닥 (매핑 종류와 무관). 가상 로봇을 화면에 놓는 기준 (ghost.py)
            R=st.R_hand.copy(),
            ang=None if st.wrist_ang is None else st.wrist_ang.copy(),
            forearm=None if st.forearm is None else st.forearm.copy(),
        )
        self.ref["arm_axis0"] = self.ref["T"][:3, 2].copy()      # [arm] 기준 때의 툴 축
        self.arm_axis = None
        self.t_arm = None
        self.q_ik = q.copy()
        self.last_good_p = self.ref["T"][:3, 3].copy()

        # 회전: 기준 툴 방향에 지금까지 돌아간 양이 들어 있음 → 누적값 초기화
        self.twist_extra = 0.0
        self.twist_step = 0.0
        self.t_rot = None
        self.t_ang = None
        self.wrist_d = np.zeros(2)
        self.pitch_d = 0.0               # 기준 툴 방향에 지금까지 숙인 양이 들어 있음
        self.t_pitch = None

        # 속도 적응 스케일 누적 상태
        self.offset = np.zeros(3)
        self.palm_prev = h.copy()
        self.speed_hist.clear()
        self.speed_hist.append((st.t, h.copy()))
        self.hand_speed = 0.0
        self.gain = ADAPTIVE_G_MIN * self.o.pos_scale

        # [absolute] 로봇 ↔ 대응 자세 차이 → ABS_BLEND_SEC 동안 줄여 나감 (튀지 않게)
        if self.o.mapping == "absolute":
            if self.cal is None:          # 추종 중 m 으로 바꾼 경우
                self.calibrate(st)
            c = self.cal
            if st.wrist_ang is not None and c["ang"] is not None:
                self.wrist_d = st.wrist_ang - c["ang"]
            p_abs = np.clip(self.abs_point(h), self.spec.ws_min, self.spec.ws_max)
            R_abs = self.orient(st, p_abs, c, twist_rate=False)
            self.blend_off = self.ref["T"][:3, 3] - self.abs_point(h)
            self.blend_rot = self.K.rotvec_from_matrix(self.ref["T"][:3, :3] @ R_abs.T)
            self.blend_rot_decay = not keep_rot_offset
            self.blend_t0 = st.t

        if self.on_reanchor is not None:
            self.on_reanchor(self)

    def update_speed(self, st):
        """최근 ADAPTIVE_SPEED_WINDOW 동안의 손바닥 이동 속도 (m/s)"""

        h = self.pos(st)
        self.speed_hist.append((st.t, h.copy()))
        t_old, p_old = self.speed_hist[0]
        for t_h, p_h in self.speed_hist:
            if st.t - t_h <= ADAPTIVE_SPEED_WINDOW:
                t_old, p_old = t_h, p_h
                break
        self.hand_speed = np.linalg.norm(h - p_old) / max(st.t - t_old, 1e-3)

    def disengage(self, reason="", release=False):
        """release=True: 걸림/충돌로 푸는 경우 → 명령을 실제 위치로 맞춰 더 밀지 않게 함"""

        self.engaged = False
        self.ratchet = None
        self.arm.hold(at_actual=release)
        if reason:
            self.warn = reason

    # --------------------------------------------------------

    def target_cartesian(self, st):

        r = self.ref
        K = self.K
        spec = self.spec
        mirror = self.o.mirror
        h = self.pos(st)
        relative_adaptive = (self.o.adaptive and not self.o.precision and self.delta_fn is None
                             and self.o.mapping != "absolute")

        absolute = self.o.mapping == "absolute"
        k_blend = max(0.0, 1.0 - (st.t - self.blend_t0) / ABS_BLEND_SEC)

        if absolute:
            # 어깨 = 로봇 원점 고정 대응 + 시작 때 차이 (천천히 0 으로)
            self.gain = self.cal["scale"] * self.o.pos_scale
            p = self.abs_point(h) + k_blend * self.blend_off
        elif relative_adaptive:
            g = np.interp(self.hand_speed, [ADAPTIVE_V_SLOW, ADAPTIVE_V_FAST], [ADAPTIVE_G_MIN, 1.0])
            self.gain = g * self.o.pos_scale
            self.offset = self.offset + self.gain * (h - self.palm_prev)
            self.palm_prev = h.copy()
            p = r["T"][:3, 3] + mirror @ self.offset
        else:
            # 고정 스케일: 기준 대비 손 위치만으로 결정 (경로와 속도에 무관)
            self.gain = self.o.scale
            delta = (h - r["palm"]) * self.o.scale if self.delta_fn is None else self.delta_fn(self, h)
            p = r["T"][:3, 3] + mirror @ delta

        p_raw = p
        p = np.clip(p, spec.ws_min, spec.ws_max)
        # 작업 공간 경계에서 잘린 양 (손은 더 갔는데 로봇은 멈춤 → 조작자에게 알려야 함, 2026-11-27 기록: 앞 5 cm / 아래 8 cm 가 조용히 잘림)
        cut = p_raw - p
        self.ws_cut = ""
        if np.max(np.abs(cut)) > WS_CUT_WARN_M:
            i = int(np.argmax(np.abs(cut)))
            name = [("back", "front"), ("right", "left"), ("bottom", "top")][i][int(cut[i] > 0)]
            self.ws_cut = f"workspace {name} limit: hand is {abs(cut[i]) * 100:.0f} cm past it"
        rad = np.hypot(p[0], p[1])
        if rad < MIN_RADIUS:
            p[:2] *= MIN_RADIUS / max(rad, 1e-6)

        # 범위 끝에서 손을 더 밀어도 누적되지 않게 (되돌아올 때 바로 반응)
        if relative_adaptive:
            self.offset = mirror @ (p - r["T"][:3, 3])

        p_goal = p.copy()                           # 사람이 가리키는 곳 (아래의 앞서가는 거리 한계를 걸기 전). 명령 융합은 이 값을 본다

        # 로봇이 따라오는 중이면 목표를 로봇 근처로 (원래 목표는 유지 → 다음 프레임에 계속 따라감)
        p_cmd = K.fk(self.arm.q_cmd, spec.tcp_offset)[:3, 3]
        lead = np.linalg.norm(p - p_cmd)
        if lead > MAX_LEAD_M:
            p = p_cmd + (p - p_cmd) * (MAX_LEAD_M / lead)

        T = np.eye(4)
        T[:3, 3] = p

        # [absolute] 손 방향도 보정 자세 기준 (고정 대응), 시작 때 차이는 천천히 0 으로
        R = self.orient(st, p, self.cal if absolute else r, twist_rate=not absolute)
        if absolute:
            k_rot = k_blend if self.blend_rot_decay else 1.0
            R = K.matrix_from_rotvec(k_rot * self.blend_rot) @ R
        T[:3, :3] = R

        if self.assist_fn is not None:              # 명령 융합 (구조 문서 그림 1 의 ④): 사람 목표 + 부품 축 구속 → 융합한 목표
            # 사람 목표는 앞서가는 거리 한계를 걸기 전의 것을 넘긴다. 자른 것을 넘기면 손이 멀리 가 있어도 "축 가까이에 있다" 로 보여
            # 구속이 풀리지 않는다 (2026-12-06 시뮬레이션에서 확인)
            T[:3, 3] = p_goal
            T = self.assist_fn(self, T, st)
            p = self.bound_position(T[:3, 3])       # 작업 공간 · base 둘레 · 앞서가는 거리의 한계는 융합 뒤에 건다
            T[:3, 3] = p

        R_req = T[:3, :3].copy()                    # 조작자가 요청한 툴 방향 (안전 보정과 관절 한계 적용 전)
        T[:3, :3] = adapt_tool_pitch(spec, T[:3, :3], p)
        self.last_target = T

        q, pe, re = self.solve_ik(T)

        # 닿지 않는 곳 → 마지막으로 닿았던 위치와 목표 사이에서 닿는 가장 먼 점으로 (멈추지 않고 경계를 따라 미끄러짐)
        if pe > IK_REJECT_M and self.last_good_p is not None:
            lo, hi = self.last_good_p.copy(), p.copy()
            best = None
            for _ in range(4):
                T[:3, 3] = 0.5 * (lo + hi)
                qm, pem, rem = self.solve_ik(T)
                if pem <= IK_REACH_WARN_M:
                    lo, best = T[:3, 3].copy(), (qm, pem, rem)
                else:
                    hi = T[:3, 3].copy()
            if best is not None:
                q, pe, re = best
                p = lo
                T[:3, 3] = p

        if pe > IK_REJECT_M:
            self.warn = f"도달 불가 (위치 오차 {pe * 1000:.0f} mm) → 목표 무시"
            self.q_ik = self.arm.q_target.copy()
            return None

        # 비틀기 속도 모드: J6 이 한계에 닿으면 더 돌리지 않음 (한계에서 벗어나는 쪽은 허용)
        if self.twist_step != 0.0:
            j6 = np.rad2deg(q[5])
            lo, hi = self.K.JOINT_MIN_DEG[5] + 3.0, self.K.JOINT_MAX_DEG[5] - 3.0
            if (j6 > hi and q[5] >= self.q_ik[5] - 1e-4) or (j6 < lo and q[5] <= self.q_ik[5] + 1e-4):
                self.twist_extra -= self.twist_step
                self.turned_deg -= np.degrees(abs(self.twist_step))
                if self.o.auto_regrasp and self.grip_closed and self.ratchet is None:
                    # 닫은 채 계속 돌리라는 요구가 남았는데 J6 한계 → 스스로 다시 잡는다
                    self.ratchet = dict(phase="open", t0=st.t, q=self.arm.q_target.copy(), dir=1.0 if j6 > hi else -1.0)
                    self.twist_step = 0.0
                    return None
            self.twist_step = 0.0

        self.q_ik = q
        self.last_good_p = p.copy()

        # 요청한 툴 방향과 로봇이 실제로 내는 방향의 차이 (base 근처 안전 보정, J5 한계 등으로 생김)
        R_act = K.fk(q, spec.tcp_offset)[:3, :3]
        self.tool_tilt_short = float(np.degrees(np.linalg.norm(K.rotvec_from_matrix(R_req @ R_act.T))))

        if pe > IK_REACH_WARN_M:
            self.warn = f"도달 한계 (위치 오차 {pe * 1000:.0f} mm)"
        elif self.ws_cut:
            self.warn = self.ws_cut
        elif self.tool_tilt_short > TOOL_TILT_WARN_DEG:
            self.warn = f"tool direction limit: {self.tool_tilt_short:.0f} deg short at this height/distance"
        else:
            self.warn = ""

        return q

    def bound_position(self, p):
        """목표 위치를 작업 공간 상자, base 축 둘레의 최소 거리, 지금 명령에서 앞서갈 수 있는 거리 안으로 (target_cartesian 이 사람 목표에 거는 것과 같은 한계)"""

        p = np.clip(p, self.spec.ws_min, self.spec.ws_max)
        rad = np.hypot(p[0], p[1])
        if rad < MIN_RADIUS:
            p[:2] *= MIN_RADIUS / max(rad, 1e-6)
        p_cmd = self.K.fk(self.arm.q_cmd, self.spec.tcp_offset)[:3, 3]
        lead = np.linalg.norm(p - p_cmd)
        if lead > MAX_LEAD_M:
            p = p_cmd + (p - p_cmd) * (MAX_LEAD_M / lead)
        return p

    def solve_ik(self, T):
        """방향까지 맞추고, 위치가 안 닿으면 (J5 한계 등) 위치 우선으로 다시 (툴 방향이 조금 양보)"""

        tcp = self.spec.tcp_offset
        q, pe, re = self.K.ik(T, self.q_ik, tcp, rest_weight=IK_REST_WEIGHT)

        # rest 항은 목적함수에 더해지므로 J4 ≠ 0 인 자세에서 TCP 를 목표에서 끌어냄 (6-DoF 는 여유 자유도가 없어 공짜가 아님:
        # J4 20~30° 에서 위치 5 mm, 방향 2~3° 오차). → rest 로 구한 해를 초기값으로 rest 없이 한 번 더 풀어 목표에 정확히 맞춤.
        # 손목 특이점 근처에서는 DLS 가 초기값에서 가장 적게 움직이는 해를 주므로 J4/J6 꼬임 방지 효과는 남음.
        if IK_REFINE and (pe > 1e-4 or re > 1e-3):
            q1, pe1, re1 = self.K.ik(T, q, tcp)
            if pe1 <= pe and re1 <= re + 1e-3:
                q, pe, re = q1, pe1, re1

        if pe > IK_REACH_WARN_M:
            q2, pe2, re2 = self.K.ik(T, self.q_ik, tcp, rot_weight=0.02, rest_weight=IK_REST_WEIGHT)
            if pe2 < pe and np.rad2deg(re2) < IK_MAX_ROT_GIVE_DEG:
                q, pe, re = q2, pe2, re2

        return q, pe, re

    def orient(self, st, p, rr, twist_rate=True):
        """
        목표 툴 방향 (base 기준 3x3). rr: 기준 dict (T=기준 툴 자세, R=기준 손 자세, ang=기준 손목 각도)
        twist_rate: 비틀기 속도 모드 (absolute 에서는 끔 — 같은 손 자세 = 같은 툴 자세 유지)
        """

        K = self.K
        mirror = self.o.mirror

        # 기준 툴 방향: TCP 가 base 축 둘레로 돈 만큼 같이 돌림 (팔이 옆으로 가도 툴은 바깥쪽을 향함)
        R_ref = rr["T"][:3, :3]
        if FOLLOW_AZIMUTH and (self.o.rot_mode not in ("full", "arm") or FOLLOW_AZIMUTH_FULL):
            p0 = rr["T"][:3, 3]
            R_ref = rot_z(np.arctan2(p[1], p[0]) - np.arctan2(p0[1], p0[0])) @ R_ref

        dR = mirror @ (st.R_hand @ rr["R"].T) @ mirror

        if self.o.rot_mode == "arm":
            return self.orient_arm(st, rr, R_ref, dR)

        if self.o.rot_mode in ("wrist", "twist", "pitch"):
            # base 기준 회전벡터 → 기준 손 좌표축 성분 [손가락 축 (비틀기), 손 옆 축 (꺾기), 손바닥 법선 (좌우)]
            H = mirror @ rr["R"]
            rv_h = H.T @ K.rotvec_from_matrix(dR)
            tw = soft_deadband_vec(rv_h[:1], ROT_DEADBAND_DEG)[0]
            if not self.o.twist_boost:
                twist = tw
            elif twist_rate:
                twist = self.twist_cmd(st, tw)
            else:
                twist = TWIST_BOOST_GAIN * tw
            if self.o.rot_mode == "pitch":
                return self.orient_pitch(st, rr, R_ref, p, twist * ROT_SCALE)
            flex, dev = self.flex_dev(st, rr) if self.o.rot_mode == "wrist" else (0.0, 0.0)
            rv_h = np.array([twist, flex, dev]) * ROT_SCALE
            # 손 축 → 공통 툴 축: 손가락 = 툴 z(접근), 손바닥 법선 = 툴 x, 손 옆(오른쪽) = -툴 y → 로봇 flange 축
            rv_t = self.tool_rz @ np.array([rv_h[2], -rv_h[1], rv_h[0]])
            return R_ref @ K.matrix_from_rotvec(rv_t)

        if self.o.rot_mode == "full":
            rv = K.rotvec_from_matrix(dR)
            return K.matrix_from_rotvec(soft_deadband_vec(rv, self.o.rot_deadband_full) * ROT_SCALE) @ R_ref

        if self.o.rot_mode == "yaw":
            # 손 회전 중 base Z(수직) 축 성분만 (swing-twist 분해의 twist)
            yaw = 2.0 * np.arctan2(dR[1, 0] - dR[0, 1], 1.0 + np.trace(dR))
            yaw = soft_deadband_vec(np.array([yaw]), ROT_DEADBAND_DEG)[0] * ROT_SCALE
            return rot_z(yaw) @ R_ref

        return R_ref

    def orient_pitch(self, st, rr, R_ref, p, twist):
        """
        [pitch] 툴 방향 = (기준 툴 방향을 수평축 둘레로 숙이거나 든 것) · (툴 축 둘레 비틀기)

          손 숙임   손가락 방향 (R_hand 첫 열) 이 수평에서 아래로 기운 각. 기준 때와의 차이 × PITCH_GAIN 만큼 툴을 숙인다
          수평축    TCP 가 base 에서 뻗어 나간 방향 (반경 방향) 에 수직인 수평축 → 툴이 수직이어도 숙이는 방향이 정해진다
          범위      툴 숙임을 0 ~ 90 deg 로 자름 → 끝에서 정확히 수평 / 수직
        """

        K = self.K
        dt = 0.0 if self.t_pitch is None else min(max(st.t - self.t_pitch, 0.0), 0.1)
        self.t_pitch = st.t

        down = lambda v: np.arcsin(np.clip(-v[2], -1.0, 1.0))
        d_hand = down(st.R_hand[:, 0]) - down(rr["R"][:, 0])
        d_hand = soft_deadband_vec(np.array([d_hand]), PITCH_DEADBAND_DEG)[0]

        ref_down = down(R_ref[:, 2])
        lo, hi = np.deg2rad(PITCH_RANGE_DEG[0]), np.deg2rad(PITCH_RANGE_DEG[1])
        want = float(np.clip(ref_down + PITCH_GAIN * d_hand, min(lo, ref_down), max(hi, ref_down))) - ref_down
        step = np.deg2rad(PITCH_MAX_RATE_DEG_S) * dt
        self.pitch_d += float(np.clip(want - self.pitch_d, -step, step))

        r = np.array([p[0], p[1], 0.0])
        n = np.linalg.norm(r)
        r = r / n if n > 1e-6 else np.array([1.0, 0.0, 0.0])
        h = np.cross([0.0, 0.0, 1.0], r)                     # 이 축 둘레 + 회전 = 반경 방향이 아래로 숙여짐
        R1 = K.matrix_from_rotvec(h * self.pitch_d) @ R_ref
        return R1 @ K.matrix_from_rotvec(np.array([0.0, 0.0, twist]))

    def orient_arm(self, st, rr, R_ref, dR):
        """
        [arm] 툴 방향 = (아래팔이 기준에서 기운 회전 × ARM_DIR_GAIN) · 기준 툴 방향 · (툴 축 둘레 비틀기)

          f0, f   기준 때와 지금의 아래팔 방향 (단위벡터, 로봇 좌표)
          swing   f0 를 f 로 옮기는 가장 짧은 회전 (회전벡터 = (f0 × f) 방향, 크기 = 사이 각)
          툴 축   = exp(GAIN · swing) · 기준 툴 축 → 수직 아래 / 수평 근처면 그쪽으로 맞춤 (snap)
          비틀기  손 회전 dR 에서 "기준 손가락 축 둘레" 성분만 뽑은 각 (swing-twist 분해) → 툴 축 둘레 회전
        아래팔을 모르면 마지막 툴 축을 유지한다.
        """

        K = self.K
        mirror = self.o.mirror
        z_ref = R_ref[:, 2]
        dt = 0.0 if self.t_arm is None else min(max(st.t - self.t_arm, 0.0), 0.1)
        self.t_arm = st.t

        z_des = self.arm_axis if self.arm_axis is not None else z_ref
        if st.forearm is not None:
            if rr.get("forearm") is None:                 # 기준 잡을 때 아래팔을 몰랐으면 지금을 기준으로 (툴은 그대로)
                rr["forearm"] = st.forearm.copy()
                rr["arm_axis0"] = z_des.copy()
            f0, f = mirror @ rr["forearm"], mirror @ st.forearm
            c = np.cross(f0, f)
            n = np.linalg.norm(c)
            angle = np.arctan2(n, float(f0 @ f))
            swing = K.matrix_from_rotvec(c / n * angle * ARM_DIR_GAIN) if n > 1e-6 else np.eye(3)
            z_des = snap_axis(swing @ rr.get("arm_axis0", z_ref), ARM_SNAP_DEG)

        # 속도 제한을 두고 목표 축으로
        z_now = self.arm_axis if self.arm_axis is not None else z_ref
        c = np.cross(z_now, z_des)
        n = np.linalg.norm(c)
        ang = np.arctan2(n, float(z_now @ z_des))
        step = min(ang, np.deg2rad(ARM_DIR_MAX_RATE_DEG_S) * dt) if self.arm_axis is not None else ang
        self.arm_axis = K.matrix_from_rotvec(c / n * step) @ z_now if n > 1e-6 else z_now

        # 기준 툴 방향을 "기준 축 → 지금 축" 의 가장 짧은 회전으로 옮김 (축 둘레로는 돌리지 않음)
        c = np.cross(z_ref, self.arm_axis)
        n = np.linalg.norm(c)
        R_axis = K.matrix_from_rotvec(c / n * np.arctan2(n, float(z_ref @ self.arm_axis))) if n > 1e-6 else np.eye(3)

        # 손 비틀기: dR 의 기준 손가락 축 둘레 성분
        a = (mirror @ rr["R"])[:, 0]
        rv = K.rotvec_from_matrix(dR)
        th = np.linalg.norm(rv)
        twist = 2.0 * np.arctan2(np.sin(th / 2) * float(rv @ a) / th, np.cos(th / 2)) if th > 1e-6 else 0.0
        twist = soft_deadband_vec(np.array([twist]), ROT_DEADBAND_DEG)[0]

        return R_axis @ R_ref @ K.matrix_from_rotvec(np.array([0.0, 0.0, twist]))

    def twist_cmd(self, st, tw):
        """
        손목 비틀기 (rad, 기준 대비) → 툴 비틀기: TWIST_GAIN 배 + 한계 근처에서 비튼 채로 있으면 계속 회전
        (손을 가운데로 돌리면 멈추고, 그동안 돌아간 양은 유지 → 사람 손목 범위보다 크게 돌릴 수 있음)
        """

        dt = 0.0 if self.t_rot is None else min(max(st.t - self.t_rot, 0.0), 0.1)
        self.t_rot = st.t

        rate = np.interp(np.degrees(abs(tw)), [TWIST_RATE_START_DEG, TWIST_RATE_FULL_DEG], [0.0, TWIST_RATE_MAX_DEG_S])
        if rate == 0.0:
            self.tight = False                    # 손을 가운데로 돌림 → 조여짐 판정 해제
        if not self.grip_closed or self.tight:
            rate = 0.0                            # 계속 회전은 "무언가를 쥐고 돌릴 때" 만. 열린 그리퍼의 방향 맞추기는 1:1
        self.twist_step = np.sign(tw) * np.deg2rad(rate) * dt
        self.twist_extra += self.twist_step
        self.turned_deg += np.degrees(abs(self.twist_step))

        return TWIST_BOOST_GAIN * tw + self.twist_extra

    def ratchet_step(self, st, now):
        """
        자동 다시 잡기: open (그리퍼 열기) → rewind (J6 만 반대로 되감기) → close (닫기) → 끝
        끝나면 되감은 만큼 twist_extra 를 빼서 "지금 관절 = 지금 목표" 가 되게 하고, 위치 기준을 지금 손으로 다시 잡는다
        (되감는 동안 손이 움직인 양이 한꺼번에 반영되지 않게). 손 비틀기 기준은 그대로 → 손을 비튼 채면 이어서 돌아간다
        """

        rt = self.ratchet
        K = self.K

        if rt["phase"] == "open":
            self.arm.set_gripper(1.0)
            if now - rt["t0"] >= REGRASP_OPEN_SEC:
                lo, hi = K.JOINT_MIN_DEG[5] + 10.0, K.JOINT_MAX_DEG[5] - 10.0
                j6 = np.rad2deg(rt["q"][5])
                j6_new = float(np.clip(j6 - rt["dir"] * REGRASP_STROKE_DEG, lo, hi))
                rt["done_deg"] = j6 - j6_new                      # 부호 있는 되감기 양 (J6 기준)
                rt["q_rewind"] = rt["q"].copy()
                rt["q_rewind"][5] = np.deg2rad(j6_new)
                self.arm.set_target(rt["q_rewind"], max_vel_deg=REGRASP_VEL_DEG)
                rt["phase"], rt["t0"] = "rewind", now
            return

        if rt["phase"] == "rewind":
            if self.arm.at_target(tol_deg=1.0):
                self.arm.set_gripper(0.0)
                rt["phase"], rt["t0"] = "close", now
            return

        if rt["phase"] == "close":
            if now - rt["t0"] < REGRASP_CLOSE_SEC:
                return
            # 툴 축 둘레 회전 = J6 회전 (PiPER 의 마지막 관절 축 = 툴 z) → 되감은 만큼 누적 비틀기에서 뺀다
            self.twist_extra -= np.deg2rad(rt["done_deg"])
            self.q_ik = rt["q_rewind"].copy()
            self.grip_closed = True
            self.ratchet = None
            self.ratchet_count += 1
            # 위치 기준만 다시: 지금 손 위치 = 지금 TCP 위치 (회전 기준 R, T 의 회전은 유지)
            h = self.pos(st)
            if h is not None and self.ref is not None:
                self.ref["palm"] = h.copy()
                self.ref["T"] = self.ref["T"].copy()
                self.ref["T"][:3, 3] = K.fk(rt["q_rewind"], self.spec.tcp_offset)[:3, 3]
                self.offset = np.zeros(3)
                self.palm_prev = h.copy()
                self.last_good_p = self.ref["T"][:3, 3].copy()
            self.t_rot = None

    def update_yield(self, now):
        """닿으면 물러지기: 닫은 그리퍼에 걸리는 힘을 관절 오차로 보고 그 방향으로 명령을 옮긴다 (실제 로봇만)"""

        dt = 0.0 if self.t_yield is None else min(max(now - self.t_yield, 0.0), 0.1)
        self.t_yield = now
        if self.o.dry_run or not self.o.yield_on or dt == 0.0:
            return

        if not self.grip_closed:
            self.yield_q *= np.exp(-dt / YIELD_RELAX_SEC)          # 놓으면 원래 자세로
            return

        q_cmd = self.arm.q_cmd
        err = np.rad2deg(q_cmd - self.arm.read_joints())           # + : 명령이 실제보다 앞서 있음 (그쪽으로 밀고 있음)
        moving = np.abs(np.rad2deg(self.arm.q_target - q_cmd)) > YIELD_MOVING_DEG
        e = np.sign(err) * np.maximum(np.abs(err) - YIELD_DEADBAND_DEG, 0.0)
        e[moving] = 0.0
        lim = np.deg2rad(YIELD_MAX_DEG)
        self.yield_q = np.clip(self.yield_q - np.deg2rad(YIELD_GAIN * e * dt), -lim, lim)

    def check_tight(self, now):
        """닫은 채 돌리는 중인데 J6 이 명령을 못 따라감 → 다 조여진 것으로 보고 더 돌리지 않는다 (실제 로봇만)"""

        if self.o.dry_run or not self.grip_closed or self.twist_step == 0.0 and self.tight_since is None:
            self.tight_since = None
            return
        err = abs(np.rad2deg(self.arm.q_cmd[5] - self.arm.read_joints()[5]))
        if err > TIGHT_ERR_DEG:
            self.tight_since = self.tight_since or now
            if now - self.tight_since > TIGHT_SEC and not self.tight:
                self.tight = True
                self.tight_since = None
                # 밀고 있던 만큼 되돌려 힘을 푼다 (J6 명령을 실제 위치로)
                back = np.deg2rad(err) * np.sign(self.arm.q_cmd[5] - self.arm.read_joints()[5])
                self.twist_extra -= back
                self.warn = f"다 조여짐 (J6 오차 {err:.0f} deg) → 회전 정지. 손을 가운데로 돌리면 해제"
        else:
            self.tight_since = None

    def flex_dev(self, st, rr):
        """아래팔 기준 손목 [꺾기, 좌우] 기준 대비 변화 × 배율 (rad). 아래팔을 모르거나 손이 빠르게 이동 중이면 마지막 값"""

        dt = 0.0 if self.t_ang is None else min(max(st.t - self.t_ang, 0.0), 0.1)
        self.t_ang = st.t

        if st.wrist_ang is not None and self.hand_speed < WRIST_ANG_HOLD_SPEED:
            if rr["ang"] is None:                 # 기준 잡을 때 아래팔을 몰랐으면 지금 값을 (마지막 명령 유지) 기준으로
                rr["ang"] = st.wrist_ang - self.wrist_d
            d = st.wrist_ang - rr["ang"]
            max_step = np.deg2rad(WRIST_ANG_MAX_RATE_DEG_S) * dt
            self.wrist_d = self.wrist_d + np.clip(d - self.wrist_d, -max_step, max_step)

        db = [soft_deadband_vec(self.wrist_d[i:i + 1], WRIST_ANG_DEADBAND_DEG)[0] for i in range(2)]
        sgn = np.linalg.det(self.o.mirror)        # 좌우 반전이면 손 기준 회전 방향도 반대
        return sgn * FLEX_GAIN * db[0], sgn * DEV_GAIN * db[1]

    # --------------------------------------------------------

    def step(self, st):

        now = st.t
        self.last_st = st
        h = self.pos(st)
        self.track_hist.append("" if h is not None else self.lost_msg(st))
        if h is not None:
            self.palm_hist.append(h.copy())

        # ---------------- 그리퍼 ----------------
        if self.engaged and self.o.grip_follow and st.hand_valid and self.ratchet is None:
            if self.o.grip_mode == "hand" and st.hand_open is not None:
                g = float(np.clip((st.hand_open - HAND_GRIP_LO) / (HAND_GRIP_HI - HAND_GRIP_LO), 0.0, 1.0))
                if abs(g - self.grip_cmd) > HAND_GRIP_DEADBAND or g in (0.0, 1.0):
                    self.grip_cmd = g
                self.grip_closed = self.grip_cmd < GRIP_CLOSED_BELOW
                self.arm.set_gripper(self.grip_cmd)
            elif self.o.grip_mode in ("binary", "hand"):       # hand 인데 손 펴짐 값이 없으면 (가짜 조작자 등) 2단계로
                if self.grip_closed and st.grip_ratio > GRIP_OPEN_THRESH:
                    self.grip_closed = False
                elif not self.grip_closed and st.grip_ratio < GRIP_CLOSE_THRESH:
                    self.grip_closed = True
                self.arm.set_gripper(0.0 if self.grip_closed else 1.0)
            else:
                g = (st.grip_ratio - GRIP_CLOSE_RATIO) / (GRIP_OPEN_RATIO - GRIP_CLOSE_RATIO)
                self.arm.set_gripper(g)

        if not self.engaged:
            return

        if self.follower:                # 강체 연결에서 따라가는 팔: 목표는 이끄는 팔이 정함
            self.lost_since = None
            self.check_robot(now)
            return

        # ---------------- 자동 다시 잡기 진행 중: 손과 무관하게 로봇이 진행 ----------------
        if self.ratchet is not None:
            self.ratchet_step(st, now)
            self.check_robot(now)
            return
        self.check_tight(now)

        # ---------------- 추적 끊김 ----------------
        if h is None:
            if self.lost_since is None:
                self.lost_since = now
                self.held = False
            lost = now - self.lost_since
            if lost > LOST_HOLD_SEC and not self.held:
                self.arm.hold()
                self.held = True
            if lost > LOST_DISENGAGE_SEC:
                self.disengage(f"추적 끊김 → 추종 해제 ({self.lost_msg(st)})")
            return

        self.lost_since = None
        self.update_speed(st)

        # ---------------- 손가락 움직이는 중 → 팔 고정, 멈추면 기준 재설정 ----------------
        # (손이 빠르게 이동 중일 땐 grip ratio 흔들림으로 보고 고정 안 함)
        by_hand = self.o.grip_mode == "hand" and st.hand_open is not None
        sig = st.hand_open if by_hand else st.grip_ratio
        self.grip_hist.append((now, sig))
        t_old, r_old = self.grip_hist[0]
        rate = abs(sig - r_old) / max(now - t_old, 1e-3)

        if rate > (HAND_MOTION_RATE if by_hand else FINGER_MOTION_RATE) and self.hand_speed < FINGER_FREEZE_MAX_SPEED:
            self.finger_moving = True
            self.finger_quiet_since = None
            return

        if self.finger_moving:
            self.finger_quiet_since = self.finger_quiet_since or now
            if now - self.finger_quiet_since < FINGER_SETTLE_SEC:
                return
            self.finger_moving = False
            self.reanchor(st)
            return

        # 손 방향 추정이 크게 바뀐 채 유지됨 (뒤집힘 등) → 로봇을 돌리지 않고 기준만 새로
        if st.extra.get("rot_reset"):
            self.reanchor(st, keep_rot_offset=True)     # [absolute] 뒤집힌 추정 쪽으로 툴이 천천히 돌아가지 않게
            return

        # ---------------- 목표 관절 ----------------
        q = self.target_cartesian(st)
        if q is None:
            return
        self.update_yield(now)
        q = np.clip(q + self.yield_q, self.K.JOINT_MIN, self.K.JOINT_MAX)

        # 바닥/자기 충돌 체크
        # 범위를 벗어난 목표는 버리고 직전 목표 유지 (멈췄다 움직였다 반복하지 않게)
        problem = pose_problem(self.spec, q)
        if not problem and self.pair_check is not None:
            problem = self.pair_check(self, q)
        if problem:
            self.warn = f"작업 공간 밖 ({problem}) → 목표 무시"
            self.q_ik = self.arm.q_target.copy()     # IK 시작점을 마지막 정상 목표로 되돌림
            return

        if self.commit_fn is not None:
            problem = self.commit_fn(self, q)
            if problem:
                self.warn = f"연결 유지 불가 ({problem}) → 목표 무시"
                self.q_ik = self.arm.q_target.copy()
                return
        else:
            self.arm.set_target(q)

        self.check_robot(now)

    def check_robot(self, now):
        """모터 오류 / 명령-실제 오차 (실제 로봇만)"""

        if not self.o.dry_run:
            if now - self.fault_check_t > FAULT_CHECK_SEC:
                self.fault_check_t = now
                faults = self.arm.motor_faults()
                if faults:
                    detail = "; ".join(f"{j} {'/'.join(f)}" for j, f in faults.items())
                    self.disengage(f"모터 오류 {detail} → 추종 해제 (재실행 시 해제 가능)")
                    return

            err = np.max(np.abs(np.rad2deg(self.arm.read_joints() - self.arm.q_cmd)))
            if err > TRACKING_ERR_DEG:
                self.err_since = self.err_since or now
                if now - self.err_since > TRACKING_ERR_SEC:
                    self.disengage(f"관절 오차 {err:.0f}° (충돌/걸림?) → 추종 해제, 미는 힘 풂", release=True)
            else:
                self.err_since = None

    # --------------------------------------------------------

    def start_record(self, stamp):

        os.makedirs("teleop_logs", exist_ok=True)
        path = f"teleop_logs/teleop_{stamp}_{self.side}_{self.spec.name.lower()}.csv"
        self.rec_file = open(path, "w", newline="")
        self.rec_writer = csv.writer(self.rec_file)
        self.rec_writer.writerow(
            ["t", "engaged"] + [f"q{i + 1}_deg" for i in range(6)] + [self.arm.gripper_col]
            + ["palm_x", "palm_y", "palm_z", "grip_ratio"]
            + ["hand_valid", "hand_speed", "gain", "finger_moving", "tgt_x", "tgt_y", "tgt_z",
               "n_pts", "depth_normal", "msg", "warn", "hand_rx", "hand_ry", "hand_rz"]
            + [f"fb{i + 1}_deg" for i in range(6)]
            + ["mapping", "hand_vec_x", "hand_vec_y", "hand_vec_z", "flex_deg", "dev_deg",
               "cmd_flex_deg", "cmd_dev_deg", "twist_extra_deg", "t_cam_ms", "cam_age_ms", "ts_domain",
               "hand_open", "grip_cmd", "regrasp", "turned_deg"] + [f"yield{i + 1}_deg" for i in range(5)]
            + ["grab_ms", "proc_ms", "post_ms", "loop_ms"]      # 카메라 대기 / 추정 계산 / 직전 주기의 제어·그리기·기록 / 직전 주기 전체
        )
        print("기록 시작:", path)

    def stop_record(self):

        if self.rec_file is not None:
            self.rec_file.close()
        self.rec_file = self.rec_writer = None

    def record(self, st):

        if self.rec_writer is None:
            return

        palm = st.palm if st.hand_valid else [np.nan] * 3
        self.rec_writer.writerow(
            [f"{time.time():.3f}", int(self.engaged)]
            + [f"{v:.3f}" for v in np.rad2deg(self.arm.q_cmd)]
            + [self.arm.gripper_value()]
            + [f"{v:.4f}" for v in palm]
            + [f"{st.grip_ratio:.3f}" if st.grip_ratio is not None else ""]
            + [int(st.hand_valid), f"{self.hand_speed:.3f}", f"{self.gain:.2f}", int(self.finger_moving)]
            + ([f"{v:.4f}" for v in self.last_target[:3, 3]] if self.last_target is not None else [""] * 3)
            + [st.extra.get("n_pts", ""), int(bool(st.extra.get("depth_normal"))), st.msg, self.warn]
            + ([f"{v:.4f}" for v in self.K.rotvec_from_matrix(st.R_hand)] if st.hand_valid else [""] * 3)
            + [f"{v:.3f}" for v in np.rad2deg(self.arm.read_joints())]
            + [self.o.mapping]
            + ([f"{v:.4f}" for v in st.hand_vec] if st.hand_vec is not None else [""] * 3)
            + ([f"{v:.2f}" for v in np.rad2deg(st.wrist_ang)] if st.wrist_ang is not None else [""] * 2)
            + [f"{v:.2f}" for v in np.rad2deg(self.wrist_d)]
            + [f"{np.rad2deg(self.twist_extra):.2f}"]
            + self.cam_timing(st)
            + ["" if st.hand_open is None else f"{st.hand_open:.3f}", f"{self.grip_cmd:.3f}",
               "" if self.ratchet is None else self.ratchet["phase"], f"{self.turned_deg:.1f}"]
            + [f"{v:.2f}" for v in np.rad2deg(self.yield_q[:5])]
            + [f"{st.extra[k]:.1f}" if k in st.extra else "" for k in ("grab_ms", "proc_ms", "post_ms", "loop_ms")]
        )

    @staticmethod
    def cam_timing(st):
        """[카메라 timestamp (ms), 촬영 → 지금까지 지난 시간 (ms), timestamp domain]. 카메라 시계가 host 와 같은 축일 때만 지연을 적음"""

        t_cam = st.extra.get("t_cam_ms")
        dom = st.extra.get("ts_domain", "")
        if t_cam is None or not np.isfinite(t_cam):
            return ["", "", dom]
        age = f"{time.time() * 1e3 - t_cam:.1f}" if dom in ("global_time", "system_time") else ""
        return [f"{t_cam:.3f}", age, dom]

    # --------------------------------------------------------

    def panel(self, st, H, width=300):

        panel = np.zeros((H, width, 3), dtype=np.uint8)

        q_cmd = np.rad2deg(self.arm.q_cmd)
        q_fb = np.rad2deg(self.arm.read_joints())
        T = self.K.fk(self.arm.q_cmd, self.spec.tcp_offset)

        hand = "LEFT hand" if self.side == "left" else "RIGHT hand"
        lines = [
            (f"{self.spec.name}  <- {hand}", (0, 255, 255)),
            (">> ENGAGED" if self.engaged else "   IDLE (SPACE / " + ("1)" if self.side == "left" else "2)"),
             (0, 255, 0) if self.engaged else (0, 200, 255)),
            (f"hand {'OK' if st.hand_valid else '--'}  {st.msg}", (0, 255, 0) if st.hand_valid else (0, 0, 255)),
            (f"gain x{self.gain:.2f}  speed {self.hand_speed:.2f} m/s", (255, 255, 255)),
            self.rot_line(st),
            (f"depth N={st.extra['n_pts']}" if "n_pts" in st.extra else "", (200, 200, 200)),
            (f"grip {self.o.grip_mode} {'ON' if self.o.grip_follow else 'OFF'}"
             f"{'  ' + format(self.grip_cmd * 100, '.0f') + '%' if self.o.grip_mode == 'hand' else ''}"
             f"{'  CLOSED' if self.grip_closed else ''}", (255, 255, 255)),
            ("[fingers moving: arm hold]" if self.finger_moving else "", (0, 200, 255)),
            self.track_line(),
            self.jitter_line(),
            self.limit_line(T, q_cmd),
            ("REC" if self.rec_writer else "", (0, 0, 255)),
            ("     cmd     fb", (200, 200, 200)),
        ]
        for i in range(6):
            lines.append((f"J{i + 1} {q_cmd[i]:7.1f} {q_fb[i]:7.1f}", (255, 255, 255)))

        lines += [
            (f"TCP [m] {T[0, 3]:.3f} {T[1, 3]:.3f} {T[2, 3]:.3f}", (255, 255, 255)),
            (self.arm.gripper_text(), (255, 255, 255)),
        ]
        if st.grip_ratio is not None:
            lines.append((f"grip ratio {st.grip_ratio:.2f}", (200, 200, 200)))
        if self.warn:
            lines.append((self.warn_ascii()[:40], (0, 0, 255)))

        y = 22
        for text, col in lines:
            if text:
                cv2.putText(panel, text, (8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.47, col, 1, cv2.LINE_AA)
            y += 20

        if self.engaged:
            cv2.rectangle(panel, (0, 0), (width - 1, H - 1), (0, 255, 0), 3)

        return panel

    def rot_line(self, st):
        """손목 각도: 아래팔 기준 꺾기/좌우 (사람), 비틀기 속도 모드로 더 돌아간 양"""

        if st.wrist_ang is None:
            text = "flex/dev --"
        else:
            f, d = np.rad2deg(st.wrist_ang)
            text = f"flex {f:+3.0f} dev {d:+3.0f}"
        if abs(self.twist_extra) > 1e-3:
            text += f" tw{np.rad2deg(self.twist_extra):+.0f}"
        if self.turned_deg > 1.0:
            text += f" turned {self.turned_deg / 360.0:.2f} rev"
        if self.ratchet is not None:
            text += f" REGRASP:{self.ratchet['phase']}"
        elif self.tight:
            text += " TIGHT"
        if np.max(np.abs(self.yield_q)) > np.deg2rad(1.0):
            text += f" yield {np.rad2deg(np.max(np.abs(self.yield_q))):.0f}"
        if self.o.mapping == "absolute":
            text += f" CAL x{self.cal['scale']:.2f}" if self.cal is not None else " no cal"
        return (text, (200, 200, 200))

    def limit_line(self, T, q_deg):
        """한계에 걸려 더 못 가는 것 표시 (손을 더 움직여도 로봇이 안 움직이는 이유)"""

        hit = []
        if T[2, 3] < self.spec.ws_min[2] + 0.005:
            hit.append(f"Z floor {self.spec.ws_min[2]:.2f}")
        for j in range(6):
            if q_deg[j] <= self.K.JOINT_MIN_DEG[j] + 1 or q_deg[j] >= self.K.JOINT_MAX_DEG[j] - 1:
                hit.append(f"J{j + 1}")
        return (("LIMIT: " + " ".join(hit)) if hit else "", (0, 0, 255))

    def jitter_line(self):
        """손을 가만히 들고 있을 때 축별 손바닥 떨림 (body frame: 앞뒤=카메라 depth 축)"""

        if len(self.palm_hist) < 20:
            return ("", None)

        sd = np.std(np.array(self.palm_hist), axis=0) * 1000
        return (f"jitter mm F/B {sd[0]:.1f} L/R {sd[1]:.1f} U/D {sd[2]:.1f}", (200, 200, 200))

    def track_line(self):

        n = len(self.track_hist)
        if n == 0:
            return ("", None)

        fails = [m for m in self.track_hist if m]
        ok = 100.0 * (n - len(fails)) / n
        text = f"track {ok:3.0f}%"
        if fails:
            top = collections.Counter(fails).most_common(1)[0][0]
            text += f"  ({top})"

        col = (0, 255, 0) if ok > 90 else (0, 200, 255) if ok > 60 else (0, 0, 255)
        return (text, col)

    def warn_ascii(self):
        """OpenCV putText 는 한글 미지원 → 화면엔 영문 요약, 터미널엔 원문"""

        table = {
            "추적이 안": "Cannot engage: hand not tracked",
            "어깨가 안": "Cannot engage: shoulder not visible",
            "접힌 자세": "Folded -> press r (READY), then SPACE",
            "자세 이동": "Moving -> wait, then SPACE",
            "추적 끊김": "Tracking lost -> disengaged",
            "도달 한계": "Reach limit",
            "도달 불가": "Unreachable -> target ignored",
            "depth 방식": "Depth method changed -> SPACE",
            "모터 오류": "Motor fault -> disengaged (terminal)",
            "관절 오차": "Joint error too large -> disengaged",
        }
        if self.warn.startswith("작업 공간"):
            return "Rejected: " + self.warn[self.warn.find("(") + 1:self.warn.find(")")]

        for k, v in table.items():
            if self.warn.startswith(k):
                return v
        return self.warn


# ============================================================
# DUAL TELEOP (카메라 하나, 팔 여러 개)
# ============================================================

class Options:
    """양팔 공통 옵션 (키로 바꾸면 양팔 같이)"""

    def __init__(self, args):

        self.pos_scale = args.pos_scale
        self.rot_mode = args.rot
        self.adaptive = (ADAPTIVE_GAIN or args.adaptive) and not args.no_adaptive
        self.precision = False
        self.rot_deadband_full = args.rot_deadband
        self.precision_scale = args.precision_scale
        self.rel_fine = False            # 상대 정밀 모드 (f)
        self.rel_scale = args.rel_scale
        self.lock = False                # 강체 연결 (l)
        self.grip_mode = args.grip
        self.grip_follow = True
        self.mirror = np.diag([1.0, -1.0, 1.0]) if args.mirror else np.eye(3)
        self.mapping = args.map
        self.twist_boost = TWIST_BOOST
        self.auto_regrasp = AUTO_REGRASP and not getattr(args, "no_auto_regrasp", False)
        self.yield_on = YIELD and not getattr(args, "no_yield", False)
        self.abs_origin = ABS_ORIGIN.copy()
        self.abs_origin[2] = args.abs_origin_z
        self.dry_run = args.dry_run

    @property
    def scale(self):
        """상대 매핑의 위치 스케일 (정밀 모드면 × precision_scale)"""
        return self.pos_scale * (self.precision_scale if self.precision else 1.0)


def make_arm(robot, args, side, piper_cans):

    if robot == "piper":
        return PiperArm(
            can_name=piper_cans.get(side, "can0"),
            dry_run=args.dry_run,
            speed_percent=args.speed,
            follow=args.piper_ctrl == "follow",
            max_joint_vel_deg=args.max_vel,
            gripper_effort=GRIPPER_EFFORT,
            gripper_max_um=GRIPPER_MAX_UM,
            interp=not args.no_interp,
            name=f"PiPER-{side[0].upper()}",
        )

    can = args.right_can
    if can == "auto":
        can = find_can_by_usb_product(MILLY_CAN_USB)
    return MillyArm(
        product_id=args.milly_id,
        can_name=can,
        dry_run=args.dry_run,
        max_joint_vel_deg=args.max_vel,
    )


class DualTeleop:

    def __init__(self, args, tracker=None, arms=None):

        if getattr(args, "sim", False):          # MuJoCo 화면: 로봇에는 연결하지 않음
            args.dry_run = True
            if args.base_sep is None and args.right_base is None:
                args.base_sep = SIM_BASE_SEP
                print(f"[sim] base 배치가 없어 --base-sep {SIM_BASE_SEP} 로 가정합니다 (실제 배치를 재면 그 값을 넣으세요)")
        self.args = args
        self.o = Options(args)
        sides = ["left", "right"] if args.arms == "both" else [args.arms]

        side_robot = dict(SIDE_ROBOT, right=args.right_robot)

        # PiPER 가 쓰는 CAN (팔마다 어댑터 하나) — 어느 어댑터가 어느 팔인지 시작할 때 출력
        piper_cans = {}
        piper_sides = [sd for sd in sides if side_robot[sd] == "piper"]
        if not arms and not args.dry_run and piper_sides:
            piper_cans = resolve_piper_cans(
                piper_sides, {"left": args.left_can, "right": args.right_can}, PIPER_USB_PORT, PIPER_CAN_USB)
            for sd, can in piper_cans.items():
                print(f"{'왼팔' if sd == 'left' else '오른팔'} PiPER ← {can}")
            if len(piper_cans) == 2 and not any(PIPER_USB_PORT.values()) and "auto" in (args.left_can, args.right_can):
                print("[!] 좌우 CAN 을 USB 포트 순서로 정했습니다. 처음엔 --arms left 로 왼팔이 맞는지 확인하고 "
                      "PIPER_USB_PORT 에 포트를 적어 두세요 (scripts/check_can.sh)")

        self.arms = []
        for side in sides:
            robot = side_robot[side]
            arm = arms[side] if arms else make_arm(robot, args, side, piper_cans)
            self.arms.append(ArmTeleop(side, ROBOTS[robot], arm, self.o))

        self.tracker = tracker or HumanTracker(
            sides=sides,
            resolution=None if args.res == "auto" else tuple(int(v) for v in args.res.split("x")),
            fps=getattr(args, "camera_fps", None),
            camera_pitch_deg=args.camera_pitch,
            depth_preset=args.depth_preset,
            palm_method=args.palm,
            hand_model=getattr(args, "hand_model", None),
        )
        for a in self.arms:
            a.arm_len_fn = self.tracker.arm_length
        self.setup_pair_check(args)
        self.engage_at = None            # 추종 시작 카운트다운이 끝나는 시각 (perf_counter). None = 카운트 중 아님
        self.engage_sides = []
        if not hasattr(args, "engage_delay"):
            args.engage_delay = ENGAGE_COUNTDOWN_SEC
        if not hasattr(args, "view_scale"):
            args.view_scale = 1.0
        self.sim = None
        if getattr(args, "sim", False):
            # 시뮬레이션의 가상 팔은 준비 자세에서 시작한다 (실제 로봇은 접힌 자세에서 켜지므로 r 키로 옮겨야 하지만,
            # 여기서는 그 단계를 건너뛰어 SPACE 만 누르면 추종이 시작되게 함)
            for a in self.arms:
                q = np.deg2rad(a.spec.ready_deg)
                a.arm._q_cmd, a.arm._q_target = q.copy(), q.copy()
            self.setup_sim()
            self.msg = "SPACE: start following (click this window first)"
        self.recording = False
        self.rgbd = None                # RgbdRecorder (v 키)
        self.demo = None                # DemoRecorder (--demo-task): 추종 구간 하나 = episode 하나
        self.wrist_cams = {}
        self.cal_pending = 0            # k: 어깨 선 보정 뒤 필터가 다시 안정될 때까지 기다렸다가 손 위치 저장
        self.quit_armed_t = None
        self.msg = ""

    # --------------------------------------------------------

    def setup_pair_check(self, args):
        """
        양팔 충돌 검사 준비. 두 base 의 배치를 알아야 하므로 --base-sep 또는 --right-base 가 필요하다.
        실제 로봇 두 대를 쓰는데 배치를 주지 않으면 시작하지 않는다 (--no-arm-collision 으로만 끌 수 있음).
        """

        self._in_sync = False
        self.base_T = None
        self.clearance = None            # 가장 최근에 계산한 두 팔 사이 거리 (m)

        if len(self.arms) < 2:
            return
        if args.no_arm_collision:
            print("[!] 양팔 충돌 검사를 껐습니다 (--no-arm-collision). 두 팔의 작업 공간이 겹치지 않게 직접 관리해야 합니다.")
            return

        if args.right_base is not None:
            x, y, z, yaw = args.right_base
        elif args.base_sep is not None:
            x, y, z, yaw = 0.0, -abs(args.base_sep), 0.0, 0.0      # 오른팔 base 는 왼팔 base 의 오른쪽 (−Y), 같은 방향
        elif args.dry_run:
            print("[!] dry-run: base 배치 (--base-sep) 가 없어 양팔 충돌 검사 없이 실행합니다.")
            return
        else:
            raise SystemExit(
                "양팔을 실제로 움직이려면 두 base 의 배치가 필요합니다.\n"
                "  나란히 같은 방향: --base-sep <두 base 중심 사이 거리 m>\n"
                "  그 밖의 배치:     --right-base <x> <y> <z> <yaw_deg>  (왼팔 base 좌표계에서 본 오른팔 base)\n"
                "  검사 없이 실행:   --no-arm-collision  (권장하지 않음)")

        self.base_T = {"left": np.eye(4), "right": collision.base_transform(x, y, z, yaw)}
        self.arm_clearance = args.arm_clearance
        for a in self.arms:
            a.pair_check = self.pair_problem
        print(f"양팔 충돌 검사: 오른팔 base = 왼팔 base 기준 ({x:.3f}, {y:.3f}, {z:.3f}) m, yaw {yaw:.1f}°, "
              f"최소 거리 {self.arm_clearance * 100:.0f} cm")

    def pair_clearance(self, arm, q):
        """arm 이 q 로 갔을 때 다른 팔 (지금 명령 위치와 목표 위치 모두) 과의 최소 거리 (m)"""

        other = next(a for a in self.arms if a is not arm)
        mine = collision.arm_capsules(arm.K, q, arm.spec.tcp_offset, self.base_T[arm.side])
        return min(
            collision.clearance(mine, collision.arm_capsules(other.K, qo, other.spec.tcp_offset, self.base_T[other.side]))
            for qo in (other.arm.q_cmd, other.arm.q_target))

    def pair_problem(self, arm, q):
        """새 목표가 다른 팔에 너무 가까우면 이유 문자열. 이미 가까운 상태에서 멀어지는 목표는 허용 (빠져나올 수 있게)"""

        if self.o.lock:                  # 강체 연결 중에는 두 팔의 새 목표끼리 lock_commit 에서 검사
            return ""

        c_new = self.pair_clearance(arm, q)
        if c_new >= self.arm_clearance:
            self.clearance = c_new
            return ""
        c_now = self.pair_clearance(arm, arm.arm.q_target)
        if c_new > c_now + 1e-4:
            self.clearance = c_new
            return ""
        self.clearance = c_now
        return f"other arm {c_new * 100:.0f} cm"

    def setup_sim(self):
        """
        MuJoCo 화면 준비. 공식 PiPER 모델을 받아 두었으면 동역학 시뮬레이션 (sim_mujoco.py: 실제 외형, Gripper, 물체),
        없거나 --sim-simple 이면 막대 모델 (sim_view.py: 명령 관절각을 그대로 그림)
        """

        import sim_mujoco

        base_T = self.base_T or {a.side: np.eye(4) for a in self.arms}
        arms = [(a.side, a.K, a.spec.tcp_offset) for a in self.arms]
        all_piper = all(a.spec.name == "PiPER" for a in self.arms)

        if not self.args.sim_simple and all_piper and sim_mujoco.available():
            self.sim = sim_mujoco.SimProcess(arms, base_T, {a.side: a.arm.q_cmd for a in self.arms}, scene=self.args.scene)
            if hasattr(self.tracker, "feedback"):       # 시연용 가짜 조작자가 시뮬레이션 화면을 "보도록"
                self.tracker.feedback = self.sim.snapshot
            print("[sim] MuJoCo 동역학 시뮬레이션 (공식 PiPER 모델). 제어기 이득과 마찰은 모델의 값이며 실제 로봇에서 잰 값이 아닙니다.")
        else:
            if not self.args.sim_simple and all_piper:
                print("[sim] 공식 모델이 없어 막대 모델로 표시합니다. 받으려면: bash scripts/fetch_piper_mujoco_model.sh")
            self.sim = sim_view.SimView(arms, base_T)
            print("[sim] 막대 모델: 명령 관절각을 그대로 그립니다 (동역학/추종 오차 없음).")
        try:
            self.sim.open()
        except Exception as exc:                     # 화면이 없는 환경 등
            print(f"[!] MuJoCo 창을 열 수 없음 ({str(exc)[:80]}) → 창 없이 계속")
        print("[sim] 로봇에는 연결하지 않습니다.")

    def update_sim(self):

        if self.sim is None:
            return
        for a in self.arms:
            self.sim.set(a.side, a.arm.q_cmd, getattr(a.arm, "_gripper_ratio", None))
        if not self.sim.sync():
            print("[sim] MuJoCo 창이 닫힘 → 화면 없이 계속")
            self.sim.close()
            self.sim = None

    def sim_text(self):
        """화면 표시용: 시뮬레이션 팔이 명령을 얼마나 못 따라가고 있는지 (deg)"""

        fn = getattr(self.sim, "tracking_error_deg", None)
        if fn is None:
            return ""
        errs = [fn(a.side) for a in self.arms]
        return "  sim err " + "/".join("-" if e is None else f"{e:.1f}" for e in errs) + " deg"

    # ---------------- 양팔 묶음 모드 ----------------

    def prestep(self, states):
        """이번 프레임의 손 위치를 두 팔 모두에 먼저 넣는다 (상대 정밀 모드가 같은 프레임의 두 손을 쓰도록). 연결이 깨질 조건도 확인"""

        for a in self.arms:
            h = a.pos(states[a.side])
            if h is not None:
                a.h_now = h.copy()
        if self.o.lock and not all(a.engaged for a in self.arms):
            self.set_lock(False, states, reason="한쪽 팔 추종 해제")

    def rel_delta(self, arm, h):
        """
        상대 정밀 모드의 로봇 이동량 (기준 대비, m).
          Δ_self, Δ_other : 각 손이 자기 기준에서 움직인 양
          공통 c = (Δ_self + Δ_other)/2 → × s,   차이 d = (Δ_self − Δ_other)/2 → × s·rel_scale
        상대 팔이 추종 중이 아니면 보통의 고정 스케일
        """

        other = next(a for a in self.arms if a is not arm)
        d_self = h - arm.ref["palm"]
        if not other.engaged or other.h_now is None or getattr(other, "ref", None) is None:
            return d_self * self.o.scale
        d_other = other.h_now - other.ref["palm"]
        c, d = 0.5 * (d_self + d_other), 0.5 * (d_self - d_other)
        return self.o.scale * (c + self.o.rel_scale * d)

    def sync_reanchor(self, arm):
        """상대 정밀 모드에서 한 팔이 기준을 다시 잡으면 다른 팔도 같은 순간에 잡는다 (안 그러면 공통/차이 분해가 어긋나 로봇이 튐)"""

        if self._in_sync:
            return
        other = next(a for a in self.arms if a is not arm)
        st = getattr(other, "last_st", None)
        if other.engaged and st is not None and other.pos(st) is not None:
            self._in_sync = True
            try:
                other.reanchor(st)
            finally:
                self._in_sync = False

    def set_rel_fine(self, on, states):

        if on and (len(self.arms) < 2 or self.o.mapping == "absolute"):
            self.msg = "relative-fine mode: needs both arms and a relative mapping"
            return
        if on and self.o.lock:
            self.set_lock(False, states)
        self.o.rel_fine = on
        for a in self.arms:
            a.delta_fn = self.rel_delta if on else None
            a.on_reanchor = self.sync_reanchor if on else None
        self._in_sync = True             # 아래에서 두 팔을 모두 직접 다시 잡으므로 알림은 막음
        try:
            self.reanchor_engaged(states)
        finally:
            self._in_sync = False
        print(f"상대 정밀 모드: {'ON (차이 성분 x' + format(self.o.rel_scale, '.2f') + ')' if on else 'OFF'}")

    def world_tcp(self, arm, q):
        """공통 좌표계 (왼팔 base) 에서 본 TCP 4x4"""

        return self.base_T[arm.side] @ arm.K.fk(q, arm.spec.tcp_offset)

    def set_lock(self, on, states, reason=""):
        """강체 연결: 지금 두 TCP 의 상대 자세 T_rel = T_L⁻¹ · T_R 을 고정. 이끄는 팔 = 왼팔"""

        if on:
            if len(self.arms) < 2 or self.base_T is None:
                self.msg = "lock: needs both arms and base layout (--base-sep)"
                return
            if not all(a.engaged for a in self.arms):
                self.msg = "lock: engage both arms first"
                return
            if self.o.rel_fine:
                self.set_rel_fine(False, states)
            lead, fol = self.arms[0], self.arms[1]
            self.lock_rel = np.linalg.inv(self.world_tcp(lead, lead.arm.q_target)) @ self.world_tcp(fol, fol.arm.q_target)
            # 연결 순간의 거리보다 더 가까워지지만 않으면 허용 (두 Gripper 가 같은 부품을 잡고 있으면 이미 가까움)
            c0 = self.pair_clearance_q(lead, lead.arm.q_target, fol, fol.arm.q_target)
            self.lock_clear = min(self.arm_clearance, c0 - 0.005)
            fol.q_ik = fol.arm.q_target.copy()
            fol.follower, lead.commit_fn = True, self.lock_commit
            self.o.lock = True
            d = np.linalg.norm(self.lock_rel[:3, 3])
            print(f"강체 연결 ON: 두 TCP 사이 {d * 100:.1f} cm 고정, 왼손이 한 쌍을 움직임")
            return

        if not self.o.lock:
            return
        self.o.lock = False
        for a in self.arms:
            a.follower, a.commit_fn = False, None
        self.reanchor_engaged(states)    # 따라가던 팔의 기준을 지금 손 ↔ 지금 로봇으로 (풀 때 튀지 않게)
        print("강체 연결 OFF" + (f" ({reason})" if reason else ""))

    def pair_clearance_q(self, a, qa, b, qb):

        return collision.clearance(
            collision.arm_capsules(a.K, qa, a.spec.tcp_offset, self.base_T[a.side]),
            collision.arm_capsules(b.K, qb, b.spec.tcp_offset, self.base_T[b.side]))

    def lock_commit(self, lead, q_lead):
        """
        이끄는 팔의 새 목표 q_lead 에 맞는 따라가는 팔의 목표를 구해 둘 다 적용. 따라가는 팔이 갈 수 없으면 둘 다 적용하지 않음.
            T_follow = T_base_follow⁻¹ · (T_base_lead · FK(q_lead)) · T_rel
        6-DoF 두 대는 12 관절로 12 자유도 (절대 6 + 상대 6) 를 정하므로 여유가 없다. 그래서 통합 IK 를 따로 풀지 않고
        팔마다 IK 를 풀되, 상대 자세가 깨지는 해는 버리는 방식으로 상대 자세를 우선한다.
        """

        fol = self.arms[1]
        T = np.linalg.inv(self.base_T[fol.side]) @ self.world_tcp(lead, q_lead) @ self.lock_rel
        q, pe, re = fol.K.ik(T, fol.q_ik, fol.spec.tcp_offset)       # rest 항과 방향 양보 없이: 상대 자세가 목적
        if pe > LOCK_MAX_POS_ERR_M or np.rad2deg(re) > LOCK_MAX_ROT_ERR_DEG:
            return f"follower IK {pe * 1000:.1f} mm / {np.rad2deg(re):.1f} deg"
        problem = pose_problem(fol.spec, q)
        if problem:
            return f"follower {problem}"
        c = self.pair_clearance_q(lead, q_lead, fol, q)
        if c < self.lock_clear:
            return f"arms {c * 100:.0f} cm"

        self.clearance = c
        fol.q_ik = q
        lead.arm.set_target(q_lead)
        fol.arm.set_target(q)
        return ""

    def connect(self):
        """PiPER 먼저 (종료해도 자세 유지), Milly 나중. 하나라도 실패하면 이미 연결된 팔 정리 후 종료"""

        done = []
        try:
            for a in sorted(self.arms, key=lambda a: a.spec.name != "PiPER"):
                a.arm.connect()
                a.arm.start(initial_q=np.deg2rad(a.spec.ready_deg) if self.args.dry_run else None)
                done.append(a)
        except BaseException:
            for a in done:
                a.arm.stop()
            raise

    # ---------------- 모방학습용 시연 기록 ----------------

    def open_wrist_views(self):
        """
        손목 카메라를 열어 따로 창에 띄운다 (--no-wrist-view 로 끔). 시연 기록도 같은 카메라를 쓴다
        부품을 끼울 때 조작자가 그리퍼 끝과 소켓의 어긋남을 가까이서 볼 수 있게 하기 위함: 메인 카메라는 사람을 비추고,
        조작자가 로봇을 직접 볼 때는 그리퍼가 접촉 지점을 가린다
        """

        if getattr(self.args, "no_wrist_view", False) or self.wrist_cams:
            return
        try:
            self.wrist_cams, missing = demo_recorder.open_wrist_cameras([a.side for a in self.arms])
        except Exception as exc:
            print(f"[!] 손목 카메라를 열 수 없음 ({str(exc)[:60]}) → 손목 영상 창 없이 계속")
            return
        for m in missing:
            print(f"[!] 손목 카메라 없음: {m}")

    def show_wrist_views(self):
        """손목 영상 창: 화면 왼쪽 = 오른팔 (메인 영상과 같은 좌우), 십자선 = 영상 중심"""

        if not self.wrist_cams or getattr(self.args, "no_wrist_view", False):
            return
        tiles = []
        for sd in ("right", "left"):
            cam = self.wrist_cams.get(sd)
            if cam is None:
                continue
            img = cam.latest()[0]
            tile = np.zeros((360, 480, 3), np.uint8) if img is None else cv2.resize(img, (480, 360), interpolation=cv2.INTER_AREA)
            if cam.stale:                    # USB 끊김: 마지막 영상을 살아 있는 것처럼 보여 주지 않음
                tile = (tile * 0.3).astype(np.uint8)
                cv2.putText(tile, "NO SIGNAL", (120, 190), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (50, 50, 255), 3, cv2.LINE_AA)
            cv2.line(tile, (240, 165), (240, 195), (0, 255, 255), 1, cv2.LINE_AA)
            cv2.line(tile, (225, 180), (255, 180), (0, 255, 255), 1, cv2.LINE_AA)
            cv2.rectangle(tile, (0, 0), (150, 24), (0, 0, 0), -1)
            cv2.putText(tile, f"{sd.upper()} wrist", (8, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
            tiles.append(tile)
        if tiles:
            cv2.imshow("Wrist cameras", np.hstack(tiles))

    def setup_demo_recording(self):

        task = getattr(self.args, "demo_task", None)
        if not task:
            return
        sides = [a.side for a in self.arms]
        if not self.wrist_cams:
            self.wrist_cams, missing = demo_recorder.open_wrist_cameras(sides)
            for m in missing:
                print(f"[!] 손목 카메라 없음: {m} → 그 영상 없이 기록 (정책 학습에는 손목 영상이 필요함)")
        cams = ["main"] + [f"wrist_{sd}" for sd in sides if sd in self.wrist_cams]
        self.demo = demo_recorder.DemoRecorder(
            getattr(self.args, "demo_root", "demos"), task, sides, cams,
            save_depth=not getattr(self.args, "demo_no_depth", False),
            extra_meta=dict(
                dry_run=bool(self.args.dry_run), mapping=self.o.mapping, rot_mode=self.o.rot_mode,
                gripper_max_um=GRIPPER_MAX_UM, robots={a.side: a.spec.name for a in self.arms},
                wrist_serial={sd: c.serial for sd, c in self.wrist_cams.items()},
                wrist_res=list(demo_recorder.WRIST_RES),
                camera_pitch_deg=float(self.tracker.camera_pitch_deg), tilt_source=self.tracker.tilt_source,
            ))
        print(f"시연 기록: {self.demo.dir} (지금 {self.demo.n_saved()} 개). 추종 시작 = episode 시작, 추종 정지 = 저장, n = 방금 것을 실패로 표시")

    def demo_step(self, states, now):
        """메인 루프 한 바퀴마다. 추종 중인 팔이 있으면 episode 진행, 모두 멈추면 저장"""

        if self.demo is None:
            return
        any_engaged = any(a.engaged for a in self.arms)

        if any_engaged and not self.demo.active:
            self.demo.start_episode()
        elif not any_engaged and self.demo.active:
            path = self.demo.end_episode(success=True)
            if path:
                print(f"시연 저장: {path} ({len(os.listdir(os.path.join(path, 'main')))} 프레임), 누적 {self.demo.n_saved()} 개")
                self.msg = f"demo saved ({self.demo.n_saved()})  n = mark it failed"
            else:
                print("시연 버림 (1 초 미만)")
            return

        if not self.demo.active:
            return

        state, action, human = [], [], []
        for a in self.arms:
            gmax = float(getattr(a.arm, "gripper_max_um", GRIPPER_MAX_UM))
            g_meas = a.arm.gripper_value()
            g_meas = float(g_meas) / gmax if g_meas != "" else 0.0
            g_cmd = a.arm._gripper_ratio
            state += list(a.arm.read_joints()) + [g_meas]
            action += list(a.arm.q_target) + [g_meas if g_cmd is None else float(g_cmd)]
            st = states[a.side]
            ok = bool(st.hand_valid)
            human.append(np.r_[
                float(ok), st.palm if ok else [np.nan] * 3,
                (st.R_hand.ravel() if ok and st.R_hand is not None else [np.nan] * 9),
                st.grip_ratio if ok and st.grip_ratio is not None else np.nan, float(a.engaged)])

        fr = getattr(self.tracker, "last_frame", None)
        # copy: 이 배열 위에 나중에 화면 표시 (손 뼈대, 가상 로봇팔) 를 그린다. 기록기는 다른 thread 에서 늦게 저장하므로
        #       복사하지 않으면 표시가 같이 찍힌다 (2026-11-30 확인: episode 31 의 main 영상에 가상 로봇팔이 손을 가림)
        images = {"main": None if fr is None else fr.color.copy()}
        t_wrist = []
        for sd, cam in self.wrist_cams.items():
            img, t_img = cam.latest()
            images[f"wrist_{sd}"] = None if cam.stale else img       # 끊긴 동안은 그 step 의 손목 영상 없음 (has_wrist = False)
            t_wrist.append(t_img)
        self.demo.add(now, state, action, images, depth=None if fr is None else fr.depth_raw,
                      human=np.array(human, dtype=np.float32), t_wrist=np.array(t_wrist, dtype=np.float64),
                      t_main=np.float64(np.nan if fr is None else fr.t))

    def alert(self, kind):
        """알림음 (warning / error / start). 재생 프로그램이 없거나 --no-sound 면 아무것도 안 함. 0.7 초에 한 번만"""

        if getattr(self.args, "no_sound", False) or getattr(self.args, "dry_run", True):
            return                          # dry-run / 시뮬레이션 / 테스트에서는 소리 없음
        now = time.perf_counter()
        if now - getattr(self, "_alert_t", 0.0) < 0.7:
            return
        self._alert_t = now
        name = {"warning": "dialog-warning", "error": "dialog-error", "start": "complete"}[kind]
        path = f"/usr/share/sounds/freedesktop/stereo/{name}.oga"
        try:
            if os.path.exists(path):
                subprocess.Popen(["paplay", path], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except OSError:
            pass

    # ---------------- 추종 시작 카운트다운 ----------------

    def request_engage(self, sides, states):
        """추종 시작 요청. 카운트다운이 끝나는 순간의 손 위치가 기준이 된다 (delay 0 이면 지금 바로)"""

        delay = self.args.engage_delay
        if delay <= 0:
            for a in self.arms:
                if a.side in sides:
                    a.engage(states[a.side])
            return
        self.engage_sides = list(sides)
        self.engage_at = time.perf_counter() + delay

    def cancel_countdown(self, why=""):

        self.engage_at = None
        self.msg = f"start {why}" if why else ""

    def tick_countdown(self, states):

        if self.engage_at is None or time.perf_counter() < self.engage_at:
            return
        self.engage_at = None
        for a in self.arms:
            if a.side in self.engage_sides and not a.engaged:
                a.engage(states[a.side])          # 손이 안 보이면 engage 가 거부하고 warn 에 이유를 남김
        self.alert("start" if any(a.engaged for a in self.arms) else "error")

    def draw_countdown(self, img):

        if self.engage_at is None:
            return img
        left = self.engage_at - time.perf_counter()
        H, W = img.shape[:2]
        text = str(max(int(np.ceil(left)), 1))
        cv2.putText(img, text, (W // 2 - 40, H // 2 + 40), cv2.FONT_HERSHEY_SIMPLEX, 4.0, (0, 0, 0), 14)
        cv2.putText(img, text, (W // 2 - 40, H // 2 + 40), cv2.FONT_HERSHEY_SIMPLEX, 4.0, (0, 255, 255), 6)
        cv2.putText(img, "move hands to start pose (SPACE = cancel)", (W // 2 - 250, H // 2 + 90),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        return img

    def toggle_record(self):

        if self.recording:
            for a in self.arms:
                a.stop_record()
            self.recording = False
            print("기록 종료")
            return

        stamp = time.strftime("%Y%m%d_%H%M%S")
        for a in self.arms:
            a.start_record(stamp)
        self.recording = True

    def toggle_rgbd(self):
        """v: RGB-D 원본 (컬러 + 정렬된 depth + 시각) 기록. 로봇 명령과 무관"""

        if self.rgbd is not None:
            n, dropped = self.rgbd.close()
            print(f"RGB-D 기록 종료: {n} 프레임, 누락 {dropped} → {self.rgbd.dir}")
            self.rgbd = None
            return

        if not hasattr(self.tracker, "record_meta"):
            print("[!] 이 tracker 는 RGB-D 기록을 지원하지 않음")
            return
        path = os.path.join("teleop_logs", "rgbd_" + time.strftime("%Y%m%d_%H%M%S"))
        self.rgbd = RgbdRecorder(path, self.tracker.record_meta())
        print("RGB-D 기록 시작:", path)

    def milly_live(self):

        return any(isinstance(a.arm, MillyArm) and a.arm.enabled for a in self.arms)

    def draw_ghost(self, img, states):
        """
        카메라 화면의 손 위치에 가상 로봇을 겹쳐 그림 (ghost.py). 명령 관절각의 모델이며 실제 로봇을 잰 것이 아님

        추종 시작 순간의 손바닥 = 그리퍼 끝이 되도록 가상 base 를 놓고, 다음 추종 시작까지 그 자리에 고정
        추종 중: 손이 요구하는 위치 (X 표시) 와 그리퍼 끝이 벌어지면 로봇이 못 따라가는 중
        첫 추종 전: 지금 로봇 자세를 지금 손바닥에 붙여 미리 보기 (회색)
        (shoulder / absolute 매핑에서도 같은 식으로 놓는다 → 어깨가 움직이면 그만큼 어긋나 보인다)
        """

        tr = self.tracker
        intr, C = getattr(tr, "intr", None), getattr(tr, "C", None)
        if intr is None or C is None:                    # 가짜 조작자 (--demo) 는 카메라가 없음
            return

        use_target = getattr(self.args, "ghost", "target") == "target"
        for a in self.arms:
            st = states[a.side]
            # target: 추종 중에는 손이 요구한 IK 목표 (작업 공간·관절 한계로 잘린 뒤의 값) → 손과 벌어지면 한계 때문.
            # command: 지금 보내는 명령 → 지연까지 포함해 벌어짐. 추종 전에는 둘이 같다 (자세 이동 중 제외)
            q = a.arm.q_target if (use_target and a.engaged) else a.arm.q_cmd
            a.ghost_q = q
            palm_now = st.palm if st.hand_valid and st.palm is not None else None

            # 가상 base 는 추종을 시작한 순간 (손바닥 = 그리퍼 끝) 에 놓고, 다음 추종 시작까지 화면에 고정한다.
            # 기준 다시 잡기 (다시 잡기, 멈춤, 양보) 마다 옮기면 base 가 화면에서 튀어 실제 로봇 (base 고정) 과 다르게 보인다
            if a.engaged and a.ref is not None and "palm_abs" in a.ref and not getattr(a, "ghost_engaged", False):
                a.ghost_anchor = (a.ref["palm_abs"].copy(), a.ref["T"][:3, 3].copy())
            a.ghost_engaged = a.engaged
            anchor = getattr(a, "ghost_anchor", None)

            want_cam = None
            if anchor is not None:
                palm_ref, p_ref = anchor
                if a.engaged:
                    color = ghost.COL_HOLD if (a.held or a.warn) else ghost.COL_FOLLOW
                    if palm_now is not None and a.ref is not None and "palm_abs" in a.ref:
                        # 손이 요구하는 그리퍼 끝 위치 (배율 1 기준) 를 같은 가상 base 기준으로 표시
                        want = a.ref["T"][:3, 3] + self.o.mirror @ (palm_now - a.ref["palm_abs"])
                        want_cam = ghost.base_to_cam(want, C, palm_ref, p_ref, self.o.mirror)
                else:
                    color = ghost.COL_PREVIEW
            elif palm_now is not None:                   # 첫 추종 전: 지금 손바닥에 붙여 미리 보기
                palm_ref, p_ref = palm_now, a.K.fk(q, a.spec.tcp_offset)[:3, 3]
                color = ghost.COL_PREVIEW
            else:
                continue

            geo = ghost.ghost_geometry(a.K, q, a.spec.tcp_offset, C, palm_ref, p_ref, self.o.mirror)
            ghost.draw(img, intr, geo, ghost.limit_margin_deg(a.K, q), color=color, want_cam=want_cam, label=a.spec.name)

        # 옆에서 본 그림: 화면 아래 구석 (영상은 거울상이 아니므로 오른팔 = 화면 왼쪽)
        H, W = img.shape[:2]
        sw, sh = ghost.SIDE_SIZE
        for a in self.arms:
            st = states[a.side]
            want = None
            if a.engaged and a.ref is not None and "palm_abs" in a.ref and st.hand_valid and st.palm is not None:
                want = a.ref["T"][:3, 3] + self.o.mirror @ (st.palm - a.ref["palm_abs"])
            color = ghost.COL_PREVIEW if not a.engaged else ghost.COL_HOLD if (a.held or a.warn) else ghost.COL_FOLLOW
            origin = (8 if a.side == "right" else W - sw - 8, H - sh - 30)
            ghost.draw_side(img, origin, a.K, getattr(a, "ghost_q", a.arm.q_cmd), a.spec.tcp_offset, a.spec.ws_min, a.spec.ws_max,
                            desk_edge=a.spec.desk_edge, want=want, color=color, title=a.label)

    def draw(self, img, states, fps):

        if not getattr(self.args, "no_ghost", False):
            self.draw_ghost(img, states)
        self.tracker.draw(img, states, labels={a.side: a.spec.name for a in self.arms})

        H, W = img.shape[:2]
        lost = [sd[0].upper() for sd, cam in self.wrist_cams.items() if cam.stale]
        if lost:                                 # 조작자가 손목 영상 창을 안 보고 있어도 알 수 있게
            cv2.putText(img, f"WRIST CAMERA LOST: {' '.join(lost)}", (W // 2 - 190, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (50, 50, 255), 2, cv2.LINE_AA)

        tr = self.tracker
        head = (f"{'DRY-RUN  ' if self.args.dry_run else ''}fps {fps:4.1f}  scale {self.o.pos_scale:.2f}  "
                f"map {self.o.mapping.upper()}  rot {self.o.rot_mode.upper()}{'+BOOST' if self.o.twist_boost else ''}  "
                f"{'fixed' if self.o.mapping == 'absolute' else f'PRECISION x{self.o.precision_scale:.2f}' if self.o.precision else 'adaptive' if self.o.adaptive else 'fixed'}"
                f"{'  REL x' + format(self.o.rel_scale, '.2f') if self.o.rel_fine else ''}{'  LOCK' if self.o.lock else ''}"
                f"{'  MIRROR' if self.args.mirror else ''}")
        head2 = (f"cam {tr.width}x{tr.height} tilt {tr.camera_pitch_deg:.0f}/{tr.camera_roll_deg:.0f} ({tr.tilt_source})"
                 f"  body yaw {tr.body_yaw_deg:+.0f}  depth {tr.palm_method}"
                 + (f"  arms {self.clearance * 100:.0f} cm" if self.clearance is not None else "")
                 + self.sim_text())
        cv2.putText(img, head, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
        cv2.putText(img, head2, (8, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 200, 200), 1, cv2.LINE_AA)
        if self.msg:
            cv2.putText(img, self.msg, (10, H - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2, cv2.LINE_AA)

        # 카메라 영상은 거울상이 아님: 사람 왼손이 화면 오른쪽 → 왼손(PiPER) 패널을 오른쪽에
        panels = {a.side: a.panel(states[a.side], H) for a in self.arms}
        return np.hstack([p for p in [panels.get("right"), img, panels.get("left")] if p is not None])

    # --------------------------------------------------------

    def run(self):

        self.connect()

        self.open_wrist_views()
        self.setup_demo_recording()

        # 실제 로봇을 움직이는 실행은 항상 기록 (c 키를 잊거나 키가 안 먹어 기록이 없던 일: 2026-11-27). 끄려면 --no-record
        if not self.args.dry_run and not getattr(self.args, "no_record", False):
            self.toggle_record()

        win = "Dual Teleop"
        cv2.namedWindow(win, cv2.WINDOW_AUTOSIZE)

        t_prev = time.perf_counter()
        fps = 0.0
        last_warn = {a.side: "" for a in self.arms}
        lag_t = {a.side: 0.0 for a in self.arms}           # 추종 전 (r / z 이동, 대기) 명령-실제 오차를 마지막으로 알린 시각
        n_frames = 0
        auto_done = False
        post_ms = loop_ms = 0.0
        t_loop = time.perf_counter()
        timing = []                                         # 주기마다 (카메라 대기, 추정, 추정 뒤 단계, 주기 전체) ms

        try:
            while True:

                img, states = self.tracker.read()
                if img is None:                     # 기록 재생이 끝남
                    break
                t_read = time.perf_counter()
                for st in states.values():          # 직전 주기의 시간 (기록용): 추정 뒤 단계, 주기 전체
                    st.extra.update(post_ms=post_ms, loop_ms=loop_ms)
                timing.append((self.tracker.grab_ms, self.tracker.proc_ms, post_ms, loop_ms))
                if self.rgbd is not None:
                    self.rgbd.write(self.tracker.last_frame, C=self.tracker.C)
                self.prestep(states)
                for a in self.arms:
                    a.step(states[a.side])
                    a.record(states[a.side])
                    if a.warn and a.warn != last_warn[a.side]:
                        print(f"[!] {a.label}: {a.warn}")
                        # 조작자는 화면이 아니라 로봇을 보고 있음 → 소리로 알림 (추종 해제 = 오류음, 한계 = 경고음)
                        if a.engaged or "해제" in a.warn:
                            self.alert("error" if "해제" in a.warn else "warning")
                    last_warn[a.side] = a.warn

                    # 추종 전에는 check_robot 이 돌지 않음 → 팔이 명령을 따르지 않아도 조용했음 (2026-11-26 왼팔)
                    if not self.o.dry_run and not a.engaged:
                        q_c, q_a = np.rad2deg(a.arm.q_cmd), np.rad2deg(a.arm.read_joints())
                        t_now = time.perf_counter()
                        if np.max(np.abs(q_c - q_a)) > 5.0 and t_now - lag_t[a.side] > 1.0:
                            lag_t[a.side] = t_now
                            print(f"[!] {a.label}: 팔이 명령을 따르지 않음. 명령 {np.round(q_c, 1)} / 실제 {np.round(q_a, 1)} deg")

                self.update_sim()                # (61bc593 에서 실수로 빠졌던 줄: --sim 창이 갱신되지 않았음)
                self.demo_step(states, time.perf_counter())

                n_frames += 1
                if self.args.frames and n_frames >= self.args.frames:      # 자동 점검용: 정해진 프레임 수 뒤 종료
                    break
                # 시연/점검용: SPACE 를 누른 것과 같음. 기록 재생은 15 프레임째에 손이 안 보일 수 있어 손이 보일 때까지 다시 시도
                if self.args.auto_engage and (n_frames == 15 or (n_frames > 15 and self.args.replay and not auto_done)):
                    for a in self.arms:
                        if not a.engaged:
                            a.engage(states[a.side])
                    auto_done = all(a.engaged for a in self.arms)

                now = time.perf_counter()
                fps = 0.9 * fps + 0.1 / max(now - t_prev, 1e-3)
                t_prev = now

                if self.cal_pending:
                    self.cal_pending -= 1
                    if self.cal_pending == 0:
                        self.finish_calibration(states)

                if self.quit_armed_t is not None and now - self.quit_armed_t > QUIT_CONFIRM_SEC:
                    self.quit_armed_t = None
                    self.msg = ""

                self.tick_countdown(states)
                view = self.draw_countdown(self.draw(img, states, fps))
                if self.args.view_scale != 1.0:
                    view = cv2.resize(view, None, fx=self.args.view_scale, fy=self.args.view_scale, interpolation=cv2.INTER_LINEAR)
                cv2.imshow(win, view)
                self.show_wrist_views()
                key = cv2.waitKey(1) & 0xFF
                t_end = time.perf_counter()
                post_ms, loop_ms = (t_end - t_read) * 1e3, (t_end - t_loop) * 1e3
                t_loop = t_end

                if key in (ord("q"), 27):
                    if not self.milly_live() or self.quit_armed_t is not None:
                        break
                    # Milly 는 종료 시 SDK shutdown (감쇠 → 팔이 내려감) → 한 번 더 확인
                    self.quit_armed_t = now
                    self.msg = "Milly will power down (damping 10 s): support it or press z first. q again = quit"
                    print("[!] Milly 종료 시 10초 동안 감쇠 → 팔이 천천히 내려갑니다. 팔을 받치거나 z 로 접은 뒤 q 를 한 번 더")

                elif key == ord(" "):
                    if self.engage_at is not None:
                        self.cancel_countdown("canceled")
                    elif any(a.engaged for a in self.arms):
                        for a in self.arms:
                            a.disengage()
                    else:
                        self.request_engage([a.side for a in self.arms], states)

                elif key in (ord("1"), ord("2")):
                    side = "left" if key == ord("1") else "right"
                    for a in self.arms:
                        if a.side == side:
                            if self.engage_at is not None:
                                self.cancel_countdown("canceled")
                            elif a.engaged:
                                a.disengage()
                            else:
                                self.request_engage([side], states)

                elif key in (ord("r"), ord("z")):
                    self.engage_at = None            # 자세 이동을 시키면 시작 카운트다운은 취소
                    for a in self.arms:
                        if not a.engaged:
                            pose = a.spec.ready_deg if key == ord("r") else a.spec.zero_deg
                            a.arm.set_target(np.deg2rad(pose), max_vel_deg=SLOW_MOVE_VEL_DEG)

                elif key == ord("g"):
                    self.o.grip_follow = not self.o.grip_follow

                elif key == ord("o"):
                    modes = ["twist", "pitch", "arm", "yaw", "full", "off", "wrist"]
                    self.o.rot_mode = modes[(modes.index(self.o.rot_mode) + 1) % len(modes)]
                    self.reanchor_engaged(states)    # 기준 재설정 (튀지 않게)

                elif key == ord("m"):
                    self.o.mapping = MAPPINGS[(MAPPINGS.index(self.o.mapping) + 1) % len(MAPPINGS)]
                    for a in self.arms:
                        a.cal = None             # 손 위치 기준이 바뀌었으므로 absolute 보정 다시
                    self.reanchor_engaged(states)
                    print(f"위치 매핑: {self.o.mapping}")

                elif key == ord("t"):
                    self.o.twist_boost = not self.o.twist_boost
                    self.reanchor_engaged(states)
                    print(f"비틀기 boost: {'ON (x' + str(TWIST_BOOST_GAIN) + ' + 계속 회전)' if self.o.twist_boost else 'OFF (1:1)'}")

                elif key == ord("k"):
                    self.start_calibration()

                elif key == ord("a"):
                    self.o.adaptive = not self.o.adaptive
                    self.reanchor_engaged(states)

                elif key == ord("p"):
                    self.set_precision(not self.o.precision, states)

                elif key == ord("f"):
                    self.set_rel_fine(not self.o.rel_fine, states)

                elif key == ord("l"):
                    self.set_lock(not self.o.lock, states)

                elif key == ord("d"):
                    methods = ["region", "plane", "patch"]
                    self.tracker.palm_method = methods[(methods.index(self.tracker.palm_method) + 1) % len(methods)]
                    print(f"손바닥 depth: {self.tracker.palm_method}")
                    self.tracker.reset_filters()
                    for a in self.arms:
                        a.palm_hist.clear()
                        if a.engaged:
                            a.disengage("depth 방식 변경 → SPACE 로 다시 시작")

                elif key == ord("b"):
                    modes = ["hand", "binary", "proportional"]
                    self.o.grip_mode = modes[(modes.index(self.o.grip_mode) + 1) % len(modes)]

                elif key in (ord("["), ord("]")):
                    f = 0.8 if key == ord("[") else 1.25
                    self.o.pos_scale = float(np.clip(self.o.pos_scale * f, 0.1, 3.0))
                    self.reanchor_engaged(states)

                elif key == ord("c"):
                    self.toggle_record()

                elif key == ord("v"):
                    self.toggle_rgbd()

                elif key == ord("n") and self.demo is not None:
                    path = self.demo.mark_last_failed()
                    if path:
                        print(f"실패로 표시: {path}")
                        self.msg = "last demo marked as failed"

                elif key == ord("x"):
                    self.engage_at = None
                    for a in self.arms:
                        a.engaged = False
                        a.arm.emergency_stop()

        finally:
            for a in self.arms:
                a.engaged = False
                a.arm.hold()
            time.sleep(0.1)
            for a in self.arms:
                a.arm.stop()
                a.stop_record()
            if self.rgbd is not None:
                self.toggle_rgbd()
            if self.demo is not None:
                self.demo.close()
            for cam in self.wrist_cams.values():
                cam.close()
            if self.sim is not None:
                snap = self.sim.snapshot() if hasattr(self.sim, "snapshot") else None
                if snap and snap.get("assembly"):
                    r = snap["assembly"]
                    legs = ", ".join(f"{n} {'OK' if v['ok'] else 'X'} ({v['xy_mm']:.1f} mm, {v['tilt_deg']:.1f} deg)"
                                     for n, v in r["legs"].items())
                    print(f"[sim] 조립 판정 (실제 자세 기준): {'성공' if r['ok'] else '미완성'} — {legs}; "
                          f"상판 밀림 {r['top_shift_mm']:.1f} mm")
                self.sim.close()
            if getattr(self.tracker, "log", None):       # 시연용 가짜 조작자의 단계 기록
                print("[demo] 단계 기록 (s, 부품, 단계):", self.tracker.log)
            self.tracker.close()
            cv2.destroyAllWindows()
            if len(timing) > 30:
                g, p, q, l = np.median(np.array(timing[10:]), axis=0)
                print(f"주기 시간 (중앙값 ms): 카메라 대기 {g:.0f} + 추정 {p:.0f} + 제어·그리기·기록 {q:.0f} = {l:.0f}  →  {1e3 / max(l, 1e-3):.1f} Hz")
            print("종료 (PiPER 는 마지막 위치 유지)")

    def set_precision(self, on, states):
        """정밀 모드 전환. 기준을 지금 손 ↔ 지금 로봇 목표로 다시 잡으므로 전환 순간 로봇은 움직이지 않음"""

        if self.o.mapping == "absolute":
            self.msg = "precision mode: relative mapping only (m to switch)"
            return
        self.o.precision = on
        self.reanchor_engaged(states)
        print(f"정밀 모드: {'ON (x' + format(self.o.scale, '.2f') + ')' if on else 'OFF (x' + format(self.o.scale, '.2f') + ')'}")

    def reanchor_engaged(self, states):

        for a in self.arms:
            if a.engaged and a.pos(states[a.side]) is not None:
                a.reanchor(states[a.side])
            elif a.engaged:
                a.disengage("추적 끊김 → 추종 해제 (모드 변경)")

    def start_calibration(self):
        """k: 1) 양 어깨 선 → 정면 방향 보정 2) 잠시 뒤 [absolute] 팔 길이 scale + 지금 손 자세 = 지금 툴 자세"""

        if any(a.engaged for a in self.arms):
            self.msg = "Calibrate: stop following first (SPACE), then k"
            return

        yaw = self.tracker.calibrate_body(self.tracker.shoulders())
        if yaw is None:
            print("[!] 보정: 양 어깨가 보이지 않거나 너무 비스듬함 → 정면 방향 보정 생략 (카메라를 마주 보고 다시 k)")
        else:
            print(f"보정: 사람 정면 방향 {yaw:+.1f}° (카메라 기준)")
        for a in self.arms:
            a.palm_hist.clear()
        self.cal_pending = 10
        self.msg = "Calibrating: hold hands still in the neutral working pose"

    def finish_calibration(self, states):

        for a in self.arms:
            if not a.calibrate(states[a.side]):
                print(f"[!] 보정: {a.label} 손이 안 보여 저장 못 함")
        self.msg = ""


# ============================================================
# MAIN
# ============================================================

def main():

    ap = argparse.ArgumentParser(description="RealSense 사람 양손 → PiPER 양팔 실시간 교시")
    ap.add_argument("--arms", choices=["both", "left", "right"], default="both",
                    help="both: 양팔 / left: 왼손→왼팔만 / right: 오른손→오른팔만")
    ap.add_argument("--dry-run", action="store_true", help="로봇 연결 없이 실행")
    ap.add_argument("--demo", nargs="?", const="blocks", default=None, choices=["blocks", "assembly", "utter"],
                    help="카메라 없이 가짜 손으로 실행 (--sim 포함). blocks: 상자 집기 (기본), assembly: 소형 탁자 조립, utter: IKEA UTTER 탁자의 돌려 끼우는 다리 (2 개까지). 손 인식과는 무관")
    ap.add_argument("--scene", choices=["blocks", "table", "utter"], default="blocks",
                    help="--sim 의 작업대 위 물체. table: 조립용 소형 탁자 부품 (상판 + 다리 4)")
    ap.add_argument("--sim-simple", action="store_true",
                    help="--sim 에서 공식 모델 대신 막대 모델 사용 (명령 관절각만 그림)")
    ap.add_argument("--frames", type=int, default=0, help="이 프레임 수만큼 돌고 종료 (0 = 계속). 자동 점검용")
    ap.add_argument("--auto-engage", action="store_true",
                    help="시작 직후 추종을 자동으로 시작 (--dry-run / --sim / --demo 에서만 허용)")
    ap.add_argument("--sim", action="store_true",
                    help="MuJoCo 창에 양팔 모델을 띄워 명령대로 움직이는 모습을 봄 (로봇 연결 없음, --dry-run 포함)")
    ap.add_argument("--mirror", action="store_true", help="로봇이 사람을 마주 보고 있을 때 (좌우 반전)")
    ap.add_argument("--right-robot", choices=["piper", "milly"], default=SIDE_ROBOT["right"],
                    help="오른팔 로봇 (기본 piper = 양팔 PiPER, milly = 이전 구성)")
    ap.add_argument("--left-can", "--piper-can", dest="left_can", default=PIPER_CAN,
                    help="왼팔 PiPER CAN 이름 (auto: candleLight 어댑터, 둘이면 USB 포트 순 또는 PIPER_USB_PORT)")
    ap.add_argument("--right-can", "--milly-can", dest="right_can", default="auto",
                    help="오른팔 CAN 이름 (PiPER: auto = 남은 candleLight 어댑터 / Milly: auto = usctocan)")
    ap.add_argument("--demo-task", default=None,
                    help="모방학습용 시연 기록을 켜고 demos/<이름>/ 에 저장. 추종 시작 = episode 시작, 추종 정지 = 저장, n = 방금 것을 실패로 표시")
    ap.add_argument("--demo-root", default="demos", help="시연 저장 폴더")
    ap.add_argument("--demo-no-depth", action="store_true", help="시연 기록에서 메인 카메라 depth 를 저장하지 않음")
    ap.add_argument("--view-scale", type=float, default=VIEW_SCALE,
                    help="화면 창 확대 배율 (보이는 범위는 같고 크게만 보임)")
    ap.add_argument("--no-sound", action="store_true", help="알림음 끄기 (추종 시작, 작업 공간 한계, 추종 해제)")
    ap.add_argument("--no-record", action="store_true",
                    help="실제 로봇 실행 때 CSV 기록을 자동으로 시작하지 않음 (기본: 시작부터 기록, c 로 끊고 새 파일)")
    ap.add_argument("--engage-delay", type=float, default=ENGAGE_COUNTDOWN_SEC,
                    help="SPACE / 1 / 2 를 누른 뒤 추종 시작까지 기다리는 시간 (s). 끝나는 순간의 손 위치가 기준. 0 = 즉시 (이전 동작)")
    ap.add_argument("--base-sep", type=float, default=None,
                    help="두 로봇 base 중심 사이 거리 (m). 나란히 같은 방향으로 놓았을 때. 양팔 충돌 검사에 사용")
    ap.add_argument("--right-base", type=float, nargs=4, default=None, metavar=("X", "Y", "Z", "YAW_DEG"),
                    help="왼팔 base 좌표계에서 본 오른팔 base 위치 (m) 와 수직축 회전 (deg). --base-sep 대신")
    ap.add_argument("--arm-clearance", type=float, default=ARM_CLEARANCE_M, help="두 팔 모델 사이 최소 거리 (m)")
    ap.add_argument("--no-arm-collision", action="store_true", help="양팔 충돌 검사 끄기 (권장하지 않음)")
    ap.add_argument("--hand-model", choices=["wilor", "mediapipe"], default=None,
                    help="손 추정 모델 (기본 wilor: 손 방향이 뒤집히지 않음. 못 불러오면 mediapipe 로)")
    ap.add_argument("--ready-pitch", type=float, default=None, metavar="DEG",
                    help="READY 자세의 툴 기울기 (수평에서 아래로 deg). 90 = 지면에 수직 (바로 아래), 0 = 수평. 안 쓰면 45. PiPER 만")
    ap.add_argument("--no-yield", action="store_true",
                    help="닿으면 물러지기 (닫은 그리퍼에 힘이 걸리면 손목이 그 방향으로 따라감) 를 끔")
    ap.add_argument("--no-auto-regrasp", action="store_true",
                    help="닫은 그리퍼로 계속 돌릴 때 J6 한계에서 스스로 다시 잡는 동작 (열기 → 되감기 → 닫기) 을 끔")
    ap.add_argument("--no-interp", action="store_true",
                    help="100 Hz 명령의 목표 보간 끄기 (이전 동작: 느린 동작에서 비전 주기 계단 명령)")
    ap.add_argument("--milly-id", default=MILLY_PRODUCT_ID, help="Milly 제품 ID (팔에 각인, 예: MILLY_6TG5)")
    ap.add_argument("--speed", type=int, default=ROBOT_SPEED_PERCENT, help="PiPER 펌웨어 속도 비율")
    ap.add_argument("--max-vel", type=float, default=MAX_JOINT_VEL_DEG, help="관절 최대 속도 deg/s (양팔)")
    ap.add_argument("--pos-scale", type=float, default=POS_SCALE)
    ap.add_argument("--camera-pitch", type=float, default=CAMERA_PITCH_DEG,
                    help="카메라가 아래를 내려다보는 각도 (deg). 생략하면 IMU 로 자동")
    ap.add_argument("--res", default="auto", choices=["auto", "848x480", "640x480"],
                    help="카메라 해상도 (auto: 848x480, USB 2 면 640x480)")
    ap.add_argument("--map", choices=MAPPINGS, default=MAPPING,
                    help="위치 매핑: camera(카메라 기준 상대) / shoulder(어깨 기준 상대) / absolute(어깨 기준 절대, k 로 보정)")
    ap.add_argument("--abs-origin-z", type=float, default=ABS_ORIGIN[2],
                    help="[absolute] 사람 어깨 높이에 대응하는 로봇 z (m, base 바닥 = 0, 기본 0.3). 0 이면 손이 어깨보다 아래 = 작업대 아래")
    ap.add_argument("--piper-ctrl", choices=["follow", "movej"], default=PIPER_CTRL,
                    help="PiPER 제어: follow(MIT 고속 추종, Milly 와 같은 방식) / movej(이전 방식)")
    ap.add_argument("--rot", choices=["wrist", "twist", "pitch", "arm", "yaw", "full", "off"], default=ROT_MODE,
                    help="손 회전 추종: twist(비틀기만, 기본) / arm(아래팔 방향 = 접근 축, 손 비틀기 = 축 둘레) / wrist / yaw / full(손 방향 3축) / off")
    ap.add_argument("--rot-deadband", type=float, default=ROT_DEADBAND_FULL_DEG,
                    help="[--rot full] 이보다 작은 손 회전(deg)은 무시. 기본 0")
    ap.add_argument("--grip", choices=["hand", "binary", "proportional"], default=GRIP_MODE,
                    help="hand: 다섯 손가락 펴짐에 비례 (기본) / binary: 엄지-검지 2단계 / proportional: 엄지-검지 비례")
    ap.add_argument("--adaptive", action="store_true", help="속도 적응 스케일 켜기 (경로 의존, 기본 OFF)")
    ap.add_argument("--no-adaptive", action="store_true", help="속도 적응 스케일 끄기 (지금은 기본값, 이전 명령 호환용)")
    ap.add_argument("--rel-scale", type=float, default=REL_SCALE,
                    help="상대 정밀 모드(f 키)에서 두 손 사이가 변한 양에 곱하는 배율")
    ap.add_argument("--precision-scale", type=float, default=PRECISION_SCALE,
                    help="정밀 모드(p 키)에서 pos-scale 에 곱하는 배율")
    ap.add_argument("--palm", choices=["region", "plane", "patch"], default="region",
                    help="손바닥 depth: region(손바닥 영역 평균, 기본) / plane(영역 평면과 기준점 시선의 교점) / patch(중심 13x13)")
    ap.add_argument("--table-z", type=float, default=WORKSPACE_MIN[2],
                    help="그리퍼 끝 최저 높이 (m, 각 로봇 base 바닥면 = 0). 부품이 같은 면에 있으면 0.01 정도")
    ap.add_argument("--no-wrist-view", action="store_true", help="손목 카메라 영상 창을 띄우지 않음")
    ap.add_argument("--no-ghost", action="store_true", help="카메라 화면의 손 위치에 가상 로봇을 겹쳐 그리지 않음")
    ap.add_argument("--ghost", choices=["target", "command"], default="target",
                    help="가상 로봇이 그리는 관절각. target: 손이 요구한 IK 목표 (손에 붙어 보임, 기본) | "
                         "command: 속도 제한·보간을 거쳐 지금 로봇에 보내는 명령 (로봇이 가고 있는 곳, 약 0.1 s 늦음)")
    ap.add_argument("--camera-fps", type=int, default=None, choices=[30, 60],
                    help="메인 카메라 fps (기본: 60, 카메라가 못 내면 30)")
    ap.add_argument("--replay", default=None, metavar="DIR",
                    help="카메라 대신 RGB-D 기록 폴더 (teleop_logs/rgbd_*) 를 읽음. 로봇에 연결하지 않고 (--dry-run) "
                         "가상 팔이 준비 자세에서 시작. 화면 표시와 매핑을 로봇 없이 확인하는 용도")
    ap.add_argument("--desk-edge", type=float, default=None, metavar="M",
                    help="로봇 base 중심에서 로봇이 놓인 책상의 앞 가장자리까지 거리 (m). 주면 그리퍼가 책상 면 아래로 내려갈 때 "
                         "가장자리보다 앞에 있는 자세만 허용. --table-z 를 음수로 줄 때 필수")
    ap.add_argument("--assist", action="store_true",
                    help="교시 보조: 부품 축을 읽어 사람 명령과 융합 (assist.py). 지금은 --demo utter 에서만 (부품을 보는 카메라가 시뮬레이션에만 있음)")
    ap.add_argument("--assist-mode", choices=["split", "joint"], default="split", help="융합 방식 (fusion.fuse 의 mode)")
    ap.add_argument("--hand-noise", type=int, default=None, metavar="SEED",
                    help="[--demo utter] 가짜 조작자의 손 자세에 실제 손 추정 오차 (공개 데이터 HO-Cap 에서 잰 것) 를 시간 순서대로 더함")
    ap.add_argument("--depth-preset", default="medium_density",
                    choices=["medium_density", "high_accuracy", "default", "hand", "high_density"])
    args = ap.parse_args()

    if args.ready_pitch is not None:
        new = ready_pose_for_pitch(ROBOTS["piper"], args.ready_pitch)
        print(f"READY 자세 (툴 {args.ready_pitch:.0f} deg 아래): {new} deg  ← 이전 {ROBOTS['piper'].ready_deg}")
        ROBOTS["piper"].ready_deg = new

    if args.table_z < 0.0 and args.desk_edge is None:
        ap.error("--table-z 가 음수 (작업물이 로봇 책상보다 낮음) 이면 --desk-edge <base 중심에서 책상 앞 가장자리까지 m> 가 필요합니다. "
                 "그리퍼가 책상 면 아래로 내려갈 때 가장자리에 부딪치지 않게 하기 위함")
    for spec in ROBOTS.values():
        spec.ws_min[2] = args.table_z
        spec.desk_edge = args.desk_edge

    if args.replay:
        args.dry_run = True
    if (args.assist or args.hand_noise is not None) and args.demo != "utter":
        ap.error("--assist, --hand-noise 는 지금 --demo utter 에서만 쓸 수 있습니다. 로봇 쪽 부품을 보는 카메라와 그 보정이 정해지지 않았고, "
                 "융합한 명령은 실제 로봇에서 확인한 적이 없습니다")
    if args.auto_engage and not (args.dry_run or args.sim or args.demo):
        ap.error("--auto-engage 는 실제 로봇에서는 쓸 수 없습니다 (--dry-run, --sim, --demo 와 함께만)")

    tracker = None
    if args.demo:                                  # 카메라 없이: 가짜 손 + MuJoCo 시뮬레이션
        args.sim = True
        args.auto_engage = True                    # 궤적이 추종 시작 시점에 맞춰져 있어 자동으로 시작
        sides = ["left", "right"] if args.arms == "both" else [args.arms]
        if args.demo == "assembly":
            from demo_assembly import AssemblyOperator
            args.scene = "table"
            args.rot = "full"                      # 잡은 다리의 기울기를 손목 회전으로 바로잡으려면 회전 3자유도가 필요
            tracker = AssemblyOperator(sides)
            print("[demo] 소형 탁자 조립 시연 (가짜 조작자, 회전 모드 full). 카메라와 손 인식은 쓰지 않습니다.")
        elif args.demo == "utter":
            from demo_utter import UtterOperator
            args.scene = "utter"
            args.rot = "full"
            tracker = UtterOperator(sides)
            print("[demo] IKEA UTTER 탁자 (직접 만든 모델, 치수 일부 추정): 다리를 돌려 끼우는 시연 (가짜 조작자, 회전 모드 full).")
            print("       지금은 다리 2 개 (왼팔 1, 오른팔 1) 까지만 합니다. 나머지 2 개는 아직 실패합니다.")
        else:
            from demo_tracker import DemoTracker
            tracker = DemoTracker(sides)
            print("[demo] 카메라 없이 가짜 손 궤적으로 실행합니다 (추종은 자동으로 시작).")

    if args.demo:
        run_demo(args, tracker)
        return

    if args.replay:                                # 기록 재생: 카메라와 로봇 없이
        sides = ["left", "right"] if args.arms == "both" else [args.arms]
        tracker = HumanTracker(sides=sides, source=ReplaySource(args.replay), palm_method=args.palm,
                               hand_model=args.hand_model)
        d = DualTeleop(args, tracker=tracker)
        for a in d.arms:                           # 가상 팔을 준비 자세에서 시작 (실제에서는 r 키로 이동하는 자세)
            q = np.deg2rad(a.spec.ready_deg)
            a.arm._q_cmd, a.arm._q_target = q.copy(), q.copy()
        d.run()
        return

    DualTeleop(args, tracker=tracker).run()


def run_demo(args, tracker):
    """
    시연 모드 전용 루프. 영상 창 없이 MuJoCo 창 하나만 띄우고, 시뮬레이션을 교시 루프와 같은 프로세스에서
    한 프레임 (1/30 s) 씩 맞춰 진행한다 → 테스트에서 검증한 것과 같은 결과가 재현된다.
    (시뮬레이션을 별도 프로세스에서 실시간으로 돌리면 가짜 조작자와의 시간 어긋남 때문에 조립 시연이 3 번 중 1 번만 성공했다.)
    """

    import sim_mujoco

    if not sim_mujoco.available():
        raise SystemExit("공식 PiPER 모델이 필요합니다: bash scripts/fetch_piper_mujoco_model.sh")

    args.sim = False                               # DualTeleop 이 별도 프로세스 시뮬레이션을 만들지 않게
    args.dry_run = True
    if args.base_sep is None and args.right_base is None:
        args.base_sep = SIM_BASE_SEP
    d = DualTeleop(args, tracker=tracker)
    frame_dt = tracker.dt
    for a in d.arms:                               # 가상 팔을 준비 자세에서 시작 (실제에서는 r 키로 이동하는 자세)
        q = np.deg2rad(a.spec.ready_deg)
        a.arm._q_cmd, a.arm._q_target = q.copy(), q.copy()
    d.sim = sim_mujoco.InlineSim([(a.side, a.K, a.spec.tcp_offset) for a in d.arms], d.base_T,
                                 {a.side: a.arm.q_cmd for a in d.arms}, frame_dt=frame_dt, scene=args.scene)
    if hasattr(tracker, "feedback"):
        tracker.feedback = d.sim.snapshot
    helper = None
    if getattr(args, "assist", False) or getattr(args, "hand_noise", None) is not None:
        import sim_assist
        helper = sim_assist.SimAssist(d, tracker, d.sim.sim, assist=args.assist, mode=args.assist_mode, noise_seed=args.hand_noise)
    try:
        d.sim.open()
    except Exception as exc:
        print(f"[!] MuJoCo 창을 열 수 없음 ({str(exc)[:80]}) → 창 없이 계속")
    print("[demo] MuJoCo 창을 닫으면 끝납니다. 팔과 물체의 움직임은 시뮬레이션 계산 결과입니다 (로봇 연결 없음).")

    n, n_sub, shown, done_at = 0, max(1, int(round(frame_dt / d.arms[0].arm.command_dt))), 0, None
    last_warn = {a.side: "" for a in d.arms}
    try:
        while d.sim is not None:
            _, states = tracker.read()             # 실제 시간에 맞춰 기다림
            n += 1
            d.prestep(states)
            if n == 15:
                for a in d.arms:
                    a.engage(states[a.side])
            if helper is not None:                 # 단계 판단 · 부품 읽기를 갱신 (읽기는 0.5 s 마다)
                helper.tick(n, states)
                if n % 30 == 0 and helper.assist is not None:
                    print("[assist] " + "  |  ".join(f"{a.side[0].upper()} {helper.assist.text(a.side)[8:]}" for a in d.arms))
            for a in d.arms:
                a.step(states[a.side])
                for _ in range(n_sub):             # 100 Hz 명령 스레드가 하는 일을 프레임에 맞춰 직접 진행
                    a.arm._advance()
                if a.warn and a.warn != last_warn[a.side]:
                    print(f"[!] {a.label}: {a.warn}")
                last_warn[a.side] = a.warn
            d.update_sim()

            log = getattr(tracker, "log", [])
            for t, part, phase in log[shown:]:
                print(f"[demo] {t:6.1f} s  {part:5s} {phase}")
            shown = len(log)
            if getattr(tracker, "done", False) and done_at is None:
                done_at = n
                snap = d.sim.snapshot() if d.sim is not None else None
                if snap and snap.get("assembly"):
                    r = snap["assembly"]
                    legs = ", ".join(f"{k} {'OK' if v['ok'] else 'X'} ({v['xy_mm']:.1f} mm, {v['tilt_deg']:.1f} deg)"
                                     for k, v in r["legs"].items())
                    print(f"[sim] 조립 판정 (실제 자세 기준): {'성공' if r['ok'] else '미완성'} — {legs}; "
                          f"상판 밀림 {r['top_shift_mm']:.1f} mm")
                if snap and snap.get("utter"):
                    legs = ", ".join(f"{k} {'OK' if v['ok'] else 'X'} ({v['turns']:.2f} 바퀴, 깊이 오차 {v['depth_mm']:.1f} mm)"
                                     for k, v in snap["utter"]["legs"].items())
                    print(f"[sim] 조임 판정 (실제 자세 기준): {legs}")
            if args.frames and n >= args.frames:
                break
    except KeyboardInterrupt:
        pass
    finally:
        print("[demo] 종료", flush=True)
        # MuJoCo 창을 연 프로세스는 정리 과정에서 죽는 경우가 있어 (그래픽 라이브러리 종료 순서 문제) 바로 끝낸다.
        # 저장할 상태가 없는 시연 모드에서만 쓰는 방법이다.
        os._exit(0)


if __name__ == "__main__":
    main()
