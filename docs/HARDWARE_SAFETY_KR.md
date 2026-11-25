# 하드웨어 연결 순서와 안전 (HARDWARE_SAFETY_KR)

- 작성일: 2026-11-25. 상태: 절차 문서. 아래 스크립트는 모두 하드웨어 없이 작성했고 **실물에서 한 번도 실행하지 못했다 (HARDWARE_PENDING)**.
- 모든 명령은 저장소 최상위 폴더에서 실행한다.
- 원칙: 앞 단계가 통과해야 다음 단계로 간다. 로봇에 제어 명령을 보내는 단계(5단계부터)는 매번 사람이 주변을 확인하고 시작한다.
- 소프트웨어 정지 기능(`x` 키, 속도 제한, 작업 공간 제한)은 사람의 안전을 보장하지 않는다. 팔이 닿는 범위 안에 몸을 두지 않는다.

## 매뉴얼에서 확인한 주의 사항 (AgileX PIPER Product User Manual)

- 전원을 끊으면 팔이 disable 되어 떨어진다. 전원 차단은 비상 수단일 뿐 부상 방지용 안전 장치가 아니라고 매뉴얼이 명시한다.
- teaching(MIT) 모드에서 상위 제어 모드로 바꿀 때는 영점(접힌 자세)에서만 전환한다. 다른 자세에서 전환하면 disable 로 팔이 떨어질 수 있다.
- 동작 중이거나 정지 직후의 팔은 뜨겁다.
- 팔 한 대만 쓸 때는 CAN 종단 저항 스위치를 건드리지 않는다. 우리 구성(팔마다 USB-CAN 어댑터 1개)이 여기에 해당한다.

## 0단계: 도구 설치 (사용자가 직접, sudo 필요)

```bash
sudo apt update && sudo apt install -y git gh build-essential cmake python3-dev can-utils v4l-utils
```

- 시스템 패키지를 설치한다. kernel, 드라이버, firmware 는 바꾸지 않는다.
- RealSense udev 규칙이 없으면 IMU 와 일부 스트림에 권한 오류가 난다. 1단계에서 오류가 보이면 그때 설치 방법을 정한다.

## 1단계: 카메라 (로봇 전원 꺼 둠)

```bash
~/teleop_env/bin/python scripts/check_camera.py
```

| 확인 | 기대 | 다르면 |
|---|---|---|
| USB 종류 | 3.x | USB 3 포트와 케이블로 교체. 2.x 면 `--res 640x480` |
| fps | 30 근처, 프레임 번호 누락 0 | USB 대역폭, 다른 장치와 허브 공유 여부 확인 |
| timestamp domain | `global_time` 또는 `system_time` | 다른 값이면 Latency 를 카메라 timestamp 로 잴 수 없음 → 알려 주세요 |
| depth 유효 픽셀 | 장면에 따라 다름 | 0 % 에 가까우면 거리와 조명 확인 |
| IMU | 기울기 값 출력 | 읽지 못하면 udev 규칙 또는 D435(IMU 없음) |

## 2단계: 녹화와 재생 (로봇 전원 꺼 둠)

```bash
~/teleop_env/bin/python record_rgbd.py --seconds 10 --name check
```

```bash
~/teleop_env/bin/python replay_rgbd.py teleop_logs/<만들어진 폴더>
```

- 녹화 출력의 fps 와 누락 수, 재생 출력의 `valid_pct`, `proc_ms`, `cam_to_host_ms` 를 본다.
- 이어서 평가용 녹화를 남긴다: 손을 멈춘 자세(거리 3가지), 느린 직선 이동, 손목 회전 3축, 양손 접근, Gripper 개폐. 목록은 실험 계획 문서에서 확정한다.

## 3단계: CAN 인터페이스 (로봇 전원 켬, 제어 명령 없음)

1. USB-CAN 어댑터를 **하나만** 꽂고 어느 팔의 것인지 적는다. 그다음 두 번째를 꽂는다.
2. `bash scripts/check_can.sh` 로 인터페이스 이름과 USB 포트 경로를 확인한다.
3. 인터페이스를 올린다 (사용자가 직접, sudo 필요):

```bash
sudo ip link set can0 up type can bitrate 1000000
```

```bash
sudo ip link set can1 up type can bitrate 1000000
```

4. 좌우를 포트 경로로 고정하려면 `teleop.py` 의 `PIPER_USB_PORT` 에 적는다. 고정하지 않으면 포트 경로 순으로 왼쪽, 오른쪽이 정해지고 실행할 때 경고가 나온다.

## 4단계: Read-only Feedback (제어 명령 없음)

```bash
~/teleop_env/bin/python scripts/check_robot_feedback.py can0
```

- 기본 실행은 CAN 으로 아무것도 보내지 않고 듣기만 한다. `--query` 를 붙이면 조회 요청 3종(최대 속도, 최대 가속도, firmware 판)만 보낸다.
- 좌우 식별: 한쪽 팔을 손으로 조금 움직였을 때(disable 상태) 관절각이 바뀌는 인터페이스가 그 팔이다.

| 확인 | 기대 | 다르면 |
|---|---|---|
| Feedback 주기 | 200 Hz 근처 (issue #130 답변 기준, 미확인) | 0 이면 전원, 배선, bitrate |
| 우리 FK 와 팔이 보고한 끝단의 차이 | 1 mm, 0.5 deg 이내 | 구형 firmware 가능성 → `--query` 로 판 확인. S-V1.6-3 미만이면 DH offset 수정 필요 |
| 제어 모드 | teaching(0x02)이 아닐 것 | teaching 이면 5단계 전에 영점으로 옮김 |
| 오류 플래그 | 없음 | 내용을 보고 원인 확인 |

## 5단계부터: 제어 명령을 보내는 단계 (매번 함께 확인)

`teleop.py` 는 로봇에 연결할 때 현재 상태를 보여 주고 `y` 를 입력해야 모드 전환과 enable 을 보낸다. 거부하면 아무 명령도 보내지 않고 끝난다.

| 단계 | 내용 | 통과 기준 |
|---|---|---|
| 5 | `teleop.py --sim` 으로 카메라 입력 → MuJoCo 양팔 확인 (로봇 연결 없음) | 화면의 팔이 손을 따라감, 방향이 뒤집히지 않음, 경고 없음 |
| 6 | 한 팔만 enable. 추종 시작 없이 Feedback 과 자세 유지 확인 | 팔이 움직이지 않음, 오류 플래그 없음 |
| 7 | 단일 관절 저속 왕복 (속도 제한 낮춤) | 명령 대비 Feedback 오차와 지연 기록 |
| 8 | 한 팔 자유 공간 추종 (`--arms left`, `--max-vel` 낮춤) | 튐 없음, 보간 on/off 비교 기록 |
| 9 | 양팔 자유 공간 (`--base-sep` 필수) | 화면의 `arms NN cm` 가 실제 거리와 맞는지 눈으로 확인 |
| 10 | 물체 조작, 그 뒤 정밀 접촉 | 별도 계획 후 진행 |

- 6단계 이후의 구체적인 명령과 속도 값은 4단계 결과(firmware 판, Feedback 주기)를 보고 정한다. 지금 적으면 추측이 된다.
- 양팔 사이 충돌 검사(`collision.py`)가 있다. 실제 로봇 두 대로 실행하려면 `--base-sep <두 base 중심 거리 m>` 또는 `--right-base` 를 줘야 시작한다. 9단계 전에 두 base 사이 거리를 줄자로 재서 넣는다. 모델은 근사(capsule, dry-run 검증만)이므로 처음에는 두 팔을 멀리 둔다.

## 현재 코드가 로봇에 보내는 명령 (teleop.py, dry-run 이 아닐 때)

| 시점 | 명령 | 비고 |
|---|---|---|
| 연결 | 조회 요청 3종 | SDK 의 `ConnectPort()` 기본 동작 |
| 확인 `y` 이후 | (teaching 모드일 때만) EmergencyStop → DisableArm → 해제 | **이때 팔이 떨어질 수 있음** |
| | ModeCtrl(CAN 제어, MOVE J, MIT follow) | |
| | EnablePiper, GripperCtrl(enable) | 현재 자세에서 힘을 받음 |
| 추종 중 | ModeCtrl + JointCtrl + GripperCtrl, 100 Hz | 관절 속도 제한 60 deg/s (`--max-vel`) |
| `x` 키 | EmergencyStop | |
| 종료 | 마지막 위치 유지 | disable 하지 않음 |

`EndPoseCtrl` 은 쓰지 않는다.
