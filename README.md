# 양팔 실시간 교시 (RealSense 사람 양손 → PiPER 2대)

RealSense D435i 앞에서 사람이 양손으로 동작하면 두 로봇팔이 실시간으로 따라 움직입니다.

| 사람 | 로봇 | 연결 |
|---|---|---|
| 왼손 | 왼팔 **PiPER** (AgileX) | candleLight USB-CAN (`piper_sdk`) |
| 오른손 | 오른팔 **PiPER** (AgileX) | candleLight USB-CAN (`piper_sdk`), 팔마다 어댑터 하나 |

이전 구성 (오른팔 Milly) 은 `--right-robot milly` 로 그대로 쓸 수 있습니다. 아래 Milly 관련 설명은 그 경우에만 해당합니다.

**양팔 PiPER 의 CAN 구분**: 두 어댑터가 모두 candleLight 라 제품 이름으로는 구분되지 않습니다.
`bash scripts/check_can.sh` 로 USB 포트 경로를 확인해 `teleop.py` 의 `PIPER_USB_PORT` 에 적어 두면 고정됩니다.
비워 두면 USB 포트 경로 순으로 왼팔, 오른팔을 정하므로 **처음엔 `--arms left` 로 왼팔이 움직이는지 먼저 확인**하세요.
직접 지정은 `--left-can can0 --right-can can1`.

**목표 보간 (기본 ON, `--no-interp` 로 끔)**: 목표 관절값은 비전 주기 (약 20 Hz) 로만 바뀌고 명령은 100 Hz 로 나갑니다.
이전에는 느린 동작에서 "한 tick 이동 후 네 tick 정지" 가 반복됐습니다 (명령 tick 의 80 % 가 정지).
지금은 목표 갱신 간격 동안 등속으로 나눠 보냅니다. 대신 명령이 갱신 간격 하나 (약 50 ms) 만큼 늦습니다. 실제 로봇에서의 효과는 아직 확인 전입니다.

| 파일 | 내용 |
|---|---|
| `teleop.py` | 메인 실행 파일, 상단 `SETTINGS` 에 조정값, `ROBOTS` 에 로봇별 READY 자세·그리퍼 길이 |
| `human_tracker.py` | RealSense(color+depth) + MediaPipe Pose/Hands → 양손 위치·방향·그립 (손마다 필터 따로) |
| `piper_kin.py` / `milly_kin.py` | 기구학 FK/IK (PiPER: SDK DH, Milly: SDK URDF) — 둘 다 같은 base 좌표 (X 앞, Y 왼쪽, Z 위) |
| `arm_base.py` | 공통 제어 스레드 (관절 속도 제한, 모든 관절 같은 비율로 감속, 목표 보간) |
| `piper_arm.py` / `milly_arm.py` | 로봇별 연결/enable/명령 전송, PiPER 2대의 CAN 선택 |
| `tests/` | 카메라·로봇 없이 도는 검사 (`python -m pytest tests`) |
| `MILLY.urdf` | Milly URDF 사본 (MIT, Motomind) — SDK 가 설치되어 있으면 SDK 쪽 URDF 를 씀 |

## 연구 방향과 현재 상태 (2026-12-07)

**방향 (2026-12-06 결정)**: 카메라 맨손 교시로 긴 가구 조립을 할 때, VLM 이 지금 단계를 알아보고 그 단계에 맞는 접촉 보조 (끼우기, 나사 물리기, 조이기) 를 고르고,
끝났는지 확인한 뒤 다음으로 넘긴다. 사람은 큰 움직임만 준다.

**근거가 된 조사**
- 관련 논문 324 편의 목록과 분야별 메모: [papers/README.md](papers/README.md), `papers/notes/`
- 가장 가까운 36 편을 네 주장 (접촉 구간을 돕는다 / 단계에 맞춰 자동으로 고른다 / 끝을 자동으로 확인한다 / 카메라 맨손 입력) 으로 비교한 표: `papers/compare.html` (브라우저로 연다, 만드는 것은 `papers/build_compare.py`).
  네 가지를 모두 하는 논문은 없다. 가장 가까운 것은 DEFT-VLA, NestDex, ARCH, BATON 이다.
- 설계에 영향을 주는 사실: 끝 판정을 범용 VLM 에 맡기면 가구 조립 성공률이 0.80 에서 0.06 으로 떨어진다 (FurnitureVLA 의 비교군). 단계와 끝 판정은 학습시킨 모델로 한다.

**지금까지의 결과** (숫자와 실행 방법은 아래 각 절)
- 부품 축에 맞추는 기하 보조 (명령 융합) 는 공개 환경에서 학습된 copilot 에 크게 졌다 → "공개 환경에서의 비교: Residual Copilot"
- 다른 과제의 보조를 끼우면 이득이 거의 사라진다. 맞는 보조를 고르는 일에 값이 있다 → "보조를 잘못 골랐을 때"

**다음 할 일** (아직 하지 않은 것)
1. 카메라 수준의 손 오차 (공개 데이터 HO-Cap 에서 뽑은 것, `open_eval/make_noise_bank.py`) 를 조작자에 실어, 공개된 copilot 이 버티는지 잰다.
2. 세 과제를 한꺼번에 학습한 보조 하나 (고를 필요가 없는 것) 와 비교한다. 학습이 필요하다 (`third_party/Residual_Copilot/scripts/train.py`).
3. 한 과제 안의 단계 (맞추기 → 물리기 → 조이기) 를 틀렸을 때를 잰다. 지금의 결과는 "어느 과제인가" 를 틀린 경우뿐이다.
4. 단계 인식 (`vt_model/`) 을 보조 선택과 끝 확인에 연결한다.
5. 실제 로봇: 쓰는 팔에 손목 힘 센서가 있는지부터 확인한다. 로봇을 움직이는 실행은 사람이 안전 상태를 확인하며 한다.

**저장소에 없는 것**: 논문 PDF (`papers/pdf/`), 받은 공개 데이터 (`datasets/`), 남의 코드 (`third_party/`), 실행 결과 (`outputs/`, `open_eval/results/`), 학습 결과 (`vt_model/runs/`).

## 환경

`~/teleop_env` (Python 3.10, mediapipe 0.10.14, numpy 1.26, opencv 4.10, pyrealsense2, piper_sdk 0.6.2).

### Milly SDK 설치 (1회)

[motomind_milly_sdk_release](https://github.com/MotomindKR/motomind_milly_sdk_release) 의 Python 3.10 wheel 을 teleop_env 에 설치합니다.
`motomind_robot_model` (pinocchio 필요) 은 설치하지 않습니다 — teleop 은 실시간 관절 명령(`move_mit`)만 쓰고 IK 는 `milly_kin.py` 가 계산합니다.
`--no-deps` 는 mediapipe 가 쓰는 numpy 1.26 을 건드리지 않게 하기 위함입니다.

```bash
cd ~ && git clone https://github.com/MotomindKR/motomind_milly_sdk_release.git
~/teleop_env/bin/python -m pip install --no-deps ~/motomind_milly_sdk_release/dist/linux_x86_64/python3.10/motomind_milly_sdk-1.1.0-cp310-cp310-linux_x86_64.whl
~/teleop_env/bin/python -m pip install "pyyaml>=6.0"
~/teleop_env/bin/python -c "import motomind_milly as mm; print(mm.__version__)"
```

## 실행 순서

```bash
# 0) CAN 두 개 활성화 (sudo 필요, 재부팅/절전 후마다)
#    can0/can1 이름은 꽂힌 순서에 따라 바뀜 → teleop 이 USB 제품 이름으로 자동 선택 (PiPER = candleLight, Milly = usctocan)
#    PiPER 의 can_activate.sh 는 어댑터가 하나일 때만 동작하므로 직접 켬
for c in can0 can1; do sudo ip link set $c down; sudo ip link set $c type can bitrate 1000000; sudo ip link set $c up; done

# (1회) 카메라 IMU 권한 — 카메라 기울기 자동 보정에 필요. 설치 후 카메라를 뽑았다 다시 꽂기
sudo curl -fsSL -o /etc/udev/rules.d/99-realsense-libusb.rules https://raw.githubusercontent.com/IntelRealSense/librealsense/master/config/99-realsense-libusb.rules
sudo udevadm control --reload-rules && sudo udevadm trigger

# 1) [Milly 를 쓸 때만] 제품 ID 확인 (팔에 각인, 예: MILLY_6TG5) — 모터를 움직이지 않음
~/teleop_env/bin/motomind-milly-robots --interface can0 --interface can1

# 2) 로봇 없이 확인 — 화면에서 양손 좌표축/그립/목표 관절값이 자연스러운지
~/teleop_env/bin/python teleop.py --dry-run

# 3) 실제 로봇 — 처음엔 느리게, 한 팔씩
~/teleop_env/bin/python teleop.py --arms left  --max-vel 30      # 왼팔 PiPER 만 (어느 CAN 인지 확인)
~/teleop_env/bin/python teleop.py --arms right --max-vel 30 --right-can canX   # 오른팔 PiPER 만 (어댑터가 둘이면 CAN 지정)
~/teleop_env/bin/python teleop.py --max-vel 40 --table-z 0.01    # 양팔
```

`teleop.py` 의 `MILLY_PRODUCT_ID` 에 ID 를 적어 두면 `--milly-id` 는 생략 가능.

실제 로봇 첫 실행 절차: 실행 → `r` (양팔 READY 자세로 천천히 이동) → 카메라를 정면으로 보고 양손을 편한 작업 자세로 → `k` (보정) → `SPACE` (양팔 추종 시작) → 천천히 움직여 방향 확인.
한 팔만 시작/정지는 `1` (왼팔 PiPER) / `2` (오른팔 Milly).

## 손 추정, 그리퍼, 나사 돌리기 (2026-11-27)

| 항목 | 지금 기본 | 이전 방식으로 |
|---|---|---|
| 손 추정 모델 | **WiLoR** (`hand_wilor.py`). 같은 녹화에서 손 방향 뒤집힘 0 회 (MediaPipe 16 회), 좌우 손 혼동 0 회 (14 회), 속도 같음 (약 23 ms). 못 불러오면 MediaPipe 로 자동 전환. 어깨·팔꿈치는 MediaPipe Pose | `--hand-model mediapipe` |
| 그리퍼 | **다섯 손가락 펴짐에 비례** (주먹 = 닫힘, 다 폄 = 최대, 사이값 사용) | `--grip binary` 또는 `b` 키 |
| 닫은 채 계속 돌리기 | 그리퍼를 닫고 손목을 50 deg 넘게 비튼 채 있으면 툴이 계속 돈다. 손을 가운데로 돌리면 멈춤 | `t` 키 |
| 자동 다시 잡기 | 계속 돌리다 J6 한계에 닿으면 스스로 열기 → J6 150 deg 되감기 → 닫기 → 이어서 돌림. 그동안 J1 ~ J5 고정 | `--no-auto-regrasp` |
| 다 조여짐 | 닫은 채 돌리는 중 J6 이 명령을 8 deg 넘게 못 따라가는 상태가 0.4 s 지속되면 회전 정지 | |

검증 상태: 오른팔 실제 추종 1 회 (276 s 중 추종 200 s) — 손 유효 프레임 99.7 %, 닫은 채 돌린 누적 891 deg, 자동 다시 잡기 10 회. 허공 시험이고 다리를 쥐고 조인 적은 아직 없다.
"다 조여짐" 판정과 양팔, 왼손의 WiLoR 처리는 실제에서 미확인 (HARDWARE_PENDING). 비교 그래프: `teleop_logs/wrist_check/hand_estimator_comparison.pdf` (git 제외).

## 키

| 키 | 동작 |
|---|---|
| `SPACE` | 양팔 추종 시작/정지 (클러치). 하나라도 추종 중이면 모두 정지. 시작은 **3 초 카운트다운 뒤** (그동안 손을 작업 자세로, 다시 `SPACE` = 취소, `--engage-delay 0` = 즉시). 카운트가 끝난 순간을 기준으로 **상대 이동** → 시작 시 로봇이 튀지 않음 |
| `1` / `2` | 왼팔(PiPER) / 오른팔(Milly) 만 추종 시작/정지 |
| `r` / `z` | READY / ZERO(접힘) 자세로 천천히 이동 (추종 정지 상태인 팔만) |
| `g` | 그리퍼 추종 ON/OFF (부품을 잡은 채로 손가락을 자유롭게 하고 싶을 때 OFF) |
| `o` | 손 회전 추종 모드 전환: `twist`(기본, 비틀기만) → `yaw` → `full` → `off` → `wrist`(비틀기+꺾기+좌우) |
| `t` | 비틀기 boost ON/OFF (기본 OFF): ×1.5 + 50° 이상 비튼 채로 있으면 툴이 계속 회전 (다리 나사 돌리기 등) |
| `m` | 위치 매핑 전환: `camera`(기본) → `shoulder` → `absolute` (추종 중에도 가능, 튀지 않음) |
| `k` | 보정 (추종 정지 상태에서): 양 어깨 선으로 사람 정면 방향 보정 + [`absolute`] 팔 길이로 scale, 지금 손 자세 = 지금 툴 자세. 카메라를 정면으로 보고 팔·손이 다 보이게 |
| `b` | 그리퍼 `binary`(기본, 열림/닫힘) ↔ `proportional`(벌린 만큼) |
| `p` | 정밀 모드 ON/OFF: 위치 스케일 ×0.2 (`--precision-scale`). 전환할 때 기준을 다시 잡아 로봇은 그 자리에 있음. `absolute` 매핑에서는 쓰지 않음 |
| `a` | 속도 적응 스케일 ON/OFF (기본 OFF, `--adaptive` 로 켜고 시작) |
| `f` | 상대 정밀 모드 ON/OFF (양팔): 두 손이 같이 움직인 양은 그대로, 두 손 사이가 변한 양만 ×0.2 (`--rel-scale`) |
| `l` | 강체 연결 ON/OFF (양팔, `--base-sep` 필요): 두 TCP 의 상대 자세를 고정하고 왼손이 한 쌍을 움직임. 오른손은 그리퍼만 |
| `d` | 손바닥 depth 방식 `region`(기본, 영역 평균) → `plane`(영역 평면 ∩ 기준점 시선) → `patch`(중심 13x13) — 화면 `jitter` 비교용 |
| `[` `]` | 위치 스케일 ×0.8 / ×1.25 (정밀 조립은 작게) |
| `c` | CSV 기록 (`teleop_logs/teleop_<시각>_left_piper.csv`, `..._right_milly.csv`): 명령/실측 관절, 그리퍼, 손 위치, 손 속도/gain, 목표 TCP, 추적 메시지/경고, 카메라 timestamp 와 촬영 후 경과 시간(`cam_age_ms`) |
| `v` | RGB-D 원본 기록 (`teleop_logs/rgbd_<시각>/`): 컬러, 정렬된 depth, 프레임 시각. 아래 "녹화와 Offline Replay" 참고 |
| `x` | 비상정지 (PiPER EmergencyStop + Milly 전자식 정지 — 팔이 천천히 내려감) |
| `q` / `ESC` | 종료. PiPER 는 enable 유지 (마지막 위치), **Milly 는 SDK shutdown (10초 동안 감쇠 → 팔이 내려감)** → Milly 가 켜져 있으면 `q` 를 한 번 더 눌러야 종료. 먼저 `z` 로 접어 두는 것을 권장 |

클러치는 마우스를 들어 옮기는 것과 같습니다. 팔이 불편한 위치에 오면 `SPACE` 로 놓고, 손을 편한 곳으로 옮긴 뒤 다시 `SPACE`.

화면: 가운데 카메라 영상 (거울상 아님 → 사람 왼손이 화면 오른쪽), 오른쪽 패널 = PiPER(왼손), 왼쪽 패널 = Milly(오른손). 손 옆에 담당 로봇 이름 표시.

## 로봇 없이 MuJoCo 시뮬레이션으로 보기

```bash
bash scripts/fetch_piper_mujoco_model.sh   # 공식 PiPER 모델을 한 번 받아 둠 (약 34 MB, third_party/ 아래, Git 에 올라가지 않음)
python teleop.py --demo                    # 카메라 없이: 가짜 손 궤적 (집기 → 들기 → 손목 비틀기 → 내려놓기 → 양팔 접근)
python teleop.py --sim                     # 카메라로 내 손을 추적해 시뮬레이션의 양팔을 움직임 (로봇 연결 없음)
python teleop.py --sim --sim-simple        # 공식 모델 대신 막대 모델 (명령 관절각만 그림)
```

![시연 장면](docs/figures/sim_demo_lift.png)

- **모델**: MuJoCo Menagerie 의 `agilex_piper` (AgileX 공개 URDF 에서 만든 MJCF, MIT 라이선스). 실제 외형, Gripper 손가락, 관절 위치 제어기 포함.
  작업대 위에 상자 2 개와 막대 1 개 (자유 강체) 를 놓았다.
- **동역학을 계산한다**: 관절이 명령보다 늦게 따라오고, 물체와 닿으면 밀리고, 잡으면 마찰로 들린다. 영상 창 둘째 줄의 `sim err` 가 명령과 시뮬레이션 관절각의 차이 (deg).
- **실제 로봇과 같지 않다**:
  - 제어기 이득, 마찰, 관성은 Menagerie 모델의 값이고 실제 PiPER 에서 잰 값이 아니다. 여기서 본 지연과 오차를 실제 값으로 쓸 수 없다.
  - Gripper 가 잡는 힘은 임의로 정했다. 모델 기본값 (1 N 이하) 으로는 손목을 비틀 때 상자가 미끄러져 넘어졌고, 약 8 N 으로 올린 뒤 유지됐다.
  - Menagerie 모델은 구형 URDF 기준이라 joint2, joint3 영점이 신형과 2° 다르다. 명령에 +2° / −2° 를 더해 맞췄고, 보정 뒤 flange 위치 차이는 1.5 mm 이내 (테스트로 확인).
  - "시뮬레이션에서 잡혔다" 가 실물에서도 잡힌다는 뜻은 아니다. 손 추적 → Mapping → 손목 회전 → 파지의 흐름과 조작감을 미리 보는 용도.
- base 배치를 주지 않으면 0.5 m 간격으로 가정 (`--base-sep`). 물체 위치는 `sim_mujoco.py` 의 `OBJECTS`.
- `--demo` 는 영상 창 없이 MuJoCo 창 하나만 띄우고 시뮬레이션을 한 프레임씩 맞춰 돌린다 (창을 닫으면 끝). `--sim` 은 영상 창 + 별도 프로세스의 MuJoCo 창이고 `SPACE` 로 추종을 시작한다.

### 가구 조립 시연

```bash
python teleop.py --demo assembly             # 가짜 조작자가 소형 탁자를 조립 (약 70 초)
python teleop.py --sim --scene table         # 카메라로 내 손을 추적해 직접 조립해 보기
```

![조립 완료](docs/figures/sim_assembly_done.png)

- **부품**: 상판 (200 × 200 × 18 mm, 소켓 4 개) 과 다리 4 개 (지름 22 mm, 길이 120 mm). IKEA 의 실제 CAD 가 아니라, 상판에 다리를 끼우는 구조를 PiPER 의 도달 거리와 가반 하중에 맞게 줄여 기본 도형으로 만든 것이다. 소켓과 다리의 틈은 한쪽 2 mm.
- **체결 규칙 (나사 대신)**: 다리 끝이 소켓 중심에서 3 mm, 바닥에서 4 mm, 기울기 12° 이내로 들어오고 Gripper 가 손을 떼면 그 자리에 고정된다. 나사를 돌리는 동작과 끼워맞춤 힘은 계산하지 않는다. 소켓 벽과의 접촉은 계산하므로 어긋나면 벽에 걸린다.
- **가짜 조작자** (`demo_assembly.py`): 시뮬레이션에서 부품과 Gripper 위치를 읽고 차이를 줄이는 쪽으로 손을 움직인다 (사람이 화면을 보며 맞추는 것에 해당). 손 위치, 손목 회전, 손가락 벌림은 실제와 같은 Mapping → IK → 충돌 검사 → 명령 보간을 거친다. 카메라와 손 인식은 쓰지 않는다.
- **판정**: 체결 표시가 아니라 실제 자세로 한다 (다리 위치 2 mm, 기울기 2° 이내). 실제 창으로 3 번 실행해 3 번 모두 성공 (약 70 초, 상판 밀림 2 mm 이내).
- **만들면서 확인된 것**:
  - 45° 로 기운 Gripper 로 선 다리를 잡으면 다리가 7~8° 기운 채 들린다. 그대로 내리면 소켓 벽에 기대 서고 체결되지 않았다. **손목 회전 3자유도 (`--rot full`) 로 기울기를 바로잡아야** 들어갔다. 기본 모드 (`twist`) 로는 이 보정을 할 수 없다.
  - 잡고 있는 동안 체결시키면 Gripper 와 힘이 맞서 상판이 튕겨 나갔다 → 손을 뗀 뒤 체결되게 했다.
  - 시뮬레이션을 별도 프로세스에서 실시간으로 돌리면 가짜 조작자와의 시간 어긋남으로 3 번 중 1 번만 성공했다. 시연은 그래서 동기 실행으로 바꿨다. 사람이 직접 조작하는 `--sim` 에서는 사람이 보정하므로 사정이 다르지만, 지연에 민감하다는 신호다.
- **이 시연이 보여 주지 않는 것**: 손 인식의 떨림과 지연, 사람의 조작 능력, 실제 로봇의 추종 오차, 실제 부품의 끼워맞춤.

### IKEA UTTER: 돌려 끼우는 다리 (진행 중)

```bash
python teleop.py --demo utter                # 가짜 조작자가 다리 4 개를 돌려 끼움 (약 8 분)
python teleop.py --sim --scene utter         # 카메라로 직접 해 보기
```

상판 1 + 돌려 끼우는 다리 4. 공식 CAD 나 IROS 2026 대회의 시뮬레이션 자료가 아니라, 연구실 실물을 RealSense D435i 로 찍어 잰 치수로 직접 만든 모델이다 (`sim_utter.py`).

- **실측값** (A4 용지로 확인한 오차 약 3 %): 소켓 중심 간격 231 mm 정사각형, 소켓 안지름 39 / 바깥지름 48 / 높이 26 mm, 다리 길이 281 mm, 지름 23 mm (발 쪽) ~ 38 mm (나사 쪽), 삽입 깊이 약 16 mm, 조임 3 ~ 3.5 바퀴. **추정값**: 다리 질량 0.12 kg, 판 두께, 굵은 끝의 길이, 나사 마찰.
- 상판이 약 28 cm 정사각형이다. IKEA 제품 정보의 UTTER 탁자 (58 × 42 × 43 cm) 가 아니라 같은 이름의 의자 크기이며, 대회 대상이 어느 쪽인지는 확인하지 않았다.
- **나사 관절**: 맞물린 다리는 밀어도 들어가지 않고, 돌려야 한 바퀴에 5 mm 씩 들어간다. 나사산 형상과 조임 토크는 계산하지 않는다. 다리는 원기둥 두 개로 단순화했다 (실제는 원뿔형).
- **상태**: 다리 4 개가 모두 끝까지 조여진다 (지그 회전 포함. 각 3.21 바퀴, 깊이 오차 0.2 mm, 다리 하나에 시뮬레이션 시간 약 120 s). 화면 없이 동기 실행으로 1 회 확인한 결과이며, 자동 테스트는 첫 번째 다리만 검사한다.
- **PiPER 로 해 보니 필요했던 것** (시뮬레이션 한정):
  - Gripper 를 수평으로 두면 J4 와 J6 축이 겹치는 특이 자세라 돌릴 수 없었다 → 상판을 이젤처럼 30° 기울여 세움.
  - 두 base 간격 (0.5 m) 이 소켓 간격보다 넓어 소켓이 각 팔의 정면에서 13 cm 안쪽에 있다 → 끼울 때 J4 가 약 45° 돌아가고 J6 가 약 40° 밀린다. 왼팔은 J6 를 반대쪽 끝으로 감아서 잡아야 한계 (−120°) 에 닿지 않았다.
  - 굵은 나사 쪽 끝이 받침의 턱에 걸려 들어 올리지 못했다 → 받침을 굵은 끝에 맞게 바꾸고, 9 cm 들어 받침 위로 넘겨 옮김.
  - 위쪽 소켓은 30° 자세로 닿지 않는다 → 아래 2 개를 끝내면 지그가 상판을 180° 돌림.
  - J6 범위가 ±120° 라 한 번에 못 조인다 → 160° 씩 돌리고, 놓고, 되감아 다시 잡기를 8 번쯤 반복.
  - teleop 은 손 회전을 기준 대비로 다루므로 기준을 다시 잡지 않고 180° 넘게 돌리면 목표가 뒤집힌다.
  - 돌리는 동안 Gripper 는 소켓 축 위의 정해진 점에 둬야 했다. 다리 끝을 따라가게 하면 다리와 팔이 함께 흘렀다.
- **시뮬레이션을 맞추느라 정한 값** (실측 아님): Gripper 힘 25 N, 다리와의 접촉 강성, 미끄럼 보정 반복 10 회. 기본값에서는 손가락이 다리 속으로 파고들거나 다리가 Gripper 안에서 서서히 돌아갔다.

### 교시 보조 연결 (2026-12-06, 시뮬레이션에서만)

부품 축을 읽어 (③) 사람 명령과 융합하는 (④) 경로를 teleop 의 명령 경로에 이었다. `--demo utter` 에서만 켤 수 있다.

```bash
python teleop.py --demo utter --assist --hand-noise 0        # MuJoCo 창으로 보기 (이 경로는 창을 띄워 확인하지 못했다)
MUJOCO_GL=egl python scripts/assist_demo.py --assist --hand-noise 0 --out outputs/assist_demo/run.npz     # 창 없이 돌려 기록
MUJOCO_GL=egl python scripts/assist_demo.py --assist --hand-noise 0 --video outputs/assist_demo/run.mp4   # 영상으로
```

| 파일 | 하는 일 |
|---|---|
| `teleop.py` | `ArmTeleop.target_cartesian` 이 사람 목표 자세를 IK 에 넘기기 직전에 `assist_fn` 을 부른다. 작업 공간 · 충돌 · 관절 한계 검사는 융합 뒤에 그대로 한다 |
| `assist.py` | 읽은 축과 Gripper 상태로 구속 후보를 만들고, 후보마다 "지금 이 구속이 맞을 확률" 을 구해 `fusion.fuse` 로 합친다. 부품 이름 · 치수 · 배치는 들어가지 않는다 |
| `part_reader.py` | 카메라 영상의 부품 영역 → 축. 두 시점의 윤곽 평면을 합친다 (T-LESS 에서 잰 방법 그대로) |
| `sim_assist.py` | 시뮬레이션에만 쓰는 것: 작업대 카메라, 가짜 조작자의 손에 더하는 실제 손 추정 오차 (HO-Cap), 대신 넣은 값들 |
| `scripts/assist_demo.py`, `scripts/assist_video.py` | 창 없이 돌려 기록 · 영상 |

- **실제와 같은 코드**: 명령 융합, 축을 구하는 계산. **대신 넣은 것**: 부품 영역은 렌더러가 준다 (실제는 SAM 2.1), 받는 쪽 구멍의 축은 참값 + T-LESS 수준의 오차 (읽는 방법이 아직 없음), 단계 판단은 가짜 조작자의 단계 (학습한 VLM 은 실제 영상용).
- **실제 로봇에서는 켤 수 없게 막아 두었다.** 로봇 쪽 부품을 보는 카메라와 그 보정이 정해지지 않았고, 융합한 명령을 실제 로봇에서 확인한 적이 없다.
- 구조 문서의 식 (6) 과 달라진 점, 그 까닭은 `assist.py` 머리말에 있다 (단계 믿음을 구속의 가중치에 곱하면 켜고 끄는 구실을 못 함).
- 이 장면 (세운 상판 + 다리 받침) 은 실제 작업 모습이 아니다. 여기서 나온 수치는 이어 붙인 것이 도는지를 본 것이고 방법의 평가가 아니다.
- **돌려 본 결과 (2026-12-06, 다리 하나, 조건마다 한두 번)**: 손 오차 + 보조 끔 = 소켓을 빗나가 실패 (2 번 중 2 번). 손 오차 + 보조 켬 = 한 번은 조임 완료 (3.21 바퀴), 한 번은 2.51 바퀴에서 멈춤. 손 오차 없이 보조만 켬 = 실패 (명령 자세와 실제 자세의 차이를 다루는 세 방식 모두). 같은 설정으로도 결과가 갈린다.
- 이 장면으로는 더 진행하지 않는다. 비교는 관련 논문이 공개한 환경에서 한다 (Residual Copilot, TASC).

### 공개 환경에서의 비교: Residual Copilot (2026-12-06)

Sha et al., "Efficient and Reliable Teleoperation through Real-to-Sim-to-Real Shared Autonomy" (arXiv 2603.17016) 가 공개한 시뮬레이션에
우리 명령 융합을 copilot 으로 넣어 그 논문의 copilot 과 같은 조건으로 돌렸다. xArm7, Isaac Sim 5.1 / Isaac Lab, 과제는 너트 조이기 · 삽입 (틈 0.1 mm) · 기어 물리기,
조작자는 그 논문의 사람 대역 (kNNPilot: 실제 teleop 10 ~ 20 episode 로 만든 것).

```bash
# 설치 (한 번): third_party/Residual_Copilot 에 저장소를 받고  uv venv --python 3.11 --seed .venv && UV_HTTP_TIMEOUT=300 uv sync   (wheel 약 9.4 GB, 환경 19 GB)
cd third_party/Residual_Copilot && export LD_PRELOAD=/lib/x86_64-linux-gnu/libgomp.so.1
.venv/bin/python ../../open_eval/rc_play_fusion.py --task NutThread --pilot kNNPilot --copilot fusion --num_envs 64 --seed 1 --headless
#   --copilot none | fusion | fusion_fb | ResidualCopilot | ResidualBC,   --task NutThread | PegInsert | GearMesh
```

성공 수 (환경 64 개가 episode 하나씩, seed 1, 조작자 kNNPilot):

| 과제 | 조작자만 | 우리 융합 (`fusion`) | 우리 융합 + 실제 오차 되먹임 (`fusion_fb`) | 그 논문의 Residual Copilot |
|---|---|---|---|---|
| 너트 조이기 (NutThread) | 1 | 3 | 3 | 47 |
| 삽입 (PegInsert) | 7 | 13 | 7 | 61 |
| 기어 물리기 (GearMesh) | 0 | 1 | 0 | 63 |

- **우리 융합은 이 환경에서 그 논문의 방법에 크게 못 미친다.** 조작자만 돌린 것과의 차이도 표본 오차 안이다.
- 까닭 1: 융합은 "명령한 자세" 를 축에 맞추는데, 이 환경의 로봇은 힘에 따라 물러나므로 (admittance) 부품이 닿아 있는 동안 명령과 실제가 15 mm 안팎 벌어진다.
  실제 오차를 되먹이면 (`fusion_fb`) 너트와 볼트 축의 옆 거리가 9.2 → 2.2 mm 로 줄고 나사에 물리는 경우가 19 → 35 로 늘지만, 성공은 늘지 않았다.
- 까닭 2: 이 과제들은 허용 오차 (삽입 틈 0.1 mm) 가 부품 위치 관측의 잡음 (2 mm) 보다 훨씬 작다. 위치를 맞추는 것만으로는 들어가지 않는다.
  그 논문의 copilot 이 내는 값을 보면 (삽입): 옮기는 동안 낼 수 있는 최대 (3 cm) 로 구멍 쪽으로 끌고, 구멍 입구에서는 아래로 18 mm 만큼 눌러 닿는 힘을 두 배로 올리고,
  옆 · 회전으로 큰 값을 번갈아 낸다 (입구에서 머무는 시간 8.1 s → 1.8 s). 너트 조이기에서는 물린 뒤 고쳐 쥐며 돌리는 일을 빠르게 한다 (12.7 s 에 177 deg, 조작자만은 17 s 에 60 deg).
  즉 이득은 축 맞추기가 아니라 닿은 뒤의 동작 (누르기, 찾기, 고쳐 쥐기) 에서 나온다. 우리 설계는 그 방향 (축 방향 이동, 축 둘레 회전) 을 사람 몫으로 남긴다.
- 되먹임은 관측의 치우침 (2 mm) 까지 실제 부품에 그대로 옮긴다. 삽입에서는 부품을 구멍 벽 쪽으로 밀어 오히려 나빠졌다 (13 → 7).
- 조건: 조작자 한 종류 (kNNPilot), seed 하나, 환경 64 개. 잡음 · 지연 조작자와 GuidedDiffusion 비교군은 돌리지 않았다. 조작자 명령의 불확실도는 그 조작자의 teleop 자료에서 구했다 (9 ~ 10 mm, 2 ~ 4 deg).
- 이 PC (RTX 5090, driver 595) 에서는 Isaac Sim 5.1 의 카메라 렌더링이 시작하다 죽는다 → 그 저장소의 `play.py --record` 를 쓰지 못해 `open_eval/rc_play_fusion.py` 가 같은 순서로 환경을 만들어 성공을 센다.
- 그 저장소에는 license 파일이 없다 (`pyproject.toml` 에는 Apache-2.0 으로 적혀 있음). `third_party/` 는 git 이 추적하지 않는다.
- **영상으로 보기**: Isaac Sim 의 renderer 를 못 쓰므로 (Vulkan 을 NVIDIA 장치로만 좁혀도 같은 자리에서 죽고, Storm renderer 는 멈춘다),
  물리만 돌리면서 로봇 · 부품의 형상 (USD 에서 꺼냄) 과 step 마다의 자세를 적어 두고 MuJoCo 로 다시 그린다. 물리를 다시 계산하지 않는다.
  ```bash
  cd third_party/Residual_Copilot      # 1) 기록: --no_rand 면 환경 i 가 늘 같은 처음 상태에서 시작한다 (경우끼리 나란히 놓을 수 있음). 한꺼번에 4 개까지만 띄운다
  .venv/bin/python ../../open_eval/rc_play_fusion.py --task NutThread --pilot kNNPilot --copilot ResidualCopilot --num_envs 6 --no_rand --headless --replay ../../open_eval/results/rc/replay_NutThread_ResidualCopilot.npz --replay-envs 6
  cd ../..                             # 2) 그리기
  MUJOCO_GL=egl ~/teleop_env/bin/python open_eval/rc_replay_video.py --inputs open_eval/results/rc/replay_NutThread_{none,fusion,fusion_fb,ResidualCopilot}.npz \
      --labels "조작자만" "우리 융합" "우리 융합 + 되먹임" "그 논문의 copilot" --env 1 --out outputs/rc_video/NutThread_compare.mp4
  ```

#### 보조를 잘못 골랐을 때 (2026-12-07)

"단계 · 과제를 알아보고 맞는 접촉 보조를 고른다" 는 것에 값이 있는지 보려고, 그 논문이 과제마다 따로 학습해 공개한 copilot 을 다른 과제에 끼워 돌렸다
(`--copilot-task`). 세 과제의 관측 (35) 과 출력 (7) 크기가 같아 그대로 끼워진다. 64 회 가운데 성공한 횟수 (괄호는 성공한 것의 걸린 시간 중앙값):

| 과제 \ 끼운 보조 | 없음 | 끼우기용 | 기어용 | 너트용 |
|---|---|---|---|---|
| 끼우기 (PegInsert) | 7 (13.3 s) | **61** (7.0 s) | 2 | 0 |
| 기어 (GearMesh) | 0 | 10 (17.8 s) | **63** (7.6 s) | 11 (18.0 s) |
| 너트 (NutThread) | 1 | 0 | 0 | **47** (25.5 s) |

- 맞는 보조와 틀린 보조의 차이는 모든 칸에서 크다 (Fisher 정확 검정 p < 1e-20). 틀린 보조로는 맞는 보조의 이득이 거의 다 사라진다.
- 틀린 보조가 보조 없음보다 나쁜 칸이 있다: 끼우기에 너트용 0 / 64 vs 없음 7 / 64 (p = 0.013). 기어에서는 틀린 보조도 없음보다 낫다 (10 ~ 11 vs 0, p ≈ 0.001).
- 조건: 조작자 kNNPilot, seed 1, 조합마다 64 회 한 번씩. 대각선과 "없음" 은 2026-12-06 의 결과를 그대로 썼다.
- 읽을 때 주의: 이것은 "어느 과제인가" 를 틀렸을 때다. 한 과제 안의 단계 (맞추기 → 물리기 → 조이기) 를 틀렸을 때가 아니고, 과제마다 부품의 크기 · 위치가 달라 그 차이도 섞여 있다.
  세 과제를 한꺼번에 학습한 보조 하나 (고를 필요가 없는 것) 와는 아직 비교하지 않았다.

```bash
bash open_eval/rc_run_cross.sh 1 NutThread:PegInsert NutThread:GearMesh PegInsert:NutThread     # <seed> <과제:보조를 학습한 과제> ..., 한 번에 4 개 이하
```

## 녹화와 Offline Replay

카메라 입력을 그대로 저장해 두고, 카메라와 로봇 없이 같은 영상으로 추정을 다시 돌린다 (설정이나 모델을 바꿔 가며 비교하기 위함).

```bash
python record_rgbd.py --name static_1m          # 로봇 없이 녹화. SPACE 시작/정지, q 종료
python record_rgbd.py --name slow_reach --seconds 20
python replay_rgbd.py teleop_logs/rgbd_<시각>_static_1m                    # 기본 설정으로 다시 처리
python replay_rgbd.py teleop_logs/rgbd_<시각>_static_1m --palm plane --tag plane
```

- `record_rgbd.py` 는 로봇에 연결하지 않고 어떤 명령도 보내지 않는다. `teleop.py` 실행 중에는 `v` 키로 같은 형식의 기록을 남긴다.
- 저장 내용: 컬러(JPEG 품질 95, `--lossless` 면 PNG), 컬러에 정렬된 depth(16 bit PNG, 무손실), 프레임마다 host 시각과 카메라 timestamp,
  카메라 intrinsics, 카메라 → body 회전(어깨 선 보정 시점 포함). 형식 설명은 `rgbd_io.py` 머리말.
- `replay_rgbd.py` 출력: `replay_<tag>.csv` (프레임별 손바닥 위치, 손 방향, grip), `replay_<tag>.json` (유효 비율, 놓친 횟수, 프레임 간 위치/방향 변화,
  계산 시간, 촬영 → 수신 지연). 지표의 뜻은 파일 머리말.
- 용량: 848x480 합성 영상으로 잰 값이 JPEG 약 12 MB/s, PNG 약 29 MB/s (30 fps, 누락 0). 실제 영상에서는 다를 수 있다.
- 기록 폴더는 `.gitignore` 의 `teleop_logs/` 아래라 Git 에 올라가지 않는다.

## 모방학습 (시연 기록 → 학습 → 실행)

상태: 기록기·변환기·학습은 가짜 시연으로 끝까지 확인 (SIMULATION_ONLY). 실행기는 안전 검사 테스트만 통과, 실제 로봇에서는 그림자 모드도 아직 미확인 (HARDWARE_PENDING).

```bash
# 1. 시연 기록 (teleop 환경). 추종 시작 = episode 시작, 추종 정지 = 저장, n = 방금 것을 실패로 표시
~/teleop_env/bin/python teleop.py --base-sep 0.35 --demo-task leg_pick

# 2. LeRobot 데이터셋으로 변환 (학습 환경 ~/lerobot_env: lerobot 0.7, torch, piper_sdk, pyrealsense2)
~/lerobot_env/bin/python scripts/demos_to_lerobot.py demos/leg_pick --out datasets/leg_pick --task-text "pick up the table leg"

# 3. 학습 (RTX 5090 에서 ACT 약 20 step/s)
~/lerobot_env/bin/lerobot-train --dataset.repo_id=local/leg_pick --dataset.root=datasets/leg_pick \
    --policy.type=act --policy.device=cuda --policy.push_to_hub=false --output_dir=outputs/leg_pick --steps=50000 --batch_size=8

# 4. 그림자 모드: 로봇 상태와 손목 영상을 읽어 정책이 낼 목표만 계산 (CAN 으로 아무것도 보내지 않음)
~/lerobot_env/bin/python run_policy.py outputs/leg_pick/checkpoints/last/pretrained_model --base-sep 0.35

# 5. 실제 실행: 팔마다 y 확인 후 enable. 전원 스위치에 손이 닿는 상태에서
~/lerobot_env/bin/python run_policy.py outputs/leg_pick/checkpoints/last/pretrained_model --base-sep 0.35 --execute
```

| 파일 | 내용 |
|---|---|
| `demo_recorder.py` | episode 기록: 메인 카메라 컬러·depth (사람 시연 영상), 손목 카메라 컬러, state / action (팔마다 관절 6 + 그리퍼), 사람 손 자세. 손목 카메라 serial 도 여기 |
| `scripts/demos_to_lerobot.py` | 성공 episode 만 골라 일정 주기 (기본 20 Hz) 로 다시 뽑아 LeRobot 형식으로. 정책 입력은 손목 영상 + state (메인 카메라는 사람을 비추므로 기본 제외) |
| `run_policy.py` | 정책 실행. 기본은 그림자 모드, `--execute` 로만 전송. 시작 자세 차이, 작업 공간, 양팔 거리, 걸림, 모터 오류, 영상 끊김, 시간 제한에서 정지 |

시연은 같은 시작 자세 (`r` 의 READY) 에서, 한 가지 짧은 동작만, 30 ~ 50 개. `demos/`, `datasets/`, `outputs/` 는 git 에 올리지 않는다.

## 매핑

손바닥 위치 변화 → 그리퍼 끝(TCP) 위치 변화, 손 회전 → 툴 회전, IK 로 관절 계산 (양팔 같은 방식).
두 로봇 모두 base 좌표를 X 앞 / Y 왼쪽 / Z 위로 맞춰서 같은 손 동작에 같은 방향으로 움직입니다
(Milly URDF 는 팔이 -Y 쪽으로 뻗는 좌표라 `milly_kin.py` 에서 90° 돌려 맞춤, 툴 축도 `tool_rz_deg=-90` 로 PiPER 와 맞춤).
엄지-검지 벌림 → 그리퍼 열림. 이전의 `--mode joint` (사람 관절각 → PiPER 관절) 는 양팔 버전에서 뺐습니다.

### 위치 매핑 (`--map`, `m` 키)

| 모드 | 손 위치 | 로봇 위치 | 장점 | 단점 |
|---|---|---|---|---|
| `camera` (기본) | 손바닥 (카메라 기준) | 클러치 시점 기준 이동량 × 스케일 (`p` 정밀 모드에서 ×0.2) | 떨림 가장 적음, 같은 손 위치 = 같은 로봇 위치 | 몸이 기울거나 흔들려도 로봇이 움직임, 클러치할 때마다 대응이 바뀜 |
| `shoulder` | 손바닥 − 어깨 | 위와 같음 | 몸을 기울여도 로봇은 그대로 | 어깨 추정 떨림이 더해짐 (어깨는 강하게 필터), 어깨가 보여야 함 |
| `absolute` | 손바닥 − 어깨 | **사람 어깨 = 로봇 base 원점** → TCP = 원점 + (손바닥 − 어깨) × scale | 같은 손 위치·자세 = 항상 같은 로봇 위치·자세, 클러치해도 안 바뀜 | 속도 적응 없음. 시작할 때 차이를 3초 동안 천천히 맞춤 → 로봇이 저절로 움직임 |

**`absolute` 좌표**: 손이 어깨보다 위면 z > 0, 아래면 z < 0 / 어깨보다 앞이면 x > 0 / 왼쪽이면 y > 0 (각 팔마다 그 쪽 어깨 기준).
- scale = 로봇 도달 거리 (J2 축 → 그리퍼 끝: PiPER 0.76 m, Milly 0.78 m) / 사람 팔 길이 (어깨 → 손바닥, `k` 때 depth 로 측정,
  안 되면 Pose 모델 추정) → 보통 1.1~1.2. 팔을 끝까지 뻗으면 로봇도 끝까지. `--pos-scale`, `[` `]` 가 여기에 곱해짐.
- 방향: `k` (또는 첫 시작) 때의 손 자세 = 그때의 툴 자세. 비틀기 속도 모드는 꺼짐 (같은 손 자세 = 같은 툴 자세 유지).
- **원점 높이 (`--abs-origin-z`, 기본 0.3 m)**: 사람 어깨 높이 = 로봇 z 0.3 m. 사람은 보통 어깨보다 20~30 cm 아래에서 작업하므로
  그때 로봇은 작업대 근처 (z 0~0.1 m). 부호 의미는 같음 (어깨 높이 기준 위 +, 아래 −). `0` 이면 원점 = 로봇 base 바닥 →
  손이 어깨보다 낮으면 목표가 작업대 아래라 `--table-z` 높이에서 멈춤.
- 손 방향 추정이 뒤집혀 기준이 다시 잡힌 경우엔 그 차이를 유지 (뒤집힌 추정 쪽으로 툴이 돌아가지 않게) → 다시 맞추려면 정지 후 `k`.

### 기본값 (11/5 성능 저하 보고 후 이전 동작으로 되돌림)

새 기능은 모두 켜고 끌 수 있고, 기본은 이전과 같습니다: 회전 `twist` (비틀기 1:1), boost OFF, 손바닥 depth `region` (평균), 매핑 `camera`.
바뀐 점 중 기본으로 켜진 것은 카메라 기울기 IMU 보정 (축 정렬 보정)뿐 — 비교하려면 `--camera-pitch 0`.
하나씩 켜 보며 비교: `o` (wrist), `t` (boost), `d` (plane), `m` (shoulder/absolute). 각각 `c` 로 기록해 두면 분석 가능.

### 손 회전 (`--rot`, `o` 키)

- **비틀기 (손가락 축 회전 → 그리퍼 축 J6)**: × `TWIST_GAIN` (1.5). 사람 손목은 ±60~80° 정도라 부족 →
  기준에서 50° 이상 비튼 채로 있으면 툴이 계속 돌아감 (80° 에서 최대 60°/s). 손을 가운데로 돌리면 멈추고 돌아간 만큼은 유지
  (나사 돌리기처럼: 비틀어 유지 → 가운데로 → 다시). J6 한계 3° 전에서 멈춤. 클러치하면 초기화. 화면 `twist+`.
- **꺾기 (손바닥 쪽/손등 쪽 → 툴 위아래)**, **좌우 (엄지 쪽/새끼 쪽 → 툴 좌우)**: 손 방향을 그대로 쓰지 않고
  **아래팔(Pose 팔꿈치→손목) 기준 손 각도**로 계산 → 팔을 옮길 때 손과 아래팔이 같이 돌아가는 부분은 빠지고 손목 관절을 꺾은 만큼만 반영.
  데드밴드 5°, 손이 0.25 m/s 이상으로 이동 중엔 갱신 안 함, 변화 속도 90°/s 제한. 좌우는 사람 범위가 좁아 × 1.5.
  아래팔이 안 보이면 마지막 값 유지 (화면 `wrist flex/dev: --`).
  base 가까이에서 툴을 위로 드는 쪽은 자기충돌 방지로 제한됨 (READY 위치에서 약 10°), PiPER 는 J5 한계 70° 도 있음.
- 이전 동작 (비틀기만, 배율 1, 속도 모드 없음에 가까움) 은 `twist`.

## Milly 관련

- 제어: SDK `move_mit` (관절별 위치 + kp/kd) 로 50 Hz 목표 갱신, SDK supervisor 가 100 Hz 로 전송 (SDK `milly_teleop.py` 예제와 같은 방식).
- PiPER 도 같은 방식으로 맞춤 (`--piper-ctrl follow`, 기본): ModeCtrl MIT 모드 (`0xAD`, piper_sdk 의 "가장 빠른 응답" 모드) 로
  펌웨어가 경로를 다시 계획하지 않고 100 Hz 명령 위치를 바로 따라감 → 두 팔 모두 `arm_base` 의 속도 제한 경로 그대로 움직임.
  이전 방식 (MOVE J, 명령마다 펌웨어가 속도 비율로 다시 계획 → 지연·뭉개짐) 은 `--piper-ctrl movej`.
  **follow 는 처음 쓰는 모드이므로 `--arms left --max-vel 30` 으로 먼저 확인.**
  게인은 SDK 출하 기본값 (kp 30/30/30/15/15/5, kd 1.5/1.5/1.5/1/1/0.5, 그리퍼 kp 5) — `milly_arm.py` 상단.
- 중력 보상 토크를 보내지 않으므로 팔이 목표보다 조금 처질 수 있음 → 화면 `cmd` / `fb` 차이, CSV `fb*_deg` 로 확인.
- READY = `[0, -52, -45, 0, 37, 0]°` (TCP ≈ (0.30, 0, 0.25) m, 툴 45° 아래, PiPER READY 와 같은 위치).
- 그리퍼 길이 `tcp_offset=0.14` m 는 URDF 손가락 관절 위치(flange 에서 0.105 m)로 추정한 값 → **실제 flange~손가락 끝 길이를 재서 `ROBOTS["milly"]`에 입력** (바닥 높이 `--table-z` 가 이 값 기준).
- J6 (그리퍼 축 회전) 범위가 ±86° 로 PiPER(±120°) 보다 좁음.
- 소프트웨어 관절 한계 = SDK MIT 명령 범위에서 3° 안쪽.
- 종료는 항상 SDK `shutdown()` (SDK 권장). 10초 동안 감쇠가 0 이 되므로 팔을 받치거나 `z` 로 접은 뒤 종료.

## 집기 정밀도 (손 추정 오차 줄이기, 양팔 공통)

MediaPipe 손 방향 추정은 위치보다 훨씬 떨리고, 손가락을 오므리면 손 위치·방향 추정 자체가 같이 변합니다.
그래서 기본값을 다음과 같이 설정:

- **회전 `twist`/`wrist` 모드**: 손 자기 축 기준 회전 → 툴 자기 축 기준 회전 (위 "손 회전" 참고).
  예전엔 손 방향을 그대로 써서 팔을 옮길 때 저절로 꺾이고 돌아가는 손목이 툴에 다 들어갔음 (기록: 툴 축이 평균 15°/s) → 비틀기만 썼음.
  지금은 꺾기/좌우를 아래팔 기준으로 계산해서 같이 켬.
- **툴 방향이 팔 방위각을 따라감 (`FOLLOW_AZIMUTH`)**: 좌우로 이동하면 J1 만 돌고 툴은 바깥쪽을 향함 (이전엔 좌우 15 cm 에 J4 -37°, J6 59° 비틀림).
- **명령 목표는 로봇 현재 위치에서 3 cm 이내 (`MAX_LEAD_M`)**: 로봇이 늦을 때 관절 보간 경로가 바닥 아래로 지나가지 않게. 관절은 모두 같은 비율로 감속 (직선 보간).
- **닿지 않는 목표 → 경계까지 이동**: 이전엔 목표를 무시하고 멈췄음 (기록: J5 70° 한계에서 자주 발생).
- **IK 가 J4 를 0 쪽으로 약하게 당김 (`IK_REST_WEIGHT`)**: 아래로 내려가 J5≈0 (손목 특이점) 일 때 J4/J6 가 서로 반대로 크게 도는 것 방지.
- **회전 데드밴드 3°**: 작은 손 떨림은 무시.
- **손가락 움직이는 동안 팔 고정**: 집으려고 손가락을 오므리는 동안 팔은 멈추고, 손가락이 멈추면 그 순간을 새 기준으로 다시 추종.
  손이 0.10 m/s 이상으로 이동 중일 땐 고정 안 함 (팔 이동 중 grip ratio 흔들림으로 이동량이 버려지는 것 방지).
  화면에 `[fingers moving: arm hold]` 표시.
- **손 방향 뒤집힘 제거**: 한 프레임에 35° 이상 바뀌면 무시, 4 프레임 이상 계속되면 로봇은 그대로 두고 회전 기준만 다시 잡음 (기록에서 30~180° 튐 → J6 이 휙 돌던 원인).
- **binary 그리퍼 + 히스테리시스**: grip ratio < 0.45 닫힘, > 0.70 열림. 사이 값은 상태 유지 → 잡은 물건을 손가락 힘을 풀어도 놓치지 않음.

- **회전 3자유도 (`--rot full` 또는 `o`)**: 툴 회전 = 기준 대비 손 회전 (같은 축, 같은 각). deadband 없음(`--rot-deadband` 로 지정 가능),
  손을 옮기기만 할 때 툴이 따라 도는 방위각 보정도 이 모드에서는 끔. 기본 모드는 아직 `twist` — 실제 손 추정의 떨림을 재기 전이라 바꾸지 않았음.
  범위 제한: J5 ±70°, 그리고 TCP 가 base 에 가까울 때 툴을 세우는 안전 보정(`adapt_tool_pitch`)이 걸리면 그만큼 덜 돌아감 (dry-run: 위로 12° 요청 → 1.1° 부족).
- **손 방향 필터**: 행렬 원소별 One Euro → 회전 공간 One Euro (`OneEuroSO3`). 세기는 이전과 같게 맞춤 (합성 입력: 정지 떨림 3.4° → 1.7°, 지연 65~94 ms 로 동일).
- **IK 보정 (`IK_REFINE`)**: J4 를 0 쪽으로 당기는 rest 항이 J4 ≠ 0 자세에서 TCP 를 목표에서 끌어내던 것(dry-run: 옆으로 8 cm 이동 시 4.5 mm / 2.0°)을
  rest 없는 IK 로 한 번 더 풀어 없앰 (0.09 mm / 0.02°).
- **상대 정밀 모드 (`f`, 양팔)**: 손 이동을 공통 성분 c = (ΔL + ΔR)/2 와 차이 성분 d = (ΔR − ΔL)/2 로 나눠 차이 성분에만 ×0.2.
  두 부품을 같이 옮기는 동작은 1:1, 서로 맞추는 동작만 정밀해짐. 한 손만 6 cm 움직이면 그 팔 3.6 cm, 반대 팔 2.4 cm.
  dry-run: 두 손에 서로 무관한 3 mm 노이즈를 넣었을 때 두 TCP 사이 흔들림 7.2 mm → 1.5 mm. 한 팔이 기준을 다시 잡으면 다른 팔도 같이 잡음 (튀지 않게).
- **강체 연결 (`l`, 양팔)**: 켜는 순간의 상대 자세 T_rel = T_L⁻¹·T_R 을 고정. 오른팔 목표 = 왼팔 목표 · T_rel. 오른팔이 갈 수 없으면 (IK 오차 1 mm / 0.5° 초과,
  작업 공간 밖, 팔 사이 거리) 두 팔 모두 그 목표를 버림. 한쪽 추종이 풀리면 연결도 풀림. 두 Gripper 로 한 물체를 같이 들 때 사용.
  dry-run: 왼손 이동 + 15° 회전 중 상대 자세 오차 최대 0.17 mm / 0.03° (100 Hz 명령 기준). 실물에서는 두 팔의 추종 오차가 더해지므로 이 값은 하한.
  두 base 의 실제 배치가 `--base-sep` 값과 다르면 그만큼 상대 자세가 틀어져 잡은 물체에 힘이 걸림 → 처음엔 물체 없이 확인.
- **회전 모드 `arm` (`--rot arm` 또는 `o`)**: Gripper 가 향하는 방향 (접근 축) 은 아래팔 (팔꿈치 → 손목) 방향을 따르고, 축 둘레 회전은 손 비틀기를 따름.
  추종을 시작한 순간의 팔 자세가 기준 (툴 45° 아래) 이고, 아래팔이 기운 각의 1.5 배만큼 툴이 기움: 팔을 30° 내리면 수직 아래, 30° 들면 수평.
  수직 아래와 수평의 ±8° 안에서는 정확히 그 방향으로 맞춰 줌. 아래팔 방향은 Depth 로 올린 점을 쓰되 Pose 모델 추정과 25° 넘게 다르면 Pose 추정으로 넘김.
  로봇이 그 높이에서 못 내는 방향이면 `tool direction limit: N deg short` 로 알림 (수직 접근은 TCP 높이 10 cm 이하, 수평 접근은 20 cm 이상에서만 가능).
  **상태**: dry-run 테스트 통과. 85 초 녹화를 넣어 보면 명령 툴 축의 흔들림은 `full` 과 비슷했고 (1.3~1.5° 대 1.2~1.3°), 아직 `full` 보다 낫다고 확인된 것은 없음. 직접 조작해 본 평가가 필요.
- **정밀 모드 (`p`)**: 로봇 이동 = 기준 + (손 − 기준 손) × `pos-scale` × 0.2. 손 5 cm 가 로봇 1 cm 가 되고 손 위치 떨림도 같은 비율로 줄어듦.
  전환할 때마다 기준을 지금 손 ↔ 지금 로봇 목표로 다시 잡으므로 로봇이 튀지 않고, 모드 안에서는 손을 되돌리면 로봇도 제자리로 돌아옴
  (dry-run 시험: 10 cm 왕복 후 0.01 mm). 양손이 모두 로봇을 움직이므로 키보드 대신 발판 스위치(키 `p` 입력)를 쓰는 것을 권장.
- **속도 적응 스케일 (`a`, 기본 OFF)**: 손이 빠르면(0.2 m/s 이상) 1:1, 느리면(0.03 m/s 이하) 1:2.5 (`ADAPTIVE_G_MIN=0.4`) 로 자동 축소.
  손을 원래 위치로 되돌려도 로봇이 원래 위치로 오지 않음 (같은 시험에서 60 mm 어긋남) → 기본값에서 제외. 비교 실험용으로 남겨 둠.
- **손바닥 영역 depth (`region`)**: 손목·MCP 다각형 안의 depth 점 전체(수천 개)에서 배경/손가락 끝을 걸러내고 평면을 맞춘 뒤,
  기준점 (손목 + 검지~새끼 MCP 평균 픽셀, 엄지 제외) 의 시선과 평면이 만나는 점. 평균 depth 를 쓰면 손바닥이 기울었을 때
  유효 점 분포가 바뀔 때마다 거리가 흔들림 (합성 시험: 기울어진 손바닥 z 떨림 3.3 mm → 0.2 mm). 평면이 비스듬하면 평균 depth.
  손바닥이 카메라 쪽을 향해 평평하게 보일 때만 depth 평면 법선을 손 방향에 섞음 (60° 이상 비스듬하면 안 씀).
- **depth preset**: Medium Density + 레이저 최대 (`--depth-preset`). 2 m 정적 물체 실측 떨림 14.8 mm → 7.0 mm.

사용 팁:
- 멀리 갈 땐 빠르게, 물체 근처에선 천천히. 그래도 크면 `[` 로 전체 스케일 축소.
- 물체 위에서 잠깐 멈췄다가 내려가서 집기. 팔이 불편하면 `SPACE` 로 클러치 놓고 손 위치 다시 잡기.
- 손바닥이 카메라를 향하고 손이 몸통 앞을 가리지 않게 (depth 가 몸통에 걸리면 튐).

## 자세/카메라 배치

- 사람은 카메라를 **정면으로 마주 보고** 섭니다 (1~1.5 m). 상체와 양손이 화면에 들어와야 함.
  손 ↔ 왼/오른쪽은 Pose 손목 위치로 짝짓기 때문에 양 어깨~손목이 보여야 안정적 (안 보이면 MediaPipe 왼손/오른손 라벨 사용).
- 기본은 로봇이 사람과 **같은 방향**을 본다고 가정 (사람 왼쪽 = 로봇 +Y). 로봇이 사람을 마주 보고 있으면 `--mirror` (양팔 공통).
- 두 로봇 base 를 같은 방향(앞 = 작업대 쪽)으로 나란히, 팔이 서로 닿지 않을 만큼 띄워서 설치. 두 팔 사이 충돌 검사는 없음.
- 카메라 기울기는 시작할 때 **D435i IMU 중력 방향으로 자동 보정** (위아래 + 옆 기울기). 화면 `tilt 아래/옆 (IMU)`.
  udev 규칙이 없어도 커널이 공개하는 가속도계 값을 읽어 자동 보정한다 (`(IMU)` 표시). `(manual)` 로 나오면 `--camera-pitch 20` 처럼 직접 입력 (안 하면 앞/뒤 이동에 위/아래가 섞임). 시작할 때 카메라를 건드리지 않기.
- 손바닥이 카메라 쪽으로 정면일 때 depth 가 가장 안정적.
- 해상도: USB 3 연결이면 848x480 (D435 depth 최적 해상도), USB 2 면 640x480 (`--res`). 시작 메시지/화면 `cam` 에 표시.
  **카메라를 허브가 아닌 PC 의 USB 3 (파란색) 포트에 USB 3 케이블로 연결.**
- depth 떨림은 거리 제곱에 비례 → 카메라를 손에서 0.6~0.8 m 에 두면 1 m 일 때의 절반 이하. 상체(어깨)는 화면에 들어와야 함.
- 양손 처리로 fps 가 약 20.

## 안전 장치

- **양팔 충돌 검사 (`collision.py`)**: 각 팔을 capsule (선분 + 반지름) 로 근사해 두 팔 사이 거리를 매 프레임 계산. 새 목표가 최소 거리 (3 cm, `--arm-clearance`) 안으로
  들어가면 그 목표를 버리고 직전 목표를 유지. 이미 가까운 상태에서 멀어지는 목표는 허용. 화면 둘째 줄에 `arms NN cm` 로 현재 거리 표시.
  - 두 base 의 배치가 필요: 나란히 같은 방향이면 `--base-sep <m>`, 그 밖에는 `--right-base x y z yaw_deg` (왼팔 base 기준 오른팔 base).
  - 실제 로봇 두 대를 쓰는데 배치를 주지 않으면 시작하지 않음. `--no-arm-collision` 으로만 끌 수 있음.
  - 반지름은 매뉴얼 치수도에서 잡은 근사값 (팔 5.5 cm, Gripper 7.5 cm) 이고, 케이블과 잡은 물체는 모델에 없음. 충돌이 없음을 보장하지 않음.

- 관절 최대 속도 제한 (`MAX_JOINT_VEL_DEG`, 기본 60°/s, 양팔), 소프트웨어 관절 한계
- TCP 작업 공간 박스 (`WORKSPACE_MIN/MAX`, 각 로봇 base 기준), 바닥(z) 아래로 가는 명령은 정지
- 손 추적 끊김 → 즉시 정지, 1 s 이상이면 그 팔만 추종 해제
- depth 가 한 프레임에 25 cm 이상 튀면 무시
- 명령-실제 관절 오차 15° 이상 0.5 s 지속 (충돌/걸림) → 그 팔 추종 해제
- PiPER 모터 드라이버 오류 / Milly fault 또는 명령 거부 → 그 팔 추종 해제
- 두 팔끼리 충돌 검사는 없음 → 설치 간격으로 확보
- **물리 비상정지 버튼을 항상 손 닿는 곳에.**

## 조정 포인트 (`teleop.py`)

- `ROBOTS[...]`: 로봇별 `tcp_offset` (flange → 그리퍼 끝, PiPER 0.13 / Milly 0.14 m), `ready_deg`.
- `WORKSPACE_MIN/MAX`: 조립 작업대 범위에 맞게 (각 로봇 base 기준). **z 최소값(기본 0.05 m) = 그리퍼 끝 최저 높이**, z=0 은 로봇 base 바닥면.
  부품이 base 와 같은 면에 있으면 `--table-z 0.01` (단 `tcp_offset` 이 실제 그리퍼 길이와 맞을 때만). 화면 `LIMIT: Z floor` 로 걸림 표시.
- `GRIPPER_MAX_UM` (70 mm), `GRIPPER_EFFORT` (1 N·m, 최대 5): PiPER 그리퍼. Milly 그리퍼 세기는 `milly_arm.py` 의 `GRIPPER_KP`.
- `GRIP_CLOSE_THRESH / GRIP_OPEN_THRESH`: 화면의 `grip ratio` 값을 보고 손에 맞게.
- `PIPER_CAN_USB` / `MILLY_CAN_USB`: CAN 자동 선택에 쓰는 USB 제품 이름. 직접 지정은 `--piper-can can1` 등.
