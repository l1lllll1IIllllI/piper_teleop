# 실물 측정 안내 (Piper 손목 응답 · 손 추적 오차)

작성 2026-11-16. 이 폴더의 스크립트는 **시뮬·dry-run·합성 데이터로만 시험**했습니다. 실제 Piper와 실제 RealSense로는 아직 한 번도 돌리지 않았습니다. 첫 실행은 아래 순서대로, 작은 값부터 해 주세요.

## 왜 재나

시뮬 결과는 두 가정에 기대고 있습니다. 그 두 값을 실물로 바꾸려는 측정입니다.

| 가정 (시뮬) | 어디에 쓰였나 | 재는 스크립트 |
|---|---|---|
| 손목 관절 마찰 0.3 N·m, 위치 이득 10 N·m/rad → J6 정지 오차 최대 ±1.7° | 오차 예산의 ε (보정 없음 6.0 mm · 손목 보정 1.4 mm), 손목 보정 효과 | `wrist_response.py`, `teleop_logged.py` |
| 손 추적 오차 (가상 카메라로만 확인) | 조준 오차 e, 조작자가 느끼는 지연 | `hand_tracking.py` |

## 준비

- 원본 `teleop.py`가 평소대로 도는 Linux PC가 필요합니다. 조건은 다음과 같습니다.
  - CAN이 올라와 있어야 합니다.
  - `piper_sdk`, `pyrealsense2`, `mediapipe`가 설치되어 있어야 합니다.
  - OpenCV 4.7 이상이어야 합니다. `cv2.aruco.ArucoDetector`를 씁니다.
- 이 저장소에서 아래 두 가지를 그 PC로 복사합니다.
  - `casil/` 폴더(파이썬 패키지)
  - `experiments/exp007_g1_ikea_dual_piper/hw_measure/` 폴더
  - MuJoCo는 실물 측정에는 필요 없습니다.
- 원본 piper_teleop 폴더 위치를 알려 줍니다. 원본 파일은 고치지 않습니다.
  ```bash
  export CASIL_PIPER_TELEOP=/path/to/piper_teleop
  ```
- 결과는 `runs/` 같은 새 폴더에 저장합니다. 같은 이름 파일이 있으면 스크립트가 거부합니다.

## 1. 손목 응답 (능동, 약 10–15분)

한 관절씩 지금 자세에서 작게 움직이면서 명령과 엔코더 값을 100 Hz로 기록합니다.

**안전 장치** (스크립트에 들어 있음)
- 진폭은 최대 5°, 속도는 최대 30°/s입니다.
- 시작 자세가 관절 한계에 가까우면 시작하지 않습니다.
- 다음 경우에 정지(hold)합니다.
  - |실제 − 명령|이 8°를 넘을 때
  - 모터 오류 플래그가 뜰 때
  - Ctrl+C를 눌렀을 때
- 그리퍼에는 명령을 보내지 않습니다.
- `--backend hw`를 주고, 확인 문구에 `MOVE`를 직접 입력해야만 움직입니다.

**순서**

0. 먼저 연결 없이 절차만 확인합니다.
   ```bash
   python wrist_response.py --backend dry --out runs/wrist_dry.npz
   ```
1. CAN을 켭니다(`sudo ip link set can0 up type can bitrate 1000000`). 주변을 비우고, 비상정지 버튼에 손이 닿게 합니다.
   - 팔이 접힌 휴식 자세면 J2가 원본 한계(0°) 밖이라 측정을 거부합니다(2026-11-16 첫 실기 시도에서 J2 −2.1°).
   - 이때는 `--goto ready`를 붙입니다. 원본 teleop의 `r` 키와 같이 READY 자세 [0, 60, −55, 0, 45, 0]°로 20°/s로 옮긴 뒤 잽니다. 측정이 끝나도 그 자세에 머뭅니다.
2. 가장 작은 측정으로 시작합니다. J6 하나, 2°, 느리게.
   ```bash
   python wrist_response.py --backend hw --can can0 --goto ready --joints 6 --amps 2 --speeds 5 --cycles 1 --out runs/wrist_hw_j6_small.npz
   ```
3. 문제가 없으면 손목 세 관절 전체를 잽니다. 기본값은 진폭 2·4°, 속도 5·15·30°/s, 2회입니다.
   ```bash
   python wrist_response.py --backend hw --can can0 --goto ready --joints 4,5,6 --note "빈 그리퍼" --out runs/wrist_hw_001.npz
   ```
4. (선택) 다리를 쥔 상태로 같은 측정을 합니다. 하중이 바뀌면 오차도 바뀝니다.
   - 연결할 때 원본 `connect()`가 그리퍼를 닫는 명령을 보냅니다(`GripperCtrl(0, …)`, 원본 teleop과 같음). 손으로 다리를 그리퍼에 대고 있는 동안 실행하지 마세요(끼임 위험).
   - 다리는 원본 teleop으로 쥐고 종료한 뒤 실행합니다. 이미 닫힌 그리퍼에 같은 닫힘 명령이 가므로 그대로 쥐고 있습니다.
   ```bash
   python wrist_response.py --backend hw --can can0 --goto ready --joints 4,5,6 --note "UTTER 다리 쥠" --out runs/wrist_hw_002.npz
   ```
5. (선택) 손목 보정을 켜고 다시 잽니다. 시뮬에서 고른 값(비례 4, 한도 4°)이고, 실물에서는 처음 쓰는 것입니다.
   ```bash
   python wrist_response.py --backend hw --can can0 --goto ready --joints 4,5,6 --comp wrist --out runs/wrist_hw_003.npz
   ```

분석:

```bash
python analyze_measure.py wrist runs/wrist_hw_001.npz
```

- 관절마다 계단 정상 오차·이력 폭, 왕복 지연·움직이는 동안 오차가 나옵니다.
- 다리 끝 환산 오차(mm)도 나옵니다. 기본은 TCP 0.13 m, 다리 끝은 툴 z로 155 mm입니다. 다르면 `--tcp`, `--tip-tool-mm`으로 바꿉니다.

## 2. 평소 조종 중 기록 (수동, 원하는 만큼)

원본 teleop을 **그대로** 돌리면서 PiPER의 100 Hz 명령과 실제 관절각만 추가로 기록합니다.
- 필터나 보정은 넣지 않습니다. 로봇에 보내는 값은 원본과 같습니다.
- 인자는 원본 teleop과 같고, 앞에 `--log-out`만 붙입니다.

```bash
python teleop_logged.py --log-out runs/teleop_log_001.npz --note "다리 꽂기 흉내 3회" --arms left
python analyze_measure.py teleop runs/teleop_log_001.npz
```

이 기록에서 나오는 "움직이는 동안의 다리 끝 명령–실제 차이"가 오차 예산의 ε에 가장 직접 대응합니다. 실제 조종 속도이기 때문입니다.

손목 보정을 켜고 조종할 때는 `--comp wrist`를 붙입니다(2026-11-16 추가). 보정 값은 `wrist_response.py --comp wrist`와 같습니다. 이때는 원본과 다른 값(손목 세 관절에 최대 ±4°)을 보냅니다. 카메라를 쓰므로 `~/teleop_env`의 python으로 실행합니다.

```bash
CASIL_PIPER_TELEOP=~/piper_teleop ~/teleop_env/bin/python teleop_logged.py --comp wrist --log-out runs/teleop_log_comp_001.npz --note "다리 잡기, 보정 켬" --arms left --max-vel 30
```

## 3. 손 추적 오차 (카메라만, 로봇 불필요)

**기준**: 손등에 붙인 ArUco 표식입니다.
- 같은 RealSense 카메라라 완전히 독립된 기준은 아닙니다.
- 표식과 손바닥 사이의 고정 오프셋은 기록 앞 절반으로 맞추고, 뒤 절반에서 오차를 잽니다. 그래서 **상수 편향은 이 측정으로 안 보입니다.** 보이는 것은 떨림, 깊이 흔들림, 지연, 자세에 따른 오차입니다.

**순서**

1. 표식 그림을 만듭니다.
   ```bash
   python hand_tracking.py --make-marker runs/aruco_4x4_id0.png
   ```
   여백 포함 100 % 크기로 인쇄하고, 검은 사각형 한 변을 자로 잽니다(예: 40.0 mm).
2. 표식을 판지에 붙여 평평하게 만든 뒤 손등에 단단히 고정합니다. 표식이 손바닥 쪽 손가락을 가리지 않게 합니다.
3. 세 번 기록합니다. 카메라 자세는 평소 teleop과 같게 합니다.
   ```bash
   python hand_tracking.py --phase static --seconds 30 --marker-mm 40.0 --out runs/hand_static_001.npz   # 5 자리 × 5 s 정지
   python hand_tracking.py --phase slow   --seconds 30 --marker-mm 40.0 --out runs/hand_slow_001.npz     # 20 cm 안에서 천천히
   python hand_tracking.py --phase teleop --seconds 30 --marker-mm 40.0 --out runs/hand_teleop_001.npz   # 평소 조종 빠르기
   ```
4. 분석합니다.
   ```bash
   python analyze_measure.py hand runs/hand_slow_001.npz
   ```
   - 원본 raw 손바닥 점과, teleop이 실제로 쓰는 필터된 점 각각에 대해 나옵니다.
   - 위치 오차(카메라 x·y·깊이 z), 정지 떨림, 지연, 손 방향 오차가 나옵니다.
   - 표식 PnP와 depth 깊이의 차이(기준 자체의 불확실성)도 나옵니다.

영상은 기본으로 저장하지 않습니다. 얼굴이 찍힐 수 있어서입니다. 필요할 때만 `--save-video`를 쓰세요.

## 돌려받고 싶은 것

- `runs/*.npz` 파일과 같은 이름의 `.json` 파일(메타)
- 다리를 쥐었는지, 그리퍼 길이, 카메라 거리 같은 조건 메모

이것으로 오차 예산의 ε와 조준 오차 분포를 실측 값으로 다시 계산하겠습니다. 시뮬에서 했던 "ε 보정 → 성공 예측"을 실물 값으로 바꾸는 것입니다.

## 시험한 것 / 안 한 것

| 항목 | 상태 |
|---|---|
| 손목 분석이 합성 이력·지연을 정확히 되찾음 (이력 2h, 지연 70 ms) | 시험 통과 |
| `wrist_response` sim: J6 정상 오차가 마찰 불감대(±1.72°) 안, 손목 보정 시 < 0.05° | 시험 통과 |
| `wrist_response` dry: 오차 0 / hw: `MOVE` 미입력 시 연결 전 종료·파일 없음 / 진폭 6° 거부 | 시험 통과 |
| MuJoCo 없는 환경에서 dry 실행·분석 | 확인 |
| 손 분석이 합성 오프셋(±2 mm)·지연(±10 ms)을 되찾음 | 시험 통과 |
| 합성 영상에서 표식 위치 < 1.5 mm, 각도 < 3° (40 mm 표식이 화면 약 50 px라 각도는 2° 남짓 틀림) | 시험 통과 |
| `teleop_logged`: 원본 `make_arm` 감싸기·기록·되돌리기, 원본 파일 지문 그대로 (dry-run) | 시험 통과 |
| 실제 Piper·CAN·`piper_sdk`로 실행 | **안 함** |
| 실제 RealSense·MediaPipe로 실행 | **안 함** |
