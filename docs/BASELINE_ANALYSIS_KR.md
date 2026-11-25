# 기존 시스템(Baseline) 분석 (BASELINE_ANALYSIS_KR)

- 분석일: 2026-11-25
- 대상: `l1lllll1IIllllI/piper_teleop`, `main` 브랜치, commit `334863e2` (2026-11-08, 커밋 1개)
- 소스: 저장소 main 브랜치 commit `334863e2` (연구 브랜치 `research/dual-piper-precision` 의 출발점). 처음 분석 때는 git 이 없어 tarball 로 받았다.
- 분석 방법: 9개 파일(약 3,500줄)을 전부 읽었고, 카메라와 로봇이 필요 없는 항목은 baseline 코드를 그대로 불러 수치로 확인했다.
- 상태 표기: **VERIFIED**(실행으로 확인), **코드 확인**(코드를 읽어 확인, 실행 영향은 미측정), **가설**(실험 필요), **HARDWARE_PENDING**

`casil` 브랜치(2,835개 파일, 시뮬레이션과 삽입 실험 결과)와 `reports` 브랜치(보고서, 그림)는 아직 분석하지 않았다.

## 1. 지시서와 다른 점

| 항목 | 지시서 | 실제 코드 |
|---|---|---|
| 로봇 구성 | PiPER 2대 | **왼팔 PiPER + 오른팔 Milly(Motomind)**. `teleop.py:61` `SIDE_ROBOT` |
| 카메라 | 미확정 | Intel RealSense D435i (IMU로 카메라 기울기 보정) |
| 기존 방식 | "손 위치 + IK" | Clutch 기반 Relative Mapping, 속도 적응 Scaling, 손가락 동작 중 팔 고정, 3가지 위치 Mapping, 5가지 회전 모드가 이미 구현됨 |

문헌 조사에서 채택 후보로 꼽은 것 중 Relative Mapping, 가변 Scaling, grasp stabilization, jump 폐기, PC 측 IK + `JointCtrl`은 이미 들어 있다. 따라서 개선 대상은 "없는 기능 추가"보다 아래 3절의 구체적 결함이다.

## 2. Architecture와 데이터 흐름

```
[RealSense D435i]  color 848x480 BGR + depth z16, 30 fps
      │  human_tracker.py:564  wait_for_frames → rs.align(color 기준)
      ▼
[MediaPipe Pose]  :573  → 2D 33점 + world landmark        (CPU, model_complexity=1)
[MediaPipe Hands] :574  → 손당 2D 21점 + world 21점        (CPU, 순차 실행)
      │
      ├─ _arm :596      어깨·팔꿈치·손목 픽셀 → 9x9 median depth → 3D [m]  → One Euro
      │                 아래팔 방향 = Pose world (팔꿈치→손목)
      ├─ _assign_hands :647   손 ↔ 좌우: Pose 손목 픽셀과의 거리, 실패 시 handedness 라벨
      └─ _hand :689
           위치  palm_from_region :188  손바닥 다각형 내 depth, median ±3 cm → 평균(또는 평면 교점)
           자세  Hands world landmark 0·5·9·17 → R_hand = [손가락 방향, 옆, 법선]
                 정면일 때만 depth 평면 법선을 0.7 비중으로 혼합
           grip  |엄지끝 − 검지끝| / |손목 − 중지 MCP|
           필터  One Euro: 위치 (1.5 Hz, β 0.4), 회전행렬 9성분 (1.5, 0.3), grip (2.0, 0.5)
           좌표  body = C · camera   (C: IMU 중력 + 어깨선 yaw, X 앞 / Y 왼쪽 / Z 위)
      ▼  HumanState {palm, R_hand, grip_ratio, shoulder, hand_vec, wrist_ang}   ← 비전 주기(README: 약 20 fps)
[ArmTeleop.step]  teleop.py:666   (팔마다 독립)
      ├─ 추적 끊김 0.3 s → hold, 1.0 s → 해제
      ├─ 손가락 동작 중 → 팔 고정, 멈추면 reanchor
      ├─ target_cartesian :478
      │     위치  p = p_ref + Σ gain(손 속도)·Δpalm   (camera/shoulder)  또는  원점 + scale·(palm − shoulder)  (absolute)
      │           workspace box, 최소 반경, 명령 위치에서 3 cm 이내로 제한
      │     자세  orient :586   기본 twist: 손가락 축 회전만 → 툴 z축 회전. deadband 3°
      │     IK    piper_kin.dls_ik :183   DLS, 직전 해에서 출발, 20회 반복, 실패 시 위치 우선 재시도
      └─ pose_problem :197  바닥, base 근접 검사 → arm.set_target(q)
      ▼  q_target [rad]                                        ← 비전 주기
[StreamingArm._loop]  arm_base.py:149   100 Hz 스레드, 관절 속도 제한(60°/s, 전 관절 같은 비율)
      ▼  q_cmd
[PiperArm._send]  piper_arm.py:205   ModeCtrl(CAN, MOVE J, MIT 0xAD) + JointCtrl(0.001°) + GripperCtrl(0.001 mm)
      ▼
[PiPER]   Feedback: GetArmJointMsgs → 화면 표시, 오차 감시(15° 0.5 s), CSV
```

| 주기 | 값 | 근거 |
|---|---|---|
| 카메라 | 30 fps | `human_tracker.py:396` |
| Pose Estimation, Retargeting | 약 20 Hz | README (실측 필요) |
| 로봇 명령 | 100 Hz | `arm_base.py` `command_dt=0.01` |
| 로봇 Feedback 사용 | 비전 주기 | `teleop.py:755` |
| End-to-end Latency | **측정 코드 없음** | — |

## 3. 문제 분석 (지시서 3.2 항목 기준)

### 3.1 실행으로 확인한 것 (VERIFIED, 오프라인)

실행: `benchmarks/baseline_offline_checks.py`, 결과: `results/baseline_offline/checks_334863e2.json`

| # | 항목 | 결과 | 판단 |
|---|---|---|---|
| V1 | `piper_kin.fk` 대 piper_sdk 0.6.2 내장 FK (2,000 자세) | 위치 차 최대 6e-13 mm | FK는 SDK와 일치. 실물과의 일치는 HARDWARE_PENDING |
| V2 | DLS IK (초기값 = 정답 + 5° 노이즈, 2,000회) | 성공 100 %, 중앙값 0.44 ms, P95 1.6 ms | 연속 추종 조건에서 IK 자체는 문제없음. 계산 시간도 병목 아님 |
| V3 | **제어 스레드 명령 파형** (20 Hz 목표 → 100 Hz 명령) | 목표 속도 2~10°/s일 때 명령 속도가 0과 목표의 5배 사이를 오가며, **전체 tick의 80 %가 속도 0** | **정밀(저속) 구간에서 20 Hz 계단 명령**이 MIT 추종 모드로 그대로 모터에 전달됨. 아래 설명 |
| V4 | One Euro 위치 필터 (1.5 Hz, β 0.4, 20 fps) | 저속 이동 시 지연 약 **100 ms**, 5 mm 계단 90 % 도달 250 ms, 정지 Jitter는 입력의 44 % | 정밀 구간일수록 지연이 큼. Jitter 감소는 2.3배에 그침 |
| V5 | 속도 적응 gain의 경로 의존성 | 손을 20 cm 빠르게 내밀고 천천히 되돌리면 로봇이 **약 12 cm** 어긋남 | README에 적힌 대로 설계상 특성. "의도와 일치하지 않음"의 직접 원인 후보 |

**V3 설명.** `arm_base.py:166`은 목표와의 차이가 한 tick 허용량(60°/s × 10 ms = 0.6°)보다 작으면 한 tick에 목표까지 이동한다. 목표는 20 Hz로만 바뀌므로, 느리게 움직일 때는 "한 tick에 이동 후 네 tick 정지"가 반복된다. 속도 제한만 있고 보간이나 가속도 제한이 없다. 빠른 동작(60°/s 포화)에서는 나타나지 않고 느린 정밀 동작에서만 나타난다. 실제 진동 크기는 PiPER의 MIT 모드 응답에 달려 있으므로 실물 측정이 필요하다.

### 3.2 코드로 확인한 것 (영향은 미측정)

| # | 지시서 항목 | 코드 사실 | 위치 |
|---|---|---|---|
| C1 | 손목 회전이 의도대로 안 됨 | 기본 회전 모드가 `twist`라 **자세 3자유도 중 1개만 전달**된다. 꺾기와 좌우는 `wrist` 모드에서만, 그것도 Pose의 아래팔 추정에 의존한다 | `teleop.py:97`, `:603` |
| C2 | 미세 회전 | 회전 deadband 3°(꺾기와 좌우는 5°). 그보다 작은 손 회전은 버려진다 | `teleop.py:98`, `:108` |
| C3 | 손목 Orientation 추정 | MediaPipe Hands world landmark 4점으로 만든다. Depth를 쓰지 않는 모델 추정값이며, 정면일 때만 depth 법선을 섞는다 | `human_tracker.py:727-747` |
| C4 | 회전 필터 | 회전행렬 9성분에 One Euro를 건 뒤 SVD로 직교화한다. SO(3) 위의 필터가 아니다 | `human_tracker.py:764` |
| C5 | Timestamp | `t`는 프레임을 받고 정렬한 뒤의 PC 시각이다. 카메라 timestamp를 쓰지 않아 Latency를 계산할 수 없다 | `human_tracker.py:568` |
| C6 | 비전과 제어 주기 | 카메라 대기, Pose, Hands, Retargeting, 화면 표시가 한 스레드에서 순차 실행된다. MediaPipe는 CPU로만 돌고 GPU는 쓰지 않는다 | `teleop.py:1086-1108` |
| C7 | Feedback 사용 | 실측 관절은 표시, 오차 감시, 기록에만 쓴다. 목표 제한(`MAX_LEAD_M`)과 clutch 기준은 명령값 기준이다 | `teleop.py:514`, `:388` |
| C8 | TCP와 Flange | `tcp_offset=0.13 m`는 측정값이 아니다. 툴 z축 방향 오프셋만 있다 | `teleop.py:179` |
| C9 | 양팔 | 두 팔은 같은 프레임에서 순차 처리되어 시간은 맞지만, 상대 자세를 다루지 않고 팔 사이 충돌 검사도 없다. 두 base 사이 Calibration이 없다 | `teleop.py:1087`, README |
| C10 | Camera-to-Robot Calibration | 없음. "사람이 카메라를 마주 본다"는 가정과 IMU 중력, 어깨선 yaw로 축만 맞춘다 | `human_tracker.py:297`, `:478` |
| C11 | 기록 | 비전 주기 CSV뿐이다. RGB-D 원본, 목표 자세의 회전, IK 오차, Latency가 없어 **Offline Replay가 불가능**하다 | `teleop.py:765-810` |
| C12 | 팔 관절 depth | 어깨, 팔꿈치, 손목은 9×9 median만 쓰고 배경 제거가 없다 (손바닥은 있음) | `human_tracker.py:536` |
| C13 | Gripper | 기본 binary + hysteresis(0.45/0.70). 명령값 대 실제 개폐 폭 검증 없음 | `teleop.py:126-128` |
| C14 | 안전 | 가속도 제한, 통신 watchdog(비전 루프 정지 감지) 없음. 비상정지는 OpenCV 창의 `x` 키뿐이다 | `arm_base.py`, `teleop.py:1189` |
| C15 | Quaternion, Euler | 제어 경로는 회전벡터만 쓴다. Euler는 표시용이다. 이 항목의 문제는 발견하지 못했다 | `piper_kin.py:88-138` |

### 3.3 가설 (실험으로 확인 필요)

| # | 가설 | 근거 | 확인 방법 |
|---|---|---|---|
| H1 | 손이 화면 가장자리로 갈수록 손 자세 추정이 시선 방향만큼 틀어진다 | Hands world landmark는 잘라낸 손 영상 기준 추정이다. 시선 방향 보정이 코드에 없다. README의 "팔을 옮길 때 툴 축이 평균 15°/s 회전" 기록과 부합할 수 있다 | 손 자세를 고정한 채 좌우로 이동시키며 R_hand 변화 측정 |
| H2 | 손 속도 추정 노이즈로 적응 gain이 0.4 근처에서 흔들린다 | 속도 창이 0.15 s이고 최소 gain 기준이 0.03 m/s다. 3 mm Jitter면 속도 노이즈가 0.02 m/s 수준이다 | 기록 CSV의 `gain` 열 분석 |
| H3 | 처리 속도가 30 fps에 못 미쳐 프레임이 밀리며 지연이 더해진다 | 약 20 fps 보고 | 카메라 timestamp 대 처리 시각 기록 |
| H4 | MIT 모드(중력 보상 없음)에서 PiPER가 정적 처짐과 Tracking Error를 보인다 | README가 Milly에 대해 언급. PiPER는 미확인 | 정지 자세에서 명령 대 Feedback |

### 3.4 발견하지 못한 문제

IK 해의 급격한 전환은 직전 해에서 출발하는 DLS와 J4 rest 항으로 억제되어 있고, V2에서도 나타나지 않았다. 다만 손목 특이점(J5 ≈ 0)을 지나는 궤적은 아직 시험하지 않았다. Depth 단일 픽셀 사용, 좌표축 부호 오류는 코드에서 발견하지 못했다.

## 4. 원인 구분 (잠정)

| 사용자가 겪은 증상 | 유력한 원인 | 오차 종류 |
|---|---|---|
| 움직임이 의도와 정확히 일치하지 않음 | V5(경로 의존 gain), V4(100 ms 필터 지연) | Mapping |
| 손목 회전, 미세 동작이 안 됨 | C1(1자유도만 전달), C2(deadband), C3과 H1(자세 추정) | Mapping + Perception |
| 노이즈가 로봇에 전달됨 | V3(20 Hz 계단 명령), V4(Jitter 감소 2.3배) | Mapping + Tracking |
| 양팔 정밀 조립이 어려움 | C9(상대 자세 미고려), 로봇 2종 혼용 | Mapping |

이 표는 코드와 합성 입력에 근거한 잠정 판단이다. 각 원인의 실제 비중은 RGB-D 기록과 로봇 Feedback으로 측정해야 확정된다.

## 5. 다음 작업

1. RGB-D 원본과 카메라 timestamp를 저장하는 기록기와 Offline Replay (C5, C11 해소, H1~H3 측정의 전제)
2. 비전 주기 목표를 100~200 Hz로 보간하는 기준 궤적 생성기 (V3)
3. 회전 3자유도 전달과 SO(3) 필터, deadband 대체 (C1, C2, C4)
4. 경로 독립적인 Precision Mode (V5의 대안: 명시적 배율 전환 + reanchor)
5. 실물: FK 대 Feedback 대조, MIT 모드 Tracking Error, TCP offset 실측

## 변경 기록: 정밀 모드 (2026-11-25, SIMULATION_ONLY)

- 문제: 속도 적응 gain 은 프레임별 손 이동에 그때의 gain 을 곱해 누적하므로 경로에 의존한다.
- 변경: 기본값을 고정 스케일로 바꾸고 `p` 키 정밀 모드(스케일 ×0.2, 전환 시 기준 재설정)를 추가했다. 속도 적응은 `--adaptive` 또는 `a` 키로 남겼다.
- 근거: Vuong 외(2021)의 dynamic motion scaling. 이산 스케일과 전환 시 기준점 재설정으로 clearance 3 mm 삽입을 보고했다.
- dry-run 시험(손 10 cm 를 0.25 m/s 로 올리고 0.03 m/s 로 되돌림): 고정 스케일 0.01 mm, 속도 적응 60 mm 어긋남. 전환 순간 TCP 변화 0.1 mm 미만.
- 미검증: 실제 카메라 입력과 실물 로봇. 배율 0.2 는 잠정값이며 조작자 시험으로 정한다. 양손 사용 중의 전환 입력(발판, 제스처)은 미정이다.

## 변경 기록: 회전 3자유도와 IK 보정 (2026-11-25, SIMULATION_ONLY)

- **새로 찾은 결함 (C16)**: `IK_REST_WEIGHT`(J4 를 0 쪽으로)는 목적함수에 더해지는 항이다. 6-DoF 는 여유 자유도가 없으므로 J4 ≠ 0 인 자세에서 TCP 가 목표에서 벗어난다. dry-run 에서 손을 옆으로 8 cm 옮기면(J4 ≈ −21°) 위치 4.5 mm, 방향 2.0° 오차가 정상 상태로 남았다. 경고 문턱(`IK_REACH_WARN_M`)보다 작아 화면에도 표시되지 않는다. 기존 `twist` 모드에서도 생긴다.
- 조치: rest 를 넣어 구한 해를 초기값으로 rest 없이 한 번 더 푼다(`IK_REFINE`). 같은 조건에서 0.09 mm / 0.02°. 손목 특이점 근처의 J4/J6 거동은 실물에서 확인이 필요하다.
- `full` 회전 모드: deadband 를 0 으로, 방위각 따라가기를 끔. dry-run 에서 20° 단일 축, 복합 축, 2° 회전 모두 0.5° 이내로 전달되고 회전 중 TCP 위치 변화는 2 mm 이내다.
- 손 방향 필터를 SO(3) One Euro 로 교체. 합성 입력에서 이전 필터와 떨림(1.67°)과 지연(65~94 ms)이 같다. 즉 떨림을 더 줄인 것이 아니라 큰 회전에서도 출력이 올바른 회전행렬이 되게 한 것이다.
- 미검증: 실제 MediaPipe 손 방향의 떨림 크기. deadband 없이 쓸 수 있는지는 녹화 데이터로 판단해야 하며, 그 전까지 기본 모드는 `twist` 로 둔다.

## 변경 기록: RGB-D 기록기와 Offline Replay (2026-11-25, IMPLEMENTED, 카메라 미검증)

- `rgbd_io.py`: 기록기(별도 스레드, 대기열이 차면 프레임을 버리고 누락 수 기록)와 재생 소스. `HumanTracker(source=ReplaySource(dir))` 로 카메라 대신 기록을 읽는다.
- `human_tracker.py`: `read()` 를 `grab()`(프레임 받기)과 `process()`(추정)로 나눴다. 카메라 timestamp, timestamp domain, host 수신 시각을 프레임마다 남긴다. 카메라 초기화 코드는 `_init_camera()` 로 옮기기만 했다.
- `record_rgbd.py`(로봇 없이 녹화), `replay_rgbd.py`(다시 처리 + 요약 지표), `teleop.py` 의 `v` 키, CSV 의 `t_cam_ms` / `cam_age_ms` 열.
- 이로써 C13(카메라 timestamp 미사용)과 C14(RGB-D 원본 미기록)가 코드상 해결됐다.
- 검증한 것: 합성 프레임으로 기록 → 재생 일치(depth 는 비트 단위, PNG 컬러도 비트 단위), 누락 처리, 보정 시점 복원, 재생 → 추정 → 요약까지의 경로. 테스트 5개.
- 검증하지 못한 것: 실제 RealSense 에서의 `grab()`(옮긴 코드와 새 timestamp 호출), 실제 사람 영상에서의 추정 결과, timestamp domain 이 global_time 으로 나오는지, 30 fps 에서의 실제 누락률.
- 카메라 연결 후 첫 확인 절차: `python record_rgbd.py --seconds 10 --name check` → 출력의 fps 와 누락 수 확인 → `python replay_rgbd.py <폴더>` 의 `cam_to_host_ms`, `valid_pct` 확인.

## 변경 기록: 양팔 충돌 검사 (2026-11-26, SIMULATION_ONLY)

- 문제 (C12): 두 팔 사이 충돌을 검사하는 코드가 없었다.
- 변경: `collision.py` (capsule 모델, 선분 간 거리). `teleop.py` 가 새 목표마다 상대 팔의 현재 명령 위치와 목표 위치 모두에 대해 거리를 계산하고, 최소 거리 3 cm 안으로 들어가는 목표는 버린다.
- dry-run 시험 (base 간격 0.5 m, 왼손을 오른쪽으로 45 cm): 왼팔이 최소 거리 직전에서 멈추고 오른팔은 움직이지 않으며, 손을 되돌리면 다시 따라온다. 계산 시간 0.41 ms.
- 한계: 반지름은 매뉴얼 치수도에서 잡은 값이고 실측이 아니다. 케이블, 잡은 물체, 작업대 위 물체는 모델에 없다. 목표 자세만 검사하고 그 사이 경로는 검사하지 않는다(프레임당 이동량이 작다는 전제). base 배치는 사용자가 넣은 값을 그대로 믿는다.

## 변경 기록: 양팔 상대 자세 (2026-11-26, SIMULATION_ONLY)

- 설계 판단: 6-DoF 두 대는 12 관절로 절대 자세 6 + 상대 자세 6 = 12 자유도를 정하므로 여유가 없다. 두 목표가 모두 도달 가능하면 통합 IK(12-DoF QP)와 팔별 IK 의 해가 같다. 그래서 통합 solver 를 새로 만들지 않고, 목표를 만드는 단계에서 상대 자세를 우선하도록 했다.
- 상대 정밀 모드(`f`): 손 이동을 공통 성분과 차이 성분으로 나눠 차이 성분에만 작은 배율을 준다. 같은 배율이면 기존 방식과 수식상 동일하고, 배율을 다르게 줄 때만 차이가 생긴다.
- 강체 연결(`l`): 따라가는 팔의 목표를 이끄는 팔의 **적용된 목표**에서 계산하고, 따라가는 팔이 갈 수 없으면 두 팔 모두 그 목표를 버린다. 한 팔이 한계에 걸려도 상대 자세가 유지된다.
- dry-run 결과: 상대 흔들림 7.2 mm → 1.5 mm (손마다 무관한 3 mm 노이즈), 강체 연결 중 상대 자세 오차 최대 0.17 mm / 0.03°.
- 확인되지 않은 것: "카메라 한 대에서는 두 손의 공통 오차가 상쇄된다"는 가정. 위 수치는 무관한 노이즈를 가정한 합성 결과이고, 실제 두 손 오차의 상관은 녹화로 재야 한다. 실물에서는 base 배치 오차와 두 팔의 추종 오차가 상대 자세 오차에 그대로 들어간다(piper_sdk issue #127: 같은 궤적에서 두 대가 2~3 cm 어긋났다는 보고).
- 남은 것: 이끄는 팔 선택(지금은 왼팔 고정), 강체 연결 중 상대 자세의 미세 조정, base 간 Calibration.

## 변경 기록: MuJoCo 동역학 시뮬레이션 (2026-11-26, SIMULATION_ONLY)

- `sim_mujoco.py`: MuJoCo Menagerie 의 agilex_piper 모델 두 대 + 작업대 + 물체. 위치 제어기를 `mj_step` 으로 적분한다. `teleop.py --sim` / `--demo` 가 사용한다.
- 모델 대조에서 확인한 것: Menagerie 모델은 구형 URDF 기준이다. 우리 FK (신형 DH, SDK FK 및 매뉴얼의 영점 좌표 X 56.128 / Z 213.266 mm 와 일치) 와 약 10 mm 차이가 났고, joint2 +2.0°, joint3 −2.0° 를 더하자 1.42 mm 로 줄었다. 남은 차이는 모델 link6 의 옆 방향 offset (1.4 mm) 이다. 04 노트의 "신형과 구형은 joint2, joint3 에서 약 2° 차이" 가 수치로 재확인됐다.
- 시연 (가짜 손 궤적) 결과: 상자 (30 × 30 × 60 mm, 50 g) 를 집어 15 cm 들고, 손목을 60° 비틀었다 되돌리고, 제자리에 내려놓는다. 시뮬레이션 관절의 명령 대비 오차는 최대 약 6° (빠른 이동 중).
- 모델 기본 Gripper 이득으로는 손목을 비트는 동안 상자가 미끄러져 내려놓을 때 넘어졌다. 잡는 힘을 약 8 N 으로 올려 해결했다. 이 값은 실측이 아니다.
- 이 시뮬레이션으로 알 수 없는 것: 실제 PiPER 의 추종 지연과 오차, 실제 Gripper 의 파지력과 마찰, 손 인식의 떨림 (`--demo` 는 인식을 쓰지 않음).

## 변경 기록: 가구 조립 시뮬레이션 (2026-11-26, SIMULATION_ONLY)

- `sim_furniture.py` (소형 탁자 부품과 체결 규칙), `demo_assembly.py` (화면을 보고 손을 움직이는 가짜 조작자), `teleop.py --demo assembly` / `--sim --scene table`.
- 결과: 실제 창으로 3 회 실행해 3 회 모두 다리 4 개가 제자리에 섰다 (위치 2 mm, 기울기 0.1° 이내, 약 70 초). 판정은 자세 기준이다. 처음에는 체결 표시만 보고 성공으로 판단했다가 그림에서 상판이 튕겨 나간 것을 보고 판정 방식을 바꿨다.
- 연구에 의미가 있는 관찰 (시뮬레이션 한정, 실물 미확인):
  1. 기운 Gripper 로 잡은 긴 부품은 기운 채 들리고, 위치만 맞춰서는 삽입되지 않았다. 손목 회전 3자유도로 부품 축을 바로잡아야 했다. 지시서의 "손목 회전이 정밀 조립의 병목" 이라는 문제 설정과 맞는다.
  2. 조작 루프의 시간 어긋남 (별도 프로세스 실시간 실행) 만으로 성공률이 3/3 에서 1/3 로 떨어졌다. End-to-end Latency 가 조립 성공률에 직접 영향을 준다는 가설을 세울 근거가 된다.
- 한계: IKEA 실제 부품이 아니다. 나사 체결, dowel 끼워맞춤 힘, 부품 공차는 없다. 제어기 이득과 파지력은 실측이 아니다. 가짜 조작자는 부품 위치를 오차 없이 안다.

## 변경 기록: IKEA UTTER 탁자 (2026-11-26, SIMULATION_ONLY, 미완성)

- `sim_utter.py` (상판, 돌려 끼우는 다리, 나사 관절, 지그), `demo_utter.py` (가짜 조작자), `teleop.py --demo utter` / `--sim --scene utter`.
- 된 것: 나사 관절 (밀면 안 들어가고 돌리면 들어감, 테스트), teleop 경로로 다리 2 개를 집어 맞물리고 160° 씩 4 번 돌려 끝까지 조이기 (1.47 바퀴, 깊이 오차 0.3 mm), 지그의 상판 180° 회전.
- 안 된 것: 3, 4 번째 다리. 받침에서 들어 올리는 단계에서 20 초 안에 끝나지 않는다. 받침 간격을 넓혀도 같았고 원인을 확인하지 못했다.
- 연구에 의미가 있는 관찰 (시뮬레이션 한정):
  1. PiPER 로 "축 둘레로 돌리는" 작업을 하려면 Gripper 축이 대상 축과 나란해야 하는데, 수평 자세는 손목 특이 자세 (J4, J6 동축) 다. 작업물을 30° 기울이면 피할 수 있었다. 실제 조립 실험의 작업물 배치를 정할 때 그대로 쓸 수 있는 제약이다.
  2. 손 회전을 기준 대비 회전으로 넘기는 현재 Mapping 은 한 번에 180° 미만만 다룰 수 있다. 여러 바퀴 돌리는 작업에는 Clutch (놓고 되감기) 가 반드시 필요하다.
  3. 축 둘레 각 (roll) 을 정해 주지 않고 "지금 값 유지" 로 두면 방향 보정이 쌓여 roll 이 흘러 J6 가 한계에 닿았다. 방향 목표는 완전히 정해 줘야 한다.
- 한계: 다리 치수와 나사 깊이는 추정값. 공식 CAD 아님. 상판은 지그에 고정. Gripper 힘과 접촉 파라미터는 실측이 아니라 시뮬레이션이 동작하도록 고른 값.

## 실물 확인: 카메라 (2026-11-26, VERIFIED — 사람 없는 장면)

D435i 를 처음 연결해 확인한 값이다. 처음 두 번은 케이블 문제로 USB 에 잡히지 않았고, 케이블과 포트를 바꾼 뒤 잡혔다.

| 항목 | 값 | 비고 |
|---|---|---|
| 연결 | USB 3.2, firmware 5.12.7.100 | |
| 스트림 | 848x480, 29.9 fps (간격 중앙값 33.5 ms, 3 초에 프레임 번호 누락 2) | `scripts/check_camera.py` |
| timestamp domain | `global_time` | host 시계와 같은 축 → 카메라 timestamp 로 지연을 잴 수 있음 |
| 촬영 → host 수신 | 중앙값 31.8 ms, 95 백분위 36.5 ms | 추정 없이 프레임만 받을 때 |
| 10 초 녹화 | 273 프레임 (27.3 fps), 누락 0, 93 MB (9.3 MB/s, JPEG) | `record_rgbd.py`, MediaPipe 추정을 같이 돌림 |
| 녹화 중 촬영 → 수신 | 중앙값 49.3 ms, 95 백분위 65.1 ms | 추정이 루프를 늦춰 프레임이 대기함 |
| MediaPipe 계산 시간 | 중앙값 28.0 ms, 95 백분위 44.9 ms (CPU) | `replay_rgbd.py` 로 다시 잰 값. 사람이 없는 장면 |
| IMU | 읽지 못함 (권한) | udev 규칙이 없음. 그동안은 `--camera-pitch` 로 기울기를 직접 지정 |

- 이로써 `HumanTracker.grab()` (옮긴 카메라 코드와 새 timestamp 호출), 기록기, 재생이 실제 카메라에서 동작함을 확인했다.
- 찾은 버그: `record_rgbd.py` 와 `replay_rgbd.py --show` 가 `tracker.draw()` 의 반환값 (없음) 을 영상으로 써서 첫 프레임에 죽었다. 고쳤다.
- 아직 모르는 것: 사람이 있을 때의 추정 품질과 계산 시간. 이 녹화에는 사람이 없어 손 검출률은 의미가 없다.
- 계산 시간 28 ms 는 카메라 주기 33 ms 에 거의 찬다. 여기에 Mapping, IK, 화면 표시가 더해지므로 지금 구조로는 30 fps 를 유지하기 어렵다 (녹화 때 27.3 fps).

## 실물 확인: 사람이 있는 첫 녹화와 Gripper 버그 (2026-11-26)

사용자가 `--sim` 으로 직접 해 보고 "Gripper 가 안 열린다" 고 알려 와서 10 초 녹화 (`rgbd_20261126_023235_grip`, 양손을 벌렸다 오므리기) 로 확인했다.

| 항목 | 값 | 비고 |
|---|---|---|
| 손 검출 | 왼손 99.5 %, 오른손 100 % (202 프레임) | 카메라 정면, 앉은 자세, 약 1 m |
| grip 값 (엄지–검지 거리 / 손바닥 크기) | 0.08 ~ 1.39, 오므리면 0.16~0.30, 벌리면 0.83~1.36 | 닫힘 기준 0.45, 열림 기준 0.70 을 모두 넘나듦 → 기준값은 문제가 아님 |
| MediaPipe 계산 시간 | 중앙값 40.7 ms | 사람이 없을 때 28 ms. 양손 추정이 더해짐 |
| 녹화 fps | 20.8 | 계산 시간 때문에 30 fps 를 못 채움 |
| 연속 프레임 사이 손바닥 이동 | 왼손 RMS 6.6 mm, 오른손 4.2 mm | 손을 움직이는 녹화라 Jitter 가 아님 |
| 촬영 → 수신 지연 | 처음 119 프레임은 음수 (−89 → −300 ms), 뒤쪽은 +41~64 ms | 스트림을 연 직후 카메라 timestamp 가 host 시계에 맞춰지는 중으로 보임. 처음 몇 초의 값은 지연 측정에 쓰면 안 됨 |

- **원인은 손 인식이 아니라 시뮬레이션 버그였다.** 빈손으로 닫으면 손가락 두 개가 서로를 지나쳐 엇갈린 채 끼었고 (간격 −9.4 mm), 열라는 명령에도 풀리지 않았다. 전날 잡는 힘 (이득) 만 올리고 감쇠는 그대로 둔 탓이다. 감쇠를 같이 올리고 닫힘 명령에 최소 간격을 두었다. 빈손으로 닫고 열기를 3 번 반복하는 테스트를 세 장면 모두에 추가했다.
- 이 버그는 물체를 잡는 시연과 테스트에서는 드러나지 않았다 (손가락 사이에 항상 물체가 있었음). 사람이 직접 써 보고서야 나왔다.
- 새로 드러난 것: 사람이 있을 때 계산 시간이 40 ms 라 지금 구조로는 20 fps 다. Perception 을 별도 프로세스로 나누거나 더 빠른 모델로 바꿔야 하는 근거가 생겼다.
