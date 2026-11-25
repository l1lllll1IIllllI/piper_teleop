# 논문 및 방법 비교표 (PAPER_COMPARISON_KR)

- 조사일: 2026-11-25. 수치의 출처와 조건은 [LITERATURE_REVIEW_KR.md](LITERATURE_REVIEW_KR.md)에 연결된 조사 노트에 있다.
- 대부분 요약 도구를 거쳐 읽은 값이므로 인용 전에 원문과 대조한다. N/A는 논문이 보고하지 않은 항목이다.
- 같은 열의 수치라도 데이터셋과 평가 조건이 다르면 우열을 뜻하지 않는다.

## 1. Vision 기반 교시 시스템

| 시스템 | 분류 | 입력 장치 | 손목 위치를 얻는 방법 | 로봇 명령 방식 | 보고된 정밀도 / 지연 | 코드 | 우리에게 주는 것 |
|---|---|---|---|---|---|---|---|
| AnyTeleop | RSS 2023 | RGB 또는 RGB-D 1대 이상 | Keypoint 픽셀의 Depth + PnP | 25 Hz 추정 → 120 Hz 궤적 생성 (GPU) | RGB-D가 RGB보다 빠르고 오류가 적음 (87 s / 21.8 % 대 109 s / 28.1 %) | dex-retargeting만 확인 (MIT) | Perception과 제어 주기 분리, Depth 사용 근거 |
| Vuong 외 | arXiv 2021 | RGB-D 1대 | Depth deprojection, Orientation은 FrankMocap | 추정 10 Hz, 목표점 단위 (controller 2~3 s) | clearance 3 mm 이하 삽입 3/3 성공 (9.7 ± 0.8 분), 고정 Scaling은 실패 | 없음 | 이산 Scaling(0.3 / 0.02 / 0)과 전환 시 기준점 재설정 |
| OAT | ICRA 2026 | RGB 1대 | 재투영 최적화 | 루프 17~31 ms (UR5 한 팔) | FreiHand 손목 오차 4.3~11.4 cm (MediaPipe 사용 시, 검출률 15.33 %) | 찾지 못함 | Gripper 개폐 중 손목 고정, Depth 무효 시 fallback |
| Xiang 외 | IROS 2025 | RGB 1대 + MediaPipe | 깊이 보정한 MediaPipe 3D (Depth 센서 없음) | FABRIK 계열 IK, 6-DoF 실물 한 팔 | 동작 중 EE 최대 오차 31.6 mm / 0.0925 rad, 지연 약 0.27 s | 없음 | 팔 형상 평가 지표, 6-DoF 형상 모방의 실제 수준 |
| Tan 외 | arXiv 2026 | XR 장치 (카메라 아님) | XR 추적 | solver 90 Hz → 200 Hz 보간 출력, 7-DoF 양팔 | 정지 손목 오차 2.87 ± 1.52 mm, solve 4.35 ms | 미확인 | 관측 신뢰도 기반 가중, 출력 단 보간, J-PARSE |
| da Silva 외 | LARS 2025 | RGB-D 1대 | 5×5 창 median Depth | 5 Hz 루프 | OptiTrack 대비 평균 7 cm | 있음 (라이선스 미확인) | jump 프레임 폐기 규칙, 저주기 명령의 한계 |
| Bunny-VisionPro | IROS 2025 | Apple Vision Pro | VR 추적 | CPU IK 0.74 ms (singularity, 충돌 포함 15.93 ms) | N/A | 있음 | singularity 항을 넣은 CPU IK |
| Open-TeleVision | CoRL 2024 | VR + 능동 stereo | VR 추적 | CLIK | N/A | 있음 | 엄지-검지 거리의 연속 Gripper Mapping |
| DexPilot | ICRA 2020 | 카메라 4대 | 모델 기반 추적 | N/A | End-to-end 약 1초 | 없음 | 기준선 |
| AgileX 공식 데모 | 저장소 | RGB-D 1대 + MediaPipe | Depth | ROS Noetic, Pinocchio IK | 평가 없음 | 있음 | PiPER 1대, **위치만 제어** (회전, Gripper 0 고정) |

## 2. Perception 모델

세부 표(모델 30여 개)는 [02 노트 1절](research_notes/02_pose_hand_estimation.md)에 있다. 아래는 후보와 Baseline만 추린 것이다.

| 모델 | 분류 | 출력 | 손목 Orientation | Metric 3D | 보고된 정확도 | 보고된 속도 | 라이선스 | Python 3.10 + RTX 5090 |
|---|---|---|---|---|---|---|---|---|
| MediaPipe Pose + Hands | CVPR 2020 workshop | 33점 + 손당 21점 | 출력 없음 (Landmark에서 계산) | 상대 좌표 (m 단위 추정) | N/A | Hands 12.27 ms GPU (Pixel 6) | Apache-2.0 | 쉬움 |
| RTMW-l 384×288 | arXiv | 2D 133점 (몸, 손 42점 포함) | 출력 없음 (Depth로 올린 점에서 계산) | Depth 필요 | 70.1 AP (COCO-WholeBody) | N/A | Apache-2.0 코드 | rtmlib로 쉬움 (torch 불필요) |
| WiLoR | CVPR 2025 | MANO 손 mesh | **직접 출력** | weak perspective, Depth 정렬 필요 | PA-MPJPE 5.5 mm (FreiHAND), 7.5 mm (HO3D-v2). HO3D Jitter 5.92 (HaMeR 20.43) | 논문 N/A. 이 PC 실측: 손 2 개 복원 17 ms (float16) | 가중치 CC BY-NC-ND 4.0, MANO 비상업 | 중간 (버전 고정 해제 필요) |
| HaMeR | CVPR 2024 | MANO 손 mesh | MANO 파라미터에 포함 | Depth 정렬 필요 | PA-MPJPE 6.0 mm (FreiHAND), 7.7 mm (HO3D-v2) | N/A | 코드 MIT, MANO 비상업 | 어려움 (`mmcv==1.3.9`) |
| Fast SAM 3D Body | arXiv 2026 | 몸 + 손 mesh | 포함 (품질 미검증) | Depth 보정 필요 | 3DPW MPJPE 59.5, FreiHAND PA-MPJPE 5.67 mm | 교시 65 ms (RTX 5090) | 코드 MIT, 가중치 SAM License | 중간 (가이드는 Python 3.11) |

### 선정

| 후보 | 구성 | 선정 이유 | 약점 |
|---|---|---|---|
| Baseline | MediaPipe Pose + Hands + Depth | 기존 시스템. 비교 기준 | Orientation을 Landmark 3점에서 계산 |
| A | RTMW + Depth Lifting | 모델 하나로 팔과 손을 얻어 좌우 대응이 일관됨. 설치 위험 최소 | Orientation이 Depth 노이즈에 직접 노출 |
| B (주 후보) | RTMW(팔) + WiLoR(손) + Depth 정렬 | Orientation을 네트워크가 직접 회귀. Jitter가 낮게 보고됨 | 추론 속도 미보고, 비상업 라이선스, 양손 접촉 미고려 |
| C (탐색) | Fast SAM 3D Body | 같은 GPU에서 교시 사례. 팔 전체가 하나의 기구학 모델 | arXiv, 손목 출력 품질 미검증, 65 ms |

### 제외

| 대상 | 이유 |
|---|---|
| SMPLer-X, OSX | 오래된 torch/mmcv 고정으로 RTX 5090 설치가 사실상 불가, 속도 부족 |
| TokenHMR, WHAM, GVHMR | 손 자세가 없음 |
| Sapiens, Sapiens2 | 실시간 부적합, Python 3.12 요구 |
| ViTPose, DWPose | 같은 벤치마크에서 RTMW가 더 높고 가벼움 |
| HandOS, Hamba | 실시간 아님 또는 코드 공개 미확인 |
| RGB만으로 손목 위치 추정 | Depth보다 오차가 크다고 두 논문이 보고. fallback으로만 유지 |

## 3. Retargeting 방법

| 방법 | 대표 문헌 | 6-DoF PiPER 적용 | EE 정밀도 | 팔 형상 반영 | 계산 | 판단 |
|---|---|---|---|---|---|---|
| Relative 6D TCP Mapping + QP differential IK | Vuong, XRoboToolkit, mink/pink | 그대로 적용 | 가장 높음 (EE가 목적) | 없음 | CPU ms 단위 | **1순위** |
| Closed-form 전체 branch IK + 팔꿈치 기반 branch 선택 | TAICHI, Xiang FRSE 2024 | 적용 가능 (DH상 Pieper 구조) | 유지 | 이산 선택만 | 매우 빠름 | **2순위** (초기화, 재초기화, 도달 가능성 검사) |
| 허용 범위 기반 완화 IK + 팔꿈치 항 | RangedIK, Tan 외 | tilt 허용만 팔꿈치를 움직임 | 낮아짐 | 연속 | CPU | 3순위, 자유 공간 전용 |
| 양팔 상대 자세 task (12-DoF 통합 QP) | Chiacchio 1996, Adorno 2010 | 적용 가능 | 상대 자세 기준 높음 | 없음 | CPU | 4순위, 조립 구간 전용 |
| 방향 정렬 closed-form | SEW-Mimic | 평면 밖 성분을 맞출 수 없음, 저자가 tabletop 팔 적용 불가로 기술 | EE 위치 미제어 | 최대 | 0.587 ms (median) | 비교군 |
| Joint-space 직접 Mapping | — | 관절 대응이 없음 | 통제 불가 | 부분 | 최소 | 비교군, 비권장 |
| Keypoint 위치 정합 | GMR (ICRA 2026) | 대응 Keypoint 부족 | 목적이 아님 | 있음 | N/A | 제외 |
| ObjRetarget, Geometry-Preserving 전체 | arXiv 2026 | offline | MPJPE 0.088 m / 손목 변위 오차 52.78~129.68 mm | 있음 | offline | 제외 (Cost 항만 참고) |
| `EndPoseCtrl`로 자세 직접 전송 | piper_sdk | — | branch와 limit 통제 불가 | 없음 | — | 제외 |
| 학습 기반 Retargeting | Telekinesis 등 | 데이터 필요 | 정밀 파지 전달 실패 보고 | — | — | 보류 (지시서 12절 조건 미충족) |

## 4. PiPER 구현 전에 정해야 할 값

| 항목 | 공식 소스의 값 | 조치 |
|---|---|---|
| URDF | firmware S-V1.6-3 이상은 신형, 미만은 구형 (joint2, joint3에서 약 2 deg 차이) | 실물 firmware 확인 후 선택 |
| Modified DH (신형) | d = [123, 0, 0, 250.75, 0, 91] mm, a = [0, 0, 285.03, −21.98, 0, 0] mm | FK 구현 후 SDK `GetFK`와 대조 |
| 관절 범위 | 공식 매뉴얼(EN): J1 ±154, J2 0~195, J3 −175~0, J4 ±102, J5 ±75, J6 ±120 deg | 코드의 soft limit(±150, 0~180, −170~0, ±100, ±70, ±120)이 모두 이 안에 있음. 유지 |
| TCP offset | 공식 치수도: flange에서 follower Gripper 손가락 끝까지 140 mm. 다른 소스는 0.13 / 0.1358 / 0.1425 / 0.145 m | 파지 중심은 끝보다 안쪽이므로 실측으로 확정. 코드의 0.13 m는 끝에서 10 mm 안쪽에 해당 |
| 명령 단위 | `JointCtrl` 0.001 deg, `GripperCtrl` 0.001 mm | 변환 계층에 단위 테스트 |
| 제어 주기 | 200 Hz 권장 (issue #130 답변) | 실측으로 확인 |
| 모드 전환 | 매뉴얼: teaching(MIT) 모드에서 상위 제어로 바꿀 때는 영점에서만 전환 | 실물 시험 절차에 반영 |
| CAN | `gs_usb`, 1 Mbps, 양팔은 USB-CAN 모듈 2개와 port별 이름 지정 | 연결 후 확인 |
| 미해결 issue | 두 대의 같은 궤적이 2~3 cm 어긋남(#127), 외력 하 관절 Feedback 어긋남(#120) | Tracking 실험에서 직접 확인 |
