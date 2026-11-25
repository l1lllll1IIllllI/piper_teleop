# 문헌 조사 종합 (LITERATURE_REVIEW_KR)

- 조사일: 2026-11-25
- 상태: **IMPLEMENTED (조사 완료, 원문 대조 미완)**. 대부분의 페이지를 자동 요약 도구를 거쳐 읽었다. 직접 원문 텍스트를 읽은 것은 AnyTeleop, OAT, Retargeting 핵심 논문 4편, 그리고 사용자가 제공한 PDF 10편(6절)이다. 그 외 논문의 수식과 표 수치는 구현이나 인용 전에 원문과 대조해야 한다.
- 논문에 없는 수치는 N/A로 적었다. 서로 다른 데이터셋과 조건의 수치는 우열 비교에 쓰지 않는다.

이 문서는 결론과 목차다. 논문별 17개 항목 분석은 아래 조사 노트에 있다.

| 노트 | 내용 |
|---|---|
| [research_notes/01_vision_teleop.md](research_notes/01_vision_teleop.md) | Vision 기반 교시 시스템 13편 + 공개 저장소 8개 |
| [research_notes/02_pose_hand_estimation.md](research_notes/02_pose_hand_estimation.md) | Body/Whole-body/Hand 모델, RGB-D Fusion 사례, 데이터셋, 설치 호환성 |
| [research_notes/03_retargeting.md](research_notes/03_retargeting.md) | Retargeting 논문, 6-DoF 무여유 구조 분석(5절), 방법 순위(6절) |
| [research_notes/04_piper_official_facts.md](research_notes/04_piper_official_facts.md) | PiPER 공식 URDF, DH, piper_sdk, CAN, GitHub issue |
| [PAPER_COMPARISON_KR.md](PAPER_COMPARISON_KR.md) | 비교표와 선정/제외 결과 |
| [../references.bib](../references.bib) | BibTeX 160건 (저자 목록이 미검증인 항목은 `note`에 표시) |

## 1. 지시서에 적힌 서지의 검증 결과

| 지시서 표기 | 확인 결과 | 분류 |
|---|---|---|
| AnyTeleop, RSS 2023 | 확인 | 학회 |
| Single RGB-D Camera Teleoperation for General Robotic Manipulation | Vuong 외, arXiv:2106.14396. 게재처 표기 없음, 코드 없음. 본문 통독(6절). supplementary는 PDF에 없음 | arXiv |
| Bunny-VisionPro, IROS 2025 | 확인 (사용자 제공 PDF 머리말, DOI 10.1109/IROS60139.2025.11247017). 2026-11-25 정정: 처음 조사에서는 확인하지 못해 arXiv로 적었음 | 학회 |
| Open-TeleVision | CoRL 2024 (PMLR 270) | 학회 |
| Pose Retargeting from a Single RGB Camera (이하 OAT), ICRA 2026 | 게재 확인 (PDF 머리말, DOI 10.1109/ICRA57385.2026.11697437). 본문은 open-source라고 적었으나 저장소 주소는 PDF에 없음 | 학회 |
| Monocular … Human Arm Configuration Imitation, IROS 2025 | Xiang 외, 게재 확인 (DOI 10.1109/IROS60139.2025.11246483). 본문 통독(6절) | 학회 |
| SEW-Mimic, 2026 | arXiv:2602.01632. 코드 미공개 | arXiv |
| ObjRetarget, IROS 2026 | arXiv:2607.03828. **IROS 게재 확인 못함** | arXiv |
| Geometry-Preserving … from Monocular Video, 2026 | arXiv:2609.37776 | arXiv |
| HaMeR, CVPR 2024 | 확인 | 학회 |
| WiLoR, CVPR 2025 | arXiv comment와 README 기준 (CVF 페이지는 열지 못함) | 학회 |

## 2. 문헌에서 확인된 사실

1. **단일 카메라의 손목 절대 위치 오차는 cm 단위다.** Ground Truth와 비교한 문헌은 두 편이며 4.3~11.4 cm(OAT, RGB, MediaPipe)와 평균 7 cm(da Silva, RGB-D, OptiTrack)다.
2. **RGB-D 한 대와 평행 Gripper로 mm급 삽입을 보고한 문헌은 Vuong 외 한 편이다.** 조건은 동적 Motion Scaling(배율 0.3 / 0.02 / 0)이었고 고정 배율은 실패했다.
3. **카메라 한 대로 양손이 각각 로봇팔을 구동한 실제 로봇 실험은 찾지 못했다.** Vuong은 실제 로봇에서 왼손을 Scaling 전환 입력으로 쓰고 양팔은 시뮬레이션 1회뿐이다. OAT는 오른손만 쓰고 왼손은 키보드를 조작한다. Xiang도 한 팔이다.
4. **End-to-end Latency를 보고한 카메라 기반 문헌은 DexPilot(약 1초)뿐이다.** 병목은 로봇 명령 계층(목표점 단위 명령)에서 반복적으로 나타난다.
5. **Hand 모델 논문은 손목 Orientation 오차를 보고하지 않는다.** 정렬 후 관절 오차(PA-MPJPE 5~8 mm)만 있다.
6. **MediaPipe는 손목 Orientation을 출력하지 않는다.** World Landmark는 미터 단위의 손 중심 기준 상대 좌표다.
7. **WiLoR와 HaMeR는 Metric 깊이를 주지 않는다.** Depth와의 정렬이 필요하다.
8. **6-DoF 팔이 6D TCP 자세를 따르면 팔꿈치를 따로 지정할 자유도가 없다.** 해는 이산적인 IK branch(PiPER는 DH상 최대 8개)뿐이다. 팔 형상을 Cost에 넣은 논문은 모두 EE 오차 증가를 보고했다(7-DoF에서도 손목 오차 +9.8 mm).
9. **PiPER의 `EndPoseCtrl`은 정밀 교시에 부적합하다는 maintainer 답변이 있다.** 내부 IK가 가장 가까운 해를 고르며 다중해 근처에서 관절이 튀고 SDK soft limit이 적용되지 않는다. Feedback과 권장 제어 주기는 200 Hz다.
10. **PiPER를 카메라만으로 양팔 교시한 학회 논문은 찾지 못했다.** AgileX 공식 MediaPipe 데모는 위치만 제어한다.

## 3. 우선 구현할 후보 (선정 이유는 비교표 참조)

- **Perception**: MediaPipe Baseline과 다음 세 가지를 같은 영상으로 비교한다.
  - A: RTMW(rtmlib, ONNX) + Depth Lifting
  - B: 팔은 RTMW, 손은 WiLoR + Depth 정렬 (주 후보)
  - C: Fast SAM 3D Body (탐색용)
- **Retargeting**: Clutch와 가변 Motion Scaling을 갖춘 Relative 6D TCP Mapping → PC에서 QP differential IK → 200 Hz `JointCtrl`. 그다음 closed-form 전체 branch IK와 팔꿈치 기반 branch 선택, 자유 공간 전용 팔 형상 항, 조립 구간 전용 양팔 상대 자세 task 순이다.
- **보조 기능**: Gripper 개폐 중 손목 명령 고정(OAT의 grasp stabilization), 추적 이상 처리 규칙(jump 폐기, hold, 재기준화).

이 선정은 문헌 근거에 따른 잠정안이다. 기존 piper_teleop 코드 분석과 Offline Benchmark 결과로 확정한다.

## 4. 문헌이 답하지 않아 직접 측정해야 하는 것

- RGB-D 기반 손목 위치와 Orientation의 정지 Jitter, 거리별 오차
- 양손 동시 추적에서의 Occlusion과 좌우 ID 전환 빈도
- 양손이 모두 구동 중일 때의 Clutch와 Scaling 입력 방식
- 카메라에서 로봇 동작까지의 End-to-end Latency
- PiPER의 명령 대비 Tracking Error와 명령~Feedback 지연
- Joint Limit 적용 후 실제로 남는 IK branch 수
- "양손 상대 자세가 절대 자세보다 정확하다"는 가정의 진위
- PiPER TCP offset 실측 (공식 소스 값이 0.13 / 0.1358 / 0.1425 / 0.145 m로 다름)

## 5. 주요 미확인 항목

- Vuong 외의 회전 Mapping 수식 (supplementary에 있고, 받은 PDF에는 없음)
- PiPER 실물의 firmware 판과 매뉴얼 판의 대응 (매뉴얼 PDF에 판 표기를 찾지 못함)
- WiLoR, HaMeR, RTMW의 RTX 5090 실제 추론 속도
- Python 3.10 + RTX 5090에서 동작하는 onnxruntime-gpu 버전
- 노트별 전체 목록: 01의 8절, 02의 10절, 03의 7절, 04의 요약 4

## 6. 원문 대조 기록 (2026-11-25, 사용자 제공 PDF와 AgileX 공식 매뉴얼)

본문을 직접 읽고 확인한 내용이다. 해석은 "해석:"으로 구분했다.

### Xiang 외, IROS 2025 (단일 RGB, 팔 형상 모방)

- 입력은 RGB 1대와 MediaPipe 33점이다. Depth 센서는 없고, 몸 기울기와 팔 길이 비율로 깊이를 보정한다. Kalman filter로 평활한다.
- 사람 Keypoint에서 7-DoF 가상 팔의 관절각을 해석적으로 구하고, 그 FK로 EE 목표와 팔꿈치 목표를 만든다(작업 공간 재조정).
- IK는 FABRIK 계열 반복법이다. 로봇의 "등가 팔꿈치 점"을 사람 팔꿈치 목표에 가깝게 놓은 초기 형상에서 출발해 EE 오차가 문턱 아래가 될 때까지 backward/forward 단계를 반복한다.
- 실험: 6-DoF 실물(STR 400, Gripper)과 7-DoF 시뮬레이션. 비교 대상은 Newton-Raphson IK 하나다.
- 수치: 동작 중 EE 최대 오차 31.6 mm / 0.0925 rad (6-DoF), 35.7 mm (7-DoF). 정지 후 오차는 약 1e-3 mm. 지연 약 0.27 s. 저자는 동작 중 오차의 원인을 필터와 통신 지연으로 적었다.
- 물체 조작이나 정밀 작업 평가는 없다. 한 팔, 절대 위치 Mapping이다.
- 해석: 6-DoF에서 EE 6D를 정확히 맞추면 남는 자유도가 없으므로, 이 방법의 팔 형상 반영은 사실상 초기 형상(IK branch) 선택으로 작동한다. 논문은 이 점을 따로 논하지 않는다. 03 노트 5절의 분석과 어긋나지 않는다.
- 평가 지표(팔꿈치 거리, 팔 평면 회전각, 팔꿈치 굽힘각)는 그대로 가져다 쓸 수 있다.

### Vuong 외, arXiv 2021 (단일 RGB-D)

- MediaPipe로 손 2D Keypoint → 손 영역 crop → FrankMocap으로 손목 Orientation, 손목 위치는 Depth deprojection. 추정 노드 10 Hz.
- 조작자가 축마다 손을 움직여 operator frame을 정의한다(RANSAC 직선 맞춤). 세 직선이 직교하지 않으므로 비직교(oblique) 좌표계를 써서 같은 손 동작이 같은 로봇 축 이동이 되게 했다.
- Scaling α는 이산 3단계다: 0.3(기본), 0.02(왼손이 일정 높이 아래), 0(왼손 엄지-새끼 간격이 좁을 때, 정지). **α가 바뀔 때마다 operator frame 원점을 현재 손목 위치로 다시 잡는다.**
- peg-in-hole(clearance 3 mm 이하) 3회 모두 성공, 9.7 ± 0.8 분. 고정 α(0.03, 0.3, 0.5, 1.0)는 15분 내 모두 실패.
- 제조사 EE controller가 목표 자세 도달에 2~3 s 걸린다. 양팔은 시뮬레이션 1회뿐이다.
- 회전 Mapping 수식은 supplementary에 있고 받은 PDF에는 없다.

### OAT, ICRA 2026 (단일 RGB)

- 손목 회전: 손목과 MCP 4점(검지~새끼)에 평면을 맞추고 법선과 손목→중지 MCP 방향으로 좌표축을 만든다. Baseline(Landmark 0/5/9/17)과 같은 계열이다.
- 손목 위치: MediaPipe의 상대 3D 관절을 2D 관절에 재투영해 맞추는 최적화(속도 penalty 포함).
- Grasp stabilization: 손 자세 변화 속도가 문턱을 넘으면 변화 직전 손목 자세를 기록하고, 그 구간의 손목 변화량을 bias에 누적해 명령에서 뺀다. 정지 상태가 10 프레임 넘게 이어진 뒤에만 갱신한다. 회전은 Euler angle로 다룬다.
- 속도: MediaPipe 10~19 ms, 전체 루프 17~31 ms.
- FreiHAND에서 MediaPipe는 영상의 15.33 %만 검출했고, 손목 위치 오차는 4.3~11.4 cm다.
- 실물은 UR5 한 팔, 평가는 작업 완료 시간뿐이다(정밀도 수치 없음).

### Tan 외, arXiv 2026 (양팔 7-DoF, XR 입력)

- 입력은 카메라가 아니라 XR 장치(PICO 4 Ultra, Vive Tracker)다. 로봇은 JAKA K1(팔당 7-DoF).
- AEAC: 팔꿈치가 어깨-손목 축에서 벗어난 거리 h를 "팔꿈치 방향 관측의 신뢰도"로 쓴다. 가중치는 `ω = w_max · clip((h − δ)/(l_h − δ), 0, 1)`이고 팔이 펴지면 0이 된다. 이 항은 손목 추종의 null space에만 투영한다.
- 손목 추종은 J-PARSE(특이값이 문턱보다 작은 방향의 역이득을 줄임)를 쓴다.
- 구현: solver 90 Hz, 관절 속도 한계 3.14 rad/s, 위치는 One Euro(min cutoff 5.0, β 10.0), 회전은 slerp(α 0.9). **적분한 관절 목표를 200 Hz 출력 단에서 선형 보간하고, 보간값은 solver 상태로 되먹이지 않는다.**
- 수치: 정지 자세 15개에서 손목 오차 2.87 ± 1.52 mm / 0.53 ± 0.33 deg. 빠른 원 궤적에서는 113.4 mm로 XR-Teleop(48.5 mm)보다 나쁘다고 저자가 적었다.
- 한계(저자): 두 팔을 따로 풀어서 양팔 협응 정확도가 제한될 수 있다.
- 해석: 6-DoF에는 null space가 없어 AEAC를 그대로 쓸 수 없다. 가져올 것은 "관측 신뢰도로 보조 항의 가중치를 정한다"는 원리와 출력 단 보간 구조다.

### AgileX PiPER Product User Manual (EN)

- 출처: AgileX 공식 제품 페이지(global.agilex.ai/products/piper)가 연결하는 PDF, 66쪽. 판 번호와 날짜 표기는 찾지 못했다.
- 관절 범위: J1 ±154, J2 0~195, J3 −175~0, **J4 ±102, J5 ±75, J6 ±120** deg. 최대 속도: 180 / 195 / 180 / 225 / 225 / 225 deg/s.
- Modified DH 표가 [04 노트](research_notes/04_piper_official_facts.md)의 신형 값, 그리고 코드의 `piper_kin.py`와 일치한다.
- 치수도: flange 면에서 follower Gripper 손가락 끝까지 140 mm, leader(teaching) Gripper는 77 mm. Gripper 개폐 0~100 mm, 정확도 ±0.5 mm. 팔 반복 정밀도 ±0.1 mm, 작업 반경 626.75 mm.
- 영점 자세의 TCP 표시값: X 56.128, Y 0, Z 213.266 mm, RY 85.0 deg.
- 특이 자세 정의: J4와 J6 동축(손목), J1과 J4 동축(팔꿈치), J5·J6 축 교점이 J1 축 위(어깨), 작업 범위 경계.
- 안전: teaching(MIT) 모드에서 상위 제어 모드로 바꿀 때는 영점에서만 전환하라고 적혀 있다(다른 자세에서 전환하면 disable로 팔이 떨어질 수 있음). 전원을 끊으면 팔이 떨어진다. 전원 차단은 부상 방지용 안전 장치가 아니라고 명시한다.
