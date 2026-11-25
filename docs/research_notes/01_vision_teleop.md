# 01. Vision 기반 Teleoperation 시스템 문헌 조사

- 작성일: 2026-11-25
- 대상 프로젝트: RGB-D 카메라 1대로 AgileX PiPER 6-DoF 팔 2대(+평행 그리퍼)를 구동하는 markerless bimanual teleoperation, 목표 작업은 정밀 조립(IKEA 가구)
- 독자: 제어공학 전공 대학원생(컴퓨터 비전 비전공)
- BibTeX: 같은 디렉터리의 `01_vision_teleop.bib`

## 0. 읽기 전에

### 0.1 조사 방법과 신뢰도

- 모든 항목은 이번 조사에서 실제로 연 페이지(arXiv abs/HTML, PMLR, RSS proceedings, 프로젝트 페이지, GitHub README, 기관 저장소 PDF)에 근거한다. 기억에 의존한 내용은 넣지 않았다.
- **원문을 직접 읽은 것**: AnyTeleop(로컬 PDF `/home/user/woo/teleop/Anyteleop.pdf`, arXiv v3), OAT(White Rose 저장소의 ICRA 2026 accepted version PDF). 이 둘의 수식/수치는 PDF 텍스트에서 직접 옮겼다.
- **웹 페이지 요약 도구를 거쳐 읽은 것**: 그 외 전부. 수치는 페이지에서 추출된 값을 그대로 적었지만, 수식 표기(첨자, 노름 지수 등)는 구현 전에 원문과 대조할 것.
- 논문이 보고하지 않은 값은 "N/A"로 적었고 추정하지 않았다.
- 필드 14(단일 RGB-D 적용성)와 15(PiPER 적용 시 변경점)는 **논문의 주장이 아니라 본 조사자의 분석**이다. 각 항목에 "(분석)"으로 표시했다.
- 검증하지 못한 사항은 맨 끝 "8. 검증하지 못한 사항"에 모았다.

### 0.2 비전 비전공자를 위한 용어

| 용어 | 뜻 |
|---|---|
| Hand keypoint / landmark | 손 관절 위치. MediaPipe Hands는 손 하나당 21개 점을 낸다(이미지 좌표 2D + 손목 기준 상대 3D). |
| Wrist pose | 카메라 좌표계에서 손목의 6-DoF 자세(위치 3 + 방향 3). 팔 end-effector 목표의 원천. |
| Deprojection (back-projection) | 픽셀 (u, v)와 depth Z, 카메라 intrinsic(fx, fy, cx, cy)로 3D 점을 복원: X=(u−cx)Z/fx, Y=(v−cy)Z/fy. |
| PnP (Perspective-n-Point) | 3D 점 집합과 그 대응점으로부터 강체 자세(R, t)를 푸는 문제. |
| Weak perspective | 물체가 카메라에서 충분히 멀다고 가정해 원근 투영을 "스케일 + 평행 이동"으로 근사하는 모델. RGB만으로 depth를 추정할 때 쓴다. |
| Retargeting | 사람 손/팔 자세를 로봇 관절 명령으로 바꾸는 과정. 보통 최적화 문제로 푼다. |
| Clutch | 사람 동작과 로봇 동작의 연결을 일시적으로 끊는 기능. 끊은 동안 손을 편한 위치로 옮기고 다시 연결한다(마우스를 들어 옮기는 것과 같다). |
| Motion scaling | 사람 손 변위에 배율 α를 곱해 로봇에 전달. α<1이면 정밀도가 올라간다. |
| MANO / SMPL-X | 사람 손/전신의 파라메트릭 3D 모델. FrankMocap, WiLoR 같은 신경망이 이 모델의 파라미터를 회귀한다. |

### 0.3 한눈에 보는 비교표

| # | 시스템 | 출판 상태 | 사람 측 센서 | 손목 위치를 얻는 방법 | 로봇 | 공개 코드 |
|---|---|---|---|---|---|---|
| 1 | AnyTeleop | RSS 2023 (peer-reviewed) | RGB 또는 RGB-D, 1대 이상 | RGB-D: depth deprojection + PnP / RGB: weak perspective 신경망 | XArm6+Allegro 외 다수 | 일부(dex-retargeting, MIT) |
| 2 | Vuong et al. | arXiv only (2021) | RGB-D 1대 | 손목 픽셀의 depth deprojection | 팔 + 평행 그리퍼(모델명, DoF N/A) | 없음 |
| 3 | Bunny-VisionPro | arXiv only (IROS 2025 게재 미확인) | Apple Vision Pro | 헤드셋 내장 추적 | xArm-7 ×2 + Ability hand ×2 | 일부(MIT) |
| 4 | Open-TeleVision | CoRL 2024 (PMLR 270) | Apple Vision Pro | 헤드셋 내장 추적 | Unitree H1, Fourier GR-1 | 있음(Apache-2.0) |
| 5 | OAT | ICRA 2026 accepted (In Press) | RGB 1대 | 2D/3D joint matching 최적화 | UR5 | 논문은 open-source라 주장, 저장소 미발견 |
| 6 | DexPilot | ICRA 2020 | RealSense D415 ×4 | 다시점 point cloud + DART | KUKA iiwa7 + Allegro | 없음 |
| 7 | Robotic Telekinesis | RSS 2022 | RGB 1대 | 전신 자세 추정(FrankMocap) 기반 휴리스틱 | xArm6 + Allegro | 없음 |
| 8 | ACE | CoRL 2024 (PMLR 270) | 외골격 + 손 향한 webcam | 외골격 FK | xArm7, Franka, H1, GR-1 등 | 있음(Apache-2.0) |
| 9 | OPEN TEACH | CoRL 2024 (PMLR 270) | Meta Quest 3 | 헤드셋 내장 추적 | Franka, Kinova, xArm7 ×2, Stretch | 있음(MIT) |
| 10 | HATO | arXiv only | Quest 2 컨트롤러 | 컨트롤러 추적 | UR5e ×2 + Ability hand ×2 | 프로젝트 페이지에 공개 예고 |
| 11 | XRoboToolkit | arXiv only (2025) | PICO 4 Ultra / Quest 3 | 컨트롤러/손 추적 | UR5 ×2, ARX R5 ×2 등 | 프로젝트 페이지 존재, 저장소/라이선스 미확인 |
| 12 | Open TeleDex | arXiv technical report (2025) | VR, glove, master arm | VR 손목 keypoint | **AgileX Piper**, Linker A7 | 저장소 미기재 |
| 13 | da Silva et al. | LARS 2025 (peer-reviewed) | RealSense D435i 1대 | depth deprojection (5×5 median) | Spot의 6-DoF 팔 + jaw gripper | 있음 |

부록 성격의 오픈소스 저장소(논문 아님)는 5절에 따로 정리했다.

---

## 1. 필수 조사 논문

### 1.1 AnyTeleop

**1) 서지** — "AnyTeleop: A General Vision-Based Dexterous Robot Arm-Hand Teleoperation System". Yuzhe Qin, Wei Yang, Binghao Huang, Karl Van Wyk, Hao Su, Xiaolong Wang, Yu-Wei Chao, Dieter Fox (UC San Diego, NVIDIA). Robotics: Science and Systems (RSS) 2023, DOI 10.15607/RSS.2023.XIX.015. **분류: peer-reviewed conference.** (RSS proceedings 페이지와 arXiv comments "Robotics: Science and Systems 2023"으로 확인)

**2) 링크**
- 논문: https://arxiv.org/abs/2307.04577 , https://www.roboticsproceedings.org/rss19/p015.html
- 프로젝트 페이지: 논문 표지에는 https://yzqin.github.io/anyteleop/ , 부록에는 http://anyteleop.com 이 적혀 있다. 2026-11-25 현재 전자는 HTTP 404, 후자는 무관한 사이트로 바뀌어 있었다.
- GitHub: 전체 시스템 저장소는 확인하지 못했다. Retargeting 라이브러리만 https://github.com/dexsuite/dex-retargeting 에 공개되어 있다(README에 "This repo originates from AnyTeleop Project").

**3) 문제** — 여러 로봇 팔/손, 여러 시뮬레이터와 실제 환경, 여러 카메라 구성, 여러 조작자를 하나의 vision 기반 teleoperation 시스템으로 지원하는 것.

**4) 겨냥한 기존 방법의 한계**
- 특정 로봇/환경에 맞춰 학습된 hand tracking, retargeting, collision avoidance 모델에 의존해 새 로봇으로 옮기기 어렵다(DexPilot, Telekinesis를 예로 든다).
- 하나의 "reality"(실제 또는 특정 시뮬레이터)에 묶여 있다.
- 단일 조작자, 단일 로봇만 가정한다.

**5) 핵심 아이디어** — 학습 없는(learning-free) retargeting과 motion generation을 URDF만으로 새 로봇에 적용하고, 모듈 간 인터페이스를 표준화해 카메라/로봇/시뮬레이터를 교체 가능하게 한다. Extrinsic calibration이 필요 없다.

**6) 전체 구조** — Camera driver → Teleoperation server(Hand pose detection → Detection fusion → Hand pose retargeting → Motion generation) → Teleoperation client(시뮬레이터 또는 실제 로봇). 별도로 web visualizer. 서버와 클라이언트는 네트워크로 통신하고 Docker 이미지로 패키징한다.

**7) 모듈별 입출력**

| 모듈 | 입력 | 출력 |
|---|---|---|
| Hand pose detection | RGB 또는 RGB-D 프레임 | 손목 좌표계 기준 손가락 keypoint 위치 + 카메라 좌표계 기준 6D wrist pose |
| Detection fusion | 카메라별 검출 결과 | 신뢰도가 가장 높은 카메라의 상대 운동 |
| Hand pose retargeting | 손가락 keypoint | 로봇 손 관절 위치 q_t |
| Motion generation | end-effector Cartesian pose (25 Hz) | collision-free joint-space trajectory (120 Hz) |

- 손가락 keypoint: MediaPipe(RGB만 사용, CPU 실시간, 21개 3D keypoint + 2D keypoint).
- Wrist pose (RGB-D): 검출된 keypoint의 픽셀 위치에서 depth 값을 읽고 intrinsic으로 카메라 좌표계 3D 점을 계산한다. 손목 좌표계의 3D keypoint와 카메라 좌표계의 3D keypoint 대응으로 PnP를 풀어 wrist pose를 얻는다. RGB와 depth의 정렬은 카메라 드라이버가 처리한다.
- Wrist pose (RGB only): 방향은 keypoint로부터 해석적으로 계산한다. 위치는 FrankMocap 방식으로 weak perspective scale을 예측하는 신경망을 추가해 근사한다. 논문은 이 방식이 depth 카메라보다 오차가 크다고 명시한다.
- Fusion: 처음 N=50 프레임에서 사람 손을 "자연 마커"로 써서 카메라 간 상대 회전(SO(3))을 자동 보정한다. RGB-only에서는 절대 위치는 부정확하지만 프레임 간 상대 운동은 더 견고하다고 관찰했다. 신뢰도는 SMPL-X hand shape 파라미터가 초기 평균에서 벗어난 정도로 근사한다.

**8) 핵심 수식** — Hand retargeting (논문 Eq. 1)

```
min_{q_t}  Σ_{i=0}^{N} || α v_t^i − f_i(q_t) ||²  +  β || q_t − q_{t−1} ||²
s.t.  q_l ≤ q_t ≤ q_u
```

- q_t: 시각 t의 로봇 손 관절 위치
- v_t^i: 검출된 손가락 keypoint로 만든 사람 손의 i번째 keypoint vector
- f_i(q_t): forward kinematics로 계산한 로봇 손의 i번째 keypoint vector
- α: 손 크기 차이를 보정하는 scaling factor
- β: 시간적 smoothness 가중치
- q_l, q_u: 관절 하한/상한

이 모듈은 로봇 손만 다룬다(팔은 다루지 않는다). 팔 쪽은 수식 없이 CuRobo(GPU 병렬 collision-free motion generation)에 end-effector 목표를 넘긴다.

**9) 학습 모델과 데이터** — MediaPipe(사전학습 모델 사용). RGB-only용 weak perspective scale 예측 신경망(FrankMocap 방식, 학습 데이터 N/A). Retargeting과 collision avoidance는 학습 없음.

**10) 하드웨어** — 실험 카메라: Intel RealSense 1대(모델명 N/A). 로봇: XArm6 + Allegro hand(실제). Fig. 1에 다른 팔/손 조합과 IsaacGym, SAPIEN이 나온다. 프로파일링 PC: 데스크톱 RTX 3090 + i9-10980XE, 노트북 RTX 2070 + i7-8750.

**11) 실시간 성능** (논문 Table II, 모든 모듈을 한 컴퓨터에서 동시에 돌릴 때)

| 모듈 | 데스크톱 (ms) | 노트북 (ms) |
|---|---|---|
| Hand pose (RGB) | 26 ± 5 | 34 ± 5 |
| Hand pose (RGB-D) | 27 ± 5 | 35 ± 5 |
| Fusion | 1 ± 0 | 1 ± 0 |
| Retargeting | 9 ± 7 | 10 ± 9 |
| Motion | 8 ± 3 | 11 ± 5 |

- Hand pose detection 설계 최대 주파수 25 Hz, motion generation 목표 120 Hz.
- 저자들은 모든 모듈을 한 컴퓨터에서 돌리면 120 Hz 달성이 어려웠고, 제어 모듈을 다른 머신에서 돌려 해결했다고 적었다.
- End-to-end latency: N/A.

**12) 위치/방향 정확도** — N/A(손목 추정 오차의 수치 보고 없음). 간접 지표로 IsaacGym Play Piano 작업에서 카메라 구성별 결과를 보고한다: Single RGB 109 s / 오타율 28.1%, Single RGB-D 87 s / 21.8%, Two RGB-D 74 s / 12.5%.

**13) 실제 로봇 실험** — Telekinesis의 10개 작업을 XArm6 + Allegro로 재현, 작업당 10회, 숙련 조작자 1명, RealSense 1대. 성공률(AnyTeleop / Telekinesis 논문 보고값): Pickup Box 1.0/0.9, Pickup Fabric Toy 1.0/0.9, Box Rotation 0.6/0.6, Scissor Pickup 0.8/0.7, Cup Stack 0.9/0.6, Two Cup Stacking 0.7/0.3, Pouring Cubes onto Plate 0.7/0.7, Cup Into Plate 1.0/0.8, Open Drawer 1.0/0.9, Open Drawer and Pickup Object 0.9/0.6. 8개에서 높고 2개에서 같다. 저자들은 최적화 기반 retargeting이 손끝 사이 거리를 좁힐 수 있어 얇은 벽 물체(컵) 파지가 안정적이라고 해석한다.

**14) 단일 RGB-D 적용성 (분석)** — 매우 높다. RGB-D 경로(픽셀 → depth → 3D keypoint → PnP)는 우리 구성에 그대로 대응한다. Extrinsic calibration이 필요 없다는 점도 맞는다. 다만 논문은 양손을 한 카메라로 동시에 추적해 두 팔을 구동하는 실험을 보고하지 않는다(협업 실험은 조작자 2명이 각자 카메라를 쓴다).

**15) PiPER 6-DoF + 평행 그리퍼로 옮길 때 변경점 (분석)**
- Hand retargeting은 평행 그리퍼에서는 엄지-검지 끝 사이 벡터 하나로 줄어든다(Open-TeleVision이 그리퍼에 이 방식을 쓴다, 1.4절). 최적화 없이 거리 → 개폐 폭 사상으로 충분하다.
- Motion generation은 CuRobo에 PiPER URDF와 collision sphere 설정을 넣어야 한다. 논문이 스스로 밝힌 대로 perception과 같은 PC에서 돌리면 처리량이 부족할 수 있으므로, 팔 2대 기준으로는 더 가벼운 CPU 기반 IK(1.3, 1.4, 3.4절)가 대안이다.
- 논문은 impedance controller로 trajectory를 실행한다고 적었다. PiPER 쪽 제어 인터페이스는 이 조사 범위에서 확인한 것이 SDK(CAN) 기반 위치 명령뿐이므로(5절), 실행 계층은 새로 구성해야 한다.

**16) 코드/가중치 공개와 라이선스** — 논문은 Docker 이미지 배포와 open-source를 약속한다. 확인된 공개물은 dex-retargeting(MIT)뿐이며, teleoperation server/motion generation 전체가 공개되었는지는 README에서 확인되지 않았다. OAT 논문(2026)은 AnyTeleop을 포함한 비교 대상을 "closed-source or compilation error" 때문에 같은 컴퓨터에서 돌리지 못했다고 적었다. 논문 자체는 CC BY 4.0.

**17) 한계와 실패 사례** — (i) 빠른 손 동작에서 추적을 잃으면 일시 정지 후 재검출한다(대응: 천천히 움직이도록 안내). (ii) self-occlusion, 특히 손이 카메라 평면에 수직일 때 hand pose가 불안정하다(대응: 카메라 추가). 초기화 때 손가락을 펴야 한다.

---

### 1.2 Single RGB-D Camera Teleoperation for General Robotic Manipulation

**1) 서지** — "Single RGB-D Camera Teleoperation for General Robotic Manipulation". Quan Vuong, Yuzhe Qin, Runlin Guo, Xiaolong Wang, Hao Su, Henrik Christensen (UC San Diego). arXiv:2106.14396, v1 2021-06-28, v3 2021-10-09. **분류: arXiv preprint only.** arXiv 페이지에 Comments와 Journal reference가 없고, 프로젝트 페이지에도 venue 표기가 없다.

**2) 링크**
- 논문: https://arxiv.org/abs/2106.14396
- 프로젝트(영상): https://sites.google.com/view/manipulation-teleop-with-rgbd
- GitHub: 없음(논문과 프로젝트 페이지 모두 코드 링크 없음)

**3) 문제** — RGB-D 카메라 1대만을 사람 motion capture 장치로 써서 평행 그리퍼 로봇으로 일반 조작 작업(천 접기, 망치질, 3 mm clearance peg-in-hole 등)을 수행하는 것.

**4) 겨냥한 기존 방법의 한계** — DexPilot처럼 여러 대의 보정된 depth 카메라가 필요한 구성. 기존 단일 카메라 방식은 단순 pick-and-place 수준에 머물렀다.

**5) 핵심 아이디어** — (a) extrinsic calibration 대신 조작자가 직접 정의하는 operator frame, (b) 왼손 자세로 바꾸는 dynamic motion scaling, (c) 반복성을 위한 oblique(비직교) operator frame.

**6) 전체 구조** — 조작자 공간: RGB-D 카메라 + edge computing device + 디스플레이(로봇 쪽 손목 카메라와 삼각대 카메라 영상 2개). 로봇 공간: PC → 제조사 내장 end-effector controller. 소프트웨어 모듈 3개: Hand pose estimator → Motion correspondence → Robot controller.

**7) 모듈별 입출력**

| 모듈 | 입력 | 출력 |
|---|---|---|
| Hand pose estimator | RGB-D 프레임 | 양손 2D keypoint(손당 21개), 오른손 wrist pose. ROS node, 10 Hz |
| Motion correspondence | hand pose | 원하는 end-effector pose |
| Robot controller | end-effector pose 명령 | 제조사 내장 controller가 실행(self-collision, 테이블 충돌 처리 포함) |

- 2D keypoint: MediaPipe. Wrist orientation: FrankMocap hand pose regressor. Wrist 3D 위치: depth map deprojection.
- 오른손: end-effector 위치/방향 구동, 엄지-검지 끝 거리로 그리퍼 닫힘 결정.
- 왼손: scaling과 일시 정지 제어(아래).

**8) 핵심 수식**

위치 사상:

```
p_cf^wr      = T_c^cf · p_c^wr           (카메라 좌표의 손목 위치를 operator frame으로)
p_e^wcf      = α · p_cf^wr               (배율 α 적용)
p_desired^w  = T_wcf^w · p_e^wcf         (world frame으로)
```

- {c}: 조작자 카메라 frame, {cf}: operator frame, {wcf}: 로봇 손목 카메라 frame(세션 동안 고정), {w}: world frame
- p^wr: 오른손 손목 위치, α: motion scaling factor
- Operator frame 정의: teleoperation 전에 조작자가 GUI 안내에 따라 손목을 각 축 방향으로 움직이고, 축마다 RANSAC으로 직선을 맞춘다. 세 직선에 가장 가까운 최소제곱 점이 원점 p, 정규화한 방향을 SO(3)로 사영해 R을 얻는다.
- Oblique frame: 맞춘 세 직선이 일반적으로 직교하지 않아 Cartesian 사영을 쓰면 동작이 반복되지 않았다. 그래서 각 축을 best-fit 직선 그대로 두고 초평면 법선과의 내적으로 손목 위치를 분해한다(논문 수식 1–6).
- 방향 사상의 전체 수식은 supplementary에 있다고 하며 이번에 연 페이지에는 없었다(N/A).

Dynamic scaling:

```
α = 0.02   왼손 손목의 y좌표(카메라 frame)가 임계값보다 낮을 때
α = 0.3    그 외
α = 0      왼손 엄지와 새끼손가락 끝의 이미지상 거리가 임계값보다 작을 때 (로봇 정지)
```

- 임계값 수치: N/A.
- α가 바뀔 때마다 operator frame 원점을 현재 오른손 손목 위치로 다시 잡는다(recenter, 즉 clutch).
- 예: α=0.02에서 손목 10 cm 이동 → end-effector 2 mm 이동.
- RGB-only 비교 실험의 depth 근사: Z ≈ C·f / s_h (s_h: weak perspective scale, f: 초점 거리, C: 상수, 값 N/A).

**9) 학습 모델과 데이터** — MediaPipe, FrankMocap(둘 다 사전학습 모델 사용). 자체 학습 없음.

**10) 하드웨어** — 조작자 카메라 모델명 N/A("single RGB-D device"). 로봇 팔/그리퍼 모델명 N/A(평행 그리퍼). 로봇 쪽 카메라 2대(손목, 삼각대). Dual-arm은 DRAKE 시뮬레이션에서만 수행(하드웨어가 없었다고 명시).

**11) 실시간 성능** — Hand pose 10 Hz. 제어 루프 주파수 N/A. 제조사 controller가 목표 자세에 도달하는 데 약 2–3 s가 걸려 작업 시간이 길어졌다고 적었다.

**12) 위치/방향 정확도** — N/A(자세 추정 오차 수치 없음). "mm 수준 작업에 충분하다"는 주장은 peg-in-hole 완수로만 뒷받침된다.

**13) 실제 로봇 실험** (평균 완료 시간)
- Pick and place(YCB 물체 3개, 0.6 m 이상 이동): 5회, 8.9 ± 1.3 min
- Peg in hole(원기둥/오각/육각 peg, clearance 3 mm 이하): 3회, 9.7 ± 0.8 min
- Hammering: 3회, 3.8 ± 0.8 min
- Cutting fruit: 3회, 3.9 ± 0.1 min
- Folding cloth: 3회, 5.7 ± 0.7 min
- Object storage in drawer: 3회, 7.0 ± 1.2 min
- Cord untangling: 3회, 4.4 ± 1.1 min
- 성공률 수치는 따로 없고 "평가 시도를 모두 완료"했다고 서술한다.
- Ablation: peg-in-hole에서 상수 α ∈ {0.03, 0.3, 0.5, 1.0}로는 15분 안에 완료하지 못했다.
- RGB-only: pick and place 3회 중 1회만 완료.
- Dual-arm(시뮬레이션): Moving large container 1회 성공.

**14) 단일 RGB-D 적용성 (분석)** — 우리 문제 설정과 가장 가깝다(RGB-D 1대, 평행 그리퍼, mm급 삽입). 다만 결정적 차이가 있다. 이 시스템은 **왼손을 scaling/정지 제어에 쓰므로 한 팔을 구동하는 데 양손을 다 쓴다.** 두 손이 각각 팔을 구동해야 하는 우리 구성에서는 왼손 제스처 방식의 scaling/clutch를 그대로 쓸 수 없다.

**15) PiPER 적용 시 변경점 (분석)**
- 구조(end-effector pose 명령 → 팔 controller)는 그대로 대응한다.
- Scaling/clutch 입력을 손이 아닌 다른 채널(발 페달, 음성, 구동 중인 손 자체의 제스처 등)로 옮겨야 한다.
- 2–3 s controller latency는 이 논문의 최대 병목이므로, PiPER에서는 point-to-point 명령이 아니라 고주기 스트리밍 명령으로 구성해야 한다.
- Operator frame 정의 절차(축 방향으로 손 움직이기)는 손마다 또는 공통으로 한 번 수행하면 된다.

**16) 코드/가중치** — 공개 없음. 라이선스 N/A.

**17) 한계와 실패 사례** — 작은 물체에서 파지 없이 그리퍼를 닫는 실수(두 카메라 영상 모두 단서 부족). controller latency로 긴 작업 시간. cord untangling 중 end-effector가 테이블 아래에 걸림. 상수 α로는 삽입 실패. RGB-only는 엄지와 검지가 붙을 때 depth 추정 실패. 촉각 피드백 없음. Dual-arm은 시뮬레이션만. 조작자 수, 훈련 시간, 피로도 보고 없음.

---

### 1.3 Bunny-VisionPro

**1) 서지** — "Bunny-VisionPro: Real-Time Bimanual Dexterous Teleoperation for Imitation Learning". Runyu Ding, Yuzhe Qin, Jiyue Zhu, Chengzhe Jia, Shiqi Yang, Ruihan Yang, Xiaojuan Qi, Xiaolong Wang (HKU, UC San Diego). arXiv:2407.03162 (v1, 2024-07-03, 버전은 v1 하나뿐). **분류: arXiv preprint only로 기록한다. "IROS 2025" 게재는 확인하지 못했다.**

- 확인 근거: arXiv 페이지에 Journal reference 없음, Comments는 프로젝트 페이지 링크뿐. 프로젝트 페이지와 GitHub README의 BibTeX는 `@article{...year={2024}}`로 venue 없음. 제1저자 홈페이지의 해당 항목은 "arxiv, 2024". 검색 결과 스니펫 중 공저자 페이지(jiyuezh.github.io)가 "In submission to IROS 2025"라고 표기한 것으로 나왔으나 해당 페이지는 열리지 않았다(404). IEEE Xplore/DBLP 기록은 찾지 못했다(DBLP는 봇 차단으로 조회 실패).

**2) 링크**
- 논문: https://arxiv.org/abs/2407.03162
- 프로젝트: https://dingry.github.io/projects/bunny_visionpro.html , 문서 https://dingry.github.io/BunnyVisionPro/
- GitHub: https://github.com/Dingry/BunnyVisionPro

**3) 문제** — 고자유도 bimanual 손-팔 시스템을 실시간으로 teleoperation하면서 양손 협응과 안전(collision, singularity 회피)을 확보하는 것.

**4) 겨냥한 기존 방법의 한계** — Joint-space leader-follower(ALOHA 등)는 로봇 전용이고 collision/singularity 관리를 조작자에게 맡긴다. AnyTeleop은 팔 motion에 GPU 처리가 필요하고 주로 단일 팔용이다. 많은 vision 기반 시스템이 haptic feedback을 무시한다.

**5) 핵심 아이디어** — Apple Vision Pro의 손/손목 추적으로 24-DoF bimanual 로봇을 제어한다. Hand retargeting, arm motion control, haptic feedback 세 모듈을 별도 프로세스로 돌린다. Loop joint(4절 링크) 손을 위한 빠른 retargeting과, collision/singularity 항을 넣은 CPU 기반 IK가 기술적 핵심이다.

**6) 전체 구조** — Vision Pro(손가락 자세, wrist pose) → [Hand motion retargeting] + [Arm motion control] → 로봇. 로봇 손끝 FSR → [Human haptic feedback] → 조작자 손가락의 ERM 진동 모터.

**7) 모듈별 입출력**

| 모듈 | 입력 | 출력 |
|---|---|---|
| Hand motion retargeting | 조작자 손가락 자세 | 로봇 손 관절 위치 q |
| Arm motion control | wrist pose | 팔 관절 trajectory |
| Human haptic feedback | 로봇 손끝 FSR 값 | ERM 모터 PWM |

- 초기화 모드 4종(ALIGN_SEPARATELY, ALIGN_CENTER, ALIGN_LEFT, ALIGN_RIGHT): 사람 양손 간격과 로봇 양팔 간격의 불일치를 처리한다.

**8) 핵심 수식**

Hand retargeting (Eq. 1): `L_hand = Σ_i || α v_i − FK_i(q) ||² + β || Δq ||²`, s.t. `q_l ≤ q ≤ q_u`
- v_i: 손끝 keypoint vector, α: 사람-로봇 scale, FK_i: forward kinematics, Δq: 프레임 간 관절 변화, β: smoothness 가중치. SQP로 푼다.
- Loop joint 처리(Eq. 2, 3): k개의 능동 관절만 최적화하고 수동 관절은 구속 함수 c_j로 계산해 gradient를 역전파한다.

Arm control (Eq. 4): `L_arm = L_ik + L_sin + L_col`
- L_ik (Eq. 5): 위치 오차(가중치 β_pos) + quaternion 기반 회전 오차(가중치 β_rot)
- L_sin (Eq. 6): 최소 특이값 s_0가 s_low 아래로 내려갈 때만 활성. manipulability index √det(J Jᵀ)에 온도 λ를 곱해 penalize한다.
- L_col: 각 link를 m개의 sphere로 모델링. cost = 1 / (Σ dist(e_i, e_j)·𝟙(e_i, e_j) + ε). 같은 link 안, 부모-자식 link 쌍은 제외한다.

**9) 학습 모델과 데이터** — Teleoperation pipeline에는 학습 모델 없음. 하류 imitation learning에 ACT, Diffusion Policy, DP3 사용(단기 작업 50 demos, 장기 작업 30 demos).

**10) 하드웨어** — Apple Vision Pro, UFactory xArm-7 ×2, Ability hand ×2(손당 6-DoF, 손끝 tactile sensor 30개), RealSense L515 ×2(front, top), ELEGOO UNO(haptics), 프로파일링 CPU i7-12700KF.

**11) 실시간 성능**
- Hand retargeting: loop joint 포함 3.43 ms(loop joint를 구속으로 넣는 방식 34.98 ms 대비 약 10.2배), loop joint 없으면 2.54 ms.
- Arm control: IK만 0.74 ms, +collision 7.85 ms, +singularity 10.42 ms, 둘 다 15.93 ms. ">60 Hz"로 동작한다고 기술.
- End-to-end latency: N/A.

**12) 위치/방향 정확도** — N/A.

**13) 실제 로봇 실험**
- Telekinesis 10개 작업(단일 팔): 6개에서 10/10, Box Rotation과 Two Cup Stacking 9/10, Scissor Pickup 7/10(Ability hand의 낮은 DoF 탓으로 설명).
- 자체 작업(성공/시도, 소요 시간; 본 시스템 vs AnyTeleop+): Grasp Toy 50/55, 24.3 min vs 50/54, 28.9 min. Clean Pan 50/58, 30.4 vs 50/78, 74.6. Uncover & Pour 50/63, 41.5 vs 50/77, 63.2. Wipe Glass 30/41, 32.2 vs 30/53, 69.0. Sweep Floor 30/40, 45.4 vs 30/61, 129.4. Prepare Coffee 30/44, 55.2 vs 30/52, 95.3.
- 요약 주장: AnyTeleop+ 대비 성공률 11% 높고 완료 시간 45% 짧다.
- Haptic user study: 비숙련 5명, 2개 작업, 각 5회.

**14) 단일 RGB-D 적용성 (분석)** — 입력 장치(Vision Pro)는 우리 구성과 다르므로 perception 부분은 가져올 수 없다. 가져올 수 있는 것은 wrist pose 이후의 부분, 즉 CPU에서 1 ms 미만~16 ms로 도는 IK + singularity + collision 정식화와, 양손-양팔 간격 불일치를 다루는 초기화 모드 개념이다.

**15) PiPER 적용 시 변경점 (분석)**
- Hand retargeting은 불필요(평행 그리퍼).
- L_arm은 PiPER URDF와 link별 collision sphere를 만들어 적용할 수 있다. 6-DoF 팔은 6-DoF 자세 목표에 대해 여유 자유도가 없으므로, 7-DoF xArm에서보다 L_ik와 L_sin의 충돌(자세 추종 vs singularity 회피)이 직접 추종 오차로 나타난다. 가중치를 다시 조정해야 한다.
- 팔 사이 충돌 sphere 쌍을 추가해야 한다(양팔이 같은 조립물 주변에서 작업하므로).

**16) 코드/가중치** — GitHub, MIT license. 공개된 것: Vision Pro 기반 bimanual teleoperation 기본 사용(2024-05-06), XArm7 + Ability Hand 실제 로봇 제어 코드(2024-07-16). README의 TODO에 남아 있는 것: robot collision avoidance, arm singularity avoidance, collision-free retargeting, haptic 장치 설계, 튜토리얼. **즉 논문의 핵심인 L_sin, L_col 구현은 공개 여부가 README상 미완으로 표시되어 있다.**

**17) 한계와 실패 사례** — 손가락 self-occlusion에서 Vision Pro 추적이 부정확해 명령이 튄다. 가벼운 접촉은 haptic 변화가 작아 느끼기 어렵다. Ability hand의 DoF 한계(가위 삽입 7/10).

---

### 1.4 Open-TeleVision

**1) 서지** — "Open-TeleVision: Teleoperation with Immersive Active Visual Feedback". Xuxin Cheng, Jialong Li, Shiqi Yang, Ge Yang, Xiaolong Wang (UC San Diego, MIT). Proceedings of The 8th Conference on Robot Learning (CoRL 2024), PMLR vol. 270, pp. 2729–2749. **분류: peer-reviewed conference.** PMLR의 BibTeX는 year=2025(논문집 발행 연도), 학회는 2024년 11월 6–9일이다. GitHub README도 "[CoRL 2024]"로 표기한다.

**2) 링크**
- 논문: https://arxiv.org/abs/2407.01512 , https://proceedings.mlr.press/v270/cheng25b.html
- 프로젝트: https://robot-tv.github.io
- GitHub: https://github.com/OpenTeleVision/TeleVision

**3) 문제** — 원격지에서 깊이감을 유지하면서 직관적으로 조작할 수 있는 teleoperation과, 그 데이터로 imitation learning을 하는 것.

**4) 겨냥한 기존 방법의 한계** — Joint-copy(ALOHA)는 조작자와 로봇이 같은 장소에 있어야 하고 특정 하드웨어에 묶인다. 직접 보는 방식은 로봇 팔/몸통에 가려진다. RGB 스트리밍은 원격은 되지만 깊이감을 잃는다.

**5) 핵심 아이디어** — 조작자 머리 움직임을 따라가는 능동 목(2 또는 3-DoF) 위의 stereo 카메라 영상을 VR 헤드셋에 스트리밍하고, 손목/손 자세를 로봇에 사상한다.

**6) 전체 구조** — Vision Pro(Vuer 기반 web server)로 손, 머리, 손목의 SE(3) 자세 스트리밍 → retargeting/IK 서버 → 관절 위치 목표. 로봇 머리의 ZED Mini stereo 영상(눈당 480×640) → 헤드셋.

**7) 모듈별 입출력**

| 모듈 | 입력 | 출력 |
|---|---|---|
| VR tracking | 조작자 손, 머리, 손목 | SE(3) 자세 스트림 |
| Arm IK | wrist pose | 팔 관절 목표 |
| Hand retargeting | hand keypoint | 손 관절 또는 그리퍼 목표 |
| Stereo streaming | ZED Mini 영상 | 헤드셋 좌/우 영상 |
| Policy (ACT + DINOv2) | stereo 이미지 token, proprioception | action chunk(절대 관절 위치) |

- 손목 위치는 "end-effector와 로봇 머리의 관계가 사람 손목과 머리의 관계와 같도록" 사상한다. 손목 방향은 초기화 때 추정한 조작자의 절대 손목 방향을 따른다. 머리가 움직여도 end-effector가 흔들리지 않도록 위치와 방향을 다르게 처리한다.
- Arm IK: Pinocchio 기반 closed-loop IK(CLIK). 입력 자세는 Pinocchio의 SE(3) 보간을 쓰는 SE(3) group filter로 smoothing한다. Manipulability가 한계에 가까워지면 관절 각 offset을 Jacobian nullspace로 사영한다.

**8) 핵심 수식** — Hand retargeting (dex-retargeting):

```
min_{q_t}  Σ_{i=0}^{N} || α v_t^i − f_i(q_t) ||²  +  β || q_t − q_{t−1} ||²
```

- 변수 의미는 1.1과 동일. α=1.1(Inspire hand). SLSQP(NLopt)로 풀고 FK와 미분은 Pinocchio.
- Dexterous hand: 벡터 7개(손목→손끝 5개, 엄지 끝→검지/중지 끝 2개).
- **Gripper: 사람 엄지 끝과 검지 끝 사이 벡터 1개로 개폐를 제어한다.**

**9) 학습 모델과 데이터** — ACT(backbone을 DINOv2 ViT로 교체, stereo 2장 입력). AdamW, lr 5e-5, batch 45, 25k iteration, RTX 4090 1대. Demo 수: Can Sorting 10, Can Insertion/Folding/Unloading 20.

**10) 하드웨어** — Apple Vision Pro(Meta Quest도 가능하다고 기술), Unitree H1 + Inspire hand(손당 6 actuated DoF), Fourier GR-1 + 1-DoF jaw gripper, ZED Mini, DYNAMIXEL XL330-M288-T 기반 2-DoF 목(H1).

**11) 실시간 성능** — 전체 루프 60 Hz. End-to-end latency: 본 논문에는 N/A. 참고로 XRoboToolkit 논문(3.4절)이 Open-TeleVision의 영상 latency를 ZED Mini → Quest 3 구성에서 121.50 ± 6.01 ms로 측정해 보고한다(제3자 측정).

**12) 위치/방향 정확도** — N/A.

**13) 실제 로봇 실험** — 학습된 policy 성공률: H1 Can Sorting pick 92% / place 88%, GR-1 Can Sorting pick 87% / place 60%, Can Insertion pick 90% / insert 87%, Folding 100%, Unloading 100%. User study(대학원생 4명): stereo vs mono 평균 완료 시간 Can Sorting 66 s vs 91 s, Can Insertion 58 vs 85, Folding 34 vs 50, Unloading 67 vs 97. Boston–San Diego 원격 조작 시연.

**14) 단일 RGB-D 적용성 (분석)** — 입력 장치가 달라 perception은 해당 없음. 가져올 것은 (a) 그리퍼용 1-벡터 retargeting, (b) SE(3) filter + CLIK 조합, (c) 위치와 방향을 분리해 사상하는 설계다.

**15) PiPER 적용 시 변경점 (분석)** — Pinocchio CLIK에 PiPER URDF를 넣는 것은 직접적이다(AgileX 공식 데모도 Pinocchio 기반 IK를 쓴다, 5절). Nullspace 사영은 여유 자유도가 있어야 의미가 있으므로 6-DoF PiPER에서 6-DoF 자세를 추종할 때는 쓸 수 없다. 능동 목/stereo 스트리밍은 우리 범위 밖.

**16) 코드/가중치** — GitHub 공개(teleop, ACT 학습 코드, Isaac Gym 예제). LICENSE 파일은 Apache-2.0. README에 실제 로봇용 IK 코드 포함 여부는 명시되지 않았다. 학습된 weight 공개 여부 N/A.

**17) 한계와 실패 사례** — Haptic feedback 없음. GR-1 Can Sorting에서 그리퍼가 캔 색을 가리고 ACT의 chunk 길이(약 1초 기억) 때문에 색을 잊는다. User study가 4명으로 작다.

---

### 1.5 OAT (Pose Retargeting from a Single RGB Camera)

**1) 서지** — "Pose Retargeting from a Single RGB Camera: Optimization-Based Hand Pose Retargeting and Wrist Pose Estimation". Longrui Chen, Lipeng Chen, Kunpeng Yao, Mehmet Dogar (University of Leeds; Shanghai Jiao Tong University). 2026 IEEE International Conference on Robotics and Automation (ICRA), 2026-06-01–05, Vienna. **분류: peer-reviewed conference (accepted).** White Rose Research Online 기록상 2026-01-31 accepted, 상태 "In Press", DOI 미기재. IEEE Xplore 최종본의 페이지 번호/DOI는 확인하지 못했다. arXiv 판은 찾지 못했다.

**2) 링크**
- 논문(accepted version, CC BY): https://eprints.whiterose.ac.uk/id/eprint/238695/ , PDF https://eprints.whiterose.ac.uk/id/eprint/238695/1/ICRA26_0903_FI.pdf
- 프로젝트 페이지: 발견 못함
- GitHub: 발견 못함(논문 본문에 저장소 URL 없음)

**3) 문제** — 추가 신경망 학습이나 추가 하드웨어 없이 RGB 카메라 1대로 hand pose와 wrist pose를 모두 retargeting하는 것.

**4) 겨냥한 기존 방법의 한계** — 다중 카메라는 정밀 보정이 필요하고 카메라 이동에 민감하다. Glove는 복잡도를 높인다. RGB-D는 occlusion에서 열화되고 RGB 카메라보다 접근성이 낮다고 본다. 학습 기반 단안 depth 추정은 큰 데이터/학습이 필요하다. Telekinesis와 AnyTeleop은 FrankMocap 또는 심층망을 써서 제어 주파수가 낮다고 지적한다.

**5) 핵심 아이디어** — MediaPipe가 주는 (a) 이미지상의 2D joint와 (b) 손목 기준 상대 3D joint를 맞추는 **재투영 오차 최소화**로 카메라 좌표계의 손목 위치를 푼다. 추가로 grasp stabilization과 손 기반 camera intrinsic 자기 보정을 넣는다.

**6) 전체 구조** — RGB stream → MediaPipe(2D joint + 상대 3D joint) → 두 갈래: [Hand Retargeting] 로봇 손 관절, [Wrist Retargeting] 방향 추정 + 위치 최적화 → Grasp Stabilization → 로봇 팔 end-effector 명령.

**7) 모듈별 입출력**

| 모듈 | 입력 | 출력 |
|---|---|---|
| Hand detection (MediaPipe) | RGB 프레임 | 21개 2D joint v_i^t (이미지 평면), 21개 상대 3D joint v_w^t (손목 frame) |
| Hand retargeting | v_w^t | 로봇 손 관절 q_t |
| Wrist orientation | 손목 + 검지/중지/약지/새끼 MCP 5점 | 손바닥 평면 법선과, 손목→중지 MCP 방향으로 만든 회전 |
| Wrist position optimization | v_i^t, v_w^t, intrinsic θ_c | 카메라 frame의 손목 위치 p_c^t |
| Grasp stabilization | q_t 변화율, 손목 자세 | bias 보정된 손목 명령 |

- 논문의 "wrist frame"은 카메라 frame과 방향이 같고 평행 이동만 다르다.

**8) 핵심 수식** (PDF에서 직접 옮김. PDF 텍스트 추출 과정에서 노름 지수 표기가 일부 깨져 있었으므로 구현 전 원문 확인 필요)

Hand retargeting (Eq. 1, AnyTeleop 설정을 따른다고 명시):

```
argmin_{q_t}  Σ_{i=0}^{N} || α_1 · ⁱv_w^t − f^i(q_t) ||²  +  β_1 || q_t − q_{t−1} ||²
s.t.  q_l ≤ q_t ≤ q_u
```

- f^i(q_t) ∈ R³: FK로 계산한 로봇 손 i번째 joint의 손목 기준 3D 위치
- ⁱv_w^t: 대응하는 사람 손 joint의 손목 기준 3D 위치
- q_t: 로봇 손의 actuated joint 각, α_1: 로봇 손 크기 scale, β_1: 정확도-smoothness 가중치

Wrist position (Eq. 2):

```
argmin_{p_c^t}  Σ || v_i^t − θ_c ( v_w^t + p_c^t ) ||²  +  β_2 || p_c^t − p_c^{t−1} ||²
```

- θ_c: camera intrinsic matrix(투영)
- v_w^t: 손목 frame의 joint 위치, p_c^t: 카메라 frame의 손목 위치
- θ_c(v_w^t + p_c^t): 카메라 frame의 절대 3D joint를 이미지 평면으로 투영한 것
- β_2: 손목 속도 penalty 가중치(시간 연속성)
- 초기값: depth 0에서의 0 나눗셈을 피하려고 0.5 m로 둔다. 추정이 안정되면 teleoperation을 시작한다.
- 직관: 손의 3D 모양(상대 좌표)을 알고 있으면, 그것이 이미지에 얼마나 크게 어디에 찍혔는지로 거리와 위치가 정해진다.

Grasp stabilization (Eq. 3, 4):

```
p_bias ← p_bias + 1( count_{ψ(q_t − q_{t−1})} ) · (p_t − p_{t−1})
1(count) = 1  if count > 10,  0 otherwise
```

- p_bias: 누적된 wrist pose bias(위치 + Euler 각 회전)
- ψ(q_t − q_{t−1}): 손 자세가 임계 속도 이상으로 바뀌는 중인지 표시
- count: 상태 지속 프레임 수. 검출 노이즈 때문에 counter로 상태를 확정한다.
- 의미: 손가락을 쥐거나 펴는 구간에서 생기는 손목 추정 변화를 로봇 손목 명령에서 상쇄해, 파지/해제 중에 end-effector가 움직이지 않게 한다. Low-pass filter만으로는 이 변동을 억제하지 못했다고 보고한다.

Camera calibration: Eq. 2에서 p_c^t와 intrinsic을 함께 최적화한다. 저자들은 intrinsic 오차가 retargeting된 손목 위치의 **scale**에만 영향을 준다고 설명한다.

2D/3D matching error (Eq. 5): `Error = Σ_i || ⁱv_i^t − θ_c(ⁱv_w^t + p_c^t) || / Σ_i || ⁱv_i^t ||`

**9) 학습 모델과 데이터** — MediaPipe(사전학습)만 사용. 자체 학습 없음. 평가에 FreiHand dataset과 Blender 렌더링 손 이미지를 사용.

**10) 하드웨어** — RGB 카메라(노트북 카메라/webcam 수준, 모델명 N/A), 바닥 높이에 두고 손을 그 위에서 움직이는 배치. 로봇: UR5(end-effector 모델명 N/A). 오른손으로 구동하고 왼손은 키보드로 시작/종료를 누른다. Dexterous hand는 시뮬레이션에서만.

**11) 실시간 성능** (논문 Table I. 표의 열 순서는 PDF 텍스트 추출 결과를 그대로 옮긴 것이며, 세 모듈 합이 Loop Time보다 큰 열이 있어 행/열 정렬을 원문에서 재확인해야 한다)

| | Laptop A (i9-10980HK, RTX 3080) | Laptop B (i7-10875H, GTX 1650) | Desktop A (i7-13700, RTX 4060) | Desktop B (w7-3465x, RTX A6000) |
|---|---|---|---|---|
| MediaPipe (ms) | 19 | 18 | 16 | 10 |
| Hand Retargeting (ms) | 2.3 | 2.4 | 1.5 | 1.5 |
| Wrist Retargeting (ms) | 13 | 13 | 6.1 | 6.1 |
| Loop Time (ms) | 31 | 31 | 22 | 17 |

- 노트북 약 30 Hz, 데스크톱 약 50 Hz. 손이 빠르게 움직이면 MediaPipe 정확도가 떨어져 최적화 시간이 늘어난다고 적었다.
- 타 시스템과의 runtime 비교(Fig. 7)는 각 논문의 보고값을 인용한 것으로, 같은 하드웨어에서 잰 것이 아니다.
- End-to-end latency(카메라 → 로봇 동작): N/A.

**12) 위치/방향 정확도** (FreiHand, 손목 위치 오차. 방향 오차는 N/A)

| 설정 | Wrist position error (m) | Calibration error |
|---|---|---|
| GT joint + 정확한 intrinsic | 9.502e-7 | 0.00% |
| GT joint + 5% intrinsic 오차 | 3.120e-2 | 5.47% |
| GT joint + 10% 오차 | 6.281e-2 | 10.97% |
| GT joint + 20% 오차 | 1.291e-1 | 20.22% |
| GT joint, intrinsic 모름, calibration optimization 없음 | 2.685e-1 | 62.31% |
| GT joint, calibration optimization 있음 | 1.336e-1 | 14.81% |
| MediaPipe + 정확한 intrinsic | 1.141e-1 | 0.00% |
| MediaPipe, calibration optimization 없음 | 7.647e-2 | 8.194% |
| MediaPipe, calibration optimization 있음 | 4.277e-2 | 31.77% |

- MediaPipe 설정에서는 이미지의 84.67%가 미검출이었다(15.33%만 검출).
- 해석: 최적화 자체는 정확하지만(GT joint에서 오차 ≈ 0), **실제 병목은 MediaPipe의 joint 추정 오차**다. MediaPipe를 쓰면 정확한 intrinsic으로도 손목 위치 오차가 11.41 cm이고, 가장 좋은 설정이 4.277 cm다. 저자들도 절대 metric 정확도보다 상대 정밀도가 중요하다고 결론에 적었다.
- 카메라 시점: 렌더링 실험에서 top-down과 bottom-up 시점이 가장 정확했고, top-down은 조작 중 손가락이 가려지므로 카메라를 낮은 평면에 고정하길 권한다.

**13) 실제 로봇 실험** — UR5로 pick and place, take knife, stack 세 작업을 각 10회, 입력 방식 3종(keyboard, SpaceMouse, OAT) 비교. 지표는 완료 시간(Fig. 10)이며 수치는 본문에 없다(N/A). 서술상 pick and place는 SpaceMouse가 OAT보다 약간 빠르고, take knife와 stack은 OAT가 SpaceMouse와 비슷하며 keyboard보다 빠르다. 성공률 N/A.

**14) 단일 RGB-D 적용성 (분석)** — OAT는 depth를 쓰지 않는 방법이다. 우리에겐 depth가 있으므로 손목 위치의 1차 수단으로 Eq. 2를 쓸 이유는 약하다(FreiHand에서 cm 단위 오차). 그러나 다음 세 가지는 RGB-D 구성에도 직접 유용하다.
- Depth가 무효인 프레임(손끝/손목 픽셀의 depth hole, 다른 손에 가림)에서 Eq. 2를 fallback 또는 depth 측정과의 융합 항으로 쓸 수 있다. Eq. 2에 depth 관측 항을 더하는 확장은 자연스럽다.
- Grasp stabilization(Eq. 3–4)은 센서와 무관하게 적용된다. 그리퍼를 닫는 순간 end-effector가 움직이는 문제는 정밀 조립에서 치명적이다.
- 카메라 배치 권고(낮은 위치에서 위를 보는 시점).

**15) PiPER 적용 시 변경점 (분석)** — Hand retargeting은 엄지-검지 거리 사상으로 대체. Wrist 쪽 출력(카메라 frame의 6-DoF 손목 자세)을 PiPER end-effector 목표로 바꾸는 사상과 IK는 논문이 다루지 않으므로 별도 구성이 필요하다. Bimanual에서는 손마다 Eq. 2–4를 독립으로 돌리면 된다. 논문 실험은 왼손을 키보드에 쓰므로 양손 구동 시 시작/종료 입력을 다른 채널로 옮겨야 한다.

**16) 코드/가중치** — 논문은 "build-free, low-cost, and open-source"라고 쓰지만 본문에 저장소 URL이 없고 검색으로도 찾지 못했다. 논문(accepted version)은 CC BY 4.0. 코드 라이선스 N/A.

**17) 한계와 실패 사례** — MediaPipe가 2D/3D joint를 잘못 내면 두 점 집합이 맞지 않아 손목 추정이 틀린다(Fig. 4 실패 사례). Depth–초점거리 ambiguity 때문에 손 기반 intrinsic 추정은 거칠다. 파지 중 occlusion으로 위치 drift, 손바닥 아치 구조로 회전 drift가 생긴다(stabilization으로 완화). FreiHand 같은 단일 이미지에서는 연속 영상의 이점(시간 항)을 못 쓴다.

---

## 2. 기준선(구형) 논문

### 2.1 DexPilot

**1) 서지** — "DexPilot: Vision Based Teleoperation of Dexterous Robotic Hand-Arm System". Ankur Handa, Karl Van Wyk, Wei Yang, Jacky Liang, Yu-Wei Chao, Qian Wan, Stan Birchfield, Nathan Ratliff, Dieter Fox (NVIDIA, CMU). **분류: peer-reviewed conference (ICRA 2020).** arXiv 페이지에는 venue가 없다(Comments "17 pages, first version of DexPilot"). ICRA 2020, pp. 9164–9170이라는 정보는 검색 결과에 나온 CMU Robotics Institute 출판 목록 스니펫에 근거하며, IEEE Xplore 기록은 직접 열지 못했다.

**2) 링크** — 논문 https://arxiv.org/abs/1910.03135 , 프로젝트(영상) https://sites.google.com/view/dex-pilot , GitHub 없음.

**3) 문제** — 고자유도(23 DoA) 손-팔 시스템을 glove나 마커 없이 맨손 관찰만으로 teleoperation.

**4) 한계 인식** — Glove/마커 기반은 비싸거나 번거롭고, 순수 vision hand tracking은 신뢰도가 낮았다.

**5) 핵심 아이디어** — 다시점 depth point cloud + 학습된 초기값을 쓰는 모델 기반 추적(DART), 정밀 파지를 위한 switching weight가 있는 kinematic retargeting, RMP 기반 motion generation.

**6–7) 구조와 입출력** — RealSense D415 4대의 depth → 융합 point cloud(테이블 평면 제거) → PointNet++ 2단계(손 분할 + 23 keypoint) → JointNet(69차원 → 관절각 20개) → DART 추적 → kinematic retargeting(Allegro 관절) → RMP(Allegro 손바닥의 Cartesian pose, 테이블/조작자 충돌 회피) → KUKA torque-level impedance controller. 3개 스레드(learning, tracking, control), 컴퓨터 3대.

**8) 핵심 수식** — Kinematic retargeting cost:

```
C(q_h, q_a) = ½ Σ_{i=0}^{N} s(d_i) · || r_i(q_a) − f(d_i) · r̂_i(q_h) ||²  +  γ || q_a ||²
```

- q_h, q_a: 사람 손 모델, Allegro 손의 관절각
- r_i: 손끝/손바닥 사이의 task-space 벡터, d_i = ||r_i(q_h)||, r̂_i: 사람 쪽 벡터의 단위 방향
- s(d_i): switching weight. d_i > ε이면 1, d_i ≤ ε이고 S1(주 손가락→엄지 벡터)이면 200, S2(주 손가락 사이 벡터)이면 400
- f(d_i): distancing function. d_i > ε이면 β·d_i(β=1.6), S1에서 가까우면 η1 = 1×10⁻⁴ m, S2에서 가까우면 η2 = 3×10⁻² m
- γ = 2.5×10⁻³: 관절각을 0(편 손)으로 당기는 정규화
- SLSQP(NLopt), 이전 해로 warm start, 출력에 1차 low-pass filter. ε 값은 본문 N/A.
- 의미: 사람이 손끝을 맞대면(d_i ≤ ε) 로봇 손끝 간격을 거의 0으로 강제해 정밀 pinch를 보장한다.

**9) 학습** — GloveNet(ResNet-50, 5만 장), PointNet++ 2단계(point cloud 10만 개, 수집 7–8시간, TitanXp 1대로 15시간 학습), JointNet. 검증(7,000장): 평균 keypoint 오차 9.7 mm, 관절 오차 1.33°/joint.

**10) 하드웨어** — RealSense D415 ×4, KUKA LBR iiwa7 R800, Wonik Allegro hand + BioTac ×4. 작업 영역 80 × 55 × 38 cm.

**11) 실시간** — 팔 impedance/RMP 200 Hz, Allegro 관절 명령 30 Hz. **End-to-end latency 약 1초.**

**12) 정확도** — 위 keypoint 9.7 mm, 1.33°/joint(추적 단계). End-effector 추종 정확도 N/A.

**13) 실험** — 조작자 2명, 작업당 연속 5회. Pick and place, block stacking, pouring, jar 열기, 지갑에서 지폐 꺼내기 등. 완료 시간/성공률은 그림으로만 제시. NIST peg-in-hole(clearance 0.1 mm, 16 × 10 × 49.5 mm peg) 삽입 시연이 있으나 성공률은 특정 조건에서 "typically within 10 %".

**14) 단일 RGB-D 적용성 (분석)** — 낮다. 보정된 카메라 4대와 자체 수집 데이터로 학습한 네트워크가 전제다.

**15) PiPER 적용 (분석)** — 평행 그리퍼에는 retargeting cost가 과하다. 다만 "가까워지면 강제로 닫는" switching 개념은 그리퍼 개폐 사상에 히스테리시스/스냅 구간을 두는 근거로 쓸 수 있다.

**16) 코드** — 공개 없음(Telekinesis 논문도 DexPilot retargeting 코드를 구할 수 없어 재구현했다고 적었다).

**17) 한계** — 약 1초 latency, 작은 작업 영역, 조작자 촉각 피드백 없음, 작은 물체 해제의 불확실성, 손 크기/모양에 따른 추적 정확도 편차.

### 2.2 Robotic Telekinesis

**1) 서지** — "Robotic Telekinesis: Learning a Robotic Hand Imitator by Watching Humans on YouTube". Aravind Sivakumar, Kenneth Shaw, Deepak Pathak (CMU). **분류: peer-reviewed conference (RSS 2022).** arXiv comments와 프로젝트 페이지 표기로 확인.

**2) 링크** — 논문 https://arxiv.org/abs/2202.10448 , 프로젝트 https://robotic-telekinesis.github.io/ , GitHub 없음(프로젝트 페이지에 코드 링크 없음).

**3) 문제** — 보정되지 않은 RGB 카메라 1대로 다지 손 + 팔을 실시간 teleoperation.

**4) 한계 인식** — DexPilot은 보정된 depth 카메라 여러 대와 실험실 데이터가 필요하다. 사람-로봇 쌍 데이터는 비싸다.

**5) 핵심 아이디어** — 인터넷의 사람 손 영상에서 추정한 자세로, 쌍 데이터 없이 keyvector energy를 손실로 하는 retargeting 신경망을 학습한다.

**6–7) 구조와 입출력** — OpenPose 기반 손 bounding box → FrankMocap hand(shape β_h ∈ R¹⁰, pose θ_h ∈ R⁴⁵, global orientation φ_h ∈ R³) → retargeting MLP(입력 55차원, 출력 Allegro 관절 16개, forward 약 3 ms). 별도로 self-collision classifier MLP를 penalty로 사용. 팔: FrankMocap body(SMPL-X)로 몸통 기준 손목 자세 → 로봇 몸통 frame(base 위 25 cm)에 사상 → outlier clip + EMA → SDLS IK(PyBullet) → xArm6 관절.

**8) 핵심 수식**
- Energy: `E = Σ_{i=1}^{10} || v_i^h − c_i · v_i^a ||²` (v_i^h: 사람 keyvector, v_i^a: Allegro keyvector, c_i: scale 상수. 손가락-엄지/손가락-손가락 0.8, 손가락-손바닥 0.5)
- 팔 smoothing: `P_EMA = α P_new + (1−α) P_EMA`, α = 0.25

**9) 학습** — Epic Kitchens, 100 Days of Hands의 영상에서 추정한 자세. Retargeter는 FreiHand 30,000 + 100 Days of Hands 30,000 샘플.

**10) 하드웨어** — RealSense D415(RGB만 사용), xArm6 + Allegro hand(16 DoF). AMD Ryzen 3960X, RTX 3080 Ti ×2.

**11) 실시간** — OpenPose body/hand 29 Hz, FrankMocap body 16 Hz, FrankMocap hand 27 Hz, body retargeter 16 Hz, hand retargeter 24 Hz. 전체 약 25 Hz. End-to-end latency N/A.

**12) 정확도** — Hand retargeting: DexYCB 500 시퀀스에서 수렴한 최적화 해 대비 RMSE 0.17 rad. 팔 추종 정확도 N/A.

**13) 실험** — 숙련 조작자, 10개 작업 각 10회(성공률은 1.1의 표 참조: 0.9, 0.9, 0.6, 0.7, 0.6, 0.3, 0.7, 0.8, 0.9, 0.6). 비숙련 10명 usability study.

**14) 단일 RGB-D 적용성 (분석)** — 카메라 1대라는 점은 같지만 손목 위치를 전신 자세 추정에서 얻는 방식이라 정밀도 근거가 없다. Depth를 쓰지 않는다.

**15) PiPER 적용 (분석)** — 학습된 retargeter는 Allegro 전용이라 무의미. EMA + IK 구조만 참고 가능.

**16) 코드** — 공개 없음.

**17) 한계** — 엄지 굴곡의 체계적 오차, 손바닥이 카메라와 평행할 때 추적 불량, 작고 미끄러운 물체의 정밀 파지 실패, 단일 카메라 depth ambiguity와 손 간 occlusion, 오른손만 추적.

---

## 3. 추가 조사 논문 (2024–2026)

### 3.1 ACE

**1) 서지** — "ACE: A Cross-Platform Visual-Exoskeletons System for Low-Cost Dexterous Teleoperation". Shiqi Yang, Minghuan Liu, Yuzhe Qin, Runyu Ding, Jialong Li, Xuxin Cheng, Ruihan Yang, Sha Yi, Xiaolong Wang (UC San Diego). CoRL 2024, PMLR vol. 270, pp. 4895–4911. **분류: peer-reviewed conference.**

**2) 링크** — https://arxiv.org/abs/2408.11805 , https://proceedings.mlr.press/v270/yang25d.html , https://ace-teleop.github.io , https://github.com/ACETeleop/ACETeleop

**3) 문제** — 저비용으로 여러 로봇/end-effector에 통하는 teleoperation.

**4) 한계 인식** — AnyTeleop 같은 vision-only 방식은 hand root pose(손목) 정확도가 제한된다고 본다. Vision 추적은 occlusion에 민감하고 world 좌표의 손목 자세가 noisy하다. Joint-matching(ALOHA, GELLO)은 하드웨어에 묶인다.

**5) 핵심 아이디어** — **손목 자세는 외골격 encoder + FK로, 손가락 자세는 손을 향한 카메라 + MediaPipe로** 역할을 나눈다.

**6–7) 구조와 입출력** — 외골격(팔당 6 DoF, DYNAMIXEL XL330-M288-T 12-bit encoder) → FK(Pinocchio) → wrist pose. 손 향한 webcam → MediaPipe → 손목 frame의 21 keypoint. → scaled end-effector pose → 로봇 IK, hand retargeting.

**8) 핵심 수식**
- Workspace 사상(Eq. 1): `x_e = γ (x_h − c_h) + c_t` (γ: control scale = 로봇 작업 반경 / 사람 작업 반경, c_h: 사람 작업공간 중심, c_t: 작업 공간 중심)
- Mirror mode: `x_e = −γ (x_h − c_h) + c_t`
- Gripper mode: 엄지-검지 거리를 0–1로 선형 사상
- Hand retargeting(Eq. 2): AnyTeleop과 같은 형태

**9) 학습** — Teleoperation에는 MediaPipe만. 하류 policy로 3D diffusion policy, ACT.

**10) 하드웨어** — 3D 프린트 외골격, 저가 webcam(모델명 N/A), 로봇: xArm7 + Ability hand, H1 + Inspire hand, GR-1 + gripper, B1 + Z1, Franka + gripper. 비용 표기 0.6k.

**11) 실시간** — Hand pose 추적 약 27 Hz. Latency N/A.

**12) 정확도** — 평균 FK 오차 약 1 mm. 줄자를 20 cm에서 40 cm로 늘리는 실험에서 평균 오차 3 mm(teleoperation과 로봇 제어 오차 포함 누적).

**13) 실험** — 시뮬레이션 target reaching(6명) ACE vs GELLO 성공률: Small/Small 97.1% vs 47.6% 등. 실제 로봇 imitation learning 6개 작업.

**14) 단일 RGB-D 적용성 (분석)** — 외골격이 필요하므로 markerless/카메라 1대 조건에 맞지 않는다. 다만 이 논문은 "vision만으로는 손목 정확도가 부족하다"는 반대 입장의 근거이고, 1 mm(FK)와 3 mm(누적)는 **우리 vision 기반 손목 추정이 목표로 삼아야 할 비교 기준**이 된다.

**15) PiPER 적용 (분석)** — Eq. 1의 workspace 사상과 gripper mode는 그대로 쓸 수 있다.

**16) 코드** — GitHub 공개(server, controller, simulation, 하드웨어 STL은 별도 저장소). LICENSE 파일은 Apache-2.0.

**17) 한계** — 카메라 마운트 때문에 양손을 모을 수 없다. 추가된 moment arm이 회전 동작의 부담을 키운다.

### 3.2 OPEN TEACH

**1) 서지** — "OPEN TEACH: A Versatile Teleoperation System for Robotic Manipulation". Aadhithya Iyer, Zhuoran Peng, Yinlong Dai, Irmak Guzey, Siddhant Haldar, Soumith Chintala, Lerrel Pinto (NYU, Meta). CoRL 2024, PMLR vol. 270, pp. 2372–2395. **분류: peer-reviewed conference.**

**2) 링크** — https://arxiv.org/abs/2403.07870 , https://proceedings.mlr.press/v270/iyer25a.html , https://open-teach.github.io , https://github.com/aadhithya14/Open-Teach

**3) 문제** — 특정 로봇에 묶이지 않는 저비용($500 헤드셋) teleoperation.

**4) 한계 인식** — 외골격/leader arm은 로봇별 추가 하드웨어가 필요하다. Glove는 비싸고 보정이 필요하다. 단안 vision은 occlusion에 취약하다.

**5) 핵심 아이디어** — Meta Quest 3의 내장 hand tracking + mixed reality. Calibration-free, 사용자 정의 사상 wrapper.

**6–7) 구조** — Detector(Quest keypoint 수신, ZMQ 발행) → Keypoint Transformer(keypoint → robot pose) → Operator(robot pose + 현재 상태 → action) → Controller. 별도 Visualizer, Data recorder.
- 팔: 손목 keypoint와 검지/새끼 knuckle로 손바닥 정렬 3D frame을 만들고, 손목 위치 → end-effector 위치, frame의 시간에 따른 회전 → end-effector 방향.
- 그리퍼: 손끝 pinch 검출(거리 임계값, 수치 N/A)마다 open/close **토글**.
- 일시 정지(pause) 기능으로 멈추고 자세를 바꾼 뒤 재개. 고정밀 작업용 resolution 조정 기능이 있다고 기술(수치 N/A).

**8) 수식** — 명시적 수식 N/A.

**9) 학습** — Teleoperation에는 없음. 하류 policy(TAVI, FISH, transformer BC).

**10) 하드웨어** — Meta Quest 3(90 Hz), Franka + Allegro, Kinova Jaco + Allegro, xArm7 ×2 + 2지 그리퍼(bimanual), Hello Stretch. RealSense.

**11) 실시간** — Teleop stream: Franka-Allegro 60 Hz, Kinova-Allegro 60 Hz, **Bimanual 90 Hz**, Stretch 5 Hz. Latency 수치 N/A.

**12) 정확도** — N/A.

**13) 실험** — Policy 10개 작업 평균 성공률 86%. User study 15명(Franka-Allegro): Pinch Grasp 신규 사용자 성공률 Holo-Dex 0, AnyTeleop 0.2, Open Teach 0.8.

**14) 단일 RGB-D 적용성 (분석)** — 입력이 헤드셋이므로 perception은 해당 없음. 모듈 분리(Detector / Transformer / Operator / Controller)와 pause 설계가 참고 대상.

**15) PiPER 적용 (분석)** — 새 로봇 추가 가이드가 저장소에 있어 Controller 계층에 PiPER를 붙이는 구조는 참고할 수 있다. Pinch 토글 방식은 저자 스스로 오검출로 불안정하다고 인정하므로, 정밀 조립에는 연속 개폐 폭 사상이 낫다.

**16) 코드** — GitHub 공개, MIT license(VR 앱 Unity script, teleoperation, 데이터 수집, policy 학습).

**17) 한계** — 헤드셋 hand tracking 정확도에 의존, 손가락 occlusion에서 열화. Pinch 기반 그리퍼 닫기가 불안정.

### 3.3 HATO

**1) 서지** — "Learning Visuotactile Skills with Two Multifingered Hands". Toru Lin, Yu Zhang, Qiyang Li, Haozhi Qi, Brent Yi, Sergey Levine, Jitendra Malik (UC Berkeley). arXiv:2404.16823. **분류: arXiv preprint로 기록.** arXiv 페이지에 venue 없음. 검색 결과에 ViTac 2024 workshop의 짧은 판(PDF 링크)이 보였으나 직접 열어 확인하지 않았다.

**2) 링크** — https://arxiv.org/abs/2404.16823 , https://toruowo.github.io/hato , GitHub URL 미확인.

**3–5)** 두 팔 + 두 다지 손의 visuotactile policy 학습용 저비용 teleoperation. **Vision 기반 손 추적이 아니라 Quest 2 컨트롤러 기반이다.** 포함 이유는 clutch 설계 사례이기 때문이다.

**6–8)** 컨트롤러 pose → 원하는 end-effector pose → IK로 관절 위치. IK가 실패하면 직전 명령을 재사용한다. **Trigger가 clutch**: 연속 팔 제어를 시작/정지해 조작자가 멈추고 자세를 고칠 수 있다. Grip 버튼 → 엄지 외 4지(힘 비례), thumbstick → 엄지 2 DoF. 수식 N/A.

**9)** Diffusion policy(하류). **10)** UR5e ×2, Psyonic Ability Hand ×2, RealSense ×3(손목 2, 3인칭 1). **11)** 데이터 수집 10 Hz, latency N/A. **12)** N/A. **13)** Policy 성공률: Slippery Handover 10/10, Tower Block Stacking 10/10, Wine Pouring 9/10, Steak Serving 5/10.

**14–15) (분석)** 입력 장치가 달라 직접 적용은 불가. 가져올 것은 "clutch를 누르는 동안만 추종" 구조와 "IK 실패 시 직전 명령 유지"라는 안전 규칙이다.

**16)** 논문은 하드웨어/소프트웨어 공개를 약속. 저장소와 라이선스는 이번 조사에서 확인하지 못했다. **17)** Finger gaiting 불가, haptic feedback 없음.

### 3.4 XRoboToolkit

**1) 서지** — "XRoboToolkit: A Cross-Platform Framework for Robot Teleoperation". Zhigen Zhao, Liuchuan Yu, Ke Jing, Ning Yang (ByteDance PICO, Georgia Tech, George Mason University). arXiv:2508.00097 (v2, 2025-11-05). **분류: arXiv preprint only**(arXiv HTML에 venue 표기 없음).

**2) 링크** — https://arxiv.org/abs/2508.00097 , https://xr-robotics.github.io , 코드 저장소 URL과 라이선스는 논문 HTML에서 확인되지 않았다.

**3–5)** OpenXR 규약 기반 XR teleoperation 도구 모음. 저지연 stereo 피드백, QP 기반 IK, 여러 추적 방식(컨트롤러, 손, 머리, motion tracker).

**6–7)** Unity client(헤드셋) → PC service(C++) → Python binding → teleoperation 모듈(IK, dexterous retargeting). 자세는 7개 수(위치 xyz + quaternion xyzw), 90 Hz JSON. 손 추적은 26 joint, 60 Hz 갱신.
- **Clutch**: grip 버튼을 누르고 있는 동안만 추종.
- **상대 사상**: grip을 처음 누른 순간의 상태를 기준으로 컨트롤러 변위를 end-effector가 따라간다.
- 위치 scaling factor N/A.

**8) 핵심 수식** — IK(PlaCo, Pinocchio 기반):

```
min_{q̇}  Σ_{i=1}^{N} w_i || J_i(q) q̇ + e_i(q) ||²      s.t.  l ≤ C(q) q̇ ≤ u
```

- q̇: 관절 속도(결정 변수), w_i: task 가중치, e_i: task residual, J_i: task Jacobian, C, l, u: 부등식 구속(관절 한계 등)
- Singularity 근처 안정성을 위해 manipulability m = √det(J Jᵀ) 정규화를 추가.
- Hand retargeting은 dex_retargeting(1.1의 식).

**9)** Teleoperation에는 학습 없음. 하류로 π0 LoRA fine-tuning(ARX R5 bimanual 카펫 접기 demo 100개, 80,000 step). **10)** PICO 4 Ultra, Meta Quest 3, ZED Mini. 로봇: UR5 ×2, ARX R5 ×2, Galaxea R1-Lite, Unitree G1(시각화). **AgileX PiPER는 논문에 없다.**

**11) 실시간** — 영상 latency(평균 ± 표준편차, 조건당 10 프레임): Open-TeleVision(ZED Mini → Quest 3) 121.50 ± 6.01 ms, XRoboToolkit(ZED Mini → Quest 3) 94.50 ± 7.25 ms, (ZED Mini → PICO 4 Ultra) 82.00 ± 6.32 ms, (PICO → PICO) 100.50 ± 3.12 ms. 제어 루프 latency N/A.

**12) 정확도** — 수치 N/A. 정밀 삽입 시연: 3 mm 드라이버를 4 mm 구멍에(한쪽 여유 0.5 mm). 성공률 N/A.

**13)** Fine-tuned policy가 30분 연속 운용에서 100% 성공, 평균 30 s.

**14) (분석)** 입력이 XR이라 perception은 해당 없음. **Clutch + 상대 사상 + QP IK**의 조합이 6-DoF 팔(UR5, ARX R5)에서 mm급 삽입까지 간 사례라는 점이 중요하다.

**15) (분석)** PlaCo/Pinocchio QP IK에 PiPER URDF를 넣는 구성. 커뮤니티 저장소 `xdongmiao/pico-piper-teleop`(5절)가 XRoboToolkit PC Service를 요구하면서 dual PiPER를 구동하므로 PiPER 쪽 연결 사례가 존재한다.

**16)** 프로젝트 페이지만 확인. 저장소/라이선스 미확인. **17)** 전신 추적은 PICO 전용 모델. Hand retargeting은 coupled-joint 손을 정확히 다루지 못한다.

### 3.5 Open TeleDex

**1) 서지** — "Technical Report: Open TeleDex: A Hardware-Agnostic Teleoperation System for Imitation Learning based Dexterous Manipulation". Xu Chi, Chao Zhang, Yang Su, Lingfeng Dou, Fujia Yang, Jiakuo Zhao, Haoyu Zhou, Xiaoyou Jia, Yong Zhou, Shan An (Tianjin University, LinkerBot Inc., Tsinghua University). arXiv:2510.14771 (v1, 2025-10-16). **분류: arXiv technical report(peer review 표기 없음).**

**2) 링크** — https://arxiv.org/abs/2510.14771 , 저장소 URL 미기재.

**3–5)** ROS2 기반, "any arm, any hand, any input device"를 표방하는 데이터 수집 프레임워크. **AgileX Piper를 실제로 쓴 드문 문헌이다.**

**6–7)** Perception(VR 헤드셋/컨트롤러, glove, master arm 입력 → 표준 ROS2 메시지, `hand_retarget` node) → Control(L3 control scheduler + TimeSync Manager, L2 recorder, L1 storage) → Hardware driver. **카메라 기반 hand tracking은 입력 장치 목록에 없다.** VR 입력에서 손목 keypoint가 팔을 Cartesian-space **상대 운동 제어**로 구동한다. IK solver N/A.

**8) 핵심 수식** — Hand retargeting:
- `θ*(t) = argmin_θ  α_align L_align + α_couple L_couple + α_smooth L_smooth`
- `L_align = Σ || p'_{i,j}(t) − F_{k,j}(θ(t)) ||²` (p': scale된 조작자 keypoint, F: 로봇 FK)
- Segment scale: `s_{i,j} = || F_{k,j+1}(θ_0) − F_{k,j}(θ_0) || / || p̄_{i,j+1} − p̄_{i,j} ||` (정적 보정 자세 θ_0 기준)
- `L_couple = Σ β_i(t) || R_{H,i} − R_{R,i}(θ) ||²` (R: 엄지 끝→다른 손끝 벡터), `β_i = 1 / (1 + e^{−σ(ρ_i − τ)})` (ρ_i: 근접도, 손끝이 가까울수록 가중치 증가)
- `L_smooth = || θ(t) − θ(t−1) ||²`
- 가중치와 σ, τ 값 N/A.

**9)** N/A(policy 학습 없음). **10)** AgileX Piper + LinkerHand O6, Linker Arm A7 + O6, RealSense D455(1280×720, 30 fps). Piper는 SDK와 velocity/joint-position 명령을 받는 driver로 제어. 논문 안에서 Piper를 6-DoF와 7-DoF로 혼용 표기한 불일치가 있다. **11)** 제어 25 Hz. 데이터 동기 오차 p99 < 70 ms. Teleoperation latency N/A. **12)** N/A.

**13)** 20회씩: Piper + O6에서 Bottle Peg-in-Hole 평균 20.06 ± 2.88 s, Cube Assembly 24.53 ± 3.85 s. Linker A7 + O6에서 Bottle Peg-in-Hole 15.28 ± 2.42 s. 성공률 N/A(성공한 시도의 시간만 평균).

**14–15) (분석)** 카메라 입력을 지원하지 않으므로 perception 참고 가치는 없다. PiPER를 25 Hz Cartesian 상대 제어로 조립류 작업에 쓴 사례라는 점, 그리고 PiPER driver/recorder 계층 설계가 참고 대상이다. 평행 그리퍼 사례는 아니다.

**16)** 논문은 "publicly available"이라 쓰지만 저장소와 라이선스가 적혀 있지 않다. **17)** 정식 benchmark, user study 없음. 단일 팔 2개 작업뿐. 저자 다수가 실험에 쓰인 손의 제조사 소속.

### 3.6 da Silva et al. (LARS 2025) — RGB-D 1대 + MediaPipe + 6-DoF 팔

**1) 서지** — "A Vision-Based Shared-Control Teleoperation Scheme for Controlling the Robotic Arm of a Four-Legged Robot". Murilo Vinicius da Silva, Matheus Hipolito Carvalho, Juliano Negri, Thiago Segreto, Gustavo J. G. Lahr, Ricardo V. Godoy, Marcelo Becker. 2025 Latin American Robotics Symposium (LARS), DOI 10.1109/LARS69345.2025.11272961. arXiv:2508.14994. **분류: peer-reviewed conference**(arXiv journal reference 기준).

**2) 링크** — https://arxiv.org/abs/2508.14994 , 코드 github.com/EESC-LabRoM/MoveitServoing (branch spot_teleop), 영상 ricardovgodoy.github.io/publication/2025-lars-teleop

**3–5)** 외부 RGB-D 카메라 1대와 MediaPipe로 조작자 손목을 추적해 Spot의 6-DoF 팔을 구동. 제스처로 수동/반자율 모드를 전환.

**6–7)** RealSense D435i(30 Hz, 640×480, aligned RGB-D, ROS Noetic) → MediaPipe Pose(오른손 손목 2D 픽셀) + MediaPipe Hands(21 landmark) → 위치/roll 계산 → MoveIt/Spot SDK. ArUco 마커로 기준 frame을 정의.

**8) 핵심 수식**
- Depth: 손목 픽셀 주변 **5×5 창의 median** (D_raw, mm)
- Back-projection: `X_c = (u − c_x) Z_c / f_x`, `Y_c = (v − c_y) Z_c / f_y`, `Z_c = D_raw / 1000`
- Smoothing: EMA α = 0.5. **프레임 간 25 cm 넘는 jump는 버린다.**
- 좌표 변환: `p_marker^wrist = T_marker^camera · p_camera^wrist`
- 방향: **roll만.** 손바닥 법선 n을 손목, 검지 MCP(landmark 5), 새끼 MCP(landmark 17)로 계산하고 φ = atan2(n_y, n_x). Pitch, yaw 제어는 없다.
- 그리퍼: open palm → 열기, closed fist → 닫기(이산).

**9)** MediaPipe(사전학습), YOLOv11(반자율 모드의 물체 검출). **10)** RealSense D435i, Boston Dynamics Spot + 6-DoF 팔 + jaw gripper. **11)** 카메라 30 Hz, 수동 제어 루프 **약 5 Hz**. Latency N/A.

**12) 정확도** — OptiTrack을 ground truth로 평균 위치 오차 **0.07 m**. 손목 속도가 클수록 오차가 커지며 저자들은 팔의 지연 탓으로 본다.

**13)** 사용자 2명, 일상 물체 2개의 pick-and-place. 성공률 N/A.

**14) (분석)** 센서 구성이 우리와 같다(RGB-D 1대 + MediaPipe + 6-DoF 팔 + 그리퍼). **단순한 구현의 실제 성능 하한을 수치로 보여 주는 드문 문헌**이다. 5 Hz, 7 cm 오차는 정밀 조립에 쓸 수 없는 수준이며, 원인으로 지목된 것은 perception이 아니라 팔 쪽 명령 주기/지연이다.

**15) (분석)** Median depth 창, jump rejection, ArUco 기준 frame은 그대로 쓸 수 있다. Point-to-point 명령(5 Hz) 구조와 roll-only 방향은 버려야 한다.

**16)** 코드 공개(Docker 포함). 라이선스 N/A. **17)** 조작자가 카메라를 등지면 추적 불가, 장애물 회피 미구현, 사용자 2명.

### 3.7 초록만 확인한 최근 논문 (본문 미검토)

아래는 arXiv 초록 페이지만 열었다. 필드 3–17은 채우지 않았다.

| 논문 | 상태 | 초록 요지 | 본 프로젝트 관련성 |
|---|---|---|---|
| ViHaTeleop (Fucai Zhu, Yanhou Lai, Paul Maestre, Koichi Hashimoto), arXiv:2608.16572 | arXiv comments: IROS 2026 accepted | SLAM 기반 손목 추적 + 카메라 기반 손 추적 + 손가락별 진동 피드백. 0.7 kg, 약 $550. Franka + LEAP Hand | 착용형 장치라 markerless 조건과 다름 |
| DexTele (Yuanchuan Lai, Qing Gao, Ziyan Liang, Xianfeng Cheng, Junjie Hu, Zhaojie Ju), arXiv:2607.05883 | arXiv only | 사람 이미지에서 motion-graph encoder + latent optimization으로 dual-arm retargeting, VLM + MPC로 파지력 추정 | 학습 기반 retargeting. 코드 링크 없음 |
| TelePreview (Jingxiang Guo et al.), arXiv:2412.13548 | arXiv only ("In submission") | 다음 동작을 가상 로봇으로 미리 보여 주고 실행 여부를 전환. 하드웨어 $1,000 미만 | "미리보기 후 실행"은 정밀 조립의 안전 장치 아이디어로 참고 가능 |

---

## 4. 종합: 무엇을 채택하고 무엇을 제외할 것인가

### 4.1 문헌 전체에서 드러나는 사실

1. **RGB-D 1대 + 평행 그리퍼로 mm급 삽입을 보고한 문헌은 Vuong et al.(2021) 하나뿐이고**, 그 성공의 조건은 dynamic motion scaling이었다(상수 α로는 15분 안에 실패).
2. 카메라 기반 시스템 중 **end-to-end latency를 수치로 보고한 것은 DexPilot(약 1초)뿐**이다. 나머지는 모듈별 처리 시간만 보고한다. Vuong은 controller가 2–3 s, da Silva는 루프가 5 Hz였다. 즉 문헌상 병목은 perception보다 **로봇 명령 계층**에서 반복적으로 나타난다.
3. **손목 위치 정확도를 ground truth와 비교한 문헌은 OAT(FreiHand, cm 단위)와 da Silva(OptiTrack, 7 cm)뿐**이며 둘 다 조립에 필요한 수준이 아니다. 따라서 절대 정확도에 기대는 설계는 근거가 없고, 상대 운동 + scaling으로 정밀도를 만드는 설계만 실증되어 있다.
4. 카메라 1대로 **양손이 각각 팔 하나를 구동하는 실제 로봇 실험은 찾지 못했다.** Vuong의 dual-arm은 시뮬레이션 1회이고, Vuong과 OAT 모두 실제 실험에서는 왼손을 보조 입력(scaling, 정지, 키보드)에 쓴다.
5. PiPER를 다룬 것은 technical report 1편(Open TeleDex, VR 입력)과 비논문 저장소들뿐이다.

### 4.2 채택할 아이디어 (5개)

**A. Clutch 기반 상대 사상 + 가변 motion scaling** (Vuong, XRoboToolkit, HATO, ACE Eq. 1)
- 내용: clutch를 거는 순간의 손목 자세와 end-effector 자세를 기준으로, 이후 손목 변위에 α를 곱해 전달. 거친 이동용 α와 정밀용 α를 전환.
- 이유(정밀도): 손목 추정의 절대 오차(cm 단위, 4.1의 3)가 명령에 직접 들어가지 않고, 프레임 간 noise도 α배로 줄어든다. Vuong은 α=0.02에서 손 10 cm → 로봇 2 mm로 3 mm clearance 삽입을 완수했고 상수 α는 실패했다.
- 이유(안정성): 추적 손실 후 재개 시 절대 사상은 목표가 점프하지만 상대 사상은 재기준화로 연속성을 유지한다.
- 이유(재현성): extrinsic calibration이 필요 없어 설치 오차에 덜 민감하다.
- 주의: 양손이 모두 구동에 쓰이므로 Vuong의 왼손 제스처 방식은 쓸 수 없다. Clutch/scale 입력 채널을 따로 설계해야 한다(문헌에 해답 없음).

**B. Depth deprojection으로 손목 위치, 손바닥 landmark로 방향** (AnyTeleop RGB-D 경로, Vuong, da Silva)
- 내용: MediaPipe 2D keypoint 픽셀에서 정렬된 depth를 읽어 3D 점으로 복원. 손목 한 점이 아니라 여러 keypoint로 PnP를 풀거나(AnyTeleop), 창 median을 쓴다(da Silva 5×5).
- 이유(latency): 추가 신경망이 없다. AnyTeleop 측정에서 RGB-D hand pose는 RGB 대비 +1 ms였다.
- 이유(정확도): AnyTeleop 자체 비교에서 Single RGB-D가 Single RGB보다 빠르고 오류가 적었다(87 s / 21.8% vs 109 s / 28.1%). Vuong의 RGB-only는 3회 중 1회만 성공했다.
- 보강: depth가 무효인 프레임에서는 OAT의 재투영 최적화(Eq. 2)를 fallback으로 쓴다. 시간 항 β_2가 있어 직전 추정과 연속적이다.

**C. Grasp stabilization** (OAT Eq. 3–4, 보조로 bthwthw 저장소의 TCP anchor 선택)
- 내용: 그리퍼 개폐 동작(손가락 자세의 급변)이 감지되는 동안 손목 명령의 변화를 bias로 상쇄해 end-effector를 고정.
- 이유(정밀도): 사람이 pinch할 때 손바닥이 함께 굽어 손목 추정이 회전/이동한다. OAT는 low-pass filter만으로는 억제되지 않아 파지/해제 실패가 났다고 보고한다. 조립에서 "부품을 놓는 순간 움직이는" 문제에 해당한다.
- 이유(비용): counter와 덧셈뿐이라 latency 영향이 없다.
- 관련: end-effector 기준점을 손가락 끝이 아니라 손가락 움직임에 덜 흔들리는 landmark(중지 MCP)에 두는 선택도 같은 목적이다.

**D. 저주파 perception과 고주파 제어의 분리, CPU 기반 QP/CLIK IK** (AnyTeleop 25 Hz → 120 Hz, Bunny-VisionPro, Open-TeleVision, XRoboToolkit)
- 내용: 카메라 주기(25–30 Hz)의 목표 자세를 SE(3) filter로 보간하고, 더 높은 주기로 IK를 풀어 관절 명령을 스트리밍. IK는 속도 수준 QP(XRoboToolkit) 또는 CLIK(Open-TeleVision)에 관절 한계와 singularity 항(Bunny-VisionPro L_sin, manipulability 정규화)을 넣는다.
- 이유(latency): Vuong(2–3 s)과 da Silva(5 Hz, 7 cm)의 실패 원인이 point-to-point 명령이었다. Bunny-VisionPro는 IK 0.74 ms, singularity/collision 포함 15.93 ms를 CPU로 달성했다.
- 이유(안정성): 6-DoF 팔은 6-DoF 목표에 여유 자유도가 없어 singularity 근처에서 관절 속도가 커진다. 명시적 singularity 항과 관절 속도 제한이 필요하다(이 문장은 분석이며, 조사 문헌의 실험은 대부분 7-DoF 팔이다).
- 이유(재현성): Pinocchio/PlaCo는 공개되어 있고 AgileX 공식 데모도 Pinocchio IK를 쓴다.

**E. 추적 이상 처리 규칙을 명시적으로 구현** (AnyTeleop 실패 모드, da Silva, HATO, piper-hand-teleop 저장소)
- 내용: 프레임 간 jump 임계 초과 시 해당 프레임 폐기(da Silva 25 cm, piper-hand-teleop 5 cm 또는 20°), 연속 발생 시 hold, 손 미검출이 일정 시간(piper-hand-teleop 300 ms) 지속되면 hold 후 재기준화, IK 실패 시 직전 명령 유지(HATO), 작업 공간 box 제한.
- 이유(안정성): AnyTeleop이 보고한 두 실패 모드(빠른 동작에서 추적 손실, self-occlusion에서 불안정한 자세)는 MediaPipe 기반 시스템 공통이고 완전히 없앨 수 없다. 양손이 한 화면에 있으면 손끼리 가리는 경우가 더해진다. 실패를 막는 것이 아니라 실패가 로봇 동작으로 전파되지 않게 해야 한다.

부가: 그리퍼는 엄지-검지 끝 거리의 **연속** 사상(Open-TeleVision, ACE)을 쓰고, 손 크기와 기울기에 덜 민감하도록 손바닥 길이로 정규화한 3D 거리(piper-hand-teleop)를 쓴다. Open Teach는 pinch 토글이 오검출로 불안정하다고 스스로 보고했다.

### 4.3 제외할 것과 이유

| 제외 대상 | 출처 | 기술적 이유 |
|---|---|---|
| 손목 위치의 1차 수단으로 RGB-only depth 추정(weak perspective 신경망, 재투영 최적화) | AnyTeleop RGB 경로, OAT | 정확도: OAT의 FreiHand 결과가 MediaPipe 사용 시 4.3–11.4 cm. Vuong의 RGB-only는 1/3 성공. Depth 센서가 이미 있다. Fallback으로만 유지. |
| 전신 자세 추정으로 손목 자세 얻기 | Telekinesis | Latency: FrankMocap body 16 Hz. 정확도: 팔 추종 오차 보고 없음, 몸통 기준 휴리스틱. |
| 학습 기반 retargeting 신경망 | Telekinesis, DexTele | 재현성: 특정 로봇 손에 묶이고 학습 데이터가 필요. AnyTeleop은 신경망 retargeting이 정밀 파지를 옮기지 못한다고 지적. 평행 그리퍼에는 불필요. |
| 다지 손용 retargeting 최적화(vector/DexPilot cost) | AnyTeleop, DexPilot, Open TeleDex | 평행 그리퍼는 1-DoF라 거리 사상으로 충분. 최적화는 루프 시간(AnyTeleop 9 ± 7 ms)과 분산만 더한다. |
| 다중 카메라 + 모델 기반 추적 pipeline | DexPilot | 카메라 4대와 보정, 자체 데이터 학습 필요. End-to-end 약 1초. 코드 비공개. |
| GPU motion generation(CuRobo)을 perception과 같은 PC에서 구동 | AnyTeleop | Latency: 저자 스스로 한 컴퓨터에서 120 Hz 달성이 어려웠다고 보고. Bunny-VisionPro는 AnyTeleop+ 대비 완료 시간 45% 단축을 CPU IK로 달성. 팔 2대면 부담이 더 크다. 별도 머신이 있으면 재검토 가능. |
| Point-to-point 명령(MoveIt plan-and-execute, 제조사 pose controller에 목표만 전달) | Vuong, da Silva | Latency: 2–3 s, 5 Hz. da Silva의 7 cm 추종 오차 원인으로 팔 지연이 지목됨. |
| Roll-only 또는 position-only 방향 제어 | da Silva, AgileX 공식 데모, piper-hand-teleop | 조립(나사, 다웰, 캠락)은 3축 방향 제어가 필요. 이들이 방향을 줄인 이유는 문헌에 명시되지 않았으나, 전 방향 추정의 불안정을 피한 선택으로 보인다. 따라서 전 방향을 쓰되 A(clutch, scaling)와 C(stabilization)로 보호해야 한다. |
| Pinch 토글 그리퍼 | Open Teach | 안정성: 오검출 한 번이 물체 낙하로 이어진다. 저자가 불안정을 인정. |
| VR 헤드셋, 능동 stereo 목, haptic 장치, 외골격 | Open-TeleVision, Bunny-VisionPro, Open Teach, ACE, ViHaTeleop | 프로젝트 전제(markerless, 카메라 1대)와 충돌. IK/사상 아이디어만 가져온다. |
| 손 기반 camera intrinsic 자기 보정 | OAT | RGB-D 카메라는 공장 intrinsic을 제공한다. OAT 결과에서도 MediaPipe와 결합 시 calibration error가 오히려 31.77%로 커졌다. |

### 4.4 문헌이 답하지 않는 설계 질문 (후속 조사/실험 필요)

- 카메라 1대 시야에서 양손을 동시에 추적할 때의 손 간 occlusion과 좌/우 손 뒤바뀜 처리.
- 양손이 모두 구동 중일 때의 clutch/scale 입력 방식.
- RGB-D 기반 손목 추정의 실제 noise 수준(정지 상태 표준편차, 거리별)과 그에 맞는 filter 차단 주파수. 조사한 문헌 중 이를 보고한 것이 없다.
- 카메라 → 로봇 동작 end-to-end latency의 실측. 조사한 카메라 기반 문헌 대부분이 보고하지 않는다.

---

## 5. 부록: 관련 오픈소스 저장소 (논문 아님, README 기준)

Star 수와 커밋 수는 2026-11-25에 본 값이다. 검증된 평가 결과가 없는 개인/커뮤니티 프로젝트가 대부분이므로 참고 구현으로만 본다.

| 저장소 | 내용 | 카메라 | 로봇 | 라이선스 | 비고 |
|---|---|---|---|---|---|
| https://github.com/dexsuite/dex-retargeting | AnyTeleop에서 나온 hand retargeting 라이브러리(vector, position, DexPilot optimizer) | 예제에 hand pose detection 포함 | 로봇 손(dex-urdf) | MIT | 팔 motion generation은 포함 여부 불명 |
| https://github.com/agilexrobotics/AgileX-College (AgileX 공식 데모, 2025-09-10 Open Robotics Discourse 게시) | MediaPipe 손 추적으로 PiPER end-effector 구동 | Orbbec Petrel(640×400, 30 fps) 또는 RealSense D435 | PiPER 1대 | 미확인 | **위치(x, y, z)만 제어**, roll/pitch/yaw = 0, gripper = 0. ROS Noetic, `piper_msgs/PosCmd`를 `/pos_cmd`로 발행, Pinocchio 기반 IK(`piper_pinocchio.py`). 주먹을 3초 유지해 기준 frame 정의 |
| https://github.com/izhangfly/piper-hand-teleop | webcam 맨손으로 PiPER 구동 | UVC RGB webcam(depth 없음, 손바닥 실제 크기 대 픽셀 크기로 metric depth 추정) | PiPER 1대 | GPL-3.0(동봉 pose 모델은 AGPL-3.0) | YOLO26n-pose + MediaPipe. **roll-only**, 3D pinch → grip. Clutch(anchor 기준 상대 운동), 손 미검출 300 ms 시 hold 후 re-anchor, 5 cm 또는 20° 초과 jump 프레임 폐기(3연속 시 hold), workspace box. Servo 20 Hz. piper_sdk 기반 driver, CAN `can0` 1 Mbit/s. One Euro filter 사용 표기. 커밋 8개, star 0 |
| https://github.com/bthwthw/vision-based-robot-teleoperation | D435 + MediaPipe + cuRobo로 6-DoF 팔 + 평행 그리퍼 | RealSense D435 | 명시 없음(asset 폴더명은 ABB IRB 1200 계열) | MIT | MediaPipe의 상대 Z는 버리고 정렬 depth로 deprojection. TCP를 중지 MCP(P9)에 anchor. 1 Euro filter. 엄지(P4)–검지(P8) 3D 거리로 그리퍼. 정량 평가 없음, star 0 |
| https://github.com/RalphFH/AnyTeleop | AnyTeleop을 개선했다는 제3자 구현 | RGB 1대 | floating hand, ManiSkill의 arm + hand | MIT | WiLoR-mini 수정판 + dex-retargeting. Wrist pose 방법 설명 없음, 속도 수치 없음. 공식 저장소 아님 |
| https://github.com/Joeclinton1/hand-teleop | webcam → 로봇 관절 위치(LeRobot용) | webcam | LeRobot 계열 | Apache-2.0 | WiLoR backend(CUDA 필요)만 완전 동작, MediaPipe backend는 실험적. Kalman smoothing. star 52 |
| https://github.com/xdongmiao/pico-piper-teleop | PICO VR로 **dual PiPER** teleoperation + LeRobot 데이터 수집 | (VR 입력) | PiPER 2대 | Apache-2.0(pyAgxArm은 LGPL-3.0-only) | ROS 2 Humble, `agx_arm_ros`, pyAgxArm, XRoboToolkit PC Service 필요. 기록 30 Hz. 사상/IK 세부는 README에 없음. star 3 |
| https://github.com/EESC-LabRoM/MoveitServoing (branch spot_teleop) | 3.6절 논문 코드 | RealSense D435i | Spot arm | 미확인 | |

PiPER 관련으로 이번 조사에서 페이지로 확인한 사실은 다음뿐이다: piper_sdk 기반 driver가 CAN(`can0`, 1 Mbit/s, USB-CAN 어댑터)으로 통신한다(piper-hand-teleop README). AgileX 공식 데모는 Pinocchio 기반 IK와 `PosCmd` 토픽을 쓴다. Open TeleDex는 Piper driver가 velocity 또는 joint-position 명령을 받는다고 적었다. PiPER의 제어 모드별 최대 명령 주기, 반복 정밀도 등 사양은 이번 범위에서 확인하지 않았다.

---

## 6. 출판 상태 검증 요약

| 요청 시 주장 | 검증 결과 | 근거 |
|---|---|---|
| AnyTeleop — RSS 2023 | **확인** | roboticsproceedings.org rss19/p015 (DOI 10.15607/RSS.2023.XIX.015), arXiv comments |
| "Single RGB-D Camera Teleoperation…" — 정확한 서지 | Vuong, Qin, Guo, Wang, Su, Christensen, **arXiv:2106.14396 only** | arXiv abs에 venue 없음, 프로젝트 페이지에도 없음. DBLP는 조회 실패 |
| Bunny-VisionPro — IROS 2025 | **확인 못함** | arXiv v1만 존재, journal ref 없음. 저자 페이지 "arxiv, 2024". GitHub/프로젝트 BibTeX에 venue 없음. "in submission to IROS 2025"는 검색 스니펫으로만 봄 |
| Open-TeleVision — venue | **CoRL 2024 확인** (PMLR 270, pp. 2729–2749) | proceedings.mlr.press/v270/cheng25b.html |
| OAT — ICRA 2026 | **accepted 확인** (2026-01-31 accepted, In Press) | White Rose Research Online 기록과 PDF 표지. IEEE Xplore 최종 게재 기록은 미확인 |

---

## 7. 주요 출처 URL

- AnyTeleop: 로컬 PDF, https://arxiv.org/abs/2307.04577 , https://www.roboticsproceedings.org/rss19/p015.html , https://github.com/dexsuite/dex-retargeting
- Vuong et al.: https://arxiv.org/abs/2106.14396 , https://ar5iv.labs.arxiv.org/html/2106.14396 , https://sites.google.com/view/manipulation-teleop-with-rgbd
- Bunny-VisionPro: https://arxiv.org/abs/2407.03162 , https://arxiv.org/html/2407.03162v1 , https://dingry.github.io/projects/bunny_visionpro.html , https://dingry.github.io/ , https://github.com/Dingry/BunnyVisionPro
- Open-TeleVision: https://arxiv.org/html/2407.01512v2 , https://proceedings.mlr.press/v270/cheng25b.html , https://github.com/OpenTeleVision/TeleVision
- OAT: https://eprints.whiterose.ac.uk/id/eprint/238695/ (PDF 포함)
- DexPilot: https://arxiv.org/abs/1910.03135 , https://ar5iv.labs.arxiv.org/html/1910.03135
- Robotic Telekinesis: https://arxiv.org/abs/2202.10448 , https://ar5iv.labs.arxiv.org/html/2202.10448 , https://robotic-telekinesis.github.io/
- ACE: https://arxiv.org/html/2408.11805v1 , https://proceedings.mlr.press/v270/yang25d.html , https://github.com/ACETeleop/ACETeleop
- OPEN TEACH: https://arxiv.org/html/2403.07870v1 , https://proceedings.mlr.press/v270/iyer25a.html , https://github.com/aadhithya14/Open-Teach
- HATO: https://ar5iv.labs.arxiv.org/html/2404.16823
- XRoboToolkit: https://arxiv.org/html/2508.00097
- Open TeleDex: https://arxiv.org/html/2510.14771
- da Silva et al.: https://arxiv.org/abs/2508.14994 , https://arxiv.org/html/2508.14994v2
- ViHaTeleop: https://arxiv.org/abs/2608.16572 / DexTele: https://arxiv.org/abs/2607.05883 / TelePreview: https://arxiv.org/abs/2412.13548
- AgileX 공식 데모: https://discourse.openrobotics.org/t/agilex-piper-teleoperation-with-hand-gesture-recognition/49994
- 저장소: 5절 표의 URL

---

## 8. 검증하지 못한 사항

1. **Bunny-VisionPro의 IROS 2025 게재 여부.** IEEE Xplore/DBLP 기록을 찾지 못했다. 인용 시 arXiv preprint로 표기할 것.
2. **OAT의 최종 출판 정보**(IEEE Xplore DOI, 페이지)와 **공개 코드 저장소.** 논문은 open-source라고 쓰지만 URL이 없다. arXiv 판도 찾지 못했다.
3. **OAT Table I의 행/열 정렬.** PDF 텍스트 추출값을 그대로 옮겼고, 모듈 합과 Loop Time이 맞지 않는 열이 있다. OAT 수식의 노름 지수 표기도 추출 과정에서 일부 깨져 있었다.
4. **Vuong et al.의 peer-reviewed 판 존재 여부.** arXiv와 프로젝트 페이지에는 venue가 없다. DBLP는 봇 차단으로 조회하지 못했다. 사용한 카메라와 로봇의 모델명, 방향 사상의 전체 수식(supplementary)도 확인하지 못했다.
5. **DexPilot의 ICRA 2020 페이지 정보(pp. 9164–9170).** 검색 결과 스니펫(CMU RI 목록)에 근거하며 IEEE Xplore 기록을 직접 열지 않았다.
6. **AnyTeleop 전체 시스템(server, motion generation, Docker) 공개 여부.** 프로젝트 페이지 두 주소가 모두 접속되지 않았다(404, 무관 사이트). dex-retargeting만 확인.
7. **HATO의 workshop 판(ViTac 2024)과 코드 저장소/라이선스.** 검색 스니펫으로만 봤다.
8. **XRoboToolkit, Open TeleDex의 코드 저장소와 라이선스.** 논문 HTML에 없었다.
9. **Open-TeleVision 저장소에 실제 로봇용 IK 코드가 들어 있는지**, 학습 weight 공개 여부.
10. **AgileX-College, MoveitServoing 저장소의 라이선스**, 각 GitHub 저장소의 마지막 커밋 날짜.
11. **3.7절 세 논문(ViHaTeleop, DexTele, TelePreview)의 본문.** 초록만 확인했다.
12. **arXiv:2502.08452**(WiLoR + RGB-D로 그리퍼 teleoperation을 했다고 검색 요약에 나온 논문)는 초록에 해당 내용이 없어 본문을 확인하지 못했고, 본 문서에서 제외했다.
13. **PiPER를 카메라 기반 hand tracking으로 bimanual 구동한 peer-reviewed 논문**은 찾지 못했다. "없다"가 아니라 "이번 검색에서 발견하지 못했다"이다.
14. 웹 페이지 내용은 요약 도구를 거쳐 읽었으므로, AnyTeleop과 OAT를 제외한 논문의 수식 표기와 표의 세부 수치는 구현 전에 원문 대조가 필요하다.
