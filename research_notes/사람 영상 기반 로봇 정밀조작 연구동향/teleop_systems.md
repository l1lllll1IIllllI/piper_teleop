# 비전 기반 손 추적 텔레오퍼레이션 및 저비용 시연 수집 시스템 (2019–2026)

> 작성 기준일: 2026-11-15. 표기 규칙: **[검증]** = 이번 세션에서 arXiv/학회 proceedings/프로젝트 페이지로 제목·저자·venue를 확인함. **[미재확인]** = 제목/ID는 연구자 기억에 근거하며 이번 세션에서 원문을 다시 열어 확인하지 못함(보고서 작성자는 인용 전에 확인 필요). 수치는 모두 원문(arXiv HTML) 추출값이며, 원문을 못 읽은 경우 명시함.
>
> 비교 대상(사용자 시스템): piper_teleop — RealSense 깊이 카메라 + MediaPipe hand/pose → IK → AgileX Piper 양팔, 100 Hz, 관절 속도 제한. 약점: 인간–로봇 대응(kinematics/손목 범위/관절 한계 차이), ~2 mm 삽입 같은 정밀 작업 불가.

## Q1. 비전 전용(카메라/헤드셋 손 추적) 텔레오퍼레이션 시스템 — 입력, 추적, 리타게팅, 지연, 평가

### Takeaway
카메라 기반 손 추적 텔레옵의 계보는 DexPilot(2020, 4대 RealSense) → Robotic Telekinesis(2022, 단일 RGB) → AnyTeleop(2023, 단일 RealSense + MediaPipe + 최적화 리타게팅 + CuRobo 충돌회피) → 헤드셋 기반(Holo-Dex, OPEN TEACH, Bunny-VisionPro, Open-TeleVision)으로 이동했다. 사용자 시스템(RealSense+MediaPipe+IK)은 구조적으로 AnyTeleop과 거의 동일한 2023년 수준이며, 2024년 이후 SOTA는 (a) VR 헤드셋 손 추적 + 몰입형 스테레오 피드백, (b) 안전/특이점/충돌 회피를 포함한 arm 제어, (c) 햅틱 피드백, (d) 하류 정책(ACT/DP/DP3) 성능으로 평가하는 방향이다. 어느 시스템도 mm급 삽입 정밀도를 카메라만으로 달성했다고 보고하지 않는다.

### Cited Findings

**DexPilot [검증]** — Handa et al., "DexPilot: Vision Based Teleoperation of Dexterous Robotic Hand-Arm System", ICRA 2020 (pp. 9164–9170), arXiv 1910.03135.
- 마커/글러브 없는 저비용 시스템으로 23 DoA(KUKA LBR iiwa7 + Allegro hand)를 맨손 관찰만으로 제어; 하드웨어는 Intel RealSense 깊이 카메라 4대 + NVIDIA GPU 2대, 딥러닝 + 비선형 최적화 사용 — [arXiv](https://arxiv.org/pdf/1910.03135); [ar5iv](https://ar5iv.labs.arxiv.org/html/1910.03135); [NVIDIA](https://research.nvidia.com/publication/2020-05_dexpilot-vision-based-teleoperation-dexterous-robotic-hand-arm-system)
- 촉각 피드백이 없음에도 인간 인지 덕분에 유효하다고 저자가 기술(즉, 촉각 부재를 한계로 인정) — [arXiv](https://arxiv.org/pdf/1910.03135)
- 리타게팅: 인간–로봇 손의 "functional similarity" 비용함수 최소화(이후 Telekinesis, AnyTeleop이 계승) — [Robotic Telekinesis RSS 페이지](https://roboticsproceedings.org/rss18/p023.html)

**Robotic Telekinesis [검증]** — Sivakumar, Shaw, Pathak, "Robotic Telekinesis: Learning a Robotic Hand Imitator by Watching Humans on YouTube", RSS 2022, arXiv 2202.10448, DOI 10.15607/RSS.2022.XVIII.023.
- 단일 비보정 RGB 카메라로 팔 장착 16-DoF Allegro hand를 실시간 제어; 인터넷(YouTube) 손 영상으로 학습해 인간 손 동작→로봇 손-팔 궤적 매핑; 단일 비보정 카메라 매핑은 "highly underconstrained"하며 부드럽고 자기충돌 없는 궤적이 필요하다고 명시 — [RSS proceedings](https://roboticsproceedings.org/rss18/p023.html); [arXiv](https://arxiv.org/pdf/2202.10448)
- 미숙련자도 다양한 조작 작업 수행 가능하다고 보고 — [RSS proceedings](https://roboticsproceedings.org/rss18/p023.html)
- 이후 10개 과제 "Telekinesis benchmark"가 AnyTeleop, Bunny-VisionPro의 표준 비교 프로토콜이 됨(아래).

**AnyTeleop [검증]** — Qin, Yang, Huang, Van Wyk, Su, Wang, Chao, Fox, "AnyTeleop: A General Vision-Based Dexterous Robot Arm-Hand Teleoperation System", RSS 2023, arXiv 2307.04577.
- 입력: 단일 RGB 또는 RGB-D, 또는 다중 카메라; 실로봇은 Intel RealSense 1대 — [arXiv HTML](https://arxiv.org/html/2307.04577v3)
- 추적: MediaPipe 21 keypoint; 손목 포즈는 RGB-D의 경우 depth+PnP, RGB-only는 FrankMocap식 weak-perspective scale 예측 — [arXiv HTML](https://arxiv.org/html/2307.04577v3)
- 리타게팅: 스케일된 인간 keypoint 벡터와 로봇 FK keypoint 벡터 간 제곱오차 + β‖q_t − q_{t−1}‖² 시간 평활 항, 관절 한계 제약(vector-based optimization) — [arXiv HTML](https://arxiv.org/html/2307.04577v3)
- 모션 생성: CuRobo(GPU 충돌회피 플래너), EE 포즈 25 Hz 입력 → 관절 궤적 120 Hz 생성 — [arXiv HTML](https://arxiv.org/html/2307.04577v3)
- 지연(데스크톱 RTX3090, mean±std ms): Hand pose RGB 26±5, RGB-D 27±5, fusion 1±0, retargeting 9±7, motion 8±3 (랩톱: 34/35/1/10/11). 손 포즈 설계 상한 25 Hz — [arXiv HTML](https://arxiv.org/html/2307.04577v3)
- 평가: 숙련 운영자 1명, 과제당 10회, XArm6+Allegro, Telekinesis 보고값과 비교 — 10과제 중 8개 우위, 2개 동률(예: Two Cup Stacking 0.7 vs 0.3, Cup Stack 0.9 vs 0.6) — [arXiv HTML](https://arxiv.org/html/2307.04577v3)
- 시뮬레이션 IL(SAPIEN, 3 seed×100 trial): Arm-hand Relocate 70.0% vs 기준선 40.3%, Open Door 79.7% vs 51.3% — [arXiv HTML](https://arxiv.org/html/2307.04577v3)
- 비용(금액) 미보고; ACE 논문 표에서는 AnyTeleop을 "~0.3k" USD로 분류 — [ACE arXiv HTML](https://arxiv.org/html/2408.11805v1)

**OPEN TEACH [검증: arXiv]** — Iyer, Peng, Dai, Guzey, Haldar, Chintala, Pinto, "OPEN TEACH: A Versatile Teleoperation System for Robotic Manipulation", arXiv 2403.07870 (2024; venue는 이번 세션 페이지에 명시 없음 — CoRL 2024 여부 [미재확인]).
- 입력: Meta Quest 3($499), 헤드셋 내장 손 포즈 추정(보정 불필요), 최대 90 Hz 스트림; 로봇별 텔레옵 주기 Franka-Allegro 60 Hz, Bimanual xArm7 90 Hz, Stretch 5 Hz — [arXiv HTML](https://arxiv.org/html/2403.07870v1)
- 리타게팅: 손목 위치→EE 위치, 손목·검지/새끼 knuckle로 만든 palm frame→EE 자세, **스케일링 없음**; 손가락 관절각 직접 지령; 엄지는 2D perspective transform(Holo-Dex의 다중 zone 대비 jitter 감소); 핀치로 그리퍼 토글 — [arXiv HTML](https://arxiv.org/html/2403.07870v1)
- 사용자 연구: 신규 사용자 15명, 10분 연습 후 과제당 5회, Holo-Dex/AnyTeleop과는 flip cube·pinch grasp 2과제만 비교(타 시스템 arm 코드 비공개 때문). Pinch grasp 성공률: Holo-Dex 0, AnyTeleop 0.2, Open Teach 0.8 (중앙값 시간 17.49/18.94/18.72 s — 시간 차이는 사실상 없음). 신규 사용자는 전문가 성공률의 76%, 소요시간 2.25배 — [arXiv HTML](https://arxiv.org/html/2403.07870v1)
- 정책 학습: 10과제, 과제당 3–50 demo, 평균 성공 86% — [arXiv HTML](https://arxiv.org/html/2403.07870v1)
- 한계(저자 명시): 손가락 가림 시 추적 저하, 핀치 오판, **kinematics-unaware**(인간 손 DoF < 로봇), 소규모 사용자 연구 — [arXiv HTML](https://arxiv.org/html/2403.07870v1)

**Bunny-VisionPro [검증: arXiv]** — Ding et al.(HKU/UCSD), "Bunny-VisionPro: Real-Time Bimanual Dexterous Teleoperation for Imitation Learning", arXiv 2407.03162 (2024) — [arXiv](https://arxiv.org/abs/2407.03162); [프로젝트](https://dingry.github.io/projects/bunny_visionpro.html)
- 입력: Apple Vision Pro 손·손목 추적; 로봇: xArm-7 ×2 + 6-DoF Ability hand ×2, RealSense L515 ×2 — [arXiv HTML](https://arxiv.org/html/2407.03162v1)
- 리타게팅: 스케일된 fingertip keypoint 벡터 매칭 + 시간 평활 항, SQP로 온라인 최적화; 4절 링크(loop joint)를 차원 축소 최적화로 처리해 34.98 ms→3.43 ms(10.2배), 단일 CPU 코어 300 Hz — [arXiv HTML](https://arxiv.org/html/2407.03162v1)
- **안전 필터 성격의 arm 제어**: IK + 특이점 회피(manipulability, 최소 특이값 작을 때 활성) + 구(sphere) 모델 기반 자기충돌 회피를 단일 목적함수로; 지연 IK only 0.74 ms, +collision+singularity 15.93 ms, >60 Hz; 환경 충돌은 미처리 — [arXiv HTML](https://arxiv.org/html/2407.03162v1)
- 햅틱: ERM 진동모터(개당 $1.2), PWM 0.04 ms — [arXiv HTML](https://arxiv.org/html/2407.03162v1)
- Telekinesis 벤치마크(10과제×10회): 9/10 과제에서 동등 이상(예: Box rotation 9 vs AnyTeleop 6 vs Telekinesis 6). 자체 과제에서 AnyTeleop+(Vision Pro 입력으로 개조) 대비 성공률 +11%, 완료시간 −45% — [arXiv HTML](https://arxiv.org/html/2407.03162v1)
- 하류 IL(ACT, DP, DP3, 셀당 10회): AnyTeleop+ 대비 평균 +22% — [arXiv HTML](https://arxiv.org/html/2407.03162v1)
- 햅틱 사용자 연구: 비숙련 5명, 2과제, 과제당 5회, 지표 = 성공률/평균 완료시간; **통계 검정·NASA-TLX 미보고** — [arXiv HTML](https://arxiv.org/html/2407.03162v1)
- 한계: 손가락 자기가림 시 Vision Pro 추적 부정확 → jerky 명령; 가벼운 접촉은 햅틱으로 느끼기 어려움 — [arXiv HTML](https://arxiv.org/html/2407.03162v1)

**Open-TeleVision [검증: arXiv]** — Cheng, Li, Yang, Yang, Wang, "Open-TeleVision: Teleoperation with Immersive Active Visual Feedback", arXiv 2407.01512 (2024; CoRL 2024 게재 여부 [미재확인]) — [arXiv](https://arxiv.org/abs/2407.01512)
- Apple Vision Pro, 운영자 머리 움직임에 따른 능동 스테레오 시야; Unitree H1(다지 손), Fourier GR1(그리퍼); 전체 루프 60 Hz — [arXiv PDF](https://arxiv.org/pdf/2407.01512); [project PDF](https://robot-tv.github.io/resources/television.pdf)
- 4개 장기·정밀 과제(Can Sorting, **Can Insertion**, Folding, Unloading)로 IL 정책 학습·실배치 평가 — [arXiv](https://arxiv.org/abs/2407.01512)
- 종단 지연(ms) 수치는 이번 세션에서 확인 못함(아래 Gaps).

**ACE (비전 + 외골격 하이브리드, 비교용) [검증]** — Yang et al., "ACE: A Cross-Platform Visual-Exoskeletons System for Low-Cost Dexterous Teleoperation", CoRL 2024 (PMLR v270), arXiv 2408.11805 — [PMLR](https://proceedings.mlr.press/v270/yang25d.html); [project](https://ace-teleop.github.io)
- 손은 카메라(외골격 EE에 장착해 손 정면을 계속 촬영 → 가림 감소), 팔/손목은 외골격 FK; 비용 ~$0.6k — [arXiv HTML](https://arxiv.org/html/2408.11805v1)
- 정확도: FK 평균 오차 ~1 mm, 테이프 연장(20–40 cm) 시험 종합 오차 ~3 mm; 손 추적 ~27 Hz(고속 카메라로 100 Hz 가능하다고 언급), 지연 미보고 — [arXiv HTML](https://arxiv.org/html/2408.11805v1)
- 평가: 6명, **시뮬레이션 target-reaching**만 GELLO와 비교(Small/Small 성공 97.1% vs 47.6%; Medium/Medium에서는 GELLO가 더 빠름) — [arXiv HTML](https://arxiv.org/html/2408.11805v1)
- 비교표(비용): ALOHA 20k, Mobile-ALOHA 32k, GELLO 0.6k, AnyTeleop ~0.3k, DexCap 4k, ACE 0.6k (USD) — [arXiv HTML](https://arxiv.org/html/2408.11805v1)
- 손목 매핑: IK + control scale + workspace-center offset(즉 명시적 스케일링 사용); 한계: 양손을 모을 수 없음, 회전 동작 부담, "일부 동작이 덜 직관적" — [arXiv HTML](https://arxiv.org/html/2408.11805v1)

**휴머노이드 비전 텔레옵**
- HumanPlus [검증] — Fu, Zhao, Wu, Wetzstein, Finn, "HumanPlus: Humanoid Shadowing and Imitation from Humans", CoRL 2024 (PMLR v270), arXiv 2406.10454: **단일 RGB 카메라**로 신체·손 포즈 추정 → 33-DoF 휴머노이드 실시간 shadowing; 저수준 정책은 40시간 인간 모션 데이터로 sim RL; 40 demo로 HIT 정책 학습, 성공률 60–100% — [arXiv](https://arxiv.org/pdf/2406.10454); [PMLR](https://proceedings.mlr.press/v270/fu25a.html)
- TWIST는 HumanPlus가 카메라 기반 포즈 추정 때문에 "root position accuracy" 문제를 겪는다고 비판 — [TWIST arXiv](https://arxiv.org/html/2505.02833v1)
- OmniH2O [검증: 제목/내용; arXiv ID 상충] — "OmniH2O: Universal and Dexterous Human-to-Humanoid Whole-Body Teleoperation and Learning": 운동학적 포즈를 범용 인터페이스로, VR 헤드셋·음성·RGB 카메라 입력 지원 — [bohrium listing (arXiv 2410.21229로 표기)](https://bohrium.dp.tech/paper/arxiv/2410.21229). 연구자 기억으로는 arXiv 2406.08858, He et al., CoRL 2024 → **ID 상충, 확인 필요**.
- H2O(RGB 카메라만으로 실시간 전신 텔레옵) — He et al., IROS 2024, arXiv 2403.04436 [미재확인; TWIST 관련 검색 요약에서 "only an RGB camera"로 언급됨]
- TWIST [검증] — "TWIST: Teleoperated Whole-Body Imitation System", CoRL 2025, arXiv 2505.02833: Unitree G1, **OptiTrack 모캡**(비전 전용 아님) → 50 Hz 리타게팅, 단일 신경망 제어기; OmniH2O의 VR keypoint는 상체만 포착한다고 비판 — [arXiv HTML](https://arxiv.org/html/2505.02833v1); [project](https://xbpeng.github.io/projects/TWIST/index.html)
- TWIST2(모캡 없는 휴대형 휴머노이드 데이터 수집), arXiv 2511.02832 [검증: 제목만] — [fugumt listing](https://fugumt.com/fugumt/paper_check/2511.02832v1_enmode)

**기타(이번 세션 원문 미확인, 인용 전 확인 필요)**
- Holo-Dex (Arunachalam et al., ICRA 2023, arXiv 2210.06463, Quest 기반 MR 텔레옵) [미재확인] — OPEN TEACH의 비교 기준선으로 등장은 확인 — [OPEN TEACH arXiv HTML](https://arxiv.org/html/2403.07870v1)
- DIME (Arunachalam et al., "Dexterous Imitation Made Easy", ICRA 2023, arXiv 2203.13251, 단일 RGB 카메라) [미재확인]
- HATO (Lin et al., "Learning Visuotactile Skills with Two Multifingered Hands", arXiv 2404.16823 — Quest 컨트롤러 기반이라 비전 손추적 아님) [미재확인]
- VisionProTeleop (Park & Agrawal, Improbable-AI, GitHub "Improbable-AI/VisionProTeleop", Vision Pro 손추적 스트리밍 앱) [미재확인; GitHub release 링크 존재만 확인 — [mirror](https://gh.r-mj.com/Improbable-AI/VisionProTeleop/releases)]
- DexMV (Qin et al., ECCV 2022), "From One Hand to Multiple Hands" (Qin et al., RA-L 2022, dex-retargeting 원형) [미재확인]
- ARCap (Chen et al., 2024, AR 피드백 데이터 수집) [미재확인]

### Inferences
- 사용자 시스템(RealSense + MediaPipe + IK + 100 Hz)은 AnyTeleop의 단일 카메라 경로와 거의 동일한 파이프라인이다. 다만 MediaPipe 손 포즈 자체가 ~25–30 Hz(AnyTeleop 26 ms/프레임, 25 Hz 상한)이므로 100 Hz 제어 루프는 보간/필터링 루프이지 실제 측정 대역폭이 아니다 — 논문화 시 "명령 주파수"와 "추적 주파수"를 구분해 보고해야 리뷰어 지적을 피할 수 있다.
- AnyTeleop/Bunny는 Telekinesis 10과제 벤치마크를 재사용해 비교했다 → 사용자가 비교 실험을 설계할 때 동일 과제(또는 그 변형)를 쓰면 문헌과 직접 비교 가능.
- Bunny-VisionPro의 "IK + 특이점 회피 + 자기충돌 회피"는 사용자 시스템의 "관절 속도 제한"보다 한 단계 높은 안전 필터이며, 2024년 기준 사실상 기대 수준이다.
- 휴머노이드 계열(G1 목표와 관련)은 RGB 카메라(H2O/HumanPlus) → VR(OmniH2O, Open-TeleVision) → 모캡(TWIST) → 휴대형 무모캡(TWIST2)으로 이동 중이며, 카메라 기반의 root/깊이 오차가 명시적 약점으로 지목된다.

### Gaps
- Open-TeleVision의 종단 지연(ms), IK 스택 세부(Pinocchio/dex-retargeting 사용 여부)는 이번 세션에서 확인 못함.
- DexPilot의 정량 결과(과제 수, 성공률, 지연), Telekinesis의 지연은 원문 미열람.
- Holo-Dex, DIME, HATO, VisionProTeleop, H2O, OmniH2O의 세부 수치는 미확인(OmniH2O arXiv ID 상충 포함).

## Q2. 핸드헬드/웨어러블/리더-팔로워 시연 수집 시스템 (UMI, DexUMI, DexCap, AirExo-2, GELLO, ALOHA, DOGlove)

### Takeaway
2023–2025 저비용 데이터 수집의 주류는 "로봇과 운동학적으로 일치하는 물리적 인터페이스"(GELLO·ALOHA 리더암, AirExo 외골격, DexUMI 손 외골격, UMI 그리퍼)이며, 이는 사용자 시스템의 핵심 약점인 인간–로봇 대응 문제를 하드웨어로 제거하는 접근이다. 정밀 접촉 작업에서는 힘/햅틱 피드백(DOGlove, Bunny 햅틱)이 결정적이라는 보고가 늘고 있다.

### Cited Findings
**UMI [검증]** — Chi et al., "Universal Manipulation Interface: In-The-Wild Robot Teaching Without In-The-Wild Robots", RSS 2024, arXiv 2402.10329.
- GoPro가 유일한 센서; 155° fisheye + 사이드 미러(암묵적 스테레오); GoPro IMU + ORB-SLAM3 포크 기반 관성-시각 SLAM — [arXiv](https://arxiv.org/pdf/2402.10329); [arXiv HTML](https://arxiv.org/html/2402.10329v3)
- 비용: 3D 프린트 그리퍼 BoM $73 + GoPro/액세서리 $298; 780 g — [arXiv HTML](https://arxiv.org/html/2402.10329v3)
- **추적 정확도(MoCap 대비, 14과제)**: 위치 ATE 6.1 mm, 회전 3.5°; 양손 간 RPE 10.1 mm/0.8°; "1 cm, 4° 미만" — [arXiv HTML](https://arxiv.org/html/2402.10329v3)
- 처리량(15분 세션): cup arrangement에서 SpaceMouse 텔레옵 대비 3배 이상 빠르고 맨손 속도의 48%; dynamic tossing은 텔레옵 성공 demo 0개 — [arXiv HTML](https://arxiv.org/html/2402.10329v3)
- 지연 매칭 제거 시 tossing 87.5%→57.5%; fisheye 제거 시 cup arrangement 100%→55%; in-the-wild 1400 demo(3명, 12 인시)로 미지 환경 71.7% — [arXiv HTML](https://arxiv.org/html/2402.10329v3)

**DexUMI [검증: arXiv]** — Xu et al.(Stanford/Columbia 등), "DexUMI: Using Human Hand as the Universal Manipulation Interface for Dexterous Manipulation", arXiv 2505.21864 (2025; v3 2025-10-02; CoRL 2025 게재 여부 [미재확인]).
- 대상 로봇 손별로 하드웨어 최적화된 착용형 외골격(손끝 궤적 일치) + 영상에서 인간 손/외골격을 segmentation으로 제거 후 로봇 손 inpainting; Inspire(6-DoF 저구동), XHand(12-DoF)에서 평균 성공 86%; 소프트웨어 적응 제거 시 성능 저하; 착용자는 직접 접촉 피드백을 받지만 로봇으로 전달되진 않음 — [arXiv HTML](https://arxiv.org/html/2505.21864v3); [project](https://dex-umi.github.io)

**DexCap [검증]** — Wang, Shi, Wang, Zhang, Fei-Fei, Liu, "DexCap: Scalable and Portable Mocap Data Collection System for Dexterous Manipulation", RSS 2024, arXiv 2403.07788, DOI 10.15607/RSS.2024.XX.043.
- SLAM + 전자기장(EMF) 모캡 장갑 + 가슴 장착 카메라 랙 + 백팩(~40분); DexIL = IK + 포인트클라우드 IL, 선택적 human-in-the-loop 교정; 6과제, 텔레옵 대비 약 3배 빠른 수집 — [RSS proceedings](https://roboticsproceedings.org/rss20/p043.html); [project](https://dex-cap.github.io)
- 비용 ~$4k(ACE 비교표) — [ACE arXiv HTML](https://arxiv.org/html/2408.11805v1)

**AirExo-2 [검증]** — Fang et al., "AirExo-2: Scaling up Generalizable Robotic Imitation Learning with Low-Cost Exoskeletons", CoRL 2025 (PMLR v305, pp.198–220), arXiv 2503.03081: in-the-wild 외골격 데이터만으로 학습한 RISE-2가 텔레옵 데이터 학습 정책과 대등 — [PMLR](https://proceedings.mlr.press/v305/fang25a.html); [arXiv](https://arxiv.org/abs/2503.03081)
- AirExo(1세대, Fang et al., ICRA 2024, arXiv 2309.14975) [미재확인]

**GELLO [검증: arXiv]** — Wu et al.(Berkeley), "GELLO: A General, Low-Cost, and Intuitive Teleoperation Framework for Robot Manipulators", arXiv 2309.13037 (IROS 2024 게재 [미재확인]).
- 대상 팔과 동일 kinematic 구조의 3D 프린트 + 기성 서보 리더암; Franka/UR5/xArm 버전; ~$300 (SpaceMouse ~$150, Quest 2 ~$300) — [arXiv](https://arxiv.org/pdf/2309.13037); [arXiv HTML v2](https://arxiv.org/html/2309.13037v2)
- 사용자 연구: 텔레옵 경험 없는 12명, UR 양팔, 5과제 × 3장치(GELLO/Quest 2 컨트롤러/SpaceMouse) — 다른 저비용 장치보다 우수 — [arXiv HTML v2](https://arxiv.org/html/2309.13037v2). (ACE 표에서는 GELLO를 0.6k로 표기 — 양팔 기준 추정, 출처 간 차이 있음 — [ACE](https://arxiv.org/html/2408.11805v1))

**ALOHA / Mobile ALOHA** — ACE 비교표에서 ALOHA ~$20k, Mobile-ALOHA ~$32k, joint-matching 방식 — [ACE arXiv HTML](https://arxiv.org/html/2408.11805v1). 원 논문: Zhao et al., "Learning Fine-Grained Bimanual Manipulation with Low-Cost Hardware", RSS 2023, arXiv 2304.13705; Fu, Zhao, Finn, "Mobile ALOHA", CoRL 2024, arXiv 2401.02117 [둘 다 미재확인]. (참고: AgileX Piper는 자체 리더-팔로워 키트가 있어 ALOHA식 joint-matching 수집이 가능 — [미재확인])

**DOGlove [검증]** — Zhang, Hu, Yuan, Xu(Tsinghua), "DOGlove: Dexterous Manipulation with a Low-Cost Open-Source Haptic Force Feedback Glove", RSS 2025, arXiv 2502.07730.
- 21-DoF 모션 캡처, 케이블 구동 5-DoF 힘 피드백 + 손끝 LRA 5-DoF 햅틱, <$600, MIT 라이선스 공개 — [RSS proceedings](https://roboticsproceedings.org/rss21/p104.html); [arXiv HTML](https://arxiv.org/html/2502.07730v1); [GitHub](https://github.com/Mixik7/DOGlove)
- 햅틱 필요성 사용자 연구 포함; 요약 사이트는 "시각 없이 힘 피드백만으로도 과제 성공이 가능"하다고 보고(원문 수치 미확인) — [arXiv HTML](https://arxiv.org/html/2502.07730v1); [newx 요약](https://www.newx.sg/paper/detail/e199adea-f822-11f0-b84c-00163e10baa7)

### Inferences
- GELLO/ALOHA/AirExo/DexUMI는 모두 "운동학적 일치(joint-matching 또는 trajectory-matching)"로 리타게팅 문제를 회피한다. 사용자의 카메라 시스템이 이들과 경쟁하려면 "대응 문제를 소프트웨어로 해결"(예: 제약 기반 리타게팅 + 작업공간/손목 범위 자동 보정)하는 것이 기여점이 되어야 한다.
- UMI의 6.1 mm ATE는 "카메라 기반 6DoF 궤적 캡처"의 대표적 정량 한계치이며, 2 mm 삽입보다 3배 큰 오차다 → 정밀 삽입은 캡처 정확도만으로는 불가능하고 정책 측(폐루프 시각/힘)에서 해결해야 함을 시사.

### Gaps
- GELLO 사용자 연구의 과제별 성공률/시간 수치는 검색 결과에서 잘려 확인 못함.
- DOGlove 사용자 연구의 정량값, AirExo-2의 처리량(demos/hour) 수치 미확인.
- ALOHA 원문의 정밀 과제(배터리 삽입 등) 수치 미확인.

## Q3. 리타게팅 방식, 안전 필터, 가상 고정구(virtual fixture), 공유 자율성(shared autonomy)

### Takeaway
리타게팅은 (1) 손가락: keypoint 벡터 매칭 최적화 + 시간 평활 + 관절 한계(DexPilot→AnyTeleop→Bunny→ACE 공통), (2) 팔: 손목 포즈→EE IK(스케일 없음: OPEN TEACH / 스케일+오프셋: ACE), (3) 안전: CuRobo 충돌회피(AnyTeleop), 특이점·자기충돌 항 포함 IK(Bunny)로 수렴했다. **정밀 삽입을 위한 shared autonomy는 2025–2026년에 등장한 신생 주제**(SharedAssembly, FlashBack, Residual Copilot)이며, 대부분 VR 컨트롤러나 양방향(bilateral) 텔레옵 기반이고 카메라 손추적 + 저가 팔 조합에 적용된 사례는 찾지 못했다.

### Cited Findings
- AnyTeleop: 벡터 기반 최적화 리타게팅 + CuRobo 충돌회피 모션 생성 — [arXiv HTML](https://arxiv.org/html/2307.04577v3)
- Bunny-VisionPro: SQP 리타게팅, IK+특이점+자기충돌 단일 목적함수(환경 충돌은 미처리) — [arXiv HTML](https://arxiv.org/html/2407.03162v1)
- OPEN TEACH: 스케일링 없는 직접 포즈 매핑, "kinematics-unaware" 한계 인정, pause 기능으로 부분 보완(clutching) — [arXiv HTML](https://arxiv.org/html/2403.07870v1)
- ACE: IK + control scale + workspace-center offset — [arXiv HTML](https://arxiv.org/html/2408.11805v1)
- TWIST: 모캡→휴머노이드 리타게팅 50 Hz, 단일 RL 제어기 — [arXiv HTML](https://arxiv.org/html/2505.02833v1)
- **SharedAssembly** (arXiv 2503.12287, 2025): 양방향 텔레옵 + shared autonomy로 tight-clearance 조립/삽입, 미세 정렬은 로봇이 수행, 힘 기반 "wiggle" 동작으로 삽입 오차 보정; 4,551 demo 중 4,035 성공 데이터셋 공개 — [aitopics](https://aitopics.org/doc/arxivorg:E4C487A1); [arXiv PDF](https://arxiv.org/pdf/2503.12287) (세부 수치 원문 미확인)
- **FlashBack** (arXiv 2505.16892, 2025): consistency model 가속 shared autonomy, peg insertion 및 고정밀 충전기 플러그 삽입, 실험 demo는 VR 컨트롤러 숙련자 — [arXiv PDF](https://arxiv.org/pdf/2505.16892)
- **Residual Copilot** (Sha et al., arXiv 2603.17016, 2026-03): 5분 미만 실제 텔레옵 데이터로 kNN 인간 대리모델 → sim에서 model-free RL로 residual copilot 학습; nut threading, gear meshing, peg insertion; copilot 보조 텔레옵이 하류 IL용 더 좋은 demo를 생성 — [arXiv PDF](https://arxiv.org/pdf/2603.17016); [project](https://residual-copilot.github.io)
- (기억 기반, 미재확인) Yoneda et al., "To the Noise and Back: Diffusion for Shared Autonomy", RSS 2023; Dass et al., "PATO: Policy Assisted TeleOperation", 2022 — 인용 전 확인 필요.

### Inferences
- 사용자 시스템의 가장 유망한 상위권 기여 방향: "카메라 손추적(잡음 ~cm급) + 저가 팔 + **학습된 residual/shared-autonomy copilot 또는 가상 고정구**로 2 mm 삽입을 가능케 하고, 그 보조 demo가 하류 정책을 개선함을 보이는 것". Residual Copilot(2026)이 바로 이 프레임을 VR/일반 입력으로 보였으므로, 카메라 전용·저가 팔·휴머노이드 이전(G1)으로 확장하면 차별점이 된다.
- 대응(correspondence) 문제에는 Bunny식 제약 IK(특이점/충돌/관절 한계)를 piper의 손목 범위에 맞춘 null-space/QP 리타게팅으로 확장하고, ACE식 스케일·오프셋 및 clutch를 결합하는 것이 문헌상 표준 해법이다.

### Gaps
- 카메라 손추적 텔레옵에 virtual fixture(기하 제약 안내)를 결합한 2023–2026 논문은 이번 검색에서 찾지 못함(존재하지 않는다는 증거는 아님).
- SharedAssembly/FlashBack의 성공률·완료시간·사용자 수는 원문 미열람.

## Q4. 평가 프로토콜 (참가자 수, 과제, 시행, 지표, 통계)

### Takeaway
이 분야 시스템 논문의 사용자 연구는 **소규모(1–15명)이며 통계 검정·NASA-TLX를 거의 보고하지 않는다**. 주 지표는 과제 성공률(과제당 5–10회), 완료시간, 수집 처리량, 하류 IL 정책 성공률이다. 따라서 엄밀한 HRI식 평가(≥12–20명, within-subject, 통계 검정, NASA-TLX/SUS)는 그 자체로 차별화 요소가 될 수 있다.

### Cited Findings
| 시스템 | 참가자 | 과제/시행 | 지표 | 기준선 | 통계/TLX |
|---|---|---|---|---|---|
| AnyTeleop | 숙련 1명(handover 2명) | 실로봇 10과제×10회; sim 3 seed×100 | 성공률, IL 성공률 | Telekinesis 보고값, sim baseline | 미보고 — [src](https://arxiv.org/html/2307.04577v3) |
| OPEN TEACH | 신규 15명 + 전문가 | 과제당 5회, 평균 3과제/인 | 성공률, 중앙값 시간 | Holo-Dex, AnyTeleop(2과제만) | 미보고 — [src](https://arxiv.org/html/2403.07870v1) |
| Bunny-VisionPro | 햅틱 연구 5명 | 벤치마크 10과제×10, 햅틱 2과제×5 | 성공률, 시간, EpLen, IL 성공률 | Telekinesis, AnyTeleop+ | 미보고 — [src](https://arxiv.org/html/2407.03162v1) |
| ACE | 6명 | sim target-reaching 4조건 | reach time, 속도, effective ratio, 성공 | GELLO | 미보고 — [src](https://arxiv.org/html/2408.11805v1) |
| GELLO | 무경험 12명 | 5과제×3장치(UR 양팔) | 성공률, 효율 | SpaceMouse, Quest 2 | 미확인 — [src](https://arxiv.org/html/2309.13037v2) |
| UMI | 1–3 시연자 | 15분 세션 처리량; 정책 20–120회 | demo 수/시간, 정책 성공률, SLAM ATE | SpaceMouse 텔레옵, 맨손 | 해당없음 — [src](https://arxiv.org/html/2402.10329v3) |
| DexCap | — | 6과제 | 수집 속도(텔레옵 대비 ~3배), 정책 성공 | 텔레옵 | 미확인 — [src](https://roboticsproceedings.org/rss20/p043.html) |
| HumanPlus | — | 6+ 과제, 40 demo | 정책 성공 60–100% | — | 미확인 — [src](https://arxiv.org/pdf/2406.10454) |

- 참고: OPEN TEACH는 pinch grasp 시간이 "유의하게 감소"했다고 서술하지만 신규 사용자 중앙값은 18.72 s vs AnyTeleop 18.94 s로 거의 같다 — 통계 없는 주장 사례 — [arXiv HTML](https://arxiv.org/html/2403.07870v1)

### Inferences
- 사용자의 piper_teleop 평가 설계 권장(문헌 관행 기반): Telekinesis 10과제 또는 그 부분집합 + 정밀 삽입 과제(clearance 단계별: 5/2/1 mm), 기준선 = Piper 리더-팔로워(joint-matching), SpaceMouse/VR, AnyTeleop식 dex-retargeting; 지표 = 성공률, 완료시간, demos/hour, 하류 ACT/DP 성공률, NASA-TLX + 통계 검정(≥12명). 이 조합은 위 시스템 중 어느 것도 완전히 갖추지 않았다.

### Gaps
- GELLO/DexCap/DOGlove의 통계 검정 사용 여부 원문 미확인. NASA-TLX 사용 논문은 이번 세션에서 하나도 확인 못함.

## Q5. 카메라 전용 텔레옵의 정량적 정밀도 한계 (추적 mm, 지연 ms)

### Takeaway
확인된 정량값: 카메라 손포즈 추정 ~26–35 ms/프레임(≤25 Hz, AnyTeleop), Vision Pro 손추적 photon-to-tracking 지연 ~128 ms 추정(visionOS 2 이전; 90 Hz 갱신으로 최대 ~22 ms 개선), Quest 3 ~70 ms; 카메라 기반 6DoF 궤적 캡처 ATE 6.1 mm(UMI SLAM); 비전+FK 하이브리드 종단 오차 ~3 mm(ACE). **MediaPipe 3D 손 랜드마크의 mm 단위 mocap 대비 정확도를 보고한 1차 연구는 찾지 못했다**(Google 자체 평가는 cm 단위). 따라서 순수 카메라 손추적으로 2 mm 삽입 정밀도는 문헌상 근거가 없다.

### Cited Findings
- AnyTeleop 손 포즈 26±5 ms(RGB), 27±5 ms(RGB-D), 25 Hz 상한; 전 모듈 합 ~45 ms(데스크톱) — [arXiv HTML](https://arxiv.org/html/2307.04577v3)
- Vision Pro 손추적 지연 127.7 ms 추정(30 FPS 영상 기반), Quest 3 ~70 ms; RoadtoVR는 두 헤드셋의 추적 **정확도** 측정치는 없다고 명시 — [RoadtoVR](https://www.roadtovr.com/apple-vision-pro-meta-quest-3-hand-tracking-latency-comparison/)
- visionOS 2: 손추적 보고율 30→90 Hz, 최선의 경우 최대 22 ms 지연 감소; 예측 옵션은 체감 지연만 줄임 — [RoadtoVR](https://roadtovr.com/visionos-2-hand-tracking-latency-prediction/)
- Bunny-VisionPro / OPEN TEACH 모두 손가락 가림 시 추적 오류를 주요 한계로 보고 — [Bunny](https://arxiv.org/html/2407.03162v1); [OPEN TEACH](https://arxiv.org/html/2403.07870v1)
- UMI SLAM: 6.1 mm / 3.5° ATE, 양손 상대 10.1 mm — [arXiv HTML](https://arxiv.org/html/2402.10329v3)
- ACE: FK ~1 mm, 종단 ~3 mm, 손추적 27 Hz — [arXiv HTML](https://arxiv.org/html/2408.11805v1)
- Open-TeleVision 루프 60 Hz; OPEN TEACH 손 포즈 최대 90 Hz — [Open-TeleVision](https://arxiv.org/pdf/2407.01512); [OPEN TEACH](https://arxiv.org/html/2403.07870v1)
- MediaPipe: Google의 3D 손 모델 평가는 3D 유클리드 MAE를 cm 단위로 보고(실측 mocap이 아닌 모델 피팅 GT) — [TensorFlow blog](https://blog.tensorflow.org/2021/11/3D-handpose.html); Vicon 대비 MediaPipe·Leap Motion 2 관절각 비교 연구는 "일부 응용에는 허용 불가 수준의 오차"라고 결론(mm 수치는 스니펫에 없음) — [PMC12473350](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC12473350/); 엄지 각도 −2.13±2.81° — [UTB record](https://vufind-test.katalog.k.utb.cz/SummonRecord/FETCH-LOGICAL-c2753-8c40ad2d4c6143ce94e1d3a01283a956bc8bbc4e6c9ba7f3bd150cfb7391a7c83); MediaPipe 기반 3D 재구성 석사논문은 평균 >10 cm 오차(설정이 다르므로 주의) — [Padua thesis](https://thesis.unipd.it/retrieve/43abaa8a-055c-4c44-930b-b1438effd684/Trapanotto_Martino.pdf)
- 미검증 주의: 한 튜토리얼 사이트의 Vision Pro "sub-millimeter fingertip accuracy, 11 ms" 주장은 1차 출처 없음 → 인용 금지 — [markaicode](https://www.markaicode.com/vision-pro-humanoid-robot-teleoperation/)

### Inferences
- 사용자 시스템의 손목 위치 오차는 MediaPipe 2D + RealSense depth 조합상 수 mm–cm급일 가능성이 높고(직접 측정 필요), ~25–30 Hz 측정 + 인간 손떨림을 고려하면 2 mm 삽입은 순수 위치 매핑으로는 원리적으로 어렵다. 해법은 (i) 모션 스케일링/정밀 모드(clutch + 축소 이득), (ii) 가상 고정구/삽입축 구속, (iii) 학습된 residual copilot, (iv) 힘 기반 compliance(SharedAssembly의 wiggle) 중 하나 이상이다.
- 사용자가 자기 시스템의 손추적 정확도를 mocap(또는 로봇 EE를 GT로) 대비 mm 단위로 직접 측정해 보고하면, 문헌상 공백(MediaPipe mm 정확도)을 메우는 부수적 기여가 된다.

### Gaps
- MediaPipe/RealSense 결합 손목 위치의 mm 단위 정확도 1차 연구 없음(검색 범위 내).
- Vision Pro/Quest 손추적 정확도(mm)의 동료심사 측정치 없음.
- 텔레옵 시스템들의 종단(photon-to-motion) 지연 측정치는 AnyTeleop 모듈별 값 외에는 확인 못함.

## Q6. 공백(Gap): 카메라 전용 + 저가 팔 + 정밀 접촉 작업 — 상위권 기여 요건

### Takeaway
검토한 시스템 중 "카메라 전용 손추적 + ~$수천 저가 6-DoF 팔 + 2 mm급 삽입"을 정량 시연한 사례는 없다. 정밀 삽입을 다룬 연구(SharedAssembly, FlashBack, Residual Copilot)는 bilateral/VR 입력과 shared autonomy에 의존하고, 카메라 시스템(AnyTeleop, OPEN TEACH, Bunny)은 픽앤플레이스·쌓기 수준 과제로 평가된다. Open-TeleVision의 Can Insertion이 가장 가까운 "삽입" 과제지만 공차는 확인하지 못했다.

### Cited Findings
- 카메라/헤드셋 시스템의 평가 과제는 Pickup, Cup Stack, Pour, Open Drawer 등(공차 mm 언급 없음) — [AnyTeleop](https://arxiv.org/html/2307.04577v3); [Bunny](https://arxiv.org/html/2407.03162v1); [OPEN TEACH](https://arxiv.org/html/2403.07870v1)
- 정밀 삽입은 shared autonomy 계열에서 다뤄짐(peg insertion, 충전기 플러그, nut threading, gear meshing, tight-clearance assembly) — [FlashBack](https://arxiv.org/pdf/2505.16892); [Residual Copilot](https://arxiv.org/pdf/2603.17016); [SharedAssembly](https://aitopics.org/doc/arxivorg:E4C487A1)
- 카메라 캡처 정확도의 대표 한계: UMI 6.1 mm, ACE ~3 mm — [UMI](https://arxiv.org/html/2402.10329v3); [ACE](https://arxiv.org/html/2408.11805v1)
- 햅틱/힘 피드백이 정밀·접촉 작업에서 중요하다는 근거: DOGlove 사용자 연구, Bunny 햅틱 연구(9/10 비교에서 유지·개선), DexPilot의 촉각 부재 한계 언급 — [DOGlove](https://roboticsproceedings.org/rss21/p104.html); [Bunny](https://arxiv.org/html/2407.03162v1); [DexPilot](https://arxiv.org/pdf/1910.03135)

### Inferences
- **piper_teleop의 현재 위치**: 파이프라인은 AnyTeleop(RSS 2023) 수준; 차이는 (−) 충돌/특이점 회피 없음(관절 속도 제한만), 몰입형 피드백·햅틱 없음, 대응 문제 미해결; (+) 저비용 양팔 Piper, 100 Hz 명령 루프, 오픈소스.
- **상위권(RSS/CoRL/ICRA) 기여 요건 후보**:
  1. 대응 문제의 원리적 해법: Piper 손목/관절 한계를 고려한 제약 QP 리타게팅(+특이점/충돌 항, Bunny 수준 이상) + 적응형 작업공간 스케일링, 휴머노이드(G1)까지 동일 프레임워크로 이전 가능함을 시연.
  2. 정밀도 해법: 카메라 잡음 하에서 2 mm 삽입을 가능케 하는 shared autonomy/residual copilot 또는 가상 고정구 — Residual Copilot(2026)과의 차별점은 "카메라 전용 입력 + 저가 팔 + 정량 공차 스윕".
  3. 정량 특성화: 손추적 정확도(mm)·종단 지연(ms)을 mocap 기준으로 측정(문헌 공백).
  4. 엄밀한 평가: ≥12명 within-subject, Telekinesis 벤치마크 일부 + 공차별 삽입, 기준선(Piper 리더-팔로워, AnyTeleop식 리타게팅, VR), NASA-TLX + 통계 검정, demos/hour, 하류 IL 성공률.
- 이 중 2와 4의 결합이 가장 뚜렷한 공백으로 보인다(단, 2026년 하반기 최신 논문은 검색 범위 밖일 수 있음).

### Gaps
- 2026년 하반기(7–11월) 발표 논문은 검색 범위에서 충분히 포착되지 않았을 수 있음.
- Piper 기반 카메라 텔레옵 선행연구 존재 여부는 이번 세션에서 검색하지 않음.
- Open-TeleVision Can Insertion의 공차 미확인.
