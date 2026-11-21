# C. 원격조작 보조(virtual fixture / shared control) 평가 방법론: 합성 조작자 vs 실제 인간, 기록된 인간 동작의 오프라인 재생

> 조사일: 2026-11-17. 표기 규칙: **[검증]** = 원문(arXiv HTML/PDF/ar5iv)을 직접 열어 확인함. **[스니펫]** = 검색 결과 요약/스니펫만 확인함(원문 미확인). **[미검증·기억]** = 이번 세션에서 웹으로 확인하지 못한 배경지식(인용 시 재확인 필요).
>
> 우리 주장(비교 기준): 깔때기(funnel) CBF virtual fixture(다리 삽입)가 스크립트형 폐루프 합성 조작자(비례 속도, 20 mm/s, 0.2 s 지연)로는 시뮬에서 30/30 성공, 그러나 마커리스 카메라 원격조작에서 기록한 실제 인간 도달 궤적 31개를 재생하면 ~27/60 성공(인간 종단 접근 속도 중앙값 58 mm/s, 피크 130–220 mm/s), 실패는 빠른 접근에 집중. 향후 인간 동작 분포(자체 로그 + IKEA-ASM 다리 "align/spin" 세그먼트 ~900+~1100)를 보조 기법 벤치마크로 쓰려 함.

## Q1. 원격조작/공유제어 논문은 보조 기법을 어떻게 평가하는가? 합성 조작자가 성능을 과대/과소 추정한다는 명시적 비교가 있는가?

### Takeaway
분야의 표준 관행은 "합성(스크립트/노이즈/지연) 조작자로 시뮬 평가 → 소규모(n≈4–16) 인간 실험으로 확인"의 2단 구성이며, 합성 조작자는 대부분 Reddy et al.(2018)의 Laggy/Noisy 같은 *최적 정책에 교란을 넣은* 모델이고 인간 데이터로 검증되지 않는다. 로보틱스 원격조작 분야에서 "같은 보조 기법에 대해 합성 조작자 vs 실제 인간 궤적의 성공률을 정량 대비하여 합성 조작자가 과대추정함"을 직접 보인 논문은 찾지 못했다. 가장 가까운 정량 증거는 인접 분야(인간-AI 협업 Overcooked, LLM 시뮬레이티드 유저, HCI 생체역학 유저 시뮬레이터)에 있다.

### Cited Findings
**(a) 공유자율(shared autonomy)의 합성 조작자 관행**
- **[검증]** Reddy, Dragan, Levine, "Shared Autonomy via Deep Reinforcement Learning," RSS 2018 (arXiv:1802.01744). Lunar Lander에서 합성 조종사 3종 정의: LaggyPilot(최적 정책이 이전 행동을 p=0.85로 반복), NoisyPilot(ε-greedy, ε=0.3), SensorPilot(착륙 지점 방향 측면 추력만, 중력 무시). 합성 결과(단독→협업 성공률): Laggy 0.150→0.287, Noisy 0.150→0.240, Sensor 0.000→0.060; 최적 조종사 단독 0.720. 인간 실험(n=12)은 성공 증가 F(1,11)=165.0, p<0.0001. 단, 인간 실험은 게임 난이도를 낮추고(다리 충돌 내성↑) α=0.6 고정 → 합성 vs 인간 수치를 직접 비교할 수 없음. 논문은 합성 조종사가 인간의 대리(proxy)라거나 과대/과소추정한다는 주장을 하지 않음 ("simulated pilots do not run out of patience" 정도의 정당화). — [ar5iv 1802.01744](https://ar5iv.labs.arxiv.org/html/1802.01744); [RSS 2018 proceedings](https://roboticsproceedings.org/rss14/p05.html)
- **[검증]** Sha, Wang, Huang, Loquercio, Li, "Efficient and Reliable Teleoperation through Real-to-Sim-to-Real Shared Autonomy," arXiv:2603.17016v2 (2026-03-20). 5분 미만의 실제 원격조작 데이터로 kNN 인간 대리(surrogate) 조종사를 만들고(EE 병진·회전·그리퍼 가중 거리, action chunking, 평활 국소 섭동), 이에 대해 잔차(residual) copilot을 RL로 학습. 평가 조종사로 kNN, BC, Expert, Laggy(p=0.8), Noisy(p=0.5)를 사용(각 1,000 시뮬 시행). 시뮬: kNN 평가 조종사에서 Residual Copilot 1.00/0.99/0.81(기어/페그/너트), Residual BC 0.86/0.46/0.02, No Copilot 0.87/0.85/0.16. Laggy에서 0.99/0.92/0.65, Noisy에서 0.96/0.92/0.69. GD Expert·GD BC는 "조종사 모델에 매우 민감". 실제 사용자 실험 n=16(초보 12, 숙련 4). **대리 모델을 실제 인간 행동과 직접 비교·검증하지 않음.** 저자가 명시한 한계: "데이터 수집 시 사용자 행동이 보조 하에서의 행동과 같다"는 가정, 조작자의 co-adaptation 미모델링. — [arXiv 2603.17016](https://arxiv.org/html/2603.17016v2)
  - 시사점: 평가 결과가 조종사 모델 선택에 따라 크게 달라진다는 것(예: Residual BC 너트 과제에서 kNN 0.02)은 "합성 조작자 선택이 결론을 좌우한다"는 우리 주장과 같은 방향의 증거이나, 인간 대비 과대추정을 직접 보인 것은 아님.
- **[스니펫]** Yoneda et al., "To the Noise and Back: Diffusion for Shared Autonomy," RSS 2023 (arXiv:2302.12244). 연속 제어 환경에서 다양한 (합성) 조종사로 평가, forward diffusion ratio로 사용자 행동으로부터의 편차 상한. 검색 스니펫상 인간 실험 여부는 확인 못함(원문에서 확인 필요). — [arXiv 2302.12244](https://arxiv.org/pdf/2302.12244)
- **[스니펫]** Costen et al., "Shared Autonomy Systems with Stochastic Operator Models," IJCAI 2022. 조작자 성능은 피로·숙련도 같은 관측되지 않은 요인에 좌우되며, 조작자 약점을 고려하지 않는 SA 시스템은 준최적 선택에 취약하다고 주장(확률적 조작자 모델 사용). — [IJCAI 2022](https://ijcai.org/proceedings/2022/640); [PDF](https://www.robots.ox.ac.uk/~nickh/papers/Costen22ijcai.pdf)
- **[스니펫]** "Human-Centered Shared Autonomy for Motor Planning, Learning, and Control Applications"(ARAS, ResearchGate): 시뮬에서 99.8% 성공(31 s), 23명 사용자 실험에서는 성공률 86%→92.8%로 향상 — 시뮬 성능과 실사용 성능의 격차 사례. 기계 성능 지표만으로는 공유자율 평가에 불충분하다고 기술. — [ResearchGate 392917958](https://www.researchgate.net/publication/392917958_Human-Centered_Shared_Autonomy_for_Motor_Planning_Learning_and_Control_Applications)
- **[스니펫]** Guler et al., "A Safety-Aware Shared Autonomy Framework with BarrierIK Using Control Barrier Functions," arXiv:2603.01705 (2026). IK 수준 CBF 안전 레이어, VR 원격조작 n=10 실험(인지 안전·신뢰↑). 더 큰 사용자 연구가 필요하며, 동적 CBF 제약을 위해 *속도 관측기(velocity observer)* 도입을 향후 과제로 언급 — 즉 고속 조작자 입력에 대한 CBF 거동은 미평가 상태. — [arXiv 2603.01705](https://arxiv.org/abs/2603.01705)
- **[스니펫]** Control-Barrier-Aided Teleoperation for MAV (arXiv:2403.04331): 안전 필터가 일관되게 안전 보장, 필터 없는 시행은 제약 위반. 조작자 속도 효과는 별도 분석되지 않음. — [arXiv 2403.04331](https://arxiv.org/abs/2403.04331)
- **[스니펫]** Virtual fixture 원형 연구(Rosenberg, 1990년대 DTIC 보고서): 페그 삽입 과제 + Fitts' law 패러다임으로 인간 피험자 평가, 시간지연 250 ms/450 ms에서 고정구 없을 때 성능 36%/44% 저하. 이후 VF 연구 다수가 Fitts' law 기반 인간 실험 관행을 따름(예: arXiv:1905.04428 "Comparing Alternate Modes of Teleoperation for Constrained Tasks"). — [DTIC ADA296363](https://apps.dtic.mil/sti/tr/pdf/ADA296363.pdf); [arXiv 1905.04428](https://arxiv.org/pdf/1905.04428)
- **[스니펫]** 최소 저크(minimum-jerk) 모델을 원격조작 입력 추정/예측의 정확한 기술자로 사용 (Smith, KTH 박사논문 "Input Estimation for Teleoperation"). — [KTH thesis PDF](https://www.csc.kth.se/~ccs/Publications/phd_thesis_smith.pdf)

**(b) 합성/대리 사용자 vs 실제 인간: 인접 분야의 명시적 비교 (가장 강한 선행 증거)**
- **[스니펫, 다수 출처 일치]** Carroll et al., "On the Utility of Learning about Humans for Human-AI Coordination," NeurIPS 2019 (arXiv:1910.05789). Overcooked에서 self-play 에이전트는 자기 자신과는 매우 잘하지만 인간 데이터로 BC 학습한 "proxy human"과 짝지으면 "drastically worse"; 사용자 실험에서도 유사 경향. 즉 *이상화된 파트너로 평가하면 실제 인간과의 성능을 과대추정*한다는 대표적 증거. — [arXiv 1910.05789](https://arxiv.org/pdf/1910.05789); [NeurIPS 2019](https://proceedings.nips.cc/paper_files/paper/2019/file/f5b1b89d98b7286673128a5fb112cb9a-Paper.pdf)
- **[스니펫]** Seshadri et al., "Lost in Simulation: LLM-Simulated Users are Unreliable Proxies for Human Users in Agentic Evaluations," arXiv:2601.17087 (2026-01). τ-Bench 소매 과제, 4개국 사용자 연구. 시뮬레이티드 사용자 LLM에 따라 에이전트 성공률이 최대 9%p 변동; 쉬운/중간 과제에서는 과대추정, 가장 어려운 과제에서는 과소추정(오차 방향이 난이도 의존). 시뮬레이션 단독 평가 불가, 인간 검증 필요 결론. — [arXiv 2601.17087](https://arxiv.org/html/2601.17087v1)
- **[스니펫]** Fischer et al., "SIM2VR: Towards Automated Biomechanical Testing in VR," UIST 2024 (arXiv:2404.17695, DOI 10.1145/3654777.3676452). 생체역학 시뮬레이티드 사용자를 실제 VR 앱과 폐루프로 연결해 학습, Whac-A-Mole에서 실제 플레이어와 적중률·노력 비교(2차 요약상 적중률 예측 일치). 단순 시운동 과제를 넘어서려면 인지모델·보상설계 발전 필요하다고 명시. — [research.fi](https://research.fi/en/results/publication/0689989824); [Aalto open access](https://aaltodoc.aalto.fi/items/46724ee6-5c94-4c10-9ce9-0d957a9e5bdd)

**(c) 배경 (미검증·기억)**
- **[미검증·기억]** Dragan & Srinivasa, "A policy-blending formalism for shared control," IJRR 2013; Javdani, Srinivasa, Bagnell, "Shared Autonomy via Hindsight Optimization," RSS 2015 (arXiv:1503.07619) / IJRR 2018 — 이들 핵심 공유자율 논문은 주로 인간 피험자 실험으로 평가하며, 사용자 모델은 목표 추론용(Boltzmann/MaxEnt noisy-rational)으로 쓰이지 평가용 합성 조작자로 검증되지는 않음. 인용 전 원문 확인 필요.

### Inferences
- 공유제어 분야에서 합성 조작자는 "최적 정책 + 교란(지연/잡음)" 형태가 표준이고, **속도 분포(빠른 접근, 오버슈트)를 인간 데이터에 맞춘 합성 조작자**는 드물다. 우리 스크립트 조작자(20 mm/s, 비례 제어)는 인간 중앙값(58 mm/s)의 약 1/3, 피크(130–220 mm/s)의 1/6–1/11 수준이므로, 과대추정은 "느린 이상화 조작자" 효과로 설명 가능하며 이는 Carroll 2019의 "이상화된 파트너 → 과대추정" 패턴과 구조적으로 같다.
- 로보틱스(특히 virtual fixture / CBF 삽입 보조)에서 "합성 30/30 vs 인간 궤적 ~45%"라는 정량 대비를 명시적으로 보고한 논문은 찾지 못했으므로, **이 정량 대비 + 실패가 고속 접근에 집중한다는 원인 분석**은 신규성 주장 여지가 있다. 다만 "합성 조작자가 과대추정한다"는 일반 명제 자체는 인접 분야에서 이미 알려져 있으므로 그 자체를 신규라 주장하면 안 된다.
- Lost in Simulation의 "오차 방향이 난이도에 따라 바뀜" 결과는 우리도 속도 구간별(느림/중간/빠름)로 합성 vs 인간 성공률을 층화 보고해야 설득력이 있음을 시사.

### Gaps
- Reddy 2018 인간 성공률은 그림에만 있어 수치 비교 불가(원문 Fig.3 확인 필요).
- Yoneda 2023의 인간 실험 유무, Javdani/Dragan 계열의 평가 세부는 이번 세션에서 원문 확인 못함.
- Inverse optimal control 기반 조작자 모델, Fitts/최소저크 합성 조작자를 *평가용으로* 쓰고 인간 대비 검증한 원격조작 논문은 검색에서 찾지 못함(존재하지 않는다는 증거는 아님; IEEE ToH/THRI 전문 검색 필요).
- 2024–2026 RL/LLM 기반 "simulated operator"로 원격조작 보조를 평가한 논문은 2603.17016 외 추가로 찾지 못함.

## Q2. 기록된 인간 동작 데이터셋(모션캡처, HOI4D/DexYCB/ARCTIC/IKEA-ASM/Assembly101/HOT3D 등)으로 원격조작 리타게팅·보조를 오프라인 벤치마크한 사례가 있는가?

### Takeaway
리타게팅(손/팔 자세 → 로봇) 쪽에서는 DexYCB·TACO 등 손-물체 데이터셋의 GT 궤적을 동일 입력으로 넣어 리타게팅 방법을 비교하는 오프라인 평가가 2025–2026년에 등장했고, TeleOpBench는 원격조작 *입력 장치/시스템*을 시뮬 중심으로 벤치마크한다. 그러나 **공유제어/virtual fixture 같은 "보조 기법"을 공개 인간 동작 데이터셋(특히 IKEA-ASM, Assembly101) 분포로 벤치마크한 사례는 찾지 못했다.** IKEA-ASM/Assembly101은 행동 인식·자세 추정용으로만 벤치마크되어 왔다.

### Cited Findings
- **[스니펫, 다수 출처]** Li et al., "TeleOpBench: A Simulator-Centric Benchmark for Dual-Arm Dexterous Teleoperation," arXiv:2505.12748 (v1 2025-05-19, v2 2025-09-15). 30개 과제 환경(픽앤플레이스, 도구 사용, 협업 조작), 4가지 입력 방식(MoCap, VR, 팔-손 외골격, 단안 비전 추적)을 공통 프로토콜·지표(성공률, 완료 시간)로 비교. 10개 홀드아웃 과제에서 시뮬-실기 성능 강한 상관 보고. 즉 *인간 조작자가 실제로 시뮬 안에서 조작*하는 human-in-the-loop 벤치마크이며, 기록된 인간 동작 데이터셋 재생 기반 보조 평가는 아님. — [arXiv 2505.12748](https://arxiv.org/abs/2505.12748); [프로젝트 페이지](https://gorgeous2002.github.io/TeleOpBench); [코드](https://github.com/cyjdlhy/TeleOpBench)
- **[스니펫]** C2Dex (arXiv:2608.07045, 2026): DexYCB와 TACO에서 DexPilot, AnyTeleop, GeoRT 리타게팅과 비교하며, 재구성 오차와 분리하기 위해 모든 방법에 동일한 GT 손-물체 궤적을 입력 — "기록된 인간 동작을 고정 입력으로 오프라인 재생해 리타게팅을 공정 비교"하는 방식의 직접 선례. — [arXiv 2608.07045](https://arxiv.org/html/2608.07045v1)
- **[스니펫]** DexTele (arXiv:2607.05883): 손 리타게팅 비교를 수어 데이터셋(Sign, CSL-Daily)으로 수행 — 공개 인간 동작 데이터셋을 리타게팅 오프라인 평가에 사용한 또 다른 사례. — [arXiv 2607.05883](https://arxiv.org/pdf/2607.05883)
- **[스니펫]** ARCTIC 기반 비교(ManipTrans, Obj-Dex 등)는 인간 손-물체 시연을 로봇 정책으로 전이해 시뮬/실기 성공률을 보고(리타게팅/모방 관점, 원격조작 보조 아님). — [arXiv 2611.05979](https://arxiv.org/html/2611.05979); ARCTIC 원논문 [arXiv 2204.13662](https://arxiv.org/html/2204.13662v3)
- **[스니펫]** Ben-Shabat et al., "The IKEA ASM Dataset," WACV 2021 (arXiv:2007.00394): 371개 조립 비디오, 3시점, 깊이·객체 분할·인체 자세, 33개 원자 행동; 벤치마크는 행동 인식/분할/자세 추정. 로봇 조립·원격조작 보조 평가 용도 사용 사례는 검색에서 미발견. — [CVF WACV 2021](https://openaccess.thecvf.com/content/WACV2021/html/Ben-Shabat_The_IKEA_ASM_Dataset_Understanding_People_Assembling_Furniture_Through_Actions_WACV_2021_paper.html)
- **[스니펫]** Sener et al., "Assembly101," CVPR 2022 (arXiv:2203.14712): 장난감 차량 분해·조립, 4321 시퀀스, 513시간, 8 고정 + 4 egocentric 시점; 벤치마크는 행동 인식/예측/분할/실수 탐지. — [arXiv 2203.14712](https://arxiv.org/pdf/2203.14712.pdf)
- **[스니펫]** Heo et al., "FurnitureBench," RSS 2023 (arXiv:2305.12821): IKEA 가구를 모사한 실세계 조립 벤치마크(테이블 다리 삽입·나사 체결 포함), 원격조작 시연 5100개/219.6시간, FurnitureSim 시뮬레이터 제공. 이 원격조작 시연 로그는 *다리 삽입 접근 동작의 인간(원격조작자) 분포* 출처로 쓸 수 있는 공개 자료 후보. — [arXiv 2305.12821](https://arxiv.org/pdf/2305.12821); [프로젝트](https://clvrai.github.io/furniture-bench)
- **[스니펫]** ARBot (arXiv:2602.06273, 2026): 인간 동작을 기록 후 로봇 팔로 재생, 재생 변동 약 3.91 mm로 인간 반복 시행보다 변동 감소("인간 운동 제어의 무작위성 제거") — 재생을 *반복성 확보* 수단으로 사용. — [arXiv 2602.06273](https://arxiv.org/abs/2602.06273)
- **[스니펫]** "Train Offline, Test Online" (arXiv:2306.00942): 원격조작 궤적 + 노이즈 재생으로 데이터 증강, 재생만으로는 원본과 너무 유사할 수 있다고 언급. — [arXiv 2306.00942](https://arxiv.org/pdf/2306.00942)
- **[스니펫]** Failure-Aware Bimanual Teleoperation via Conservative Value Guided Assistance (arXiv:2602.01092): 성공·실패를 모두 포함한 오프라인 인간 원격조작 에피소드 데이터셋으로 보조 정책 학습. — [arXiv 2602.01092](https://arxiv.org/pdf/2602.01092)

### Inferences
- "기록된 인간 동작 → 고정 입력 → 여러 방법 공정 비교"라는 패턴은 리타게팅(C2Dex)과 단일 운용자 명령 재생(2606.24629, Q3 참조)에 이미 존재하므로 **방법론적 틀 자체는 신규 아님**. 신규성은 (i) *보조/안전 필터(virtual fixture, CBF)* 를 (ii) *공개 인간 조립 비디오(IKEA-ASM 다리 align/spin)* 에서 추출한 *접근 속도·궤적 분포*로 스트레스 테스트한다는 조합에 있을 가능성이 높다.
- IKEA-ASM은 3인칭 RGB-D + 인체 자세(손목 수준)이며 손가락/부품 6D 자세 GT가 제한적이라, 다리 끝단의 접근 속도를 추출하려면 자체 추정 파이프라인이 필요 → 추출 오차가 벤치마크 신뢰성 리스크. 맨손 조립 동작은 원격조작 동작이 아니므로(지연·비전 추적 노이즈 없음) "원격조작 입력 분포"로 쓰려면 도메인 차이 논증이 필요.
- FurnitureBench 원격조작 시연은 실제 *원격조작자* 의 다리 삽입 접근 분포라 IKEA-ASM보다 도메인이 가깝다 — 비교/보강 데이터로 고려할 가치.

### Gaps
- HOI4D, DexYCB, HOT3D, Assembly101을 *보조 기법(shared control/VF)* 평가에 사용한 사례는 찾지 못함(검색 범위 한계일 수 있음).
- TeleOpBench 원문에서 기록 데이터 재생 모드 존재 여부는 미확인(2차 출처는 실시간 조작 벤치마크로 기술).
- IKEA-ASM에 손 키포인트/부품 6D 자세가 다리 세그먼트 수준에서 얼마나 정확한지는 이번 조사 범위 밖.

## Q3. 알려진 함정: 개루프 재생 vs 폐루프 인간 교정, 조작자 모델의 정당화·검증 방식

### Takeaway
기록 궤적 재생은 "입력 변동 제거·공정 비교"로 정당화되지만 조작자가 보조에 반응·적응하는 효과를 제거한다는 한계가 있고, 이 한계를 명시적으로 정량화한 원격조작 논문은 드물다. 최근 논문들(2603.17016)은 co-adaptation을 미해결 한계로 스스로 인정한다. 자율주행 분야의 개루프(log replay) vs 폐루프 평가 논쟁이 가장 잘 정리된 유사 사례다.

### Cited Findings
- **[검증]** Ibrahim, Elhajj, Asmar, El Hakim, "Human-Robot Shared Control for Humanized End-Effector Teleoperation," arXiv:2606.24629 (2026). 조이스틱 속도 명령을 타임스탬프와 함께 기록 → 직접 원격조작과 제안 공유제어 두 조건에서 동일 명령열 재생(조건당 3회 평균). 정당화: 인간 입력 변동 제거로 공정 비교, 재생이 "live teleoperation과 동일하게 동작". 개루프 한계·조작자 적응은 논의하지 않음, 인간 피험자 실험 없음(단일 운용자 입력). 결과: β가 −1/3에 근접한 패턴 8/10, 편차 평균 39.7% 감소, RMS 토크율 약 34% 개선. — [arXiv 2606.24629](https://arxiv.org/html/2606.24629)
  - 시사점: 보조 기법을 기록 명령 재생으로 평가하는 선례이지만, *재생으로 실패를 드러내고* 합성 조작자와 대비한 것은 아님.
- **[검증]** 2603.17016은 "데이터 수집 시 사용자 행동 = 보조 하 행동" 가정과 co-adaptation 미모델링을 주요 한계로 명시, 향후 온라인 대리 모델 갱신 제안. — [arXiv 2603.17016](https://arxiv.org/html/2603.17016v2)
- **[스니펫]** dexterous telemanipulation (arXiv:2408.00853): 인간 명령은 반복하기 어려워 정량 지표에는 스크립트 목표 궤적을 사용 — 재현성 vs 생태학적 타당성 트레이드오프의 반대편 선택. — [arXiv 2408.00853](https://arxiv.org/pdf/2408.00853)
- **[스니펫]** AURA (arXiv:2604.01659, 도시 내비게이션 공유자율): 폐루프 평가는 인간 개입의 무작위성 때문에 확장이 어려워 pseudo-simulation 파이프라인 사용. — [arXiv 2604.01659](https://arxiv.org/pdf/2604.01659)
- **[스니펫]** DriveE2E (arXiv:2509.23922): 개루프 로그 재생은 효율적·현실적이나 상호작용 없음; 폐루프는 상호작용을 포착하나 설계 어려움; 재생 에이전트는 ego에 반응하지 않는다는 한계 — 원격조작 재생 평가와 같은 구조의 문제. — [arXiv 2509.23922](https://arxiv.org/pdf/2509.23922)
- **[스니펫]** 운동제어 고전(IEEE TBME 2002, "Simulating closed- and open-loop voluntary movement"): 추적 중 피드백 제거 시 행동 변화는 단순한 폐루프→개루프 전환으로 설명되지 않음 — 조작자는 받는 피드백(=보조)에 따라 행동을 바꾼다는 근거. — [doi:10.1109/tbme.2002.804601](https://doi.org/10.1109/tbme.2002.804601)
- **[스니펫]** Lost in Simulation: 시뮬레이티드 사용자 선택에 따라 결과가 최대 9%p 변동, 인간 검증 필수 — 조작자 모델 검증 필요성의 일반 근거. — [arXiv 2601.17087](https://arxiv.org/html/2601.17087v1)
- **[스니펫]** SIM2VR: 시뮬레이티드 사용자를 실제 앱과 *폐루프로* 연결하고 실제 사용자 지표(적중률·노력)로 검증하는 것이 HCI에서 조작자 모델을 정당화하는 방식. — [research.fi](https://research.fi/en/results/publication/0689989824)

### Inferences
- 우리 재생 실험의 핵심 위협: **실제 인간은 virtual fixture의 저항/유도를 느끼면 감속·교정할 수 있다**(특히 햅틱/시각 피드백이 있다면). 따라서 27/60은 "보조가 인간의 고속 접근을 *교정 없이* 받았을 때의 하한"으로 해석되어야 하며, 실제 폐루프 성공률은 더 높을 수 있다. 반대로 마커리스 카메라 원격조작에서 조작자가 받는 힘 피드백이 없다면 교정 여지는 시각 지연에 제한되어 재생 결과가 상당히 현실적일 수도 있다 — 이 논점을 실험으로 분리해야 한다.
- 권장 보완(리스크 완화): (1) 인간 궤적의 속도 프로파일을 유지하되 fixture 출력에 반응하는 "반응형 재생"(예: 기록 궤적을 목표로 하되 비례 교정 + 측정된 인간 반응지연 ~0.2–0.3 s)을 중간 조건으로 추가; (2) 합성 조작자 속도를 인간 분포(중앙값 58, 피크 130–220 mm/s)로 스윕해 성공률-속도 곡선을 그려 "속도가 원인"임을 인과적으로 보이기; (3) 소규모 실제 폐루프 사용자 실험으로 재생 예측 검증(Lost in Simulation·SIM2VR식 검증 논리).
- 2603.17016의 kNN 대리 조종사는 "인간 데이터 기반 합성 조작자"의 최신 선례이므로, 우리 벤치마크가 단순 재생보다 진전된 기여를 주장하려면 kNN/BC 대리 조작자와의 비교가 리뷰어에게 요구될 가능성이 높다.

### Gaps
- 원격조작/VF 분야에서 "동일 과제에 대해 개루프 재생 성공률 vs 폐루프 실제 사용자 성공률"을 직접 비교한 논문은 찾지 못함.
- 인간 반응지연·교정 이득을 재생에 주입하는 "반응형 재생" 방법론의 표준 선례 미확인.

## Q4. 확립된 것 vs 열린 문제, 그리고 우리 주장의 리스크

### Takeaway
확립: (1) 이상화된 합성 파트너/사용자가 실제 인간 성능을 과대추정(또는 난이도 의존적으로 오추정)한다는 일반 명제(인접 분야), (2) 공유자율에서 Laggy/Noisy 합성 조종사 + 소규모 인간 실험이 표준, (3) 기록 입력 재생·GT 궤적 재사용을 통한 공정 비교 관행. 열린 문제: 원격조작 보조(VF/CBF)에서 합성 조작자 vs 인간 궤적의 정량 격차와 그 원인(속도 분포), 공개 인간 조립 동작 데이터를 보조 기법 스트레스 테스트로 쓰는 벤치마크, 개루프 재생의 타당성 검증.

### Cited Findings
- 확립 근거: Carroll 2019(이상화 파트너 과대추정) — [arXiv 1910.05789](https://arxiv.org/pdf/1910.05789); Lost in Simulation 2026(난이도 의존 오추정, 9%p 변동) — [arXiv 2601.17087](https://arxiv.org/html/2601.17087v1); Reddy 2018(Laggy/Noisy/Sensor 합성 조종사 관행) — [ar5iv 1802.01744](https://ar5iv.labs.arxiv.org/html/1802.01744); 2603.17016(조종사 모델 민감도, 인간 데이터 kNN 대리) — [arXiv 2603.17016](https://arxiv.org/html/2603.17016v2).
- 재생 기반 평가 선례: 2606.24629(기록 조이스틱 명령 재생으로 보조 기법 비교) — [arXiv 2606.24629](https://arxiv.org/html/2606.24629); C2Dex(GT 손 궤적 동일 입력으로 리타게팅 비교) — [arXiv 2608.07045](https://arxiv.org/html/2608.07045v1).
- 시스템 수준 원격조작 벤치마크 선례: TeleOpBench(시뮬-실기 상관 검증) — [arXiv 2505.12748](https://arxiv.org/abs/2505.12748).
- CBF 공유자율에서 고속 입력 대응은 향후 과제로 남아 있음(BarrierIK, 속도 관측기 언급) — [arXiv 2603.01705](https://arxiv.org/abs/2603.01705).
- 시뮬 대비 실사용 성능 격차 사례(ARAS 99.8% vs 사용자 92.8%) — [ResearchGate](https://www.researchgate.net/publication/392917958_Human-Centered_Shared_Autonomy_for_Motor_Planning_Learning_and_Control_Applications).

### Inferences
**신규성 판단(잠정)**
- 신규 가능성 높음: virtual fixture/CBF 삽입 보조에 대해 "스크립트 합성 조작자 30/30 vs 실제 인간 도달 궤적 재생 ~27/60"을 정량 대비하고, 실패를 *인간 접근 속도 분포(중앙값 58, 피크 130–220 mm/s)*에 귀속시킨 분석; 공개 인간 조립 비디오(IKEA-ASM 다리 세그먼트 ~2000개)에서 접근 동작 분포를 추출해 보조 기법 벤치마크로 쓰는 것.
- 신규 아님(주장 금지): "합성 사용자는 인간을 과대추정한다"는 일반 명제; "기록 입력 재생으로 공정 비교"라는 방법 자체; "인간 데이터 기반 대리 조작자"(2603.17016 kNN).

**리스크**
1. 허수아비(strawman) 비판: 20 mm/s·비례 제어 조작자는 인간 속도의 1/3 수준이라 "당연히 과대추정"으로 보일 수 있음 → 속도 스윕·Laggy/Noisy(Reddy식)·kNN 대리 등 *더 강한 합성 조작자*와 비교해야 함.
2. 개루프 재생 타당성: 실제 조작자는 fixture에 반응해 감속할 수 있음 → 27/60은 하한일 수 있음. 반응형 재생 또는 소규모 폐루프 사용자 실험으로 검증 필요.
3. 통계적 규모: 궤적 31개(60 시행)는 작음 → 신뢰구간(예: Wilson) 보고, 속도 구간별 층화.
4. 도메인 이동: IKEA-ASM은 맨손 실물 조립(원격조작 아님, 시각 지연·추적 잡음 없음) → 원격조작 입력 분포의 대리로 쓰려면 자체 로그와의 분포 비교(속도·저크·종단 오버슈트) 필요. 2D/3D 자세 추정 오차가 속도 추정에 전파되는 문제.
5. 대안 공개 데이터: FurnitureBench 원격조작 시연(5100개)이 도메인상 더 가까워 리뷰어가 왜 안 썼는지 물을 수 있음.
6. 마커리스 추적 잡음 자체가 "고속 피크"를 부풀렸을 가능성 → 필터링 전/후 속도 분포 보고 필요.

### Gaps
- IEEE ToH, THRI, T-RO, CHI의 VF 평가 문헌을 전수 조사하지 못함(도구 호출 한도); 특히 Fitts/최소저크 합성 조작자로 VF를 평가하고 인간과 비교한 논문의 부재는 "찾지 못함"이지 "없음"이 아님.
- Losey 계열(latent actions 등)의 평가 방식, Javdani 2018 IJRR의 평가 세부, HRI 사용자 시뮬레이터(예: 인간 모델 기반 assistive 환경) 관련 검증 연구는 이번 세션에서 확인하지 못함.
