# 최근접 경쟁 논문 검증 노트 (Closest Competitors — Verified)

작성일: 2026-11-15. 대상 연구 주장: (a) 손추적 텔레옵 + tracking-error-aware 이산시간 CBF-QP funnel virtual fixture(오차 예산: servo+slip+hole-pose+tracking ≤ clearance), (b) joint-space CBF deadlock 회피용 task-space pre-projection + closed-form capture 조건, (c) human–filter deadlock(신중한 조작자와 필터가 서로 기다림), (d) assisted demo로 정책 학습 + 배포 시 동일 저수준 스택, (e) 사람 영상 → 임의 embodiment (소량 로봇 데이터, neural Lyapunov 가능성).

표기: [확인] = 원문(arXiv abs/HTML, 출판사/Crossref/EuropePMC 메타데이터, 프로젝트 페이지)에서 직접 확인. [미확인] = 열람 실패 또는 근거 없음.

---

## Q1. CBF/virtual fixture 기반 텔레옵·안전필터 논문 (#1, #6, #7, #8, #9 + 추가 발견 2편)은 (a)(b)(c)와 얼마나 겹치는가?

### Takeaway
CBF로 텔레옵 입력을 필터링하는 계열(Bloom 2026 TOH, Sato&Wada, BarrierIK ICRA 2026)은 이미 존재하므로 "CBF 기반 virtual fixture" 자체는 신규성이 아니다. 그러나 확인한 논문 중 (i) 카메라 손추적 입력, (ii) mm급 삽입용 funnel 형상 + 추적오차/슬립/hole-pose 오차 예산으로 실제 tool tip을 인증하는 tightening, (iii) task-space pre-projection + capture 조건, (iv) human–filter deadlock 현상 명명을 다룬 논문은 없다.

### Cited Findings

**#1 Bloom, Hirsch, Herbert, Morimoto — "Haptic Virtual Fixtures for Telemanipulation Using Control Barrier Functions"** [확인]
- 저자 Robert Bloom, Dylan Hirsch, Sylvia Herbert, Tania K. Morimoto (모두 UC San Diego MAE). IEEE Transactions on Haptics, vol. 19, no. 1, pp. 119–135, 2026년 1월. DOI 10.1109/TOH.2026.3655615, PMID 41553885, IEEE Xplore 문서 11359073 — [Crossref](https://api.crossref.org/works/10.1109/TOH.2026.3655615); [EuropePMC](https://www.ebi.ac.uk/europepmc/webservices/rest/search?query=EXT_ID:41553885&resultType=core&format=json); [DOI](https://doi.org/10.1109/TOH.2026.3655615)
- arXiv 버전: Semantic Scholar 외부 ID에 arXiv ID 없음(DBLP journals/toh/BloomHHM26만 존재), 제목 검색으로도 arXiv 미발견 — [Semantic Scholar API](https://api.semanticscholar.org/graph/v1/paper/DOI:10.1109/TOH.2026.3655615?fields=title,abstract,authors,venue,year,externalIds,tldr)
- 방법 요약: 모바일 매니퓰레이터 텔레옵에서 깊이 지각·상황인식 부족 문제를 virtual fixture로 보완하되 pHRI 안전을 위해 CBF로 VF 구조를 설계. 제약에 접근하기 전까지 user-robot tracking을 유지하고, 제약으로의 overshoot를 방지. 이론·실험 분석으로 "tracking control gain 대 safety decay rate의 비"가 CBF 필터 및 CBF 기반 힘 피드백의 활성 시점을 결정함을 보임. 모바일 매니퓰레이터에서 모의 온도 스캐닝(temperature scanning) 과제로 사용자 연구 — [EuropePMC 초록](https://www.ebi.ac.uk/europepmc/webservices/rest/search?query=EXT_ID:41553885&resultType=core&format=json)
- 초록에 참가자 수, 햅틱 디바이스명, 삽입/공차 수치 없음(구독 전용, 본문 미열람) — 같은 출처
- 겹침/차이: (a)와 "CBF = haptic VF, tracking 동역학과 CBF decay의 상호작용 분석"이 가장 가까운 선행. 단, 이 논문은 tracking gain–decay rate 비로 활성화 타이밍을 분석하는 것이지, 추적오차를 안전집합 축소(tightening)로 넣어 실제 tip을 인증하는 구조인지는 [미확인](본문 미열람). 삽입·funnel·hole axis·손추적은 초록에 없음. (b)(c)(d)(e)와 무관.
- 인용 사례: 웹검색 요약상 "2026년 arXiv 논문 하나"가 이 논문을 19(1):119-135로 인용한다고 나왔으나 어느 논문인지 특정하지 못함. BarrierIK(2603.01705) HTML을 직접 확인한 결과 Bloom 인용은 없었음 — [BarrierIK HTML](https://arxiv.org/html/2603.01705v1) (인용 논문 [미확인])

**#6 Sato & Wada — arXiv 2511.19869** [확인]
- 제목: "Human-Centered Cooperative Control Coupling Autonomous and Haptic Shared Control via Control Barrier Function". 저자 Eito Sato, Takahiro Wada. 2025-11-25 제출, venue 표기 없음 — [arXiv](https://arxiv.org/abs/2511.19869)
- 방법: joystick 독립 자율제어기와 haptic shared control(HSC)을 결합. 조작자가 실시간으로 정의한 안전영역 안에서는 CBF가 조이스틱 입력을 무시(자율이 담당)하고, 밖에서는 HSC가 작동. 가상환경 내 텔레옵 수중로봇 pilot 실험에서 기존 HSC 대비 정확도 향상·작업시간 감소 — [arXiv](https://arxiv.org/abs/2511.19869)
- 겹침/차이: "CBF로 사람-자율 권한 배분"이라는 점에서 (a)(c)와 개념적으로 인접. 그러나 수중로봇·조이스틱·pilot 실험이며 정밀삽입, 오차 예산, deadlock 명명 없음.

**#7 Morton & Pavone — arXiv 2503.06736** [확인]
- 제목: "Safe, Task-Consistent Manipulation with Operational Space Control Barrier Functions". 저자 Daniel Morton, Marco Pavone. IROS 2025 발표(arXiv comments). v1 2025-03-09, v3 2025-10-18 — [arXiv](https://arxiv.org/abs/2503.06736)
- 방법: Operational Space CBF(OSCBF) — 작업 계층(task hierarchy)을 CBF-QP 목적함수에 내장해 안전 경계 근처에서도 joint-space/operational-space 작업 성능 저하를 막음. 수백 개 제약(충돌, 특이점, 작업공간 제한)을 실시간 처리, 시뮬레이션+하드웨어 검증, 코드 공개 — [arXiv](https://arxiv.org/abs/2503.06736)
- 겹침/차이: (b)의 "joint-space CBF가 task를 망가뜨리는 문제를 operational space 정식화로 해결"과 직접 겹침. (b)의 신규성은 "task-space pre-projection + closed-form capture 조건"과 "deadlock" 분석에 한정해야 함. 초록에 텔레옵·삽입 없음 [본문 미열람: 텔레옵 데모 포함 여부 미확인].

**#8 arXiv 2603.16074** [확인]
- 제목: "Finite Boundary-Layer Residence Certificates for Non-Strict Control Barrier Functions". 저자 Tianyu Han, Guangwei Wang, Bo Wang. 2026-03-17(v1), 2026-07-08(v2). eess.SY/math.OC, venue 없음 — [arXiv](https://arxiv.org/abs/2603.16074)
- 내용: non-strict CBF는 forward invariance는 보장하지만 궤적이 안전집합 경계층에 오래 머무는 것을 막지 못함 → 경계층 내부에서 미분이 0에서 떨어진 bounded auxiliary function을 추가해 연속 체류시간 상한을 명시적으로 인증. control-affine 시스템에서 CBF-QP의 추가 affine 제약이 되며, 접선 입력에 대한 호환성 조건으로 hard CBF와 동시 feasibility 보장. atan2 같은 각도형 함수용 local-chart 변형. single/double integrator, unicycle 예제만 — [arXiv](https://arxiv.org/abs/2603.16074)
- 관련성: 텔레옵/조립 논문 아님. 그러나 (b)(c)의 "경계에 붙어 멈춤/정체(deadlock·boundary lingering)" 문제를 이론적으로 다루는 최근 선행이므로 (b)의 capture 조건 및 (c) deadlock 논의에서 반드시 인용·대비해야 함(경계층 체류시간 인증 vs. 본 연구의 capture 조건).

**#9 Römer et al. — PACS, arXiv 2511.06385** [확인]
- 제목: "From Demonstrations to Safe Deployment: Path-Consistent Safety Filtering for Diffusion Policies". 저자 Ralf Römer, Julian Balletshofer, Jakob Thumm, Marco Pavone, Angela P. Schoellig, Matthias Althoff. Accepted to IEEE ICRA 2026 — [arXiv](https://arxiv.org/abs/2511.06385); 프로젝트 https://tum-lsy.github.io/pacs/
- 방법: diffusion policy 출력에 외부 안전장치를 붙이면 학습분포 밖 행동이 생겨 성능 저하 → 정책이 생성한 경로를 따라 감속(braking)만 하는 path-consistent 필터, set-based reachability로 실시간 안전 검증. 시뮬+실제 HRI 3과제, CBF 등 reactive baseline 대비 task success 최대 68% 향상 — [arXiv](https://arxiv.org/abs/2511.06385)
- 겹침/차이: (d)와 직접 관련 — "학습 시와 배포 시 안전 스택 불일치가 성능을 떨어뜨림"을 실증. 본 연구 (d)의 "assisted demo 수집과 배포에 동일 저수준 스택" 주장은 PACS와 동기 공유 → PACS를 동기 근거로 인용하고, 차이는 "필터를 demo 수집 단계부터 넣어 분포 자체를 일치시킴"으로 설정해야 함.

**추가 발견 A: Guler et al. — BarrierIK, arXiv 2603.01705** [확인]
- 제목: "A Safety-Aware Shared Autonomy Framework with BarrierIK Using Control Barrier Functions". 저자 Berk Guler, Kay Pompetzki, Yuanzheng Sun, Simon Manschitz, Jan Peters. Accepted to ICRA 2026 — [arXiv](https://arxiv.org/abs/2603.01705)
- 방법: shared autonomy의 선형 blending 후 IK 층에서 CBF로 충돌회피 강제. 이산시간·위치 기반 CBF(Δθ), class-K γh+βh³, log-sum-exp 결합, SLSQP 비선형계획(근사 보장). 하드웨어 미배포(시뮬+VR), HTC Vive 컨트롤러(손추적 아님), 사용자 10명, 픽앤플레이스 과제. 삽입은 시뮬 Frame/Shelf(도구 삽입 모사)만. deadlock/local minima 논의 없음, "경계에서 멈추지 않고 회복"이라고 서술 — [arXiv HTML](https://arxiv.org/html/2603.01705v1)
- 겹침/차이: (b)와 겹침 — joint(IK) 층 이산시간 CBF. 차이: 본 연구는 joint-space CBF deadlock을 지적하고 task-space pre-projection으로 해결 + capture 조건; BarrierIK는 deadlock을 다루지 않음. 실기·정밀삽입 없음.

**추가 발견 B: Zhang & Tron — arXiv 2607.19534** [확인, 초록만]
- 제목: "Learning Personalized Safety Interventions for Haptic Human-Robot Shared Control". 저자 Dawei Zhang, Roberto Tron. 2026-07-21, venue 없음. 희소 사용자 시연에서 선호 개입을 학습하는 Learning from Haptics, 미분가능 CBF 최적화 층으로 안전 파라미터 자동 조정 — [arXiv](https://arxiv.org/abs/2607.19534)
- 관련성: (c)(사람-필터 상호작용)와 인접. 초록에 deadlock/conflict 언급 없음. 하드웨어·과제 [미확인].

### Inferences
- (a)의 안전한 주장 범위: "CBF virtual fixture" 일반이 아니라 "카메라 손추적 노이즈·추적오차·파지 슬립·hole-pose 추정오차를 명시적 오차 예산으로 묶어, 축소된 funnel로 실제 tool tip의 clearance 내 진입을 인증하는 mm급 삽입 VF". Bloom 2026은 반드시 최근접 선행으로 인용하고 "tracking gain/decay rate 비 분석 vs. 오차예산 tightening"으로 구분해야 함(Bloom 본문 확인 전까지는 Bloom이 robust/tightened CBF를 쓰지 않았다고 단정 금지).
- (b): OSCBF(Morton&Pavone)와 BarrierIK가 operational/IK-level CBF를 이미 다루므로 "task-space CBF" 자체가 아니라 "joint-space CBF deadlock의 원인 분석 + pre-projection + closed-form capture 조건"이 신규 포인트. 2603.16074(경계층 체류시간 인증)를 이론 비교군으로 포함 권장.
- (c): 확인한 논문 중 human–filter mutual waiting을 명명·측정한 사례 없음 → 현재로선 신규 주장으로 보이나 HRI/shared-control 문헌(arbitration, co-adaptation) 전수 검색은 미완.

### Gaps
- Bloom 2026 본문(구독 전용): 햅틱 디바이스, 참가자 수, CBF가 robust/tightening 형태인지, funnel/axis형 fixture가 있는지 [미확인 — IEEE Xplore 페이지 빈 응답, PubMed 쿠키 차단].
  → **2026-11-15 본문 확인 완료** (사용자 제공 PDF): Touch 햅틱 · 10 명 · 명목 연속시간 CBF (축소·강건 아님, 명령 = 실제 가정) · 평면·구 금지 영역 (깔때기·삽입 없음). 자세한 것은 `bloom2026_fulltext_check.md`.
- Morton&Pavone 본문에 텔레옵 실험 포함 여부 [미확인 — abs만 열람].
- Sato&Wada venue [미확인 — arXiv에 표기 없음].

---

## Q2. 정밀삽입용 shared autonomy / demo 품질 향상 논문 (#2, #4, #5)은 (a)(c)(d)와 얼마나 겹치는가?

### Takeaway
Residual copilot(Sha et al., CoRL 2026 Spotlight)은 "assist로 정밀삽입 텔레옵 개선 + assisted demo로 downstream IL 향상"을 이미 보여 (d)의 최근접 경쟁자다. SharedAssembly는 0.02–0.25 mm 공차에서 bilateral 텔레옵 assist로 97% 성공을 보고했다. 둘 다 리더암(GELLO / Franka 리더) 기반이고 CBF나 형식적 보장이 없으며 카메라 손추적이 아니다.

### Cited Findings

**#2 Sha et al. — arXiv 2603.17016** [확인]
- 제목: "Efficient and Reliable Teleoperation through Real-to-Sim-to-Real Shared Autonomy". 저자 Shuo Sha, Yixuan Wang, Binghao Huang, Antonio Loquercio, Yunzhu Li. v1 2026-03-17, v2 2026-03-20 — [arXiv](https://arxiv.org/abs/2603.17016). Venue: CoRL 2026 Spotlight(프로젝트 페이지 표기) — [프로젝트](https://residual-copilot.github.io/)
- 방법: 5분 미만 실제 텔레옵 데이터로 kNN human surrogate를 만들고, 시뮬레이션에서 PPO로 residual copilot(LSTM+MLP Gaussian) 학습 → 실제 배포. 행동 a_t = a_t^h ⊕ α·a_t^res (7D: 위치·축각 회전·그리퍼 delta) — [arXiv HTML](https://arxiv.org/html/2603.17016v2)
- 하드웨어: UFactory xArm 7 + 손목 F/T 센서 + 평행 그리퍼, RealSense D455 + FoundationPose로 물체 자세, GELLO 리더암(15 Hz) — [arXiv HTML](https://arxiv.org/html/2603.17016v2)
- 과제/공차: NIST board #1의 nut threading, gear meshing, peg insertion; 반경 clearance "<1 mm", 8 mm 길이 peg, 바닥까지 삽입해야 성공 — [arXiv HTML](https://arxiv.org/html/2603.17016v2)
- 평가: 16명(초보 12명: gear 10회/방법, peg 8회/방법; 숙련 4명: nut 5회/방법), 시뮬 1000회/조합. Baseline: 직접 텔레옵, expert-prior·BC pilot 기반 shared autonomy, guided diffusion, residual BC. 결과: nut threading 성공 40%→100%, gear 16.4→10.9 s, peg 26.0→18.1 s. Downstream DP(각 34개 성공 demo, 20개 초기조건): grasp 6/20→19/20, insertion 0/20→9/20 — [프로젝트](https://residual-copilot.github.io/); [arXiv HTML](https://arxiv.org/html/2603.17016v2)
- 안전: CBF/형식 보장 없음. 힘 임계 초과=실패, admittance 제어, joint target 변화 ℓ2 클리핑. 조작자-copilot 충돌은 측정하지 않았고 "copilot이 있으면 사용자가 적응·창발 전략을 보일 수 있다"를 한계/향후과제로 언급 — [arXiv HTML](https://arxiv.org/html/2603.17016v2)
- 겹침/차이: (d) 직접 겹침(assisted demo → 더 나은 IL). (c)와 인접(co-adaptation 언급)하나 deadlock 명명 없음. (a)와 차이: 학습된 residual(보장 없음) vs. 본 연구의 CBF-QP 인증형 funnel; GELLO vs. 카메라 손추적; xArm7+F/T vs. 저가 Piper. 또한 Sha et al.의 DP는 copilot 없이 배포되는지(=저수준 스택 일관성) [미확인] — (d)의 "배포 시 동일 저수준 스택" 차별점은 이 부분을 본문으로 재확인 필요.

**#4 Wu et al. — SharedAssembly, arXiv 2503.12287** [확인]
- 제목: "SharedAssembly: A Data Collection Approach via Shared Tele-Assembly". 저자 Yansong Wu, Xiao Chen, Yu Chen, Hamid Sadeghian, Fan Wu, Zhenshan Bing, Alois Knoll. v1 2025-03-15, v2 2026-07-30, venue 표기 없음(7쪽) — [arXiv](https://arxiv.org/abs/2503.12287)
- 하드웨어: Franka Panda 2대(리더/팔로워), 팔로워 측 RealSense D435i 2대(스테레오 뷰), 별도 F/T 없이 관절토크로 힘 추정 — [arXiv HTML](https://arxiv.org/html/2503.12287v2)
- 방법: 리더 측 shared control — 조작자는 삽입축 병진 + 축 회전만 제어, 나머지는 Cartesian stiffness/damping으로 z축을 삽입축에 정렬(soft VF 성격, selection matrix diag(0,0,0,1,1,0)). 팔로워 측 — 측면 접촉력 임계 초과 시 roll/pitch 사인 "wiggle" feedforward, 해당 힘 성분은 피드백에서 제외. CBF 없음 — [arXiv HTML](https://arxiv.org/html/2503.12287v2)
- 과제/공차: 원기둥 40 mm 0.25/0.13/0.07 mm, 직육면체 0.10 mm, 육각기둥 0.10 mm, 원기둥 20 mm(알루미늄 구멍) 0.02 mm — [arXiv HTML](https://arxiv.org/html/2503.12287v2)
- 평가: 29명 분석(전문 8, 중급 10, 초보 11), 과제 A–F × 방법 3 × 3회, 무작위·맹검, 60 s 제한. 평균 성공 unilateral 67.4% / bilateral 91.0% / SharedAssembly 97.0%; 0.07 mm에서 48.2/66.7/94.1% — [arXiv HTML](https://arxiv.org/html/2503.12287v2)
- 겹침/차이: (a)의 "삽입축 기반 VF로 정밀삽입 텔레옵 정확도 향상"과 개념 겹침(축 정렬 + 공차 축소 시 이득 증가). 차이: 고가 bilateral 리더-팔로워 + 힘 피드백 vs. 저가 카메라 손추적; soft impedance VF(보장 없음) vs. CBF-QP 인증; 공차는 SharedAssembly가 훨씬 빡빡(0.02–0.25 mm vs. ~2 mm). 데이터 수집 목적 명시 → (d)와도 동기 겹침(단, 정책 학습 결과는 초록/HTML 요약에 없음).

**#5 Sun et al. — FlashBack, arXiv 2505.16892** [확인]
- 제목: "FlashBack: Consistency Model-Accelerated Shared Autonomy". 저자 Luzhe Sun, Jingtian Ji, Xiangshan Tan, Matthew R. Walter. v1 2025-05-22, v2 2025-05-27, venue 표기 없음 — [arXiv](https://arxiv.org/abs/2505.16892)
- 방법: diffusion 기반 shared autonomy를 consistency model(distilled PF-ODE)로 1-step화(CSA), ODE 중간상태에서 개입해 assist 수준 조절 — [arXiv](https://arxiv.org/abs/2505.16892)
- 과제/하드웨어: 시뮬 Lunar Lander, ManiSkill peg insertion(1 cm clearance), charger plug insertion(0.5 mm clearance); 실제 UR5 + Robotiq 3-finger + FT-300, 사각/원기둥 peg(5 / 4.5 mm clearance). Meta Quest 3 VR 컨트롤러 — [arXiv HTML](https://arxiv.org/html/2505.16892v2)
- 평가: 10명, 페그 종류별 3회 × copilot, 60 s/과도 접촉력 e-stop=실패; 성공 66.7%→83.3%, 시간 28.4→24.1 s. 시뮬 surrogate pilot 10 seed×30 rollouts, baseline Yoneda et al. DDPM. 형식적 안전보장 없음 — [arXiv HTML](https://arxiv.org/html/2505.16892v2)
- 겹침/차이: 실기 clearance 4.5–5 mm로 본 연구(~2 mm)보다 느슨, VR 컨트롤러, 보장 없음. (a)(d)와 부분 겹침(assist로 삽입 성공 향상), (c) 없음.

### Inferences
- (d)는 Sha et al.(2026)이 이미 "assisted demo → DP 성능 향상(insertion 0/20→9/20)"을 보였으므로 "assisted demo가 IL을 개선한다"는 일반 주장은 신규성 없음. 안전한 차별점: (i) CBF-QP로 인증된 assist(학습 copilot 아님), (ii) 배포 시에도 동일 필터/저수준 스택 유지로 train–deploy 분포 일치(PACS의 문제의식과 연결), (iii) 저가 하드웨어 + 카메라 손추적.
- (a) 정밀도 주장 시 SharedAssembly(0.02 mm, 97%)와 비교되면 ~2 mm는 느슨해 보일 수 있음 → "카메라 손추적·저가 팔(Piper)의 큰 오차 대비 clearance"라는 상대적 프레이밍(오차예산 대비 clearance 비율)이 필요.

### Gaps
- Sha et al. downstream 정책 배포 시 copilot 동반 여부 [미확인 — HTML 요약에서 미추출].
- SharedAssembly 수집 데이터로 정책 학습을 했는지, 최종 accepted venue [미확인].
- FlashBack accepted venue [미확인 — arXiv/HTML에 표기 없음].

---

## Q3. 데이터 기반 Lyapunov/CBF (#3)는 (e)의 neural Lyapunov 방향과 얼마나 겹치는가?

### Takeaway
Shen, Kim, Sloth(2025)는 UR5e에서 신경망 Lyapunov 함수로 내장 속도제어기의 decay rate를 추정해 model-free CBF 파라미터를 정하는 연구로, 본 연구의 "tracking error-aware CBF"(서보 오차를 안전 마진에 반영)와 기술적으로 가장 가깝다.

### Cited Findings
- 제목: "Towards Data-Driven Model-Free Safety-Critical Control". 저자 Zhe Shen, Yitaek Kim, Christoffer Sloth. 2025-06-07, comments "Submitted to IROS 2025"(채택 여부 미표기) — [arXiv](https://arxiv.org/abs/2506.06931)
- 방법: model-free CBF의 설계 파라미터가 로봇 내장 속도제어기의 (미지) decay rate에 의존 → 데이터로 신경 Lyapunov 함수를 학습해 최대 decay rate 추정, Chernoff bound로 지수안정성 위반의 확률적 신뢰한계를 넣은 안전조건 도출. UR5e 다중 실험 — [arXiv](https://arxiv.org/abs/2506.06931)

### Inferences
- (a)의 "servo tracking error를 오차 예산에 넣음"과 (e)의 "neural Lyapunov" 양쪽과 겹침: 저가 Piper의 내부 서보 수렴률을 데이터로 추정해 CBF에 반영하는 아이디어는 이 논문이 선행 → 인용 필수. 차이: 텔레옵·삽입·손추적·funnel 없음, 안전집합은 일반 속도제어용.

### Gaps
- IROS 2025 채택 여부 [미확인 — arXiv comments가 "Submitted"만 표기].

---

## Q4. 사람 영상 → 로봇 / 정밀삽입 학습 논문 (#10, #11, #12, #13)은 (d)(e)와 얼마나 겹치는가?

### Takeaway
사람 영상 기반 로봇 학습(Phantom, DemoDiffusion)은 삽입 공차 수준의 정밀 작업을 다루지 않으며(Phantom은 컵 쌓기 1.5 cm 직경차가 최대 정밀), RCIM 2026(Ding et al.)은 "human demonstrations" 기반 고정밀 peg-in-hole이지만 영상 기반인지 확인되지 않았다. ResiP는 0.2 mm 삽입을 residual RL로 풀지만 사람 영상과 무관하다.

### Cited Findings

**#10 DemoDiffusion — arXiv 2506.20668** [확인]
- 제목: "DemoDiffusion: One-Shot Human Imitation using pre-trained Diffusion Policy". 저자 Sungjae Park, Homanga Bharadhwaj, Shubham Tulsiani(CMU). v1 2025-06-25, v2 2026-03-09, v3 2026-06-12; comments "Published at ICRA 2026" — [arXiv](https://arxiv.org/abs/2506.20668)
- 방법: 사람 손 동작을 kinematic retargeting으로 대략적 EE 궤적화 → 가우시안 노이즈를 더한 뒤 사전학습 generalist 정책으로 역 SDE 디노이징. 8개 실제 과제 평균 83.8% (사전학습 정책 13.8%, retargeting 52.5%) — [arXiv](https://arxiv.org/abs/2506.20668)
- 하드웨어/과제: Franka Panda + Robotiq 2F, 외부 RealSense 4대(손 삼각측량) + ZED-Mini 손목, HaMeR, 사전학습 정책 π0(DROID, 미세조정 없음). 과제: 노트북 닫기, 전자레인지 닫기, 바구니 끌기, 테이블 닦기, 커튼 다림질, 곰인형 집기, 그릇/바나나 pick-place, 과제당 10회. 삽입 과제 없음 — [arXiv HTML](https://arxiv.org/html/2506.20668v3)
- 겹침/차이: (e) "사람 동작 → 로봇, 소량/무 로봇 데이터"와 겹침. 정밀삽입·안전필터 없음. "retarget 궤적을 정책으로 정제"는 본 연구의 "손추적 reference를 CBF로 정제"와 구조적 유사(학습 정제 vs. 인증 정제)로 대비 가능.

**#11 RCIM 2026, PII S073658452600058X** [확인 — 메타데이터/기관 페이지 초록 요약까지]
- 제목: "An ensemble reinforcement learning framework for robotic high-precision peg-in-hole assembly via human demonstrations". 저자 Guanwen Ding(교신), Xizhe Zang, Peng Wang, Xuehe Zhang, Yanhe Zhu, Jie Zhao(Harbin Institute of Technology). Robotics and Computer-Integrated Manufacturing, vol. 100, art. 103279, 2026년 8월, DOI 10.1016/j.rcim.2026.103279 — [Crossref (PII 매칭)](https://api.crossref.org/works?filter=issn:0736-5845&query=peg-in-hole%20human%20demonstration%20video&rows=8&select=title,author,DOI,volume,published,alternative-id); [HIT 연구자 페이지](https://hit.globalimpact.cn/en/publications/an-ensemble-reinforcement-learning-framework-for-robotic-high-pre/)
- 방법: 소수 사람 시연의 자세를 기하 제약 기반으로 정제해 로봇 고유감각 데이터로 재현 가능하게 함 → 오프라인 MLP 모방정책 → ensemble RL(행동층: SAC 탐색, 파라미터층: hybrid force-position 계수·융합 가중치). 시뮬 사전학습 후 실기에서 RL 파라미터 고정·모방망 갱신, 소수 실기 에피소드로 미세조정. 원형 구멍 빠른 sim-to-real 수렴, 삼각/사각 구멍 및 USB 삽입 전이, 삽입력 감소 — [HIT 페이지](https://hit.globalimpact.cn/en/publications/an-ensemble-reinforcement-learning-framework-for-robotic-high-pre/)
- 주의: 요청서의 "human video demonstrations" 표현은 확인되지 않음 — 초록은 "human demonstrations"만 언급하며 영상/kinesthetic/텔레옵 여부, clearance 수치, 로봇 기종 모두 [미확인] — 같은 출처
- 겹침/차이: (e)의 "사람 시연 → 정밀삽입"과 주제 겹침. 그러나 힘-위치 하이브리드 RL 중심, 손추적 텔레옵·CBF 없음.

**#12 Ankile et al. — ResiP, arXiv 2407.16677** [확인, venue 미확인]
- 제목: "From Imitation to Refinement -- Residual RL for Precise Assembly"(v1 제목 "Residual RL for Precise Visual Assembly"). 저자 Lars Ankile, Anthony Simeonov, Idan Shenfeld, Marcel Torne, Pulkit Agrawal. v1 2024-07-23, v4 2024-12-12. arXiv comments에 venue 없음 — [arXiv](https://arxiv.org/abs/2407.16677); [검색 결과](https://arxiv.org/html/2407.16677v4)
- 방법: chunked BC 정책은 정밀과제에서 궤적 플래너처럼 동작해 데이터 증가에도 성능 정체 → 고정된 BC 위에 RL로 학습한 closed-loop residual(ResiP). 시뮬 FurnitureBench one_leg, round_table 등, 0.2 mm clearance peg-in-hole 5%→99%(시뮬), RGB 정책으로 distill + 실제 demo co-training; 실제 one_leg 약 20–30%→50–60%(40 실제 demo + 350 시뮬 궤적) — [arXiv](https://arxiv.org/abs/2407.16677); [프로젝트](https://residual-assembly.github.io/)
- 겹침/차이: (d)의 "정밀 조립 정책 학습"에서 가구(one_leg = 테이블 다리 삽입·나사) 과제가 본 연구 IKEA 테이블 다리와 거의 동일 → 강한 비교 대상. 차이: 사람 영상·텔레옵 assist·CBF 없음.

**#13 Phantom — arXiv 2503.00779** [확인]
- 제목: "Phantom: Training Robots Without Robots Using Only Human Videos". 저자 Marion Lepert, Jiaying Fang, Jeannette Bohg. CoRL 2025, PMLR vol. 305, pp. 4545–4565 — [PMLR](https://proceedings.mlr.press/v305/lepert25a.html); [arXiv](https://arxiv.org/abs/2503.00779)
- 방법: HaMeR 손 키포인트 + SAM2 분할 + 깊이 ICP 정합 → 엄지-검지 중점/평면으로 EE 자세·그리퍼 → 손 inpainting 후 가상 로봇 overlay로 데이터 증강 → 로봇 데이터 없이 zero-shot 배포. Franka, Kinova Gen3 — [arXiv HTML](https://arxiv.org/html/2503.00779v1)
- 삽입 과제 여부: 프로젝트 페이지는 skill 유형에 "insertion"을 나열하지만, 논문상 해당하는 것은 Stack Cups(초록 컵을 보라 컵에 넣기, 직경 차 1.5 cm "정밀 정렬 중요"), Hand Inpaint 0.72 / Hand Mask 0.52, 25 rollouts, Franka. mm급 peg 삽입 없음 — [arXiv HTML](https://arxiv.org/html/2503.00779v1); [프로젝트](https://phantom-human-videos.github.io)
- 저자 스스로 사람 데이터가 텔레옵보다 "inherently less precise"하다고 언급(Kinova sweep: 텔레옵 50개 52% vs 사람 50개 44%, 텔레옵 100개 ≈ 사람 300개), 손 가림 오류·pinch grasp·준정적 과제 한정 — [arXiv HTML](https://arxiv.org/html/2503.00779v1)

### Inferences
- (e)의 "사람 영상 → 임의 embodiment"는 Phantom/DemoDiffusion이 선점했으나 둘 다 cm급 정밀도 이하 과제만 다룸 → "사람 영상 기반 + mm급 삽입 + 인증형 저수준 필터"는 확인 범위 내 공백. Phantom의 "사람 데이터는 덜 정밀" 인용은 본 연구의 동기(정밀은 저수준 인증 필터가 담당) 근거로 유용.
- #11은 영상 기반으로 단정하면 안 됨. 인용 시 "human demonstrations"로 표기.

### Gaps
- ResiP accepted venue [미확인 — arXiv/프로젝트 페이지에 없음, DBLP 조회 HTTP 429로 실패].
- RCIM 2026 본문(clearance, 로봇, 시연 수집 방식) [미확인 — ScienceDirect 본문 미열람].

---

## Q5. 추가 탐색 (#14): 손추적/사람영상 reference + CBF 정밀삽입, human–filter deadlock 명명, 카메라 전용 mm급 삽입 텔레옵

### Takeaway
세 검색 모두에서 직접 일치하는 2025–2026 논문은 찾지 못했다. 가장 가까운 것은 MediaPipe 단안 손 랜드마크 텔레옵(MDPI Biomimetics 2026, 삽입 여부 불명)과 다중로봇 shared control의 "deadlock index"(로봇 local-minimum 정체 — 사람 망설임 아님) 정도다.

### Cited Findings
- "CBF 안전필터 + 손추적 + peg insertion + MediaPipe"를 모두 결합한 논문은 검색되지 않음. 관련 조각: CBF 기반 MAV 텔레옵(2403.04331), BarrierIK(2603.01705), ViHaTeleop(2608.16572, 촉각 포함 저가 텔레옵, 시뮬 peg-in-hole에서 vision-only 대비 +17pt, CBF 없음) — [검색 결과: ViHaTeleop](https://arxiv.org/html/2608.16572); [MAV CBF](https://arxiv.org/pdf/2403.04331)
- deadlock 관련: 2026 Sensors 다중로봇 편대 shared control 논문이 composite deadlock index D_lock을 정의하고 deadlock 시 조작자 입력을 마스킹·자율 탈출 — 로봇 trap 문제이며 사람-필터 상호 대기는 아님 — [Sensors 2026](https://doi.org/10.3390/s26082387); [PMC](https://pmc.ncbi.nlm.nih.gov/articles/PMC13119839/)
- 기타 CBF 텔레옵: 상호작용력 CBF 기반 haptic shared control (Sensors 2025) — [MDPI](https://www.mdpi.com/1424-8220/25/2/405); VR 텔레옵 CBF 프레임워크 — [ACM](https://dl.acm.org/doi/fullHtml/10.1145/3594806.3596522)
- 카메라 전용 손추적: MDPI Biomimetics 2026 "Interactive Teleoperation of an Articulated Robotic Arm Using Vision-Based Human Hand Tracking" — MediaPipe 단안 RGB 랜드마크, 실제 추적 노이즈 하에서 운용 한계 지적. 삽입 과제 여부 미확인 — [MDPI](https://www.mdpi.com/2313-7673/11/2/151)
- AnyTeleop(2307.04577, 2023)은 비전 손추적 텔레옵의 저비용·비침습성을 강조한 배경 문헌 — [arXiv](https://arxiv.org/pdf/2307.04577)

### Inferences
- (c) human–filter deadlock: 검색 범위 내 선행 명명 없음 → 신규 주장 가능성 높으나, Sha et al.의 co-adaptation 언급, Zhang&Tron의 개인화 개입, 2603.16074의 경계층 체류(boundary lingering)를 관련 개념으로 반드시 인용해 "알려진 현상의 재명명"이라는 반론에 대비.
- 카메라 전용 손추적으로 mm급 삽입을 정량 평가한 2025–2026 논문은 확인되지 않음 → (a)의 하드웨어/입력 조합 측면 신규성은 현재 유지 가능.

### Gaps
- MDPI Biomimetics 2026 논문 본문(과제·정밀도) [미확인 — 검색 스니펫만].
- 검색 도구 특성상 IEEE Xplore/ScienceDirect 유료 본문, RA-L/T-RO 최신호 전수 확인은 하지 못함. "authority arbitration", "operator intent timeout", "co-adaptation shared autonomy" 키워드 추가 검색 권장.
