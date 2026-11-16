# 원격조작·학습 정책을 위한 제어이론적 보조와 보장: Shared Autonomy, Virtual Fixtures, CBF 안전필터, (Neural) Lyapunov 안정성 (2015–2026)

검증 표기 규칙:
- **[V]** = 이번 세션에서 검색/페치로 제목·저자·venue·연도·링크를 확인함.
- **[V-partial]** = 존재와 일부 서지정보만 확인(초록/본문 미확인).
- **[U]** = 사전 지식 기반. 이번 세션에서 재검증하지 못함. 인용 전에 반드시 확인 필요.
- 작성일 기준: 2026-11-15. 검색 도구 호출 예산(약 15–19회) 때문에 고전 문헌 다수는 [U]로 남김.

---

## Q1. Virtual fixtures / active constraints (삽입 작업용 forbidden-region·guidance fixture 포함)

### Takeaway
Virtual fixture(VF)는 1990년대 Rosenberg의 peg-board(Fitts) 실험에서 출발해 Bowyer et al. 2014 T-RO 서베이로 정리된 성숙한 분야이고, 2019년 이후 "CBF로 VF/햅틱 피드백을 만든다"는 흐름이 UAV→수술→원격 매니퓰레이션(2026 IEEE ToH)까지 와 있다. 따라서 "CBF = 원격조작용 forbidden-region fixture"라는 아이디어 자체는 새롭지 않고, 차별점은 **삽입축 주위 funnel 기하 + 이산시간 정확 불변성 + 오차예산**이라는 구체적 조합에 있어야 한다.

### Cited Findings
- Rosenberg 계열 Navy 보고서: VF를 표준화된 Fitts' law peg-insertion 과제에서 지각 보조로 평가했고 insertion tolerance를 변화시킴. (">100% 속도·민첩성 향상" 수치는 2차 요약에서 나온 것이라 주의) — [DTIC ADA296363 "The use of Virtual Fixtures to Enhance Operator Performance in Time Delayed Teleoperation"](https://apps.dtic.mil/sti/tr/pdf/ADA296363.pdf) [V-partial]
- Bowyer, Davies, Rodriguez y Baena, "Active Constraints/Virtual Fixtures: A Survey," IEEE T-RO 30(1), 2014 — guidance vs forbidden-region 분류, 구속 정의·평가 방법의 표준 서베이. [U] (https://doi.org/10.1109/TRO.2013.2283410 로 추정, 미확인)
- Abbott, Marayong, Okamura, "Haptic Virtual Fixtures for Robot-Assisted Manipulation," ISRR 2005 / Springer STAR 2007 — admittance형 guidance VF, 비등방 compliance로 선호 방향 이동 보조. [U]
- **Bloom, Hirsch, Herbert, Morimoto, "Haptic Virtual Fixtures for Telemanipulation Using Control Barrier Functions," IEEE Transactions on Haptics 19(1):119–135, 2026** — CBF로 햅틱 VF를 설계, tracking gain과 safety decay rate의 비가 CBF 필터와 CBF 기반 force feedback의 활성 시점을 결정; 모바일 매니퓰레이터의 시뮬레이션 온도 스캐닝 과제로 검증 (검색 스니펫 기반, 초록 원문 미확인). DOI는 IEEE Xplore 문서 11359073으로 리다이렉트됨 — [DOI 10.1109/TOH.2026.3655615](https://doi.org/10.1109/toh.2026.3655615) [V-partial] **← 사용자 주장과 가장 가까운 최신 선행연구 중 하나**
- Zhang, Yang, Khurshid, "Haptic Teleoperation of UAVs Through Control Barrier Functions," IEEE ToH 2020 (arXiv 1911.03418) — 조작자 명령과 CBF가 반환한 안전 명령의 차이로 햅틱 force를 생성; 12명 within-subject 실험에서 안전성 향상, 지각 workload 감소, 효율 손실 없음. 저자들은 기존 VF가 "binary"이며 제한영역에 물리적으로 접촉할 때만 힘을 낸다는 점을 동기로 제시 — [arXiv 1911.03418](https://arxiv.org/pdf/1911.03418), [ACM DL/ToH](https://dl.acm.org/doi/abs/10.1109/TOH.2020.2966485) [V]
- 후속: "Stable Haptic Teleoperation of UAVs via Small L2 Gain and Control Barrier Functions" (arXiv 2103.11916, 2021) — CBF 햅틱 원격조작의 안정성(수동성/L2 gain) 보장 — [arXiv 2103.11916](https://arxiv.org/html/2103.11916) [V-partial]
- 망막 수술용 "Haptic Shared Control Framework with Interaction Force Constraint Based on Control Barrier Function for Teleoperation" (Sensors/PMC, 2025 게재로 보임) — CBF와 상호작용 모델로 위험한 원격조작 입력을 수정; 로봇 동역학 모델·안전마진 없이 force 제약 위반률을 크게 감소 — [PMC11768906](https://pmc.ncbi.nlm.nih.gov/articles/PMC11768906/) [V-partial] (저자 미확인)
- "Learning Personalized Safety Interventions for Haptic Human-Robot Shared Control" (arXiv 2607.19534, 2026) — 개인화된 햅틱 안전개입 학습 — [arXiv 2607.19534](https://arxiv.org/pdf/2607.19534) [V-partial, 제목만]
- 결함 있는 haptic shared control 하의 3D VR peg-in-hole (30 mm 직경, 0.1 mm clearance), 오차 0 vs 7.5 mm 가이던스 오류의 영향 연구가 존재 — [검색 결과 경유 연구(출처 페이지 불명확)](https://www.researchgate.net/publication/344267560_A_Framework_for_Interactive_Virtual_Fixture_Generation_for_Shared_Teleoperation_in_Unstructured_Environments) [V-partial; 정확한 원 논문 미식별]
- "Software-Defined Context-Aware Virtual Fixture for Teleoperation via Vision-Language Model" (Springer IJCAS, 2026) — CAVF가 조작자 유발 오차는 억제하지만 "로봇 기구학 한계나 고구속 삽입에서의 정렬 보장은 해결하지 못함"이라고 저자가 명시 — [Springer s12555-026-00217-0](https://link.springer.com/article/10.1007/s12555-026-00217-0) [V-partial]
- "Shared Autonomy Assisted by Impedance-Driven Anisotropic Guidance Field" (arXiv 2605.02410, 2026) — 비등방 guidance field 기반 보조 — [arXiv 2605.02410](https://arxiv.org/pdf/2605.02410) [V-partial, 제목만]

### Inferences
- "CBF로 forbidden-region VF를 만든다"(Zhang 2020 → Bloom 2026)는 이미 공개된 방향이므로, 사용자 논문에서 "CBF 기반 VF" 자체를 novelty로 내세우면 위험. Bloom et al. 2026은 반드시 인용·비교해야 함.
- 삽입용 **원뿔/funnel 형 VF + 정밀 clearance 보장**을 다룬 논문은 이번 검색에서 찾지 못함 → funnel 기하의 구체적 정식화가 남은 공간일 가능성.

### Gaps
- Bowyer 2014, Abbott 2007, Rosenberg 1993 원문의 정확한 서지정보는 이번 세션에서 재확인 못함.
- Bloom et al. 2026의 초록 원문(이산시간인지, tracking error를 다루는지)은 IEEE Xplore 접근 실패로 미확인. **가장 먼저 확인해야 할 논문.**
- 원뿔형(conical) guidance VF를 peg-in-hole에 쓴 사용자 연구는 찾지 못함(존재하지 않는다는 증거는 아님).

---

## Q2. Shared autonomy / assistive teleoperation (블렌딩, hindsight, deep RL, residual, diffusion; 보조가 인간 행동을 바꾸는/충돌하는 현상, 신뢰·순응)

### Takeaway
Shared autonomy의 주류는 "의도 추론 + 행동 블렌딩/수정"(Dragan 2013, Javdani 2015/2018, Reddy 2018, Schaff & Walter 2020, Yoneda 2023 diffusion)이며, 이들은 대부분 **성능·의도 정합**을 다루지 형식적 안전 불변성을 보장하지 않는다. 인간-보조 상호적응(Nikolaidis 2017)과 신뢰-순응 트레이드오프는 연구되어 있으나, **"조심스러운 조작자와 안전필터가 서로 기다리는 deadlock"을 명명·분석한 논문은 찾지 못했다.**

### Cited Findings
- Dragan & Srinivasa, "A Policy-Blending Formalism for Shared Control," IJRR 32(7), 2013 — 의도 예측 신뢰도에 따른 arbitration. [U]
- Javdani, Srinivasa, Bagnell, "Shared Autonomy via Hindsight Optimization," RSS 2015 [U]; 확장판 Javdani, Admoni, Pellegrinelli, Srinivasa, Bagnell, "Shared Autonomy via Hindsight Optimization for Teleoperation and Teaming," IJRR 2018 — [arXiv 1706.00155](https://arxiv.org/html/1706.00155) [V-partial; arXiv 존재 확인]
- Reddy, Dragan, Levine, "Shared Autonomy via Deep Reinforcement Learning," RSS 2018 (arXiv 1802.01744) [U]
- Schaff & Walter, "Residual Policy Learning for Shared Autonomy" (arXiv 2004.05097, 2020; RSS 2020로 기억) — copilot 수정을 사용자 명령에 더해지는 residual로 정식화 — [arXiv 2004.05097](https://arxiv.org/abs/2004.05097) [V-partial; 검색 결과 경유]
- Yoneda, Sun, Yang, Stadie, Walter, "To the Noise and Back: Diffusion for Shared Autonomy," RSS 2023 (arXiv 2302.12244) — 사용자 행동을 forward diffusion으로 일부 noise화 후 reverse로 전문가 분포에 투영; noise 양이 fidelity–conformity 조절 — [arXiv 2302.12244](https://arxiv.org/html/2302.12244) [V; 저자 목록은 U]
- "FlashBack: Consistency Model-Accelerated Shared Autonomy" (arXiv 2505.16892, 2025) — consistency model로 diffusion shared autonomy 가속 — [arXiv 2505.16892](https://arxiv.org/pdf/2505.16892) [V-partial]
- "Efficient and Reliable Teleoperation through Real-to-Sim-to-Real Shared Autonomy" (arXiv 2603.17016, 2026) — contact-rich 과제용 residual copilot; residual 보조 하에서 수집한 시연으로 diffusion policy 학습, 시연의 구조·일관성 향상 보고 — [arXiv 2603.17016](https://arxiv.org/html/2603.17016v2) [V-partial] **← "보조 하 원격조작 데이터로 학습" 측면에서 사용자 학습 파이프라인과 겹칠 수 있음**
- "AssistDLO: Assistive Teleoperation for Deformable Linear Object Manipulation" (arXiv 2605.06323, 2026) — action/visual 보조 — [arXiv 2605.06323](https://arxiv.org/pdf/2605.06323) [V-partial]
- "From Perception to Assistance: Open-Vocabulary Shared Autonomy for Robotic Manipulation" (arXiv 2607.17323, 2026) — 보조 원격조작 + 사용자 트리거 자율 실행 — [arXiv 2607.17323](https://arxiv.org/html/2607.17323) [V-partial]
- Nikolaidis, Zhu, Hsu, Srinivasa, "Human-Robot Mutual Adaptation in Shared Autonomy," HRI 2017 (arXiv 1701.07851) — 로봇이 조작자의 adaptability를 모델링해 더 나은 목표로 유도할지 따를지 결정; 51명 실험에서 상호적응이 신뢰를 유지하며 팀 성능 향상; 완전 순응(one-way) 조건이 신뢰는 최고지만 성능은 낮음 — [arXiv 1701.07851](https://arxiv.org/abs/1701.07851), [HRI 2017 session](http://humanrobotinteraction.org/2017/timetable/event/regular-session-6/index.html) [V]
- "Shared Autonomy in Web-based Human Robot Interaction" (arXiv 1912.10274) — 로봇이 사용자 결정에 순응하지 않으면 신뢰가 손상되어 disuse로 이어질 수 있다고 주장 — [arXiv 1912.10274](https://arxiv.org/pdf/1912.10274) [V-partial]
- "What Is My Robot Thinking? Design Considerations for Transparent and Trustworthy Shared Autonomy" (arXiv 2606.06870, 2026) — 25명 실험; 투명성이 공유 의도로의 빠른 수렴을 통해 협응을 개선, 신뢰는 완전한 belief 공개가 아니라 과제 적합 정보에 의존 — [arXiv 2606.06870](https://arxiv.org/pdf/2606.06870) [V-partial]
- Sato & Wada, "Human-Centered Cooperative Control Coupling Autonomous and Haptic Shared Control via Control Barrier Function" (arXiv 2511.19869, 2025.11) — 조작자가 실시간 정의하는 안전영역 안에서는 CBF가 조이스틱 입력을 무시하고 자율제어기 사용, 밖에서는 HSC 작동; 조이스틱/팔 동역학 때문에 HSC 강도를 키우는 데 한계가 있다는 동기; 수중로봇 가상환경 파일럿 실험에서 정확도↑·소요시간↓ — [arXiv 2511.19869](https://arxiv.org/abs/2511.19869) [V]
- Haptic shared control의 권한 배분·충돌 문헌: Abbink, Mulder, Boer, "Haptic shared control: smoothly shifting control authority?" Cognition, Technology & Work 2012; Abbink et al., "A Topology of Shared Control Systems—Finding Common Ground in Diversity," IEEE THMS 2018 [U] — 인간-자동화 간 "conflict"를 핵심 개념으로 다룸.

### Inferences
- 사용자가 관찰한 **"human–filter deadlock"**(조작자는 필터가 막을까 조심하고, 필터는 명령이 들어와야 움직임)은 (a) Nikolaidis식 상호적응, (b) HSC conflict(Abbink), (c) CBF-QP의 undesired equilibria(Q3) 세 문헌의 교집합에 있지만, 이 현상을 명명하고 조건을 분석한 논문은 이번 검색에서 없었음 → novelty 후보. 단, Abbink 계열 HSC "conflict" 정의와 반드시 대비해야 함.
- Diffusion/residual shared autonomy는 학습 분포로 끌어당기는 "부드러운 보조"이고 경계 불변성 보장이 없으므로, 사용자의 CBF 필터는 이들과 **보완적(직렬 결합 가능)**이라고 위치짓는 것이 안전함.

### Gaps
- Dragan 2013, Reddy 2018, Abbink 2012/2018 서지정보 재확인 못함.
- "operator hesitation / waiting caused by assistance" 를 직접 측정한 HRI 연구는 찾지 못함(검색어 "override timing", "legibility", "automation surprise"로 추가 검색 권장).

---

## Q3. CBF 안전필터: 이론, 이산시간, 원격조작, 학습정책 필터링, robust/ISSf/측정오차/추적오차 tightening, deadlock·undesired equilibria

### Takeaway
(1) 이산시간 CBF(Agrawal & Sreenath 2017), ISSf(Kolathaya & Ames 2019), 측정오차 robust CBF(Dean et al. CoRL 2020), **추적오차 안정성 → 전체 시스템 안전(Molnar et al. RA-L 2022)**, 기구학 CBF(Singletary et al. L-CSS 2022)가 이미 존재하므로, 사용자의 "tracking-error-aware tightening" 원리 자체는 강한 선행연구가 있다. (2) CBF-QP가 경계 위 원치 않는 안정 평형(=deadlock)을 만든다는 것은 Reis et al. 2021, Grover et al. 2021로 정립되어 있다. (3) 학습(diffusion) 정책 필터링은 2025–2026에 급증했고, **"반응형 CBF 필터가 학습 정책을 OOD로 밀어 성공률을 떨어뜨린다"**는 문제제기(PACS, LatentCBF)가 이미 나왔다.

### Cited Findings
**이론·기초**
- Ames, Xu, Grizzle, Tabuada, "Control Barrier Function Based Quadratic Programs for Safety Critical Systems," IEEE TAC 62(8), 2017 [U]; Ames, Coogan, Egerstedt, Notomista, Sreenath, Tabuada, "Control Barrier Functions: Theory and Applications," ECC 2019 [U].
- Agrawal & Sreenath, "Discrete Control Barrier Functions for Safety-Critical Control of Discrete Systems with Application to Bipedal Robot Navigation," RSS XIII, 2017, DOI 10.15607/RSS.2017.XIII.073 — 연속시간 CBF를 이산시간으로 확장; 일반적으로 NLP, 특정 조건에서 QCQP — [RSS proceedings p73](https://roboticsproceedings.org/rss13/p73.html), [PDF](https://hybrid-robotics.berkeley.edu/publications/RSS2017_Discrete_CBF.pdf) [V]
- Kolathaya & Ames, "Input-to-State Safety With Control Barrier Functions," IEEE Control Systems Letters 3(1):108–113, 2019 (arXiv 1803.03035) — 입력 외란 하에서 안전집합의 superset 불변성 보장(ISSf-CBF), CLF–ISSf-CBF 통합 QP — [arXiv 1803.03035](https://arxiv.org/pdf/1803.03035), [Caltech](https://resolver.caltech.edu/CaltechAUTHORS:20180711-153433279) [V]
- "Control Barrier Functions and Input-to-State Safety with Application to Automated Vehicles" (arXiv 2206.03568) — ISSf 응용 — [arXiv 2206.03568](https://arxiv.org/pdf/2206.03568) [V-partial] (Alan et al.로 기억, U)
- Hsu, Hu, Fisac, "The Safety Filter: A Unified View of Safety-Critical Control in Autonomous Systems," Annual Review of Control, Robotics, and Autonomous Systems 2024 [U]; Wabersich et al., "Data-Driven Safety Filters," IEEE Control Systems Magazine 2023 [U].
- Funnel control 서베이(arXiv 2310.03449): CBF는 funnel control과 밀접히 관련(둘 다 안전-임계 제약 보장)되나 CBF는 비선형 동역학 모델과 정확한 상태 측정을 필요로 한다고 지적 — [arXiv 2310.03449 "Funnel control – a survey"](https://arxiv.org/pdf/2310.03449) [V-partial] **← "funnel" 용어 충돌 주의(Ilchmann 계열 funnel control은 시변 추적오차 경계를 뜻함)**

**로봇 기구학/추적오차/측정오차**
- Singletary, Kolathaya, Ames, "Safety-Critical Kinematic Control of Robotic Systems," IEEE L-CSS vol. 6, pp. 139–144, 2022 (arXiv 2009.09100), DOI 10.1109/LCSYS.2021.3050609 — 속도 기반 순수 기구학 CBF, 운동에너지를 포함한 CBF로 동역학 수준 안전 보장; 6-DOF 매니퓰레이터·cart-pole 시뮬레이션 — [arXiv 2009.09100](https://arxiv.org/abs/2009.09100v1), [dblp](https://dblp.org/rec/journals/csysl/SingletaryKA22) [V]
- **Molnar, Cosner, Singletary, Ubellacker, Ames, "Model-Free Safety-Critical Control for Robotic Systems," IEEE RA-L 2022 (arXiv 2109.09047)** — 축소차수 기구학 모델로 안전 속도를 계산하고 별도 추적제어기가 따라가는 2층 구조; 추적오차가 안정하고 λ > α이면 전체 시스템 안전; 초기 추적오차가 작고 추적이 빠를수록 보수성 감소; 외란 하에서 exponential ISSf로 superset 불변; Segway 시뮬, 드론·4족 하드웨어 — [arXiv 2109.09047](https://arxiv.org/pdf/2109.09047) [V] **← 사용자 "tracking-error-aware tightening"의 가장 가까운 선행연구**
- "Towards Data-Driven Model-Free Safety-Critical Control" (arXiv 2506.06931, 2025) — 실제로는 decay rate를 알기 어려워 α 수동 튜닝이 필요하다는 한계를 학습된 Lyapunov 함수와 확률적 안전조건으로 해결, UR5e에서 검증 — [deeppaper 요약 경유 arXiv 2506.06931](https://arxiv.deeppaper.ai/papers/2506.06931v1) [V-partial] **← NLF + tracking 기반 안전이라는 점에서 사용자 "NLF 활용" 계획과 직접 겹침**
- Dean, Taylor, Cosner, Recht, Ames, "Guaranteeing Safety of Learned Perception Modules via Measurement-Robust Control Barrier Functions," CoRL 2020, PMLR 155 (2021) (arXiv 2010.16001) — 측정→상태추정 모델 불확실성 하에서 MR-CBF 정의, 안전조건이 SOCP 제약(볼록), Segway 시뮬 — [PMLR v155 dean21a](https://proceedings.mlr.press/v155/dean21a.html), [arXiv 2010.16001](https://arxiv.org/pdf/2010.16001) [V]
- Cosner, Singletary, Taylor, Molnar, Bouman, Ames, "Measurement-Robust Control Barrier Functions: Certainty in Safety with Uncertainty in State," IROS 2021 [U] (arXiv 2104.14030로 기억).
- Cohen, Molnar, Ames, "Safety-Critical Control for Autonomous Systems: Control Barrier Functions via Reduced-Order Models," Annual Reviews in Control 2024 [U]; Taylor, Molnar, Ames 등 "Safe Backstepping with Control Barrier Functions," CDC 2022 [U].
- "Safe, Task-Consistent Manipulation with Operational Space Control Barrier Functions" (arXiv 2503.06736, 2025) — 매니퓰레이터의 operational-space CBF; 과제 일관성 유지 — [arXiv 2503.06736](https://arxiv.org/pdf/2503.06736) [V-partial] **← 사용자 "task-space pre-projection"과 비교 필수**
- (Backup CBF/gatekeeper류: Gurriet et al. "Scalable safety-critical control of robotic systems"(IEEE Access 2020?), Agrawal & Panagou "gatekeeper"(2023–24)) [U] — "검증 후 fallback(hold/backup)" 구조의 선행.

**원격조작용 CBF**: Q1의 Zhang et al. 2020, Bloom et al. 2026, 망막수술 HSC, Sato & Wada 2025 참조.

**학습정책(diffusion/imitation) 안전필터**
- Römer, Balletshofer, Thumm, Pavone, Schoellig, Althoff, "From Demonstrations to Safe Deployment: Path-Consistent Safety Filtering for Diffusion Policies," arXiv 2511.06385 (2025.11, v2 2026.03), ICRA 2026 채택 — 외부 안전기법이 학습 시 못 본 방향으로 행동을 바꿔 성능 저하를 일으킨다고 지적; 정책이 생성한 행동열로부터 계산한 궤적 위에서 path-consistent braking, set-based reachability로 안전 검증; CBF 같은 반응형 방법보다 과제 성공률 최대 68% 높음 — [arXiv 2511.06385](https://arxiv.org/abs/2511.06385) [V] **← "검증+정지(hold) fallback"과 "필터가 정책을 OOD로 민다"는 두 측면 모두 사용자와 겹침**
- "How to Train Your Latent Control Barrier Function: Smooth Safety Filtering Under Hard-to-Model Constraints" (LatentCBF, arXiv 2511.18606, 2025) — 잠재공간 CBF로 diffusion policy 필터링; Lipschitz 제약 margin 학습; 가방 들기 하드웨어에서 성공률 향상, 단 때때로 정책을 OOD로 밀어 성공률 저하 — [arXiv 2511.18606](https://arxiv.org/html/2511.18606v2) [V-partial]
- "To Do or Not to Do: Ensuring the Safety of Visuomotor Policies Learned from Demonstrations" (arXiv 2605.01201, 2026) — [arXiv 2605.01201](https://arxiv.org/pdf/2605.01201) [V-partial, 제목만]
- Xiao, Wang, Gan, Hasani, Lechner, Rus, "SafeDiffuser: Safe Planning with Diffusion Probabilistic Models," ICLR 2025 (arXiv 2306.00148, 2023) — denoising 과정에 finite-time diffusion invariance(CBF 유사) 삽입; 미로·보행·3D 매니퓰레이션 — [ICLR 2025 proceedings](https://proceedings.iclr.cc/paper_files/paper/2025/hash/f95606d8e870020085990d9650b4f2a1-Abstract-Conference.html), [arXiv 2306.00148](https://arxiv.org/abs/2306.00148v1) [V]
- Xiao et al., "BarrierNet: Differentiable Control Barrier Functions for Learning of Safe Robot Control," IEEE T-RO 2023 [U].
- SAFE-GIL (arXiv 2404.05249, 2024) — 런타임 필터 대신 데이터 수집 시 적대적 외란 주입; BRT 경계 근처에서 안전제어기로 override하는 least-restrictive 필터를 비교 대상으로 둠 — [arXiv 2404.05249](https://arxiv.org/html/2404.05249v2/) [V-partial]
- "Safety-Aware Imitation Learning via MPC-Guided Disturbance Injection" (arXiv 2508.03129) — [arXiv 2508.03129](https://arxiv.org/pdf/2508.03129) [V-partial, 제목만]

**Deadlock / undesired equilibria**
- Reis, Aguiar, Tabuada, "Control Barrier Function-Based Quadratic Programs Introduce Undesirable Asymptotically Stable Equilibria," IEEE L-CSS 5(2):731–736, 2021 (arXiv 2003.07819) — CBF-QP가 추가 평형을 만들고, 단일 볼록 unsafe set을 가진 선형계에서도 점근안정이 될 수 있는 명시적 조건 도출 — [arXiv 2003.07819](https://arxiv.org/pdf/2003.07819) [V]
- Reis & Aguiar, "On the Stability of Undesirable Equilibria in the Quadratic Program Framework for Safety-Critical Control" (arXiv 2402.08027, Automatica 투고) — deadlock-free 로봇 내비게이션 목표 — [arXiv 2402.08027](https://arxiv.org/pdf/2402.08027) [V]
- Grover, Liu, Sycara, "Deadlock Analysis and Resolution for Multi-Robot Systems," WAFR 2020 (Springer SPAR 2021, pp. 294–312; arXiv 1911.09146) — deadlock은 로봇에 대한 force-equilibrium으로 특성화, deadlock 집합은 비어있지 않고 유계이며 **안전집합 경계 위**에 위치; 피드백 선형화 기반 3단계 탈출 알고리즘, Khepera-IV 실험 — [arXiv 1911.09146](https://arxiv.org/pdf/1911.09146), [CMU RI](https://www.ri.cmu.edu/publications/deadlock-analysis-and-resolution-for-multi-robot-systems) [V]
- Grover, Liu, Sycara, "The Before, During, and After of Multi-Robot Deadlock" (arXiv 2206.01781, 2022; IJRR 2023로 기억 [U]) — [arXiv 2206.01781](https://arxiv.deeppaper.ai/papers/2206.01781v1) [V-partial]
- arXiv 2603.16074 (2026) — CBF 구현에서 sticking/sliding/deadlock과 연결된 "persistent boundary residence" 문제 — [arXiv 2603.16074](https://arxiv.org/pdf/2603.16074v1) [V-partial, 제목 미확인]

### Inferences
- 사용자의 "exact forward invariance of commanded state via FK verification": 명령 상태(관절 목표값)는 FK로 정확히 계산되므로 모델 불일치가 없다는 점에서 Agrawal & Sreenath 이산 CBF보다 **강한(검증 기반) 보장**이지만, "검증 후 안 되면 축소/정지"는 backup/shield/PACS-braking 계열과 구조적으로 같음. novelty는 "보장 대상을 명령 상태로 한정하고 실제 팁은 ε-tightening으로 위임"하는 **분리 구조의 명시성**에 둬야 함.
- 사용자 ρ_ε(a)=ρ(a−ε)−ε는 ρ가 a에 대해 비감소(구멍에서 멀어질수록 넓어짐)이면 ε-공 전체가 funnel 안에 있음을 보장하는 Minkowski erosion의 보수적 sufficient condition으로 성립(내 추론: |a′−a|≤ε, |r′−r|≤ε ⇒ r′ ≤ r+ε ≤ ρ(a−ε) ≤ ρ(a′)). Molnar 2022/ISSf/MR-CBF는 이를 h에 대한 margin(스칼라 tightening)으로 다루므로, 사용자는 "기하학적 funnel erosion + 오차예산 분해(서보+슬립+구멍자세+추적 ≤ clearance)"를 **삽입 clearance로 닫히는 정량 설계식**으로 제시하면 차별화 가능.
- 관절공간 deadlock(funnel 벽에서 QP 해가 0으로 멈춤)은 Reis 2021의 undesired equilibrium의 매니퓰레이터 인스턴스로 보일 위험이 큼 → "새 현상"이 아니라 "기존 이론의 인스턴스 + task-space 해법 + 닫힌형 capture 조건"으로 서술해야 안전.

### Gaps
- Bloom 2026, operational-space CBF(2503.06736), 2603.16074의 세부 방법(이산시간/추적오차/deadlock 처리 여부) 미확인.
- Cosner IROS 2021, Cohen 2024, Safe backstepping, backup CBF, gatekeeper의 서지정보 미검증.
- CBF를 peg-in-hole/삽입 funnel에 직접 적용한 논문은 검색에서 발견되지 않음(관련: 아래 Q5의 perception/physical funnel 논문).

---

## Q4. Lyapunov / 안정한 학습 정책 (SEDS, stable DS imitation, neural Lyapunov control, CBF/CLF 학습, contraction, Lyapunov-stable diffusion)

### Takeaway
"안정성 보장된 모방학습"은 SEDS(2011) 이후 Lyapunov 함수 공동학습(2022–2024), 다항식 DS, contraction 방법으로 이어졌고, 데이터로부터 CBF를 학습하는 방법(Robey 2020, Lindemann 2024, ICL 2025)도 있다. **Diffusion policy에 대한 무조건적 Lyapunov 안정성 증명은 찾지 못했고**, 가장 가까운 것은 조건부 ISS 분석인 Tube Diffusion Policy(2026)이다.

### Cited Findings
- Khansari-Zadeh & Billard, "Learning Stable Nonlinear Dynamical Systems With Gaussian Mixture Models," IEEE T-RO 27(5), 2011 (SEDS) [U]; 2211.08976 논문은 SEDS가 수작업 Lyapunov 함수를 필요로 했다고 서술 — [arXiv 2211.08976](https://arxiv.org/html/2211.08976) [V-partial]
- "Generating Stable and Collision-Free Policies through Lyapunov Function Learning" (arXiv 2211.08976; ICRA 2023로 기억 [U]) — Lyapunov 함수와 정책을 하나의 네트워크로 학습, 안정성 제약 하 학습, 시뮬+실로봇 매니퓰레이션 — [arXiv 2211.08976](https://arxiv.org/pdf/2211.08976) [V-partial]
- "Learning Lyapunov-Stable Polynomial Dynamical Systems through Imitation" (arXiv 2310.20605, CoRL 2023로 기억 [U]) — 다항식 정책 계수와 Lyapunov 후보를 공동 학습, 설계상 전역 점근안정, Kinova Gen3 Lite — [arXiv 2310.20605](https://arxiv.org/abs/2310.20605) [V]
- "Tube Diffusion Policy: Reactive Visual-Tactile Policy Learning for Contact-rich Manipulation" (arXiv 2604.23609, 2026) — 오차동역학용 Lyapunov 후보; diffusion이 누적 drift를 줄이는 주기적 보정, streaming 단계는 ISS만; 모방 정확도·보정 가정에 조건부 — [arXiv 2604.23609](https://arxiv.org/pdf/2604.23609) [V-partial] **← "tube"+contact-rich+Lyapunov로 사용자 NLF 계획과 겹칠 수 있음**
- "Fusion Dynamical Systems with Machine Learning in Imitation Learning: A Comprehensive Overview" (arXiv 2403.19916, 2024) — DS+ML 모방학습 서베이 — [arXiv 2403.19916](https://arxiv.org/pdf/2403.19916) [V-partial]
- "Riemannian Motion Policy Fusion through Learnable Lyapunov Function Reshaping" (arXiv 1910.02646, CoRL 2019로 기억) — [arXiv 1910.02646](https://arxiv.org/pdf/1910.02646) [V-partial]
- Chang, Roohi, Gao, "Neural Lyapunov Control," NeurIPS 2019 (arXiv 2005.00611) — NN 제어기와 Lyapunov 함수 공동학습 + SMT falsifier [U]
- Robey, Hu, Lindemann, Zhang, Dimarogonas, Tu, Matni, "Learning Control Barrier Functions from Expert Demonstrations," CDC 2020 (arXiv 2004.03315) — 안전 전문가 궤적에서 Lipschitz 가정 하 증명가능 안전 CBF 학습, 볼록 파라미터화 시 볼록 학습 — [arXiv 2004.03315](https://arxiv.org/pdf/2004.03315), [KTH PDF](https://people.kth.se/~dimos/pdfs/learningcbfs-7.pdf) [V; 저자 목록 일부 U]
- Lindemann, Robey 외, ROCBF(robust output CBF) 학습, IEEE Open Journal of Control Systems 2024 — 출력 피드백으로 확장 — [DOAJ](https://doaj.org/article/3c2fe38e54d74bdf8cb9d1e737ce7f38) [V-partial]
- "Learning Neural Control Barrier Functions from Expert Demonstrations using Inverse Constraint Learning" (arXiv 2510.21560, 2025) — [arXiv 2510.21560](https://arxiv.org/html/2510.21560) [V-partial]
- "Discriminative Barrier Functions for Safe Adversarial Imitation Learning from Observation" (arXiv 2607.13938, 2026) — state-only 관측에서 barrier와 모방정책 공동 복원 — [arXiv 2607.13938](https://arxiv.org/html/2607.13938v1) [V-partial]
- "Towards Data-Driven Model-Free Safety-Critical Control" (arXiv 2506.06931) — 학습 Lyapunov 함수로 model-free CBF의 α 문제 해결, UR5e (Q3 참조) [V-partial]
- Tsukamoto & Chung, "Neural Contraction Metrics for Robust Estimation and Control: A Convex Optimization Approach," IEEE L-CSS 2021; Tsukamoto, Chung, Slotine, "Contraction theory for nonlinear stability analysis and learning-based control: A tutorial overview," Annual Reviews in Control 2021 [U]
- Rana et al., "Euclideanizing Flows" (CoRL 2020); Urain et al., "ImitationFlow" (IROS 2020) — diffeomorphism 기반 안정 DS 학습 [U]

### Inferences
- 사용자가 NLF를 쓰려면 "학습 Lyapunov로 tracking 수렴률(λ)을 인증해 ε을 데이터로 추정 → ρ_ε 결정"이 자연스러운데, 2506.06931이 거의 같은 동기(α/λ 미지 → 학습 Lyapunov)를 다루므로 반드시 비교해야 함.
- Diffusion/flow 정책 자체의 Lyapunov 안정성 보장은 비어 있는 영역에 가깝지만 Tube Diffusion Policy가 조건부 분석으로 진입했으므로, "학습 정책 + CBF 명령필터 + NLF 인증 오차예산" 조합이 차별화 지점.

### Gaps
- Chang 2019, SEDS, Tsukamoto, Euclideanizing Flows, ImitationFlow, BarrierNet 서지 재검증 못함.
- "Lyapunov-stable diffusion"이라는 이름의 특정 논문은 찾지 못함.

---

## Q5. 초안 주장별 가장 가까운 선행연구와 차별화 가능성

### Takeaway
6개 주장 중 **(C1) CBF 기반 원격조작 VF, (C3) 추적오차 tightening 원리, (C4) CBF-QP deadlock 현상**은 선행연구가 강해 "원리"로는 novelty가 약하고, **funnel 기하의 구체 정식화·오차예산 닫힘식·닫힌형 capture 조건·human–filter deadlock 명명/분석·이산 FK 검증 기반 명령상태 정확 불변성의 분리 구조**를 저가 팔/peg 삽입에 묶은 조합이 방어 가능한 novelty다.

### Cited Findings (주장별 매핑)

**C1. 구멍축 주위 funnel 형 barrier (잡은 다리 끝점)**
- 가장 가까움: Bloom et al. ToH 2026 (CBF 햅틱 VF, 텔레매니퓰레이션) — [DOI](https://doi.org/10.1109/toh.2026.3655615) [V-partial]; Zhang et al. ToH 2020 — [arXiv 1911.03418](https://arxiv.org/pdf/1911.03418) [V]; Bowyer 2014 서베이 [U]; Rosenberg peg-board VF — [DTIC](https://apps.dtic.mil/sti/tr/pdf/ADA296363.pdf) [V-partial].
- Funnel 개념 충돌: funnel control (Ilchmann 계열; 서베이 [arXiv 2310.03449](https://arxiv.org/pdf/2310.03449)) [V-partial]; peg-in-hole "perception funnel → physical funnel" 2단계(94.4% vs 위치기반 30%) — [arXiv 2506.22766 "Robust Peg-in-Hole Assembly under Uncertainties via Compliant and Interactive Contact-Rich Manipulation"](https://arxiv.org/html/2506.22766) [V-partial]; Burridge, Rizzi, Koditschek "Sequential composition of dynamically dexterous robot behaviors" IJRR 1999, Tedrake LQR-Trees (funnel 비유) [U].
- 차별화: 축방향 좌표 a에 의존하는 반경 ρ(a)의 비원통형 안전집합을 **삽입 깊이에 따라 clearance로 수렴**하도록 설계하고 이를 이산시간 CBF로 집행하는 정식화는 검색에서 미발견.

**C2. FK 검증 + shrink/hold fallback으로 명령 상태의 정확한 forward invariance**
- 가장 가까움: Agrawal & Sreenath RSS 2017 — [RSS](https://roboticsproceedings.org/rss13/p73.html) [V]; PACS (검증+braking fallback, set-based reachability) — [arXiv 2511.06385](https://arxiv.org/abs/2511.06385) [V]; backup CBF/gatekeeper [U]; Singletary 기구학 CBF — [arXiv 2009.09100](https://arxiv.org/abs/2009.09100v1) [V].
- 차별화: 선형화된 CBF 조건이 아니라 다음 명령 관절값의 FK를 **직접 평가해 h(FK(q_{k+1}))≥0을 정확히 확인**하고, 실패 시 step 축소/정지로 항상 실현가능성(recursive feasibility 유사)을 보장 — 이 "검증형 이산 CBF" 서술은 단순하지만 명시적 정리로 제시하면 기여 가능. 단, "hold가 항상 안전"이라는 전제(이전 명령이 안전집합 내)는 귀납 논증으로 명시 필요.

**C3. 추적오차 인지 tightening ρ_ε(a)=ρ(a−ε)−ε와 오차예산**
- 가장 가까움: Molnar et al. RA-L 2022 — [arXiv 2109.09047](https://arxiv.org/pdf/2109.09047) [V]; Kolathaya & Ames ISSf L-CSS 2019 — [arXiv 1803.03035](https://arxiv.org/pdf/1803.03035) [V]; Dean et al. MR-CBF CoRL 2020 — [PMLR](https://proceedings.mlr.press/v155/dean21a.html) [V]; Cosner et al. IROS 2021 [U]; 2506.06931 (학습 Lyapunov로 tracking 인증) [V-partial]; tube MPC 일반 [U].
- 차별화: (i) 스칼라 h-margin이 아닌 funnel의 **기하학적 erosion**(ρ 비감소 조건 하에서 성립, 위 Q3 추론), (ii) ε를 서보·슬립·구멍자세·추적 오차의 합으로 분해해 **수용 clearance와 비교하는 설계 부등식** — 저가 팔의 정밀삽입 타당성 판정 도구라는 실용적 프레이밍.

**C4. Task-space pre-projection으로 관절공간 deadlock 제거 + 닫힌형 capture 조건 e ≤ r_b + |z_t|/k**
- 가장 가까움: Reis et al. L-CSS 2021 — [arXiv 2003.07819](https://arxiv.org/pdf/2003.07819) [V]; Reis & Aguiar 2402.08027 [V]; Grover et al. WAFR 2020 (deadlock 집합은 안전집합 경계 위) — [arXiv 1911.09146](https://arxiv.org/pdf/1911.09146) [V]; Operational-space CBF 2503.06736 — [arXiv](https://arxiv.org/pdf/2503.06736) [V-partial]; 2603.16074 boundary residence [V-partial].
- 차별화: 일반 deadlock 이론 대비, **삽입 funnel 기하에서 aim error·바닥 반경·깊이·이득으로 표현된 닫힌형 capture(수렴영역) 조건**은 검색에서 미발견. "deadlock 발견"이 아니라 "Reis/Grover 현상의 매니퓰레이터-삽입 인스턴스를 task-space 사전투영으로 해소하고 capture 조건을 도출"로 서술 권장.

**C5. Human–filter deadlock (신중한 조작자와 필터가 서로 기다림)**
- 가장 가까움: Nikolaidis et al. HRI 2017 — [arXiv 1701.07851](https://arxiv.org/abs/1701.07851) [V]; Abbink HSC conflict 2012/2018 [U]; Sato & Wada 2025 CBF+HSC (조이스틱/팔 동역학이 보조 강도 제한) — [arXiv 2511.19869](https://arxiv.org/abs/2511.19869) [V]; Zhang 2020 CBF 햅틱 피드백이 workload 감소 — [arXiv 1911.03418](https://arxiv.org/pdf/1911.03418) [V]; PACS·LatentCBF의 "필터 개입이 정책을 OOD로 밀어 성공률 저하"(학습정책 쪽 유사 현상) — [arXiv 2511.06385](https://arxiv.org/abs/2511.06385) [V], [arXiv 2511.18606](https://arxiv.org/html/2511.18606v2) [V-partial].
- 차별화: 이 현상을 **명명·정의하고 발생 조건(필터 보수성 × 조작자 속도 감소)을 분석하며 해소책(예: 필터 상태 피드백/햅틱 표시, 진행방향 바이어스)**을 제시한 논문은 미발견 → 가장 독창적일 가능성이 높은 주장. 단, 시뮬레이션만으로는 "인간" 현상 주장이 약하므로 최소한의 사용자 실험 또는 인간 모델(시뮬레이티드 조작자) 명시가 필요.

**C6. NLF·학습과의 결합**
- 가장 가까움: Chang et al. NeurIPS 2019 [U]; Robey et al. CDC 2020 — [arXiv 2004.03315](https://arxiv.org/pdf/2004.03315) [V]; 2506.06931 [V-partial]; Tube Diffusion Policy 2604.23609 [V-partial]; LatentCBF 2511.18606 [V-partial]; SafeDiffuser ICLR 2025 — [ICLR](https://proceedings.iclr.cc/paper_files/paper/2025/hash/f95606d8e870020085990d9650b4f2a1-Abstract-Conference.html) [V]; Real-to-Sim-to-Real residual copilot 2603.17016 (보조 하 시연 → diffusion 학습) [V-partial].
- 차별화: "CBF 필터 하에서 수집된 원격조작 시연으로 정책 학습 → 같은 필터를 정책 배포 시에도 사용 → NLF로 추적오차 ε 인증해 오차예산을 닫음"이라는 **teleop-to-policy 일관 안전 파이프라인**은 개별 조각은 있으나 통합된 형태는 미발견.

### Inferences
- 리스크 순위(높음→낮음): C1(Bloom 2026) > C3(Molnar 2022) > C4(Reis 2021) > C2(PACS/backup) > C6 > C5.
- 논문 서술 전략: "CBF 텔레오퍼레이션 VF" 일반론을 contribution 목록에서 빼고, (a) 삽입 funnel의 이산 검증형 집행, (b) 기하 erosion 기반 오차예산, (c) task-space 사전투영의 닫힌형 capture 조건, (d) human–filter deadlock 현상 정의·분석을 contribution으로 세우는 것이 안전.

### Gaps
- **최우선 확인 필요**: Bloom et al. ToH 2026 본문(이산시간/추적오차/삽입 여부), 2503.06736 operational-space CBF 본문, 2603.16074 본문, 2506.06931 본문.
- 삽입 작업에 CBF 또는 원뿔 VF를 쓴 원격조작 논문(특히 수술용 needle/trocar insertion의 RCM·cone constraint 문헌)은 이번 검색에서 다루지 못함 — "remote center of motion virtual fixture", "cone constraint needle insertion CBF"로 추가 검색 권장.
- [U] 표기 고전 문헌들은 인용 전 IEEE Xplore/DBLP로 재확인 필요.
