# A1. 실제(actual) 로봇 상태의 안전 보장: ERG / robust·tracking-error-aware CBF / closed-architecture / 지연·샘플링 CBF — 선행연구 지도

> 작성일: 2026-11-17. 검증 표기:
> - **[본문 확인]** 논문 본문(HTML/ar5iv)을 직접 읽고 확인한 내용
> - **[초록 확인]** arXiv 초록 페이지만 확인
> - **[스니펫]** 검색 결과 요약/스니펫으로만 확인 (원문 미확인, 재확인 필요)
> - 출처를 찾지 못한 내용은 각 절의 Gaps에 둠
>
> 우리 주장(포지셔닝용 요약): AgileX PiPER(위치제어 서보)에서 command→actual 툴팁 오차 ε(p95 6–9 mm, 속도에 따라 증가)가 있으므로, funnel형 CBF 가상 고정구는 **명령 팁만** 보장함. (1) 실기에서 ε(v) 측정, (2) w ≥ r_cmd + ε(v) + 축 추정 오차 라는 error-budget 부등식으로 허용 속도 스케줄과 축소 barrier 도출, (3) 손목 카메라 기반 tip-relative-to-hole 측정 + 엔코더 기반 서보 보상으로 ε 감소 → **실제 팁**에 대한 성공 보장/예측.

---

## Q1. ERG / reference governor를 매니퓰레이터·원격조작에 쓴 연구(2018–2026)와, 가상 고정구·삽입 작업과의 결합 여부

### Takeaway
ERG는 "사전 안정화된(pre-stabilized) 폐루프 + 그 위의 reference 관리"라는 구조 자체가 우리 문제(내부 서보 루프 위의 안전 필터)와 같고, Franka Panda 등 매니퓰레이터 실기 적용(장애물 회피, 관절/속도 제한, 접촉 시 에너지 제한)이 있다. 그러나 **ERG를 원격조작·햅틱 가상 고정구·삽입(peg-in-hole) 작업과 결합한 논문은 이번 조사에서 찾지 못함**. 또한 ERG는 보통 내부 루프 모델(Lyapunov 수준집합)을 알아야 실제 상태 보장을 주는데, 측정한 ε(v) 같은 경험적 오차 모델을 쓰는 사례는 찾지 못했다.

### Cited Findings
- **Gautam, Briscoe-Martinez, Mohan, Nechyporenko, Roncone, Nicotra, "Compliant Explicit Reference Governor for Contact Friendly Robotic Manipulators," arXiv:2504.09188 (v1 2025-04-12, v2 2026-05-19), IFAC World Congress 2026 채택.** 고수준 플래너와 저수준 제어기 사이의 모듈형 계층(CERG)이 운용 제약을 강제하고 자유운동↔접촉 전환을 관리하며, 접촉 시 팔이 가진 총 에너지를 제한함. 접촉이 없으면 성능 저하 없음. 시뮬레이션+하드웨어 실험 있음(로봇 기종은 초록에 없음). 원격조작/삽입 언급 없음. **[초록 확인]** — [arXiv:2504.09188](https://arxiv.org/abs/2504.09188)
- 이전 ERG 버전은 접촉을 fault로 취급해 로봇을 정지시켰고, CERG가 이를 완화한다는 설명. **[스니펫]** — [arXiv:2504.09188 PDF](https://arxiv.org/pdf/2504.09188)
- **Merckaert et al., "Real-time motion control of robotic manipulators for safe human–robot coexistence," Robotics and Computer-Integrated Manufacturing, 2022 (Feb).** Franka Emika Panda에서 actuator saturation, 관절·속도 제한, 정적 장애물 환경의 충돌 회피를 ERG로 보장. **[스니펫]** — [British Library 레코드](https://eld.bl.uk/catalog/100145401607_0x000001); 관련 ULB 학위논문 [Merckaert, Kelly](https://difusion.ulb.ac.be/vufind/Record/ULB-DIPOT:oai:dipot.ulb.ac.be:2013/335072/TOC)
- ERG 정의: "최적화 없는(optimisation-free) reference 관리 기법으로, 제어 문제를 pre-stabilisation과 reference management 하위문제로 분리". **[스니펫]** — [IROS 2020 CoBaRoP 워크숍 초록 (Merckaert)](https://iros2020-workshop-cobarop.gitlab.io/abstracts/3466_CobaRoP_EA_Merckaert.pdf)
- "Constrained Control of Robotic Manipulators using the Explicit Reference Governor" (Nicotra 그룹 학회 논문, CU Boulder). **[스니펫, 서지 상세 미확인]** — [CU Experts](https://experts.colorado.edu/display/pubid_249644); [Nicotra 페이지](https://www.colorado.edu/faculty/nicotra/node/119)
- **"Control Barrier Function for Linearizable Systems with High Relative Degrees from Signal Temporal Logics: A Reference Governor Approach," arXiv:2309.08813.** ERG를 "사전 안정화된 시스템에서 제약을 만족하는 보조 reference를 생성하는 효율적 설계 기법"으로 기술하고 CBF와 결합. 로봇 원격조작 적용은 아님. **[스니펫]** — [arXiv:2309.08813](https://arxiv.org/pdf/2309.08813)
- "explicit reference governor" + teleoperation/haptic/shared control 검색에서 결합 사례 없음; 대신 CBF로 운영자 입력을 수정하는 햅틱 공유제어(망막 수술, 상호작용 힘 제약) 논문이 가장 가까운 개념적 대응. **[스니펫]** — [Haptic Shared Control Framework with Interaction Force Constraint Based on CBF for Teleoperation (ResearchGate)](https://www.researchgate.net/publication/387993345_Haptic_Shared_Control_Framework_with_Interaction_Force_Constraint_Based_on_Control_Barrier_Function_for_Teleoperation)
- 원격조작 제약 최적화 계열(수술용, 가상 고정구 항을 분리한 목적함수, 2018년경)도 reference-governor식 접근에 가까우나 ERG는 아님. **[스니펫]** — [par.nsf.gov 10113190](https://par.nsf.gov/servlets/purl/10113190)

### Inferences
- ERG의 "pre-stabilized 폐루프 + reference 필터" 구조는 PiPER의 "닫힌 위치 서보 + 우리가 보내는 명령" 구조와 정확히 같다. 따라서 우리 방법은 **"측정 기반(data-driven) ERG의 한 형태"**로 포지셔닝 가능: ERG가 Lyapunov 수준집합으로 "reference ↔ 실제 상태 최대 편차"를 상계하는 자리를, 우리는 실측 ε(v)(p95)로 대체한다.
- ERG의 navigation field / dynamic safety margin 개념(Nicotra–Garone)은 "속도가 빠를수록 여유가 줄어 reference 변화율을 제한"하는 것과 대응 → 우리의 허용 속도 스케줄 v ≤ ε⁻¹(w − r_cmd − e_axis)는 ERG의 dynamic safety margin과 수학적으로 유사한 역할. 리뷰어가 "이건 ERG의 특수 경우"라고 할 수 있으니 관련연구에서 명시적으로 대비해야 함.
- ERG + 가상 고정구 + 삽입 + 원격조작의 조합은 이번 조사 범위에서 공백(open)으로 보임.

### Gaps
- Nicotra & Garone, "The Explicit Reference Governor: A General Framework for the Closed-Form Control of Constrained Nonlinear Systems," IEEE Control Systems Magazine, 2018 — 정본 서지/DOI를 이번에 직접 확인하지 못함(기억 기반; 인용 전 확인 필요).
- Merckaert 2022의 ERG가 Franka의 내부 토크 루프를 어떻게 모델링했는지(실제 상태 보장 여부) 원문 미확인.
- CERG 하드웨어 기종 및 "provable guarantees"가 실제 상태에 대한 것인지 원문 미확인.
- ERG를 원격조작(haptic master–slave)에 적용한 논문은 IEEE Xplore 직접 검색이 필요(웹 검색에서는 미발견).

---

## Q2. Robust / tracking-error-aware CBF 및 closed-architecture CBF — 하드웨어에서 측정한 "추종오차 vs 속도" 모델로 속도 제한을 도출한 연구가 있는가

### Takeaway
**가장 가까운 이론적 선행연구는 Molnar et al. RA-L 2022 (arXiv:2109.09047)**: 안전 속도를 CBF로 만들고 내부 추종기가 지수적으로 추종한다고 가정하면, 추종오차 Lyapunov 함수 V를 마진으로 넣은 동적 안전집합 h_V = −V + α_e·h 를 통해 **실제 configuration q(t)**의 안전을 증명(조건 λ > α). **가장 가까운 closed-architecture 선행연구는 Zhang et al. arXiv:2512.05292 (Mechatronics 채택)**: 수정 불가 내부 루프를 외란으로 묶어 ESO로 추정하고 오차 상계 Γ를 robust HOCBF 마진으로 사용, PUMA 500 실기 가상벽 실험. 그러나 **두 논문 모두 오차 상계를 "명령 속도의 함수"로 모델링하지 않았고, 실측 ε(v)에서 속도 스케줄을 역산하지도 않았다.** 이 조합을 한 논문은 찾지 못함 → 우리 주장의 핵심 차별점은 유지되나, 이론적 골격(오차 마진으로 barrier 축소, 추종 속도 > barrier 접근 속도)은 이미 존재하므로 "새 이론"이 아니라 "측정 기반 실증·설계 절차"로 포지셔닝해야 안전.

### Cited Findings

**(a) Molnar, Cosner, Singletary, Ubellacker, Ames, "Model-Free Safety-Critical Control for Robotic Systems," IEEE RA-L 2022 (ICRA 2022 발표), arXiv:2109.09047** — **[본문 확인 (ar5iv)]** — [arXiv:2109.09047](https://arxiv.org/abs/2109.09047), [ar5iv](https://ar5iv.labs.arxiv.org/html/2109.09047)
- 설정: 축소모델(kinematic) CBF로 안전 속도 q̇_s 생성 → 플랫폼별 속도 추종기로 추종.
- 가정(Assumption 2): 추종오차 ė = q̇ − q̇_s 에 대해 Lyapunov 함수 V(q, ė)가 존재하고 V̇ ≤ −λV (지수 추종). 에너지 기반 V = sqrt(½ ėᵀD(q)ė) 사용.
- Theorem 3: h_V = −V + α_e·h(q), α_e = (λ−α)k₁/C_h 로 정의된 동적 안전집합에서 시작하고 λ > α 이면 **실제 q(t)가 원래 안전집합 S에 머무름**. 대가: 초기조건 h(q₀) ≥ V₀/α_e (추종오차만큼 여유 필요).
- Corollary 1 (ISSf): 추종기가 이득 ι로 ISS이면 γ = ι/α 로 확대된 집합 S_d = {h + γ(‖d‖∞) ≥ 0}에서 안전(input-to-state safety).
- 해석(논문 자체): λ > α는 "추종이 barrier 접근 속도보다 빨라야 함". α를 작게 하면 안전하지만 보수적.
- 하드웨어: Segway(고충실도 시뮬), 레이싱 쿼드로터(400 Hz, 모션캡처), Unitree A1 사족보행 실기. **매니퓰레이터 실기·삽입·원격조작 없음.** 오차 상계를 실측 속도 함수로 식별하지 않음(λ는 이득·관성 경계로 정함).

**(b) Zhang, Chen, Mvogo Ahanda, Richter, Lv, Hu, Lin, "Unified Disturbance Aware Safe Kinematic Control for Closed-Architecture Robots," arXiv:2512.05292 (v1 2025-12-04, v3 2026-07-20), *Mechatronics* 채택** — **[본문 확인, HTML 앞 100k자]** — [arXiv:2512.05292](https://arxiv.org/abs/2512.05292), [HTML](https://arxiv.org/html/2512.05292)
- 설정: 사용자가 수정할 수 없는 "imperfect, unmodifiable, uncertain" 내부 토크 루프를 가진 상용 로봇; 외부 루프에서 위치/속도 명령만 접근 가능. 외부 루프에 disturbance rejection + robust CBF add-on.
- 오차 모델: 파라미터 오차·마찰·외력·미지 내부루프 항 Ψ를 총 외란 f로 묶고 ESO로 추정; 추정오차 상계 Γ(ω_o, T_s)는 관측기 대역폭·샘플링 시간·외란 미분 Lipschitz 상수에 의존. 추종오차는 UUB.
- CBF: 상대차수 2 HOCBF(h = y − y₀, γ₁ = γ₂ = 10)에 외란 추정치를 더하고 |L_g L_ψ h|·Γ를 robust 마진으로 차감하는 QP. ISSf가 아니라 마진 기반 robust CBF.
- 보장 대상: 명목+외란 모델의 상태 x = [q, q̇] (즉 실제 상태 모델) — 추정오차가 Γ 이내라는 조건부.
- 하드웨어: PUMA 500 (첫 3관절, 손목 중심 위치), dSPACE 1103, 1 kHz, 고정 PD 내부루프. 가상벽(y = −0.1 m, 페이로드 1/1.5/2 kg, 웨이스트 관절 6 V 외란), z 하한(중력 외란). 상계 미적용 시 최소 h ≈ −0.37 mm(제안) vs −0.60 mm(DOB-CBF), 상계 적용 시 최소 h = 26.1 mm vs 56.8 mm(제안이 덜 보수적).
- **실기에서 Γ는 공식이 아니라 관측기 출력의 유한차분 데이터로 추정** → "하드웨어 데이터에서 오차 상계를 얻는다"는 점은 우리와 일부 겹침. 단, 상계가 **속도 의존이 아니라 상태·입력 전역에서 균일**하게 가정됨, 속도 스케줄 도출 없음, 삽입/원격조작/가상 고정구 아님.
- 논문 내 샘플링 시간 표기 불일치(1 ms vs "11 ms / 11 kHz") 존재 — 인용 시 주의.
- 이 논문은 Molnar et al.이 "내부 루프가 즉시 완벽 추종한다고 가정"했다고 비판하며 차별화함(저자들의 해석; 위 (a) 본문 확인 결과 Molnar는 실제로 지수 추종 가정 하 추종오차 마진을 다루므로, 이 비판은 다소 과장된 것으로 보임).

**(c) Singletary, Kolathaya, Ames, "Safety-Critical Kinematic Control of Robotic Systems," IEEE Control Systems Letters vol. 6 (2022) pp. 139–144, arXiv:2009.09100** — **[스니펫]** — [arXiv:2009.09100](https://arxiv.org/abs/2009.09100v1), [NSF PAR](https://par.nsf.gov/biblio/10281469-safety-critical-kinematic-control-robotic-systems)
- 순수 kinematic 속도 기반 CBF 구현을 보인 뒤, 운동에너지를 포함한 CBF로 동역학 수준 안전을 보장하는 정식화를 제안. 결과는 **시뮬레이션만**(6-DoF 매니퓰레이터, cart-pole).

**(d) Kolathaya & Ames, "Input-to-State Safety With Control Barrier Functions," IEEE L-CSS 2019, arXiv:1803.03035** — 입력 외란 하에서 안전집합이 외란 크기에 비례해 확대된 집합의 불변성을 보장(ISSf). **[스니펫]** — [alphaxiv 1803.03035](https://www.alphaxiv.org/abs/1803.03035.md)

**(e) 매니퓰레이터 CBF에서 "저수준 추종이 안전 속도를 항상 만족한다"는 가정에 대한 비판** — "Safe, Task-Consistent Manipulation with Operational Space Control Barrier Functions," arXiv:2503.06736: 기존 연구는 저수준 추종기가 안전 속도 명령을 항상 맞출 수 있다고 가정했으나, 토크 한계가 있는 동적 운동에서는 그렇지 않다고 지적. **[스니펫]** — [arXiv:2503.06736](https://arxiv.org/html/2503.06736.pdf)

**(f) 기타 관련(오차 경계 + barrier)**
- "Learning-Based Progressive Barrier Control for Robot Manipulators with Initial Errors Outside Prescribed Tracking Bounds," arXiv:2503.14669: 관절 위치오차에 직접 barrier를 걸고 완화된 경계를 정해진 시간 내 목표 허용오차로 수축; 학습 항으로 RMS 추종오차 중앙값 45.1% 감소. (저수준 추종 성능 측면 — 우리 (3) ε 감소와 관련) **[스니펫]** — [arXiv:2503.14669](https://arxiv.org/html/2503.14669)
- Multi-rate 설계: 저수준 추종오차 상계를 고수준(저차원 모델) 플래너의 안전 마진으로 사용. **[스니펫]** — [Multi-Rate Control Design Leveraging CBFs and MPC Policies (ResearchGate)](https://www.researchgate.net/publication/342763869_Multi-Rate_Control_Design_Leveraging_Control_Barrier_Functions_and_Model_Predictive_Control_Policies)

**(g) 지연·샘플링(sampled-data / input delay) CBF**
- Breeden, Garg, Panagou: 이산 시점에만 제어가 갱신될 때 안전집합 전방불변성 조건을 제시, 조건이 control-affine이라 QP에 포함 가능, 기존보다 덜 보수적이라고 주장. **[스니펫]** — [NSF PAR 10492729](https://par.nsf.gov/servlets/purl/10492729), [Breeden 발표자료](https://public.websites.umich.edu/~jbreeden/Videos/CBFs%20for%20Sampled-Data%20Systems.pdf)
- Singletary, Chen, Ames, "Control Barrier Functions for Sampled-Data Systems with Input Delays," CDC 2020: 알려진 지연을 robust 정식화보다 덜 보수적으로 처리. **[스니펫]** — [Caltech Authors](https://resolver.caltech.edu/CaltechAUTHORS:20200707-105249603)
- Garg, Usevitch, Breeden, Black, Agrawal, Parwana, Panagou, CBF 실무 과제 튜토리얼(zero-order hold 등 포함). **[스니펫]** — [arXiv:2312.16719 (ar5iv)](https://ar5iv.labs.arxiv.org/html/2312.16719) *(검색 결과 문맥상 이 링크로 추정; 제목·ID 일치 재확인 필요)*
- Kiss, Daş, Molnar, Ames (2026 arXiv): 입력 지연이 있는 비선형계에 대해 동적으로 정의된(적분형) 제어기를 쓰는 안전-임계 제어 프레임워크. **[스니펫, arXiv ID 미확인]** — 검색 요약만 확인([검색 결과 중 arXiv:2603.24566로 추정](https://arxiv.org/html/2603.24566v1), 재확인 필요)
- "Sampling-Aware Control Barrier Functions for Safety-Critical and Finite-Time Constrained Control," arXiv:2511.11897. **[스니펫, 내용 미확인]** — [arXiv:2511.11897](https://arxiv.org/html/2511.11897v1)

**(h) Bloom et al. IEEE ToH 2026 (사용자가 지정한 근접 참고문헌)**
- Robert Bloom, Dylan Hirsch, Sylvia Herbert, Tania K. Morimoto, "Haptic Virtual Fixtures for Telemanipulation Using Control Barrier Functions," IEEE Transactions on Haptics, vol. 19, no. 1, pp. 119–135, 2026, DOI 10.1109/TOH.2026.3655615, PMID 41553885. CBF로 성능–안전 trade-off를 조절할 수 있는 가상 고정구 아키텍처 설계; 모바일 매니퓰레이터에서 (시뮬레이션된) 온도 스캔 과제로 사용자 성능 연구. **[스니펫]** — [DOI](https://doi.org/10.1109/toh.2026.3655615), [PubMed 41553885](https://pubmed.ncbi.nlm.nih.gov/41553885/)
- 전문(IEEE Xplore, PubMed) 접근 실패 → **무엇을 보장하는지(명령 vs 실제 상태), 내부 추종오차 처리 여부는 미확인.** arXiv 판은 발견하지 못함.

### Inferences
- **리스크 평가 (우리 주장을 이미 한 논문?)**: 이번 조사 범위에서 "실기에서 command→actual 팁 오차를 속도 함수 ε(v)로 측정 → 허용 오차 예산 부등식으로 속도 스케줄 + 축소 barrier 도출 → 삽입 성공 예측"을 모두 한 논문은 **발견하지 못함**. 단 부분 겹침 리스크:
  - **중간 리스크 — Molnar 2022 (2109.09047)**: h_V = −V + α_e·h 는 "추종오차에 비례해 barrier를 축소"하는 것과 등가이며, λ > α 조건은 "속도/접근률 제한"과 같은 역할. 우리 (2)의 이론적 골격이 여기서 이미 증명된 형태로 존재 → 우리 기여는 "Lyapunov 기반 상계 대신 **위치제어 서보의 실측 task-space p95 오차 ε(v)**로 마진을 설정"하는 실증·설계 절차로 명시해야 함. 또한 Molnar는 속도 추종 오차(ė)를 다루고, 우리는 위치 서보의 **팁 위치 오차**(기구학 오차·백래시·컴플라이언스 포함)를 다룬다는 점이 차이.
  - **중간 리스크 — Zhang 2025/26 (2512.05292)**: closed-architecture + robust CBF + 실기 데이터로 오차 상계 추정 + 가상벽. 차이: 상계가 속도 무관(균일), 토크 내부루프의 PUMA(고급 실험 플랫폼), 단일 가상벽, 삽입/원격조작/성공예측 없음, ESO로 외란을 보상(우리 (3)의 "엔코더 기반 서보 보상"과 목적이 유사 — 관련연구에 반드시 언급).
  - **낮은 리스크 — Singletary 2022, Kolathaya 2019, sampled-data CBF**: 이론/시뮬 중심, 측정 기반 속도 스케줄 없음.
  - **미확인 리스크 — Bloom 2026 ToH**: CBF 가상 고정구 + 원격조작이라는 "응용"이 가장 가깝지만 전문 미확인. 보장 대상이 명령 상태일 가능성이 높아 보이나(가상 고정구 문헌 일반 관행) **추정일 뿐** — 반드시 원문으로 확인 필요.
- 우리 주장에서 PiPER의 오차가 속도 증가 함수라는 관찰은, Molnar 식으로 보면 V ∝ ‖ė‖ 가 명령 속도/가속도에 따라 커지는 것과 대응 → ε(v)를 ISSf의 γ(‖d‖)를 경험적으로 식별한 것으로 해석할 수 있다(이 프레이밍은 리뷰어 설득에 유리).
- PiPER는 위치 명령 → 서보(내부 루프 비공개) 구조이므로 "closed-architecture"에 정확히 해당. Zhang 2025는 토크 내부루프가 있는 PUMA를 "closed"로 취급했지만 실제로는 dSPACE에서 PD를 구현한 실험실 플랫폼이라, **진짜 상용 저가 서보 팔**에서의 실증은 우리 쪽의 차별점이 될 수 있음.
- 지연/샘플링 CBF는 ε(v)가 속도에 비례해 커지는 한 가지 물리적 원인(명령 지연 τ → 오차 ≈ v·τ)을 설명하는 이론적 근거로 인용 가능. 우리 측정에서 ε(v)가 대략 선형이면 "유효 지연"으로 해석해 sampled-data/delay CBF와 연결할 수 있음(추론).

### Gaps
- Alan, Taylor, He, Orosz, Ames의 **Tunable ISSf CBF** (L-CSS 2022 추정), Taylor, Ong, Cortés, Ames의 **Projection-to-State Safety** (L-CSS 2021 추정), Cosner et al. **Measurement-Robust CBF** (CDC 2021 추정)는 이번에 원문·ID를 확인하지 못함 — 기억에 의존한 존재 정보이므로 인용 전 확인 필요.
- Cohen, Molnar, Ames의 reduced-order model 기반 CBF 리뷰(Annual Reviews 계열 추정)도 미확인.
- "추종오차를 속도 함수로 하드웨어에서 식별해 CBF 마진/속도 제한에 넣은" 논문은 이번 검색에서 발견되지 않음 — 다만 검색 횟수 제약(약 15회)으로 IEEE Xplore 전수 검색은 못 함. "tube margin proportional to velocity", "speed-dependent tracking error CBF" 등 추가 검색 권장.
- 2512.05292 HTML 마지막 약 15k자(참고문헌 일부)는 읽지 못함.
- Bloom 2026 ToH 전문 미확인 — 보장 대상·추종오차 처리·하드웨어 상세 모두 공백.

---

## Q3. 시험 전에 error budget으로 작업(삽입) 성공을 예측한 연구

### Takeaway
"팁 위치오차 < peg–hole clearance 이면 성공"이라는 기준과 "clearance 대비 성공률" 곡선, "허용 오차 영역(tolerance area)" 경험적 추정은 존재하지만, **CBF/가상 고정구 안전 필터 + 측정한 command→actual 오차 모델로부터 시험 전에 성공을 예측하는 닫힌 형태 예측식은 찾지 못함**. 우리 (2)의 w ≥ r_cmd + ε(v) + e_axis 부등식은 조립 공차 분석(tolerance stack-up)과 robust CBF를 연결하는 지점으로, 공백에 가까움.

### Cited Findings
- **"Computing Robust Inverse Kinematics Under Uncertainty," arXiv:1910.10852**: 삽입 전 자세에서 peg 팁 위치오차가 peg–hole clearance보다 작으면 성공으로 정의하고, 최적 IK 해에 대해 clearance 대비 성공률을 그려 로봇이 주어진 공차를 감당할 수 있는지 판단. **[스니펫]** — [arXiv:1910.10852](https://arxiv.org/pdf/1910.10852)
- **"Benchmarking Off-The-Shelf Solutions to Robotic Assembly Tasks," arXiv:2103.05140**: 과제별로 주입한 자세 오차 하에서 삽입이 성공하는 2D "tolerance area"를 경험적으로 추정; 과제별 난이도 차가 크고 부품 마모로 반복 시 쉬워질 수 있음. **[스니펫]** — [arXiv:2103.05140](https://arxiv.org/pdf/2103.05140)
- 탐색 전략 서베이(arXiv:2404.03943): 허용 오차가 위치 불확실성보다 크면 탐색 단계 생략 가능, 고정밀 작업은 탐색 필요. **[스니펫]** — [arXiv:2404.03943](https://arxiv.org/pdf/2404.03943)
- FORGE: 0.5 mm clearance 과제에서 측방 탐색이 필요한 위치 불확실성 하 성공률 보고. **[스니펫]** — [FORGE paper](https://noseworm.github.io/forge/static/forge_paper.pdf)
- 강화학습 고정밀 조립(clearance 약 10–20 µm, 기울기·초기 오프셋 조합별 성공률). **[스니펫]** — [arXiv:1708.04033](https://arxiv.org/pdf/1708.04033)

### Inferences
- 우리 부등식의 "성공 조건 = 팁 오차 < 허용폭" 자체는 1910.10852 등에서 이미 쓰이는 표준 기준이므로 신규성으로 주장하면 안 됨. 신규성은 (i) 그 오차를 **안전 필터 아래 실제 팁 오차 ε(v)**로 측정하고, (ii) 이를 **CBF barrier 축소와 속도 스케줄**로 역산하며, (iii) 원격조작 가상 고정구에서 **시험 전 성공률 예측 → 실험 검증**까지 닫는 데 있음.
- 2103.05140의 "tolerance area"는 우리 w(허용폭)의 경험적 대응물 → w를 기하학적 clearance가 아니라 chamfer/compliance 포함 실측 허용폭으로 정의할 근거로 인용 가능.
- 성공 예측을 p95 ε로 하면 "≥95% 성공" 같은 확률적 예측이 되며, 이는 Cosner 등 확률적 CBF 계열과 연결 가능(추론, 해당 문헌 미확인).

### Gaps
- tolerance stack-up(조립 공차 분석)과 로봇 정확도(ISO 9283 accuracy/repeatability)를 결합해 삽입 성공률을 사전 예측한 산업/계측 문헌은 이번 검색에서 다루지 못함.
- 원격조작 + 가상 고정구 + 삽입 성공률 사전 예측을 한 논문은 발견하지 못함(검색 범위 한계 포함).

---

## Q4. 가장 가까운 논문별 비교표 (설정 / 방법 / 보장 / 하드웨어 / 우리와의 차이)

### Takeaway
가장 가까운 3편은 Molnar 2022(이론 골격), Zhang 2025/26(closed-architecture 실기), Bloom 2026(응용: CBF 가상 고정구 원격조작). **"이미 우리가 제안한 것을 한" 논문은 확인되지 않았으나, Molnar와 Zhang은 부분 겹침(중간 리스크), Bloom은 원문 미확인(미정 리스크)**.

### Cited Findings
| 논문 | 설정 | 방법 | 보장 대상 | 하드웨어 | 우리와의 차이 | 검증 |
|---|---|---|---|---|---|---|
| Molnar et al., RA-L 2022, [arXiv:2109.09047](https://ar5iv.labs.arxiv.org/html/2109.09047) | 축소모델 안전 속도 + 속도 추종기 | h_V = −V + α_e h, λ>α; ISSf 확장 | **실제 q(t)** (지수 추종 가정) | Unitree A1, 쿼드로터 실기; Segway 시뮬 | 매니퓰레이터/삽입/원격조작 없음; 오차상계를 Lyapunov로(실측 ε(v) 아님); 속도 오차(ė) vs 우리 팁 위치 오차 | 본문 확인 |
| Zhang et al., Mechatronics(채택), [arXiv:2512.05292](https://arxiv.org/html/2512.05292) | 수정 불가 내부루프, 외부 kinematic 명령 | ESO 외란추정 + 마진형 robust HOCBF | 모델 상태 [q, q̇] (추정오차 ≤ Γ 조건부) | PUMA 500 (3관절), 1 kHz | Γ 속도 무관·균일; 단일 가상벽; 삽입/원격조작/성공예측 없음 | 본문 확인 |
| Singletary et al., L-CSS 2022, [arXiv:2009.09100](https://arxiv.org/abs/2009.09100v1) | kinematic CBF → 동역학 안전 | 운동에너지 포함 CBF | 동역학 수준 | 시뮬만 (6-DoF 팔, cart-pole) | 실기 없음, 측정 기반 마진 없음 | 스니펫 |
| Gautam et al. (Nicotra), IFAC WC 2026, [arXiv:2504.09188](https://arxiv.org/abs/2504.09188) | 플래너–저수준 제어기 사이 ERG | 접촉 시 에너지 제한 CERG | "provable guarantees"(대상 미확인) | 하드웨어 있음(기종 미확인) | 원격조작/가상고정구/삽입/측정 ε 없음 | 초록 확인 |
| Merckaert et al., RCIM 2022, [BL 레코드](https://eld.bl.uk/catalog/100145401607_0x000001) | 인간–로봇 공존 | ERG | 관절·속도·충돌 제약 | Franka Panda | 원격조작/삽입 없음 | 스니펫 |
| Bloom, Hirsch, Herbert, Morimoto, IEEE ToH 2026, [DOI 10.1109/TOH.2026.3655615](https://doi.org/10.1109/toh.2026.3655615) | 원격조작 햅틱 가상 고정구 | CBF 기반 VF, 성능–안전 trade-off 조절 | **미확인** | 모바일 매니퓰레이터, 시뮬 온도스캔 과제 사용자 연구 | 삽입·실제 팁 오차 예산·속도 스케줄 여부 미확인 | 스니펫 |
| arXiv:2503.06736 (OSC-CBF) | 매니퓰레이터 operational-space CBF | — | — | — | "저수준 추종이 안전속도를 항상 맞춘다"는 가정 비판 → 우리 문제의식의 근거로 인용 가능 | 스니펫 |

### Inferences
- 관련연구 서술 권장 프레이밍: "기존 robust/ISSf CBF와 ERG는 내부 루프 오차 상계를 **모델(Lyapunov/관측기)로부터** 얻고 대개 **속도 무관 상수**로 둔다. 우리는 저가 위치제어 팔에서 이 상계가 **명령 속도에 강하게 의존**함을 실측하고, 이를 barrier 축소와 속도 스케줄로 직접 변환하여 **실제 팁** 기준 삽입 성공을 사전 예측·검증한다."
- 실험 설계상 Molnar의 λ>α 조건과 대응되는 실측 지표(예: 서보 대역폭 vs funnel 접근률)를 함께 보고하면 이론 문헌과의 연결이 명확해짐(추론).

### Gaps
- Bloom 2026의 원문 확인이 최우선 후속 작업(IEEE Xplore 접근 필요). 특히 (i) CBF가 명령 상태에 걸렸는지 실제 상태에 걸렸는지, (ii) 로봇 추종오차를 언급/보정했는지, (iii) 실기 여부.
- Nicotra 그룹의 ERG 원격조작 응용 존재 여부, Ames 그룹의 매니퓰레이터 실기 ISSf 사례(예: 2022–2026 Franka/UR 실험) 존재 여부는 추가 검색 필요.
