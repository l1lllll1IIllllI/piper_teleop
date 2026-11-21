# B. 교시(teleop demo) 수집 중 보조(assistance)가 모방학습 데이터 품질과 정책 성능에 미치는 영향

> 범위: shared autonomy / copilot / virtual fixture / safety filter / residual assist / motion scaling을 켠 채 수집한 시연으로 IL 정책(ACT, Diffusion Policy 등)을 학습한 연구, 시연 품질과 정책 성능의 관계, 카메라 기반 teleop과 leader-follower/VR 비교. 2020–2026, 최신순.
> 검증 표기: **[V]** = 이번 세션에서 arXiv abs/HTML 본문을 직접 열어 확인함. **[S]** = 검색 스니펫이나 2차 요약만 확인함. **[M]** = 이번 세션에서 확인하지 못한 배경지식(인용 전 재확인 필요).
> 작성일: 2026-11-17

---

## Q1. 보조를 켜고 시연을 수집해 IL 정책을 학습한 연구: assisted와 unassisted 시연을 하위 정책 성공률로 비교했는가?

### Takeaway
비교한 연구가 **이미 있다**. 가장 가까운 것은 Sha et al. 2026 (Real-to-Sim-to-Real Shared Autonomy, arXiv 2603.17016)이다. NIST 보드의 peg insertion, gear meshing, nut threading에서 RL로 학습한 residual copilot을 켜고 수집한 시연으로 Diffusion Policy를 학습했고, gear meshing 삽입 성공이 0/20에서 9/20으로 올랐다. 즉 "보조 시연이 더 나은 정책으로 이어진다"는 주장 자체는 새롭지 않다. 차별점은 다음에 있어야 한다. (1) 고가의 GELLO+xArm+F/T 센서 대신 **저가 PiPER와 markerless 카메라 teleop**, (2) 학습된 copilot이 아니라 **기하학적으로 보장된 funnel/virtual fixture**(실제 공구 끝 기준), (3) **삽입 뒤 체결(screwing)까지 이어지는 IKEA 조립**, (4) 접촉력과 smoothness를 정량으로 측정하는 품질 지표, (5) ACT와 DP를 함께 비교.

### Cited Findings

**(1) Sha, Wang, Huang, Loquercio, Li. "Efficient and Reliable Teleoperation through Real-to-Sim-to-Real Shared Autonomy." arXiv 2603.17016, 2026-03 [V]** (가장 가까운 선행연구)
- 설정: UFactory xArm7과 손목 F/T 센서, RealSense D455와 FoundationPose로 물체 자세 추정, **GELLO leader arm** teleop(15 Hz), 접촉 시 admittance control. 과제는 NIST board #1의 Gear Meshing, Nut Threading(M32 너트를 60°씩 3회), Peg Insertion이며 radial clearance는 1 mm 미만. — [arXiv 2603.17016](https://arxiv.org/html/2603.17016v1)
- 보조 방식: Isaac Lab에서 PPO로 학습한 **residual copilot**이 사람이 명령한 자세에 보정을 더하고, 실기에 zero-shot으로 배치한다. 사람 모델은 실기 teleop 데이터 "5분 미만"으로 맞춘 kNN pilot surrogate다. — [arXiv 2603.17016](https://arxiv.org/html/2603.17016v1)
- 시뮬레이션(Table I, 각 1000회): Residual Copilot은 Gear 1.00, Peg 0.99, Nut 0.81이고, No Copilot은 Gear 0.87, Peg 0.85, **Nut 0.16**이다. — [arXiv 2603.17016](https://arxiv.org/html/2603.17016v1)
- 사용자 연구: 16명(20–30세, 전원 남성)이 참여했다. 초보 12명은 gear와 peg를, 숙련자 4명은 nut을 수행했다. Nut Threading 성공은 "up to 30%" 향상됐고, NASA-TLX 부하는 낮고 만족도는 높았다. 정확한 수치는 본문이 아니라 Fig. 3에만 있다. — [arXiv 2603.17016](https://arxiv.org/html/2603.17016v1)
- **하위 IL 결과**: 비전 기반 Diffusion Policy(ResNet-18, 정면 RGB 200×200 1장, 10k step)로 Gear Meshing을 20회 평가했다. 순수 teleop 데이터로 학습하면 grasp 성공 6/20, **insertion 0/20**이었고, copilot 데이터로 학습하면 grasp 19/20, **insertion 9/20**이었다. 시연 개수는 본문에 명시되지 않았다. 저자들은 copilot 시연이 "alignment, contact timing, and approach strategy"에서 더 일관된다고 서술했지만, 힘과 smoothness는 정량 지표 없이 정성적으로만 다뤘다. — [arXiv 2603.17016](https://arxiv.org/html/2603.17016v1)
- 한계(저자 기술): 보조가 있을 때와 없을 때 operator 행동이 같다고 가정했다. 저자들은 "users may adapt and exhibit emergent strategies once a copilot is present"라고 적었다. 참가자 풀이 작고 동질적이다. — [arXiv 2603.17016](https://arxiv.org/html/2603.17016v1)

**(2) Li, Zhou, Xu, Levine. "Robotic Data Inoculation." arXiv 2610.39054, 2026-10 [V]**
- 설정: Franka와 Robotiq 그리퍼, 손목 카메라 2대, **SpaceMouse** teleop(10 Hz). 과제는 t-cube 적층, **USB-C cable 삽입**, keycap 제거이고 operator는 3명이다. — [arXiv 2610.39054](https://arxiv.org/html/2610.39054v1)
- 보조 방식이 우리와 반대다. 이 연구의 residual policy는 operator 명령을 돕지 않고 **교란**한다(L∞ 크기 제한, Q를 최대화하는 방향). 사람이 그 교란을 바로잡게 해서 recovery 데이터를 만드는 shared control이다. — [arXiv 2610.39054](https://arxiv.org/html/2610.39054v1)
- 결과(성공률, 평균 ± SE): cable은 Clean BC 0.37에서 DI BC 0.66으로, t-cube는 0.38에서 0.50으로, keycap은 0.63에서 0.72로 올랐다. 수집 중 operator 성공률은 DI가 오히려 약간 낮았다(cable 94.2% vs 96.9%). — [arXiv 2610.39054](https://arxiv.org/html/2610.39054v1)
- 시사점: "수집 중 깨끗하게 성공한 시연"이 정책에 항상 최선은 아니다. 보조로 오차를 0으로 만들면 recovery 데이터가 사라질 수 있다는 반대 증거다.

**(3) Van Haastregt, Orthmann, Welle, Zhang, Kragic. "Hybrid Imitation Learning: Teleoperation Augmentation Primitives that Policies Learn to Trigger." arXiv 2512.04960 (v2 2026-09) [V]**
- 보조 방식: Teleoperation Augmentation Primitives(TAP)다. **Axis lock(virtual fixture)**, perching waypoint, anchor, routine(예: 여러 바퀴 돌려 여는 동작, open-loop)이 있다. operator가 음성, AR 메뉴, 버튼으로 시연 도중에 켜고, 그 트리거가 액션 채널로 함께 기록된다. — [arXiv 2512.04960](https://arxiv.org/html/2512.04960)
- 설정: ViperX 300S, 손목 D405, Quest VR. 산업 PoC는 UR16e로 clutch disc **삽입** 525회를 수집했다. — [arXiv 2512.04960](https://arxiv.org/html/2512.04960)
- 시뮬레이션(robomimic Square **peg insertion**, Diffusion Policy): unassisted 0.372, TAP+채널 0.531. BC MLP는 0.085에서 0.250으로 올랐다. **TAP 데이터로 학습하되 트리거 채널을 빼면 0.297로 unassisted보다 낮았다.** 보조로 수집한 데이터라도 배치 때 보조가 없으면 손해일 수 있다는 근거다. — [arXiv 2512.04960](https://arxiv.org/html/2512.04960)
- 실기(정책·과제당 21회): unscrewing은 hybrid 14/21, DP 8/21이었고 나머지 과제의 차이는 작았다(13 vs 12, 15 vs 13). 저자 스스로 유의성 검정은 아니라고 밝혔다. — [arXiv 2512.04960](https://arxiv.org/html/2512.04960)
- 주의: 실기에서는 두 정책 모두 TAP로 수집한 같은 데이터를 썼다. 즉 실기에서 assisted와 unassisted **수집**을 비교한 것이 아니다.

**(4) HACTS: Human-As-Copilot Teleoperation System for Robot Learning. arXiv 2503.24070, 2025-03 [S]**
- 3D 프린팅과 저가 모터로 만든 bilateral leader-follower다. 정책이 실행되는 동안 사람이 개입해 action-correction 데이터를 만든다. IL과 RL 모두에서 "significantly enhances performance"하다고 주장한다(failure recovery, data efficiency). 상세 수치는 이번 세션에서 확인하지 못했다. — [arXiv 2503.24070](https://arxiv.org/html/2503.24070v2)
- 여기서 "copilot"은 사람이 정책을 보정하는 HITL 개입 방식이다. 우리처럼 보조가 사람 시연을 보정하는 구조와 방향이 반대다.

**(5) RoboCopilot: Human-in-the-loop Interactive Imitation Learning for Robot Manipulation. arXiv 2503.07771 (Wu et al.), 2025-03 [S]**
- 양팔 로봇과 bilateral teleop을 쓴다. 정책 학습과 개입 기반 데이터 수집을 번갈아 한다. "interactive data가 passive demo보다 낫다"는 결과는 AI 요약(themoonlight)으로만 확인했다. — [export.arxiv 2503.07771](https://export.arxiv.org/pdf/2503.07771); [2차 요약](https://www.themoonlight.io/review/robocopilot-human-in-the-loop-interactive-imitation-learning-for-robot-manipulation)

**(6) Dass, Pertsch, Zhang, Lee, Lim, Nikolaidis. "PATO: Policy Assisted TeleOperation for Scalable Robot Data Collection." arXiv 2212.04708, RSS 2023 [V(abs)]**
- 학습된 보조 정책이 반복 하위동작을 자동으로 수행하고, 불확실할 때만 사람에게 입력을 요청한다. 정신적 부하를 줄이고 수집 효율을 높이며, 1인이 여러 로봇을 다룰 수 있게 한다. abstract에는 assisted 데이터와 unassisted 데이터로 학습한 정책을 비교한 내용이 없다. — [arXiv 2212.04708](https://arxiv.org/abs/2212.04708)

**(7) Broad, Murphey, Argall. "Operation and Imitation under Safety-Aware Shared Control." WAFR 2018, arXiv 1905.10814 [V(abs)]** (2020년 이전이지만 개념적 원조)
- 과제 지식 없이 safety/stability 제약을 강제하는 데 필요할 때만 개입하는 shared control로 시연을 받고, 그 시연으로 IL을 수행했다. 20명 연구에서 shared control이 새 행동의 성공률을 유의하게 높였다. abstract만 봐서는 배치 때 필터가 루프에 남는지 알 수 없다. — [arXiv 1905.10814](https://arxiv.org/abs/1905.10814)

**(8) 개입(intervention) 기반 수집 계열 [S]**
- BC-Z(arXiv 2202.02005): 전문가 시연 뒤 shared-autonomy 모드에서 사람이 개입한다. 개입률과 정책 성공률이 음의 상관을 보였다. — [arXiv 2202.02005](https://arxiv.org/pdf/2202.02005)
- Mandlekar et al. "Human-in-the-Loop Imitation Learning using Remote Teleoperation"(arXiv 2012.06733): 개입 데이터가 전체 시연보다 가치가 높다고 주장한다. — [arXiv 2012.06733](https://arxiv.org/pdf/2012.06733)

**(9) 햅틱 피드백과 시연 품질 [S]**
- "Leveraging Haptic Feedback to Improve Data Quality and Quantity for Deep Imitation Learning Models"(arXiv 2211.03020): 햅틱이 있는 시연과 없는 시연을 비교했고, 햅틱 시연이 품질과 정책 성능 모두 더 높았다고 보고한다. 과제에 따라 차이가 있다. 수치는 확인하지 못했다. — [arXiv 2211.03020](https://arxiv.org/pdf/2211.03020)

### Inferences
- "보조 시연 → 더 나은 정책"이라는 일반 명제는 **Sha et al. 2026이 이미 삽입 과제로 보였다**(DP, insertion 0/20 → 9/20). 따라서 우리는 이 명제를 새 발견으로 내세울 수 없다. 다음과 같이 다르게 포지셔닝해야 한다.
  - (a) **Interface 축**: 기존 연구는 GELLO(leader arm), SpaceMouse, VR이다. markerless RGB-D 손 추적(MediaPipe)처럼 노이즈와 지연이 크고 깊이 오차가 있는 입력에서 보조 효과를 본 연구는 찾지 못했다. 입력이 나쁠수록 보조 효과가 클 것이라는 가설을 세울 수 있다.
  - (b) **보조 형식 축**: 학습된 residual(RL, sim 필요, 물체 자세 추정 필요)과 기하학적 **보장형 funnel/virtual fixture**(실제 tool tip을 측정하거나 추정해 제약). 우리 쪽은 sim 학습이 필요 없고 해석 가능하며 보장 성질이 있다.
  - (c) **하드웨어 축**: xArm7과 F/T 센서 대신 저가 PiPER. PiPER의 백래시와 위치 오차 때문에 "실제 tool tip" 기준 보정이 핵심이 된다.
  - (d) **과제 축**: 삽입에 더해 나사 체결까지 이어지는 다단계 조립이다. Sha et al.도 nut threading은 GELLO 한계로 60°×3만 했다.
  - (e) **정량 품질 지표**: Sha et al.은 힘과 smoothness를 정성적으로만 다뤘다. 우리는 접촉력, jerk, 성공률을 정량화할 수 있다.
- Data Inoculation과 TAP의 "채널 없음" 결과가 경고하는 것: 보조가 오차를 지워 **recovery 행동이 없는 시연**을 만들면, 보조 없이 배치된 정책은 오차 상태에서 복구하지 못할 수 있다. 실험 설계에 "배치 시 funnel on/off" 조건을 넣는 것이 좋다.

### Gaps
- Sha et al.의 시연 개수, 사용자 연구의 정확한 성공률과 시간, ACT 결과는 본문에서 확인하지 못했다(Fig. 3에만 있거나 아예 없음).
- HACTS와 RoboCopilot의 정량 결과는 원문으로 확인하지 못했다.
- 이번 검색에서 **CBF/safety filter를 켠 teleop으로 수집해 IL을 학습하고 필터 off 수집과 비교한 연구**는 찾지 못했다. 검색 결과(SafeMimic 2506.15847, path-consistent safety filtering 2511.06385, latent reachability filter)는 대부분 정책 *배치 시* 필터다.
- **Motion scaling**(정밀 구간 축소 배율)을 켠 시연과 끈 시연을 IL 관점에서 비교한 연구는 찾지 못했다.

---

## Q2. 시연 품질과 정책 성능의 관계 (robomimic, data quality, curation, operator 숙련도)

### Takeaway
시연의 **일관성과 낮은 action divergence**가 데이터 양보다 중요하다는 증거가 많다. 숙련되지 않은 operator나 섞인 품질의 데이터는 BC 성능을 크게 떨어뜨린다. 이것이 "보조로 시연 품질을 올리면 정책이 좋아진다"는 우리 논리의 이론적 근거다. 다만 CUPID 등은 "사람이 보기에 고품질"이 "정책에 좋은 데이터"와 늘 같지는 않다고 경고한다.

### Cited Findings
- **Belkhale, Cui, Sadigh. "Data Quality in Imitation Learning." NeurIPS 2023, arXiv 2306.02437 [S]**: 데이터 품질을 distribution shift 관점에서 정의하고 두 성질을 제시한다. **action divergence**(전문가와 학습 정책 사이의 행동 불일치)와 **transition diversity**(시스템 노이즈)다. 흔히 품질의 휴리스틱으로 쓰는 state diversity는 성공률과 항상 상관이 있지는 않다. — [arXiv 2306.02437](https://arxiv.org/abs/2306.02437v1); [NeurIPS](https://neurips.cc/virtual/2023/poster/72235)
- **Agia et al. "CUPID: Curating Data your Robot Loves with Influence Functions." arXiv 2506.19121, 2025 [S]**: influence function으로 각 시연이 closed-loop 성능에 주는 영향을 추정해 큐레이션한다. robomimic과 실기 Franka FR3에서, 품질이 섞인 데이터셋일 때 DemInf, Demo-SCORE보다 적은 데이터로 더 높은 성능을 냈다. 또 DemInf 같은 품질 지표는 "고품질" 시연이 brittle한 전략이나 spurious feature와 상관될 때 오히려 성능이 낮아질 수 있다. — [arXiv 2506.19121](https://arxiv.org/html/2506.19121v1); [2차 요약](https://www.themoonlight.io/review/cupid-curating-data-your-robot-loves-with-influence-functions)
- **DemInf (Hejna et al., "Robot Data Curation with Mutual Information Estimators", 2025) [S/M]**: state–action mutual information으로 시연 품질을 비지도로 점수화한다. arXiv ID(2502.08623으로 기억)는 이번 세션에서 확인하지 못했다. — [CUPID 2차 요약에서 언급](https://www.themoonlight.io/review/cupid-curating-data-your-robot-loves-with-influence-functions)
- **Narayanan et al. "Closing the Loop in Teleoperation: Episode-Level Data Quality Assessment and Feedback." arXiv 2605.26349, 2026-05 [V(abs)]**: sub-task progress, motion smoothness, stall, joint limit 근접을 episode 단위 품질 신호로 쓴다. 초보 3명 pilot에서 피드백을 받은 operator가 더 빨리 고품질 시연을 만들었다. abstract에는 ACT/DP 하위 성능 수치가 없다. — [arXiv 2605.26349](https://arxiv.org/abs/2605.26349)
- 2026-05 PSD(power spectral density) 기반 시연 필터링(arXiv 2605.01544): DemInf나 CUPID보다 고품질 시연을 더 잘 남긴다고 보고한다. 2차 요약만 봤다. [S] — [arXiv 2605.01544](https://arxiv.org/pdf/2605.01544)
- **robomimic (Mandlekar et al., "What Matters in Learning from Offline Human Demonstrations for Robot Manipulation", CoRL 2021, arXiv 2108.03298) [M]**: PH(숙련자 1명)와 MH(숙련도가 다른 여러 operator) 데이터셋을 비교했다. 숙련도가 낮거나 섞인 데이터에서 BC 성능이 크게 떨어졌고, 이런 데이터에서는 BC-RNN 같은 이력 기반 모델이 더 유리했다. 이번 세션에서는 수치를 확인하지 못했다.
- **Gandhi et al. "Eliciting Compatible Demonstrations for Multi-Human Imitation Learning", CoRL 2022, arXiv 2210.08143 [M]**: operator 간에 전략이 호환되지 않으면 시연을 더 넣어도 BC 성능이 떨어질 수 있다. 수집 중 피드백으로 호환되는 시연을 유도하면 개선된다. 이번 세션에서 확인하지 못했다.
- **Demo-SCORE (Chen et al., "Curating Demonstrations using Online Experience", 2025, arXiv 2503.03707로 기억) [M]**: 정책 rollout 경험으로 신뢰할 수 없는 시연을 걸러 성능을 높였다. 이번 세션에서 확인하지 못했다.

### Inferences
- 우리 주장을 데이터 품질 문헌의 용어로 옮기면 다음과 같다. markerless 카메라 teleop은 손 추적 jitter, 깊이 오차, 지연 때문에 **transition 노이즈와 시연 간 action divergence(비일관성)**가 크다. funnel 보조는 접근 궤적을 수렴시켜 일관성을 높인다. Belkhale의 프레임으로 측정 가능한 가설이 된다(예: 같은 상태 근방의 action 분산, DemInf 점수 비교).
- CUPID의 경고를 반영해야 한다. 보조 시연이 "보기에 깨끗"해도 정책에는 brittle할 수 있다. 정책 성공률을 직접 비교하는 실험이 필수다.

### Gaps
- robomimic MH와 PH의 정확한 수치, DemInf와 Demo-SCORE의 arXiv ID와 결과는 이번 세션에서 직접 확인하지 못했다.
- "operator 숙련도 → 정책 성능"을 **저가 팔과 카메라 teleop**에서 정량화한 연구는 찾지 못했다.

---

## Q3. 카메라/비전 기반 teleop과 leader-follower/VR의 시연 품질 및 학습 결과 비교

### Takeaway
비전 기반 teleop은 저가이고 하드웨어가 필요 없다는 장점이 있지만, 가림(occlusion)과 추적 노이즈가 주요 실패 원인으로 일관되게 보고된다. 저가 팔에서 비전 hand-shadowing과 leader-follower 기반 IL을 직접 비교한 연구(Hand Shadowing, 2603.11383)는 pick-and-place 수준에 그친다. **카메라 teleop으로 수집한 접촉 많은 조립 시연의 품질을 정량화하거나, 그 시연으로 정책을 학습한 연구는 찾지 못했다.**

### Cited Findings
- **Chiche, Jamme, Martinez. "Vision-Based Hand Shadowing for Robotic Manipulation via Inverse Kinematics." arXiv 2603.11383, 2026-03 [S]**: 3D 프린팅 안경에 단 egocentric RGB-D 카메라와 **MediaPipe** 손 키포인트를 깊이로 3D로 올리고 IK(PyBullet)를 풀어 저가 6-DoF **SO-ARM101**을 제어한다(추적은 오프라인). 구조화된 pick-and-place에서 IK 방식은 학습 없이 약 90% 성공했다. 같은 과제에서 leader-follower 50 episode로 학습한 정책은 ACT 92%, SmolVLA 50%, π0.5 40%, GR00T N1.5 35%였다. 비구조 환경(마트, 약국)에서는 **손 가림**이 주된 실패였다. — [arXiv 2603.11383](https://arxiv.org/abs/2603.11383); [저자 블로그](https://chichonnade.github.io/posts/vision-based-hand-shadowing)
  - 우리와의 관계: MediaPipe, RGB-D, 저가 팔이라는 점이 거의 같다. 하지만 이 연구는 보조가 없고, 접촉이 많은 과제가 아니며, 카메라 시연으로 정책을 학습하지 않았다.
- **TeleOpBench (Li, Zhao et al.), arXiv 2505.12748, 2025-05 (v2 2025-09) [S]**: MoCap, VR, arm-hand 외골격, **단안 비전 추적** 4가지 modality를 같은 프로토콜로 비교하는 dual-arm dexterous teleop 벤치마크다. 10개 held-out 과제에서 sim 성능과 실기 성능의 상관이 강했다. modality별 수치는 이번 세션에서 확인하지 못했다. MANUS의 2차 요약은 장갑(고정밀 손가락 추적)이 가장 정확했다고 하지만, 벤더 자료이므로 검증이 필요하다. — [arXiv 2505.12748](https://arxiv.org/html/2505.12748v2); [MANUS 요약(벤더)](https://www.manus-meta.com/use-cases/comparing-teleoperation-systems-for-embodied-robot-learning-with-teleopbench)
- **Bunny-VisionPro, arXiv 2407.03162, 2024 [S]**: Apple Vision Pro 손 추적으로 양손 dexterous teleop을 한다. 실기에서 그 데이터로 학습한 Diffusion Policy의 성공률을 보고한다(햅틱 피드백 포함). — [arXiv 2407.03162](https://arxiv.org/pdf/2407.03162)
- "Static Is Not Enough: VR vs SpaceMouse" (arXiv 2601.13042, 2026)는 VR과 SpaceMouse teleop을 정적·동적 과제에서 비교했다. 내용은 스니펫만 봤다. [S] — [arXiv 2601.13042](https://arxiv.org/pdf/2601.13042)
- 저가 팔의 sensorless 4-channel bilateral teleop(arXiv 2507.06174, 2025): 수집할 때와 자율 실행할 때 제어가 다르면 성공률이 떨어질 수 있다고 지적한다. [S] — [arXiv 2507.06174](https://arxiv.org/pdf/2507.06174)
- AnyTeleop(arXiv 2307.04577, RSS 2023), Open-TeleVision(arXiv 2407.01512, CoRL 2024), GELLO(arXiv 2309.13037), ALOHA/ACT(arXiv 2304.13705): 각각 비전 기반, VR 기반, 저가 leader arm 기반 teleop의 대표작이다. **[M]** 이번 세션에서 본문을 확인하지 못했다.

### Inferences
- 문헌의 공통 서사는 "비전 teleop은 싸지만 정밀하지 않다(가림, jitter, 깊이 오차)"이다. 그 부족을 기하학적 보조로 메워 **접촉 조립 수준의 시연 품질**을 얻는다는 것이 우리 연구의 빈자리(niche)로 보인다.
- Hand Shadowing 결과(ACT가 leader-follower 50 ep로 92%)를 보면, 같은 저가 팔이라도 leader-follower 시연이 강한 기준선이다. 따라서 "카메라+보조" 시연을 leader-follower 시연(PiPER의 기본 teaching arm)과 비교하는 조건을 추가하면 주장이 훨씬 강해진다.

### Gaps
- TeleOpBench의 modality별 성공률과 시간은 확인하지 못했다.
- 카메라 teleop 시연과 leader-follower 시연으로 각각 IL 정책을 학습해 직접 비교한 연구(동일 과제, 동일 로봇)는 이번 검색에서 찾지 못했다.

---

## Q4. 보조가 시연을 "부자연스럽게" 만들거나 정책에 distribution shift를 일으키는가? 배치 시 보조는 어떻게 다루는가?

### Takeaway
위험은 실재하고 실험으로도 일부 나타났다. TAP 데이터를 트리거 채널 없이 학습하면 unassisted보다 낮았다(0.297 vs 0.372). Sha et al.은 보조가 있을 때 사람의 전략이 바뀔 수 있음을 한계로 명시했다. 대응 방식은 대략 세 가지다. (i) 보조를 액션 공간에 넣어 정책이 보조를 호출하게 함(TAP), (ii) 배치 때도 같은 보조나 필터를 루프에 유지함(Broad et al. 계열 주장), (iii) 의도적 교란으로 recovery 데이터를 확보함(Data Inoculation).

### Cited Findings
- TAP: TAP로 수집한 데이터로 학습하되 트리거 채널을 빼면 Square 0.297로, unassisted 0.372보다 **낮았다**. MugCleanup 이득의 대부분은 학습된 트리거 덕분이었다. 배치 때 정책이 primitive를 트리거하며, rising edge가 오면 primitive가 끝날 때까지 제어를 넘겨받는다. 시연이 다루지 않은 상태에서 트리거가 오발하는 비율은 Square 20%, MugCleanup 7%였다. — [arXiv 2512.04960](https://arxiv.org/html/2512.04960)
- Sha et al.: 한계로 "users may adapt and exhibit emergent strategies once a copilot is present"를 명시했다. 즉 보조 시연의 행동 분포가 보조 없는 분포와 다를 수 있다. 하위 DP 정책을 배치할 때 copilot을 켰는지는 본문 요약에서 확인하지 못했다. — [arXiv 2603.17016](https://arxiv.org/html/2603.17016v1)
- Data Inoculation: 깨끗한 시연만으로는 하위 정책이 벗어난 상태에서 복구하지 못한다는 전제에서 출발한다. 보조 대신 교란을 넣어 recovery를 수집했고 cable 삽입에서 0.37을 0.66으로 올렸다. 이 논문은 교란 시연이 부자연스러운지를 직접 분석하지 않았다. — [arXiv 2610.39054](https://arxiv.org/html/2610.39054v1)
- 검색 요약에 따르면 safety-aware shared control 계열(Broad et al.)은 배치 때도 같은 shared control 아래 둬야 정책이 비슷한 상태 분포에 머문다고 주장한다. abstract에서는 직접 확인하지 못했다. [S] — [arXiv 1905.10814](https://arxiv.org/html/1905.10814)
- 수집할 때와 자율 실행할 때 제어가 다르면 성공률이 떨어질 수 있다(저가 bilateral teleop 맥락). [S] — [arXiv 2507.06174](https://arxiv.org/pdf/2507.06174)
- 배치 시 안전 필터: "From Demonstrations to Safe Deployment: Path-Consistent Safety Filtering for Diffusion Policies"(arXiv 2511.06385)는 제목으로 보아 DP 출력에 필터를 걸 때 경로 일관성을 다루는 것으로 보인다. 내용은 확인하지 못했다. [S] — [arXiv 2511.06385](https://arxiv.org/pdf/2511.06385)

### Inferences
- 우리 실험 설계에 넣으면 좋은 조건(권고):
  1. **배치 2×2 설계**: 수집 {unassisted, funnel} × 배치 {funnel off, funnel on}. funnel을 배치 때 safety layer로 유지하면 TAP나 Broad 계열처럼 분포를 맞출 수 있다. off에서도 개선되는지 보면 "데이터 품질 자체의 효과"를 분리할 수 있다.
  2. **행동 기록 방식**: 정책 학습 라벨로 (a) 사람의 원 명령, (b) 보조 후 실제 실행 명령, (c) 측정한 실제 tool tip 궤적 중 무엇을 쓸지 정하고 비교한다. 보통은 (b)나 (c)가 정책에 일관된 라벨이 된다.
  3. **Recovery 결핍 위험**: funnel이 오차를 모두 지우면 정책 오차에서 복구할 데이터가 없어진다. funnel 안에서 일부 오차를 허용하거나 Data Inoculation처럼 소량 교란을 섞는 ablation을 고려한다.
- "보장(guarantee)"은 배치 시 funnel을 계속 켤 때 가장 의미가 있다. 정책+funnel 조합의 안전과 성공률을 보고하면 TAP나 Sha et al.과 차별화된다.

### Gaps
- 보조된 시연이 사람 눈에 부자연스러운지, 또는 정책 rollout의 OOD 지표를 정량적으로 분석한 연구는 찾지 못했다.
- Sha et al. DP 평가에서 copilot 사용 여부와 Broad et al.의 배치 설정은 원문을 더 봐야 한다.

---

## Q5. 가장 가까운 선행연구 요약과 우리와의 차이 (중복 여부 명시)

### Takeaway
**"보조 수집 시연이 IL 정책 성능을 높인다"(peg/gear insertion, DP)는 Sha et al. 2026이 이미 보였다.** 우리는 이것을 새 발견으로 주장할 수 없다. 남은 공백은 다음 조합이다. 저가 팔(PiPER), markerless 카메라 teleop(MediaPipe), 실제 tool tip 기준 **기하학적 보장 funnel**, 삽입+체결 IKEA 조립, 접촉력과 smoothness 정량화, ACT와 DP 비교. 이 조합을 다룬 연구는 찾지 못했다.

### Cited Findings
| 연구 | 하드웨어/interface | 보조 형태 | 과제 | 학습 | 핵심 수치 | 우리와 차이 / 중복 |
|---|---|---|---|---|---|---|
| Sha et al. 2026, arXiv 2603.17016 [V] | xArm7+F/T, **GELLO**, D455+FoundationPose | sim RL residual copilot(학습형) | NIST gear, peg, nut (<1 mm) | Diffusion Policy | DP gear insertion: teleop 0/20 vs copilot 9/20. sim nut 0.16→0.81 | **핵심 명제 중복**. 차이: 고가 HW, leader arm 입력, 학습형 보조, sim과 자세 추정 필요, 힘과 smoothness 정량 없음, ACT 없음 — [link](https://arxiv.org/html/2603.17016v1) |
| Li, Zhou, Xu, Levine 2026, arXiv 2610.39054 [V] | Franka, SpaceMouse | 보조가 아닌 **교란** residual(Q 최대화) | USB-C 삽입, t-cube, keycap | flow BC, offline RL | cable BC 0.37→0.66 | 방향 반대(recovery 데이터). 우리 funnel의 위험 근거 — [link](https://arxiv.org/html/2610.39054v1) |
| Van Haastregt et al. (TAP) arXiv 2512.04960 [V] | ViperX+VR, UR16e | **axis lock(virtual fixture)**, waypoint, routine | vial, 액체, unscrew, Square peg, clutch 삽입 | DP(+BC) | Square DP 0.372→0.531, 채널 없으면 0.297. 실기 unscrew 8/21→14/21 | virtual fixture가 수동 on/off이고 정책이 트리거함. 실기에서는 assisted와 unassisted **수집**을 비교하지 않음 — [link](https://arxiv.org/html/2512.04960) |
| HACTS arXiv 2503.24070 [S] | 저가 3D 프린팅 bilateral | 사람이 정책을 보정(HITL) | — | IL, RL | 수치 미확인 | 보조 방향이 반대 — [link](https://arxiv.org/html/2503.24070v2) |
| RoboCopilot arXiv 2503.07771 [S] | 양팔+bilateral | HITL 개입 | — | IL | 수치 미확인 | 보조 방향이 반대 — [link](https://export.arxiv.org/pdf/2503.07771) |
| PATO arXiv 2212.04708, RSS 2023 [V(abs)] | 실기+sim fleet | 학습된 보조가 하위과제를 자동화 | 다단계 | — | 처리량과 부하 개선(수치 미확인) | 정책 품질 비교 없음 — [link](https://arxiv.org/abs/2212.04708) |
| Broad et al. WAFR 2018, arXiv 1905.10814 [V(abs)] | — | safety-aware shared control(필요할 때만 개입) | — | IL | 20명, 성공률 유의 향상 | 개념적 원조. 2020년 이전 — [link](https://arxiv.org/abs/1905.10814) |
| Chiche et al. arXiv 2603.11383 [S] | **SO-ARM101+RGB-D+MediaPipe** | 없음 | pick-and-place | ACT 등(leader-follower 데이터) | IK 90%, ACT 92% | 우리 interface와 가장 유사. 보조와 접촉 과제는 없음 — [link](https://arxiv.org/abs/2603.11383) |
| 2211.03020 [S] | — | 햅틱 피드백 | — | deep IL | 햅틱 시연 → 품질과 정책 향상(수치 미확인) | 피드백(정보 제공)이지 제약형 보조가 아님 — [link](https://arxiv.org/pdf/2211.03020) |

### Inferences
- 논문의 contribution 문장을 바꿀 것을 권한다. "보조가 정책을 좋게 한다"(이미 보여짐) 대신 다음처럼 쓴다. "**저가 팔과 markerless 카메라 teleop처럼 입력이 나쁜 조건**에서, sim 학습이나 물체 자세 추정 없이 **실제 tool tip 기준 보장형 funnel**만으로 접촉 조립(삽입+체결) 시연의 성공, 접촉력, smoothness를 정량적으로 개선하고, 이것이 ACT와 DP 성공률로 전이됨을 보이며, 배치 시 funnel 유무에 따른 distribution shift를 분석한다."
- 필수 비교 기준선 후보: (1) 보조 없는 카메라 teleop, (2) PiPER leader-follower(teaching arm) 시연(Hand Shadowing에서 보인 강한 기준선), (3) 가능하면 Sha et al. 방식의 residual. (3)은 비용이 크므로 "funnel 대 학습형 copilot" 정성 비교로 대체할 수 있다.

### Gaps
- 2025–2026 사이 카메라 teleop과 보조를 결합한 workshop 논문이나 비공개 프리프린트는 놓쳤을 수 있다. 검색은 15회 이내로 제한했다.
- "virtual fixture + IL + 조립(screwing)"을 직접 다룬 연구는 TAP의 unscrewing routine 외에 찾지 못했다.
