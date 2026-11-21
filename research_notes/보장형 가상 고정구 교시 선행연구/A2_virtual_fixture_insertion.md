# A2. 원격조작 정밀 삽입/조립을 위한 Virtual Fixture·Shared Control·Assistance 선행연구 (2020–2026)

> 비교 기준(우리 방법): RealSense D435i + MediaPipe 기반 markerless 손 추적 원격조작, AgileX PiPER 저가 암, IKEA 가구 다리 삽입+나사 체결. 다리 끝(commanded tip)에 깔때기형 CBF virtual fixture(100 Hz 관절 명령 QP, 작업공간 projection으로 깔때기 벽을 따라 미끄러짐, 이산시간 FK 검증), 측정된 추종오차 예산(tracking-error budget)에서 유도한 구멍 근처 속도 제한, wrist camera로 다리끝–구멍 상대위치를 측정해 깔때기 중심/팁 bias 보정. 양팔: 왼팔은 상판 고정·누름, 오른팔은 삽입·회전.
>
> 표기: **[V]** = 논문 본문/공식 메타데이터에서 직접 확인, **[A]** = 초록/공식 메타데이터(OpenAlex, arXiv abs)만 확인, **[S]** = 검색 스니펫/2차 자료만 확인(원문 미확인). 조사일 2026-11-17.

## Q1. 2020–2026 guidance/forbidden-region VF 및 CBF 기반 fixture (삽입/조립) — 무엇을 보장하나(명령 vs 실제 공구 위치)? 서보 추종오차/지연을 고려하나?

### Takeaway
CBF로 virtual fixture를 설계한 가장 가까운 선행연구는 Bloom et al.(IEEE ToH 2026)이며, "사용자–로봇 추종 성능"과 "로봇이 제약으로 overshoot하지 않음" 사이의 trade-off를 추종 gain/CBF decay rate 비로 분석한다는 점에서 우리 "추종오차 예산 기반 속도 제한" 아이디어와 개념적으로 겹친다(최대 위험). 다만 Bloom은 haptic 입력·force feedback·모바일 매니퓰레이터 pHRI(온도 스캔) 맥락이고, 삽입용 깔때기형 fixture·markerless 손 추적·wrist camera 보정·저가 서보 오차 측정 기반 예산은 확인되지 않았다. 나머지 최근 VF 연구(SoftNash, minimum-jerk VF, Mühlbauer 계열)는 모두 haptic 장치 기반이며, 보장 대상이 "실제 공구 위치 vs 명령"인지 명시적으로 다루지 않는다.

### Cited Findings

**(1) Bloom, Hirsch, Herbert, Morimoto, "Haptic Virtual Fixtures for Telemanipulation Using Control Barrier Functions," IEEE Transactions on Haptics, vol. 19, no. 1, pp. 119–135, 2026. DOI: 10.1109/TOH.2026.3655615 [A — 초록은 OpenAlex inverted index로 재구성, 본문 미확인(유료, arXiv 버전 미발견)]**
- 저자 소속 UC San Diego; 동기: 모바일 매니퓰레이터 원격조작에서 깊이 지각·상황 인식 부족 — [OpenAlex](https://api.openalex.org/works/doi:10.1109/TOH.2026.3655615)
- CBF로 VF 아키텍처를 설계해 성능–안전 trade-off를 조절; "VF 위반 바깥에서는 사용자–로봇 추종 성능을 유지하고, 동시에 로봇이 제약 안으로 overshoot하지 못하게 보장"하도록 설계 — [OpenAlex](https://api.openalex.org/works/doi:10.1109/TOH.2026.3655615); [DOI](https://doi.org/10.1109/toh.2026.3655615)
- 추종–안전 관계의 이론·실험 분석: 추종 gain과 safety decay rate의 비(ratio)가 CBF filter 및 CBF 기반 force feedback이 언제 활성화되는지를 결정 — [OpenAlex](https://api.openalex.org/works/doi:10.1109/TOH.2026.3655615)
- 매니퓰레이터 플랫폼 구현, 모의 온도 스캐닝(pHRI) 과제로 평가; 삽입/peg-in-hole 실험은 초록에 없음 — [OpenAlex](https://api.openalex.org/works/doi:10.1109/TOH.2026.3655615)
- 우리와 차이: (a) haptic 입력 + CBF 기반 force feedback(우리는 haptic-free 카메라 손 추적), (b) 과제가 삽입이 아님, (c) 보장 대상 표현이 "robot cannot overshoot into a constraint"로 사용자→로봇 추종 동역학을 모델링한 것으로 보이나, 저가 서보의 실측 추종오차·지연을 예산으로 쓰는지는 불명, (d) 깔때기형 기하·wrist camera 보정·양팔 없음.

**(2) Inui & Ryu, "SoftNash: Entropy-Regularized Nash Games for Non-Fighting Virtual Fixtures," arXiv:2511.22087 (2025-11-27) [A]**
- VF가 사용자와 "싸워" 작업부하를 키우고 sense of agency를 낮추는 문제; 단일 스칼라 τ로 fixture의 주장 강도를 조절, KL 정규화 trust-region/최대 엔트로피 관점에서 closed-form 로봇 best response 도출 — [arXiv](https://arxiv.org/html/2511.22087v1)
- 6-DoF haptic 장치, 12명; τ≈1–3(특히 τ=2)에서 tracking error는 튜닝된 classic VF와 통계적으로 구분 불가, 충돌·NASA-TLX 감소, SoA 증가 — [arXiv](https://arxiv.org/pdf/2511.22087)
- 우리와 차이: 경로 추종(tracking) 과제, haptic 입력, 안전 보장(forbidden region) 아님 — 권한 분배 게임 이론. 삽입·서보 오차·카메라 입력 없음.

**(3) Braglia, Calinon, Biagiotti, "A Minimum-Jerk Approach to Handle Singularities in Virtual Fixtures," arXiv:2405.03473 (v1 2024-05-06, v2 2024-07-26); IEEE RA-L, DOI 10.1109/LRA.2024.3469814 (게재 정보는 3차 레코드 기준) [A]**
- 최근접점 투영(Gauss-Newton) 기반 VF에서 기준점이 불연속으로 튀는 "Euclidean Distance Singularities"를 정의, LQT + minimum-jerk 명령으로 완화, 두 가지 HRI 시나리오에서 시험 — [arXiv abs](https://arxiv.org/abs/2405.03473); [RA-L 레코드](https://ersearch2.cvtisr.sk/vufind/EdsRecord/edsair,edsair.doi.dedup.....93b2dac41f9333af4c8bbe740ad841a9)
- 우리 관련성: 우리의 "workspace projection으로 깔때기 벽을 따라 미끄러짐"도 투영 기반이므로 깔때기 꼭지(apex)·축 근처에서 동일한 투영 불연속이 생길 수 있음(아래 Inferences 참조). 안전 보장/삽입 평가는 아님.

**(4) Mühlbauer, Hulin, Weber, Calinon, Stulp, Albu-Schäffer, Silvério, "A Probabilistic Approach to Multi-Modal Adaptive Virtual Fixtures," IEEE RA-L 9(6):5298–5305, 2024. DOI 10.1109/LRA.2024.3384759 [V — author version PDF 본문 확인]**
- 위치 기반 trajectory VF(삽입 영역까지 유도) + **in-hand(손목) 카메라 기반 visual-servoing VF**(정밀 삽입 유도)를 Product of Experts로 융합 — [PDF](https://publications.idiap.ch/attachments/papers/2024/Muhlbauer_RAL_2024.pdf)
- 로봇과 입력장치 모두 토크제어 KUKA LWR(haptic, force feedback 포함) — [PDF](https://publications.idiap.ch/attachments/papers/2024/Muhlbauer_RAL_2024.pdf)
- CubeSat 서브시스템 커넥터 삽입: 위치 오차 ≤0.7 mm, 각도 4°/2° 필요, "VF 없이는 우리 원격조작 시스템으로 불가능"했다고 기술; in-hand 카메라 CAM1이 visual servoing fixture에 사용 — [PDF](https://publications.idiap.ch/attachments/papers/2024/Muhlbauer_RAL_2024.pdf)
- 파일럿 15명(DLR 직원, 원격조작 경험자): 조작시간(PCB 10 cm 위→삽입 성공) 27.8 s(제안), 29.0 s(VS만), 22.9 s(기존 수작업 프로그래밍 Multi-Modal) — 시간 차 유의하지 않음; SUS 70.2/70.2/81 — [PDF](https://publications.idiap.ch/attachments/papers/2024/Muhlbauer_RAL_2024.pdf)
- 위치 기반 fixture가 3 cm 틀려도 visual servoing fixture가 목표를 <1 mm로 검출, 공분산이 4 자릿수 커서 잘못된 fixture의 힘은 0.03 N에 불과 — [PDF](https://publications.idiap.ch/attachments/papers/2024/Muhlbauer_RAL_2024.pdf)
- 본문에서 형식적 안전 보장·서보 추종오차/지연 모델은 확인되지 않음(임피던스/확률 가중 방식) — [PDF](https://publications.idiap.ch/attachments/papers/2024/Muhlbauer_RAL_2024.pdf)
- 우리와 차이: "wrist camera로 정밀 삽입 기준 보정"이라는 핵심 요소는 **이미 존재**(위험 표시). 차이는 (a) 고가 토크제어 LWR + haptic 장치 vs 저가 PiPER + 카메라 손 추적, (b) soft 확률 가이던스 vs hard CBF 제약 + FK 검증, (c) 깔때기 형상·추종오차 예산 속도 제한 없음, (d) 단일 팔.

**(5) Mühlbauer et al., "A Unified Framework for Probabilistic Dynamic-, Trajectory- and Vision-based Virtual Fixtures," arXiv:2506.10239 (v1 2025-06-11, v4 2026-11-10) [A]**
- 수동/반자동/완전자율 모드 전환, DS 기반 coarse 가이던스, geometry-aware trajectory VF, 최적 임피던스 gain의 visual servoing VF; 전문가 사용자 평가에서 상호작용 힘 감소·사용성 향상 주장; 형식적 보장 언급 없음 — [arXiv](https://arxiv.org/abs/2506.10239)

**(6) "6D Variable Virtual Fixtures for Telemanipulated Insertion Tasks," IEEE/RSJ IROS 2024 (IEEE Xplore 10801971) [S]**
- 비인두 swab 채취 사용례; RGB-D 데이터로 삽입선(insertion line)으로 유도, 거리 의존 가변 강성, 에너지 탱크로 안정성 — [IEEE Xplore](https://ieeexplore.ieee.org/document/10801971); 저자·결과 미확인(검색 스니펫에서 [mediaTUM](https://mediatum.ub.tum.de/doc/1741418/1741418.pdf) 관련)
- 우리와 차이: 삽입선(1D 선) 유도 + 수동성(energy tank) 보장, haptic. 깔때기형 접근 기하는 "거리 의존 강성"으로 유사 효과 가능 → 개념적 근접.

**(7) Cone(원뿔) VF 계열 [S]**
- Bettini et al.(T-RO 2004)이 점 위치결정·곡선 추종 VF를 tube·cone으로 확장(2020 이전, 기원 인용용) — [검색 레코드](https://ersearch2.cvtisr.sk/vufind/SummonRecord/FETCH-LOGICAL-c479t-1237c7694bb94d41cdea8c54fa8c424da96480f7de6f64a731018532656de4ab3?lng=en)
- Machines(2022): 구강 수술 로봇에 flared conical guiding cone VF, 콘 밖으로 나가면 가상 반발력, 비전으로 환자 머리 움직임에 따라 콘 위치 보정 — [MDPI/DOAJ](https://doaj.org/article/0d8863ccfe24452b88deed79a6e28ba9)
- Hu et al.(Int. J. Intelligent Robotics and Applications, 2024): spring-damping proxy로 pipeline+cone 제약, gravity compensation 대비 작업시간 38%/44.7% 단축 — 스니펫만 확인 — [검색 결과](https://bvbvf1.bib-bvb.de/vufind/PrimoRecord/cdi_proquest_journals_3140861847)
- 우리와 차이: 원뿔 VF + 비전 기반 원뿔 위치 보정은 **이미 존재(수술 분야)**. 차이는 CBF-QP hard 제약·이산시간 FK 검증·추종오차 예산·저가 서보·가구 조립.

**(8) 기타**
- "Software-Defined Context-Aware Virtual Fixture for Teleoperation via Vision-Language Model," Int. J. Control, Automation and Systems(Springer), 2026, DOI 10.1007/s12555-026-00217-0 — 실제 peg-in-hole 평가, 좁은 clearance와 보수적 안전 임계에서 잔여 peg–hole 정렬오차로 실패 발생 언급 [S, 원문 접근 실패] — [Springer](https://link.springer.com/article/10.1007/s12555-026-00217-0)
- "Learning Personalized Safety Interventions for Haptic Human-Robot Shared Control," arXiv:2607.19534 — Bloom et al. 2026을 인용 [S] — [arXiv](https://arxiv.org/pdf/2607.19534)
- Zhang, Yang, Khurshid, "Haptic Teleoperation of UAVs through Control Barrier Functions," arXiv:1911.03418 — CBF로 force feedback 생성, 12명 시뮬레이션 연구(UAV, 2019 — 범위 경계) [S] — [arXiv](https://arxiv.org/pdf/1911.03418)
- Pruks & Ryu, interactive VF generation for shared teleoperation (ICRA 2020, pp. 10234–10241); 2018 예비연구는 peg-in-hole로 평가해 성능 향상 보고. 2022 SAGE(IJRR 추정, DOI 10.1177/02783649221102980) 저널판 존재 추정 — 저자/제목 일치 미확인 [S] — [scite](https://scite.ai/authors/vitalii-pruks-AG5aa); [SAGE](https://journals.sagepub.com/doi/abs/10.1177/02783649221102980)
- Mühlbauer 2024가 related work에서 Selvaggio et al.(IROS, "camera-based online virtual fixtures generation"), Pruks & Ryu(영상에서 검출한 원에 원통형 VF), Hager·Bettini(영상 기반 VF 힘), Wu et al.(visual servoing fixture)을 정리 — [PDF](https://publications.idiap.ch/attachments/papers/2024/Muhlbauer_RAL_2024.pdf)

### Inferences
- **보장 대상**: 확인한 연구 중 "명령(commanded) vs 실제(actual) 공구 위치"를 명시적으로 구분해 보장하는 것은 Bloom(추종 동역학 포함 overshoot 방지, 초록 수준)뿐. Mühlbauer·SoftNash·Braglia는 haptic/임피던스 기반이라 "명령 위치에 대한 hard 보장" 개념 자체가 없다. 따라서 우리 기여는 "commanded tip에 대한 hard CBF 보장 + 실측 추종오차 예산으로 actual tip까지 확장(속도 제한)"으로 정확히 서술해야 하며, Bloom과의 차이(서보 실측 오차/지연 기반 예산, 저가 위치제어 서보, haptic-free)를 반드시 명시해야 한다.
- **최대 위험 요소**: (a) Bloom 2026의 "tracking gain/decay rate 비" 분석이 우리 "추종오차 예산 → 속도 제한"과 개념적으로 겹침 — 원문 확보 후 정량 비교 필수. (b) Mühlbauer 2024의 in-hand 카메라 visual-servoing VF가 "wrist camera로 삽입 기준 보정"을 이미 수행. (c) 원뿔 VF + 비전 기반 콘 위치 보정(Machines 2022)이 수술 분야에 존재.
- Braglia 2024가 지적한 투영 불연속은 깔때기 apex/축 근처에서 우리 workspace projection에도 발생 가능 — 방어 논리(QP의 연속성, FK 검증) 준비 필요.

### Gaps
- Bloom et al. 2026 본문 미확인(유료, arXiv 미발견): 플랫폼(위치제어/토크제어), 지연 고려 여부, 이산시간 구현, 실제 tip 보장 범위를 확인하지 못함.
- 사용자가 언급한 "Bowyer & Rodriguez y Baena review"는 이번 검색에서 원문 확인 못함(일반적으로 Bowyer, Davies, Rodriguez y Baena, "Active Constraints/Virtual Fixtures: A Survey," IEEE T-RO 2014로 알려져 있으나 2020 이전이며 본 조사에서 검증하지 않음).
- Selvaggio의 2020년 이후 shared-control/VF 논문(예: 저널판)과 Pruks 2022 저널판의 정확한 서지·내용 미확인.
- 6D Variable VF(IROS 2024) 저자·정량 결과 미확인.

## Q2. 비전 기반 삽입 assistance / shared autonomy (visual servoing 보조, wrist-camera 정렬, haptic-free 카메라 원격조작 보조, markerless 손 추적 입력)

### Takeaway
삽입용 비전 assistance는 (i) haptic VF + in-hand camera visual servoing(Mühlbauer 2024), (ii) 학습된 residual copilot(Sha et al. 2026, peg insertion·nut threading 포함)이 가장 가깝다. 그러나 **markerless 손 추적(MediaPipe 등)을 입력으로 하면서 삽입 보조/VF를 제공하는 연구는 찾지 못했다** — MediaPipe 기반 저가 암 원격조작(PiPER 포함)은 많지만 모두 단순 매핑+워크스페이스 클램프 수준이다.

### Cited Findings
- **Sha, Wang, Huang, Loquercio, Li, "Efficient and Reliable Teleoperation through Real-to-Sim-to-Real Shared Autonomy," arXiv:2603.17016 (v2 2026-03-20) [V — arXiv HTML 확인]**: NIST board #1의 Gear Meshing, Nut Threading, Peg Insertion; UFactory xArm7 + wrist F/T 센서; 입력은 GELLO 교시암; PPO로 학습한 residual copilot이 운영자 명령에 보정량 가산, kNN "human surrogate"(실 원격조작 5분 미만 데이터), task-space admittance 제어; 형식적 보장 없음; 16명(초보 12, 숙련 4), nut threading 성공률 최대 30% 향상, sim peg insertion 진행도 0.85→0.99; copilot 데이터로 학습한 diffusion policy 11/20 vs 1/20; 서보 추종오차는 PID/admittance gain 보정·domain randomization 외에 명시적으로 다루지 않음 — [arXiv](https://arxiv.org/pdf/2603.17016)
  - 우리와 차이: 학습 기반(보장 없음), 고급 협동로봇+F/T, 기구학적 교시암 입력, 단일 팔. 우리는 모델 기반 CBF 보장, F/T 없음, 카메라 손 추적, 양팔.
- **Mühlbauer et al. RA-L 2024** (Q1 참조): in-hand 카메라 visual-servoing VF로 ≤0.7 mm 커넥터 삽입 — [PDF](https://publications.idiap.ch/attachments/papers/2024/Muhlbauer_RAL_2024.pdf)
- **"From Perception to Assistance: Open-Vocabulary Shared Autonomy for Robotic Manipulation," arXiv:2607.17323 [S]**: ZED 2i RGB-D로 운영자 손 추적, potential-field assistance 레이어, 사족보행 모바일 매니퓰레이션(삽입 아님) — [arXiv](https://arxiv.org/html/2607.17323) — **카메라 손 추적 + assistance 결합이 존재한다는 점에서 부분 위험**, 단 삽입·hard 보장·저가 암 오차 고려는 확인 안 됨.
- 자율 visual servoing 삽입(원격조작 아님): 다중 매니퓰레이터 multi peg-in-hole용 virtual-force visual servo, clearance 0.2 mm 양팔 dual peg-in-hole 100% 성공, 카메라 캘리브레이션 오차에 강건; RA-L 2025-12 승인 표기 — arXiv:2407.10570 [S] — [arXiv](https://arxiv.org/pdf/2407.10570)
- MediaPipe 손 추적 저가 암 원격조작 사례: AgileX PiPER를 깊이카메라+MediaPipe로 제어(21 keypoint) — [Hackster.io](https://www.hackster.io/agilexrobotics/control-piper-arm-with-hand-gestures-7c2779); RealSense D435 + MediaPipe Hands + cuRobo 6-DoF 제어(가상 TCP를 중지 기저부에 두어 drift 감소) — [GitHub](https://github.com/bthwthw/vision-based-robot-teleoperation); 웹캠 기반 다관절 암 제어, 추적 노이즈 하 다관절 매핑의 운영 한계 언급 — [MDPI Biomimetics](https://www.mdpi.com/2313-7673/11/2/151) [S]
- ViHaTeleop(arXiv:2608.16572): 운영자 시작 자세 대비 손목 상대 매핑, 작업공간 박스 클램프, IK 실패 시 마지막 유효 명령 유지 — 삽입 과제 아님 [S] — [arXiv](https://arxiv.org/pdf/2608.16572)
- TelePreview(arXiv:2412.13548): 가상 팔 미리보기 assistance 원격조작 — 세부 미확인 [S] — [arXiv](https://arxiv.org/pdf/2412.13548)

### Inferences
- "haptic-free 카메라 손 추적 원격조작 + 삽입용 hard 안전 fixture + wrist camera 상대위치 보정"의 조합은 확인한 범위에서 선행 사례 없음. 다만 개별 요소(손목 카메라 VS fixture, 카메라 손 추적 + potential-field 보조, residual copilot 삽입 보조)는 각각 존재하므로 "조합 + 저가 서보 오차 예산 + 보장"으로 신규성을 주장해야 함.
- haptic 피드백이 없는 경우 VF는 운영자에게 힘으로 전달되지 않으므로, 우리 방식은 "명령 필터(command filter)"형 forbidden region에 가깝다. 이 점이 haptic VF 계열(Bloom, Mühlbauer, SoftNash)과의 근본적 차이이며, 운영자–필터 불일치(“fighting”)를 시각 피드백만으로 처리해야 한다는 새로운 이슈가 생긴다(SoftNash 문제의식과 연결).

### Gaps
- MediaPipe/markerless 손 추적 입력 + 삽입 보조를 다룬 동료심사 논문은 찾지 못함(검색 범위 한계 가능).
- arXiv:2607.17323, 2412.13548의 정확한 assistance 방식과 평가 수치 미확인.

## Q3. 양팔 원격조작 조립 assistance (한 팔 고정, 다른 팔 삽입)

### Takeaway
"한 팔은 부품을 잡고/누르고 다른 팔(또는 사람)이 삽입"하는 구조는 UCL 계열 협업 양팔 프레임워크와 Rakita et al.(2019) 양팔 shared control에 있으나, 고정 팔 + 삽입 팔에 각각 다른 assistance(고정/누름 vs CBF 깔때기)를 주는 원격조작 연구는 찾지 못했다.

### Cited Findings
- "Collaborative Bimanual Manipulation Using Optimal Motion Adaptation and Interaction Control," arXiv:2206.00528 (UCL): 원격 운영자가 두 팔로 부품을 잡고 유지, 현장 운영자가 물리 상호작용으로 조립 미세조정; 커넥터 삽입·다중 운영자 부품 조립 실험 [S] — [arXiv](https://arxiv.org/pdf/2206.00528); [UCL Discovery](https://discovery.ucl.ac.uk/10172958/1/Collaborative_Bimanual_Manipulation_Using_Optimal_Motion_Adaptation_and_Interaction_Control_Retargeting_Human_Commands_to_Feasible_Robot_Control_References.pdf)
- Rakita et al., "Shared control–based bimanual robot manipulation," Science Robotics 2019: 로봇 팔이 운영자 팔 동작을 모사하되 양손 행동 어휘 기반 on-the-fly assistance 제공(2020 이전) [S] — [Wisconsin](https://peopleandrobots.wisc.edu/publications/shared-control-based-bimanual-robot-manipulation/)
- Xi et al. 2019(IJARS): 시연학습 기반 shared control로 양팔 peg-in-hole에서 직접 원격조작 대비 작업부하 감소·효율 향상(2020 이전) [S] — [SAGE](https://journals.sagepub.com/doi/10.1177/1729881419857428)
- 자율 양팔 dual peg-in-hole visual servo(arXiv:2407.10570) — 원격조작 아님 [S] — [arXiv](https://arxiv.org/pdf/2407.10570)
- Sha et al. 2026, Mühlbauer 2024 모두 단일 팔 삽입 — [arXiv](https://arxiv.org/pdf/2603.17016); [PDF](https://publications.idiap.ch/attachments/papers/2024/Muhlbauer_RAL_2024.pdf)

### Inferences
- 양팔 역할 분담(고정·누름 + 삽입·회전)과 삽입 팔 전용 CBF fixture는 상대적으로 덜 다뤄진 영역. 단 Rakita류 "양손 행동 어휘 기반 보조"가 개념적 선행이므로 인용·차별화 필요.

### Gaps
- 2020–2026 양팔 원격조작 조립 assistance(특히 ALOHA류 양팔 저가 플랫폼에서 한 팔 고정 보조)를 체계적으로 검색하지 못함. 2206.00528의 정확한 연도·게재처 미확인.

## Q4. 저가 암(PiPER, SO-100, ARX, ALOHA급)에서 서보 부정확성을 다룬 접촉-풍부 삽입 연구

### Takeaway
저가 암의 백래시·엔코더 노이즈·직렬 구동 지연을 하드웨어/제어로 보정하는 연구와 커뮤니티 보고는 있으나, **측정된 추종오차 예산을 원격조작 안전 fixture(속도 제한)에 연결하거나 wrist camera로 팁 bias를 보정해 삽입을 수행한 연구는 찾지 못했다.** PiPER를 다룬 학술 논문은 검색에서 나오지 않았다.

### Cited Findings
- 저가 원격조작 암에 dual-motor 백래시 제어 + 정지마찰 보상을 넣어 일상 조작 정밀도 확보(시스템 그림에 wrist camera는 있으나 오차 보정 용도는 미확인), arXiv:2503.10070 [S] — [arXiv](https://arxiv.org/pdf/2503.10070v1)
- SO-100 프로젝트에서 엔코더 노이즈·기계적 백래시·직렬 구동 지연을 비이상성으로 보고(블로그, 비학술) [S] — [Medium](https://medium.com/@hehu2280/behind-a-failed-robot-learning-project-dataset-engineering-training-and-inference-efc1c2bd10e8)
- SO-101 키트 제조사가 백래시를 실제 문제로 인정(HN, 비학술) [S] — [HN](https://hn.svelte.dev/item/44240302)
- GELLO: 저가 기구학 복제 교시암 원격조작(오차 보정·삽입 보장 아님) — [arXiv](https://arxiv.org/html/2309.13037v2); U-ARM 초저가 교시 인터페이스 — [arXiv](https://arxiv.org/pdf/2509.02437) [S]
- Sha et al. 2026은 xArm7(저가 아님)에서 PID/admittance gain 보정과 domain randomization으로만 컨트롤러 불일치를 처리 — [arXiv](https://arxiv.org/pdf/2603.17016)

### Inferences
- "저가 위치제어 서보의 실측 추종오차를 예산으로 삼아 구멍 근처 속도를 제한하고, commanded-tip CBF 보장을 actual-tip 여유(margin)로 연결"은 확인 범위에서 신규성 가능성이 가장 높은 요소. 단 Bloom 2026의 tracking–safety 분석과의 관계를 반드시 정리할 것.

### Gaps
- PiPER/ARX/ALOHA 플랫폼의 정량 추종오차·반복정밀도와 삽입 성공률을 보고한 학술 자료 미발견.
- 2503.10070 저자·플랫폼·wrist camera 사용 여부 미확인.

## Q5. 연구별 요약표 (설정 / 입력 / 로봇 / 보장 / 평가 / 우리와 차이 / 위험)

### Takeaway
위험도 상: Bloom 2026(CBF VF + 추종–안전 trade-off), Mühlbauer 2024(손목 카메라 VS fixture로 정밀 삽입). 위험도 중: 원뿔 VF+비전 보정(Machines 2022), 6D Variable VF(IROS 2024), Sha 2026(삽입 shared autonomy), open-vocabulary SA(카메라 손 추적+보조). 우리 고유 조합(haptic-free markerless 손 추적 + 저가 서보 + commanded-tip CBF 깔때기 + 이산 FK 검증 + 추종오차 예산 속도 제한 + 손목 카메라 bias 보정 + 양팔 고정/삽입)은 미발견.

### Cited Findings
| 연구 | 설정/과제 | 입력 | 로봇 | 보장 | 평가 | 우리와 차이 | 위험 | 확인 |
|---|---|---|---|---|---|---|---|---|
| Bloom+ ToH 2026 [DOI](https://doi.org/10.1109/toh.2026.3655615) | 모바일 매니퓰레이터 pHRI, 모의 온도 스캔 | haptic | 매니퓰레이터(미상) | CBF: 로봇 overshoot 방지, 추종 gain/decay 비 분석 | 이론+실험(N 미상) | 삽입 아님, haptic, 저가 서보 실측 예산·카메라 보정 없음 | 상 | A |
| Inui & Ryu arXiv 2511.22087 [link](https://arxiv.org/html/2511.22087v1) | 경로 추종 VF | 6-DoF haptic | 미상 | 없음(게임이론 권한 조절) | 12명, TLX·SoA | 안전 보장 아님 | 하 | A |
| Braglia+ arXiv 2405.03473 / RA-L 2024 [link](https://arxiv.org/abs/2405.03473) | 곡선 VF 투영 불연속 | HRI(물리 상호작용) | 미상 | 없음(연속성 개선) | 2 HRI 시나리오 | 투영 특이점 이슈 공유 | 하(방어 필요) | A |
| Mühlbauer+ RA-L 2024 [PDF](https://publications.idiap.ch/attachments/papers/2024/Muhlbauer_RAL_2024.pdf) | CubeSat/PCB 커넥터 삽입 ≤0.7 mm | KUKA LWR haptic | KUKA LWR(토크제어) | 없음(확률 PoE 임피던스) | 15명, 27.8 s, SUS 70.2 | 고가·haptic·soft, 단일 팔 | 상 | V |
| Mühlbauer+ arXiv 2506.10239 [link](https://arxiv.org/abs/2506.10239) | 통합 확률 VF | haptic | 다수 | 언급 없음 | 전문가 평가 | 동상 | 중 | A |
| 6D Variable VF, IROS 2024 [link](https://ieeexplore.ieee.org/document/10801971) | swab 삽입 | haptic | 미상 | energy tank 수동성 | 미상 | 삽입선 유도, haptic | 중 | S |
| Machines 2022 원뿔 VF [link](https://doaj.org/article/0d8863ccfe24452b88deed79a6e28ba9) | 구강 수술 | master–slave | 미상 | 반발력(soft) | 미상 | 원뿔+비전 보정 존재 | 중 | S |
| Sha+ arXiv 2603.17016 [link](https://arxiv.org/pdf/2603.17016) | NIST peg/gear/nut | GELLO | xArm7+F/T | 없음(RL residual) | 16명, 나사 +30% | 학습 기반·F/T·고급 암 | 중 | V |
| Open-vocab SA arXiv 2607.17323 [link](https://arxiv.org/html/2607.17323) | 모바일 조작 | RGB-D 손 추적 | 사족+암 | potential field | 미상 | 삽입 아님 | 중 | S |
| UCL bimanual arXiv 2206.00528 [link](https://arxiv.org/pdf/2206.00528) | 양팔 조립·커넥터 | 원격+현장 물리 | 양팔 | 최적 모션 적응 | 실험 | 한 팔 고정 구조 유사, 보장/카메라 손 추적 없음 | 중 | S |
| Pruks & Ryu ICRA 2020 [scite](https://scite.ai/authors/vitalii-pruks-AG5aa) | 비구조 환경 VF 생성, peg-in-hole | haptic(추정) | 미상 | 없음 | peg-in-hole 개선(2018) | 사용자 지정 VF | 중 | S |

### Inferences
- 논문 서술 권장: "기존 CBF-VF(Bloom 2026)는 haptic 입력과 추종 gain 기반 분석, 기존 비전 VF(Mühlbauer 2024)는 토크제어 암에서 soft 확률 가이던스를 쓰는 반면, 본 연구는 force feedback 없는 markerless 손 추적에서 저가 위치제어 서보의 실측 추종오차를 예산화하여 commanded-tip hard 보장을 actual-tip 여유로 확장하고, 손목 카메라로 팁 bias를 보정한다"로 차별화.

### Gaps
- Bloom 2026, 6D Variable VF, VLM-VF(IJCAS 2026), Pruks 2022의 원문 확보 및 정량 비교 필요.
- "Bowyer & Rodriguez y Baena" 리뷰, Selvaggio 2020년 이후 작업은 이번 조사에서 검증되지 않음.
