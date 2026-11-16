# 접촉이 많은 정밀 조립(peg-in-hole, 나사체결, 가구조립) 학습 연구: 벤치마크, 방법, 평가 프로토콜, 학회

> 조사일 기준 2026-11-15. 이번 세션에서 웹으로 확인한 항목에는 출처 링크를 달았다. **[미검증]** 표시 항목은 조사자의 사전지식에 기반한 것이라 이번 세션에서 1차 출처로 확인하지 못했다. 최종 보고서에 쓰기 전에 반드시 다시 확인해야 한다.
> 사용자 과제 맥락: IKEA UTTER 아동용 테이블. 다리를 코너 구멍에 삽입(챔퍼 포함 허용 클리어런스 약 2 mm로 가정)한 뒤 "잡기-비틀기-놓기"를 반복해 체결한다. 하드웨어는 AgileX Piper 양팔이고, 이후 Unitree G1로 옮길 예정이다.

## Q1. 조립 벤치마크와 환경: 과제, 지표, 공차

### Takeaway
- 정밀 조립 표준 벤치마크는 두 갈래다.
  - NVIDIA 계열(Factory, IndustReal, AutoMate): 서브밀리미터 클리어런스(0.5~0.6 mm), sim-to-real RL.
  - 가구 조립 계열(IKEA Furniture Env, FurnitureBench/FurnitureSim): 장기 과제(long-horizon), 모방학습, 나사 돌리기 포함.
- UTTER 과제(약 2 mm 클리어런스 + 반복 비틀기 체결)와 가장 가까운 공개 벤치마크는 FurnitureBench다. 테이블 다리를 끼워 돌리는 one_leg와 round_table이 해당된다. 정밀도 비교 기준(IndustReal 0.5 mm, ManiSkill 3 mm)을 함께 쓰면 공차 축에서 위치를 잡을 수 있다.

### Cited Findings
**FurnitureBench / FurnitureSim**
- FurnitureBench: Reproducible Real-World Benchmark for Long-Horizon Complex Manipulation. Heo, Lee, Lee, Lim. RSS 2023, DOI 10.15607/RSS.2023.XIX.041, arXiv 2305.12821. 3D 프린팅 가구 모델, 로봇 제어 스택, 환경 설정 가이드를 공개했다. 200시간 이상, 5000개 이상의 데모와 체계적인 초기화 절차를 제공한다. 고속 시뮬레이터 FurnitureSim도 함께 공개했다. Best System Paper 후보였다 — [RSS proceedings](https://www.roboticsproceedings.org/rss19/p041.html), [arXiv](https://arxiv.org/abs/2305.12821)
- FurnitureBench 전체 조립에서 IL과 offline RL 방법은 12개 서브태스크 중 평균 약 2개만 완료했다(2차 요약 기준) — [arXiv](https://arxiv.org/abs/2305.12821)

**IKEA Furniture Assembly Environment**
- IKEA Furniture Assembly Environment for Long-Horizon Complex Manipulation Tasks. Lee, Hu, Yang, Yin, Lim. arXiv 1911.07246. GitHub BibTeX에는 ICRA 2021로 표기돼 있다 — [arXiv](https://arxiv.org/abs/1911.07246), [GitHub](https://github.com/clvrai/furniture)
- MuJoCo 기반이다. 가구 모델 수는 논문에 80개 이상, README에 60개 이상으로 서로 다르다. Sawyer와 Baxter를 지원하고, 도메인 랜덤화, 임피던스 제어, IK, 키보드 텔레옵을 제공한다 — [arXiv](https://arxiv.org/abs/1911.07246), [GitHub](https://github.com/clvrai/furniture)

**Factory**
- Factory: Fast Contact for Robotic Assembly. Narang et al. (NVIDIA). RSS 2022, DOI 10.15607/RSS.2022.XVIII.035, arXiv 2205.03532. nut-bolt 상호작용 1,000개를 실시간 이상 속도로 시뮬레이션한다. 부품 모델 60개, 조립 환경 3개, 컨트롤러 7개를 제공하고, nut-bolt RL 정책을 개념 증명으로 보였다. Isaac Gym판과 Isaac Lab판이 있다 — [RSS proceedings](https://roboticsproceedings.org/rss18/p035.html), [NVIDIA](https://research.nvidia.com/publication/2022-05_factory-fast-contact-robotic-assembly)

**IndustReal**
- IndustReal: Transferring Contact-Rich Assembly Tasks from Simulation to Reality. Tang, Lin, Akinola, Handa, Sukhatme, Ramos, Fox, Narang. RSS 2023, arXiv 2305.17110 — [arXiv](https://arxiv.org/abs/2305.17110), [RSS](https://roboticsconference.org/2023/program/papers/039/)
- 과제 구성(IndustRealKit) — [ar5iv](https://ar5iv.labs.arxiv.org/html/2305.17110)
  - peg: 원형과 사각형 각각 8, 12, 16 mm, 클리어런스 0.5~0.6 mm
  - 기어: 지름 20, 40, 60 mm, 직경 클리어런스 0.5 mm
  - 커넥터: NEMA 1-15P, 5-15P
  - 부품: 3D 프린팅 부품 20개, 구매 부품 17개(NIST 금속 peg 포함)
- 저자들은 "ISO 286 상한에 맞춘" 0.5~0.6 mm 클리어런스를 사용했다고 밝혔다. 이전 sim-to-real 연구들은 대개 1 mm 이상이었다는 점과 대비된다 — [ar5iv](https://ar5iv.labs.arxiv.org/html/2305.17110)
- 실물 결과는 Franka Panda와 손목 장착 D435로 얻었다. 600회 이상 시행에서 성공률 83~99%였다. Insert 120회 기준 peg 76.7%, 기어 92.5%, 커넥터 85%였다. 다만 표와 본문 수치가 일부 일치하지 않는다(원문 자체의 불일치) — [ar5iv](https://ar5iv.labs.arxiv.org/html/2305.17110)

**AutoMate**
- AutoMate: Specialist and Generalist Assembly Policies over Diverse Geometries. Tang et al. (USC/NVIDIA). RSS 2024, arXiv 2407.08028 — [RSS proceedings](https://roboticsproceedings.org/rss20/p064.html), [arXiv](https://arxiv.org/abs/2407.08028)
- 시뮬레이션에서는 조립 80개를 specialist 정책으로 성공률 80% 이상 달성했다(500k 시행) — [arXiv](https://arxiv.org/abs/2407.08028)
- 실물 zero-shot에서는 조립 20개, 200회 시행 기준 specialist 86.5%, generalist 84.5%였다 — [arXiv](https://arxiv.org/abs/2407.08028)
- 사용한 기법은 assembly-by-disassembly, RL+모방, DTW, 정책 증류다 — [arXiv](https://arxiv.org/abs/2407.08028)

**ASAP**
- ASAP: Automated Sequence Planning for Complex Robotic Assembly with Physical Feasibility. Tian et al. (MIT CSAIL 등). arXiv 2309.16909, ICRA 2024(검색 요약 기준) — [arXiv](https://arxiv.org/abs/2309.16909), [project](https://asap.csail.mit.edu)
- 조립 순서 계획 연구다. 중력 안정성을 고려하고 disassembly 트리 탐색을 사용한다. 실물 시연은 xArm 7과 Robotiq 2F-140으로 했다. 접촉 정밀 제어 벤치마크는 아니다 — [project](https://asap.csail.mit.edu)

**NIST Assembly Task Boards**
- Kimble et al., Benchmarking Protocols for Evaluating Small Parts Robotic Assembly Systems, IEEE RA-L 2020. 태스크보드 3종으로 나사 체결(threading), 스냅핏, 기어 맞물림 등을 평가하고 조립과 분해 프로토콜을 정의한다 — [NIST](https://www.nist.gov/document/benchmarking-protocols-evaluating-small-parts-robotic-assembly-systems)
- 후속 연구는 Frontiers in Robotics and AI 2022의 변형체(와이어, 벨트) 태스크보드다. 주 태스크보드 4종과 경진대회 보드를 다루고, 사람의 조립 시간 기준선과 비교하는 방법을 제시한다 — [Frontiers](https://www.frontiersin.org/articles/10.3389/frobt.2022.999348/text)
- NIST 발표 자료는 나사 구멍이 반복 사용으로 마모돼 성능에 영향을 준다는 점을 문제로 제기한다 — [NIST](https://www.nist.gov/node/1607586)

**ManiSkill PegInsertionSide**
- 기본 클리어런스는 3 mm다(`_clearance = 0.003`). 성공 조건은 peg 끝이 박스 중심 0.015 m 이내에 들어오는 것이다 — [ManiSkill source](https://maniskill.readthedocs.io/en/latest/_modules/mani_skill/envs/tasks/tabletop/peg_insertion_side.html)
- 일부 연구는 학습을 쉽게 하려고 클리어런스를 0.01로 넓혀 사용했다 — [arXiv 2601.08731](https://arxiv.org/pdf/2601.08731)
- 관련 문헌: ManiSkill2 (arXiv 2302.04659) — [arXiv](https://arxiv.org/pdf/2302.04659)

**FurnitureBench를 사용하는 2025년 후속 연구**
- Query-Centric Diffusion Policy (QDP, arXiv 2509.18686)는 FurnitureBench의 삽입과 나사 돌리기 스킬에서 기준선 대비 50% 이상 향상을 보고했다 — [emergentmind](https://www.emergentmind.com/papers/2509.18686)

### Inferences
- UTTER 다리 체결은 FurnitureBench one_leg(다리를 끼워 돌리는 과제)와 구조가 사실상 같다. one_leg를 sim 비교 과제로 채택하면 ResiP, JUICER, QDP 등과 직접 비교할 수 있다.
- 공차 축 기준점은 다음과 같다.
  - IndustReal: 0.5~0.6 mm
  - ManiSkill PegInsertionSide: 3 mm
  - 사용자 과제: 약 2 mm(챔퍼 포함)
- 사용자 과제는 "저가 팔 + 중간 공차" 구간에 해당한다. 논문에서 공차 스윕(예: 3 → 2 → 1 → 0.5 mm, 3D 프린팅 지그)을 제시하면 기여 범위를 정량화할 수 있다.

### Gaps
- 다음 항목은 이번 세션에서 확인하지 못했다.
  - FurnitureBench 각 과제의 실제 클리어런스(mm)
  - ASAP의 데이터셋 공개 형태
- 다음 데이터셋과 과제는 **[미검증]**이다.
  - IKEA ASM: Ben-Shabat et al., WACV 2021, 사람 조립 비디오 데이터셋
  - IKEA-Manual: Wang et al., NeurIPS 2022 Datasets & Benchmarks
  - ARMBench: Mitash et al., ICRA 2023. Amazon 창고 피킹용이며 조립용이 아니다.
  - robosuite NutAssembly, robomimic Square, MimicGen Threading/ThreePieceAssembly. 이 중 CARP 논문이 MimicGen Threading 과제를 사용한 것은 확인했다 — [arXiv 2412.06782](https://arxiv.org/pdf/2412.06782)

## Q2. 정밀 삽입과 나사체결을 위한 학습 방법(residual, compliance/force, tactile, bimanual)

### Takeaway
- 2024~2026년의 주류는 세 가지다.
  - BC/Diffusion(청크) 위에 닫힌 루프 residual RL을 얹는 방식: ResiP
  - 사람 개입을 결합한 실물 RL: SERL, HIL-SERL. HIL-SERL은 Science Robotics 2025.
  - 데모에서 강성(compliance)이나 힘을 함께 학습하는 방식: ACP, ForceMimic
- 나사와 너트 체결은 FORGE(sim-to-real 힘 기반 RL, M16 너트) 같은 RL 계열이 주로 다룬다.

### Cited Findings
**Residual 계열**
- From Imitation to Refinement — Residual RL for Precise Assembly. Ankile, Simeonov, Shenfeld, Torne, Agrawal. arXiv 2407.16677. v1 제목은 "...Precise Visual Assembly"였고, v4는 2024-12 버전이다 — [arXiv](https://arxiv.org/abs/2407.16677)
  - 방법: 고정한 청크형 BC 정책 위에 스텝마다 닫힌 루프 residual RL(PPO, 희소 보상)을 얹는다. 이후 RGB 정책으로 증류한다 — [arXiv html](https://arxiv.org/html/2407.16677v4)
  - 시뮬레이션 성공률(%, low randomization, 1024 에피소드) — [arXiv html](https://arxiv.org/html/2407.16677v4)

    | 과제 | DP | ResiP |
    |---|---|---|
    | one_leg | 54 | 98 |
    | round_table | 12 | 94 |
    | lamp | 7 | 97 |
    | Factory peg-in-hole | 5 | 99 |
    | biman-insert | 33 | 93 |

  - 비교 기준선: MLP-S, MLP-C, DP, DP-DAgger, PPO-C(청크 MLP), IDQL, ResiP-C — [arXiv html](https://arxiv.org/html/2407.16677v4)
  - 실물 실험은 Franka, 10 Hz, one_leg에서 방법별 10회 시행이었다. Real+Sim이 약 50~60%, Real-only가 20~30%였는데, 본문과 표 수치가 완전히 일치하지는 않는다 — [arXiv html](https://arxiv.org/html/2407.16677v4)
  - 게재처는 arXiv 페이지에 표시돼 있지 않다. **ICRA 2025로 기억하지만 [미검증]**이다.
- JUICER: Data-efficient imitation learning for robotic assembly. Ankile, Simeonov, Shenfeld, Agrawal. arXiv 2404.03729. ResiP 참고문헌 [22]로 확인했다 — [arXiv html](https://arxiv.org/html/2407.16677v4)
  - 게재처 IROS 2024는 **[미검증]**이다.
- Residual Policy Learning. Silver, Allen, Tenenbaum, Kaelbling (MIT). arXiv 1812.06298. 미분 불가능한 기존 컨트롤러 위에 model-free RL로 residual을 학습한다 — [arXiv](https://arxiv.org/pdf/1812.06298)
- Residual Reinforcement Learning for Robot Control. Johannink, Bahl, Nair, ..., Levine. arXiv 1812.03201. 기존 피드백 제어기와 RL residual을 중첩했고, 실물 블록 삽입 조립으로 시연했다 — [ar5iv](https://ar5iv.arxiv.org/html/1812.03201)
  - 게재처 ICRA 2019는 이번 검색에서 **[미검증]**이다. 널리 인용되는 게재처이긴 하다.

**실물 RL(사람 개입)**
- Precise and Dexterous Robotic Manipulation via Human-in-the-Loop Reinforcement Learning (HIL-SERL). Luo, Xu, Wu, Levine. arXiv 2410.21845. Science Robotics 2025-08-20 게재, DOI 10.1126/scirobotics.ads5033(UC Berkeley 보도자료 기준) — [arXiv](https://arxiv.org/html/2410.21845), [press](https://www.brightsurf.com/news/LDE4YXX8/with-human-feedback-ai-driven-robots-learn-tasks-better-and-faster.html)
  - 1~2.5시간 학습으로 거의 완벽한 성공률을 얻었다고 보고했다. 같은 양의 사람 데이터를 쓴 IL 대비 성공률이 평균 101%(약 2배) 높았고, 사이클 타임은 1.8배 빨랐다. 과제에는 정밀 조립과 양팔 협조가 포함된다 — [arXiv](https://arxiv.org/html/2410.21845)
- SERL: A Software Suite for Sample-Efficient Robotic Reinforcement Learning. Luo et al. ICRA 2024, arXiv 2401.16013. **[미검증]**

**Compliance / force 계열**
- Adaptive Compliance Policy: Learning Approximate Compliance for Diffusion Guided Control. Hou, Liu, Chi, Cousineau, Kuppuswamy, Feng, Burchfiel, Song (Stanford/TRI). arXiv 2410.09309 — [arXiv](https://arxiv.org/abs/2410.09309)
  - 정책이 기준 자세, 가상 목표 자세, 강성을 함께 출력한다. 실물 과제(뒤집기, 닦기)에서 SOTA 비주얼모터 정책 대비 50% 이상 향상을 보고했다 — [arXiv](https://arxiv.org/abs/2410.09309)
  - 게재처 ICRA 2025는 **[미검증]**이다.
  - 후속 연구(Geiger et al., arXiv 2509.19696)는 ACP가 민감도 문제 때문에 peg-in-hole에는 쓰기 어렵다고 지적했다 — [arXiv](https://arxiv.org/html/2509.19696v3)
- ForceMimic: ACP 논문이 단계를 수동으로 나누고 휴리스틱으로 compliance를 정하는 동시기 연구로 소개한다 — [arXiv](https://arxiv.org/abs/2410.09309)
  - 저자, 게재처, arXiv 번호(Liu et al., arXiv 2410.07554로 기억)는 **[미검증]**이다.
- DIPCOM: diffusion으로 EE 자세와 강성을 함께 예측한다. Comp-ACT와 비교했다. arXiv 2410.19235 — [arXiv](https://arxiv.org/pdf/2410.19235v1)
- SI-Diff: 힘 도메인 diffusion 정책으로 탐색과 고정밀 삽입을 함께 학습한다. arXiv 2605.12247(2026-05) — [arXiv](https://arxiv.org/html/2605.12247)
- Pose-guided precise insertion diffusion policy: 상대 SE(3) 자세를 사용한다. 데모 7~10개로 삽입 과제 6종을 수행했다. arXiv 2505.09424 — [arXiv](https://arxiv.org/abs/2505.09424)

**나사와 너트 체결**
- FORGE: Force-Guided Exploration for Robust Contact-Rich Manipulation under Uncertainty. arXiv 2408.04587. 힘 기반 RL로 M16 너트 체결을 sim-to-real로 시연했다 — [arXiv](https://arxiv.org/pdf/2408.04587)
  - 저자(Noseworthy et al., NVIDIA/MIT)와 게재처는 **[미검증]**이다.
- Failure Forecasting Boosts Robustness of Sim2Real Rhythmic Insertion Policies. arXiv 2507.06519. 렌치로 너트를 반복 삽입하며 체결하는 RL 정책에 실패 예측과 복구 모듈을 붙였다. "반복 비틀기" 구조가 UTTER 체결과 유사하다 — [arXiv](https://arxiv.org/pdf/2507.06519)
- Automated Nut Threading (URI ICRL): 고전적 나사 체결 연구 페이지 — [URI](https://web.uri.edu/icrl/1074-2/)

**실물 가구 조립**
- Can robots assemble an IKEA chair? Suárez-Ruiz, Zhou, Pham (NTU). Science Robotics 2018, Vol. 3 Issue 17, DOI 10.1126/scirobotics.aat6385 — [EurekAlert](https://www.eurekalert.org/news-releases/710297), [manuscript](https://personal.ntu.edu.sg/cuong/docs/IKEA-chair-paper.pdf)
  - IKEA STEFAN 의자의 핀 삽입을 8분 55초에 수행했다. 산업용 6축 팔 2대와 3D 카메라를 사용했다 — [EurekAlert](https://www.eurekalert.org/news-releases/710297)
  - 모든 단계가 엔지니어에 의해 스크립트화됐다는 비판이 있다 — [SingularityHub](https://singularityhub.com/2018/04/23/robots-can-swim-fetch-lift-and-dance-but-can-they-assemble-an-ikea-chair/)

**기타**
- CARP (arXiv 2412.06782): coarse-to-fine 자기회귀 정책이다. MimicGen Threading에서 DP와 비교했고 추론 속도가 약 10배 빠르다 — [arXiv](https://arxiv.org/pdf/2412.06782)

### Inferences
- 사용자 파이프라인(손 추적 텔레옵 데모 → BC/DP → 정밀 보정)에는 ResiP 구조(고정 BC + 스텝 단위 residual)가 가장 잘 맞는다.
  - residual을 sim RL 대신 실물 HIL-SERL 방식이나 임피던스 제어(control theory 측)로 구현하면 "control theory + learning" 서사를 세울 수 있다.
- 반복 비틀기 체결은 FORGE와 Failure Forecasting처럼 "주기적 삽입·회전 + 실패 감지·복구"로 정식화된다. 회전 횟수와 체결 토크/깊이를 지표로 쓰는 것이 자연스럽다.
- 저가 팔에는 F/T 센서가 없을 수 있다. 이 경우 ACP나 DIPCOM처럼 강성을 출력하는 정책은 관절 전류 기반 힘 추정에 의존해야 한다.
  - ACP의 peg-in-hole 민감도 비판을 감안하면, 2 mm 챔퍼 삽입처럼 수동 순응(passive compliance)으로 해결 가능한 구간에서는 단순 임피던스와 탐색 전략이 강한 기준선이 될 수 있다.

### Gaps
- 다음 항목의 정확한 게재처가 미확인이다: ResiP, JUICER, ACP, ForceMimic, FORGE, SERL.
- 양팔 삽입(biman-insert 외)과 휴머노이드 G1 조립 관련 논문은 이번 세션에서 검색하지 못했다.
- 촉각(tactile) 삽입 계열은 검색하지 못했다. 예: GelSight 기반 삽입, Dong et al. 2021 등 **[미검증]**.

## Q3. 저가 팔의 정밀도 보고 사례(ALOHA, Piper 등)

### Takeaway
- 저가 팔로 정밀 삽입 공차(mm)를 정량 보고한 1차 문헌은 드물다. 대표 사례인 ALOHA/ACT도 "배터리 슬롯 삽입 80~90%" 수준의 과제 성공률만 보고하고 클리어런스는 명시하지 않는다.
- Piper의 ±0.1 mm는 반복정밀도(repeatability)에 대한 제조사 수치이고 절대정확도가 아니다.
- 따라서 "저가 팔 + 명시적 공차 스윕"은 그 자체로 기여가 될 수 있다.

### Cited Findings
- Learning Fine-Grained Bimanual Manipulation with Low-Cost Hardware (ALOHA/ACT). Zhao, Kumar, Levine, Finn. RSS 2023, DOI 10.15607/RSS.2023.XIX.016, arXiv 2304.13705 — [RSS](https://roboticsproceedings.org/rss19/p016.html), [arXiv](https://arxiv.org/pdf/2304.13705)
  - 시스템 비용은 2만 달러 미만이다. 10분 분량의 데모로 반투명 소스컵 열기와 배터리 슬롯 삽입 등 6개 과제에서 80~90% 성공률을 냈다 — [arXiv](https://arxiv.org/pdf/2304.13705)
  - 논문은 "학습이 저가, 저정밀 하드웨어로 정밀 작업을 가능하게 하는가"를 문제로 제기한다 — [arXiv](https://arxiv.org/pdf/2304.13705)
- AgileX PiPER 제조사 사양: 가반하중 1.5 kg, 도달거리 626 mm, 반복정밀도 ±0.1 mm, 무게 4.2 kg — [AgileX](https://global.agilex.ai/products/piper)
  - PiPER-X도 반복정밀도 0.1 mm이며, 삽입과 정렬 작업을 겨냥한 손목 구조를 홍보한다 — [openelab](https://openelab.io/products/agilex-piper-x-robot-arm)
  - 사양서에 "통제된 시험 환경의 결과이며 환경에 따라 달라질 수 있음"이라는 단서가 붙어 있다 — [InDro spec](https://indrorobotics.notion.site/Technical-Specifications-2961bb7999b280a384d4d3a3d5fe4afe)
- ASAP은 비교적 저가인 xArm 7로 실물 조립을 시연했다(순서 계획 중심) — [project](https://asap.csail.mit.edu)

### Inferences
- Piper의 반복정밀도 수치와 실제 엔드이펙터 절대오차(캘리브레이션, 카메라-로봇 외부 파라미터 오차, 백래시)를 직접 측정해 논문에 보고하는 것이 좋다.
  - 2 mm 클리어런스 대비 시스템 오차 예산을 제시하면 control 측 기여를 정당화하는 근거가 된다.
- IndustReal의 PLAI 실험에서 Franka 내장 제어기 정상상태 오차는 4.45 mm, PLAI 적용 후 약 2 mm였다. 고급 팔도 제어기에 따라 수 mm 오차가 생긴다는 근거로 쓸 수 있다 — [ar5iv](https://ar5iv.labs.arxiv.org/html/2305.17110)

### Gaps
- 다음 저가 팔의 peg 공차별 성공률 1차 문헌을 찾지 못했다: SO-100/SO-101(LeRobot), Piper 기반 Mobile ALOHA 변형, xArm.
- Unitree G1 팔의 반복정밀도 공식 수치를 확인하지 못했다.

## Q4. 대표적인 평가 프로토콜과 기준선

### Takeaway
- 상위 학회 조립 논문의 공통 패턴은 다음과 같다.
  - 시뮬레이션: 대규모 시행(수백~1024 에피소드 이상, 무작위화 수준별)
  - 실물: 조건당 10~20회, 총 100~600회
  - 단계별 성공 분해(grasp, insert, screw 등)
  - DP/ACT/BC 계열과 RL 미세조정 계열 기준선을 함께 비교
- 공차를 명시하는 논문은 정밀 sim-to-real 계열(IndustReal)에 주로 국한된다.

### Cited Findings
- ResiP — [arXiv html](https://arxiv.org/html/2407.16677v4)
  - sim: 과제당 1024 에피소드, low와 medium 무작위화(물체 ±1.5 cm/±5 cm)
  - 실물: 방법별 10회, 동일 초기 상태 사용
  - 단계별 성공 표 제시
- IndustReal — [ar5iv](https://ar5iv.labs.arxiv.org/html/2305.17110)
  - 실물: 과제별 120~160회, 총 600회 이상
  - Insert 지표를 "성공"과 "engagement(부분 결합)"로 분리
  - Place는 목표까지 거리(4.23±1.96 mm)로 보고
  - 보상과 커리큘럼 ablation 수행(curriculum 88.6% vs 무커리큘럼 66.8%)
- AutoMate: 실물 조립 20개 × 200회, zero-shot specialist/generalist 비교 — [arXiv](https://arxiv.org/abs/2407.08028)
- HIL-SERL: 같은 사람 데이터 양에서 IL 기준선과 비교하고, 성공률과 사이클 타임을 보고한다 — [arXiv](https://arxiv.org/html/2410.21845)
- NIST 태스크보드: 사람의 조립 시간 기준선과 비교하는 프로토콜이 있다 — [Frontiers](https://www.frontiersin.org/articles/10.3389/frobt.2022.999348/text)
- FurnitureBench: 체계적인 초기 상태 재현(task initialization) 도구를 제공해 실물 재현성을 확보한다 — [arXiv](https://arxiv.org/abs/2305.12821)

### Inferences
UTTER 논문에 권장하는 프로토콜(조사 결과를 종합한 제안):
- 실물 시행: 조건당 20회 이상, 동일 초기 배치 사용
- 단계별 성공률: grasp, align, insert, n회 비틀기, 체결 완료
- 공차 스윕: 3D 프린팅 구멍 3 / 2 / 1 / 0.5 mm
- 기준선
  - 스크립트 + 임피던스
  - ACT
  - Diffusion Policy
  - DP + residual(제안법)
  - 가능하면 HIL-SERL식 실물 RL
- 보조 지표
  - 사이클 타임
  - 접촉력 최대치
  - 사람 개입 횟수
- sim 비교: FurnitureSim one_leg와 Factory peg-in-hole에서의 결과를 함께 보고하면 ResiP 수치와 직접 비교할 수 있다.

### Gaps
- 상위 학회가 요구하는 "최소 실물 시행 수"에 대한 공식 규정은 찾지 못했다. 관행만 확인했다.

## Q5. 학회와 저널 지형: 2026/2027 사이클 일정과 기대치

### Takeaway
2026-11-15 기준 일정:
- ICRA 2027: 논문 마감이 이미 지났다(2026-09-15/16). 저널 논문의 ICRA 이관은 2026-12-31까지 가능하다.
- 다음 현실적 타깃은 IROS 2027이다. 마감은 2027-03-01경이고, 학회는 피렌체에서 9/26~10/1에 열린다.
- RA-L(+IROS 옵션)이나 CoRL 2027(마감은 2027년 5월 말경으로 추정)도 후보다.
- CoRL 2026은 8쪽에 Limitations 섹션이 필수였다. 보고된 바로는 제출 2,094편, 채택 687편(약 33%)이다.

### Cited Findings
**ICRA 2027**
- 논문 마감: 공식 페이지 본문에는 2026-09-15, 마감 목록에는 연장된 2026-09-16 23:59 PST로 표기돼 있다 — [ICRA 2027 CFP](https://2027.ieee-icra.org/announcements/call-for-technical-papers/)
- 결과 통지: 2027-01-31 — [ICRA 2027 CFP](https://2027.ieee-icra.org/announcements/call-for-technical-papers/)
- 개최지: 페이지 메뉴의 "Visit Seoul"로 보아 서울로 추정되지만 본문에서는 미확인이다 — [ICRA 2027 CFP](https://2027.ieee-icra.org/announcements/call-for-technical-papers/)
- T-RO, RA-M, RA-L, T-RL 논문은 PaperPlaza에서 ICRA 2027로 직접 이관할 수 있고, 저널 논문 이관은 2026-12-31까지다 — [ICRA 2027](https://2027.ieee-icra.org/?p=1964)

**IROS 2027**
- 마감은 2027-03-01(IEEE RAS 기준)이다. mldeadlines는 2027-03-02 07:59 UTC로 표기한다 — [IEEE RAS deadlines](https://www.ieee-ras.org/events/category/deadlines/), [mldeadlines](https://mldeadlines.com/conference/iros/)
- 2027-09-26 ~ 10-01, 이탈리아 피렌체 Fortezza da Basso에서 열린다 — [mldeadlines](https://mldeadlines.com/conference/iros/)

**CoRL 2026**
- 2026-11-09 ~ 12, 미국 오스틴에서 열린다 — [CoRL 2026](https://2026.corl.org/)
- 저자 지침 — [CoRL 2026 author instructions](https://2026.corl.org/contributions/instruction-for-authors)
  - 논문 마감: 2026-05-28(목). 다른 2차 출처는 5/29 AoE로 표기한다.
  - 분량: 본문 8쪽, camera-ready 9쪽
  - Limitations 섹션 필수(8쪽에 포함)
  - 이중 투고 금지
  - 영상 권장(250 MB, 3분 이내)
  - 실물 로봇 실험에 대한 명시적 요구는 없다.
- 결과 통지일: 2026-09-04 — [CoRL 2026 call for demos](https://2026.corl.org/contributions/call-for-demos)
- 제출 2,094편(전년 대비 약 3배), 채택 687편, 채택률 약 33%. 2차 출처(Digg)만 확인했다 — [Digg](https://digg.com/ai/ozl3pl3c)
- CoRL 2025의 채택 263편(oral 42 + poster 221)은 개인 위키 출처라 **미검증**이다 — [GitHub wiki](https://github-wiki-see.page/m/Heungwoo/research/wiki/CoRL-2025)

**이 분야의 대표 게재처(확인된 사례)**

| 학회/저널 | 확인된 논문 |
|---|---|
| RSS | Factory 2022, FurnitureBench 2023, IndustReal 2023, ALOHA 2023, AutoMate 2024 |
| ICRA | IKEA Env 2021, ASAP 2024 |
| Science Robotics | Suárez-Ruiz 2018, HIL-SERL 2025 |
| RA-L | NIST 태스크보드 2020 |

출처: [RSS18](https://roboticsproceedings.org/rss18/p035.html), [RSS19](https://www.roboticsproceedings.org/rss19/p041.html), [RSS20](https://roboticsproceedings.org/rss20/p064.html), [press](https://www.brightsurf.com/news/LDE4YXX8/with-human-feedback-ai-driven-robots-learn-tasks-better-and-faster.html), [NIST](https://www.nist.gov/document/benchmarking-protocols-evaluating-small-parts-robotic-assembly-systems)

### Inferences
- 이 분야 RSS 논문은 하드웨어와 데이터 재현성(오픈 키트, 대규모 실물 시행)을 강하게 보여주는 경향이 있다. FurnitureBench가 Best System Paper 후보에 오른 것이 그 예다.
- 전략 제안: 2027-03 IROS(또는 RA-L+IROS 옵션)에 첫 시스템과 방법 논문을 내고, 이어 CoRL 2027이나 RSS 2027에 학습 기여를 강화한 논문을 내는 순서가 현실적이다.
  - CoRL에는 Limitations 섹션과 실물 영상을 꼭 준비해야 한다.
  - G1 확장과 다수 가구로의 일반화가 쌓이면 T-RO나 IJRR, Science Robotics를 노릴 수 있다.

### Gaps
- 다음 정보는 이번 세션에서 1차 출처를 찾지 못했다.
  - RSS 2027 일정(통상 1~2월 마감)
  - CoRL 2027 일정
  - RA-L의 IROS 2027 옵션 마감(통상 학회 마감과 같은 시기)
  - ICRA/IROS 최근 채택률(통상 약 40~45%로 알려져 있으나 **미검증**)
  - T-RO, IJRR 심사 기간
- HRI 학회는 이 주제와 관련성이 낮아 조사하지 않았다.
