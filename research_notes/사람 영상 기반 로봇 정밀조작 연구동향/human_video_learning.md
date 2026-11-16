# 사람 영상 기반 로봇 조작 학습 (Video-to-Robot Transfer), 2019–2026

> 작성일 2026-11-15. 표기 규칙:
> - **[검증]** = 이번 세션에서 웹 검색/원문(arXiv, PMLR, RSS proceedings, CVF 등)으로 제목·저자·venue를 확인함.
> - **[미검증]** = 연구자 사전 지식에 근거한 서지 정보. 이번 세션에서 웹 확인을 하지 않음. 최종 보고서에 인용하기 전 arXiv에서 재확인 필요. 수치는 미검증 항목에서는 가능한 한 쓰지 않음.
> - 수치는 원 논문 abstract/본문 기준이며, 2차 요약 사이트에서만 확인된 것은 별도로 표시함.

---

## Q1. 접근 계열(approach families)과 대표 논문

### Takeaway
2023–2026 연구는 크게 5개 계열로 수렴함: (A) 손/물체 포즈 추출 + 리타게팅(Phantom, ZeroMimic, OKAMI, DemoDiffusion 등), (B) 물체 중심 flow/point-track 인터페이스(ATM, Track2Act, Im2Flow2Act, General Flow, Point Policy, Motion Tracks), (C) 사전학습 표현/어포던스(R3M, VIP, Voltron, VRB, HRP), (D) human+robot co-training(MimicPlay, EgoMimic, HAT), (E) 비디오 생성/월드모델(UniPi, AVDC, Dreamitate, Gen2Act, LAPA). 최근(2025–2026)에는 (F) **사람 영상 → 물체 궤적 보상 → 시뮬레이션 RL/잔차 RL**(Human2Sim2Robot, X-Sim, HuDOR, DemoBot, ManipTrans) 계열이 접촉이 많은 작업에서 리타게팅 한계를 보완하는 방향으로 부상함.

### Cited Findings

#### Surveys (1–3개)
- **Learning by Watching: A Review of Video-based Learning Approaches for Robot Manipulation**, Eze & Crick, arXiv 2402.07127 (2024년 2월 최초, v3 2025년 10월 개정). 비디오 특징 표현 학습, 물체 어포던스, 3D 손/몸 모델링, 대규모 로봇 리소스를 정리 [검증] — [arXiv](https://www.arxiv.org/abs/2402.07127)
- **Robot Learning from Human Videos: A Survey**, Xu et al., arXiv 2604.27621 (2026년 4월). 사람 영상 → 로봇 스킬 전이를 task-, observation-, action-oriented 경로로 나누는 계층적 분류 체계를 제시 [검증: 검색 스니펫 수준] — [arxivlens listing](https://arxivlens.com/paperview/details/robot-learning-from-human-videos-a-survey-2436-ccc6823c)
- **From Human Videos to Robot Manipulation: A Survey on Scalable Vision-Language-Action Learning with Human-Centric Data**, Feng et al., arXiv 2606.00054, IJCAI 2026 [검증: 검색 스니펫 수준] — [IJCAI 2026](https://www.ijcai.org/proceedings/2026/871); [arXiv html](https://arxiv.org/html/2606.00054v1)
- (부가) 접촉이 많은 작업의 모방학습 서베이(arXiv 2506.13498, 2025년 6월)는 peg-in-hole을 대표 예제로 쓰며, 접촉이 많은 작업의 IL을 다룬 서베이가 그전에는 없었다고 언급 [검증: 스니펫] — [arXiv PDF](https://arxiv.org/pdf/2506.13498v1)

#### (A) 손/물체 포즈 추출 + 리타게팅
- **Phantom: Training Robots Without Robots Using Only Human Videos**, Lepert, Fang, Bohg (Stanford), CoRL 2025, PMLR 305:4545–4565, arXiv 2503.00779 [검증] — [PMLR](https://proceedings.mlr.press/v305/lepert25a.html); [arXiv](https://arxiv.org/html/2503.00779v1)
  - 방법: HaMeR로 손 포즈를 추정하고 depth+ICP로 보정함. 엄지·검지 끝 중점을 EE 위치로, 엄지·검지 keypoint에 맞춘 평면과 주축을 EE 자세로, 손가락 끝 사이 거리를 그리퍼 개폐로 씀(궤적별 하위 20 퍼센타일은 완전 닫힘으로 처리). 영상에서 사람 손·팔을 inpaint하고 MuJoCo로 렌더링한 로봇을 덧입힌 뒤 Diffusion Policy로 학습함 — [arXiv](https://arxiv.org/html/2503.00779v1)
  - 하드웨어: Franka, Kinova Gen3 + Robotiq. RGBD 카메라와 extrinsic이 필요함 — 같은 출처
  - 결과(Franka, 각 25 rollout, Hand Inpaint 기준): Pick&Place Book 0.92, Stack Cups 0.72(두 컵의 지름 차이는 1.5 cm에 불과), Tie Rope 0.64, Rotate Box 0.72, Sweep Trash 0.40. Kinova OOD sweep: 0.64–0.84. Red Line(EgoMimic식 오버레이)과 Vanilla(이미지 편집 없음) 베이스라인은 in-distribution 전 과제에서 0% — 같은 출처
  - 검색 요약에는 "insertion" 과제가 언급되지만, v1 본문에는 별도의 insertion 과제가 없고 가장 가까운 것이 Stack Cups임(**주의: 버전 간 차이일 수 있음**) — 같은 출처; [project page](https://phantom-human-videos.github.io)
  - 저자가 밝힌 한계: 손 포즈 추정기의 가림(occlusion) 취약성, 사람과 같은 전략으로 수행 가능한 과제만 가능, pinch grasp만 가능, quasi-static 과제만 평가, latency mismatch 미해결. 사람 데이터는 teleop보다 "inherently less precise"하다고 인정함 — 같은 출처
- **ZeroMimic: Distilling Robotic Manipulation Skills from Web Videos**, Shi, Zhao, … Jayaraman (UPenn), ICRA 2025, arXiv 2503.23877 [검증] — [arXiv](https://arxiv.org/pdf/2503.23877); [UPenn page](https://seas.upenn.edu/~dineshj/publication/shi-2025-zeromimic)
  - EpicKitchens로 학습함. grasp affordance 검출기와, grasp 이후 6D 손목 궤적을 예측하는 image-goal-conditioned 정책으로 구성됨. 6개 스킬 패밀리(open, close, pour, pick-place, cut, stir), 2개 로봇. 실세계 out-of-the-box 성공률 71.0%, 시뮬 73.8%(9개 스킬). **이 수치는 검색 요약 기준이며 HTML 본문은 직접 열지 않음** — [arXiv abs](https://arxiv.org/abs/2503.23877v1)
- **OKAMI: Teaching Humanoid Robots Manipulation Skills through Single Video Imitation**, Jinhan Li, Yifeng Zhu, … Yuke Zhu (UT Austin/NVIDIA), CoRL 2024, PMLR v270, arXiv 2410.11792 [검증] — [PMLR](https://proceedings.mlr.press/v270/li25a.html); [project](https://ut-austin-rpl.github.io/OKAMI)
  - RGB-D 사람 영상 1개에서 object-aware retargeting을 수행함. 휴머노이드가 사람 동작을 따라 하되 물체 위치에 맞게 조정함. OKAMI rollout으로 학습한 closed-loop visuomotor 정책의 평균 성공률은 79.2%로, teleop 없이 달성함. 직접 rollout 71.7%(ORION 대비 우위)는 3차 요약에만 나온 수치라 미확인 — [arXiv](https://arxiv.org/abs/2410.11792)
- **DemoDiffusion: One-Shot Human Imitation using pre-trained Diffusion Policy**, Sungjae Park, Homanga Bharadhwaj, Shubham Tulsiani (CMU), arXiv 2506.20668 (2025.6, v3 2026.6) [검증: arXiv. venue 미확인] — [arXiv](https://arxiv.org/abs/2506.20668)
  - 손 동작을 근사 EE 궤적으로 kinematic retargeting한 뒤, 사전학습된 diffusion policy의 denoising으로 보정함. 이 과정은 사람 궤적을 "로봇이 실행 가능한 분포"로 투영하는 것에 해당함. 실세계 8개 과제 평균 83.8%. 비교 대상은 pre-trained policy 13.8%, kinematic retargeting 52.5% — 같은 출처
  - 한계: one-shot 전용이라 재사용 가능한 일반화 정책을 만들지 못함 — 같은 출처
- **VidBot: Learning Generalizable 3D Actions from In-the-Wild 2D Human Videos for Zero-Shot Robotic Manipulation**, Hanzhi Chen, Boyang Sun, Anran Zhang, Marc Pollefeys, Stefan Leutenegger, CVPR 2025, arXiv 2503.07135 [검증] — [arXiv](https://arxiv.org/abs/2503.07135); [CVPR](https://cvpr.thecvf.com/virtual/2025/poster/32561)
  - 단안 영상에서 depth foundation model과 SfM으로 metric 3D 손 궤적을 복원함. coarse-to-fine 어포던스 구조이며, diffusion으로 미세 궤적을 생성하고 test-time constraint로 가이드함. 13개 과제 zero-shot에서 비교 방법들을 크게 능가한다고 주장함 — 같은 출처
- **R+X: Retrieval and Execution from Everyday Human Videos**, Papagiannis, Di Palo, Vitiello, Johns, arXiv 2407.12957 [미검증: ICRA 2025로 기억]
- **DexMV: Imitation Learning for Dexterous Manipulation from Human Videos**, Qin et al., ECCV 2022, arXiv 2108.05877 [미검증]
- **VideoDex: Learning Dexterity from Internet Videos**, Shaw, Bahl, Pathak, CoRL 2022, arXiv 2212.04498 [미검증]
- **Robotic Telekinesis: Learning a Robotic Hand Imitator by Watching Humans on YouTube**, Sivakumar, Shaw, Pathak, RSS 2022, arXiv 2202.10448 [미검증]
- **Human-to-Robot Imitation in the Wild (WHIRL)**, Bahl, Gupta, Pathak, RSS 2022, arXiv 2207.09450 [미검증]
- **HOP: Hand-object interaction Pretraining from Videos**, Singh, Loquercio, Sferrazza, … Malik, arXiv 2409.08273 [미검증: venue 미확인]
- **ORION: Vision-based Manipulation from Single Human Video with Open-World Object Graphs**, Zhu, Lim, Stone, Zhu, arXiv 2405.20321 [미검증]. OKAMI의 비교 베이스라인 — [OKAMI 요약](https://arxiv.org/abs/2410.11792)
- **DITTO: Demonstration Imitation by Trajectory Transformation**, Heppert et al., IROS 2024 [미검증]. RGB-D 사람 영상 1개에서 물체 포즈 궤적을 추출해 전이함
- **SPOT: SE(3) Pose Trajectory Diffusion for Object-Centric Manipulation**, Hsu et al., ICRA 2025, arXiv 2411.00965 [미검증]. 물체 SE(3) 궤적이 embodiment-agnostic 인터페이스임
- **ScrewMimic: Bimanual Imitation from Human Videos with Screw Space Projection**, Bahety, Mandikal, Abbatematteo, Martín-Martín (UT Austin), RSS 2024 (Outstanding Student Paper finalist), arXiv 2405.03666 [검증] — [RSS proceedings](https://roboticsproceedings.org/rss20/p078.html); [project](https://robin-lab.cs.utexas.edu/ScrewMimic)
  - RGB-D 사람 양손 영상에서 hand tracking으로 손목 포즈와 접촉점을 얻고, 양손 사이의 상대운동을 **screw axis**로 해석함. 이 저차원 screw 공간에서 self-supervised로 fine-tune함. 과제: 병뚜껑 열기, 젓기 등. 원래 양팔 동작 공간에서 해석·fine-tune하는 베이스라인보다 우수함 — 같은 출처
  - (사용자 과제 관련성: 나사 체결이나 다리 돌려 끼우기는 본질적으로 screw motion이라 표현 측면에서 직접 참고 가능)

#### (B) 물체 중심 flow / point track 인터페이스
- **Any-point Trajectory Modeling for Policy Learning (ATM)**, Wen, Lin, So, Chen, Dou, Gao, Abbeel, RSS 2024, arXiv 2401.00025 [미검증]. 비디오에서 임의 점 궤적을 예측하고, 이를 조건으로 하는 정책을 소수 robot demo로 학습함
- **Track2Act: Predicting Point Tracks from Internet Videos enables Generalizable Robot Manipulation**, Bharadhwaj, Mottaghi, Gupta, Tulsiani, ECCV 2024, arXiv 2405.01527 [미검증]. 예측한 track으로 강체 변환을 계산해 open-loop 계획을 세우고, 소량 robot 데이터로 **residual correction policy**를 학습함
- **Flow as the Cross-Domain Manipulation Interface (Im2Flow2Act)**, Mengda Xu, Zhenjia Xu, … Shuran Song, CoRL 2024, arXiv 2407.15208 [검증] — [arXiv](https://arxiv.org/pdf/2407.15208); [project](https://im-flow-act.github.io)
  - 사람 영상으로 object flow 생성기를 학습하고, 시뮬 robot play 데이터로 flow-conditioned 정책을 학습함. 실세계 4개 과제(강체, 관절체, 변형체) 평균 81%이며 실세계 로봇 학습 데이터는 0. 과제별 수치(Pick&Place 90, Pour 80, Drawer 85, Cloth 70)는 3차 요약 기준 — 같은 출처
- **General Flow as Foundation Affordance for Scalable Robot Learning**, Yuan, Wen, Zhang, Gao, CoRL 2024, arXiv 2401.11439 [미검증]
- **Point Policy: Unifying Observations and Actions with Key Points for Robot Manipulation**, Haldar & Pinto (NYU), CoRL 2025 (PMLR 305), arXiv 2502.20391 [검증] — [PMLR](https://proceedings.mlr.press/v305/haldar25a.html)
  - offline 사람 영상만으로 학습하며 teleop 데이터는 쓰지 않음. 손·물체 keypoint를 관측·행동 공통 공간으로 씀(과제당 1프레임 사람 주석 필요). 새 물체 인스턴스에서 평균 74%로, 최강 베이스라인 대비 +73% — [project](https://point-policy.github.io)
- **Motion Tracks: A Unified Representation for Human-Robot Transfer in Few-Shot Imitation Learning (MT-π)**, Ren, Sundaresan, Sadigh, Choudhury, Bohg, arXiv 2501.06994 [검증: arXiv. venue 미확인] — [arXiv](https://arxiv.org/abs/2501.06994v1)
  - 이미지에서 2D motion track을 출력하고 멀티뷰로 3D 행동을 복원함. 사람 영상 약 10분과 robot demo 수십 개를 씀. 실세계 4개 과제 평균 86.5% — 같은 출처
- **HuDOR: Bridging the Human to Robot Dexterity Gap through Object-Oriented Rewards**, Guzey et al. (NYU), arXiv 2410.23289 [검증: arXiv. venue 미확인(ICRA 2025로 기억)] — [arXiv](https://arxiv.org/pdf/2410.23289); [project](https://object-rewards.github.io)
  - 사람 영상 1개의 리타게팅 궤적을 replay하면 형태 차이 때문에 자주 실패함. 그래서 사람·로봇 영상의 물체 point track(CoTracker) 유사도로 보상을 만들고, **residual policy online RL**로 보정함. 4개 과제에서 베이스라인 대비 4배, object-oriented reward는 일반 보상 대비 2.1배. Allegro hand 사용, music box 열기를 1시간 미만 online fine-tune으로 해결 — 같은 출처

#### (C) 사전학습 시각 표현 / 어포던스
- **R3M: A Universal Visual Representation for Robot Manipulation**, Nair et al., CoRL 2022, arXiv 2203.12601 [미검증]
- **VIP: Towards Universal Visual Reward and Representation via Value-Implicit Pre-Training**, Ma et al., ICLR 2023, arXiv 2210.00030 [미검증]
- **Language-Driven Representation Learning for Robotics (Voltron)**, Karamcheti et al., RSS 2023, arXiv 2302.12766 [미검증]
- **Real-World Robot Learning with Masked Visual Pre-training (MVP)**, Radosavovic, Xiao et al., CoRL 2022, arXiv 2210.03109 [미검증]
- **Affordances from Human Videos as a Versatile Representation for Robotics (VRB)**, Bahl, Mendonca, Chen, Jain, Pathak, CVPR 2023, arXiv 2304.08488 [미검증]
- **HRP: Human Affordances for Robotic Pre-Training**, Srirama et al., RSS 2024 [미검증]
- **An Unbiased Look at Datasets for Visuo-Motor Pre-Training**, Dasari et al., CoRL 2023 [미검증]. 사람 영상 사전학습의 이점이 데이터셋 선택에 따라 크게 줄어든다는 비판적 분석
- **XIRL: Cross-embodiment Inverse Reinforcement Learning**, Zakka et al., CoRL 2021 [미검증]

#### (D) Human + robot co-training (egocentric)
- **MimicPlay: Long-Horizon Imitation Learning by Watching Human Play**, Chen Wang et al., CoRL 2023, arXiv 2302.12422 [미검증]. 사람 play 영상으로 고수준 latent plan을 학습하고, 저수준은 robot teleop으로 학습함
- **EgoMimic: Scaling Imitation Learning via Egocentric Video**, Kareer et al. (Georgia Tech/Stanford), arXiv 2410.24221 [검증: arXiv. ICRA 2025 채택은 이번 검색에서 미확인] — [arXiv](https://arxiv.org/html/2410.24221v1); [project](https://egomimic.github.io)
  - Project Aria 안경으로 egocentric 영상과 3D 손 추적을 수집해 robot teleop 데이터와 co-train함. 저가 양팔 로봇을 사람과 kinematic·camera gap이 작게 설계함. 3개 실세계 과제에서 SOTA 대비 개선. "사람 데이터 1시간 추가 > 로봇 데이터 1시간 추가"가 핵심 결론. robot-only 대비 34–228% 향상은 2차 출처 — 같은 출처
- **EgoZero: Robot Learning from Smart Glasses**, Liu et al., arXiv 2505.20290 [미검증]
- **Humanoid Policy ~ Human Policy (HAT)**, Qiu et al., arXiv 2503.13441 [미검증: CoRL 2025로 기억]
- **EgoVLA**, Yang et al., arXiv 2507.12440 [미검증]
- **Mirage (cross-painting)**, L. Y. Chen et al., RSS 2024 [미검증]. 시각적 embodiment gap을 렌더링으로 메움. Phantom의 inpaint/overlay 계열과 같은 계통
- (비디오가 아닌 휴먼 데이터 대안) **UMI** (Chi et al., RSS 2024), **DexUMI** (Xu et al., CoRL 2025), **DexCap** (Wang et al., RSS 2024), **DexWild** (Tao et al., RSS 2025) [모두 미검증]. 손 대신 휴대형 그리퍼·외골격·글러브로 수집해 kinematic gap을 하드웨어 단계에서 제거함

#### (E) 비디오 생성 / 월드모델
- **Gen2Act: Human Video Generation in Novel Scenarios enables Generalizable Robot Manipulation**, Bharadhwaj, Dwibedi, Gupta, Tulsiani, Doersch, Xiao, Shah, Xia, Sadigh, Kirmani, CoRL 2025 (PMLR 305:3936–3951), arXiv 2409.16283 [검증] — [PMLR](https://proceedings.mlr.press/v305/bharadhwaj25a.html)
  - 사전학습 video 모델(fine-tune 없음)로 장면 이미지와 언어에서 사람 영상을 생성하고, 생성된 영상을 조건으로 하는 robot policy를 실행함 — [arXiv](https://arxiv.org/abs/2409.16283)
- **Learning to Act from Actionless Videos through Dense Correspondences (AVDC)**, Ko, Mao, Du, Sun, Tenenbaum, ICLR 2024, arXiv 2310.08576 [미검증]
- **Learning Universal Policies via Text-Guided Video Generation (UniPi)**, Du et al., NeurIPS 2023, arXiv 2302.00111 [미검증]
- **Dreamitate: Real-World Visuomotor Policy Learning via Video Generation**, Liang et al., CoRL 2024, arXiv 2406.16862 [미검증]. 사람이 도구를 쓰는 영상으로 video 모델을 fine-tune하고, 생성 영상 속 도구 6D 포즈를 추적해 로봇이 같은 도구를 쥐고 실행함
- **Latent Action Pretraining from Videos (LAPA)**, Ye et al., ICLR 2025, arXiv 2410.11758 [미검증]
- **GR-1 (Unleashing Large-Scale Video Generative Pre-training for Visual Robot Manipulation)**, Wu et al., ICLR 2024 [미검증]
- **Vid2Robot**, Jain et al., RSS 2024 [미검증]. 사람 영상을 prompt로 쓰는 정책
- **Structured World Models from Human Videos (SWIM)**, Mendonca, Bahl, Pathak, RSS 2023 [미검증]
- **V-JEPA 2** (Assran et al., 2025, arXiv 2506.09985), **DreamGen** (Jang et al., 2025, arXiv 2505.12705) [미검증]

#### (F) 사람 영상 → 물체 궤적 보상 → 시뮬레이션/잔차 RL (2025–2026 부상)
- **Crossing the Human-Robot Embodiment Gap with Sim-to-Real RL using One Human Demonstration (Human2Sim2Robot)**, Lum, Lee, C. Karen Liu, Bohg (Stanford), arXiv 2504.12609 (v3 2025.8) [검증: arXiv. venue 미확인] — [arXiv](https://arxiv.org/pdf/2504.12609)
  - RGB-D 사람 영상 1개에서 (i) 물체 6D 포즈 궤적과 (ii) pre-manipulation 손 포즈 하나만 추출함. (i)은 embodiment-agnostic 보상으로, (ii)는 RL 탐색 초기화에 씀. Kuka + Allegro로 zero-shot sim-to-real. object-aware open-loop replay 대비 +55% 이상, IL 대비 +68% 이상(grasp, non-prehensile, multi-step) — [arXiv html](https://arxiv.org/html/2504.12609v1)
- **X-Sim: Cross-Embodiment Learning via Real-to-Sim-to-Real**, Dan, Kedia, Chao, Duan, Pace, Ma, Choudhury (Cornell), CoRL 2025 oral (PMLR 305:816–833), arXiv 2505.07096 [검증] — [PMLR](https://proceedings.mlr.press/v305/dan25a.html); [project](https://portal.cs.cornell.edu/X-Sim)
  - 폰 스캔으로 photorealistic 시뮬을 복원하고, RGB-D 사람 영상의 물체 궤적을 보상으로 RL을 돌린 뒤, 이미지 조건 diffusion policy로 distill함. online domain adaptation 포함, teleop 0. 2개 환경 5개 과제에서 hand-tracking 및 sim-to-real 베이스라인 대비 task progress +30%. 데이터 수집 시간 1/10로 BC와 동급 — 같은 출처
- **DemoBot: Efficient Learning of Bimanual Manipulation with Dexterous Hands From Third-Person Human Videos**, Yucheng Xu, Xiaofeng Mao, … Zhibin Li, Robert B. Fisher (ByteDance Seed/Edinburgh), arXiv 2601.01651 (2026.1) [검증: arXiv. 저자 홈페이지 파일명상 ICRA 2026 추정(미확인)] — [arXiv](https://arxiv.org/abs/2601.01651v1); [Edinburgh PDF](https://homepages.inf.ed.ac.uk/rbf/PAPERS/yxuicra26.pdf)
  - 주석 없는 RGB-D 영상 1개를 엄격한 모방 목표가 아닌 "motion prior"로 취급함. 손·물체 동작 추출 후 **corrective residual RL**로 base action에 잔차를 더함. temporal-segment residual RL, success-gated reset, event-driven reward curriculum을 씀. 실세계 UR-3e + XHand에서 1-step 조립 90%, 다단계 조립 60%(2차 요약 기준 수치) — 같은 출처
- **ManipTrans: Efficient Dexterous Bimanual Manipulation Transfer via Residual Learning**, Kailin Li, Puhao Li, Tengyu Liu, Yuyang Li, Siyuan Huang (BIGAI), CVPR 2025, arXiv 2503.21860 [검증] — [CVF](https://openaccess.thecvf.com/content/CVPR2025/html/Li_ManipTrans_Efficient_Dexterous_Bimanual_Manipulation_Transfer_via_Residual_Learning_CVPR_2025_paper.html)
  - generalist trajectory imitator로 손 동작을 모방하고, 스킬별 specialist residual module로 물리 상호작용 제약을 보정함("motion imitation과 physical effect의 분리"). DexManipNet 3.3K episodes, 펜 뚜껑 끼우기(pen capping)·병뚜껑 돌려 열기(bottle unscrewing) 포함. 시뮬 중심 — 같은 출처
- **DexMachina** (Mandi et al., 2025), **Object-Centric Dexterous Manipulation from Human Motion Data** (Y. Chen et al., CoRL 2024), **ViViDex** (Z. Chen et al., ICRA 2025) [모두 미검증]

### Inferences
- 계열 A(리타게팅)는 데이터 수집이 가장 싸고 사용자 파이프라인(RealSense + 손 추적)과 가장 비슷하지만, 저자들 스스로 precision 한계를 인정함(Phantom: "less precise than teleop", pinch grasp·quasi-static 한정).
- 계열 F는 "사람 영상에서 **무엇을** 해야 하는지(물체 궤적·목표)만 가져오고, **어떻게**(접촉 동역학)는 RL/잔차로 로봇이 직접 배우게" 분리함. 사용자 과제(2 mm clearance 삽입 + 나사 체결)에 가장 적합한 철학으로 보임.
- ScrewMimic의 screw-axis 표현은 나사 체결·돌려 끼우기에 구조적으로 맞는 저차원 인터페이스임. 손 관절 리타게팅을 피하고 양손 상대운동만 전이하므로 Piper 같은 저가 6-DoF arm에 유리할 수 있음(추론).

### Gaps
- ATM, Track2Act, General Flow, AVDC, UniPi, Dreamitate, R+X, DexMV, VideoDex, MimicPlay, R3M/VIP/Voltron 등은 이번 세션에서 서지를 재확인하지 못함(도구 호출 예산). arXiv ID는 연구자 기억이므로 최종 보고서 전에 확인 필요.
- DemoDiffusion, Motion Tracks, Human2Sim2Robot, HuDOR, EgoMimic의 최종 채택 venue는 이번 검색으로 확정하지 못함.

---

## Q2. 정밀/접촉이 많은 작업(삽입, 나사 체결, 좁은 공차)을 달성한 연구와 보고된 정밀도, 명시적 실패

### Takeaway
"순수 사람 영상 → 로봇"으로 **mm 단위 공차의 삽입이나 나사 체결을 실세계에서 정량적으로 보고한 top-tier 논문은 이번 조사에서 찾지 못함**. 가장 근접한 사례는 (i) Phantom의 Stack Cups(지름 차 1.5 cm, 72%), (ii) ScrewMimic의 병뚜껑 열기(screw motion, 단 공차 미보고), (iii) ManipTrans의 pen capping/bottle unscrewing(시뮬), (iv) DemoBot의 조립 과제(실세계 1-step 90%, 다단계 60%, 공차 미보고), (v) MimicTouch의 접촉 삽입(사람 영상이 아닌 **사람 촉각 시연**)임. 접촉이 많은 영역에서는 거의 모든 연구가 잔차 RL, 시뮬 RL, 촉각, 임피던스 제어 같은 추가 보정을 붙임.

### Cited Findings
- Phantom: 과제는 pick-place, cup stacking, rope tying, box rotation, sweeping이며 모두 quasi-static임. 가장 좁은 공차는 컵 지름 차 1.5 cm(Stack Cups 0.72). 저자는 사람 데이터가 teleop보다 덜 정밀하고, 손 포즈 추정기가 가림에 약하며, latency mismatch를 다루지 않았다고 명시함 — [arXiv 2503.00779](https://arxiv.org/html/2503.00779v1)
- ScrewMimic: 병뚜껑 열기와 젓기 등 양손 screw 동작을 영상 1개로 학습하고 self-supervised fine-tuning으로 보정함. mm 공차는 보고하지 않음 — [RSS 2024](https://roboticsproceedings.org/rss20/p078.html)
- ManipTrans: DexManipNet에 pen capping, bottle unscrewing 포함. 시뮬 기반 residual로 물리 제약을 보정함 — [CVPR 2025](https://openaccess.thecvf.com/content/CVPR2025/html/Li_ManipTrans_Efficient_Dexterous_Bimanual_Manipulation_Transfer_via_Residual_Learning_CVPR_2025_paper.html)
- DemoBot: 저자들은 영상에는 접촉 동역학이 없다는 전제에서 RL을 설계함("contact-rich physical dynamics missing from the video"). 실세계 조립 1-step 90%, multi-step 60%(2차 요약) — [arXiv 2601.01651](https://arxiv.org/abs/2601.01651v1)
- **MimicTouch: Leveraging Multi-modal Human Tactile Demonstrations for Contact-rich Manipulation**, Kelin Yu et al. (Georgia Tech), CoRL 2024, arXiv 2310.16917 [검증] — [arXiv](https://arxiv.org/html/2310.16917v3); [CoRL PDF](https://lab-idar.gatech.edu/wp-content/uploads/2024/06/MimicTouch_CoRL_2024.pdf)
  - 사람이 촉각 센서를 달고 시연한 멀티모달(촉각+오디오) 데이터를 씀. 접촉이 많은 **insertion** 과제에서 평가하고, 로봇에서는 online residual RL로 fine-tune함. 사람 "영상"만이 아니라 촉각을 추가해야 했다는 점이 시사적임 — 같은 출처
- 사람 비디오 시연으로 고정밀 peg-in-hole을 수행하는 2026 저널 논문(ScienceDirect, *Robotics and Computer-Integrated Manufacturing*으로 추정, PII S073658452600058X): "geometric-constraint-based automatic pose refinement"로 사람 영상 시연을 로봇 고유수용 스킬로 바꾸고, 초기 IL 후 앙상블 RL로 보정함. 작은 포즈 오차가 큰 접촉력과 jamming을 낳는다고 서술함. **제목, 저자, 공차 수치는 403 차단으로 확인하지 못함** — [ScienceDirect](https://www.sciencedirect.com/science/article/abs/pii/S073658452600058X)
- 단일 시연 기반 고정밀 산업 삽입(Sensors/MDPI 계열, PMC10006960, 2023): 시연과 visual servoing으로 접근한 뒤 삽입을 수행함. top-tier venue는 아님 — [PMC](https://pmc.ncbi.nlm.nih.gov/articles/PMC10006960)
- 시연 이미지 1장으로 새 물체를 정렬한 뒤 최종 삽입은 **impedance control**로 전환하는 one-shot 고정밀 삽입 연구(NSF PAR 10572363). 날짜와 venue 미확인 — [NSF PAR](https://par.nsf.gov/servlets/purl/10572363)
- 2026 arXiv의 sub-mm 조립 연구들(촉각 보강 정밀 조립 "From Reach to Insert", arXiv 2605.04649; force-domain diffusion "SI-Diff", arXiv 2605.12247; "InsertAnything", arXiv 2609.24511 sim-to-real)이 존재함. 다만 사람 영상을 쓰는지는 확인하지 못했고, 대체로 robot/sim 데이터 기반으로 보임 — [2605.04649](https://arxiv.org/pdf/2605.04649); [2605.12247](https://arxiv.org/pdf/2605.12247); [2609.24511](https://arxiv.org/pdf/2609.24511)

### Inferences
- 사람 영상 계열의 정밀도 상한은 "cm 수준의 기하학적 정렬"에 머무르는 것으로 보임. HaMeR나 MediaPipe 같은 손 추정 오차(통상 수 mm–cm)와 그리퍼·손 형태 차이 때문에, 2 mm clearance 삽입을 영상만으로 해결한 사례는 없음.
- 따라서 사용자의 설계는 "영상 → 대략적 궤적과 목표 물체 포즈(접근·정렬 단계)" + "로봇 측 국소 보정(F/T 또는 촉각 기반 compliance, spiral search, residual RL)"의 2단 구조가 문헌과 맞음.

### Gaps
- Phantom 최신 버전(CoRL 2025 camera-ready)에 insertion 과제가 추가됐는지 미확인. 검색 요약에는 "insertion" 언급이 있으나 v1에는 없음.
- 사람 영상 기반 연구에서 **나사 체결(threaded fastening) 실세계 성공률**을 보고한 top-tier 논문은 찾지 못함.

---

## Q3. Embodiment gap 처리 방식과 제어이론적 보정(safety filter, compliance, residual policy)

### Takeaway
Embodiment gap 처리는 (1) **시각 gap**: inpaint, overlay, mask(Phantom, Shadow, Mirage, EgoMimic), (2) **행동 공간 gap**: 손 → EE 단순화(엄지·검지 중점), keypoint/flow/물체 궤적 같은 embodiment-agnostic 인터페이스, screw axis, (3) **물리 gap**: 잔차 RL, 시뮬 RL, diffusion prior 투영(HuDOR, DemoBot, ManipTrans, Track2Act, Human2Sim2Robot, X-Sim, DemoDiffusion)으로 나뉨. **CBF/QP 기반 safety filter나 명시적 임피던스·어드미턴스 제어를 사람 영상 레퍼런스 위에 얹은 top-tier 사례는 이번 조사에서 확인되지 않음.** 이는 명확한 공백임.

### Cited Findings
- 시각 gap: Phantom은 Hand Inpaint(RoviAug식)와 Hand Mask(Shadow식)를 비교했고, 이미지 편집 없는 학습과 EgoMimic식 Red Line 오버레이는 0%였음. 시각 gap 처리 없이는 전이가 전혀 안 된다는 것을 보여줌 — [Phantom](https://arxiv.org/html/2503.00779v1)
- 행동 gap(단순화): Phantom은 손을 parallel-jaw로 근사(pinch grasp만)하고, 로봇이 사람이 안 부딪히는 곳에서 충돌할 수 있으며 손끝과 그리퍼 표면 특성 차이로 물체 거동이 달라질 수 있다고 명시함 — 같은 출처
- 행동 gap(인터페이스): Point Policy(손·물체 keypoint 공통 공간) — [Point Policy](https://point-policy.github.io); Im2Flow2Act(object flow) — [Im2Flow2Act](https://im-flow-act.github.io); X-Sim은 사람 동작을 로봇 행동으로 매핑하면 embodiment가 크게 다를 때 실패한다며 물체 운동을 전이 신호로 씀 — [X-Sim](https://proceedings.mlr.press/v305/dan25a.html)
- 하드웨어 단계 gap 축소: EgoMimic은 사람 embodiment와 kinematic·camera gap을 최소화한 저가 양팔 로봇을 씀 — [EgoMimic](https://arxiv.org/html/2410.24221v1)
- 잔차/보정:
  - HuDOR: 리타게팅 replay는 형태 차이로 자주 실패하므로 residual policy online RL로 보정함 — [HuDOR](https://object-rewards.github.io)
  - DemoBot: 사람 궤적은 "flexible motion prior"로 쓰고 corrective residual RL을 얹음 — [DemoBot](https://arxiv.org/abs/2601.01651v1)
  - ManipTrans: imitator와 residual을 분리해 물리 제약을 residual이 담당함 — [ManipTrans](https://openaccess.thecvf.com/content/CVPR2025/html/Li_ManipTrans_Efficient_Dexterous_Bimanual_Manipulation_Transfer_via_Residual_Learning_CVPR_2025_paper.html)
  - MimicTouch: 촉각 사람 시연과 online residual RL — [MimicTouch](https://arxiv.org/html/2310.16917v3)
  - ScrewMimic: screw 공간 self-supervised fine-tuning — [ScrewMimic](https://roboticsproceedings.org/rss20/p078.html)
  - Track2Act의 residual correction policy [미검증]
- Prior 투영: DemoDiffusion은 kinematic retargeting 궤적을 사전학습 diffusion policy의 denoising으로 로봇 실행 가능 영역에 투영함. 52.5%에서 83.8%로 개선 — [DemoDiffusion](https://arxiv.org/abs/2506.20668)
- 시뮬 RL: Human2Sim2Robot은 물체 궤적 보상과 손 포즈 초기화 — [arXiv](https://arxiv.org/html/2504.12609v1); X-Sim — [PMLR](https://proceedings.mlr.press/v305/dan25a.html)
- Impedance control 전환 사례(one-shot 삽입, NSF PAR, venue 미확인) — [NSF PAR](https://par.nsf.gov/servlets/purl/10572363)

### Inferences
- 사용자의 "리타게팅이 나쁘다" 문제에 대해 문헌의 합의는 **관절 수준 리타게팅을 버리고 EE/물체 수준 인터페이스로 내려가는 것**임. Phantom은 엄지·검지 중점만, X-Sim과 Human2Sim2Robot은 물체 궤적만, ScrewMimic은 screw axis만 씀. MediaPipe의 손목 범위·관절 한계 문제는 이 추상화로 상당 부분 우회 가능함.
- 이 위에 "사람 레퍼런스 → (IK + 관절 한계·충돌 QP/CBF safety filter) → 임피던스 제어 + 잔차 정책" 구조를 얹는 것은 문헌상 비어 있는 조합으로, 사용자 연구의 차별점이 될 수 있음(추론).

### Gaps
- 사람 영상 레퍼런스에 CBF/MPC safety filter를 명시적으로 결합한 CoRL/RSS/ICRA 논문을 이번 조사에서 찾지 못함. 추가 검색 키워드: "human video" + "control barrier function", "admittance" + "human demonstration video".

---

## Q4. 표준 평가 프로토콜과 공통 베이스라인

### Takeaway
표준화된 실세계 벤치마크는 없음. 관행은 "**실세계 4–8개(많으면 13개) 과제 × 과제당 10–25 trial**, 이진 성공률 또는 task progress, in-distribution과 OOD(새 물체·새 장면·새 배경) 분할"임. 시뮬에서는 LIBERO(ATM), 자체 시뮬(Im2Flow2Act, ZeroMimic)을 씀. 공통 베이스라인은 (i) kinematic retargeting/open-loop replay, (ii) robot-only BC(Diffusion Policy, ACT), (iii) 이미지 편집 없는 human-data 학습, (iv) 이전 계열 방법(ORION, Track2Act, ATM), (v) 사전학습 표현(R3M/VIP/MVP)임.

### Cited Findings
- Phantom: 과제당 25 rollout, 6개 과제, 2개 로봇. OOD 장면(야외 잔디, 실내 라운지, 새 표면) 분할. 베이스라인은 Vanilla/Red Line/Mask/Inpaint와 human 대 teleop 데이터, robot-only 대 co-training — [Phantom](https://arxiv.org/html/2503.00779v1)
- DemoDiffusion: 실세계 8개 과제. 베이스라인은 pre-trained policy와 kinematic retargeting — [DemoDiffusion](https://arxiv.org/abs/2506.20668)
- VidBot: 13개 과제 zero-shot, 여러 로봇 시스템 — [VidBot](https://arxiv.org/abs/2503.07135)
- ZeroMimic: 9개 스킬, 실세계와 시뮬, 2개 embodiment — [ZeroMimic](https://arxiv.org/abs/2503.23877v1)
- Im2Flow2Act: 실세계 4개 과제(강체, 관절체, 변형체) — [Im2Flow2Act](https://arxiv.org/pdf/2407.15208)
- Motion Tracks: 실세계 4개 과제 — [MT-π](https://arxiv.org/abs/2501.06994v1)
- X-Sim: 2개 환경 5개 과제, 지표는 task progress. 베이스라인은 hand-tracking과 sim-to-real — [X-Sim](https://proceedings.mlr.press/v305/dan25a.html)
- Human2Sim2Robot: 베이스라인은 object-aware open-loop replay와 IL — [arXiv](https://arxiv.org/html/2504.12609v1)
- OKAMI: 베이스라인은 ORION. 지표는 rollout 성공률과 closed-loop policy 성공률 — [OKAMI](https://arxiv.org/abs/2410.11792)
- Point Policy: 새 물체 인스턴스와 배경 clutter를 일반화 분할로 씀 — [Point Policy](https://point-policy.github.io)
- EgoMimic: 3개 과제. 비교는 robot-only, "사람 1시간 대 로봇 1시간" 스케일링 — [EgoMimic](https://egomimic.github.io)
- HuDOR: 4개 과제. 비교는 리타게팅 replay와 일반 보상 — [HuDOR](https://arxiv.org/pdf/2410.23289)
- 이후 연구의 비교 예: "Flow as Flow"는 13개 실세계 모바일 조작 과제에서 자신 58%, Track2Act 48%로 보고함(Track2Act가 표준 베이스라인으로 쓰인다는 증거) — [Im2Flow2Act 검색 결과 요약](https://flow-as-flow-u0n5y.kinsta.page/)

### Inferences
- trial 수가 과제당 10–25회로 작아 성공률의 신뢰구간이 넓음(n=25에서 ±약 18%p). 사용자 실험은 과제당 20회 이상, 공차(clearance)별 분할(예: 5 mm, 3 mm, 2 mm)과 실패 유형 분류(정렬 실패, jamming, 과도한 힘)를 넣으면 기존 문헌보다 엄밀한 프로토콜이 됨.
- 정밀 조립의 표준 지표(삽입 깊이, 최대 접촉력, 완료 시간, 나사 회전 수)는 human-video 문헌에서 거의 쓰이지 않음. NIST ATB나 FurnitureBench 같은 조립 벤치마크를 차용하는 것이 타당함(추론. 해당 벤치마크는 이번 세션에서 미검증).

### Gaps
- 사람 영상 → 로봇 전용 공용 실세계 벤치마크는 확인하지 못함. 시뮬은 LIBERO 등이 일부 쓰임(ATM, 미검증).

---

## Q5. 명시적 공백(gap): 정밀/접촉 작업, 데이터 효율, 저가 로봇팔

### Takeaway
(1) 사람 영상만으로 mm급 공차의 삽입이나 나사 체결을 실세계에서 정량 보고한 top-tier 연구가 없음. (2) 접촉 동역학은 영상에 없으므로 잔차 RL, 시뮬 RL, 촉각이 사실상 필수이지만, 저가 arm(F/T 센서 없음, 낮은 반복정밀도)에서 이를 다룬 연구는 드묾. (3) 실험 하드웨어는 대부분 Franka, Kinova, UR, Kuka+Allegro이고, AgileX Piper 같은 저가 arm 사례는 EgoMimic(자체 저가 양팔) 정도임. (4) 사람 레퍼런스 + 제어이론적 안전·순응 계층의 결합이 비어 있음.

### Cited Findings
- Phantom 한계: 정밀도, 가림, quasi-static, pinch grasp — [Phantom](https://arxiv.org/html/2503.00779v1)
- DemoDiffusion 한계: one-shot, 일반화 정책 없음 — [DemoDiffusion](https://arxiv.org/abs/2506.20668)
- DemoBot 동기: 영상에는 접촉 동역학이 없음 — [DemoBot](https://arxiv.org/abs/2601.01651v1)
- MimicTouch: 접촉 삽입을 위해 영상이 아닌 촉각 사람 시연이 필요했음 — [MimicTouch](https://arxiv.org/html/2310.16917v3)
- 접촉 IL 서베이: 그전까지 접촉이 많은 작업의 IL 서베이가 없었다고 언급함 — [arXiv 2506.13498](https://arxiv.org/pdf/2506.13498v1)
- 하드웨어: Phantom(Franka/Kinova), Human2Sim2Robot(Kuka+Allegro), DemoBot(UR-3e+XHand), HuDOR(Allegro), OKAMI(휴머노이드), EgoMimic(저가 양팔 자체 제작) — 각 출처 위와 동일

### Inferences
- 사용자 연구의 포지셔닝 후보: "저가 양팔(Piper) + RealSense/MediaPipe 사람 영상 → EE/물체 수준 레퍼런스 → 안전 필터와 임피던스(또는 관절 전류 기반 compliance) → 국소 잔차 정책(또는 탐색 primitive)으로 2 mm 삽입과 나사 체결". 각 구성요소는 문헌에 있지만 이 조합과 정밀도 수준의 정량 평가는 비어 있음.
- 계열 F(물체 궤적 보상 + 시뮬 RL)를 쓰려면 가구 다리와 구멍의 정확한 CAD/메시가 필요함. IKEA 부품은 CAD 확보가 쉬워 오히려 유리함(추론).

### Gaps
- Unitree G1 휴머노이드에서 사람 영상 기반 정밀 조립 사례: OKAMI(Fourier GR1로 기억, 미검증)와 HAT(미검증) 외에는 찾지 못함.
- AgileX Piper를 쓴 사람 영상 학습 논문은 이번 조사에서 확인하지 못함.
