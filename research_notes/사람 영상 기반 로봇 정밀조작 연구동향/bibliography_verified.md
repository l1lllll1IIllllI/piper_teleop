# 참고문헌 서지 검증 (사람 영상 기반 정밀조작 / cross-embodiment / 텔레오퍼레이션 / CBF·Lyapunov / 정밀 조립)

검증 방법(2026-11-15): DBLP 검색 API는 봇 차단(Anubis challenge) 페이지를 반환해서 쓸 수 없었다. 우회는 하지 않았다. 대신 Semantic Scholar Graph API의 `/paper/batch`(arXiv ID/DOI로 조회)로 제목·저자·게재처·DOI·DBLP 키를 한 번에 가져왔다. 반환된 DBLP 키(예: `conf/rss/...24`)는 DBLP의 게재처 판정을 그대로 반영한다. S2가 arXiv로만 표기했거나 애매한 항목은 PMLR, roboticsproceedings.org, 프로젝트 페이지, arXiv에서 따로 확인했다.
- 각 행의 "출처" 링크는 arXiv abs 또는 DOI이고, 게재처 정보의 근거는 별도 표기가 없으면 S2 batch 메타데이터(IEEE/PMLR 페이지 번호, DOI, DBLP 키 포함)다.
- 표기: ✅ = 기존 목록과 일치, ✏️ = 기존 목록 정정, ⚠️ = 부분 확인 또는 주의.

## 그룹 A: 사람 영상 / 표현 학습

### Takeaway
21편 모두 실재하며 arXiv ID와 게재처를 확인했다. 정정이 필요한 것은 Motion Tracks(MT-π, ICRA 2025)와 HAT(CoRL 2025)의 게재처 확정 정도이고, 나머지는 기존 목록과 같다. R+X와 EgoMimic은 ICRA 2025로 확정됐다.

### Cited Findings
| 약칭 | 정확한 제목 | 저자 | 게재처(연도) | 링크 | 한 줄 요약 | 상태 |
|---|---|---|---|---|---|---|
| ATM | Any-point Trajectory Modeling for Policy Learning | Chuan Wen et al. | RSS 2024 (DBLP conf/rss/WenLS0D0A24) | [arXiv:2401.00025](https://arxiv.org/abs/2401.00025) | 영상에서 임의 점의 미래 궤적을 예측하고, 이를 정책의 조건으로 사용 | ✅ |
| Track2Act | Track2Act: Predicting Point Tracks from Internet Videos Enables Generalizable Robot Manipulation | Homanga Bharadhwaj et al. | ECCV 2024, pp.306–324 | [arXiv:2405.01527](https://arxiv.org/abs/2405.01527), [DOI](https://doi.org/10.1007/978-3-031-73116-7_18) | 웹 영상으로 point track을 예측하고 잔차 정책으로 보정 | ✅ |
| General Flow | General Flow as Foundation Affordance for Scalable Robot Learning | Chengbo Yuan et al. | CoRL 2024 (DBLP conf/corl/YuanWZG24) | [arXiv:2401.11439](https://arxiv.org/abs/2401.11439) | 사람 영상에서 학습한 3D flow를 언어 조건 affordance로 사용 | ✅ |
| AVDC | Learning to Act from Actionless Videos through Dense Correspondences | Po-Chen Ko et al. | ICLR 2024 | [arXiv:2310.08576](https://arxiv.org/abs/2310.08576) | 영상 생성 결과에서 dense correspondence(optical flow)로 행동을 복원 | ✅ |
| UniPi | Learning Universal Policies via Text-Guided Video Generation | Yilun Du et al. | NeurIPS 2023 | [arXiv:2302.00111](https://arxiv.org/abs/2302.00111) | 텍스트 조건 영상 생성을 계획으로 쓰고 역동역학으로 행동 추출 | ✅ |
| Dreamitate | Dreamitate: Real-World Visuomotor Policy Learning via Video Generation | Junbang Liang et al. | CoRL 2024 | [arXiv:2406.16862](https://arxiv.org/abs/2406.16862) | 파인튜닝한 영상 생성 모델로 도구 궤적을 생성하고 추적 | ✅ |
| R+X | R+X: Retrieval and Execution from Everyday Human Videos | Georgios Papagiannis et al. | ICRA 2025, pp.8284–8290 | [arXiv:2407.12957](https://arxiv.org/abs/2407.12957), [DOI](https://doi.org/10.1109/ICRA55743.2025.11128322) | 장시간 1인칭 사람 영상에서 VLM으로 검색한 뒤 in-context로 실행 | ✏️ "ICRA 2025?" → 확정 |
| DexMV | DexMV: Imitation Learning for Dexterous Manipulation from Human Videos | Yuzhe Qin et al. | ECCV 2022 (DBLP conf/eccv/QinWLJYFW22) | [arXiv:2108.05877](https://arxiv.org/abs/2108.05877) | 사람 손 영상에서 3D 손·물체 자세를 추정하고 리타게팅해 dexterous IL | ✅ |
| VideoDex | VideoDex: Learning Dexterity from Internet Videos | Kenneth Shaw et al. | CoRL 2022 | [arXiv:2212.04498](https://arxiv.org/abs/2212.04498) | 인터넷 사람 영상을 시각·행동·물리 prior로 사용하는 dexterous 학습 | ✅ |
| Robotic Telekinesis | Robotic Telekinesis: Learning a Robotic Hand Imitator by Watching Humans on Youtube | Aravind Sivakumar et al. | RSS 2022 (DBLP conf/rss/SivakumarSP22) | [arXiv:2202.10448](https://arxiv.org/abs/2202.10448) | 단일 RGB 카메라 기반 손 텔레오퍼레이션으로, YouTube 영상으로 리타게터 학습 | ✅ |
| WHIRL | Human-to-Robot Imitation in the Wild | Shikhar Bahl et al. | RSS 2022 | [arXiv:2207.09450](https://arxiv.org/abs/2207.09450), [DOI](https://doi.org/10.15607/RSS.2022.XVIII.026) | 사람 시연 영상 1개에서 one-shot 모방 후 실제 환경에서 개선 | ✅ |
| MimicPlay | MimicPlay: Long-Horizon Imitation Learning by Watching Human Play | Chen Wang et al. | CoRL 2023 (PMLR 229:201–221) | [arXiv:2302.12422](https://arxiv.org/abs/2302.12422) | 사람 play 영상으로 고수준 잠재 계획을 학습하고, 저수준은 로봇 데이터로 학습 | ✅ |
| EgoMimic | EgoMimic: Scaling Imitation Learning via Egocentric Video | Simar Kareer et al. | ICRA 2025, pp.13226–13233 | [arXiv:2410.24221](https://arxiv.org/abs/2410.24221), [DOI](https://doi.org/10.1109/ICRA55743.2025.11127989) | Aria 안경 1인칭 사람 데이터와 로봇 데이터를 통합 정책으로 공동학습 | ✏️ "ICRA 2025?" → 확정 |
| R3M | R3M: A Universal Visual Representation for Robot Manipulation | Suraj Nair et al. | CoRL 2022 (PMLR 205:892–909) | [arXiv:2203.12601](https://arxiv.org/abs/2203.12601) | Ego4D로 사전학습(시간대조와 언어정렬)한 시각 표현 | ✅ |
| VIP | VIP: Towards Universal Visual Reward and Representation via Value-Implicit Pre-Training | Yecheng Jason Ma et al. | ICLR 2023 (DBLP conf/iclr/MaSJBK023) | [arXiv:2210.00030](https://arxiv.org/abs/2210.00030) | 사람 영상에서 value 함수 형태로 표현과 보상을 사전학습 | ✅ |
| Voltron | Language-Driven Representation Learning for Robotics | Siddharth Karamcheti et al. | RSS 2023 | [arXiv:2302.12766](https://arxiv.org/abs/2302.12766) | 사람 영상과 언어로 MAE 계열 표현학습(Voltron) | ✅ (정식 제목에 "Voltron"이 없음에 주의) |
| VRB | Affordances from Human Videos as a Versatile Representation for Robotics | Shikhar Bahl et al. | CVPR 2023 | [arXiv:2304.08488](https://arxiv.org/abs/2304.08488), [DOI](https://doi.org/10.1109/CVPR52729.2023.01324) | 사람 영상에서 접촉점과 접촉 후 궤적 affordance를 학습 | ✅ |
| LAPA | Latent Action Pretraining from Videos | Seonghyeon Ye et al. | ICLR 2025 | [arXiv:2410.11758](https://arxiv.org/abs/2410.11758) | 행동 라벨 없는 영상에서 잠재 행동을 양자화해 VLA를 사전학습 | ✅ |
| GR-1 | Unleashing Large-Scale Video Generative Pre-training for Visual Robot Manipulation | Hongtao Wu et al. | ICLR 2024 | [arXiv:2312.13139](https://arxiv.org/abs/2312.13139) | Ego4D 영상 예측으로 사전학습한 GPT형 정책 | ✅ |
| MT-π | Motion Tracks: A Unified Representation for Human-Robot Transfer in Few-Shot Imitation Learning | Juntao Ren, Priya Sundaresan, Dorsa Sadigh, Sanjiban Choudhury, Jeannette Bohg | ICRA 2025, pp.8802–8810 (S2/IEEE DOI) | [arXiv:2501.06994](https://arxiv.org/abs/2501.06994), [DOI](https://doi.org/10.1109/ICRA55743.2025.11128834) | 행동을 이미지 평면 2D 궤적(motion track)으로 통일해 사람·로봇 데이터를 공동학습하고, 다시점으로 6DoF 복원 | ✏️ 저자 확정, 게재처 ICRA 2025 ⚠️ |
| HAT / PH2D | Humanoid Policy ~ Human Policy | Ri-Zhao Qiu et al. | CoRL 2025 (PMLR 305:2888–2906) | [arXiv:2503.13441](https://arxiv.org/abs/2503.13441), [mlanthology](https://mlanthology.org/corl/2025/qiu2025corl-humanoid) | 1인칭 사람 데이터셋 PH2D와 사람-휴머노이드 통합 상태·행동공간 정책 HAT | ✏️ "Qiu et al.?" → 확정, CoRL 2025 |

추가 출처: Motion Tracks 저자·내용은 [arXiv:2501.06994](https://arxiv.org/abs/2501.06994), HAT의 CoRL 2025 게재는 [mlanthology](https://mlanthology.org/corl/2025/qiu2025corl-humanoid)에서 확인.

### Inferences
- 영상 기반 정책 논문은 대부분 RSS/CoRL/ICLR에 실렸다. "ICRA 2025?"로 표기했던 R+X와 EgoMimic은 IEEE DOI로 게재가 확인됐다.

### Gaps
- MT-π의 ICRA 2025 게재는 S2가 제공한 IEEE DOI와 페이지 번호로만 확인했다. arXiv 코멘트나 프로젝트 페이지에서 ICRA 표기를 직접 보지는 못했다. 최종 인용 전에 DOI 링크를 한 번 열어볼 것을 권장한다.

## 그룹 B: Cross-embodiment / 파운데이션 모델

### Takeaway
모두 실재한다. 정정 사항은 다음과 같다. OpenVLA-OFT, π0, FAST는 RSS 2025, π0.5는 CoRL 2025다. LEGATO는 RA-L 2025이고 GMR과 TWIST2는 ICRA 2026에 게재됐다. OmniH2O의 arXiv ID는 2406.08858이 맞고, 2410.21229는 HOVER(ICRA 2025)다. GR00T N1과 Gemini Robotics는 학회 게재 없이 arXiv 기술보고서로만 확인된다.

### Cited Findings
| 약칭 | 정확한 제목 | 저자 | 게재처(연도) | 링크 | 한 줄 요약 | 상태 |
|---|---|---|---|---|---|---|
| Open X-Embodiment | Open X-Embodiment: Robotic Learning Datasets and RT-X Models | Open X-Embodiment Collaboration (A. Padalkar et al., 170명 이상) | ICRA 2024, pp.6892–6903 | [arXiv:2310.08864](https://arxiv.org/abs/2310.08864), [DOI](https://doi.org/10.1109/ICRA57147.2024.10611477) | 22종 로봇 데이터를 통합하고 RT-1-X/RT-2-X 학습 | ✅ |
| RT-2 | RT-2: Vision-Language-Action Models Transfer Web Knowledge to Robotic Control | arXiv판 Anthony Brohan et al. / PMLR판 Brianna Zitkovich et al. | CoRL 2023 (DBLP conf/corl/ZitkovichYXXXXW23) | [arXiv:2307.15818](https://arxiv.org/abs/2307.15818) | VLM을 행동 토큰으로 공동 파인튜닝한 VLA | ✅ ⚠️ 제1저자 표기가 판본마다 다름 |
| Octo | Octo: An Open-Source Generalist Robot Policy | Octo Model Team (Dibya Ghosh, Homer Walke et al.) | RSS 2024 | [arXiv:2405.12213](https://arxiv.org/abs/2405.12213) | OXE 80만 에피소드로 학습한 diffusion-head transformer 범용 정책 | ✅ |
| OpenVLA | OpenVLA: An Open-Source Vision-Language-Action Model | Moo Jin Kim et al. | CoRL 2024 (DBLP conf/corl/KimPKXB0RFSVKBT24) | [arXiv:2406.09246](https://arxiv.org/abs/2406.09246) | 7B 오픈소스 VLA(Prismatic와 Llama 2 기반) | ✅ |
| OpenVLA-OFT | Fine-Tuning Vision-Language-Action Models: Optimizing Speed and Success | Moo Jin Kim, Chelsea Finn, Percy Liang | RSS 2025 (paper p017) | [arXiv:2502.19645](https://arxiv.org/abs/2502.19645), [RSS 2025](https://www.roboticsproceedings.org/rss21/index.html) | 병렬 디코딩, action chunking, 연속행동 L1 회귀를 쓴 VLA 파인튜닝 레시피 | ✏️ "RSS 2025?" → 확정 |
| π0 | π0: A Vision-Language-Action Flow Model for General Robot Control | Kevin Black et al. | RSS 2025 (paper p010) | [arXiv:2410.24164](https://arxiv.org/abs/2410.24164), [RSS 2025](https://www.roboticsproceedings.org/rss21/index.html) | VLM과 flow-matching action expert로 구성된 범용 VLA | ✏️ "RSS 2025?" → 확정 |
| π0.5 | π0.5: a Vision-Language-Action Model with Open-World Generalization | Physical Intelligence (Kevin Black et al.) | CoRL 2025 (PMLR 305:17–40) | [arXiv:2504.16054](https://arxiv.org/abs/2504.16054), [PMLR](https://proceedings.mlr.press/v305/black25a.html) | 이질 데이터 공동학습으로 처음 보는 가정환경에 일반화 | ✏️ 게재처 추가(CoRL 2025) |
| FAST | FAST: Efficient Action Tokenization for Vision-Language-Action Models | Karl Pertsch et al. | RSS 2025 (paper p012) | [arXiv:2501.09747](https://arxiv.org/abs/2501.09747), [RSS 2025](https://www.roboticsproceedings.org/rss21/index.html) | DCT와 BPE 기반 행동 토크나이저(π0-FAST) | ✏️ 게재처 추가(RSS 2025) |
| RDT-1B | RDT-1B: a Diffusion Foundation Model for Bimanual Manipulation | Songming Liu et al. | ICLR 2025 | [arXiv:2410.07864](https://arxiv.org/abs/2410.07864) | 1.2B 양팔 diffusion transformer, 통합 행동공간 | ✅ |
| HPT | Scaling Proprioceptive-Visual Learning with Heterogeneous Pre-trained Transformers | Lirui Wang, Xinlei Chen, Jialiang Zhao, Kaiming He | NeurIPS 2024 (DBLP conf/nips/WangCZH24) | [arXiv:2409.20537](https://arxiv.org/abs/2409.20537) | embodiment별 stem/head와 공유 trunk로 이질 데이터 사전학습 | ✅ |
| CrossFormer | Scaling Cross-Embodied Learning: One Policy for Manipulation, Navigation, Locomotion and Aviation | Ria Doshi et al. | CoRL 2024 (DBLP conf/corl/DoshiWMDL24) | [arXiv:2408.11812](https://arxiv.org/abs/2408.11812) | 20종 embodiment를 하나의 transformer 정책으로 학습 | ✅ |
| GR00T N1 | GR00T N1: An Open Foundation Model for Generalist Humanoid Robots | NVIDIA (Johan Bjorck et al.) | arXiv 2025 기술보고서 (학회 게재 미확인) | [arXiv:2503.14734](https://arxiv.org/abs/2503.14734) | System 2 VLM과 System 1 diffusion으로 구성된 휴머노이드 VLA, 사람 영상과 합성 데이터 사용 | ✅ (arXiv) |
| Gemini Robotics | Gemini Robotics: Bringing AI into the Physical World | Gemini Robotics Team (Google DeepMind) | arXiv 2025 기술보고서 | [arXiv:2503.20020](https://arxiv.org/abs/2503.20020) | Gemini 2.0 기반 VLA와 Gemini Robotics-ER | ✅ (arXiv) |
| UMI | Universal Manipulation Interface: In-The-Wild Robot Teaching Without In-The-Wild Robots | Cheng Chi et al. | RSS 2024 | [arXiv:2402.10329](https://arxiv.org/abs/2402.10329) | 손에 드는 그리퍼와 GoPro로 로봇 없이 시연 수집 | ✅ |
| DexCap | DexCap: Scalable and Portable Mocap Data Collection System for Dexterous Manipulation | Chen Wang et al. | RSS 2024 (DBLP conf/rss/WangSWZFL24) | [arXiv:2403.07788](https://arxiv.org/abs/2403.07788) | 휴대형 손 mocap 장갑과 SLAM 카메라로 dexterous 데이터 수집 | ✅ |
| RoVi-Aug | RoVi-Aug: Robot and Viewpoint Augmentation for Cross-Embodiment Robot Learning | Lawrence Yunliang Chen et al. | CoRL 2024 (PMLR 270:209–233) | [arXiv:2409.03403](https://arxiv.org/abs/2409.03403) | 생성모델로 로봇 외형과 시점을 바꾸는 증강 | ✅ |
| HAMSTER | HAMSTER: Hierarchical Action Models For Open-World Robot Manipulation | Yi Li et al. | ICLR 2025 | [arXiv:2502.05485](https://arxiv.org/abs/2502.05485) | VLM이 2D 경로를 예측하고 저수준 3D 정책이 따라가는 계층형 구조, off-domain 데이터 활용 | ✅ |
| LEGATO | LEGATO: Cross-Embodiment Imitation Using a Grasping Tool | Mingyo Seo et al. | IEEE RA-L, vol.10, pp.2854–2861 (2025) | [arXiv:2411.03682](https://arxiv.org/abs/2411.03682), [DOI](https://doi.org/10.1109/LRA.2025.3535182) | 손에 드는 공용 그리핑 도구로 embodiment 간 시연 전이 | ✏️ 게재처 추가(RA-L 2025) |
| H2O | Learning Human-to-Humanoid Real-Time Whole-Body Teleoperation | Tairan He et al. | IROS 2024, pp.8944–8951 | [arXiv:2403.04436](https://arxiv.org/abs/2403.04436), [DOI](https://doi.org/10.1109/IROS58592.2024.10801984) | RGB 카메라 기반 실시간 휴머노이드 전신 텔레옵, RL로 학습 | ✅ |
| OmniH2O | OmniH2O: Universal and Dexterous Human-to-Humanoid Whole-Body Teleoperation and Learning | Tairan He et al. | CoRL 2024 (PMLR 270:1516–1540) | [arXiv:2406.08858](https://arxiv.org/abs/2406.08858) | kinematic pose 인터페이스로 VR/RGB/언어 텔레옵과 자율 학습, OmniH2O-6 데이터셋 | ✏️ arXiv는 2406.08858이 맞음 |
| (참고) HOVER | HOVER: Versatile Neural Whole-Body Controller for Humanoid Robots | Tairan He et al. | ICRA 2025 (arXiv 코멘트 "Published at ICRA 2025") | [arXiv:2410.21229](https://arxiv.org/abs/2410.21229) | 여러 제어 모드를 하나의 정책으로 증류한 휴머노이드 WBC | ✏️ 2410.21229는 OmniH2O가 아니라 HOVER임 |
| HumanPlus | HumanPlus: Humanoid Shadowing and Imitation from Humans | Zipeng Fu et al. | CoRL 2024 (PMLR 270:2828–2844) | [arXiv:2406.10454](https://arxiv.org/abs/2406.10454) | RGB 카메라 기반 shadowing 텔레옵 후 HIT 모방학습 | ✅ |
| ExBody | Expressive Whole-Body Control for Humanoid Robots | Xuxin Cheng et al. | RSS 2024 | [arXiv:2402.16796](https://arxiv.org/abs/2402.16796) | 사람 mocap을 상체 위주로 모방하는 RL 전신 제어 | ✅ |
| GMR | Retargeting Matters: General Motion Retargeting for Humanoid Motion Tracking | João Pedro Araújo, Yanjie Ze, Pei Xu, Jiajun Wu, C. Karen Liu | ICRA 2026, pp.6097–6104 (S2/IEEE DOI) | [arXiv:2510.02252](https://arxiv.org/abs/2510.02252), [DOI](https://doi.org/10.1109/ICRA57385.2026.11697263) | 비균일 국소 스케일링과 2단계 최적화로 리타게팅, 트래킹 정책 성능에 미치는 영향 분석 | ✏️ 정식 제목·게재처 확정 |
| TWIST2 | TWIST2: Scalable, Portable, and Holistic Humanoid Data Collection System | Yanjie Ze et al. | ICRA 2026, pp.15900–15907 (S2/IEEE DOI) | [arXiv:2511.02832](https://arxiv.org/abs/2511.02832), [DOI](https://doi.org/10.1109/ICRA57385.2026.11696896) | PICO4U VR과 2-DoF 목으로 mocap 없이 전신 텔레옵 데이터 수집 | ✏️ 게재처 확정 |

추가 출처: RSS 2025 게재(π0 p010, FAST p012, OFT p017)는 [RSS 2025 proceedings](https://www.roboticsproceedings.org/rss21/index.html), π0.5는 [PMLR v305](https://proceedings.mlr.press/v305/black25a.html), HOVER는 [arXiv:2410.21229](https://arxiv.org/abs/2410.21229), GMR과 TWIST2의 저자·내용은 각 arXiv 페이지에서 확인.

### Inferences
- PMLR은 CoRL 2024(vol.270) 논문의 출판연도를 2025로 표기한다(예: Mobile ALOHA "PMLR 270, 2025"). 본문에서는 "CoRL 2024"로 통일하는 편이 혼동이 적다.

### Gaps
- GR00T N1과 Gemini Robotics는 학회·저널 게재 기록을 찾지 못했다. arXiv 기술보고서로 인용한다.
- GMR과 TWIST2의 ICRA 2026 게재는 S2의 IEEE DOI 메타데이터로만 확인했다. arXiv 코멘트에서 직접 교차확인하지는 않았다.

## 그룹 C: 텔레오퍼레이션 / 데이터 수집

### Takeaway
기존 목록에 오류가 두 건 있다. DIME은 RSS 2022가 아니라 ICRA 2023이다. HATO는 ICRA 2025 논문이고 정식 제목은 "Learning Visuotactile Skills with Two Multifingered Hands"다. VisionProTeleop은 논문이 없는 소프트웨어(GitHub)라서 @software로 인용해야 한다. 나머지는 확정됐다(OPEN TEACH CoRL 2024, GELLO IROS 2024, DexUMI CoRL 2025).

### Cited Findings
| 약칭 | 정확한 제목 | 저자 | 게재처(연도) | 링크 | 한 줄 요약 | 상태 |
|---|---|---|---|---|---|---|
| Holo-Dex | Holo-Dex: Teaching Dexterity with Immersive Mixed Reality | Sridhar Pandian Arunachalam et al. | ICRA 2023, pp.5962–5969 | [arXiv:2210.06463](https://arxiv.org/abs/2210.06463), [DOI](https://doi.org/10.1109/ICRA48891.2023.10160547) | Quest MR 헤드셋 손 추적으로 Allegro 손 텔레옵과 시연 수집 | ✅ |
| DIME | Dexterous Imitation Made Easy: A Learning-Based Framework for Efficient Dexterous Manipulation | Sridhar Pandian Arunachalam et al. | ICRA 2023, pp.5954–5961 | [arXiv:2203.13251](https://arxiv.org/abs/2203.13251), [DOI](https://doi.org/10.1109/ICRA48891.2023.10160275) | 단일 RGB 카메라 손 추적 텔레옵과 비모수 IL | ✏️ RSS 2022 → ICRA 2023 |
| HATO | Learning Visuotactile Skills with Two Multifingered Hands | Toru Lin et al. | ICRA 2025, pp.5637–5643 | [arXiv:2404.16823](https://arxiv.org/abs/2404.16823), [DOI](https://doi.org/10.1109/ICRA55743.2025.11128180) | Quest 기반 양손 다지(多指) 핸드 텔레옵(HATO)과 시촉각 정책 | ✏️ 정식 제목, ICRA 2025 (arXiv는 2024) |
| VisionProTeleop | Using Apple Vision Pro to Train and Control Robots (소프트웨어) | Younghyo Park, Pulkit Agrawal | GitHub 소프트웨어 2024 (논문·DOI 없음) | [GitHub (Improbable-AI)](https://github.com/Improbable-AI/VisionProTeleop), [ecosyste.ms](https://science.ecosyste.ms/projects/25361) | Vision Pro의 머리·손목·손가락 추적을 로봇으로 스트리밍하는 visionOS 앱과 Python 라이브러리 | ⚠️ 논문 아님, README의 @software 엔트리로 인용 |
| Open-TeleVision | Open-TeleVision: Teleoperation with Immersive Active Visual Feedback | Xuxin Cheng et al. | CoRL 2024 (PMLR 270:2729–2749) | [arXiv:2407.01512](https://arxiv.org/abs/2407.01512) | VR 스테레오 능동 시각 피드백을 갖춘 휴머노이드 텔레옵 | ✅ |
| OPEN TEACH | OPEN TEACH: A Versatile Teleoperation System for Robotic Manipulation | Aadhithya Iyer et al. | CoRL 2024 (PMLR 270:2372–2395) | [arXiv:2403.07870](https://arxiv.org/abs/2403.07870) | Quest 3 기반 범용 VR 텔레옵(팔, 손, 모바일 매니퓰레이터) | ✏️ "CoRL 2024?" → 확정 |
| GELLO | GELLO: A General, Low-Cost, and Intuitive Teleoperation Framework for Robot Manipulators | Philipp Wu et al. | IROS 2024, pp.12156–12163 | [arXiv:2309.13037](https://arxiv.org/abs/2309.13037), [DOI](https://doi.org/10.1109/IROS58592.2024.10801581) | 3D 프린팅 축소형 kinematic 복제 리더 암 | ✏️ "IROS 2024?" → 확정 |
| DexUMI | DexUMI: Using Human Hand as the Universal Manipulation Interface for Dexterous Manipulation | Mengda Xu et al. | CoRL 2025 (PMLR 305:437–459), Best Paper 최종후보 | [arXiv:2505.21864](https://arxiv.org/abs/2505.21864), [PMLR](https://proceedings.mlr.press/v305/xu25b.html) | 착용형 외골격과 로봇 손 영상 인페인팅으로 사람 손 시연을 로봇 손으로 전이 | ✏️ "CoRL 2025?" → 확정 |
| ALOHA / ACT | Learning Fine-Grained Bimanual Manipulation with Low-Cost Hardware | Tony Z. Zhao et al. | RSS 2023 | [arXiv:2304.13705](https://arxiv.org/abs/2304.13705) | 저가 양팔 텔레옵 ALOHA와 Action Chunking Transformer | ✅ |
| Mobile ALOHA | Mobile ALOHA: Learning Bimanual Mobile Manipulation using Low-Cost Whole-Body Teleoperation (arXiv판은 "with Low-Cost...") | Zipeng Fu, Tony Z. Zhao, Chelsea Finn | CoRL 2024 (PMLR 270:4066–4083) | [arXiv:2401.02117](https://arxiv.org/abs/2401.02117), [PMLR](https://proceedings.mlr.press/v270/fu25b.html) | 이동형 전신 텔레옵과 정적 ALOHA 데이터 공동학습 | ✅ |
| AirExo | AirExo: Low-Cost Exoskeletons for Learning Whole-Arm Manipulation in the Wild | Hongjie Fang et al. | ICRA 2024, pp.15031–15038 | [arXiv:2309.14975](https://arxiv.org/abs/2309.14975), [DOI](https://doi.org/10.1109/ICRA57147.2024.10610799) | 저가 팔 외골격으로 로봇 없이 in-the-wild 시연 수집 | ✅ |

추가 출처: DexUMI는 [PMLR v305](https://proceedings.mlr.press/v305/xu25b.html)와 [프로젝트 페이지](https://dex-umi.github.io), Mobile ALOHA는 [PMLR v270](https://proceedings.mlr.press/v270/fu25b.html), VisionProTeleop 인용 엔트리는 [ecosyste.ms](https://science.ecosyste.ms/projects/25361)와 검색 결과의 README 내용으로 확인.

### Inferences
- 카메라 기반 손 텔레옵의 계보는 Telekinesis(RSS 2022), DIME(ICRA 2023), Holo-Dex(ICRA 2023), OPEN TEACH(CoRL 2024) 순으로 정리할 수 있다.

### Gaps
- VisionProTeleop의 인용 제목은 파생 저장소의 CITATION.cff에 다른 제목("Teleopeation System using Apple Vision Pro")으로 적혀 있다. 원 저장소 README의 @software 엔트리를 쓰는 것을 권장한다. GitHub 페이지를 직접 열어 확인하지는 않았다.

## 그룹 D: 제어 이론 고전 / 접촉·조립

### Takeaway
대부분 기존 목록과 같다. 정정 사항은 다음과 같다. Neural Lyapunov Control은 NeurIPS 2019이고 arXiv ID는 2005.00611이다. NCM은 IEEE L-CSS 2021(vol.5)에 실렸다. BarrierNet의 arXiv판 제목은 "A Safety-Guaranteed Layer for Neural Networks"(2111.11277)다. FORGE는 RA-L 2025, ACP와 ForceMimic은 ICRA 2025다. Residual Policy Learning(Silver et al.)은 arXiv 2018 프리프린트로만 확인됐다. "Gurriet backup CBF"는 단일 논문으로 특정되지 않아서 후보 두 편을 제시한다.

### Cited Findings
| 약칭 | 정확한 제목 | 저자 | 게재처(연도) | 링크 | 한 줄 요약 | 상태 |
|---|---|---|---|---|---|---|
| Virtual fixtures survey | Active Constraints/Virtual Fixtures: A Survey | Stuart A. Bowyer, Brian L. Davies, Ferdinando Rodriguez y Baena | IEEE T-RO 30(1):138–157, 2014 | [DOI](https://doi.org/10.1109/TRO.2013.2283410) | 능동 제약/가상 고정구 서베이 | ✅ |
| Haptic VF | Haptic Virtual Fixtures for Robot-Assisted Manipulation | Jake J. Abbott, Panadda Marayong, Allison M. Okamura | ISRR 2005 발표, Springer STAR vol.28 "Robotics Research"(2007), pp.49–64 | [DOI](https://doi.org/10.1007/978-3-540-48113-3_5), [PDF](https://my.eng.utah.edu/~jabbott/pmwiki/uploads/Main/Abbott_RoboticsResearch07.pdf) | 유도형·금지영역형 haptic virtual fixture 개관 | ✅ (연도는 2007 Springer로 인용 권장) |
| Policy blending | A policy-blending formalism for shared control | Anca D. Dragan, Siddhartha S. Srinivasa | IJRR 32(7):790–805, 2013 | [DOI](https://doi.org/10.1177/0278364913490324) | 의도 예측과 사용자·로봇 정책 블렌딩으로 공유제어 정식화 | ✅ |
| Shared autonomy DRL | Shared Autonomy via Deep Reinforcement Learning | Siddharth Reddy, Anca D. Dragan, Sergey Levine | RSS 2018 (DBLP conf/rss/ReddyDL18) | [arXiv:1802.01744](https://arxiv.org/abs/1802.01744) | 모델 없이 deep Q-learning으로 사용자 입력을 보조 | ✅ |
| CBF-QP | Control Barrier Function Based Quadratic Programs for Safety Critical Systems | Aaron D. Ames, Xiangru Xu, Jessy W. Grizzle, Paulo Tabuada | IEEE TAC 62(8):3861–3876, 2017 | [arXiv:1609.06408](https://arxiv.org/abs/1609.06408), [DOI](https://doi.org/10.1109/TAC.2016.2638961) | CLF-CBF QP로 안전과 성능 통합 | ✅ |
| CBF tutorial | Control Barrier Functions: Theory and Applications | Aaron D. Ames et al. | ECC 2019, pp.3420–3431 | [arXiv:1903.11199](https://arxiv.org/abs/1903.11199), [DOI](https://doi.org/10.23919/ECC.2019.8796030) | CBF 이론과 응용 튜토리얼 | ✅ |
| MR-CBF | Measurement-Robust Control Barrier Functions: Certainty in Safety with Uncertainty in State | Ryan K. Cosner et al. | IROS 2021, pp.6286–6291 | [arXiv:2104.14030](https://arxiv.org/abs/2104.14030), [DOI](https://doi.org/10.1109/IROS51168.2021.9636584) | 측정(비전) 오차에 강건한 CBF, 스테레오 카메라 Segway로 실험 | ✅ |
| ROM-CBF review | Safety-critical control for autonomous systems: Control barrier functions via reduced-order models | Max H. Cohen, Tamas G. Molnar, Aaron D. Ames | Annual Reviews in Control, vol.57, 100947 (2024) | [arXiv:2403.09865](https://arxiv.org/abs/2403.09865), [DOI](https://doi.org/10.1016/j.arcontrol.2024.100947) | 축소모델 CBF로 전체 시스템 안전제어를 구성하는 튜토리얼 | ✅ |
| Safe backstepping | Safe Backstepping with Control Barrier Functions | Andrew J. Taylor et al. | CDC 2022, pp.5775–5782 | [arXiv:2204.00653](https://arxiv.org/abs/2204.00653), [DOI](https://doi.org/10.1109/CDC51059.2022.9992763) | backstepping으로 고차 시스템의 CBF 구성 | ✅ |
| Backup CBF (Gurriet) | (후보 1) Towards a Framework for Realizable Safety Critical Control through Active Set Invariance / (후보 2) A Scalable Safety Critical Control Framework for Nonlinear Systems | Thomas Gurriet et al. (Ames 그룹) | (1) ICCPS 2018, pp.98–106 / (2) IEEE Access vol.8, pp.187249–187275 (2020) | (1) [DOI](https://doi.org/10.1109/ICCPS.2018.00018) / (2) [DOAJ](https://doaj.org/article/5cd11f0ddc8b4f6a9ebf14c88d4d727e) | backup 제어기의 순방향 적분으로 implicit safe set을 구성(backup set 방법) | ⚠️ 어느 논문을 인용할지 결정 필요 |
| Discrete-time CBF | Discrete Control Barrier Functions for Safety-Critical Control of Discrete Systems with Application to Bipedal Robot Navigation | Ayush Agrawal, Koushil Sreenath | RSS 2017 | [DOI](https://doi.org/10.15607/RSS.2017.XIII.073) | 이산시간 CBF 정식화, 이족보행 내비게이션 적용 | ✅ |
| SEDS | Learning Stable Nonlinear Dynamical Systems With Gaussian Mixture Models | S. Mohammad Khansari-Zadeh, Aude Billard | IEEE T-RO 27(5):943–957, 2011 | [DOI](https://doi.org/10.1109/TRO.2011.2159412) | Lyapunov 안정성 제약을 둔 GMM 동역학계 시연학습(SEDS) | ✅ |
| Neural Lyapunov Control | Neural Lyapunov Control | Ya-Chien Chang, Nima Roohi, Sicun Gao | NeurIPS 2019 (DBLP conf/nips/ChangRG19) | [arXiv:2005.00611](https://arxiv.org/abs/2005.00611) | 신경망 Lyapunov 함수와 제어기를 함께 학습하고 SMT로 검증 | ✅ (arXiv 게시는 2020) |
| NCM | Neural Contraction Metrics for Robust Estimation and Control: A Convex Optimization Approach | Hiroyasu Tsukamoto, Soon-Jo Chung | IEEE L-CSS vol.5, pp.211–216 (2021) | [arXiv:2006.04361](https://arxiv.org/abs/2006.04361), [DOI](https://doi.org/10.1109/LCSYS.2020.3001646) | 신경망으로 contraction metric을 근사한 강건 제어·추정 | ✏️ 게재처 추가 |
| BarrierNet | BarrierNet: Differentiable Control Barrier Functions for Learning of Safe Robot Control | Wei Xiao et al. (Rus 그룹) | IEEE T-RO 39(3):2289–2307, 2023 | [arXiv:2111.11277](https://arxiv.org/abs/2111.11277) (arXiv판 제목 "BarrierNet: A Safety-Guaranteed Layer for Neural Networks"), DOI 10.1109/TRO.2023.3249564 (2차 출처) | 미분 가능 CBF-QP 층을 신경망 정책에 넣어 end-to-end 학습 | ✅ ⚠️ DOI는 2차 출처 |
| Learning CBFs from demos | Learning Control Barrier Functions from Expert Demonstrations | Alexander Robey et al. | CDC 2020, pp.3717–3724 | [arXiv:2004.03315](https://arxiv.org/abs/2004.03315), [DOI](https://doi.org/10.1109/CDC42340.2020.9303785) | 전문가 시연에서 CBF를 학습하고 보장 조건을 제시 | ✅ |
| JUICER | JUICER: Data-Efficient Imitation Learning for Robotic Assembly | Lars Ankile et al. | IROS 2024, pp.5096–5103 | [arXiv:2404.03729](https://arxiv.org/abs/2404.03729), [DOI](https://doi.org/10.1109/IROS58592.2024.10802498) | 소량 시연과 bottleneck 증강 데이터로 FurnitureBench 장기 조립 | ✅ |
| ACP | Adaptive Compliance Policy: Learning Approximate Compliance for Diffusion Guided Control | Yifan Hou et al. | ICRA 2025, pp.4829–4836 | [arXiv:2410.09309](https://arxiv.org/abs/2410.09309), [DOI](https://doi.org/10.1109/ICRA55743.2025.11128452) | diffusion 정책이 목표 자세와 강성(compliance)을 함께 출력 | ✏️ 게재처 확정 |
| ForceMimic | ForceMimic: Force-Centric Imitation Learning with Force-Motion Capture System for Contact-Rich Manipulation | Wenhai Liu et al. | ICRA 2025, pp.1105–1112 | [arXiv:2410.07554](https://arxiv.org/abs/2410.07554), [DOI](https://doi.org/10.1109/ICRA55743.2025.11128061) | 손에 드는 힘·모션 캡처 장치와 힘 중심 하이브리드 정책 | ✏️ 게재처 확정 |
| FORGE | FORGE: Force-Guided Exploration for Robust Contact-Rich Manipulation Under Uncertainty | Michael Noseworthy et al. | IEEE RA-L vol.10, pp.4436–4443 (2025) | [arXiv:2408.04587](https://arxiv.org/abs/2408.04587), [DOI](https://doi.org/10.1109/LRA.2025.3551637) | 힘 임계값과 동역학 무작위화로 sim-to-real 조립(스냅핏, 기어 조립) | ✏️ 게재처 추가 |
| SERL | SERL: A Software Suite for Sample-Efficient Robotic Reinforcement Learning | Jianlan Luo et al. | ICRA 2024, pp.16961–16969 | [arXiv:2401.16013](https://arxiv.org/abs/2401.16013), [DOI](https://doi.org/10.1109/ICRA57147.2024.10610040) | 실세계 RL 소프트웨어 스위트(PCB 삽입, 케이블 라우팅) | ✅ |
| Residual RL | Residual Reinforcement Learning for Robot Control | Tobias Johannink et al. | ICRA 2019, pp.6023–6029 | [arXiv:1812.03201](https://arxiv.org/abs/1812.03201), [DOI](https://doi.org/10.1109/ICRA.2019.8794127) | 기존 제어기 위에 RL 잔차를 더해 접촉 작업을 학습 | ✅ |
| Residual Policy Learning | Residual Policy Learning | Tom Silver, Kelsey Allen, Josh Tenenbaum, Leslie Kaelbling | arXiv 2018 (학회 게재 미확인) | [arXiv:1812.06298](https://arxiv.org/abs/1812.06298) | 비미분 초기 정책을 잔차 RL로 개선 | ⚠️ arXiv만 확인 |

추가 출처: Abbott 논문의 연도 정보는 [DOI 페이지](https://www.doi.org/10.1007/978-3-540-48113-3_5)와 [researchr](https://researchr.org/publication/AbbottMO05), Cohen et al.은 [NSF PAR](https://par.nsf.gov/biblio/10621840)와 [arXiv:2403.09865](https://arxiv.org/abs/2403.09865), BarrierNet은 [arXiv:2111.11277](https://arxiv.org/abs/2111.11277)과 [AMiner](https://aminer.org/pub/645d03d8d68f896efa93d02a/barriernet-differentiable-control-barrier-functions-for-learning-of-safe-robot-control), Gurriet 후보 논문은 [Gurriet 박사논문(Caltech 2020) 서지](https://thesis.library.caltech.edu/13771)와 [IEEE Access 2020](https://doaj.org/article/5cd11f0ddc8b4f6a9ebf14c88d4d727e), Cosner et al.은 [Caltech 저장소](https://authors.library.caltech.edu/records/k65xp-y9147), ACP의 ICRA 2025 BibTeX은 [프로젝트 페이지](https://adaptive-compliance.github.io), FORGE의 내용은 [arXiv:2408.04587](https://arxiv.org/abs/2408.04587)에서 확인.

### Inferences
- backup-set CBF를 대표하는 인용으로는 ICCPS 2018(개념 제시)과 IEEE Access 2020(확장형 프레임워크)을 함께 쓰는 것이 무난해 보인다. 이는 판단이며 검증된 사실은 아니다.

### Gaps
- "Gurriet backup CBF"라는 이름의 단일 논문은 특정하지 못했다. CDC 2018 "An Online Approach to Active Set Invariance"(DOI 10.1109/CDC.2018.8619139)도 관련 후보다(Gurriet 박사논문 서지 기준).
- BarrierNet의 T-RO DOI(10.1109/TRO.2023.3249564)는 2차 출처(Bohrium)에서만 확인했다.
- IEEE Access 2020 Gurriet 논문의 DOI는 확인하지 못했다.
- Silver et al. "Residual Policy Learning"의 학회 게재 기록은 찾지 못했다(S2 기준 arXiv only).
