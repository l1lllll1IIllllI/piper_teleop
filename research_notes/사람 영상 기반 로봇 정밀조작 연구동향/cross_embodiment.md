# Cross-Embodiment / Embodiment-Agnostic 로봇 정책과 신규 로봇으로의 데이터 효율적 전이 (2022–2026)

> 검증 표기 규칙
> - **[V]** = 이번 세션에서 arXiv/학회/프로젝트 페이지 검색·조회로 제목·저자·연도·수치를 직접 확인함.
> - **[K]** = 학습지식 기반. 링크(arXiv ID)는 기억하는 값으로 적었고 이번 세션에서 다시 조회하지 않음. 보고서에 쓰기 전에 수치를 한 번 확인해야 함.
> - 기준일: 2026-11-15. 2026년 논문은 arXiv ID가 26xx로 시작함.

---

## Q1. 범용/파운데이션 정책(RT-X, RT-2, Octo, OpenVLA, π0 계열, RDT-1B, HPT, CrossFormer, GR00T N1, Gemini Robotics 등)은 새 embodiment에 어떻게 적응하며, 데모는 얼마나 필요하고, 정밀·접촉 작업 성능은 어떤가?

### Takeaway
대부분의 범용 정책은 embodiment에 무관하지 않습니다. 실제로는 세 가지 방식으로 이질성을 흡수합니다: (1) 공통 EE(end-effector) 델타 액션과 zero-padding으로 만든 고정 차원 액션 공간(RT-X, OpenVLA, RDT의 128차원 unified space, π0), (2) embodiment별 입출력 모듈(stem/head, 액션 encoder/decoder)과 공유 trunk(HPT, Octo, CrossFormer, GR00T N1), (3) 공유 latent 또는 "motion transfer"(Gemini Robotics 1.5). 새 로봇에는 여전히 수십~수백 개 데모나 1~100시간 이상의 fine-tuning 데이터가 필요합니다. 예외는 Gemini Robotics 1.5가 학습에 포함된 로봇들 사이에서 보여준 전이입니다. mm 단위 정밀도를 정량적으로 보고한 경우는 거의 없습니다.

### Cited Findings

**Open X-Embodiment / RT-X** [K]
- Open X-Embodiment Collaboration (Padalkar/O'Neill et al.), "Open X-Embodiment: Robotic Learning Datasets and RT-X Models", ICRA 2024. 21개 기관, 22개 embodiment, 100만 개 이상 trajectory, 527개 skill. RT-1-X는 데이터가 적은 도메인에서 각 기관의 원래 방법보다 평균 약 50% 높은 성공률을 보였고, RT-2-X는 cross-embodiment 데이터로 emergent skill이 약 3배 늘었다고 보고. 액션은 7-DoF EE delta와 gripper로 정규화. — [arXiv 2310.08864](https://arxiv.org/abs/2310.08864)
- **RT-2**: Brohan et al., "RT-2: Vision-Language-Action Models Transfer Web Knowledge to Robotic Control", CoRL 2023. 액션을 텍스트 토큰(256 bin)으로 표현한 최초의 대형 VLA. 단일 embodiment(Everyday Robots) 기반. — [arXiv 2307.15818](https://arxiv.org/abs/2307.15818) [K]

**Octo** [K]
- Octo Model Team (Ghosh, Walke, Pertsch, Black, Mees et al.), "Octo: An Open-Source Generalist Robot Policy", RSS 2024. OXE의 80만 개 trajectory, 27M/93M 파라미터 transformer와 diffusion head. 새 관측(예: force-torque)과 새 액션 공간(예: joint position)으로 fine-tuning할 수 있게 입력 토크나이저와 출력 head를 교체 가능하게 설계. 4개 기관 9개 로봇 셋업에서 약 100개 데모로 fine-tuning. — [arXiv 2405.12213](https://arxiv.org/abs/2405.12213)

**OpenVLA / OpenVLA-OFT** [K]
- Kim, Pertsch, Karamcheti et al., "OpenVLA: An Open-Source Vision-Language-Action Model", CoRL 2024. 7B(Prismatic-7B, Llama 2 기반), OXE 97만 개 trajectory. 29개 task에서 RT-2-X(55B)보다 절대 16.5%p 높음. 새 로봇(Franka)에 10~150개 데모로 LoRA fine-tuning하며 Diffusion Policy, Octo와 비교. — [arXiv 2406.09246](https://arxiv.org/abs/2406.09246)
- Kim, Finn, Liang, "Fine-Tuning Vision-Language-Action Models: Optimizing Speed and Success" (OpenVLA-OFT), RSS 2025. 병렬 디코딩, action chunking, 연속 액션, L1 회귀를 적용해 LIBERO 평균 97.1%, 추론 25~50배 가속. 실제 양팔 ALOHA에서 π0, RDT-1B보다 높다고 보고. — [arXiv 2502.19645](https://arxiv.org/abs/2502.19645)

**π0 / π0-FAST / π0.5 (Physical Intelligence)**
- π0 [V]: Black et al., "π0: A Vision-Language-Action Flow Model for General Robot Control" (2024). PaliGemma 3B와 약 300M action expert로 총 약 3.3B 파라미터. conditional flow matching(10 step), 최대 50Hz, action chunk H=50. 사전학습은 1만 시간 이상의 로봇 데이터로, 자체 7개 로봇 구성·68개 task와 OXE(22개 로봇)를 포함하며 OXE·Bridge·DROID 비중은 9.1%. fine-tuning 데이터는 단순한 task가 약 5시간, 복잡한 task가 100시간 이상. 1시간짜리 Tupperware task에서는 baseline(OpenVLA, Octo, ACT, Diffusion Policy)보다 "significantly better"였고, 사전학습 모델이 비사전학습 모델보다 최대 2배 좋았다고 보고. — [arXiv 2410.24164](https://arxiv.org/html/2410.24164)
  - embodiment 처리: 여러 로봇의 액션·상태를 가장 큰 로봇의 차원(18)에 맞춰 zero-pad하는 고정 차원 방식. 이 세부는 [K]로, 위 페이지 요약에서는 확인하지 못함.
- π0-FAST [K]: Pertsch et al., "FAST: Efficient Action Tokenization for Vision-Language-Action Models" (2025). DCT와 BPE로 액션을 토큰화. 100만 개 trajectory로 학습한 범용 토크나이저 FAST+를 공개했고, diffusion π0와 비슷한 성능을 학습 시간 약 5배 단축으로 달성. — [arXiv 2501.09747](https://arxiv.org/abs/2501.09747)
- π0.5 [K]: Physical Intelligence, "π0.5: a Vision-Language-Action Model with Open-World Generalization" (2025). 모바일 매니퓰레이터 데이터, 다른 로봇 데이터, 웹 데이터, 고수준 subtask 예측을 co-training해 처음 보는 가정집에서 주방·침실 정리 수행. — [arXiv 2504.16054](https://arxiv.org/abs/2504.16054)

**RDT-1B** [K]
- Liu Songming et al., "RDT-1B: a Diffusion Foundation Model for Bimanual Manipulation", ICLR 2025. 1.2B diffusion transformer. 물리적 의미를 갖는 128차원 "Physically Interpretable Unified Action Space"에 46개 데이터셋, 100만 개 이상 episode를 매핑. 자체 수집한 6K+ episode의 양팔 데이터(AgileX 기반 ALOHA형 플랫폼)로 fine-tuning. 1~5개 데모로 새 skill을 학습하는 few-shot을 보고. **AgileX 하드웨어를 쓴 대형 모델이라 Piper 양팔 사용자에게 직접 참고가 됨.** — [arXiv 2410.07864](https://arxiv.org/abs/2410.07864)

**HPT (Heterogeneous Pre-trained Transformers)** [K]
- Wang Lirui, Chen Xinlei, Zhao Jialiang, He Kaiming, "Scaling Proprioceptive-Visual Learning with Heterogeneous Pre-trained Transformers", NeurIPS 2024 (spotlight). embodiment별 "stem"(proprio·vision 토크나이저)이 입력을 고정 개수 토큰으로 만들고, 공유 "trunk" transformer를 거쳐 task·embodiment별 "head"로 출력. 52개 데이터셋, 20만 개 이상 trajectory, 1B+ 파라미터까지 scaling. 미학습 task에서 fine-tuning 정책 성능이 20% 이상 향상(시뮬레이션과 실제). — [arXiv 2409.20537](https://arxiv.org/abs/2409.20537)

**CrossFormer** [K]
- Doshi, Walke, Mees, Dasari, Levine, "Scaling Cross-Embodied Learning: One Policy for Manipulation, Navigation, Locomotion and Aviation", CoRL 2024. 20개 embodiment, 90만 개 trajectory. 관측은 토큰 시퀀스로 처리하고 액션 유형별 readout head를 둠. 액션 공간을 수동으로 정렬하지 않고도 각 embodiment의 specialist와 비슷한 성능. — [arXiv 2408.11812](https://arxiv.org/abs/2408.11812)
- 같은 그룹의 선행 연구: Yang, Glossop, Bhorkar, Shah, Vuong, Finn, Sadigh, Levine, "Pushing the Limits of Cross-Embodiment Learning for Manipulation and Navigation", RSS 2024. — [arXiv 2402.19432](https://arxiv.org/abs/2402.19432) [K]

**GR00T N1 (NVIDIA)**
- [V] GR00T N1 Team (NVIDIA), "GR00T N1: An Open Foundation Model for Generalist Humanoid Robots" (2025). VLM(System 2)과 flow-matching diffusion transformer(System 1)로 된 dual-system VLA. 데이터는 아래부터 웹·사람 영상, 합성 데이터, 실제 로봇 데이터 순의 피라미드 구조이고, 위로 갈수록 양은 줄고 embodiment 특이성은 커짐. 2.2B 모델(VLM 1.34B)을 공개. 여러 embodiment의 시뮬레이션 벤치마크에서 IL baseline을 앞서고, 실제 평가는 Fourier GR-1. — [arXiv 2503.14734](https://arxiv.org/abs/2503.14734)
- [K] embodiment별 state encoder와 action encoder/decoder(MLP)를 따로 두고 DiT는 공유. 사람 영상과 neural trajectory에는 latent action(LAPA 방식)과 IDM pseudo-action을 붙여 학습. 시뮬레이션 벤치마크(RoboCasa, DexMG, GR-1)는 task당 30/100/300 데모의 저데이터 조건에서 Diffusion Policy와 비교. 이 세부는 이번 세션에서 확인하지 못했음.

**Gemini Robotics (Google DeepMind)**
- [K] Gemini Robotics Team, "Gemini Robotics: Bringing AI into the Physical World" (2025). Gemini 2.0 기반 VLA로 주로 ALOHA 2에서 학습. 양팔 Franka와 Apptronik Apollo 휴머노이드로의 적응은 추가 fine-tuning으로 시연. — [arXiv 2503.20020](https://arxiv.org/abs/2503.20020)
- [V] Gemini Robotics Team, "Gemini Robotics 1.5: Pushing the Frontier of Generalist Robots with Advanced Embodied Reasoning, Thinking, and Motion Transfer" (2025.09). ALOHA, 양팔 Franka, Apollo 데이터를 하나의 checkpoint로 학습한 **Motion Transfer(MT)**. 로봇별 post-training 없이 ALOHA에서만 본 task가 Apollo와 Franka에서도 동작한다고 주장. — [arXiv 2510.03342](https://arxiv.org/pdf/2510.03342), [DeepMind blog](https://deepmind.google/discover/blog/gemini-robotics-15-brings-ai-agents-into-the-physical-world/)
  - 단서: 2차 요약에 따르면 데이터가 적은 Apollo에서는 MT 자체의 효과가 "less pronounced"했고, 성능 향상은 주로 외부 데이터 추가에서 왔음. — [HackerNoon 요약](https://sia.hackernoon.com/how-a-two-brain-system-and-motion-transfer-are-creating-true-physical-agents) (2차 출처라 신뢰도 낮음)

**기타 공유 액션·latent 접근**
- [K] UniAct: Zheng et al., "Universal Actions for Enhanced Embodied Foundation Models", CVPR 2025. VQ 방식의 이산 "universal action" codebook과 embodiment별 경량 decoder head. — [CVPR 2025 PDF](https://openaccess.thecvf.com/content/CVPR2025/papers/Zheng_Universal_Actions_for_Enhanced_Embodied_Foundation_Models_CVPR_2025_paper.pdf) (이번 검색에서 존재 확인)
- [K] LAPA: Ye et al., "Latent Action Pretraining from Videos", ICLR 2025. 액션 라벨 없는 영상(사람 영상 포함)에서 VQ latent action을 학습해 VLA를 사전학습하고, 소량의 로봇 데이터로 실제 액션에 매핑. — [arXiv 2410.11758](https://arxiv.org/abs/2410.11758)
- [V] UCAG-P: Xiaomi Embodied Intelligence Team & Univ. of Macau (Xu Shaoqing et al.), "One Policy, Many Embodiments: Unified Camera-Centric Action Geometry Pre-training for Heterogeneous Embodied Manipulation" (arXiv, 2026.08, 기술 보고서). 액션을 로봇 명령이 아니라 **이미지·카메라 좌표계에서 관측 가능한 anchor 움직임**으로 표현하고, geometry-conditioned action translator가 이를 대상 로봇의 기구학과 결합해 실행 명령으로 변환. 로봇·시뮬레이션 데이터 4.03K시간과 사람 데이터 2.34K시간으로 학습. LIBERO 98.3%, RoboTwin 88.7/89.2%, LIBERO-Plus zero-shot 82.0%, RoboCasa GR-1 62.0%. baseline 비교는 abstract 페이지에 없음. — [arXiv 2608.26058](https://arxiv.org/abs/2608.26058)
- [V] LAC-WM: "Cross-Embodiment Robot Foundation World Models with Latent Actions", PMLR v306 (2026). 통합 latent action 공간이 처음 보는 로봇으로의 적응을 돕는다고 주장. embodiment별로 분리된 액션 공간(EAC-WM)은 사전학습 embodiment 수가 늘수록 성능이 떨어진다고 보고. — [PMLR](https://proceedings.mlr.press/v306/huang26bv.html), [arXiv 2610.10846](https://arxiv.org/abs/2610.10846) (검색 snippet 수준 확인)

### Inferences
- "embodiment-agnostic"이라는 마케팅과 달리, 실무에서는 **새 로봇마다 액션 정규화, embodiment head, 수십~수백 데모 fine-tuning이 필요**합니다. 진정한 zero-shot 전이는 학습 분포 안의 로봇 사이에서만 보고됐습니다(Gemini Robotics 1.5).
- Piper 양팔은 ALOHA/AgileX 계열이라 RDT-1B, π0, OpenVLA-OFT(ALOHA 실험)의 fine-tuning 레시피를 그대로 쓸 수 있습니다. G1은 GR00T N1 계열의 embodiment head 방식이 가장 직접적입니다.
- 범용 정책이 제공하는 것은 "대략적인 경로와 의미 수준 일반화"이고, 마지막 mm 수준의 정밀도는 보통 보장하지 않습니다. 사용자가 구상하는 제어 이론 계층(CBF-QP, Lyapunov 기반 보정)은 바로 이 빈틈에 들어갈 수 있습니다. 이 점은 문헌에서 직접 실험된 사례를 찾지 못해 추론으로 남깁니다.

### Gaps
- π0, π0.5, GR00T N1의 새 embodiment fine-tuning에서 데모 수와 성공률의 정확한 대응표(그림 11 등)는 본문 그림에만 있어 확인하지 못했습니다.
- Gemini Robotics(1.0)가 "100 데모로 새 task 적응"을 보고했다는 수치는 기억에 의존한 것이라 미검증입니다.
- GR00T N1.5/N1.6, π0.6 등 2025년 말~2026년 후속판의 세부 사항은 이번 세션에서 확인하지 못했습니다.
- 범용 VLA의 정밀 삽입 허용오차(mm)를 정량적으로 보고한 논문을 찾지 못했습니다.

---

## Q2. 사람 데이터 기반 cross-embodiment(EgoMimic, MimicPlay, Phantom, EgoZero, HAT, DexWild, HumanoidGen, AnyBimanual, X-Sim, MT-π, Mirage, Shadow 등) 검증

### Takeaway
사람 데이터를 쓰는 방법은 네 갈래로 나뉩니다: (a) 사람 손을 "또 하나의 embodiment"로 보고 공통 상태·액션 공간(손목·손가락 3D 포즈)에서 소량의 로봇 데이터와 co-training(EgoMimic, HAT, DexWild), (b) 사람 영상을 로봇처럼 보이게 편집해 로봇 데이터 없이 학습(Phantom, Mirage, Shadow는 로봇 간 전이), (c) 이미지 평면의 2D track이나 keypoint 같은 중간 표현(MT-π, EgoZero), (d) 사람 영상에서 real-to-sim-to-real로 RL을 수행(X-Sim). 로봇 데이터를 0으로 줄인 방법(Phantom, EgoZero, X-Sim)도 있지만 대부분 평행 그리퍼와 Franka급 정밀 팔에서 실험했습니다.

### Cited Findings
| 논문 | 저자·학회 | 핵심 인터페이스 | 대상 로봇 데이터 | 결과 | 검증 |
|---|---|---|---|---|---|
| **EgoMimic: Scaling Imitation Learning via Egocentric Video** | Kareer et al., arXiv 2024.10 (학회는 미확인, ICRA 2025로 알려져 있으나 이번 검색에서는 확인 못 함) | Project Aria 안경으로 egocentric 영상, 3D 손 추적, SLAM 수집. 사람과 로봇을 통합 정책으로 co-training. 저가 양팔 로봇 사용 | 로봇 데이터 + 사람 데이터. 로봇 2h + 손 1h 조합이 로봇 3h로 학습한 ACT보다 좋음 | 사람 데이터 추가로 34~228% 향상. 연속 object-in-bowl, 옷 개기, 장보기 포장 | [V] [arXiv 2410.24221](https://arxiv.org/abs/2410.24221), [site](https://egomimic.github.io) |
| **MimicPlay: Long-Horizon Imitation Learning by Watching Human Play** | Wang Chen et al., CoRL 2023 | 사람 play 데이터로 고수준 latent plan(3D 손 궤적)을 학습하고, 저수준은 로봇 데이터로 학습 | 소량의 로봇 teleop 데이터 | 장기 task 14개 | [K] [arXiv 2302.12422](https://arxiv.org/abs/2302.12422) |
| **Phantom: Training Robots Without Robots Using Only Human Videos** | Lepert, Fang, Bohg (Stanford), CoRL 2025 (PMLR v305) | 손 포즈를 로봇 액션으로 변환하고, 손을 inpainting으로 지운 뒤 가상 로봇을 overlay. RGBD 카메라만 필요 | **0** (zero-shot) | 최대 92%. 변형 물체, 다중 물체 sweeping, **삽입** 포함. Franka, Kinova Gen3 | [V] [arXiv 2503.00779](https://arxiv.org/abs/2503.00779), [PMLR](https://proceedings.mlr.press/v305/lepert25a.html) |
| **EgoZero: Robot Learning from Smart Glasses** | Liu Vincent, Adeniji, Zhan, Haldar, Bhirangi, Abbeel, Pinto (NYU/UCB), arXiv 2025.05 | Aria 안경 데이터를 형태와 무관한 3D 점(keypoint) 표현으로 바꿈. teleop·calibration·추가 wearable 불필요 | **0** | Franka에서 7개 task, zero-shot 70%. task당 데이터 수집 약 20분 | [V] [arXiv 2505.20290](https://arxiv.org/abs/2505.20290) |
| **Humanoid Policy ~ Human Policy (HAT, PH2D)** | Qiu Ri-Zhao, ... Wang Xiaolong et al. (UCSD/CMU/UW/MIT/Apple), arXiv 2025.03 (v3 2025.10) | 소비자용 VR로 손가락 3D 포즈를 포함한 egocentric 데이터 수집. 사람을 "또 하나의 휴머노이드 embodiment"로 보고, 로봇으로 retargeting 가능한 통합 상태·액션 공간 사용. Human Action Transformer | 로봇 약 668k 프레임 vs 사람 302만 프레임(26,824 데모) | 사람 데이터 co-training으로 일반화와 강건성 향상, 수집 효율도 높음 | [V] [arXiv 2503.13441](https://arxiv.org/abs/2503.13441), [site](https://human-as-robot.github.io) |
| **DexWild: Dexterous Human Interactions for In-the-Wild Robot Policies** | Tao, Srirama, Liu, Shaw, Pathak (CMU), RSS 2025 | 저가 휴대형 수집 장치(DexWild-System)로 사람 손 데이터를 모으고 로봇 데이터와 co-training. 다지 손 | 사람 데모 9,290개(93개 환경) + 소량 로봇 데모 | 처음 보는 환경에서 68.5%(로봇 데이터만 쓰면 22.0%). 수집 속도 4.6배 | [V] [arXiv 2505.07813](https://arxiv.org/abs/2505.07813), [RSS](https://www.roboticsproceedings.org/rss21/p075.html) |
| **HumanoidGen: Data Generation for Bimanual Dexterous Manipulation via LLM Reasoning** | Jing Zhi et al., NeurIPS 2025 | 사람 영상 기반이 아님. LLM과 atomic dexterous operation으로 시뮬레이션에서 공간 제약을 생성하고 MCTS로 추론 강화. 휴머노이드 양손 데이터 자동 생성 | 시뮬레이션 생성 데이터 | 데모 수가 늘수록 정책 성능이 계속 향상 | [V] [arXiv 2507.00833](https://arxiv.org/abs/2507.00833), [NeurIPS](https://neurips.cc/virtual/2025/poster/118438) |
| **AnyBimanual: Transferring Unimanual Policy for General Bimanual Manipulation** | Lu et al., ICCV 2025 | 사전학습된 한 팔 정책을 skill manager(팔별 primitive 조합)와 visual aligner(soft mask로 voxel 관측 분해)로 양팔에 이식 | 소량의 양팔 데모 | 실제 9개 task 평균 84.62% | [V] [arXiv 2412.06779](https://arxiv.org/abs/2412.06779) |
| **X-Sim: Cross-Embodiment Learning via Real-to-Sim-to-Real** | Dan et al. (Cornell), CoRL 2025 | RGBD 사람 영상을 포토리얼 시뮬레이션으로 재구성하고, **물체 움직임**을 보상으로 삼아 RL을 수행한 뒤 이미지 기반 diffusion policy로 distillation. 배포 시 온라인 domain adaptation | **teleop 0** | 5개 task에서 손 추적 및 sim-to-real baseline보다 task progress 약 30% 높음 | [V] [arXiv 2505.07096](https://arxiv.org/abs/2505.07096), [PMLR](https://proceedings.mlr.press/v305/dan25a.html) |
| **Motion Tracks: A Unified Representation for Human-Robot Transfer in Few-Shot Imitation Learning (MT-π)** | Ren et al. (Cornell/Stanford), arXiv 2025.01 (저자 순서·학회 미확인) | 사람 손과 로봇 EE의 keypoint를 **이미지 평면의 2D motion track**으로 통일(HaMeR). 두 시점에서 삼각측량해 6DoF로 복원 | 사람 영상 약 10분 + 로봇 데모 수십 개 | 실제 4개 task 평균 86.5%. 사람 데이터나 이 액션 공간을 쓰지 않는 baseline보다 40% 높음 | [V] [arXiv 2501.06994](https://arxiv.org/abs/2501.06994), [site](https://portal-cornell.github.io/motion_track_policy/) |
| **Mirage: Cross-Embodiment Zero-Shot Policy Transfer with Cross-Painting** | Chen Lawrence Yunliang et al. (UC Berkeley/Google DeepMind), RSS 2024 | 대상 로봇을 마스킹하고 같은 포즈의 원래 로봇을 렌더링해 덮음(URDF와 렌더러 사용). forward dynamics model과 high-gain/blocking 제어로 제어 차이를 흡수 | **0** (로봇 간 전이) | 6개 로봇·그리퍼 구성에서 9개 task. 범용 모델보다 zero-shot 성능이 크게 높음. Franka, UR5. 조립 task 포함 | [V] [arXiv 2402.19249](https://arxiv.org/abs/2402.19249), [RSS](https://www.roboticsproceedings.org/rss20/p069.html) |
| **Shadow: Leveraging Segmentation Masks for Cross-Embodiment Policy Transfer** | Lepert, Doshi, Bohg, CoRL 2024 (PMLR v270) | 원래 로봇과 대상 로봇의 **합성 segmentation mask**로 RGB 외형을 일부러 버림 | **0**. 단, 대상 로봇마다 정책 재학습 필요 | 가장 강한 baseline(Mirage) 대비 2배 이상. UR5e에서 +30~61%p. 새 장면으로는 일반화 못 함 | [V] [arXiv 2503.00774](https://arxiv.org/abs/2503.00774), [PMLR](https://proceedings.mlr.press/v270/lepert25a.html) |

추가 관련 연구 [K, 이번 세션 미재검증]
- RoVi-Aug: Chen et al., "RoVi-Aug: Robot and Viewpoint Augmentation for Cross-Embodiment Robot Learning", CoRL 2024. diffusion으로 로봇과 시점을 증강해 테스트 시 마스킹 없이 전이. — [arXiv 2409.03403](https://arxiv.org/abs/2409.03403)
- UMI: Chi et al., "Universal Manipulation Interface", RSS 2024. 손에 드는 그리퍼와 GoPro로 데이터를 모으고, 상대적 EE 궤적을 액션으로 사용. 하드웨어에 무관하게 다른 팔에 배포. — [arXiv 2402.10329](https://arxiv.org/abs/2402.10329)
- DexCap: Wang Chen et al., RSS 2024. 모션캡처 장갑과 사람 데이터로 다지 손 정책 학습. — [arXiv 2403.07788](https://arxiv.org/abs/2403.07788)
- EgoVLA (2025), Being-H0 (2025), ZeroMimic (2025): 사람 egocentric 영상으로 VLA 또는 정책을 사전학습. — [EgoVLA arXiv 2507.12440](https://arxiv.org/abs/2507.12440), [Being-H0 arXiv 2507.15597](https://arxiv.org/abs/2507.15597), [ZeroMimic arXiv 2503.23877](https://arxiv.org/abs/2503.23877) (ID는 기억에 의존)
- EMMA(EgoMimic 후속): 사람 전신 데이터로 모바일 매니퓰레이션. Mobile ALOHA teleop 데이터로 학습한 baseline과 같거나 높은 성능. — [EgoMimic 검색 결과](https://egomimic.github.io) (2차 확인)

### Inferences
- 사용자의 "카메라 손 추적 teleop + 사람 영상" 구성은 **EgoMimic, HAT, DexWild형 co-training**과 **Phantom, EgoZero형 zero-robot-data** 사이에 놓입니다. 손 추적 결과를 로봇 EE 액션으로 변환하는 단계가 공통 병목이고, 이 변환에 IK, QP, CBF로 기구학적 실현 가능성을 보장하는 계층을 넣는 것은 문헌에서 명시적으로 다뤄지지 않은 차별점입니다.
- MT-π와 EgoZero는 손을 점이나 track으로 축약하므로 손가락 접촉 정보가 사라집니다. 정밀 조립에는 별도의 접촉·힘 계층이 필요하다고 추정합니다.
- Mirage와 Shadow는 URDF, 카메라 calibration, 정확한 proprioception에 의존합니다. Piper처럼 저가 팔은 백래시와 반복정밀도가 낮아 이 가정이 깨질 수 있습니다(추정).

### Gaps
- EgoMimic의 학회(ICRA 2025)는 이번 검색에서 확인하지 못했습니다.
- MT-π의 정확한 저자 순서와 학회는 확인하지 못했습니다.
- 위 연구들의 삽입 허용오차(mm), 반복정밀도, 접촉력 지표는 abstract와 요약에서 찾을 수 없었습니다.
- 저가 팔(Piper급)에서 이 방법들을 실험한 사례는 찾지 못했습니다(EgoMimic의 "저가 양팔 로봇"은 ViperX 계열로 기억하지만 미확인).

---

## Q3. embodiment-agnostic 액션 표현(EE 포즈, keypoint, object flow) vs joint space. 기구학 제약 retargeting, IK/QP/전신제어 계층으로 사람 동작을 로봇에 연결하는 연구(H2O/OmniH2O, HumanPlus, TWIST, ExBody 등)

### Takeaway
매니퓰레이션에서 embodiment 간 공통 인터페이스는 대체로 **Cartesian EE 포즈(상대 delta) + gripper**이고, 사람 데이터를 쓸 때는 **손목 6D 포즈와 손가락 keypoint**, 더 형태 중립적으로는 **2D/3D point track과 object flow**로 갑니다. joint space는 embodiment별 head나 retargeting이 필요합니다. 휴머노이드에서는 "사람 모션 → IK·최적화 retargeting → RL 전신 추적 정책"의 2단 구조가 표준이고, 이 retargeting 단계가 지연, 특이점, 관절 한계 문제의 근원으로 지목됩니다.

### Cited Findings
**표현 분류**
- [V] 2026 서베이형 논문 "Data Pyramid for Embodied Manipulation"은 이질적인 액션 공간을 조정하는 방식을 (1) embodiment별 projection, (2) zero-padding한 고정 차원 인터페이스, (3) semantic action slot의 세 가지로 분류하고, 상태와 액션은 주로 형태 특화 joint space보다 Cartesian EE 포즈 공간으로 표현된다고 정리. — [arXiv 2607.24744](https://arxiv.org/html/2607.24744v1) (발췌만 확인)
- [V] UCAG-P(2026)는 카메라 좌표계의 anchor 움직임에 기구학 조건부 translator를 붙이는 방식. — [arXiv 2608.26058](https://arxiv.org/abs/2608.26058)
- [V] MT-π는 이미지 평면의 2D track과 다시점 삼각측량, EgoZero는 3D point 표현. 위 Q2 표 참조. — [arXiv 2501.06994](https://arxiv.org/abs/2501.06994), [arXiv 2505.20290](https://arxiv.org/abs/2505.20290)
- [K] flow 및 track 계열:
  - ATM: Wen et al., "Any-point Trajectory Modeling for Policy Learning", RSS 2024. — [arXiv 2401.00025](https://arxiv.org/abs/2401.00025)
  - Track2Act: Bharadhwaj et al., ECCV 2024. — [arXiv 2405.01527](https://arxiv.org/abs/2405.01527)
  - Im2Flow2Act: Xu et al., "Flow as the Cross-Domain Manipulation Interface", CoRL 2024. object flow를 embodiment 간 인터페이스로 사용. — [arXiv 2407.15208](https://arxiv.org/abs/2407.15208)
  - HAMSTER: Li et al., ICLR 2025. VLM이 2D 경로를 예측하고 저수준 정책이 따름. — [arXiv 2502.05485](https://arxiv.org/abs/2502.05485)
- [K] LEGATO: Seo et al., "LEGATO: Cross-Embodiment Imitation Using a Grasping Tool", RA-L 2025. 공통 손잡이 도구로 액션 프레임을 통일하고, 로봇마다 **motion-invariant IK 기반 retargeting**. — [arXiv 2411.03682](https://arxiv.org/abs/2411.03682)

**사람 → 휴머노이드 retargeting과 전신 제어**
- [K] H2O: He Tairan et al., "Learning Human-to-Humanoid Real-Time Whole-Body Teleoperation", IROS 2024. RGB 카메라로 추정한 사람 포즈를 "sim-to-data"로 실현 불가능한 모션을 걸러 retargeting한 뒤 RL 추적 정책으로 실행. — [arXiv 2403.04436](https://arxiv.org/abs/2403.04436)
- [K] OmniH2O: He Tairan et al., CoRL 2024. VR, RGB, 언어 등 범용 입력과 teacher-student 전신 정책. 자율 정책 학습용 데이터셋 OmniH2O-6. — [arXiv 2406.08858](https://arxiv.org/abs/2406.08858)
- [K] HumanPlus: Fu Zipeng, Zhao Qingqing, Wu Qi, Wetzstein, Finn, "HumanPlus: Humanoid Shadowing and Imitation from Humans", CoRL 2024. RGB 카메라 하나로 실시간 shadowing(Humanoid Shadowing Transformer). 수집한 데이터로 HIT 정책을 학습하며 task당 최대 약 40개 데모. — [arXiv 2406.10454](https://arxiv.org/abs/2406.10454)
- [K] ExBody: Cheng Xuxin et al., "Expressive Whole-Body Control for Humanoid Robots", RSS 2024. 상체는 사람 모션을 모방하고 하체는 속도 명령을 추적하도록 분리. 후속 ExBody2. — [arXiv 2402.16796](https://arxiv.org/abs/2402.16796)
- [V] TWIST: Ze Yanjie et al., "TWIST: Teleoperated Whole-Body Imitation System", CoRL 2025 (PMLR v305). 대규모 데이터(AMASS, OMOMO)는 PHC 방식으로 offline retargeting하고, 실시간에는 3D 관절 위치와 방향을 동시에 최적화하는 **online IK**(120Hz 입력, 50Hz 로봇 출력) 사용. **Unitree G1**과 Booster T1을 하나의 신경망 제어기로 제어. 후속 TWIST2는 VR 기반 MoCap-free 방식으로 15분에 전신 데모 100개 수집. — [PMLR](https://proceedings.mlr.press/v305/ze25a.html), [요약](https://www.themoonlight.io/review/twist-teleoperated-whole-body-imitation-system)
- [V] IK 기반 retargeting(GMR, PHC, Mink)은 "체형 스케일을 먼저 맞추고 관절 포즈를 최적화"하는 계층형 과정이라는 비교와, 학습된 implicit kinodynamic retargeting의 제안. — [arXiv 2509.15443](https://arxiv.org/html/2509.15443v1)
- [V] ExtremControl(2026): 기존 방식은 무거운 retargeting 전처리와 위치 전용 PD 제어 때문에 실시간 teleop의 종단 지연이 약 200ms에 이른다고 지적. 사지 끝 링크의 SE(3) 포즈만 직접 매핑해 정책 루프에서 전신 retargeting을 생략. — [arXiv 2602.11321](https://arxiv.org/pdf/2602.11321v3)
- [V] IK 기반 teleop에서는 운영자가 특이 자세나 휴머노이드 가동 범위를 벗어나는 동작을 피해야 하는 문제가 보고됨. — [검색 결과, arXiv 2406.00727](https://arxiv.org/pdf/2406.00727)
- [K] AnyTeleop: Qin Yuzhe et al., RSS 2023. 비전 기반 손 포즈를 최적화로 다양한 다지 손과 팔에 retargeting하는 범용 teleop. — [arXiv 2307.04577](https://arxiv.org/abs/2307.04577)

### Inferences
- **Piper 양팔(6-DoF + 평행 그리퍼)**: 사람 손목 6D를 EE 목표로 삼으면 6-DoF 팔이라 여유 자유도가 없고, 작업공간·관절 한계·특이점에 자주 걸립니다. 이때 단순 IK 대신 **QP 기반 IK에 관절 한계·속도·충돌 CBF 제약**을 넣으면 실현 불가능한 사람 레퍼런스를 "가장 가까운 실현 가능 동작"으로 투영할 수 있고, 이것이 사용자 구상의 핵심 기여가 될 수 있습니다(추론).
- **G1**: TWIST, OmniH2O 계열의 "IK retargeting + RL 추적" 구조가 사실상 표준입니다. 매니퓰레이션 정밀도는 상체 EE 수준에서 다시 보정해야 하며, 약 200ms 지연 문제(ExtremControl)를 고려해야 합니다.
- 표현 선택의 trade-off: EE 포즈는 정밀하지만 사람과 로봇의 손 모양 차이에 취약하고, track이나 flow는 형태에 중립적이지만 회전과 접촉 정보가 손실되며, joint space는 정밀하지만 전이가 안 됩니다. 실용적인 조합은 "형태 중립 표현(track/keypoint) → EE 목표 → 제약 QP/IK → joint"의 계층으로 보입니다(추론).

### Gaps
- GMR(General Motion Retargeting)의 원 논문과 제약 세부는 확인하지 못했습니다.
- CBF나 Lyapunov 기반 보장을 사람 → 로봇 매니퓰레이션 retargeting에 명시적으로 적용한 2024–2026 논문은 이번 검색에서 찾지 못했습니다. 이는 추가 탐색이 필요하며, 진짜 연구 공백일 가능성도 있습니다.

---

## Q4. cross-embodiment의 표준 평가(벤치마크, 실제 로봇 프로토콜, 로봇 수와 시행 수, baseline)

### Takeaway
시뮬레이션에서는 LIBERO(사실상 포화, 97~98%), SIMPLER(실제 Google Robot/WidowX 정책의 sim 평가), CALVIN(장기 언어 조건), RoboCasa(휴머노이드 GR-1 포함), RoboTwin(양팔)이 표준입니다. 실제 로봇 평가는 로봇 1~6대, task 4~30개, task당 10~20회 시행이 흔하고, 공통 baseline은 ACT, Diffusion Policy, Octo, OpenVLA, π0, RDT입니다. 적응 비용(데모 수, 시간, 엔지니어링)을 표준적으로 보고하는 방식은 없으며, 2026년 TMLR 서베이가 이를 지적했습니다.

### Cited Findings
- [V] Domae et al., "The Embodiment Gap in Robot Foundation Models", TMLR 2026 (arXiv 2026.08). 재사용 가능한 모델, 표현, 데이터와 실제 대상 로봇 실행 사이의 간극을 "embodiment gap"으로 정의. 방법론을 공유 구조의 종류와 적응이 필요한 단계라는 두 축으로 분류하고, 성공률만으로는 적응 노력을 보여주지 못하므로 **적응 작업을 보고하는 프레임워크**를 제안. — [arXiv 2608.18433](https://arxiv.org/abs/2608.18433)
- [V] VLA 벤치마크 수치 예: OpenVLA-OFT는 LIBERO 97.1%([K], [arXiv 2502.19645](https://arxiv.org/abs/2502.19645)), UCAG-P는 LIBERO 98.3%, RoboTwin 88.7/89.2%, RoboCasa GR-1 62.0%([arXiv 2608.26058](https://arxiv.org/abs/2608.26058)).
- [V] π0 평가 프로토콜: OpenVLA와 Octo는 OXE 사전학습 checkpoint에서 fine-tuning하고, ACT와 Diffusion Policy는 fine-tuning 데이터만으로 학습. 실제 평가 비용 때문에 OpenVLA와 Octo는 한 가지 데이터 크기에서만 평가. — [arXiv 2410.24164](https://arxiv.org/html/2410.24164)
- [V] 안전 벤치마크: LIBERO-Safety(arXiv 2606.23686)와 SafeLIBERO(움직이는 장애물 확장). — [LIBERO-Safety](https://arxiv.org/pdf/2606.23686), [arXiv 2606.09749](https://arxiv.org/abs/2606.09749)
- [K] 벤치마크 원 논문:
  - LIBERO: Liu Bo et al., NeurIPS 2023 D&B. — [arXiv 2306.03310](https://arxiv.org/abs/2306.03310)
  - SIMPLER: Li Xuanlin et al., "Evaluating Real-World Robot Manipulation Policies in Simulation", CoRL 2024. — [arXiv 2405.05941](https://arxiv.org/abs/2405.05941)
  - CALVIN: Mees et al., RA-L 2022. — [arXiv 2112.03227](https://arxiv.org/abs/2112.03227)
  - RoboCasa: Nasiriany et al., RSS 2024. — [arXiv 2406.02523](https://arxiv.org/abs/2406.02523)
  - RoboTwin: Mu et al., CVPR 2025 (2.0판은 2025). — ID 미확인
- [V] 실제 평가 규모 예: Mirage는 6개 로봇·그리퍼 구성에서 9개 task([arXiv 2402.19249](https://arxiv.org/abs/2402.19249)), MT-π는 4개 task([arXiv 2501.06994](https://arxiv.org/abs/2501.06994)), EgoZero는 Franka 1대에서 7개 task([arXiv 2505.20290](https://arxiv.org/abs/2505.20290)), AnyBimanual은 실제 9개 task([arXiv 2412.06779](https://arxiv.org/abs/2412.06779)), DexWild는 처음 보는 환경 일반화([arXiv 2505.07813](https://arxiv.org/abs/2505.07813)), Phantom은 Franka와 Kinova 2대([arXiv 2503.00779](https://arxiv.org/abs/2503.00779)).
- [V] 사람 데이터 연구의 공통 baseline은 "로봇 데이터만 쓴 정책"(ACT, Diffusion Policy)이고, 로봇 간 전이 연구는 Mirage와 범용 모델(Octo 등)을 baseline으로 씀. — [EgoMimic](https://egomimic.github.io), [Shadow](https://proceedings.mlr.press/v270/lepert25a.html)

### Inferences
- 사용자 연구에 권장할 평가 구성(추론): (1) 시뮬레이션은 RoboTwin(양팔, AgileX 계열 로봇 포함 여부는 확인 필요)과 RoboCasa GR-1(휴머노이드), (2) 실제 평가는 Piper 양팔과 G1 2개 embodiment에서 task당 20회 이상 시행, (3) baseline은 ACT, Diffusion Policy, π0 또는 OpenVLA-OFT fine-tuning, 사람 데이터 co-training(EgoMimic형), 그리고 "제어 계층 없는 retargeting", (4) 성공률 외에 **데모 수 대비 성공률 곡선, 위치 오차(mm), 접촉력 최대치, 제약 위반 횟수**를 함께 보고. 마지막 항목은 2026 TMLR 서베이의 적응 비용 보고 제안과 맞닿아 있습니다.

### Gaps
- SIMPLER, LIBERO가 정밀 조립 능력을 측정하지 못한다는 정량 비판은 찾지 못했습니다(일반적인 인식으로는 존재).
- NIST 조립 보드나 FurnitureBench처럼 정밀 조립 벤치마크를 cross-embodiment 연구가 사용한 사례는 이번 세션에서 확인하지 못했습니다. FurnitureBench(Heo et al., RSS 2023)는 IKEA형 조립 과제와 직접 관련되므로 별도 확인을 권합니다.

---

## Q5. 공백: 저가 팔의 정밀·접촉 작업, few-shot 적응 보장, 전이 시 안전·안정성 보장

### Takeaway
(1) 정밀·접촉 작업을 저가 팔에서 cross-embodiment로 다룬 연구는 드물고 mm 지표 보고도 거의 없습니다. (2) few-shot 적응은 경험적 곡선만 있고 이론적 보장은 없습니다. (3) 안전은 2025~2026년에 **VLA 출력 위에 CBF 안전 필터를 얹는** 연구가 나오기 시작했지만, 대부분 장애물·작업공간 회피이고 사람 → 로봇 retargeting의 기구학 불일치나 접촉 안정성(Lyapunov)을 다룬 연구는 찾지 못했습니다. 사용자 구상의 차별 지점이 여기 있습니다.

### Cited Findings
- [V] VLSA/AEGIS(arXiv 2512.11891, 2025.12): 기존 VLA에 바로 붙이는 **CBF 기반 안전 제약 계층**으로 이론적 보장을 주장. 장애물 회피 59.16% 향상, task 성공률 17.25% 향상 보고. — [arXiv 2512.11891](https://arxiv.org/html/2512.11891v1)
- [V] LIBERO-Safety(arXiv 2606.23686, 2026): π0 위에 **chunk 단위 CBF**를 얹어 action chunk 전체에서 안전 집합의 forward invariance를 보장하고, 정책이 예측한 nominal action을 최소한으로 수정. — [arXiv 2606.23686](https://arxiv.org/pdf/2606.23686)
- [V] "Your Model Already Knows: Attention-Guided Safety Filter for VLA Models"(arXiv 2606.09749, 2026.06): 학습 없이 VLA attention head로 목표 물체를 식별하고 나머지를 장애물로 보는 CBF 필터. VLM 질의 기반 필터는 너무 느려 에피소드 시작 시에만 쓸 수 있다는 한계를 지적. SafeLIBERO(움직이는 장애물)로 평가. — [arXiv 2606.09749](https://arxiv.org/abs/2606.09749)
- [V] Safe-Night VLA(arXiv 2603.05754, 2026.03): 열화상 인식과 CBF 안전 필터로 작업공간 제약을 결정론적으로 강제. 실제 Franka에서 검증. — [arXiv 2603.05754](https://arxiv.org/abs/2603.05754)
- [V] 위 CBF-VLA 결과들은 abstract와 snippet 수준으로만 확인했고 본문 수치는 미검증. — 같은 출처
- [V] Shadow와 Mirage의 한계: 정확한 카메라 calibration, proprioception, URDF가 필요하고 새 장면으로 일반화하지 못함. — [Shadow](https://proceedings.mlr.press/v270/lepert25a.html), [Mirage](https://arxiv.org/abs/2402.19249)
- [V] Gemini Robotics 1.5 MT는 embodiment gap이 큰 로봇(Apollo)에서 효과가 작았음(2차 출처). — [HackerNoon](https://sia.hackernoon.com/how-a-two-brain-system-and-motion-transfer-are-creating-true-physical-agents)
- [V] 휴머노이드 teleop의 retargeting 지연(약 200ms)과 특이점·가동범위 문제. — [arXiv 2602.11321](https://arxiv.org/pdf/2602.11321v3), [arXiv 2509.15443](https://arxiv.org/html/2509.15443v1)
- [V] 2026 TMLR 서베이: 성공률만으로는 대상 로봇의 적응 노력을 알 수 없음. — [arXiv 2608.18433](https://arxiv.org/abs/2608.18433)

### Inferences
- **연구 공백 후보** (사용자 방향과 직결되며, 문헌 부재에 근거한 추론):
  1. **사람 레퍼런스 → 로봇 투영의 안전·실현 가능성 보장**: 기존 CBF-VLA는 "정책 출력 → 안전 필터" 구조입니다. 사람 손 궤적(기구학적으로 실현 불가능할 수 있음)을 CBF-QP로 로봇 작업공간, 관절 한계, 자기충돌 제약 안으로 투영하면서 추종 오차를 최소화하는 계층은 학습 데이터 생성(teleop)과 배포 양쪽에 쓸 수 있습니다.
  2. **신경 Lyapunov 기반 수렴 보장 + 학습 정책 잔차**: 정밀 삽입 같은 마지막 구간에서 학습 정책이 대략적인 목표를 주고, Lyapunov 함수로 안정성을 인증한 제어기가 수렴을 보장하는 구조. 문헌에서는 VLA와 결합한 사례를 찾지 못했습니다.
  3. **저가 팔의 기구학·동역학 불일치 보정**: Piper급 백래시와 낮은 반복정밀도를 대상으로 한 cross-embodiment 정밀 조작 결과는 보이지 않습니다.
  4. **적응 비용 보고**: 데모 수 대비 성공률, 제약 위반률, 정밀도를 함께 보고하면 2026 서베이가 요구한 평가 공백도 채울 수 있습니다.
- Phantom과 Mirage가 이미 "삽입, 조립" task를 포함하므로, 사용자 연구의 비교 실험(사람 영상만 쓰는 방식 대 제어 계층을 추가한 방식)에 좋은 baseline 후보입니다.

### Gaps
- CBF나 Lyapunov를 **사람 → 로봇 retargeting 또는 cross-embodiment 전이**에 직접 적용한 2024–2026 논문은 이번 검색에서 찾지 못했습니다. 검색 범위가 제한적이라 "존재하지 않는다"고 단정할 수 없으므로, "safe retargeting QP", "kinematically feasible retargeting CBF", "neural Lyapunov imitation learning" 키워드로 추가 탐색이 필요합니다.
- few-shot 적응에 대한 이론적 보장(sample complexity)을 다룬 cross-embodiment 연구는 찾지 못했습니다.
- AgileX Piper를 사용한 cross-embodiment 또는 정밀 조작 논문은 확인하지 못했습니다(RDT-1B의 AgileX 플랫폼이 가장 가까움).
