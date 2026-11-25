# 03. Human-to-Robot Motion Retargeting 조사 노트

- 조사 기준일: 2026-11-25
- 대상 시스템: RGB-D 카메라 1대, AgileX PiPER 6-DoF 팔 2대 (parallel gripper), markerless bimanual teleoperation, 정밀 조립
- 핵심 질문: 사람의 상체/팔/손 동작을 non-anthropomorphic 6-DoF 팔에 어떻게 사상할 것인가
- 독자: 제어공학 대학원생 (kinematics, optimization, control 숙지 가정)
- BibTeX: `03_retargeting.bib` (본문의 `[Key]` 태그가 BibTeX key)
- PiPER 관련 수치의 근거: `04_piper_official_facts.md`

## 0. 읽는 법과 표기 규칙

- **N/A**: 원 출처가 해당 값을 보고하지 않았거나, 본 조사에서 원문으로 확인하지 못한 값. 추정값은 적지 않았다.
- **(본 조사자의 평가)** / **(본 조사자의 유도)**: 논문 저자의 주장이 아니라 PiPER 6-DoF + 단일 RGB-D 설정에 대한 본 조사의 기술적 판단 또는 수식 유도.
- **출처 범위**: 각 항목이 full text / abstract only / 서지 메타데이터 중 무엇을 근거로 하는지 표시했다.
- 분류: **peer-reviewed** (학회/저널 게재가 proceedings, DOI, Crossref 등으로 확인됨) / **workshop** / **arXiv-only** (게재 확인 불가. 저자의 "accepted" 주장만 있는 경우 포함).
- 기호: 별도 언급이 없으면 위치 벡터는 $\mathbb{R}^3$ [m], 각도는 [rad], $q\in\mathbb{R}^n$ [rad] 는 joint 각, $J$ 는 geometric Jacobian.
- 문서 구성
  - 1절: 요청된 논문의 서지 검증 결과
  - 2절: 핵심 논문 4편 상세 (본 조사자가 arXiv HTML full text 를 직접 읽음)
  - 3절: arm-configuration imitation, SEW angle / closed-form IK, geometric / joint-space, object-centric retargeting
  - 4절: 최적화 기반 retargeting / IK 도구, bimanual retargeting, 정밀 teleoperation 보조 기법
  - 5절: 6-DoF 팔에서 elbow imitation 의 자유도 분석 (수식)
  - 6절: PiPER 용 retargeting 방법 순위 shortlist
  - 7절: 확인하지 못한 항목

## 1. 요청 논문의 서지 검증 결과

| 요청 시 표기 | 확인된 서지 | 분류 | 비고 |
|---|---|---|---|
| "A Monocular Vision-Based Robotic Arm Teleoperation Method for Human Arm Configuration Imitation" (IROS 2025 주장) | Jindong Xiang, Zhijie Pan, Baichuan Wang, Ruiqi Xiang, Han Liu, Mengtang Li. IEEE/RSJ IROS 2025, pp. 15517–15524, DOI 10.1109/IROS60139.2025.11246483 (Crossref 와 IROS 2025 program ThAT15.7 일치) | peer-reviewed | **full text 를 읽지 못함** (abstract only). arXiv preprint, code, project page 찾지 못함. 3절 [Xiang2025IROS] |
| "SEW-Mimic: A Closed-Form Geometric Retargeting Solver for Upper Body Humanoid Robot Teleoperation" (2026) | 실제 제목은 "A Closed-Form Geometric Retargeting Solver for Upper Body Humanoid Robot Teleoperation" (SEW-Mimic 은 방법 이름). Kong 외 13명, arXiv:2602.01632 v1 (2026-02-02) | arXiv-only | arXiv comments 에 venue 없음. project page 에도 venue 없음. 2.1절 |
| stereographic SEW | A. J. Elias, J. T. Wen, "Redundancy parameterization and inverse kinematics of 7-DOF revolute manipulators", Mechanism and Machine Theory 204, 105824 (2024) | peer-reviewed | 3절 [Elias2024SEW] |
| "ObjRetarget" (IROS 2026 주장) | "ObjRetarget: An Object-Aware Motion Retargeting Framework with Anthropomorphic Arm Constraints and Polyhedral Hand Modeling", Yuanchuan Lai, Qing Gao, Ziyan Liang, Junjie Hu, Zhaojie Ju, arXiv:2607.03828 v1 (2026-07-04) | arXiv-only | **IROS 2026 게재는 확인하지 못함**: arXiv comments 필드 없음, 검색에서 program/acceptance 근거 없음. 2.3절 |
| "Geometry-Preserving Human-to-Robot Upper-Body Motion Retargeting from Monocular Video" (2026) | Xiaoyu Yang, Sen Han, Da Li, Nan Wu, arXiv:2609.37776 v1 (2026-09-29), "9 pages, 4 figures, 3 tables" | arXiv-only | venue 정보 없음. code/project page 없음. 2.4절 |
| GMR | "Retargeting Matters: General Motion Retargeting for Humanoid Motion Tracking", arXiv:2510.02252; ICRA 2026 (Crossref DOI 10.1109/ICRA57385.2026.11697263) | peer-reviewed | 4절 [araujo2026gmr] |
| (조사 중 추가) "Human-Like Redundancy Resolution for Real-Time Bimanual Humanoid Teleoperation" | Chao Tan, Ming Shin Cindy Sung, Shuxian Liang, Chaoqun Wan, Zhen Huang, Xian-Sheng Hua, arXiv:2610.16855 v1 (2026-10-12) | arXiv-only | SEW-Mimic, Xiang 2025, ObjRetarget 을 모두 인용하는 후속 연구. 2.2절 |

## 2. 핵심 논문 상세 (full text 확인)

### 2.1 SEW-Mimic [Kong2026SEWMimic]

**서지**
- 제목: A Closed-Form Geometric Retargeting Solver for Upper Body Humanoid Robot Teleoperation
- 저자: Chuizheng Kong, Yunho Cho, Wonsuhk Jung, Idris Wibowo, Parth Shinde, Sundhar Vinodh-Sangeetha, Long Kiu Chung, Zhenyang Chen, Andrew Mattei, Advaith Nidumukkala, Alexander Elias, Danfei Xu, Taylor Higgins, Shreyas Kousik (Georgia Tech, Qualcomm, Standard Bots, FAMU-FSU)
- venue: arXiv:2602.01632 v1, 2026-02-02 (cs.RO). **arXiv-only** (게재 venue 확인 안 됨)
- 링크: paper https://arxiv.org/abs/2602.01632 / project https://sew-mimic.com/ / video https://youtu.be/ciZtzYhyv_E / GitHub: 전용 repo 확인 못함 (project page 는 lab organization https://github.com/safe-robotics-lab-gt 만 링크)
- 출처 범위: arXiv HTML v1 full text (본문 + 부록 일부), project page

**문제**
- bimanual humanoid 팔 teleoperation 에서 사람 pose 를 로봇 joint 각으로 바꾸는 retargeting. 저자들의 진단: 기존 방법은 end-effector 를 사람 손의 위치·방향에 맞추는 최적화라서 느리고 suboptimal 하며, 로봇 작업공간을 사람의 것으로 제한한다.

**기존 방법의 한계 (저자 서술)**
- End-effector retargeting (Jacobian 기반 IK, Mink, OSC): 완전 신전 등 singularity 근처에서 수치 안정성과 속도가 떨어진다. 7-DoF 에서는 non-cyclicity (같은 EE pose 로 돌아와도 elbow 가 원래 위치로 돌아오지 않음) 가 생기고, 사람 elbow 를 로봇 joint 공간으로 직접 사상할 수 없어 operator 가 elbow 를 직접 제어하지 못한다.
- Keypoint 기반 학습/최적화 (H2O, CLONE, TWIST): pose similarity 는 높지만 joint 위치 오차가 크고 지연이 약 0.7 s 수준이라고 서술 (TWIST 인용).
- Analytical IK (ik-geo, EAIK, stereo-sew): 빠르지만 순수 IK 이지 pose similarity 를 다루는 retargeting 이 아니다.

**핵심 아이디어**
- retargeting 을 EE 위치 맞춤이 아니라 **orientation alignment 문제**로 재정의한다. 사람의 upper arm, lower arm 방향 벡터와 손 방향을 로봇의 대응 축에 맞춘다. 길이가 식에 들어가지 않으므로 scale 에 무관하고 calibration-free 이다.
- 각 항을 Paden-Kahan 계열 canonical subproblem (Elias & Wen 의 closed-form 해) 으로 어깨에서 손목 방향으로 순차적으로 푼다. Jacobian 도 반복 최적화도 쓰지 않는다.

**구조 / 모듈 입출력**

| 모듈 | 입력 | 출력 |
|---|---|---|
| Frame sync (부록 B) | keypoint stream (MediaPipe 또는 Meta Quest) | body-centric frame 의 keypoint. torso 운동을 상쇄해야 최적성이 성립 |
| SEW-Mimic (Alg. 1) | 현재 joint 각 $\mathbf{q}_0\in\mathbb{R}^7$ [rad], shoulder $\mathbf{s}$, elbow $\mathbf{e}$, wrist $\mathbf{w}\in\mathbb{R}^3$ [m], hand orientation $\mathbf{H}\in SO(3)$ | $\mathbf{q}\in\mathbb{R}^7$ [rad] |
| AlignAxis (Alg. 2) | joint index $i$, $\mathbf{q}_0$, 목표 단위벡터 $\mathbf{v}$ | $(q_{i-2}, q_{i-1})$: SP2 의 해 (최대 2쌍) 중 joint limit 을 만족하고 $\mathbf{q}_0$ 에 가장 가까운 것 |
| AlignWrist (Alg. 3) | $\mathbf{q}_0$, $\mathbf{H}$ | $(q_5,q_6,q_7)$ |
| Safety filter (Alg. 4) | 현재 pose $\mathbf{q}_0$, 원하는 pose $\mathbf{q}_{des}$ (양팔) | self-collision 을 피하는 $\mathbf{q}_{safe}$. capsule + XPBD 로 keypoint 를 밀어낸 뒤 SEW-Mimic 을 IK 로 재사용 |

**핵심 수식**

사람 팔 방향 (단위벡터, 무차원):

$$\mathbf{u}=\frac{\mathbf{e}-\mathbf{s}}{\lVert\mathbf{e}-\mathbf{s}\rVert_2},\qquad \mathbf{l}=\frac{\mathbf{w}-\mathbf{e}}{\lVert\mathbf{w}-\mathbf{e}\rVert_2}$$

Retargeting 문제 (논문 Problem 2):

$$\min_{\mathbf{q}}\ \mu_c\big(\mathbf{u},\mathbf{R}^{0,3}(\mathbf{q})\mathbf{h}_3\big)^2+\mu_c\big(\mathbf{l},\mathbf{R}^{0,5}(\mathbf{q})\mathbf{h}_5\big)^2+\mu_m\big(\mathbf{T}(\mathbf{q}),\mathbf{H}\big)^2\quad\text{s.t. } \mathbf{q}\ \text{가 joint limit 만족}$$

$$\mu_c(\mathbf{u},\mathbf{v})=\tfrac12-\tfrac12\frac{\mathbf{u}\cdot\mathbf{v}}{\lVert\mathbf{u}\rVert_2\lVert\mathbf{v}\rVert_2}\in[0,1],\qquad \mu_m(\mathbf{R}_1,\mathbf{R}_2)=\tfrac12\big\lVert(\mathbf{R}_1^\top\mathbf{R}_2)^{1/2}-\mathbf{I}\big\rVert_F\in[0,1]$$

- $\mathbf{q}\in\mathbb{R}^7$ [rad]: 로봇 팔 joint 각
- $\mathbf{h}_i\in\mathbb{R}^3$ (단위벡터): $i$ 번째 joint 의 회전축 (자기 link frame 기준). $\mathbf{h}_3$ 를 로봇 upper arm 방향, $\mathbf{h}_5$ 를 lower arm 방향의 proxy 로 쓴다.
- $\mathbf{R}^{0,i}(\mathbf{q})\in SO(3)$: base frame (0) 에서 본 $i$ 번째 link frame 의 방향
- $\mathbf{T}(\mathbf{q})=\prod_i\mathbf{R}^{i-1,i}(\mathbf{q})\,\mathbf{R}_{align}\in SO(3)$: EE 방향. $\mathbf{R}_{align}$ 은 EE 축 규약을 맞추는 고정 회전
- $\mathbf{H}\in SO(3)$: 사람 손 방향 (base frame)
- $\mu_c$: cosine similarity 기반 벡터 방향 오차 (무차원), $\mu_m$: 수정된 chordal 회전 오차 (무차원), $\lVert\cdot\rVert_F$: Frobenius norm

Canonical subproblem:

$$\text{SP1: }\theta^\star=\arg\min_\theta\lVert\mathcal{R}(\mathbf{k},\theta)\mathbf{p}_1-\mathbf{p}_2\rVert,\qquad \text{SP2: }(\theta_1^\star,\theta_2^\star)=\arg\min_{\theta_1,\theta_2}\lVert\mathcal{R}(\mathbf{k}_1,\theta_1)\mathbf{p}_1-\mathcal{R}(\mathbf{k}_2,\theta_2)\mathbf{p}_2\rVert$$

- $\mathbf{p}_1,\mathbf{p}_2\in\mathbb{R}^3$: 맞출 두 벡터, $\mathbf{k},\mathbf{k}_1,\mathbf{k}_2\in\mathbb{R}^3$: 단위 회전축, $\theta$ [rad]
- $\mathcal{R}(\mathbf{h},\alpha)=\mathbf{I}_3+\sin\alpha\,[\mathbf{h}]_\times+(1-\cos\alpha)[\mathbf{h}]_\times^2$ (Rodrigues)
- SP2 는 joint 각 쌍마다 1개 또는 2개의 최적해를 낸다.

알고리즘 순서: $(q_1,q_2)\leftarrow$ AlignAxis$(3,\mathbf{q},\mathbf{u})$, $(q_3,q_4)\leftarrow$ AlignAxis$(5,\mathbf{q},\mathbf{l})$, $(q_5,q_6)\leftarrow$ $\mathbf{h}_7$ 을 손이 가리키는 방향에 정렬 (SP2), $q_7\leftarrow$ SP1.

최적성 (Proposition 3): 연속한 joint 축이 서로 수직이고 humanoid 식으로 장착된 팔에서, joint limit 과 self-collision 이 없다는 가정 하에 Alg. 1 의 해는 Problem 2 의 global optimizer 이다. EE 장착 방향이 마지막 joint 축과 수직인 로봇 (RB-Y1, Unitree G1) 은 마지막 3개 joint 를 Euler angle 분해로 푼다 (부록 C).

**학습 요소와 데이터**: retargeting 자체에는 없음. 평가에 Ubisoft LAFAN1 (상체만 추출) 사용. policy learning 실험은 Diffusion Policy, 데이터셋당 50 demonstration, seed 3개, 500 epoch.

**하드웨어**
- Dual Kinova Gen3 7-DoF + Psyonic Ability hand (6-DoF), 24-core Intel i9 + RTX 4090 laptop, 머리에 StereoLabs ZED X, Meta Quest 3
- Rainbow Robotics RB-Y1 (m v1.3, a v1.1)
- Unitree G1 은 MuJoCo 에서 TWIST 와 함께 사용
- 입력 장치: MediaPipe 또는 Meta Quest (keypoint source 에 무관하다고 서술)

**계산 시간 / rate / latency**
- abstract: 3 kHz (standard commercial CPU)
- LAFAN1 평가: inference time median 0.587 ms, IQR [0.573, 0.612] ms
- safety filter 없음: 양팔 약 0.8 ms (1250 Hz). safety filter 포함: 약 4.0 ms (250 Hz)
- end-to-end latency: N/A (저자들이 무선 통신과 tracking control 에 의한 잔여 latency 를 한계로 명시)

**보고된 정확도**
- alignment error (Problem 2 의 cost): median $1.57\times10^{-13}$, IQR $[1.06\times10^{-13},\,1.66\times10^{-5}]$. GMR, xr_teleoperate 대비 유의하게 낮음 (Kruskal-Wallis, Dunn post-hoc, $p<0.001$). 단, GMR 자체의 objective 로 비교하면 GMR 을 이기지 못한다고 저자가 명시.
- safety filter: self-collision 이 retarget 된 pose 의 약 절반에서 약 1.3% 로 감소, 평균 alignment error 0.019 로 증가
- EE 위치 오차 [mm]: N/A (방법이 EE 위치를 맞추지 않음)
- pilot user study ($N=8$, Robosuite 의 Dual Kinova Gen3, MINK-IK 와 비교, task 3종): 전체 성공 125회 대 68회. ART ANOVA 에서 방법×task 상호작용 유의 ($p<0.01$), 개별 task 단위의 post-hoc 은 유의하지 않음
- policy learning (Glass Gap task): SEW-Mimic 데이터로 학습한 policy 의 성공률이 약 3배 (수치는 부록 그림)
- TWIST 에서 GMR 을 대체: 1–3 orders of magnitude 빠르고 kin2dyn error 와 tracking error 증가 없음

**실제 로봇 실험**: RB-Y1 과 dual Kinova Gen3 에서 demonstration (블록 낚아채기, rolling punch, 팔 교차, 완전 신전). 정량 평가는 주로 시뮬레이션과 dataset.

**단일 RGB-D 적용성 (본 조사자의 평가)**
- 입력이 shoulder, elbow, wrist 3D keypoint 와 손 방향뿐이므로 RGB-D + pose estimator 로 구성 가능하다. 저자도 MediaPipe 용 standalone application 을 언급한다 (공개는 "after review").
- 길이가 아니라 방향만 쓰므로 depth scale 오차에 덜 민감하다. 반면 방향 오차가 그대로 EE 방향 오차가 되고, 손 방향 $\mathbf{H}$ 는 단일 카메라에서 가장 불안정한 양이다.
- 저자가 명시한 한계: 정확도가 keypoint 검출 정확도에 의존한다.

**PiPER 6-DoF 로 옮길 때 필요한 변경 (본 조사자의 평가)**
- 방법은 7-DoF 와 "연속 축 수직 + humanoid 장착" 을 가정한다. 저자가 "standard mounting of tabletop manipulators 에는 적용 불가" 라고 명시한다.
- PiPER 는 joint2 와 joint3 이 평행하다 (`04_piper_official_facts.md` K.5). 7-DoF 의 $(q_3,q_4)$ 단계 (humeral rotation + elbow) 에 해당하는 자유도가 joint3 하나뿐이라 lower arm 방향 $\mathbf{l}$ (2 자유도) 을 일반적으로 맞출 수 없다. 즉 Problem 2 의 세 항을 독립적으로 0 으로 만들 수 없고 closed-form 최적성 증명이 성립하지 않는다.
- 가져올 수 있는 것: (i) orientation alignment cost $\mu_c,\mu_m$ 를 6-DoF 용 최적화의 cost 로 사용, (ii) capsule + XPBD self-collision filter 의 구조, (iii) "방향만 맞추면 scale calibration 이 필요 없다" 는 성질.
- 정밀 조립에는 EE 위치 정확도가 필요한데 이 방법은 EE 위치를 목표로 삼지 않는다. free-space 이동 구간의 자세 모방용으로만 적합하다.

**코드 / 라이선스**: 논문에 "code and web demo to be released after review" 라고 적혀 있다. 2026-11-25 기준 전용 repo 와 license 는 확인하지 못함. project page 에 live demo 메뉴가 있다.

**한계 / 실패 사례 (저자 서술)**
- kinematic 방법이며 humanoid morphology 로 제한
- 최적성 증명이 joint limit 과 self-collision 을 무시
- keypoint 검출 오차에 취약
- safety filter 에 correctness 증명 없음
- 무선 통신과 tracking control 에 의한 latency 가 남음
- user study 표본이 작음

### 2.2 Human-Like Redundancy Resolution (AEAC + J-PARSE) [Tan2026HumanLike]

**서지**
- 제목: Human-Like Redundancy Resolution for Real-Time Bimanual Humanoid Teleoperation
- 저자: Chao Tan, Ming Shin Cindy Sung, Shuxian Liang, Chaoqun Wan, Zhen Huang, Xian-Sheng Hua (Institute of AI for Engineering, Tongji University)
- venue: arXiv:2610.16855 v1, 2026-10-12, "8 pages, 10 figures, 3 tables". **arXiv-only**
- 링크: paper https://arxiv.org/abs/2610.16855 / project https://human-like-redundancy.github.io/ / code https://github.com/IAIE-PhysicalAI/Bimanual-Teleoperation / video https://www.youtube.com/watch?v=6D62ZYvsyHY
- 출처 범위: arXiv HTML v1 full text, project page, GitHub API (repo metadata)

**문제**: 7-DoF 양팔 humanoid 의 실시간 teleoperation 에서 wrist 를 정확히 추종하면서 팔 configuration 을 예측 가능하게 유지하는 것.

**기존 방법의 한계 (저자 서술)**
- wrist-only IK: redundant DoF 가 제약되지 않아 elbow drift 와 갑작스러운 configuration 변화가 생긴다.
- 고정 anthropomorphic 제약 (고정 가중치의 arm-plane/swivel 목표): singularity 근처에서 필요한 redundant 조정을 막아 wrist 추종을 해친다. 사람 팔이 펴지면 shoulder-elbow-wrist 가 거의 일직선이 되어 elbow 방향이 noise 에 민감해지는데도 같은 강도로 강제한다.

**핵심 아이디어**
- elbow 증거를 **방향** 과 **크기** 로 분리한다. 방향은 anthropomorphic 목표를 정하고, 크기 (shoulder-wrist 축에서 elbow 까지의 수직 거리) 는 그 목표를 얼마나 믿을지를 정한다 (AEAC).
- wrist task 는 J-PARSE 식 singularity-robust 역사상으로 풀고, AEAC 와 자세 복원은 그 null space 에만 투영한다.

**구조 / 모듈 입출력**

| 모듈 | 입력 | 출력 |
|---|---|---|
| SWGR (Shoulder–Wrist Geometric Retargeting) | XR 의 shoulder, wrist 위치, controller 방향 | robot-scale wrist 목표 pose $\mathbf{T}_d\in SE(3)$ |
| Filter | 목표 pose | 위치: One Euro filter (min_cutoff 5.0, $\beta$ 10.0). 방향: quaternion slerp ($\alpha=0.9$) |
| AEAC | 사람 shoulder/elbow/wrist, 로봇 FK 의 대응점 | cost $C_{AEAC}(\mathbf{q})$ 와 그 gradient (자동 미분) |
| Singularity-robust wrist tracking | stacked wrist Jacobian $\mathbf{J}\in\mathbb{R}^{12\times14}$, 목표 twist $\mathbf{v}_d\in\mathbb{R}^{12}$ | $\dot{\mathbf{q}}_{task}\in\mathbb{R}^{14}$ [rad/s] |
| Hierarchical velocity solver | $\dot{\mathbf{q}}_{task}$, null-space projector, secondary 속도 | joint 목표 (90 Hz 적분, 200 Hz 선형 보간 출력) |

**핵심 수식**

Wrist 목표 (SWGR):

$$\mathbf{p}_{w,d}^r=\mathbf{p}_s^r+\alpha\,\mathbf{R}_{rh}\big(\mathbf{p}_w^h-\mathbf{p}_s^h\big),\qquad \alpha=\frac{l_r}{l_h},\qquad \mathbf{R}_d^r=\mathbf{R}_{rh}\mathbf{R}_c^h\mathbf{R}_{off}$$

- $\mathbf{p}_s^h,\mathbf{p}_w^h\in\mathbb{R}^3$ [m]: 사람 shoulder, wrist 위치 (tracking frame)
- $\mathbf{p}_s^r\in\mathbb{R}^3$ [m]: 로봇 shoulder anchor, $\mathbf{p}_{w,d}^r$: 로봇 wrist 목표 위치
- $\mathbf{R}_{rh}\in SO(3)$: 사람 tracking frame 에서 로봇 frame 으로의 회전
- $l_h, l_r$ [m]: 사람과 로봇의 기준 shoulder–wrist 길이, $\alpha$ (무차원): scale
- $\mathbf{R}_c^h\in SO(3)$: controller 방향, $\mathbf{R}_{off}\in SO(3)$: calibration 된 tool offset

AEAC:

$$\mathbf{d}_h=\frac{\mathbf{p}_w^h-\mathbf{p}_s^h}{\max(\lVert\mathbf{p}_w^h-\mathbf{p}_s^h\rVert_2,\varepsilon)},\quad \mathbf{v}_h=(\mathbf{I}-\mathbf{d}_h\mathbf{d}_h^\top)(\mathbf{p}_e^h-\mathbf{p}_s^h),\quad \mathbf{n}_h=\frac{\mathbf{v}_h}{\max(\lVert\mathbf{v}_h\rVert_2,\varepsilon)},\quad h=\lVert\mathbf{v}_h\rVert_2$$

$$\mathcal{L}_a(\mathbf{q})=\lVert\mathbf{n}_r(\mathbf{q})-\mathbf{R}_{rh}\mathbf{n}_h\rVert_2^2,\qquad \omega_a=w_{max}\,\mathrm{clip}\!\Big(\frac{h-\delta}{l_h-\delta},0,1\Big),\qquad C_{AEAC}(\mathbf{q})=\omega_a\,\mathcal{L}_a(\mathbf{q})$$

- $\mathbf{d}_h$: shoulder→wrist 단위벡터, $\mathbf{v}_h\in\mathbb{R}^3$ [m]: elbow 의 수직 offset, $\mathbf{n}_h$: elbow 방향 단위벡터, $h$ [m]: offset 크기
- $\mathbf{n}_r(\mathbf{q})$: 로봇 FK 로 얻은 shoulder/elbow/wrist 에 같은 구성을 적용한 단위벡터
- $\delta$ [m]: deadband, $w_{max}$ (무차원): 최대 가중치, $\varepsilon$: 0 나눗셈 방지 상수
- 민감도: $\partial\mathbf{n}_h/\partial\mathbf{v}_h=(\mathbf{I}-\mathbf{n}_h\mathbf{n}_h^\top)/h$. offset 이 작을수록 방향이 noise 에 민감하다는 것이 가중치 설계의 근거다.

J-PARSE 식 역사상과 hierarchical solver:

$$\mathbf{J}=\mathbf{U}\boldsymbol{\Sigma}\mathbf{V}^\top,\quad \sigma_{th}=\gamma\,\sigma_{max},\quad \mathbf{J}_s=\sum_{j=1}^{12}\max(\sigma_j,\sigma_{th})\mathbf{u}_j\mathbf{v}_j^\top,\quad g_j=\begin{cases}1/\sigma_j,&\sigma_j>\sigma_{th}\\ \sigma_j/\sigma_{th}^2,&\sigma_j\le\sigma_{th}\end{cases},\quad \mathbf{J}^{\#}_{JPARSE}=\sum_{j=1}^{12}g_j\mathbf{v}_j\mathbf{u}_j^\top$$

$$\dot{\mathbf{q}}^\ast=\mathbf{J}^{\#}_{JPARSE}\mathbf{v}_d+\mathbf{N}\big(-k_h(\mathbf{q}-\mathbf{q}_0)-k_e\nabla_{\mathbf{q}}C_{AEAC}(\mathbf{q})\big),\qquad \mathbf{N}=\mathbf{I}-\mathbf{J}_s^{+}\mathbf{J}_s$$

$$\dot{\mathbf{q}}=\dot{\mathbf{q}}^\ast\min\!\Big(1,\frac{\dot q_{max}}{\lVert\dot{\mathbf{q}}^\ast\rVert_\infty+\varepsilon}\Big),\qquad \mathbf{q}_{t+1}=\mathrm{clip}(\mathbf{q}_t+\dot{\mathbf{q}}_t\Delta t,\mathbf{q}_{min},\mathbf{q}_{max})$$

- $\mathbf{q}=[\mathbf{q}_L^\top\ \mathbf{q}_R^\top]^\top\in\mathbb{R}^{14}$ [rad], $\mathbf{J}=[\mathbf{J}_L;\mathbf{J}_R]\in\mathbb{R}^{12\times14}$
- $\mathbf{v}_d=[k_p\mathbf{e}_{p,L}^\top\ k_R\mathbf{e}_{R,L}^\top\ k_p\mathbf{e}_{p,R}^\top\ k_R\mathbf{e}_{R,R}^\top]^\top\in\mathbb{R}^{12}$, $\mathbf{e}_{p,i}=\mathbf{p}_{d,i}-\mathbf{p}_i(\mathbf{q})$ [m], $\mathbf{e}_{R,i}=\mathrm{Log}(\mathbf{R}_{d,i}\mathbf{R}_i(\mathbf{q})^{-1})$ [rad], $k_p,k_R$ [1/s]: gain
- $\sigma_j$: singular value, $\mathbf{u}_j,\mathbf{v}_j$: left/right singular vector, $\gamma$ (무차원): threshold 비율
- $\mathbf{N}\in\mathbb{R}^{14\times14}$: null-space projector, $\mathbf{q}_0$: 기준 자세, $k_h,k_e$: gain
- $\dot q_{max}=3.14$ rad/s, solver 주기 $\Delta t=1/90$ s. 적분된 joint 목표는 200 Hz 출력단에서 선형 보간한다.
- $\delta$, $w_{max}$, $\gamma$, $k_p$, $k_R$, $k_h$, $k_e$ 의 수치: N/A (본문 미기재)

**학습 요소와 데이터**: 없음.

**하드웨어**: PICO 4 Ultra 또는 Vive Tracker, JAKA K1 humanoid dual-arm (7-DoF × 2), Ubuntu 24.04.4 LTS, Intel i7-11800H, RTX 3050 Laptop GPU. cross-platform 정성 시연: Fourier GR-1, JAKA K1, Unitree H1 (같은 parameter).

**계산 시간 / rate / latency**: solver loop 90 Hz, frame 당 solve time 평균 4.35 ms (예산 11.1 ms), 출력 보간 200 Hz. end-to-end latency: N/A.

**보고된 정확도**
- static 15 pose: arm-plane error $2.42\pm0.83$ deg (GMR $23.99\pm7.55$ deg), wrist 위치 오차 $2.87\pm1.52$ mm, 회전 오차 $0.53\pm0.33$ deg
- dynamic: elbow motion 과 forward extension 에서 arm-plane error 22.7 deg, 11.7 deg 로 최저. circle motion 에서는 XR-Teleop 이 최저 (48.5 mm, 2.22 deg) 이고 제안 방법은 113.4 mm, 8.19 deg, arm-plane 57.5 deg (저자가 한계로 명시)
- forward-extension ablation (Table I): 고정 swivel 목표는 평균 joint 가속도 168.98 rad/s², AEAC 는 3.02 rad/s², 결합 방법 3.20 rad/s². wrist 위치 오차는 wrist-only 5.67 mm, 고정 swivel 10.27 mm, 결합 5.66 mm
- 고정 wrist 목표 ablation (Table II): 평균 elbow 방향 오차 45.0 → 20.5 deg (54.4% 감소) 이지만 wrist 위치 오차가 0.0 → 9.8 mm 로 증가. high gain 은 16.3 deg / 24.3 mm
- singularity ablation (Table III): 최대 joint 속도 요구 PINV 124.23 → 2.63 rad/s (97.9% 감소), unreachable 목표의 잔차 97.8 mm

**실제 로봇 실험**: JAKA K1 에서 동작 sequence 1개와 bimanual task 2개 (Stack Rings, Peel Cucumber). 정성 시연이며 성공률 수치는 N/A.

**단일 RGB-D 적용성 (본 조사자의 평가)**: 입력은 shoulder/elbow/wrist 위치와 손 방향이므로 RGB-D pose estimator 로 대체 가능하다. AEAC 의 "offset 크기로 신뢰도를 조절" 하는 설계는 depth noise 가 큰 markerless 입력에 특히 맞는다. 원 논문의 입력은 XR tracker 이므로 RGB-D 에서의 성능은 검증되지 않았다.

**PiPER 6-DoF 로 옮길 때 필요한 변경 (본 조사자의 평가)**
- 6-DoF 팔에서 6D wrist task 를 primary 로 두면 $\mathbf{N}=\mathbf{0}$ (singularity 밖) 이므로 AEAC 항이 전혀 작동하지 않는다 (5절). 이 구조를 쓰려면 primary task 의 차원을 줄여야 한다 (위치 3 + tool 축 방향 2 등).
- 논문의 Table II 가 보여 주듯, 7-DoF 에서조차 elbow 를 맞추면 wrist 오차가 9.8 mm 늘었다 (differential 수준의 투영과 command limiting 때문). 정밀 조립 구간에서는 elbow 항을 꺼야 한다.
- 그대로 가져올 것: AEAC 의 adaptive weight $\omega_a$, J-PARSE 식 singular value 처리, One Euro + slerp filter, 90 Hz solve + 200 Hz 보간 구조 (PiPER 의 200 Hz 제어 주기와 맞음, `04_piper_official_facts.md` S.4.3).
- 저자가 명시한 한계 (양팔을 독립적으로 풂) 는 조립에서는 문제가 되므로 4절의 relative task 를 추가해야 한다.

**코드 / 라이선스**: https://github.com/IAIE-PhysicalAI/Bimanual-Teleoperation (GitHub API 기준 license MIT, 마지막 push 2026-09-19). repo 내용이 논문 전체를 재현하는지는 확인하지 않음.

**한계 / 실패 사례 (저자 서술)**: 고속 circle 궤적에서 wrist 오차와 arm-plane 오차가 모두 baseline 보다 나쁨. AEAC 가 모든 동작에서 자세 오차를 줄이지는 않음. 양팔을 독립적으로 풀어 bimanual 정확도가 제한될 수 있음.

### 2.3 ObjRetarget [Lai2026ObjRetarget]

**서지**
- 제목: ObjRetarget: An Object-Aware Motion Retargeting Framework with Anthropomorphic Arm Constraints and Polyhedral Hand Modeling
- 저자: Yuanchuan Lai, Qing Gao, Ziyan Liang, Junjie Hu, Zhaojie Ju
- venue: arXiv:2607.03828 v1, 2026-07-04 (cs.RO). **arXiv-only**. IROS 2026 게재 주장은 확인하지 못함.
- 링크: paper https://arxiv.org/abs/2607.03828 / project page, GitHub: 없음 (arXiv page 에 링크 없음)
- 출처 범위: arXiv HTML v1 full text

**문제**: 사람 조작 video 에서 로봇 dexterous manipulation 을 얻을 때, 동작 모방뿐 아니라 hand–object contact 를 안정적으로 유지하는 retargeting.

**기존 방법의 한계 (저자 서술)**
- 대부분 free-space 의 pose/joint mapping 이며 object 교환, contact 전이, 지속 contact 를 명시적으로 모델링하지 않는다.
- 팔과 손을 하나의 system 으로 다루어, 큰 운동 (팔) 과 contact 에 민감한 미세 조작 (손) 의 역할 차이를 무시한다.
- arm-plane normal 을 사람 demonstration 에 직접 맞추는 방식은 arm plane 을 rigid 목표로 취급해 제약 조건이 있는 조작에서 유연성을 잃는다.
- OKAMI 는 명시적 hand–object 모델이 없고, ORION 은 미세 contact 를 모델링하지 않는다.

**핵심 아이디어**
- 팔 (global motion) 과 손 (contact-sensitive) 을 분리한다.
- 팔: 학습된 retargeting 으로 초기 궤적을 만든 뒤, object pose 와 **task-adaptive arm-plane regularization** (soft 제약) 을 넣은 궤적 최적화로 다듬는다.
- 손: contact 중에는 손가락–물체 접촉을 tetrahedron 묶음 (polytope cluster) 으로 표현하고 edge 길이와 상대 pose 불변량을 보존한다.

**구조 / 모듈 입출력**

| 모듈 | 입력 | 출력 |
|---|---|---|
| Perception | RGB-D manipulation video | 사람 joint pose sequence (SLAHMR), object 식별 (VLM) 과 pose tracking, hand–object 거리, contact event |
| Arm 초기화 | skeleton graph sequence $\{G_k\}_{k=1}^T$ | joint 궤적 $\theta_k\in\mathbb{R}^n$ (encoder $f_\psi$, decoder $f_\phi$) |
| Arm refinement | 초기 궤적, object pose | 최적화된 $q(t)$ |
| Hand retargeting | fingertip 5개 + palm center, object point cloud | contact 시 polytope-cluster 최적화된 hand joint, 비접촉 시 초기 retargeting 값 |
| Temporal scheduler | arm, hand 명령 | 동기화된 dual-arm 실행 (joint-space position control) |

**핵심 수식**

Arm 초기화 (학습):

$$\min_{\psi,\phi}\sum_{k=1}^{T}L_{ref}(S_k,S_k^h),\quad L_{ref}=L_{pos}+\lambda_{ori}L_{ori}+\lambda_{tip}L_{tip},\quad \text{s.t. }\theta_{min}\le\theta_k\le\theta_{max}$$

- $S_k=FK(\theta_k)$: 로봇 EE pose, $S_k^h$: 사람 demonstration 의 대응 pose
- $L_{pos}, L_{ori}, L_{tip}$: EE 위치 오차, 방향 오차, fingertip 일관성. $\lambda_{ori},\lambda_{tip}$: 가중치 (수치 N/A)

Arm-plane regularization:

$$\mathbf{n}_{arm}^{robot}(t)=\frac{(\mathbf{p}_e-\mathbf{p}_s)\times(\mathbf{p}_w-\mathbf{p}_e)}{\lVert(\mathbf{p}_e-\mathbf{p}_s)\times(\mathbf{p}_w-\mathbf{p}_e)\rVert},\qquad \mathbf{n}_{arm}^{ref}(t)=\frac{(\mathbf{p}_w-\mathbf{p}_s)\times\dot{\mathbf{p}}_w}{\lVert(\mathbf{p}_w-\mathbf{p}_s)\times\dot{\mathbf{p}}_w\rVert}$$

$$L_{plane}(t)=w(t)\big(1-\mathbf{n}_{arm}^{robot}(t)\cdot\mathbf{n}_{arm}^{ref}(t)\big)$$

- $\mathbf{p}_s,\mathbf{p}_e,\mathbf{p}_w\in\mathbb{R}^3$ [m]: 로봇 shoulder, elbow, wrist 위치 (시각 $t$), $\dot{\mathbf{p}}_w$ [m/s]: wrist 속도
- $\mathbf{n}_{arm}^{ref}$ 는 사람 demonstration 의 arm plane 이 아니라 **현재 wrist 운동 방향** 으로 구성한다는 점이 특징이다.
- $w(t)$ (무차원): 크고 빠른 팔 운동에서 크고, 미세 contact 조작에서 자동으로 줄어드는 가중치. 구체적인 식: N/A

Task 추종과 전체 objective:

$$L_{task}(t)=\lVert p_w(t)-p_w^{ref}(t)\rVert^2+\lambda_R\lVert\phi(R_w^{ref}(t)^\top R_w(t))\rVert^2$$

$$\min_{q(t)}\sum_t\Big[L_{task}(t)+\lambda_pL_{plane}(t)+\lambda_s\lVert q(t)-q(t-1)\rVert^2\Big]$$

- $p_w\in\mathbb{R}^3$ [m], $R_w\in SO(3)$: wrist pose, $\phi(\cdot)$: $SO(3)\to\mathfrak{so}(3)$ 의 log map [rad]
- $\lambda_R,\lambda_p,\lambda_s$: 가중치 (수치 N/A), $q(t)\in\mathbb{R}^n$ [rad]

Hand (polytope cluster): contact point $c_f=\frac{1}{|C_f|}\sum_{o\in C_f}o$, tetrahedron $T_f$ = {palm center, fingertip $f$, 인접 fingertip, $c_f$},

$$L(T_f)=\sum_{(i,j)\in E_f}\lVert p_i^r-p_j^r-(p_i^h-p_j^h)\rVert^2+\lambda\lVert R_r^\top(c_f^r-p_0^r)-R_h^\top(c_f^h-p_0^h)\rVert^2,\qquad q^*=\arg\min_q\sum_fw_fL(T_f(q))\ \ \text{s.t. }q_{min}\le q\le q_{max}$$

- $p^r,p^h\in\mathbb{R}^3$ [m]: 로봇과 사람의 tetrahedron 꼭짓점, $E_f$: edge 집합, $p_0$: palm 기준점, $R_r,R_h\in SO(3)$: 로봇과 사람의 local hand frame, $w_f,\lambda$: 가중치
- contact 판정 threshold $\delta$ = 0.05 cm (논문 표기 그대로)

**학습 요소와 데이터**: arm 초기화의 graph encoder/decoder (저자들의 선행 retargeting 연구 [30] 기반). 학습 데이터의 규모와 출처: N/A. object 식별에 vision-language model, 사람 motion 복원에 SLAHMR. PyTorch, RTX 4090, Intel i7-11700KF.

**하드웨어**: RealMan dual-arm robot (결론부 표기 RMC-DA), **팔 하나가 6-DoF**, 6-DoF Inspire dexterous hand, Intel RealSense D435i.

**계산 시간 / rate / latency**: N/A (offline pipeline. SLAHMR 은 반복 최적화 기반이라고 서술).

**보고된 정확도**
- task 성공 (task 당 20회): 평균 75.8% (OKAMI 61.6%, ORION 50.8%)
- hand ablation: object slip distance 0.012 m, geometric consistency 0.081 (hand geometry 제거 시 0.045 m, 0.275, 성공률 53.3%)
- arm ablation (Table III): MPJPE 0.088 m, EE quaternion distance 0.192 rad, Fréchet distance 0.124 m. arm-plane 최적화 제거 시 0.103 m, 0.337 rad, 0.251 m, 성공률 57.5%

**실제 로봇 실험**: 6개 task (Sequential Place, Soft Place, Drawer Close, Fruit Place, Pour Water, Bimanual Place), 3명의 demonstrator 로 cross-demonstrator 실험. object pose 는 무작위 초기화, distractor 가 있는 tabletop.

**단일 RGB-D 적용성**: 입력이 RGB-D video 한 개 (RealSense D435i) 이므로 sensor 구성은 본 프로젝트와 같다. 다만 실시간 teleoperation 이 아니라 video 에서 실행 궤적을 만드는 offline 방법이다.

**PiPER 6-DoF 로 옮길 때 필요한 변경 (본 조사자의 평가)**
- 본 조사에서 확인한 것 중 **6-DoF 팔에 arm-plane 항을 soft 제약으로 넣어 실제 로봇에서 평가한** 드문 사례다. 다만 논문은 "redundant DoF 를 가진 로봇" 의 elbow flipping 을 동기로 서술하고 있고, 6-DoF RealMan 팔에서 arm-plane 항이 EE 오차와 어떻게 trade-off 되는지는 분리해서 보고하지 않는다 (Table III 의 MPJPE 0.088 m 는 cm 단위).
- 가져올 것: (i) soft arm-plane cost $1-\mathbf{n}^{robot}\cdot\mathbf{n}^{ref}$ 와 운동 크기에 따른 $w(t)$, (ii) contact 구간에서 anthropomorphic 항을 줄이는 phase 전환, (iii) object pose 를 arm refinement 에 넣는 구조.
- PiPER 는 joint2 ∥ joint3 구조 때문에 로봇 arm plane 이 항상 joint1 축을 포함한다 (5.3절). 따라서 $\mathbf{n}_{arm}^{robot}$ 이 가질 수 있는 방향이 제한되고, 이 cost 는 사실상 q1 (과 wrist center 위치) 을 통해서만 줄일 수 있다.
- parallel gripper 에서는 polytope cluster 가 필요 없고, "gripper–물체 상대 pose 보존" 으로 단순화된다 (3절 object-centric 소결).

**코드 / 라이선스**: 공개 여부 확인 못함 (링크 없음). license N/A.

**한계 / 실패 사례 (저자 서술)**: 복잡한 hand–object 상호작용의 dynamic feedback 을 활용하지 못함. 상지 조작으로 한정. 성공률 평균 75.8% 로 실패가 약 1/4.

### 2.4 Geometry-Preserving Upper-Body Retargeting from Monocular Video [Yang2026GeometryPreserving]

**서지**
- 제목: Geometry-Preserving Human-to-Robot Upper-Body Motion Retargeting from Monocular Video
- 저자: Xiaoyu Yang, Sen Han, Da Li, Nan Wu
- venue: arXiv:2609.37776 v1, 2026-09-29, "9 pages, 4 figures, 3 tables". **arXiv-only**
- 링크: paper https://arxiv.org/abs/2609.37776 / project page, GitHub: 없음
- 출처 범위: arXiv HTML v1 full text

**문제**: 고정 시점 monocular RGB video 에서 사람 상체와 손 동작을 복원해 형태가 다른 dual-arm dexterous robot 으로 옮기는 것.

**기존 방법의 한계 (저자 서술)**: body 와 hand 가 서로 다른 공간 scale 에서 복원되어 일관되지 않고, 사람과 로봇의 kinematics 가 크게 다르다. 절대 위치를 옮기는 방식은 scale 과 link 길이 차이에 취약하다.

**핵심 아이디어**
- body 추정 (SAM 3D Body), video 수준 관측 (SAM-Body4D), hand 관측 (Dyn-HaMR) 을 **하나의 미분 가능한 Momentum Human Rig (MHR) state** 에 함께 맞춘다.
- 절대 joint 위치 대신 scale 에 무관한 기하 속성 (upper-arm/forearm 방향, elbow flexion 과 bending 방향, calibration frame 기준 상대 palm 방향, 양 wrist 의 정규화된 상대 관계) 을 로봇 FK 에 맞추는 multi-stage 수치 IK.

**구조 / 모듈 입출력**

| 모듈 | 입력 | 출력 |
|---|---|---|
| Body–hand reconstruction | monocular video, SAM 3D Body 의 frame 별 MHR 초기값, SAM-Body4D 의 MHR70 관측, Dyn-HaMR 의 2D landmark 21개와 wrist-local 3D hand | 통합 MHR state. 최적화 변수: 양측 clavicle–wrist body parameter 20개, 54차원 hand-pose block 2개, frame 별 camera translation 증분 |
| Model-space hand repair | MHR hand-pose sequence | round-trip 불일치 frame 을 이웃 trusted state 로 보간 |
| Geometric mapping | shoulder/elbow/wrist 3D 위치, hand landmark | $\mathbf{u}^*,\mathbf{f}^*,\theta^*,\mathbf{b}^*$, palm 목표 $\mathbf{R}_p^*$, bilateral 비율 $r_x,r_y$ |
| Multi-stage IK | 위 목표, 로봇 kinematic model | frame 별 joint 각 (4단계: 팔별 방향/elbow → bilateral → palm → 전체 joint refine) |
| Hand adaptation | 3D hand geometry | discrete hand state (signing 은 Viterbi 식 decoder) → 6 channel 명령 |
| Temporal conditioning | joint sequence | Gaussian filter ($\sigma=1.25$ frame) 후 시간축 resampling |

**핵심 수식**

복원 objective:

$$\mathcal{L}_{MHR}=\lambda_b\mathcal{L}_{body}+\lambda_{2D}\mathcal{L}_{hand}^{2D}+\lambda_{3D}\mathcal{L}_{hand}^{3D}+\lambda_p\mathcal{L}_{prior}+\lambda_t\mathcal{L}_{temp}$$

$$\mathcal{L}_{body}=\sum_{t,j}c^b_{t,j}\,\rho\big(\lVert\Pi_{\gamma_t}(\mathbf{J}^b_{t,j})-\hat{\mathbf{u}}^b_{t,j}\rVert_2^2\big),\qquad \mathcal{L}_{hand}^{3D}=\sum_{t,h,i}c^h_{t,i}\,\rho\big(\lVert\bar{\mathbf{J}}^h_{t,i}-\hat{\bar{\mathbf{X}}}^h_{t,i}\rVert_2^2\big),\quad \bar{\mathbf{J}}^h_{t,i}=\frac{\mathbf{J}^h_{t,i}-\mathbf{J}^h_{t,0}}{s^h_t}$$

- $\mathbf{J}^b_{t,j},\mathbf{J}^h_{t,i}\in\mathbb{R}^3$ [m]: frame $t$ 에서 MHR forward model 이 낸 body landmark $j$, hand landmark $i$
- $\hat{\mathbf{u}}\in\mathbb{R}^2$ [px]: image 관측, $c$: 관측 confidence, $\Pi_{\gamma_t}$: camera parameter $\gamma_t$ 의 perspective projection, $\rho$: robust loss
- $s^h_t=\frac14\sum_{i\in\{5,9,13,17\}}\lVert\mathbf{J}^h_{t,i}-\mathbf{J}^h_{t,0}\rVert_2$ [m]: palm scale (wrist 에서 MCP 4개까지 평균 거리), $\bar{\mathbf{J}}$: wrist 중심, palm scale 로 정규화한 landmark (무차원)
- $\mathcal{L}_{hand}^{2D}$ 는 $\mathcal{L}_{body}$ 와 같은 형태의 hand reprojection 항. $\mathcal{L}_{temp}$ 는 2차 차분 $\mathbf{P}_{t+1}-2\mathbf{P}_t+\mathbf{P}_{t-1}$ 의 penalty. $\lambda$ 값: N/A

팔 기하 목표 ($h\in\{L,R\}$):

$$\mathbf{u}^{h,*}_t=\mathbf{R}_{CR}\frac{\mathbf{p}^h_{E,t}-\mathbf{p}^h_{S,t}}{\lVert\mathbf{p}^h_{E,t}-\mathbf{p}^h_{S,t}\rVert_2},\quad \mathbf{f}^{h,*}_t=\mathbf{R}_{CR}\frac{\mathbf{p}^h_{W,t}-\mathbf{p}^h_{E,t}}{\lVert\mathbf{p}^h_{W,t}-\mathbf{p}^h_{E,t}\rVert_2},\quad \theta^{h,*}_t=\arccos\big(\mathrm{clip}(\mathbf{u}^{*\top}\mathbf{f}^*,-1,1)\big),\quad \mathbf{b}^{h,*}_t=\frac{\mathbf{f}^*-(\mathbf{u}^{*\top}\mathbf{f}^*)\mathbf{u}^*}{\lVert\mathbf{f}^*-(\mathbf{u}^{*\top}\mathbf{f}^*)\mathbf{u}^*\rVert_2}$$

- $\mathbf{p}_S,\mathbf{p}_E,\mathbf{p}_W\in\mathbb{R}^3$ [m]: camera 좌표의 shoulder, elbow, wrist
- $\mathbf{R}_{CR}\in SO(3)$: camera 축 $(x,y,z)$ 를 로봇의 forward/lateral/vertical $(-z,x,-y)$ 로 바꾸는 고정 변환
- $\mathbf{u}^*,\mathbf{f}^*$: upper-arm, forearm 단위벡터, $\theta^*$ [rad]: elbow flexion, $\mathbf{b}^*$: elbow bending 방향 단위벡터

Bilateral 관계 (2D, shoulder 폭으로 정규화):

$$r^H_{x,t}=\frac{|w^R_{x,t}-w^L_{x,t}|}{d^H_t},\quad r^H_{y,t}=\frac{w^R_{y,t}-w^L_{y,t}}{d^H_t},\quad d^H_t=\lVert\mathbf{s}^L_t-\mathbf{s}^R_t\rVert_2,\qquad \mathcal{L}_{bil,t}=\lambda_x(r^R_{x,t}-r^H_{x,t})^2+\lambda_y(r^R_{y,t}-r^H_{y,t})^2$$

- $\mathbf{s}^{L/R}_t,\mathbf{w}^{L/R}_t\in\mathbb{R}^2$: 2D shoulder, wrist 위치. $r^R(\mathbf{q})$ 는 로봇 shoulder 폭으로 정규화한 대응 값

Palm 방향 (calibration frame $t_0$ 기준 상대 회전 전달):

$$\mathbf{R}^{h,*}_{p,t}=\mathbf{R}^{R,h}_{p,t_0}\big(\mathbf{R}^{H,h}_{p,t_0}\big)^\top\mathbf{R}^{H,h}_{p,t}$$

- $\mathbf{R}^{H,h}_{p,t}\in SO(3)$: 로봇 정렬 좌표에서의 사람 palm frame (wrist→middle MCP 가 forward 축, index MCP→little MCP 가 lateral 축, 외적이 palm normal), $\mathbf{R}^{R,h}_{p,t_0}$: calibration frame 의 로봇 palm frame

IK objective (frame 별, active arm 집합 $\mathcal{A}_t$):

$$\mathcal{L}_t(\mathbf{q})=\sum_{h\in\mathcal{A}_t}\Big[\lambda_u\lVert\mathbf{u}^{R,h}-\mathbf{u}^{h,*}\rVert_2^2+\lambda_f\lVert\mathbf{f}^{R,h}-\mathbf{f}^{h,*}\rVert_2^2+w^h_{b,t}\lambda_b\lVert\mathbf{b}^{R,h}-\mathbf{b}^{h,*}\rVert_2^2+\lambda_\theta(\theta^{R,h}-\theta^{h,*})^2+\lambda_R\lVert\log((\mathbf{R}^{h,*}_p)^\top\mathbf{R}^{R,h}_p)\rVert_F^2\Big]+\mathcal{L}_{bil,t}(\mathbf{q})$$

- 위첨자 $R$ 은 로봇 FK 값. $w^h_{b,t}$: 팔이 펴질수록 줄어드는 observability 가중치 (식 N/A). $\lambda$ 값: N/A. 각 단계는 joint limit 을 지킨다.
- frame 마다 같은 reference 초기값에서 여러 초기화 후보를 평가해 잔차가 가장 작은 유효 해를 고른다 (frame 독립). 시간적 매끄러움은 명령 단계의 Gaussian filter 로만 부여한다:

$$\tilde{\mathbf{q}}_t=\sum_{k=-K}^{K}g_k\mathbf{q}_{t-k},\qquad g_k=\frac{\exp(-k^2/2\sigma^2)}{\sum_{j=-K}^{K}\exp(-j^2/2\sigma^2)},\quad \sigma=1.25\ \text{frame}$$

**학습 요소와 데이터**: 이 논문에서 새로 학습한 것은 없음. 사전학습 모델 SAM 3D Body, SAM-Body4D, Dyn-HaMR 을 사용. 평가 data: 고정 camera monocular video 16개 (signing 10, reach-to-grasp 6), 총 1,769 frame.

**하드웨어**: 고정 base Haier S01, 7-DoF 팔 2개 + 6 channel dexterous hand 2개 (frame 당 명령 26개). Isaac 에서 kinematic playback.

**계산 시간 / rate / latency**: N/A (offline. 대칭 Gaussian filter 는 미래 frame 을 쓰므로 실시간에 그대로 쓸 수 없다).

**보고된 정확도**
- 복원: 평균 hand reprojection error 22.36 px (SAM 3D Body) → 7.21 px, P95 68.84 → 20.48 px. 정규화 local 3D 잔차 0.270 → 0.090. round-trip outlier 138 → 12 (repair 후)
- retargeting ablation: 절대 위치 전달 대비 평균 forearm error 12.24 → 6.67 deg, palm error 22.28 → 18.79 deg. palm calibration 으로 palm error 14.04 deg 개선 [95% CI 9.82, 18.57]. bilateral 항으로 wrist 높이 순서 일치 221/318 → 318/318 frame
- reach-to-grasp 6개: 평균 upper-arm, forearm, elbow-bending, elbow-flexion, palm 오차 6.02, 8.07, 6.57, 3.68, 24.10 deg. **wrist 변위 오차 평균 129.68 mm (grasp 시작 시점), 52.78 mm (마지막 frame)**. 상대 기하 전달은 절대 위치 방식보다 마지막 wrist 변위 오차를 12.99 mm 늘렸다.
- Gaussian conditioning: sequence 별 최대 joint 증분 17.09 → 10.49 deg
- 16개 궤적 모두 Isaac playback 에서 joint limit 위반 0. offline 검증에서 cross-arm clearance 는 16개 중 15개만 유효

**실제 로봇 실험**: Haier S01 에서 3개 동작 (reach-to-grasp, 수어 "person", "thank you"). 정성 비교만 있고 성공률 등 정량값은 N/A.

**단일 RGB-D 적용성 (본 조사자의 평가)**: 입력이 monocular RGB 이므로 sensor 요구는 본 프로젝트보다 낮다. 그러나 pipeline 이 offline 이고 무거운 foundation model 3개에 의존한다. depth 를 쓰면 이 논문의 큰 오차원 (metric scale, wrist 변위 5–13 cm) 을 줄일 여지가 있으나 논문은 depth 를 쓰지 않는다.

**PiPER 6-DoF 로 옮길 때 필요한 변경 (본 조사자의 평가)**
- 7-DoF 를 전제로 $\mathbf{u},\mathbf{f},\mathbf{b},\theta$, palm 방향을 모두 cost 에 넣는다. 6-DoF 에서는 이 항들이 서로 충돌하므로 가중치로 우선순위를 정해야 하고, 결과는 EE pose 오차로 나타난다.
- 이 논문의 수치 (wrist 변위 오차 5–13 cm, palm 오차 약 24 deg) 는 "기하 보존형" retargeting 만으로는 조립 정밀도에 도달하지 못함을 보여 주는 근거다. 저자도 상대 기하 방식이 위치 오차를 늘린다고 보고한다.
- 가져올 것: (i) calibration frame 기준 상대 palm 회전 전달 (식 8), (ii) shoulder 폭으로 정규화한 bilateral 관계 항과 "높이 순서 보존" 지표, (iii) elbow bending 방향의 observability 가중치 (2.2절 AEAC 와 같은 생각), (iv) hand repair 의 round-trip 일관성 검사 (outlier frame 제거).

**코드 / 라이선스**: 공개 링크 없음. N/A.

**한계 / 실패 사례**: 저자가 별도의 한계 절을 두지 않았다. 본문에서 읽히는 것: offline, frame 독립 IK 로 인한 최대 joint step 17 deg (filter 전), cross-arm clearance 실패 1/16, wrist 위치 오차 cm–dm 단위, 실제 로봇 평가는 정성적.

### 2.5 핵심 4편의 비교

| 항목 | SEW-Mimic | Tan et al. (AEAC) | ObjRetarget | Geometry-Preserving |
|---|---|---|---|---|
| 분류 | arXiv-only | arXiv-only | arXiv-only | arXiv-only |
| 대상 팔 | 7-DoF humanoid | 7-DoF humanoid × 2 | **6-DoF** RealMan × 2 + dexterous hand | 7-DoF × 2 + dexterous hand |
| 입력 | SEW keypoint + 손 방향 (MediaPipe / Quest) | XR SEW keypoint + controller pose | RGB-D video 1개 | monocular RGB video |
| 실시간 | 예 (0.587 ms median) | 예 (4.35 ms, 90 Hz) | 아니오 (offline) | 아니오 (offline) |
| EE pose 를 hard 로 추종 | 아니오 (방향만) | 예 (primary task) | soft (cost) | 아니오 (방향/상대 관계) |
| elbow 처리 | upper/lower arm 방향을 closed-form 으로 정렬 | null space 의 adaptive soft 항 | 운동 방향 기반 arm-plane soft 항 | bending 방향 + flexion cost |
| 보고된 EE 위치 정확도 | N/A | static $2.87\pm1.52$ mm (XR 입력) | MPJPE 0.088 m | wrist 변위 52.78–129.68 mm |
| bimanual 결합 | self-collision filter 만 | 없음 (독립) | scheduler 동기화 | 정규화 wrist 관계 cost |
| 코드 | 미공개 (예고) | MIT repo | 미확인 | 미확인 |

공통적으로 읽히는 점 (본 조사자의 평가):
1. 사람 팔 모양을 맞추는 항을 넣으면 EE 위치 정확도가 떨어진다는 trade-off 가 7-DoF 에서도 수치로 보고된다 (Tan: +9.8 mm, Geometry-Preserving: +12.99 mm, 3절 HL-IK: 1.85 → 4.58 mm).
2. 사람 팔이 펴질수록 elbow 방향 관측이 불안정하다는 점을 세 논문이 독립적으로 다루고, 모두 "관측 가능성에 따라 가중치를 줄인다" 는 같은 해법을 쓴다.
3. 단일 카메라 입력에서 mm 단위 EE 정확도를 보고한 논문은 이 4편 중에 없다.

---

---

## 3. Arm-configuration imitation, SEW angle, geometric / object-centric retargeting

> 이 절의 표기 규칙에 "PiPER 의 기구학 구조는 URDF 로 검증하지 않았다" 는 문장이 있다. 이는 이 절을 작성한 시점의 서술이다. 이후 `04_piper_official_facts.md` (K.5) 에서 공식 URDF 와 modified DH 로 구조를 확인했고, 그 결과를 5절과 6절에서 사용한다.

<!-- 03_retargeting.md : Human-to-robot motion retargeting survey, Part A (geometric / arm-configuration / SEW / object-centric) -->
<!-- 조사 기준일: 2026-11-25. 인용 태그는 03_retargeting.bib 의 BibTeX key 와 동일. -->

> **표기 규칙 (본 fragment 공통)**
> - "출처 범위"는 각 항목의 필드가 어디서 읽은 것인지(full text / abstract only / 메타데이터만)를 명시한다. full text 를 읽지 못한 필드는 추정하지 않고 **N/A** 로 적었다.
> - "(본 조사자의 평가)"로 표시한 문단은 논문 저자의 주장이 아니라 PiPER 6-DoF + 단일 RGB-D 설정에 대한 본 조사자의 기술적 판단이다.
> - PiPER 의 기구학 구조(연속 3축 평행/교차 여부, wrist offset 등)는 본 조사에서 URDF 로 검증하지 않았다. 따라서 "PiPER 가 closed-form 군에 속한다"는 식의 단정은 하지 않았고, 확인 절차만 적었다.
> - 벡터는 별도 언급이 없으면 robot base frame 기준 $\mathbb{R}^3$ [m], 각도는 [rad].

### Arm-configuration imitation (monocular / 6-DoF)

#### Xiang et al. IROS 2025 — 단일 RGB 카메라 기반 human arm configuration imitation [Xiang2025IROS]

- **서지**: Jindong Xiang, Zhijie Pan, Baichuan Wang, Ruiqi Xiang, Han Liu, Mengtang Li, "A Monocular Vision-based Robotic Arm Teleoperation Method for Human Arm Configuration Imitation," 2025 IEEE/RSJ Int. Conf. on Intelligent Robots and Systems (IROS), pp. 15517–15524, 2025. 소속(IROS 2025 프로그램 기준): Xiang J., Xiang R. — Sun Yat-Sen University; Pan, Wang, Li — Shenzhen Campus of Sun Yat-Sen University; Liu — The Hong Kong Polytechnic University. 세션 ThAT15.7 (11:00–11:05), keyword: Telerobotics and Teleoperation / Human Detection and Tracking / Imitation Learning.
- **분류**: peer-reviewed conference (IROS).
- **링크**: DOI https://doi.org/10.1109/IROS60139.2025.11246483 (Crossref 로 저자 6인 full name, 페이지, 발행일 2025-10-19 확인) · IEEE Xplore https://ieeexplore.ieee.org/document/11246483 · 프로그램 초록 https://ras.papercept.net/conferences/conferences/IROS25/program/IROS25_ContentListWeb_3.html · DBLP key `conf/iros/XiangPWXLL25`. arXiv/preprint: **찾지 못함**. project page: **찾지 못함**. GitHub: **찾지 못함**. 초록에 "Supplementary video is available" 이라고만 되어 있으며 공개 URL 은 확인하지 못함.
- **출처 범위**: **초록만 읽음** (papercept 프로그램 초록 = Semantic Scholar 초록과 동일 문구). IEEE Xplore 본문은 열람하지 못했다. Semantic Scholar 기준 referenceCount 19, 피인용 1건(arXiv:2610.16855)이며, 그 피인용 논문도 본 논문을 "monocular arm imitation [11]" 한 구절로만 언급해 기술적 설명은 없다. 아래에서 "초록"이라고 표시하지 않은 필드는 모두 N/A 이다.
- **문제 (초록)**: imitation 기반 teleoperation 에서, 단순한 시각 센서만으로 (i) end-effector 제어와 (ii) human-like arm joint configuration imitation 을 동시에, (iii) 다양한 로봇 팔 구조에 대해 빠르게 배치 가능한 형태로 제공하는 시스템이 없다는 점.
- **기존 방법의 한계 (초록에서 저자가 명시)**: 기존 방법은 "effective and quickly-deployable system that uses simple visual sensors to achieve end-effector control and human-like arm joint configuration imitation across various robotic arm structures" 가 부족하다. 비교 대상은 "traditional methods that overlook human pose" (즉 EE 만 추종하는 방식).
- **핵심 아이디어 (초록)**: 단일 RGB 카메라 + "advanced computer vision techniques" 로 human motion 을 획득하고, "kinematic mapping method" 로 사람 팔 → 로봇 팔로 전달. 생성된 로봇 motion 은 end-effector tracking 과 human-like joint configuration imitation 을 **동시에** 만족하며, "multiple offset links" 를 가진 구조를 포함해 다양한 구조에 적용 가능하다고 주장.
- **Architecture / pipeline / 모듈 I/O**: 초록 수준에서는 [RGB 영상 → human motion capture → kinematic mapping → robot motion] 의 2단 구조와 "filters", "communications" 의 존재만 확인됨(오차 원인으로 언급). 사용한 pose estimator 이름, 3D lifting 방법, mapping 의 수식, IK solver 종류, 필터 종류 — **모두 N/A (본문 미열람)**.
- **핵심 수식**: **N/A (본문 미열람)**. 추정하지 않음. (동일 제1저자/교신저자의 선행 논문 [Xiang2025FRSE] 의 수식은 바로 아래 항목에 따로 기록했다. IROS 논문이 그 방법을 그대로 쓰는지는 확인되지 않았다.)
- **학습 요소 / 데이터**: N/A. (초록에는 학습된 retargeting 모듈 언급이 없고 keyword 에 Imitation Learning 이 있으나, 이는 "imitation-based teleoperation" 을 가리키는 것으로 보이며 단정할 수 없음.)
- **Hardware**: 단일 RGB 카메라(초록). 로봇 기종, DoF, 실기/시뮬레이션 여부 — N/A. 다만 초록의 "delays caused by filters and communications" 및 "when the robot completes its motion" 표현은 실제 통신이 있는 실행 환경을 시사하나 기종은 확인 불가.
- **연산 시간 / rate / latency**: N/A (지연이 존재한다는 정성적 언급만 있음).
- **보고된 정확도 (초록)**: 동작 완료 시점에는 "no noticeable error". 동작 **중** 최대 position error **17.03 %** (무엇에 대한 백분율인지 — 이동 거리 대비인지 link 길이 대비인지 — 는 초록에 정의되어 있지 않음), 최대 orientation error **0.0925 rad**. 저자는 이를 필터와 통신 지연 때문으로 추정. arm-shape imitation 지표의 수치는 초록에 없음.
- **실험 (초록)**: (1) human pose 를 무시하는 전통적 방법 대비 로봇 팔 자세가 사람 configuration 과 더 가깝게 정렬됨, (2) EE tracking 및 arm shape imitation 성능 평가, (3) 특정 시나리오에서 arm configuration imitation 을 통한 능동적 obstacle avoidance 확인.
- **단일 RGB-D 카메라 적용성**: 입력이 단일 RGB 카메라이므로 단일 RGB-D 설정의 부분집합이다. RGB-D 를 쓰면 monocular depth ambiguity 를 metric depth 로 대체할 수 있으나, 논문이 depth 를 어떻게 다루는지는 N/A.
- **PiPER 6-DoF 에 필요한 변경 (본 조사자의 평가)**: 초록이 주장하는 바("EE tracking + configuration imitation, multiple offset links 포함")는 PiPER 와 같은 non-anthropomorphic 6-DoF 팔에 정확히 해당하는 문제 설정이다. 그러나 6-DoF 에서는 6D EE pose 가 주어지면 elbow 위치가 이산적인 IK branch 로만 선택 가능하므로, "동시에 만족"은 (a) branch 선택 수준의 imitation 이거나 (b) EE 오차를 허용하는 soft trade-off 중 하나일 수밖에 없다. 본문이 어느 쪽인지 확인이 필요하다(선행 논문 [Xiang2025FRSE] 는 FABRIK 계열 반복법으로 elbow 목표를 초기화에 반영하는 방식이므로 (a)에 가까운 "elbow-seeded IK" 일 가능성이 있으나 미확인). 본 프로젝트에 적용하려면 본문 입수 후 mapping 수식과 offset link 처리 방법을 확인해야 한다.
- **코드 / 라이선스**: 공개 코드 찾지 못함 / N/A.
- **한계 / 실패 사례**: 초록에서 확인되는 것은 동작 중 추종 오차(17.03 %, 0.0925 rad)와 그 원인 추정(필터·통신 지연)뿐. 그 외 N/A.

#### Xiang et al. FRSE 2024 — Xiang2025IROS 의 선행 논문 (improved FABRIK, full text 확인) [Xiang2025FRSE]

- **서지**: Jindong Xiang, Ruiqi Xiang, Jiangnan Wang, Baichuan Wang, Yongyin Ye, Xiyu Wang, Mengtang Li, "Vision-Based Non-anthropomorphic Robot Teleoperation Considering Human Arm Configuration," Proc. 2nd Int. Conf. on the Frontiers of Robotics and Software Engineering (FRSE 2024), Lecture Notes in Networks and Systems vol. 1271, Springer, pp. 343–353, 2025 (온라인 2025-03-08). 소속: School of Intelligent Systems Engineering, Shenzhen Campus of Sun Yat-Sen University.
- **분류**: peer-reviewed conference (Springer LNNS proceedings).
- **링크**: https://doi.org/10.1007/978-981-96-3013-4_33 · project page / GitHub: 없음(본문에 언급 없음).
- **출처 범위**: **full text 읽음** (SpringerLink HTML). 주의: 이 논문은 IROS 2025 논문과 제1저자·교신저자·주제가 같지만 **별개의 논문**이며, IROS 판이 같은 알고리즘을 쓰는지는 확인되지 않았다.
- **문제**: vision 기반 non-anthropomorphic robot teleoperation 이 EE 만 추종하고 elbow 등 나머지 joint configuration 을 직접 제어하지 못해, 복잡한 환경에서 로봇과 주변의 충돌 위험이 커진다.
- **기존 방법의 한계 (저자)**: (i) multi-camera motion capture 는 공간과 marker 가 필요. (ii) humanoid arm 용 joint-angle 변환 방식은 anthropomorphic robot 전용. (iii) RGB-D + OpenPose + IK (Tsitos, Dagioglou 등)는 EE pose 만 추종. (iv) Lopez et al. [Lopez2023TAICHI] 는 analytical IK(AIK) 의 여러 해 중 최적을 고르는 방식으로 human arm pose 를 모방하지만 "using AIK encounters challenges in some complex robot scenarios" — 즉 AIK 가 없는 구조로 일반화가 어렵다.
- **핵심 아이디어**: (1) 사람의 3D keypoint 를 7-DoF virtual humanoid manipulator 의 joint angle 로 바꾼 뒤 그 모델의 FK 로 로봇 좌표계의 **EE pose 목표와 elbow 위치 목표**를 얻는다. (2) revolute joint 용으로 확장한 FABRIK 에 "Set-Forward" 초기화 단계를 추가해, 반복을 시작하기 전에 로봇 체인을 사람의 hand→elbow, elbow→shoulder 방향에 맞춰 놓는다.
- **Pipeline / 모듈 I/O**:
  1. Human motion capture: 입력 = 단일 RGB 영상, 출력 = MediaPipe 의 33개 3D keypoint. 사용 점: 왼쪽 어깨 A(기준), 오른쪽 어깨 B, 오른쪽 팔꿈치 C, 오른쪽 손목 D, 검지 E, 새끼손가락 F.
  2. Data processing: 입력 = keypoint, 출력 = 사람 팔 7 joint angle(어깨·팔꿈치 4개는 기하적으로, 손 방향 3개는 회전행렬로부터) → virtual humanoid manipulator FK → 로봇 base frame 의 EE pose 목표 $P_d$ 와 elbow 목표 $P_{ed}$.
  3. IK solver (improved FABRIK): 입력 = $P_d$ (위치+자세), $P_{ed}$ (위치), 로봇 link 길이; 출력 = 각 joint 의 위치와 좌표축 → joint angle.
- **핵심 수식**:
  - 손 좌표계: $z=\overrightarrow{DE}\times\overrightarrow{DF}$, $x=\overrightarrow{DE}+\overrightarrow{DF}$, $y=z\times x$. 여기서 $\overrightarrow{DE},\overrightarrow{DF}\in\mathbb{R}^3$ [m] 는 손목→검지, 손목→새끼손가락 벡터이고 $x,y,z$ 는 정규화 전의 EE 좌표축 방향(무차원 방향 벡터로 사용).
  - Joint 분류: 회전축이 local $y$ 축인 **hinge joint**, 회전축이 local $z$ 축(link 방향)인 **pivot joint**. $P_i$ = $i$번째 joint, $p_i\in\mathbb{R}^3$ [m] = 그 위치, $(x_i,y_i,z_i)$ = 그 joint 의 단위 좌표축, $L_i$ [m] = $P_i$ 와 $P_{i+1}$ 사이 link 길이, $P_n$ = EE, $P_e$ = 로봇의 elbow 역할 중간 joint.
  - Set-Forward (EE→elbow 구간, hinge joint $P_i$, 직전(=$i+1$)도 hinge 인 경우): $y_i=y_{i+1}$, $z_i=\dfrac{\overrightarrow{P_{ed}P_{i+1}}}{\lVert\overrightarrow{P_{ed}P_{i+1}}\rVert}$, $p_i=p_{i+1}-z_iL_i$.
  - Set-Forward (직전이 pivot 인 경우): $z_i=z_{i+1}$, $p_i=p_{i+1}-z_iL_i$, $y_i=\dfrac{z_i\times\overrightarrow{P_iP_{ed}}}{\lVert z_i\times\overrightarrow{P_iP_{ed}}\rVert}$; 분모가 0 이면 $x_i,y_i,z_i$ 를 $i+1$ 의 축으로 그대로 둔다. elbow→base 구간은 elbow→shoulder 방향에 대해 같은 절차.
  - Backward 단계(base→EE): $p_1=p_0$; pivot $P_1$ 이면 $z_1=z_0$, $y_1=\dfrac{z_1\times\overrightarrow{P_1P_2'}}{\lVert z_1\times\overrightarrow{P_1P_2'}\rVert}$ ($P_2'$ = 직전 단계에서 구한 다음 hinge joint). 일반 hinge $P_i$: $y_i=y_{i-1}$, $x_i=\dfrac{y_i\times\overrightarrow{P_iP_j'}}{\lVert y_i\times\overrightarrow{P_iP_j'}\rVert}$. 일반 pivot $P_i$: $z_i=z_{i-1}$, $y_i=\dfrac{z_i\times\overrightarrow{P_iP_j'}}{\lVert z_i\times\overrightarrow{P_iP_j'}\rVert}$.
  - Forward 단계(EE→base): hinge $P_i$ 이고 직전이 pivot 이면 $z_i=z_{i+1}$, $p_i=p_{i+1}-z_iL_i$, $y_i=\dfrac{z_i\times(\overrightarrow{P_iP_k'})'}{\lVert z_i\times(\overrightarrow{P_iP_k'})'\rVert}$, 여기서 $(\cdot)'$ 는 평면 $\varphi$ (다음 hinge $P_k'$ 부터 그 뒤 pivot 까지 연속한 hinge 중심들의 투영을 포함하는 평면) 로의 투영.
  - 종료 조건: EE–목표 오차와 고정 base–재계산 base 오차가 모두 $10^{-3}$ "units" 미만(단위는 본문에 명시되지 않음).
- **학습 요소 / 데이터**: 없음 (MediaPipe 사전학습 모델만 사용).
- **Hardware**: 단일 monocular RGB 카메라. 로봇은 **Matlab 상의 가상 6-DoF non-anthropomorphic arm**(hinge 3개 + pivot 3개). 실기 실험 없음.
- **연산 시간 / rate / latency**: N/A (보고 없음).
- **보고된 정확도**: 정량 수치 없음. Fig. 5(자세 유사성 정성 비교: 사람 팔처럼 아래로 굽은 configuration 선택), Fig. 6(로봇 EE 궤적과 humanoid model EE 궤적의 겹침) 의 정성적 결과만 제시.
- **실기 실험**: 없음 (시뮬레이션만).
- **단일 RGB-D 적용성**: 그대로 적용 가능. RGB-D 로 바꾸면 MediaPipe 의 상대 depth 대신 metric 3D keypoint 를 넣을 수 있다. 본 논문 자체는 depth 미사용.
- **PiPER 6-DoF 에 필요한 변경 (본 조사자의 평가)**: (1) 대상이 처음부터 6-DoF non-anthropomorphic arm(hinge 3 + pivot 3)이므로 구조적으로 PiPER 와 가장 가까운 선행 사례다. (2) 다만 알고리즘이 "모든 link 가 joint 중심을 잇는 직선이고 축이 $y$ 또는 $z$" 인 이상화된 체인을 가정한다. PiPER 의 link offset 은 이 가정 밖이며, IROS 판 초록이 "multiple offset links" 를 강조한 것은 이 한계를 보완했음을 시사한다(미확인). (3) FABRIK 은 반복 수렴법이라 elbow 목표는 **초기화**에만 들어가고 수렴 후 elbow 위치는 보장되지 않는다. 6-DoF 에서는 결국 "elbow 목표에 가까운 IK branch 로 수렴"하는 효과가 된다. 정밀 조립에서는 수렴 허용오차 $10^{-3}$ 이 부족할 수 있으므로, FABRIK 결과를 seed 로 삼아 closed-form IK([Ostermeier2025EAIK]) 의 해 중 가장 가까운 것을 고르거나 Newton 보정을 붙이는 것이 안전하다. (4) joint limit, 자기충돌, 양팔 간 충돌 처리가 없다.
- **코드 / 라이선스**: 공개 코드 없음 / N/A.
- **한계 (저자)**: 시각 시스템의 noise 에 대한 disturbance rejection 미비(향후 과제), dexterous hand 미포함. (본 조사자 관찰) 정량 평가와 실기 검증이 없음.

#### TAICHI — RGB-D 한 대로 UR 계열 6-DoF 팔에 elbow 를 반영한 AIK branch 선택 [Lopez2023TAICHI]

- **서지**: Blanca Lopez, Adrian Prados, Luis Moreno, Ramon Barber, "TAICHI algorithm: Human-Like Arm Data Generation applied on Non-Anthropomorphic Robotic Manipulators for Demonstration," 2023 European Conference on Mobile Robots (ECMR), pp. 1–7, 2023. (UC3M)
- **분류**: peer-reviewed conference.
- **링크**: https://doi.org/10.1109/ECMR59166.2023.10256343 · GitHub https://github.com/AdrianPrados/TAICHI · project page: N/A.
- **출처 범위**: **초록(OpenAlex) + GitHub README**. 본문 미열람.
- **문제**: 가정 환경의 Learning from Demonstration 에서 단일 시각 센서만으로 사람 팔의 모든 key point 를 고려해 non-anthropomorphic arm 을 구동하는 시연 데이터 생성.
- **기존 방법의 한계 (저자)**: N/A (초록에는 "간단한 setup 이 필요하다"는 동기만 있음).
- **핵심 아이디어 (초록)**: 사람 팔의 key point 중 **end-effector 와 elbow** 를 사용해 non-anthropomorphic arm 에서 사람과 가장 가까운 configuration 을 찾는다. 단계: key point 검출·로봇으로 mapping → Gaussian filtering(센서 noise 저감) → 환경·자기충돌을 피하면서 사람 팔에 가장 가까운 configuration 을 찾는 최적화.
- **Pipeline / I/O (README)**: 입력 = RealSense D435i RGB-D + MediaPipe Pose/Hand (`brazoProf.py`) → 손목·팔꿈치 위치, 손목 자세 CSV. Gaussian filter. `UR3_Inverse_Kinematics.py` 가 UR3/UR5/UR10 의 analytical IK 로 **각 점마다 8개 해**(joint limit 고려)를 반환. `HumanLikeArm.m/.py` 가 `distanceMetric`(사람 elbow 와 로봇 joint 들 사이 거리), `distPosition`, `distOrientation`, `variationWrist`(직전 상태 대비 wrist 변화) 평가 함수로 해를 선택.
- **핵심 수식**: N/A (본문 미열람; README 에는 함수 이름만 있음).
- **학습 요소 / 데이터**: 없음 (MediaPipe 사전학습 모델). 목적은 imitation learning 용 데이터 생성.
- **Hardware**: 단일 RGB-D(RealSense D435i, README). 로봇: UC3M 의 ADAM 플랫폼(시뮬레이터 `adam_simulator`, MuJoCo) 및 UR 계열 팔(README). 실기 평가 여부의 세부는 N/A.
- **연산 시간 / rate / latency**: N/A. (README 상 데이터 취득 후 필터링·최적화를 수행하는 구조로, 온라인 teleoperation 인지 불명.)
- **보고된 정확도**: 초록은 "여러 속도의 다양한 동작으로 EE 와 joint 에서 원하는 결과를 재현함을 검증"이라고만 기술. 수치 N/A.
- **단일 RGB-D 적용성**: **단일 RGB-D 센서를 전제로 한 방법** (초록에 명시). 본 프로젝트의 센서 조건과 일치.
- **PiPER 6-DoF 에 필요한 변경 (본 조사자의 평가)**: 이 논문의 구조(= "6R 팔의 모든 analytical IK 해를 열거 → 사람 elbow 와의 거리 + wrist 연속성으로 branch 선택")는 PiPER 에 대한 가장 직접적인 설계 템플릿이다. 바꿔야 할 것: (1) UR 전용 AIK 를 PiPER 용 all-branch IK 로 교체 — [Ostermeier2025EAIK] 로 URDF 에서 자동 유도 가능한지 `hasKnownDecomposition()` 으로 먼저 확인. (2) offline 처리 → online 처리로 전환, Gaussian filter 를 causal filter 로 교체. (3) branch 전환 시 joint 불연속이 생기므로 hysteresis 또는 "전환은 clutch 중에만" 같은 규칙 필요. (4) README 상 왼팔만 지원 → 양팔 확장.
- **코드 / 라이선스**: 코드 공개(MATLAB + Python). 저장소 루트에서 LICENSE 파일을 찾지 못함(main/master 의 `LICENSE`, `LICENSE.md`, `LICENSE.txt` 모두 404) → **라이선스 불명**.
- **한계 (README)**: "At the moment, the algorithm only works for the left arm"; 오른팔은 가려야 정확한 데이터가 나온다.

#### Zhao et al. 2023 — dynamic equivalent point 기반 human–robot kinematics mapping [Zhao2023DEP]

- **서지**: Jing Zhao, Xin Wang, Biyun Xie, Ziqiang Zhang, "Human-robot kinematics mapping method based on dynamic equivalent points," Industrial Robot, vol. 50, no. 2, pp. 219–233, 2023 (온라인 2022-09-14).
- **분류**: peer-reviewed journal.
- **링크**: https://doi.org/10.1108/IR-02-2022-0056 · project page / GitHub: N/A.
- **출처 범위**: **구조화 초록만** (Semantic Scholar). 본문 미열람.
- **문제**: teleoperation 에서 follower 로봇 팔이 leader 사람 팔의 자세를 모방하면서 사람처럼 장애물을 회피하도록 하는 kinematics mapping.
- **기존 방법의 한계**: N/A.
- **핵심 아이디어 (초록)**: 사람 팔 운동 특성으로부터 정보를 추출하고 **equivalent point** 개념을 도입한다. equivalent point 하나를 정해 nonhuman-like 구조의 로봇 팔을 anthropomorphic arm 으로 "변환"하고, 이 점을 기준으로 두 팔이 닮도록 mapping 한다. 추가로 compensation coefficient 를 갖는 **augmented Jacobian** 으로 사람 elbow angle 과 로봇 elbow angle 의 유사도를 높인다. 장애물이 있으면 equivalent point 위치를 실시간으로 조정해 회피.
- **핵심 수식 / pipeline 세부 / 학습 요소**: N/A (학습 요소는 초록상 없음).
- **Hardware / rate**: "numerical simulations and physical prototype experiments" (초록). 기종·센서·rate N/A.
- **보고된 정확도 (초록)**: 장애물이 없는 환경에서 elbow angle 유사도는 **EE 정확도를 희생하고** 추가로 향상됨(수치 N/A).
- **단일 RGB-D 적용성**: 입력 센서 N/A. mapping 자체는 shoulder/elbow/wrist 3D 위치가 있으면 되므로 원리적으로는 적용 가능(본 조사자의 평가).
- **PiPER 6-DoF 에 필요한 변경 (본 조사자의 평가)**: "비인간형 구조에 가상의 elbow(equivalent point)를 정의한다"는 발상은 PiPER 에서 SEW 의 E 를 어디에 둘지(joint 3 축 위, 또는 link 2–3 접합부의 offset 을 포함한 점) 정하는 문제와 같다. 초록이 명시하듯 elbow 유사도와 EE 정확도는 trade-off 이므로, 정밀 조립에서는 EE 를 hard constraint 로 두고 elbow 는 branch 선택에만 쓰는 편이 맞다. augmented Jacobian 방식은 non-redundant 6-DoF 에서 7개 task 를 6개 joint 로 푸는 over-determined 문제가 된다는 점에 유의.
- **코드 / 라이선스**: N/A.
- **한계 (초록)**: elbow 유사도 향상이 EE 정확도 저하를 수반.

#### Yang et al. IROS 2024 — arm-plane normal 을 anthropomorphic criterion 으로 쓰는 실시간 최적화 [Yang2024IROS]

- **서지**: Zhelin Yang, Seongjin Bien, Simone Nertinger, Abdeldjallil Naceri, Sami Haddadin, "An Optimization-based Scheme for Real-time Transfer of Human Arm Motion to Robot Arm," IROS 2024, pp. 12220–12225. (TUM)
- **분류**: peer-reviewed conference.
- **링크**: https://doi.org/10.1109/IROS58592.2024.10802348 · 저자 그룹 페이지 https://sami-haddadin-et-al.github.io/webpage/project_manuscripts/yangbnnh24 (파일·영상 없음) · arXiv: 찾지 못함 · GitHub: N/A.
- **출처 범위**: **초록만**. 본문 미열람.
- **문제**: service humanoid 가 human-like motion 을 수행하도록 사람 팔 motion 을 실시간으로 로봇 팔에 retarget.
- **기존 방법의 한계**: N/A.
- **핵심 아이디어 (초록)**: optimization 기반 실시간 anthropomorphic retargeting framework. **SRS(spherical-rotational-spherical) 와 non-SRS 로봇 팔 모두**에 적용 가능한 generic 구조. anthropomorphic criterion 으로 **arm plane 의 normalized normal vector** 를 도입.
- **핵심 수식**: 본문 수식 N/A. 초록이 말하는 criterion 의 일반적 정의만 적으면, shoulder $S$, elbow $E$, wrist $W$ 에 대해 arm plane normal 은 $n=\dfrac{p_{SE}\times p_{EW}}{\lVert p_{SE}\times p_{EW}\rVert}$ ($p_{SE},p_{EW}\in\mathbb{R}^3$ [m], $n$ 무차원 단위벡터) 형태이다. **부호 규약과 cost 형태는 논문에서 확인하지 못했으므로 이 식은 본 조사자의 표기**다. (피인용 논문 arXiv:2610.16855 는 이 방법을 "arm-plane-normal matching — anthropomorphic posture 를 단위 방향으로 표현"이라고 요약한다.)
- **학습 요소**: 없음(초록상 최적화 기반).
- **Hardware**: "a service humanoid robot" (기종 N/A). 입력 장치 N/A.
- **rate / latency**: "real-time" 이라고만 기술, 수치 N/A.
- **보고된 정확도 (초록)**: static·dynamic 평가, 통계 분석으로 "강한 anthropomorphic feature 유지 + 정확한 wrist pose tracking". 수치 N/A.
- **단일 RGB-D 적용성**: criterion 이 S/E/W 3점만 필요하므로 RGB-D skeleton 으로 계산 가능(본 조사자의 평가). 단, 팔이 거의 펴지면 $p_{SE}\times p_{EW}\to 0$ 이라 normal 이 noise 에 민감하다.
- **PiPER 6-DoF 에 필요한 변경 (본 조사자의 평가)**: arm-plane normal 은 swivel angle 과 동치인 1-DoF 정보(S–W 축 둘레 회전)다. 7-DoF 에서는 이를 soft cost 로 넣어 null space 를 정하지만, PiPER 에서는 (a) IK branch 별로 로봇 arm-plane normal $n_r^{(k)}$ 를 계산해 $\arg\max_k\, n_h^\top n_r^{(k)}$ 로 **branch selector** 로 쓰거나, (b) EE orientation 의 일부 축을 완화(5-DoF task)한 경우에만 연속 cost 로 쓸 수 있다. "non-SRS 지원"이 offset 을 가진 PiPER 에 유리한 점이지만 세부는 본문 확인 필요.
- **코드 / 라이선스**: N/A.
- **한계**: N/A.

#### Li et al. Mechatronics 2023 — REMTC (posture constraint 가 있는 explicit mapping) [Li2023REMTC]

- **서지**: Shengjie Li, Jin Wang, Haiyun Zhang, Jianhui Fu, Guodong Lu, Jianhui Chen, Pei Yuan, "A real-time explicit mapping and teleoperation control method for humanoid robots with posture constraints," Mechatronics, vol. 90, 102937, 2023 (2023-04).
- **분류**: peer-reviewed journal.
- **링크**: https://doi.org/10.1016/j.mechatronics.2022.102937 · project page / GitHub: N/A.
- **출처 범위**: **서지 메타데이터(Crossref) + 도서관 catalogue 의 단편적 초록(검색 결과 요약을 통한 2차 확인)**. 초록 원문과 본문 모두 직접 읽지 못함 → 아래 내용은 **신뢰도 낮음**.
- **문제 / 핵심 아이디어 (catalogue 단편)**: 사람–로봇 자세의 잘못된 대응을 막는 posture mapping 단계 추가; posture constraint 를 포함한 **7-DOF SRS** 로봇의 kinematics 해 유도; workspace 손실을 줄이도록 "structure transformation" 방법 수정; real-time explicit mapping and teleoperation control (REMTC) 로 실시간성을 유지하면서 정확도 향상. keyword: human-like motion, inverse kinematics, structure transformation, posture constraints, teleoperation.
- **기존 방법의 한계 / 수식 / 학습 요소 / hardware / rate / 정확도 / 실기 실험 세부 / 코드 / 한계**: **N/A** ("real-time performance, accuracy, reliability 를 검증하는 실험이 있다"는 수준만 확인).
- **단일 RGB-D 적용성**: N/A.
- **PiPER 6-DoF 에 필요한 변경 (본 조사자의 평가)**: 대상이 7-DOF SRS humanoid arm 의 explicit(closed-form) 해이므로 PiPER 에 직접 이식할 수 없다. 참고 가치는 "explicit mapping + posture constraint" 라는 구조 — 즉 최적화 없이 closed-form 으로 자세 제약을 반영 — 이며, PiPER 에서는 closed-form all-branch IK + branch 규칙으로 대응된다. 본문 확인 전에는 설계 근거로 인용하지 말 것.

#### HL-IK — 학습된 elbow prior 를 LM IK 의 residual 로 주입 [Chen2025HLIK]

- **서지**: Bingjie Chen, Zihan Wang, Zhe Han, Guoping Pan, Yi Cheng, Chenxi Han, Houde Liu, "HL-IK: A Lightweight Implementation of Human-Like Inverse Kinematics in Humanoid Arms," arXiv:2509.20263 (v1 2025-09-24, v3 2026-02-20). 주의: arXiv listing 메타데이터에는 저자가 6인(Chenxi Han 없음)으로 나오고, v3 HTML 본문에는 7인으로 표기되어 있다.
- **분류**: arXiv-only (게재 venue 확인되지 않음).
- **링크**: https://arxiv.org/abs/2509.20263 · project page / GitHub: 본문에서 확인되지 않음(N/A).
- **출처 범위**: **full text (arXiv HTML v3)**.
- **문제**: redundant humanoid arm 의 IK 가 EE 추종만 강조해, 기구학적으로 유효하지만 사람 같지 않은 configuration 을 낸다. runtime 에 full-body sensing 없이(EE target 만으로) human-like configuration 을 얻고자 함.
- **기존 방법의 한계 (저자)**: (i) 외부 카메라로 사람 keypoint 를 잡아 로봇 joint 에 정렬하는 방법은 추가 perception 입력이 필요하고 EE tracking 을 1차 제약으로 두지 않아 "strict IK" 가 아니다. (ii) swivel-angle parameterization, 생리학적 criterion 같은 hand-tuned heuristic 은 사람·작업 간 일반화가 약하다.
- **핵심 아이디어**: 사람 팔을 shoulder–elbow–wrist–fingertip 4점 3분절 체인으로 보고, EE pose 가 고정되면 지배적 redundancy 는 S–W 축 둘레의 elbow swivel 이라는 점에 착안. 대규모 human motion 을 로봇에 retarget 한 데이터로 **다음 step 의 elbow pose 를 예측하는 네트워크(FiSTA)** 를 학습하고, 그 예측을 Levenberg–Marquardt IK 의 작은 residual 로 넣는다.
- **Pipeline / 모듈 I/O**:
  1. 데이터 수집: AMASS(SMPL) → 로봇 shape parameter $\beta'$ 를 gradient 기반으로 fitting → frame 별 retarget → URDF FK 로 shoulder frame 기준 elbow·EE pose 추출.
  2. FiSTA: 입력 = 과거 $T$ frame 의 (EE 7D pose, elbow 7D pose) = $14T$ 차원 + 다음 step EE target 7D; 출력 = 다음 step elbow pose 7D (위치 3 [m] + unit quaternion 4). GRU temporal encoder, 최근 frame 의 EE/elbow 2-token self-attention, EE target 으로 FiLM modulation, MLP head.
  3. Elbow-aligned IK: 입력 = EE target, 예측 elbow pose, $q_{t-1}$; 출력 = $q_t$.
- **핵심 수식**:
  - ${}^{S_j}\mathbf{T}_{E_j}=({}^{W}\mathbf{T}_{S_j})^{-1}\,{}^{W}\mathbf{T}_{E_j}$, ${}^{S_j}\mathbf{T}_{H_j}=({}^{W}\mathbf{T}_{S_j})^{-1}\,{}^{W}\mathbf{T}_{H_j}$. ${}^{A}\mathbf{T}_{B}\in SE(3)$ 는 frame $B$ 좌표를 frame $A$ 로 옮기는 변환, $W$ = world, $S_j,E_j,H_j$ = 팔 $j\in\{\text{left},\text{right}\}$ 의 shoulder, elbow, hand(EE) frame.
  - $\boldsymbol{c}_{ee}(\boldsymbol{q})=\mathbf{W}_{ee}^{1/2}\log\!\big((\mathbf{T}_{base}^{tar_{ee}})^{-1}\mathbf{T}_{base}^{ee}(\boldsymbol{q})\big)\in\mathbb{R}^6$
  - $\boldsymbol{c}_{elbow}(\boldsymbol{q})=\mathbf{W}_{elbow}^{1/2}\log\!\big((\mathbf{T}_{base}^{tar_{el}})^{-1}\mathbf{T}_{base}^{el}(\boldsymbol{q})\big)\in\mathbb{R}^6$
  - $\boldsymbol{c}_{smooth}(\boldsymbol{q})=\mathbf{W}_{smooth}^{1/2}(\boldsymbol{q}_t-\boldsymbol{q}_{t-1})\in\mathbb{R}^d$
  - $\boldsymbol{c}=[\boldsymbol{c}_{ee};\boldsymbol{c}_{elbow};\boldsymbol{c}_{smooth}]$, $\mathbf{J}=\partial\boldsymbol{c}/\partial\boldsymbol{q}$, $\boldsymbol{q}_n=\boldsymbol{q}_{n-1}-(\mathbf{J}^\top\mathbf{J}+\lambda\mathbf{I})^{-1}\mathbf{J}^\top\boldsymbol{c}(\boldsymbol{q}_{n-1})$.
  - 변수: $\boldsymbol{q}\in\mathbb{R}^d$ [rad] joint 구성($d$ = joint 수), $\mathbf{T}_{base}^{tar_{ee}},\mathbf{T}_{base}^{tar_{el}}\in SE(3)$ = base frame 의 EE·elbow 목표, $\mathbf{T}_{base}^{ee}(\boldsymbol{q}),\mathbf{T}_{base}^{el}(\boldsymbol{q})$ = FK, $\log:SE(3)\to\mathbb{R}^6$ = twist 좌표(병진 [m] 3 + 회전 [rad] 3), $\mathbf{W}_{(\cdot)}$ = 가중 행렬, $\lambda$ = LM damping(무차원), $n$ = 반복 index.
  - 사용 가중치: $\mathbf{W}_{ee}=\mathrm{diag}(50\mathbf{I}_3,40\mathbf{I}_3)$, $\mathbf{W}_{elbow}=\mathrm{diag}(20\mathbf{I}_3,5\mathbf{I}_3)$, $\mathbf{W}_{smooth}=0.35\mathbf{I}_d$ (앞 블록 = 병진, 뒤 블록 = 회전).
- **학습 요소 / 데이터**: FiSTA. 학습 데이터 = AMASS 의 ACCAD(252 궤적), CMU(2079), SFU(44) 를 로봇에 retarget 한 EE–elbow 쌍. history 길이 $L=5$ 가 최적. 전체 데이터 학습 1시간 50분(RTX 4090). 검증 MSE $1.781\times10^{-3}\pm0.014\times10^{-3}$ (ACCAD). ablation: spatial attention 제거 +4.5 %, temporal 제거 +2.3 %, FiLM 제거 +6.0 % loss 증가.
- **Hardware**: 시뮬레이션 평가 로봇의 기종명은 본 조사에서 본문에서 확인하지 못함(N/A). 실기: "시뮬레이션 플랫폼과 크게 다른" wheeled mobile manipulator 의 상지, 입력 = Meta VR headset 의 EE target (추가 sensing 없음).
- **연산 시간**: RTX 4070 에서 한 팔 기준 FiSTA(seq=5) preprocess $2.87\pm0.33$ ms + IK $4.22\pm0.56$ ms = **7.08 ms/step** (Jacobian 기반 numerical IK 5.08 ms 대비 +2.00 ms) → 약 141.2 Hz.
- **보고된 정확도** (BMLhandball 649 궤적, 183,806 step; baseline = swivel-angle 기반 IK): arm keypoint position error $5.944\times10^{-2}$ m vs $8.571\times10^{-2}$ m (−30.6 %); line angle error $0.3565$ rad vs $0.5515$ rad (−35.4 %); **EE position error $4.575\times10^{-3}$ m vs $1.847\times10^{-3}$ m (악화, +2.728 mm)**; EE orientation error $8.110\times10^{-4}$ rad vs $4.621\times10^{-4}$ rad (악화). 어려운 상위 20 % 궤적에서는 keypoint/angle error −42.2 % / −47.4 %.
- **실기 실험**: 왼팔 HL-IK vs 오른팔 Jacobian 기반 IK 의 **정성 비교**만(Fig. 9). elbow 가 높을수록 차이가 두드러진다고 기술.
- **단일 RGB-D 적용성**: 이 방법은 "elbow 를 관측하지 않아도 되는" 설계다. 단일 RGB-D 로 elbow 가 관측되는 본 프로젝트에서는 예측 elbow 대신 **관측 elbow** 를 같은 residual 에 넣으면 되고, occlusion 구간에서만 prior 로 대체하는 hybrid 가 자연스럽다(본 조사자의 평가).
- **PiPER 6-DoF 에 필요한 변경 (본 조사자의 평가)**: (1) elbow residual 은 6-DoF 에서 EE residual 과 **직접 경쟁**한다. 7-DoF humanoid arm 에서도 EE 위치 오차가 1.8 mm → 4.6 mm 로 커졌으므로(Table II), non-redundant PiPER 에서는 더 커질 것으로 예상된다. 정밀 조립에는 $\mathbf{W}_{elbow}$ 를 작업 phase 에 따라 0 으로 줄이는 gain scheduling, 또는 elbow 를 branch 선택에만 쓰는 구조가 필요하다. (2) $\mathbf{c}_{elbow}$ 의 회전 3성분은 PiPER 에서 의미가 약하므로 위치(또는 S–W 축에 수직인 방향 성분)만 남긴다. (3) 학습 데이터는 로봇별로 AMASS retarget 을 다시 해야 하는데, PiPER 는 humanoid 가 아니라 SMPL shape fitting 절차를 그대로 쓸 수 없다. (4) LM 은 국소해이므로 branch 전환을 스스로 하지 못한다 — 초기 branch 를 closed-form IK 로 정해 줘야 한다.
- **코드 / 라이선스**: 공개 여부 본문에서 확인되지 않음 / N/A.
- **한계 (저자)**: elbow alignment 만 사용 — shoulder shrug, torso 보상, 습관적 wrist 자세 등은 반영 못 함; 복잡한 상지 협응 작업에서 주관적 선호와 불일치 가능; collision·task constraint 통합은 향후 과제.

#### Shi et al. Biomimetics 2026 — stereographic SEW angle 을 예측해 differential IK null space 에 주입 [Shi2026HybridIK]

- **서지**: Yapeng Shi, Zhen Chen, Ivan Mokiets, Songhao Piao, Teng Zhang, Lianzhao Zhang, "A Hybrid Inverse Kinematics Framework for Biomimetic Redundancy Resolution in 7-DoF Humanoid Arms," Biomimetics, vol. 11, no. 6, art. 408, 2026 (2026-06-09).
- **분류**: peer-reviewed journal (MDPI, open access).
- **링크**: https://doi.org/10.3390/biomimetics11060408 · PMC: PMC13296688 · project page / GitHub: N/A.
- **출처 범위**: **초록만** (OpenAlex). MDPI·PMC 본문은 자동 접근이 차단되어 읽지 못함.
- **문제**: 7-DoF humanoid arm 의 kinematic redundancy 를 풀어 자연스러운 human-like motion 을 생성.
- **기존 방법의 한계**: N/A (초록에는 "static fixed-parameter strategies" 가 비교 대상으로 등장).
- **핵심 아이디어 (초록)**: pose-dependent redundancy parameter 를 학습해 differential IK 에 통합하는 hybrid IK. redundancy parameter 로 **stereographic SEW angle** [Elias2024SEW] 을 채택 — algorithmic singularity 가 한 방향 half-line 이 되어 reachable workspace 밖으로 돌릴 수 있기 때문. anthropomorphic wearable exoskeleton 으로 humanoid arm 을 teleoperate 해 얻은 데이터로 "EE pose → operator-specific SEW angle" 을 lightweight neural network 가 학습. 예측 SEW angle 을 1차 tracking task 의 **null space 내 dynamic secondary objective** 로 사용.
- **핵심 수식**: 본문 수식 N/A. (stereographic SEW 의 정의식은 [Elias2024SEW] 항목 참조.)
- **학습 요소 / 데이터**: lightweight NN (구조 N/A). 데이터 = exoskeleton teleoperation 으로 수집한 operator-specific 자세 데이터(규모 N/A).
- **Hardware**: 7-DoF humanoid arm + anthropomorphic wearable exoskeleton (기종 N/A).
- **연산 시간 (초록)**: inference latency **0.44 ms**.
- **보고된 정확도 (초록)**: static fixed-parameter 전략 평균 대비 Joint Configuration Quality Index(CQI) +22.5 %, energy cost −11.3 %. EE tracking 오차 수치는 초록에 없음("preserving end-effector tracking accuracy").
- **실기 실험 (초록)**: 시뮬레이션과 실기 실험 모두 수행.
- **단일 RGB-D 적용성**: 입력은 EE pose 뿐이므로 센서 독립적. 본 프로젝트에서는 SEW angle 을 예측하지 않고 카메라에서 직접 계산할 수 있다(본 조사자의 평가).
- **PiPER 6-DoF 에 필요한 변경 (본 조사자의 평가)**: null-space projection 은 6-DoF + 6D task 에서는 null space 가 (비특이 구성에서) 0 차원이라 성립하지 않는다. 가져올 수 있는 것은 (1) SEW angle 의 정의로 conventional 대신 stereographic 을 쓰라는 근거, (2) "EE pose → 선호 SEW" mapping 을 branch 선택의 prior 로 쓰는 발상(사람 elbow 가 가려졌을 때). task 를 5-DoF 로 완화하면 1차원 null space 가 생겨 같은 구조를 쓸 수 있다.
- **코드 / 라이선스**: N/A (논문 자체는 MDPI open access).
- **한계**: N/A.

#### Zhou et al. T-Mech 2026 — pose-tracking teleoperation 의 singularity-avoidant mapping (DoF lock / joint 추가) [Zhou2026SingAvoid]

- **서지**: Jianshu Zhou, Boyuan Liang, Junda Huang, Hanyu Zhang, Ian Zhang, Yixiao Wang, Pieter Abbeel, Masayoshi Tomizuka, "Singularity-Avoidant Motion Mappings for Pose-Tracking Teleoperation With Operational Jacobian Analysis," IEEE/ASME Transactions on Mechatronics, 2026 (Crossref 기준 pp. 1–11, volume/issue 미부여 = early access 로 보임).
- **분류**: peer-reviewed journal.
- **링크**: https://doi.org/10.1109/TMECH.2026.3682948 · 연구실 페이지 https://msc.berkeley.edu/research/mechatronics/teleop.html · 동일 제목의 arXiv 판: 찾지 못함. 저자가 겹치는 관련 preprint arXiv:2502.09960 ("Global-Local Interface for On-Demand Teleoperation", 현재 판 제목)은 G-L interface 하드웨어 논문으로 **별개 논문**이다(검색 결과에 따르면 그 v2 제목에 "Singularity-Avoiding Motion Mapping" 이 포함되어 있었으나 현재 판 초록에는 해당 내용이 없음).
- **출처 범위**: **초록만** (OpenAlex 게재판 초록 + Berkeley MSC 페이지 초록).
- **문제**: operator 의 6-DoF hand pose 를 IK 로 로봇 EE 에 mapping 하는 pose-tracking teleoperation 에서, 로봇 측 singularity 때문에 orientation mapping 이 비직관적이 된다. 특히 **Pieper 구조**(spherical wrist 계열) 팔에서 심하다.
- **기존 방법의 한계 (저자)**: "conventional motion mapping based on inverse kinematics" 가 singularity 근처에서 불안정·비직관적.
- **핵심 아이디어 (초록)**: 선택적으로 적용하는 두 가지 singularity-avoidant mapping — (A) **로봇 팔의 DoF 하나를 lock** 해 wrist singularity 를 회피, (B) **joint 를 추가**하되 EE 의 6 DoF 는 모두 보존. 그리고 pose-tracking teleoperation 하에서 joint motion 의 smoothness 를 형식적으로 분석하는 **operational Jacobian** 개념 도입.
- **핵심 수식**: N/A (operational Jacobian 의 정의식은 본문 미열람으로 기록하지 않음).
- **학습 요소**: 없음(초록상).
- **Hardware (초록)**: lightweight arm 위의 global–local interface, collaborative arm, industrial arm, 그리고 humanoid 의 VR 기반 bimanual teleoperation. 기종명 N/A.
- **rate / 정확도**: N/A (정성적으로 "smooth and stable singularity-avoidant teleoperation", conventional IK mapping 대비 dexterity·robustness 개선).
- **단일 RGB-D 적용성**: 입력은 6-DoF hand pose 이므로 RGB-D hand/wrist pose 추정으로 대체 가능. 카메라 기반 orientation 은 noise 가 크므로 singularity 근처의 증폭 문제가 더 심각해진다 — 이 논문의 문제의식이 그대로 적용된다(본 조사자의 평가).
- **PiPER 6-DoF 에 필요한 변경 (본 조사자의 평가)**: 본 조사 범위에서 **6-DoF non-redundant 팔의 pose-tracking 문제를 직접 다루는 가장 관련 높은 저널 논문**이다. 전략 (A) "DoF 하나를 lock" 은 사실상 **5-DoF task relaxation** 이며, PiPER 의 parallel gripper 는 approach 축 둘레 회전(roll)이 많은 작업에서 덜 중요하므로 lock 대상을 고르기 쉽다. lock 으로 생긴 1 자유도는 elbow/swivel 모방에 쓸 수 있다 — 즉 "6D pose 를 주면 elbow 를 못 고른다"는 본 프로젝트의 핵심 제약을 푸는 한 가지 길이다. 다만 정밀 조립의 삽입 단계에서는 6D 전체가 필요하므로 phase 별 전환 로직이 필요하다. 본문에서 lock 대상 joint 선택 규칙과 operational Jacobian 정의를 확인해야 한다.
- **코드 / 라이선스**: N/A.
- **한계**: N/A.

#### Parfaite et al. RAAD 2024 — MediaPipe + Trac-IK 의 저비용 monocular teleoperation (Kinova Jaco 6-DoF) [Parfaite2024RAAD]

- **서지**: Bernard Parfaite, Luka Petrović, Vlaho-Josip Štironja, Ivan Marković, Ivan Petrović, "Cost-Effective Robot Arm Teleoperation Via Human Pose Tracking with Monocular Camera," Advances in Service and Industrial Robotics (RAAD 2024), Mechanisms and Machine Science vol. 157, Springer, pp. 65–73, 2024. (Univ. of Zagreb FER; Université Paul Sabatier)
- **분류**: peer-reviewed conference (Springer proceedings).
- **링크**: https://doi.org/10.1007/978-3-031-59257-7_7 · project page / GitHub: N/A.
- **출처 범위**: **full text**.
- **문제**: 직관적이면서 특수 센서·장비가 필요 없는 teleoperation.
- **기존 방법의 한계 (저자)**: 기존 방식은 비직관적이거나 특수 장비가 필요; RGB-D full-body pose 기반 방법은 depth sensor 가 필요해 노트북·모바일에서 바로 쓸 수 없다.
- **핵심 아이디어**: 노트북 웹캠 한 대 + MediaPipe(BlazePose, 33 landmark) + hand gesture classifier 로 **손목의 상대 변위만** 로봇 EE 로 전달. 상대 변위만 쓰므로 camera–robot calibration 이 필요 없고 사람이 움직여도 된다.
- **Pipeline / I/O**: RGB image (ROS topic) → MediaPipe Pose → hip 중심 원점의 왼손목(landmark 16) 3D 위치 $\mathbf{p}_B^H$ + gesture(open/closed; FC 3층×50 뉴런 classifier) → EE 목표 위치 → Trac-IK → joint 변위로부터 균일 joint-space velocity → ROS PID velocity controller. 양손을 모으면 teleoperation 활성화.
- **핵심 수식**: $\mathbf{p}_R^{EE}(t_k)=\mathbf{p}_R^{EE}(t_{k-1})+\alpha\big(\mathbf{p}_B^H(t_k)-\mathbf{p}_B^H(t_{k-1})\big)$. $\mathbf{p}_R^{EE}\in\mathbb{R}^3$ [m] = robot base frame 의 EE 목표 위치, $\mathbf{p}_B^H\in\mathbb{R}^3$ [m] = body frame(hip 중심)의 손목 위치, $\alpha$ = scaling factor(무차원), $t_k$ = $k$번째 반복 시각 [s].
- **학습 요소**: 없음 (사전학습 MediaPipe).
- **Hardware**: 웹캠, 일반 노트북 CPU, **Kinova Jaco 6-DoF**, Gazebo + 실기.
- **연산 시간 / latency**: 사람 손 약 0.3 m 이동 후 로봇 동작 완료까지 **약 1.2 s** (안전을 위해 로봇 속도를 의도적으로 제한). 처리 rate N/A.
- **보고된 정확도**: 정량 오차 없음. 왼손목 visibility > 0.9 일 때만 명령 계산. 병 집어 옮기기 5회 연속 성공, 테이블→선반 이동 성공.
- **단일 RGB-D 적용성**: 가능. 저자가 직접 보고한 실패 요인이 monocular depth 부정확이므로(depth 축 이동을 ±0.1 m 로 제한) RGB-D 가 직접적인 해결책이다.
- **PiPER 6-DoF 에 필요한 변경 (본 조사자의 평가)**: 6-DoF 팔에 대한 "EE 위치만, 자세·elbow 무시" baseline 으로 유용하다. PiPER 로 옮길 때 (1) orientation 추종 추가(손 keypoint 로 손목 frame 구성), (2) Trac-IK 는 단일 해만 주므로 elbow branch 가 제어되지 않음 → all-branch IK 로 교체, (3) 1.2 s 지연은 정밀 조립에 부적합하므로 velocity PID 대신 joint-position streaming 과 저지연 필터 필요.
- **코드 / 라이선스**: N/A.
- **한계 (저자)**: BlazePose depth 추정 부정확; 조명 불량 시 closed palm 을 thumbs-up 으로 오분류해 gripper 동작 누락; 손바닥이 카메라를 향하고 2 m 이내일 때 gesture 인식이 양호.

#### Chasi-Pesantez et al. Robotics 2026 — monocular 2D keypoint → KUKA A1–A3 direct joint-angle mapping [ChasiPesantez2026Retrofit]

- **서지**: Paúl A. Chasi-Pesantez, Eduardo J. Astudillo-Flores, Valeria A. Dueñas-López, Jorge O. Ordoñez-Ordoñez, Eldad Holdengreber, Luis Fernando Guerrero-Vásquez, "Retrofitting a Legacy Industrial Robot Through Monocular Computer Vision-Based Human-Arm Posture Tracking and 3-DoF Robot-Axis Control (A1–A3)," Robotics, vol. 15, no. 4, art. 82, 2026 (2026-04-21).
- **분류**: peer-reviewed journal (MDPI, open access).
- **링크**: https://doi.org/10.3390/robotics15040082 · GitHub: N/A.
- **출처 범위**: **초록만** (OpenAlex). 본문은 자동 접근 차단으로 미열람.
- **문제 (초록)**: legacy 산업용 로봇을 저비용으로 retrofit — RGB 웹캠 한 대와 monocular 2D keypoint tracking 으로 사람 팔 posture angle $\theta^{(h)}$ 를 추정하고 로봇 축 joint target $q_{cmd}^{(r)}$ (A1–A3) 로 mapping. wrist orientation (A4–A6) 은 **고정**.
- **핵심 아이디어**: full 6-DoF manipulation 이 목표가 아니라, monocular 2D posture-to-axis mapping 이 coarse placement 와 저속 시연에 어디까지 신뢰성 있게 쓰일 수 있는지의 **실험적 특성화**.
- **핵심 수식**: N/A (초록의 기호만: $\theta^{(h)}$ [rad 또는 deg] = 사람 팔 posture angle, $q_{cmd}^{(r)}$ = 로봇 축 명령, $\theta_{ref}^{(h)}$ = goniometer 기준각).
- **학습 요소**: N/A (2D keypoint tracker 의 종류는 초록에 없음).
- **Hardware**: RGB 웹캠, **KUKA KR5-2 ARC HW**, 접근 제한된 fenced cell + 비상정지. collaborative operation 은 주장하지 않음.
- **연산 시간 (초록)**: end-to-end latency **185.44 ms**, effective loop frequency **5.39 Hz**.
- **보고된 정확도 (초록)**: goniometer 기준으로 축별 평가 — A2–A3 는 시험 범위 내 오차가 작고, **A1 은 monocular yaw/depth ambiguity 와 occlusion 때문에 오차가 큼**(수치는 초록에 없음). 여러 joint 를 동시에 움직이면 성능이 눈에 띄게 저하(특히 A2, A3).
- **단일 RGB-D 적용성**: 저자가 직접 완화책으로 "improved viewpoints, multi-view/depth sensing, stricter dropout handling" 을 제시 → RGB-D 는 A1(yaw) ambiguity 에 대한 직접적 개선책.
- **PiPER 6-DoF 에 필요한 변경 (본 조사자의 평가)**: direct joint-angle mapping(사람 어깨 yaw → J1, 어깨 pitch → J2, 팔꿈치 굽힘 → J3)은 elbow 형상이 **구성상 자동으로** 모방된다는 장점이 있으나 EE pose 정확도가 link 길이 비율과 각도 추정 오차에 그대로 좌우된다. PiPER 에서 쓰려면 "앞 3축은 joint mapping 으로 대략적 자세, EE 는 별도 6D IK 로 보정"하는 2단 구조, 또는 clutch 를 누르는 동안의 coarse positioning 모드로만 쓰는 것이 현실적이다. 5.39 Hz 는 조립용으로는 너무 느리다.
- **코드 / 라이선스**: N/A.
- **한계 (초록)**: A1 오차, 다관절 동시 운동 시 성능 저하, 저속 온라인 동작 범위로 한정.

#### RMG — 6-DoF 팔에서 human elbow 궤적으로 IK 다중해를 고르는 mapping [Li2025RMG]

- **서지**: Jiansheng Li, Haotian Song, Jinni Zhou, Qiang Nie, Yi Cai, "RMG: Real-Time Expressive Motion Generation with Self-collision Avoidance for 6-DOF Companion Robotic Arms," arXiv:2503.09959, 2025-03-13.
- **분류**: arXiv-only.
- **링크**: https://arxiv.org/abs/2503.09959 · GitHub: N/A.
- **출처 범위**: **full text (arXiv HTML)** 중 mapping 관련 절(§III–IV)과 결론을 읽음.
- **문제**: 6-DoF companion arm 의 expressive motion 생성(teleoperation 이 아니라 dance motion 기반 데이터셋 구축 + diffusion 생성).
- **본 조사와 관련된 부분 — mapping 알고리즘**: 사람 wrist 궤적 $t_{wrist}$ 를 scale 해 로봇의 Point C(J1–J3 가 결정하는 점)의 목표 $t_C$ 로 삼고, 해석적 IK 로 가능한 $(\theta_1,\theta_2,\theta_3)$ 를 모두 구한 뒤, **사람 elbow 궤적을 기준으로 다중해를 해소**한다:
  $\theta_1^*,\theta_2^*,\theta_3^*=\arg\min_{\theta_1,\theta_2,\theta_3}\big|t_B-scale\cdot t_{elbow}\big|\quad\text{s.t.}\quad t_C=scale\cdot t_{wrist}$.
  $t_B\in\mathbb{R}^3$ [m] = 로봇 Point B(elbow 대응점)의 FK 위치, $t_{elbow},t_{wrist}\in\mathbb{R}^3$ [m] = SMPL 의 elbow(점 18/19)·wrist(점 20/21) 위치(원점 = SMPL 점 3), $scale$ = 무차원 축척, $\theta_i$ [rad] = joint $i$ 각도. 손목 3축은 $\theta_4=-(\theta_2+\theta_3)$, $\theta_5=-\theta_1$ 로 EE 가 대체로 전방을 향하게 하고 머리 방향을 모방.
- **학습 요소**: iDDPM 기반 생성 모델(본 조사 주제와 무관). 데이터: Popdancet(12,819 s, 60 FPS, SMPL).
- **Hardware**: **myCobot 280** (6-DoF, reach 280 mm).
- **연산 시간**: 생성 0.5 s 미만(생성 모델 포함). mapping 단독 시간 N/A.
- **정확도**: FID/DTW 로 $t_C$ vs $t_{wrist}$, $t_B$ vs $t_{elbow}$ 유사도 평가 — wrist 대응점이 elbow 대응점보다 유사도가 높음(수치는 본 조사에서 기록하지 않음).
- **단일 RGB-D 적용성**: 입력이 MoCap/SMPL 이므로 RGB-D skeleton 으로 대체 가능.
- **PiPER 6-DoF 에 필요한 변경 (본 조사자의 평가)**: "wrist 위치를 hard constraint, elbow 위치를 다중해 선택 기준"으로 쓰는 식 (1) 은 PiPER 의 **위치 3-DoF + elbow branch** 문제에 그대로 쓸 수 있는 가장 간단한 공식화다. EE orientation 이 task 에서 빠져 있으므로 조립용으로는 wrist 3축을 6D 목표에 맞추는 단계가 추가되어야 하고, 그 경우 branch 수는 앞 3축 branch × wrist flip 으로 늘어난다.
- **코드 / 라이선스**: N/A.
- **한계 (저자)**: 프로토타입 로봇의 속도 제어 정밀도 부족으로 overshoot·stutter; 궤적 끝점·시간이 사전 정의되어야 함.

#### Rakita et al. HRI 2017 — UR5 mimicry teleoperation (relaxed objective, elbow 미사용) [Rakita2017HRI]

- **서지**: Daniel Rakita, Bilge Mutlu, Michael Gleicher, "A Motion Retargeting Method for Effective Mimicry-based Teleoperation of Robot Arms," Proc. 2017 ACM/IEEE Int. Conf. on Human-Robot Interaction (HRI), pp. 361–370, 2017.
- **분류**: peer-reviewed conference. **링크**: https://doi.org/10.1145/2909824.3020254 · preprint https://graphics.cs.wisc.edu/Papers/2017/RMG17/hri17-preprint.pdf · GitHub: N/A (이 논문 자체의 코드 링크는 확인하지 못함).
- **출처 범위**: 저자 preprint PDF 의 일부(§4 수식, §6 사용자 연구 개요).
- **문제 / 한계 (저자)**: 사람 팔과 로봇 팔의 기구학 차이 때문에 손 motion 을 직접 mapping 하면 joint 급변, 불연속, kinematic singularity 진입이 생긴다. 사용자는 로봇 팔 configuration 에 대한 kinesthetic sense 가 없다.
- **핵심 아이디어**: EE pose 를 정확히 맞추는 것보다 smooth·continuous·singularity-free 한 motion 이 중요하다는 관점에서, IK 를 가중합 최적화로 완화("importance-based IK").
- **핵심 수식**: $\Theta=\arg\min_\Theta f(\Theta)\ \text{s.t.}\ c(\Theta)\ge0,\ l_i\le\Theta_i\le u_i$; $f(\Theta)=\omega_jf_j(\Theta)+\omega_ef_e(\Theta)+\omega_pf_p(\Theta)+u\,\omega_of_o(\Theta)$. $\Theta$ [rad] = joint 각 벡터, $l_i,u_i$ = joint 하·상한, $c$ = 제약(singularity avoidance), $f_j$ = joint smoothness(joint velocity 크기), $f_e$ = EE smoothness, $f_p$ = position matching, $f_o$ = orientation matching, $u$ = 손 속도 기반 importance 스칼라(무차원), 가중치 $\omega_j=3,\omega_e=2,\omega_p=10,\omega_o=5$. solver = SLSQP.
- **Hardware**: **UR5 (6-DoF)**, 입력 = HTC Vive controller(본문은 Kinect 등 visual tracking 도 가능한 입력으로 언급). 24명 사용자 연구에서 6-DOF stylus 대비 총 작업시간 약 3분, touch screen 대비 약 5분 단축.
- **PiPER 관련 (본 조사자의 평가)**: 6-DoF non-anthropomorphic 팔에서 "EE 를 soft 로 풀어 joint 연속성을 확보"하는 계열(RelaxedIK 의 전신; RelaxedIK 는 다른 파트 담당)의 출발점. elbow/arm configuration 항은 없다. 6-DoF 에서 elbow 항을 추가한다면 이 가중합 구조에 $\omega_{el}f_{el}$ 을 더하는 형태가 되며, [Chen2025HLIK] 의 elbow residual 과 같은 trade-off 를 갖는다.

#### 기타 확인된 관련 시스템 (간략)

- **Vuong et al. 2021 — Single RGB-D Camera Teleoperation** [Vuong2021RGBD]: Quan Vuong, Yuzhe Qin, Runlin Guo, Xiaolong Wang, Hao Su, Henrik Christensen, arXiv:2106.14396 (arXiv 에서만 확인; 게재 venue 미확인). **단일 RGB-D 카메라**로 hand pose(MediaPipe 2D keypoint + FrankMocap 모델 + depth)를 얻어 EE 를 제어, cloth folding·hammering·**3 mm clearance peg-in-hole** 수행. non-Cartesian oblique operator frame, dynamic motion scaling(예: $\alpha=0.02$ 이면 손목 10 cm → EE 2 mm), operator frame reposition 제안. arm configuration/elbow 는 다루지 않음. 제조사 EE controller 의 지연이 2–3 s 로 커서 작업 시간이 길다고 보고. (precision aid 측면은 다른 파트 담당 — 여기서는 "단일 RGB-D + 정밀 작업"의 실재 사례로만 기록.)
- **Ihnatovich & Farkaš 2026 — NICO arm gesture imitation** [Ihnatovich2026NICO]: arXiv:2607.18197, Human-Friendly Robotics workshop 2026 발표(arXiv comment 기준) → **workshop**. monocular RGB + MediaPipe 3D landmark → 해석기하로 joint angle 계산 → NICO motor 구성으로 mapping (direct joint-angle mapping). 6명 실험에서 의미 있는 모방이 가능하나 복잡한 자세와 wrist 관련 동작에 한계(초록).
- **Drăgoi et al. 2026** [Dragoi2026HandTeleop]: Biomimetics 11(2):151, doi:10.3390/biomimetics11020151 (서지는 Crossref 확인, 내용은 검색 요약만). 노트북 카메라 + MediaPipe Hands 로 5-joint + gripper 팔을 실시간 제어. arm configuration 모방은 아님.
- **Shi et al. 2025 — VAE latent mapping** [Shi2025VAE]: arXiv:2502.02036 (arXiv-only). GRU-VAE 로 redundant manipulator 의 configuration space latent 를 학습하고 FC net 이 사람 팔 configuration 을 latent 로 mapping. redundant 팔 대상이며 학습 기반(초록만 확인).
- **Kofman et al. 2005** [Kofman2005]: IEEE Trans. Industrial Electronics 52(5):1206–1219, doi:10.1109/TIE.2005.855696 — vision 기반 human–robot interface 로 manipulator 를 teleoperate 한 초기 대표 사례(서지만 확인; 본문 미열람).

#### 검색 결과 요약: "6-DoF non-redundant 팔에서의 elbow/arm-configuration imitation" 및 "PiPER + camera-only" (2025–2026)

- 6-DoF non-anthropomorphic 팔에서 사람 elbow 를 명시적으로 쓰는 것으로 **확인된** 문헌: [Xiang2025IROS](초록), [Xiang2025FRSE](FABRIK seed), [Lopez2023TAICHI](UR AIK 8해 중 선택), [Zhao2023DEP](equivalent point + augmented Jacobian), [Li2025RMG](다중해 선택). 공통 패턴은 둘 중 하나다: **(P1) 이산 branch 선택** — EE 는 hard, elbow 는 해 선택 기준; **(P2) soft trade-off** — elbow 유사도를 위해 EE 정확도를 일부 희생.
- task relaxation 계열: [Zhou2026SingAvoid](DoF lock = 5-DoF task), [ChasiPesantez2026Retrofit](A1–A3 만 mapping, wrist 고정), [Parfaite2024RAAD]·[Li2025RMG](position-only).
- "swivel angle on 6-DoF arms" 를 제목·초록에서 직접 다루는 2025–2026 논문은 본 조사의 검색(WebSearch, arXiv, Semantic Scholar)에서 **찾지 못했다**.
- **AgileX PiPER(또는 ALOHA 급 저가 6-DoF 팔)를 camera-only human tracking 으로 teleoperate 하는 논문은 찾지 못했다.** 검색에서 PiPER 가 등장한 논문(예: arXiv:2609.22895)은 leader arm 으로 teleoperate 한 것으로 요약되어 있었고(검색 요약 기준, 본문 미확인) 본 범위에 해당하지 않는다. "없다"가 아니라 "본 조사의 검색으로는 발견되지 않았다"는 뜻이다.

### SEW angle 및 closed-form IK 기반

#### Kreutz-Delgado, Long, Seraji 1992 — 7-DOF manipulator 의 arm angle [KreutzDelgado1992]

- **서지**: Kenneth Kreutz-Delgado, Mark Long, Homayoun Seraji, "Kinematic Analysis of 7-DOF Manipulators," The International Journal of Robotics Research, vol. 11, no. 5, pp. 469–481, 1992. (선행 학회판: "Kinematic analysis of 7 DOF anthropomorphic arms," IEEE ICRA 1990, pp. 824–830, doi:10.1109/ROBOT.1990.126090.)
- **분류**: peer-reviewed journal. **링크**: https://doi.org/10.1177/027836499201100504 · 코드: 없음.
- **출처 범위**: **서지 메타데이터(Crossref)만 직접 확인.** 본문 미열람. 아래 기술 내용은 [Elias2024SEW] 가 이 논문을 인용·재정리한 부분(§2.2, §3.3)에 근거한다.
- **문제**: 7-DOF 팔은 6D EE pose 에 대해 1 차원 self-motion 을 가지므로, 이를 하나의 스칼라로 parameterize 해야 joint angle 이 유일하게(branch 별로) 정해진다.
- **핵심 아이디어 ([Elias2024SEW] 의 기술)**: shoulder–wrist 선을 축으로 한 elbow 의 회전각(= arm angle, swivel angle, **conventional SEW angle**)을 redundancy parameter 로 사용. Elias & Wen 에 따르면 이 아이디어는 Hollerbach(1985)가 먼저 기술했고, Kreutz-Delgado, Long, Seraji(1990)가 conventional SEW angle 을 처음 상세히 분석했다. 또한 augmented Jacobian $J_A$ 가 역행렬을 갖지 않으면서 $J$ 와 $J_\psi$ 는 각각 full rank 인 경우를 algorithmic singularity 로 정의한 저자들로 인용된다.
- **핵심 수식 (정의; [Elias2024SEW] §3.3 의 표기)**: 임의의 단위 기준 벡터 $e_r\in\mathbb{R}^3$ (무차원; 관례적으로 위쪽) 에 대해
  $k_y=p_{SW}\times e_r,\quad e_y=\dfrac{k_y}{\lVert k_y\rVert},\quad e_x=e_y\times e_{SW},\quad \psi=\operatorname{atan2}\!\big(e_{SW}^\top(e_r\times p_{CE}),\ e_r^\top p_{CE}\big)$.
  - $p_{SW}\in\mathbb{R}^3$ [m] = shoulder $\mathcal{O}_S$ → wrist $\mathcal{O}_W$ 벡터, $e_{SW}=p_{SW}/\lVert p_{SW}\rVert$ (무차원).
  - $p_{SE}\in\mathbb{R}^3$ [m] = shoulder → elbow $\mathcal{O}_E$ 벡터, $p_{CE}=p_{SE}-(e_{SW}^\top p_{SE})e_{SW}$ [m] = S–W 선에 수직인 elbow 성분 ($\mathcal{O}_C$ = elbow 의 S–W 선 위 정사영).
  - $e_x$ = $e_{SW}$ 에 수직이면서 $e_r$ 에 가장 가까운 단위벡터(각도 0 의 기준 방향), $e_y$ = 기준 평면(S, W, $e_r$ 포함)의 법선.
  - $\psi\in(-\pi,\pi]$ [rad] = $e_{SW}$ 둘레로 $e_x$ 에서 $p_{CE}$ 까지 잰 각. $\psi=0$ 은 elbow 가 가능한 한 $e_r$ 쪽을 향하는 자세.
- **Algorithmic singularity**: $k_y=p_{SW}\times e_r=0$, 즉 $p_{SW}\parallel e_r$ 일 때 기준 방향이 정의되지 않는다(지구본의 남·북극에서 "북쪽"이 없는 것과 같음). shoulder 가 고정이면 wrist 가 **shoulder 를 지나고 $e_r$ 방향인 직선 전체(양방향)** 위에 있을 때 발생. $e_r$ 을 수직 위로 잡으면 손이 어깨 바로 위나 바로 아래에 있을 때다.
- **학습 요소**: 없음. **Hardware / rate / 정확도 / 실기 실험**: N/A (본문 미열람).
- **단일 RGB-D 적용성**: 사람 S/E/W 3점의 3D 위치만 있으면 $\psi_h$ 를 계산할 수 있다(본 조사자의 평가).
- **PiPER 6-DoF 에 필요한 변경 (본 조사자의 평가)**: PiPER 에 가상의 S/E/W 점을 정의하면 같은 식으로 로봇의 $\psi_r(q)$ 를 **측정**할 수는 있다. 그러나 6-DoF 에서는 $\psi_r$ 이 독립 입력이 아니라 (EE pose, IK branch) 의 함수다. 따라서 arm angle 은 "명령 변수"가 아니라 "branch 를 고르는 점수" 또는 "task 를 완화했을 때의 2차 목표"로만 쓸 수 있다. 사람이 손을 어깨 바로 아래로 내리는 자세(책상 위 조립에서 흔함)가 conventional 정의의 singular line 에 걸리므로 $e_r$ 선택에 주의.

#### Shimizu et al. T-RO 2008 — joint limit 을 고려한 7-DOF analytical IK 와 arm angle [Shimizu2008]

- **서지**: Masayuki Shimizu, Hiromu Kakuya, Woo-Keun Yoon, Kosei Kitagaki, Kazuhiro Kosuge, "Analytical Inverse Kinematic Computation for 7-DOF Redundant Manipulators With Joint Limits and Its Application to Redundancy Resolution," IEEE Transactions on Robotics, vol. 24, no. 5, pp. 1131–1142, 2008. (Crossref 에는 이니셜만 기록 — M. Shimizu, H. Kakuya, W.-K. Yoon, K. Kitagaki, K. Kosuge. 위의 full first name 중 Shimizu/Yoon/Kitagaki 는 선행 ICRA 2007 논문 doi:10.1109/ROBOT.2007.364174 의 Crossref 기록으로 확인, Kakuya/Kosuge 의 first name 은 본 조사에서 미검증.)
- **분류**: peer-reviewed journal. **링크**: https://doi.org/10.1109/TRO.2008.2003266 · 코드: N/A.
- **출처 범위**: **서지 메타데이터만 직접 확인.** 본문 미열람.
- **[Elias2024SEW] 가 전하는 내용(선행 ICRA 2007 판에 대한 기술)**: Shimizu, Yoon, Kitagaki 는 기준 평면을 "**joint 3 이 0 일 때의 elbow**"로 정의한 SEW angle 을 사용했고, 이 기준 평면은 shoulder 또는 elbow singularity 에서 정의되지 않으므로 conventional SEW angle 대비 singularity 존재 측면의 이점은 없다. Elias & Wen 은 또 "$q_3=0$ 일 때의 $e_{CE}$ 를 $e_x$ 로 잡는 arm angle"의 singularity 가 (spherical wrist 로봇에서) $e_{SW}=\pm h_1$ ($h_1$ = joint 1 축 단위벡터) 에서 생긴다고 정리한다.
- **핵심 수식 / joint limit 처리 방법 / hardware / 정확도**: **N/A (본문 미열람).** 제목이 말하는 범위는 "arm angle 로 parameterize 한 analytical IK 에서 joint limit 을 만족하는 arm angle 구간 계산과 이를 이용한 redundancy resolution" 이나, 수식은 추정하지 않는다.
- **PiPER 6-DoF 에 필요한 변경 (본 조사자의 평가)**: 7-DOF S-R-S 전용 closed-form 이므로 직접 적용 불가. 참고할 점은 "joint limit 을 사후 clamp 하지 않고 parameter 공간에서 feasible 집합을 먼저 구한다"는 방식 — PiPER 에서는 각 IK branch 의 joint-limit 적합성을 먼저 판정해 feasible branch 집합을 만들고 그 안에서 elbow 유사도로 고르는 절차에 대응한다.

#### Elias & Wen 2024 — general / stereographic SEW angle 과 7R IK [Elias2024SEW]

- **서지**: Alexander J. Elias, John T. Wen, "Redundancy parameterization and inverse kinematics of 7-DOF revolute manipulators," Mechanism and Machine Theory, vol. 204, art. 105824, 2024 (2024-12). arXiv:2307.13122 (v1 2023-07-24, 최신 개정 2024-03-21). (Rensselaer Polytechnic Institute)
- **분류**: peer-reviewed journal (+ arXiv preprint). 요청서의 서지 정보(MMT 2024, vol. 204, 105824, arXiv 2307.13122)는 Crossref·arXiv 로 **확인됨**.
- **링크**: https://doi.org/10.1016/j.mechmachtheory.2024.105824 · https://arxiv.org/abs/2307.13122 · GitHub https://github.com/rpiRobotics/stereo-sew · interactive demo (README): conventional https://www.geogebra.org/m/ftpsw5ut , stereographic https://www.geogebra.org/m/z4ss2jmg
- **출처 범위**: **full text (arXiv HTML, ar5iv 변환)** §2–§6, README.
- **문제**: 7R 팔의 redundant DOF 를 parameterize 해야 주어진 EE pose 에서 joint angle 이 정해진다. 널리 쓰이는 conventional SEW angle 을 포함해 기존 parameterization 은 workspace 안의 **직선** 위에서 algorithmic singularity 를 만난다.
- **기존 방법의 한계 (저자)**: (i) conventional SEW: $p_{SW}\parallel e_r$ 인 양방향 직선에서 singular. (ii) Shimizu 류 "$q_3=0$ 기준" arm angle: $e_{SW}=\pm h_1$ 에서 singular. (iii) joint angle 하나(예: $q_1$)를 parameter 로 쓰는 방식: 등가 6R 로봇의 singularity 를 물려받음(spherical wrist 면 $e_{SW}=\pm R_{01}h_2$). 저자는 지금까지 제안된 모든 parameterization 이 구면 위 두 대척점에서 order-1 singularity 를 가진다고 정리한다.
- **핵심 아이디어**: (1) 기준 방향 함수 $f_x$ 를 임의로 둔 **general SEW angle** 로 일반화. (2) Hairy Ball theorem 으로 **어떤 redundancy parameterization 도 algorithmic singularity 를 피할 수 없음**을 증명, Poincaré–Hopf 로 구면 위 singularity order 의 합이 2 임을 지적. (3) singularity 를 order 2 짜리 하나로 모아 **half-line** 하나로 만드는 **stereographic SEW angle** 을 제안 — 그 half-line 을 로봇 받침대 쪽 등 도달 불가 방향으로 배치. (4) SEW Jacobian 과 singularity 분류. (5) subproblem decomposition 으로 대부분의 7R 군에 대한 IK(closed-form 또는 1D/2D search).
- **핵심 수식 — general SEW angle**:
  - 기준 방향 함수 $e_x=f_x(p_{SW})$: 출력이 단위벡터이고 $p_{SW}$ 에 수직이라는 조건만 있는 임의의 사상. $e_{SW}=p_{SW}/\lVert p_{SW}\rVert$, $e_y=e_{SW}\times e_x$ 로 직교 기저 $(e_x,e_y,e_{SW})$ 구성.
  - elbow 정의: $\psi=\arg\min_\theta\lVert\mathsf{R}(e_{SW},\theta)e_x-p_{SE}\rVert$, 동치로 $e_{CE}=\mathsf{R}(e_{SW},\psi)e_x$, $p_{CE}=-(e_{SW}^{\times})^2p_{SE}$, $e_{CE}=p_{CE}/\lVert p_{CE}\rVert$.
  - plane 정의: $n_{SEW}=\mathsf{R}(e_{SW},\psi)e_y$, $n_{SEW}=k_{SEW}/\lVert k_{SEW}\rVert$, $k_{SEW}=p_{SW}\times p_{SE}$.
  - 계산식: $\psi=\operatorname{atan2}(e_y^\top p_{SE},\ e_x^\top p_{SE})=\operatorname{atan2}(-e_x^\top k_{SEW},\ e_y^\top k_{SEW})$.
  - 변수: $p_{SW},p_{SE},p_{CE}\in\mathbb{R}^3$ [m] (shoulder→wrist, shoulder→elbow, S–W 선의 정사영점 $\mathcal{O}_C$→elbow); $e_{(\cdot)}$ = 무차원 단위벡터; $\mathsf{R}(h,\theta)\in SO(3)$ = 단위축 $h$ 둘레 각 $\theta$ [rad] 회전; $a^{\times}$ = $a$ 의 $3\times3$ skew-symmetric 행렬($a^\times b=a\times b$); $k_{SEW}$ [m²] = SEW 평면의 비정규화 법선; $n_{SEW}$ = SEW 평면 단위 법선; $\psi$ [rad] = SEW angle.
- **핵심 수식 — conventional SEW (비교용)**: $e_x=e_y\times e_{SW}$, $e_y=k_y/\lVert k_y\rVert$, $k_y=p_{SW}\times e_r$. Singularity: $k_y=0\iff p_{SW}\parallel e_r$ (양방향 직선; order 1 짜리 2개). Jacobian 의 wrist 항: $J_{\psi,W}=\dfrac{e_{SW}^\top e_r}{\lVert k_y\rVert}e_y^\top-\dfrac{e_{SW}^\top p_{SE}}{\lVert p_{SW}\rVert\lVert p_{CE}\rVert}(e_{SW}\times e_{CE})^\top$.
- **핵심 수식 — stereographic SEW angle**:
  - $k_{rt}=(e_{SW}-e_t)\times e_r,\qquad k_x=k_{rt}\times p_{SW},\qquad e_x=f_x(p_{SW})=\dfrac{k_x}{\lVert k_x\rVert}$.
  - $\psi=\operatorname{atan2}\!\big(e_{SW}^\top(k_{rt}\times k_{SEW}),\ k_{SEW}^\top k_{rt}\big)$ (plane 정의), 동치로 $\psi=\operatorname{atan2}\!\big(k_{rt}^\top p_{CE},\ -e_{SW}^\top(k_{rt}\times p_{CE})\big)$ (elbow 정의).
  - 변수: $e_r\in\mathbb{R}^3$ = 기준 방향 단위벡터(무차원), $e_t\in\mathbb{R}^3$ = **singularity 를 놓을 방향**을 정하는 단위벡터(무차원), $k_{rt}$ (무차원) = $(e_{SW}-e_t)$ 와 $e_r$ 를 포함하는 평면의 법선, $k_x$ [m] = 비정규화 기준 방향. 조건: $\lVert e_r\rVert=1$, $\lVert e_t\rVert=1$, $e_r\perp e_t$. (arXiv HTML 본문의 한 문장에는 "$e_r^\top e_t=1$" 로 적혀 있으나, 바로 뒤의 정규화 식 $\tilde e_t=-(\tilde e_r^{\times})^2e_t$ 와 "$e_r^\top e_t=0$ (without loss of generality)" 서술, 그리고 데모 값 $e_t=[0,0,-1]^\top$, $e_r=[0,1,0]^\top$ 이 모두 **직교**를 가리키므로 직교 조건으로 기록한다.)
  - $e_t=0$ 으로 두면 conventional SEW 정의로 돌아간다.
  - **Singularity**: $k_x=0$ ⇔ $k_{rt}=0$ 또는 $k_{rt}\parallel e_{SW}$. $\lVert e_t\rVert=1$ 이면 두 경우가 합쳐져 **$e_{SW}=e_t$ 인 half-line 하나**(order 2)만 남는다. 저자의 권장: $e_t$ 를 workspace 의 반대쪽(예: 바닥 속)으로.
  - Jacobian: $J_\psi=J_{\psi,E}J_E+J_{\psi,W}J_W$, $J_{\psi,E}=\dfrac{(e_{SW}\times e_{CE})^\top}{\lVert p_{CE}\rVert}$, $J_{\psi,W}=\dfrac{e_{SW}^\top e_r}{\lVert k_x\rVert}e_y^\top+\dfrac{e_{SW}^\top(e_t\times e_r)}{\lVert k_x\rVert}e_x^\top-\dfrac{e_{SW}^\top p_{SE}}{\lVert p_{SW}\rVert\lVert p_{CE}\rVert}(e_{SW}\times e_{CE})^\top$. $J_E,J_W\in\mathbb{R}^{3\times7}$ = elbow·wrist 점의 선속도 Jacobian [m/rad], $J_\psi\in\mathbb{R}^{1\times7}$ [rad/rad]. augmented Jacobian $J_A=[J;J_\psi]\in\mathbb{R}^{7\times7}$.
  - 성질: stereographic projection 이 conformal 이므로 $e_r$ 을 $e_t$ 둘레로 돌리면 $\psi$ 가 같은 상수만큼만 이동(자유도는 사실상 $e_t$ 의 2개). $e_t=-h_1$ 이면 $q_1$ 만 변할 때 $\psi$ 가 같은 속도로 변한다($J_\psi$ 첫 성분 = 1). order-2 singularity 이므로 $e_t$ 근처를 스치면 conventional 보다 큰 elbow 회전이 나오지만, 정확히 통과하면 $2\pi$ 회전(=무회전)이 된다.
- **Singularity 분류 (Table 2)**: (1) kinematic — $J$ rank 손실(internal / boundary); (2) augmentation — $J$, $J_\psi$ 는 full rank 지만 $J_A$ singular (self-motion 이 SEW angle 을 바꾸지 않음); (3) SEW angle singularity — $J_\psi$ 미정의: (3A) collinear ($\mathcal{O}_S,\mathcal{O}_E,\mathcal{O}_W$ 일직선, 즉 팔이 완전히 펴지거나 접힘), (3B) coordinate ($J_{f_x}$ 미정의; $f_x$ 선택에 의존). (2),(3) 이 algorithmic singularity.
- **학습 요소**: 없음.
- **Hardware / 실험**: 수치 예제. KUKA LBR iiwa 14 R820 에서 $R_{07}=I$, $\psi=\pi/4$ 고정, EE 가 $x=\pm0.40$ m, $y=0.01$ m, $z=0.36\pm0.40$ m 의 4점을 직선으로 잇는 궤적: conventional($e_r=[0,0,1]^\top$)은 두 곳에서, stereographic($e_t=[0,0,-1]^\top$, $e_r=[0,1,0]^\top$)은 한 곳($z<0$, 로봇 아래)에서만 큰 joint motion 발생. 실기 실험 없음.
- **IK 적용 범위**: closed-form — 2R-2R-3R(iiwa, FREND), 3R-R-3R(Motoman SIA5D), R-R-3R$^E$-2R, 2R-3R-2R, 2R-3R∥-2R(SSRMS 등), R-R-3R∥$^E$-2R; 1D search — R-2R-2R$^E$-2R(Sawyer, Baxter 등), 3R-R$^E$-2R-R(Franka Production 3, xArm7), R-2R$^S$-R-3R; 그 외 2D search. 연산 시간 수치는 본 조사에서 기록하지 않음(N/A).
- **단일 RGB-D 적용성**: 사람 측 $\psi_h$ 는 S/E/W 3D keypoint 로 위 atan2 식을 그대로 계산하면 된다. keypoint noise 가 $\psi$ 로 증폭되는 정도는 $1/\lVert p_{CE}\rVert$ 에 비례($J_{\psi,E}$) — 팔이 거의 펴지면($\lVert p_{CE}\rVert\to0$) $\psi_h$ 가 불안정해진다(본 조사자의 평가).
- **PiPER 6-DoF 에 필요한 변경 (본 조사자의 평가)**:
  1. 논문은 "6-DOF 로봇이 mobile base 등으로 1 자유도를 더 얻은 경우"에도 IK 절차가 적용된다고만 언급하며, 고정 base 6R 에서 SEW angle 을 쓰는 방법은 다루지 않는다.
  2. PiPER 에서의 용법: $\psi$ 를 명령하는 대신 **측정량**으로 쓴다. 사람과 로봇 모두 같은 $(e_r,e_t)$ 로 $\psi_h$, $\psi_r^{(k)}$ ($k$ = IK branch) 를 계산하고 $k^*=\arg\min_k\lvert\operatorname{wrap}(\psi_h-\psi_r^{(k)})\rvert+\lambda\lVert q^{(k)}-q_{prev}\rVert$ 로 branch 를 고른다.
  3. 책상 위 조립에서는 손이 어깨 아래·앞쪽에 있으므로 conventional($e_r$ = 위)의 singular line 이 작업 영역을 지난다. stereographic 으로 $e_t$ 를 "작업자 등 뒤 위쪽" 또는 로봇 base 아래 방향에 두는 것이 합리적이다. 사람과 로봇에 **같은** $e_t$ 를 써야 $\psi$ 비교가 의미를 가진다.
  4. PiPER 의 S/E/W 점 정의가 필요하다(예: S = joint 1·2 축 교점 부근, E = joint 3 축 위의 점, W = wrist 중심). offset 때문에 세 점의 선택이 유일하지 않으며, 저자가 권하듯 "SEW 가 정의되지 않는 구성 = elbow 선택지가 원래 하나뿐인 boundary singularity" 가 되도록 배치하는 것이 좋다.
- **코드 / 라이선스**: 공개. MATLAB 구현(`+SEW_IK`, `SEW_comparison_demo` 등), ik-geo 에 의존. **BSD-3-Clause**.
- **한계 (저자/본 조사자)**: singularity 는 원리적으로 제거 불가(저자 증명) — half-line 으로 줄일 뿐. R-3R∥-3R 군(예: FANUC R-1000iA/120F-7B)은 SEW angle 로 parameterize 가 어렵고 joint angle($q_3$) 지정이 낫다(저자). 일부 군은 1D/2D search 필요.

#### IK-Geo — subproblem decomposition 기반 6R all-branch IK [Elias2025IKGeo]

- **서지**: Alexander J. Elias, John T. Wen, "IK-Geo: Unified robot inverse kinematics using subproblem decomposition," Mechanism and Machine Theory, vol. 209, art. 105971, 2025 (2025-07). arXiv:2211.05737 (v1 2022-11-10, 최신 개정 2024-02-19).
- **분류**: peer-reviewed journal (+ arXiv). 요청서의 "MMT 2025" 는 Crossref 로 **확인됨**.
- **링크**: https://doi.org/10.1016/j.mechmachtheory.2025.105971 · https://arxiv.org/abs/2211.05737 · GitHub https://github.com/rpiRobotics/ik-geo
- **출처 범위**: **full text (arXiv HTML)** 주요 절 + 저장소 메타데이터.
- **문제**: 임의의 6R manipulator 에 대해 **모든** IK 해(singular 해 포함)를 빠르고 수치적으로 안정하게 구하는 통합 solver.
- **기존 방법의 한계 (저자)**: IKFast 는 모든 6R 을 풀지 못하고 symbolic manipulation 에 의존하며 생성 코드가 1만~10만 줄 이상(UR5); IKBT 등도 유사. 기존 Paden–Kahan subproblem 해법은 exact 해만 다루고 singularity 근처 연속성을 보장하지 않는다.
- **핵심 아이디어**: 6R IK 를 6개의 canonical geometric subproblem(원과 다른 기하 객체의 교차)으로 분해. subproblem 을 선형 문제로 바꾼 뒤 제약을 걸어 closed-form 으로 풀고, exact 해가 없으면 least-squares(SP1–4) 또는 연속 근사해(SP5–6)를 반환. 연속 3축이 교차하거나 평행한 6R 은 **closed-form 으로 모든 해**를, 그 외는 1D/2D search(또는 tangent half-angle 치환으로 다항식화).
- **핵심 수식 — subproblem (Table III)**: $\theta$ [rad] = 미지 각, $p,p_i\in\mathbb{R}^3$ [m], $k,h\in\mathbb{R}^3$ = 단위 축(무차원), $d$ = 스칼라(SP3 에서는 $\ge0$ [m]), $\mathsf{R}(k,\theta)$ = 축 $k$ 둘레 회전.
  - SP1 (circle–point): $\min_\theta\lVert\mathsf{R}(k,\theta)p_1-p_2\rVert$
  - SP2 (two circles): $\min_{\theta_1,\theta_2}\lVert\mathsf{R}(k_1,\theta_1)p_1-\mathsf{R}(k_2,\theta_2)p_2\rVert$
  - SP3 (circle–sphere): $\min_\theta\big|\lVert\mathsf{R}(k,\theta)p_1-p_2\rVert-d\big|$
  - SP4 (circle–plane): $\min_\theta\lvert h^\top\mathsf{R}(k,\theta)p-d\rvert$
  - SP5 (three circles): $p_0+\mathsf{R}(k_1,\theta_1)p_1=\mathsf{R}(k_2,\theta_2)\big(p_2+\mathsf{R}(k_3,\theta_3)p_3\big)$
  - SP6 (four circles): $h_1^\top\mathsf{R}(k_1,\theta_1)p_1+h_2^\top\mathsf{R}(k_2,\theta_2)p_2=d_1,\ \ h_3^\top\mathsf{R}(k_3,\theta_1)p_3+h_4^\top\mathsf{R}(k_4,\theta_2)p_4=d_2$
  - 해의 수(연속해가 아닌 경우): SP1 = exact 1 또는 LS 1; SP2–4 = exact 최대 2 또는 LS 1; SP5–6 = **최대 4**. SP2·3 은 SP4 로 환원해 풀고, SP5·6 은 두 타원의 교차(4차 다항식 근)로 환원. atan2 를 써서 $\sin^{-1}$, $\cos^{-1}$, tangent half-angle 의 edge case 를 피한다.
  - 기구학 표기(product of exponentials): $R_{06}=R_{0T}R_{6T}^\top=R_{01}R_{12}\cdots R_{56}$, $p_{06}=p_{0T}-R_{06}p_{6T}=R_{01}p_{12}+R_{02}p_{23}+\cdots+R_{05}p_{56}$. $R_{i-1,i}=\mathsf{R}(h_i,q_i)$, $h_i$ = joint $i$ 축 단위벡터, $p_{i-1,i}$ [m] = frame 원점 간 벡터, $(R_{0T},p_{0T})$ = 목표 EE 자세·위치, $q\in\mathbb{R}^6$ [rad].
  - spherical wrist 예: 위치부 $-p_{12}+R_{10}p_{06}=R_{12}(p_{23}+R_{23}p_{34})$ 를 SP5 로, 자세부 $R_{43}R_{36}h_6=R_{45}h_6$ 를 SP2 로($(q_4,q_5)$ 최대 2해), $q_6$ 를 SP1 로.
- **학습 요소**: 없음.
- **Hardware / 연산 시간**: Intel Core i7-3770K 3.50 GHz, 16 GB. subproblem: MEX/Rust 에서 SP1–4 < 400 ns, SP5–6 < 4000 ns. closed-form IK: 모든 MEX/Rust 구현에서 **< 6 µs**, 다수는 < 3 µs. UR5(3축 평행 + 2축 교차)에서 IKFast 대비 **40배 이상** 빠름. IKFast 는 8종 로봇 중 3종에서만 유효 코드 생성.
- **정확도 / 실기 실험**: 수치 검증(오차 수치는 본 조사에서 기록하지 않음, N/A). 실기 실험 없음.
- **단일 RGB-D 적용성**: 센서 독립(IK solver).
- **PiPER 6-DoF 에 필요한 변경 (본 조사자의 평가)**: (1) PiPER 가 "연속 3축 교차(spherical wrist)" 또는 "연속 3축 평행" 군이면 closed-form 으로 모든 branch 가 µs 단위로 나온다. **PiPER URDF/DH 로 이 조건을 확인하는 것이 선행 작업**이다(본 조사에서는 미확인). 조건을 만족하지 않으면 1D search 가 필요하나 그래도 실시간에는 충분할 가능성이 높다. (2) all-branch 해가 있어야 elbow branch 선택([Lopez2023TAICHI] 패턴)이 가능하다 — numerical IK(Trac-IK, LM)는 seed 근처의 한 해만 준다. (3) LS/연속 해 특성은 workspace 경계(팔이 거의 펴진 자세)에서 명령이 튀지 않게 하는 데 유용. (4) joint limit 은 solver 밖에서 branch 필터로 처리.
- **코드 / 라이선스**: 공개. MATLAB, C++, Rust, Python 구현(저장소 설명 기준). **BSD-3-Clause**.
- **한계 (저자)**: 일반 6R 은 1D/2D search 필요; hardcoded kinematics 에서 Rust 가 예상보다 느린 현상(미해결로 언급). redundant 팔은 [Elias2024SEW] 에서 별도 처리.

#### EAIK — URDF 에서 analytical IK 를 자동 유도 [Ostermeier2025EAIK]

- **서지**: Daniel Ostermeier, Jonathan Külz, Matthias Althoff, "Automatic Geometric Decomposition for Analytical Inverse Kinematics," IEEE Robotics and Automation Letters, vol. 10, no. 10, pp. 9964–9971, Oct. 2025. arXiv:2409.14815. (TUM)
- **분류**: peer-reviewed journal (RA-L; README 는 open access 라고 명시). 요청서의 "RA-L 2025" 는 Crossref·arXiv journal-ref 로 **확인됨**.
- **링크**: https://doi.org/10.1109/LRA.2025.3597897 · https://arxiv.org/abs/2409.14815 · website https://eaik.cps.cit.tum.de · GitHub https://github.com/OstermD/EAIK · PyPI `pip install EAIK`
- **출처 범위**: **full text (arXiv HTML) 주요 절 + README**.
- **문제**: analytical IK 는 빠르고 정확하지만 유도에 사람의 통찰이 필요하거나, 수치적으로 불안정하거나, 시간이 오래 걸리는 symbolic manipulation 에 의존한다.
- **기존 방법의 한계 (저자)**: IKFast 는 유도(코드 생성)에 수 분 이상(UR5 는 15분 초과), workspace 경계·singularity 근처 불안정; IKBT 는 느린 파일 생성과 동작하지 않는 코드 문제; numerical 방법은 느리고 해 집합이 불완전.
- **핵심 아이디어**: manipulator 를 기구학적으로 분류(교차·평행 축 탐지)하고, 축 교차점에 frame 이 놓이도록 kinematic chain 을 **자동 remodeling** 한 뒤, [Elias2025IKGeo] 의 pre-solved subproblem 으로 online 분해. symbolic manipulation 없이 **유도 + 계산 합계 1 ms 미만**.
- **Pipeline / I/O**: 입력 = URDF 또는 DH parameter 또는 zero pose 의 joint frame homogeneous transform → (1회) 분류·remodeling → 입력 = 목표 EE pose $\in SE(3)$ → 출력 = **모든** IK 해 집합(least-squares 근사해 포함 여부 표시). batch/multithread 버전 제공. API 예: `eaik.IK_URDF.UrdfRobot(path)`, `eaik.IK_DH.DhRobot(alpha,a,d)`, `hasKnownDecomposition()`, `fwdKin(q)`.
- **핵심 수식**: 새 수식보다는 [Elias2025IKGeo] 의 SP1–SP6 을 재사용(위 항목 참조). 추가 유도는 저장소의 extended appendix PDF 에 있음(본 조사 미열람).
- **지원 범위 (README)**: 지정된 6R·5R 군(그림 `Kinematic_types.png`)과 그 mirrored 판(base↔EE 교환), 모든 non-redundant 1–4R; redundant nR 은 일부 joint 를 lock 하면 지원 군에 해당할 때 풀 수 있음. 본문: "currently limited to non-redundant manipulators with revolute joints". 예제 로봇: UR5(3축 평행 + 2축 교차), Puma·ABB IRB 6640(spherical wrist), Franka Panda(joint 7 lock).
- **학습 요소**: 없음.
- **연산 시간**: 유도 — URDF 경로 약 35–45 µs, DH 경로 약 3.3–6.3 µs (Table II; UR5 에서 IKFast 는 15분 초과 vs EAIK 39 µs). 풀이 — Puma, Panda 및 일부 outlier 를 제외하면 IKFast 보다 **5배 이상** 빠름; numerical GN/LM(Python Robotics Toolbox)보다 훨씬 빠름. 무작위 6R 10,000대 batch 실험 포함. 측정 하드웨어 N/A(본 조사에서 기록하지 않음).
- **정확도 / 실기 실험**: 수치 실험에서 baseline 과 동등 이상(수치 N/A). 실기 실험 없음.
- **단일 RGB-D 적용성**: 센서 독립.
- **PiPER 6-DoF 에 필요한 변경 (본 조사자의 평가)**: 본 프로젝트의 branch 선택 구조에서 **가장 먼저 시도할 도구**. 절차: PiPER URDF → `UrdfRobot` → `hasKnownDecomposition()` 이 True 면 매 제어 주기에 모든 branch 를 구해 (i) joint limit 필터, (ii) 양팔·자기충돌 필터, (iii) elbow 유사도($\psi_h$ 대 $\psi_r^{(k)}$ 또는 elbow 위치 거리) + 연속성 점수로 선택. False 면 [Elias2025IKGeo] 의 search 기반 해법 또는 numerical IK 다중 seed 로 대체. 주의: URDF 의 tool frame(gripper TCP) offset 은 solver 가 다루는 마지막 joint frame 뒤의 고정 변환으로 따로 처리해야 할 수 있다. 실제 PiPER URDF 로의 동작 확인은 본 조사에서 하지 않았다.
- **코드 / 라이선스**: 공개. C++ + Python wrapper. **BSD-3-Clause**. Linux 는 pip, Windows 는 수동 설치.
- **한계 (저자)**: non-redundant revolute manipulator 로 한정; 지원 군 밖의 6R 은 풀지 못함.

#### 소결: SEW angle 을 non-redundant 6-DoF 팔에 쓰는 방법 (본 조사자의 평가)

- 6R 팔에서 6D EE pose 를 고정하면 해는 유한 개의 IK branch 다(Pieper 형은 통상 shoulder left/right × elbow up/down × wrist flip 의 최대 8개; 일반 6R 의 이론적 상한은 16개라는 것이 교과서적 결과). 따라서 사람의 swivel angle $\psi_h\in S^1$ (연속값)을 **그대로** 재현할 수 없다.
- 선택지: **(a) branch 선택** — $\psi_r^{(k)}$ 가 $\psi_h$ 에 가장 가까운 branch 를 고르고 hysteresis 로 전환을 억제([Lopez2023TAICHI], [Li2025RMG], [Xiang2025FRSE] 계열). **(b) task relaxation** — EE 의 한 축(예: gripper approach 축 둘레 roll)을 풀거나 lock 해 1 차원 self-motion 을 만들고 그 위에서 $\psi_r\to\psi_h$ 를 추종([Zhou2026SingAvoid] 의 DoF lock 과 같은 계열). **(c) soft trade-off** — EE·elbow 가중합([Chen2025HLIK], [Zhao2023DEP], [Rakita2017HRI] 계열); 정밀 조립에는 부적합하고 free-space 이동 phase 에만 권장.
- 어느 경우든 사람과 로봇의 SEW angle 은 같은 정의(stereographic, 같은 $e_t,e_r$)로 계산해야 하며, 사람 팔이 거의 펴진 구간($\lVert p_{CE}\rVert$ 작음)에서는 $\psi_h$ 를 신뢰하지 말고 직전 branch 를 유지해야 한다.

### Geometric / joint-space retargeting

#### Darvish et al. Humanoids 2019 — Whole-Body Geometric Retargeting [Darvish2019WBGR]

- **서지**: Kourosh Darvish, Yeshasvi Tirupachuri, Giulio Romualdi, Lorenzo Rapetti, Diego Ferigo, Francisco Javier Andrade Chavez, Daniele Pucci, "Whole-Body Geometric Retargeting for Humanoid Robots," 2019 IEEE-RAS 19th Int. Conf. on Humanoid Robots (Humanoids), pp. 679–686, 2019. arXiv:1909.10080. (IIT)
- **분류**: peer-reviewed conference (+ arXiv). **링크**: https://doi.org/10.1109/Humanoids43949.2019.9035059 · https://arxiv.org/abs/1909.10080 · GitHub: 본문에서 확인하지 않음(N/A).
- **출처 범위**: **full text (ar5iv)**.
- **문제**: 사용자·로봇이 바뀔 때마다 시스템을 크게 바꾸지 않아도 되는(scalable) humanoid teleoperation 용 retargeting.
- **기존 방법의 한계 (저자)**: *Configuration space retargeting*(사람 모델 IK 로 $s^H,\nu^H$ 를 구하고 로봇 joint 로 mapping): (i) joint 별 offset·scaling 의 맞춤 mapping 필요, (ii) 사람과 로봇의 기구학 상이(사람 어깨는 spherical, 로봇은 순서가 다른 revolute 3개), (iii) 사람마다 모델이 다름. *Task space retargeting*(Cartesian 고정 비율 mapping): (i) workspace/precision 한계(scale $\gamma\le1$ 이면 도달 범위 축소, $\gamma\ge1$ 이면 정밀도 손실), (ii) 로봇 내부 configuration 이 사람과 닮지 않음(degrees-of-freedom problem).
- **핵심 아이디어**: 사람 **link 의 회전과 각속도**만을 로봇의 대응 link 에 기하적으로 mapping 하고, 로봇 URDF 위에서 IK(QP)를 풀어 joint 를 얻는다. 사람 모델 scaling 이 필요 없고 DoF 가 달라도 적용된다.
- **핵심 수식**:
  - ${}^{\mathcal I}R^*_{\mathcal R}={}^{\mathcal I}R_{\mathcal H}\,{}^{\mathcal H}R_{\mathcal R}$. ${}^{\mathcal I}R_{\mathcal H}\in SO(3)$ = 사람 link frame 의 inertial frame 기준 회전(측정), ${}^{\mathcal H}R_{\mathcal R}\in SO(3)$ = 로봇 link frame → 사람 link frame 의 **고정** 회전(사람과 로봇을 비슷한 자세로 놓고 offline 계산), ${}^{\mathcal I}R^*_{\mathcal R}$ = 로봇 link 의 목표 회전.
  - $\mathcal{V}+K\mathcal{E}=0$, $\ \mathcal{E}_i=\operatorname{sk}\!\big({}^{\mathcal I}R^{*}_{\mathcal R_i}\,{}^{\mathcal I}R_{\mathcal R_i}\big)^{\vee}$, $\ \mathcal{V}_i={}^{\mathcal I}\omega^*_{\mathcal R_i}-J^a_{\mathcal R_i}(q)\nu$ (회전 오차 식은 ar5iv HTML 의 표기 그대로이며 전치 기호가 변환 중 누락되었을 수 있음). $\mathcal{E}_i,\mathcal{V}_i\in\mathbb{R}^3$ = $i$번째 link 의 자세 오차(무차원)·각속도 오차 [rad/s], $K$ = gain 행렬 [1/s], $\operatorname{sk}(A)=(A-A^\top)/2$, $(\cdot)^\vee$ = skew 행렬 → $\mathbb{R}^3$, $J^a_{\mathcal R_i}$ = link $i$ 의 angular Jacobian, $\nu$ = (base 선·각속도, joint 속도 $\dot s$) 로 이루어진 시스템 속도.
  - $\nu(t)=\arg\min_\nu\lVert\mathcal{V}+K\mathcal{E}\rVert+\lVert\lambda\nu\rVert\quad\text{s.t.}\ G(s)\nu\le g(s)$. $\lambda$ = 정규화 계수, $G,g$ = 선형 부등식 제약(joint limit 등), $s$ [rad] = joint 위치. $s(t)$ 는 $\nu(t)$ 를 적분해 얻는다. QP solver(OSQP 인용).
- **학습 요소**: 없음.
- **Hardware**: Xsens MEMS inertial suit(link 회전·각속도), Cyberith Virtualizer VR treadmill, 53-DoF iCub(키 104 cm). 모델 수준 검증: Nao, iCub, Atlas, Baxter.
- **연산 시간**: retargeting 200 Hz, controller 100 Hz, 4세대 Intel Core i7 @ 1.7 GHz, 8 GB RAM.
- **정확도**: link 자세 오차를 Euler 각으로 그림 제시(수치 표 없음). 사람 elbow 가 로봇에 불가능한 구성일 때 IK 가 회전 오차를 최소화하는 feasible 해를 찾는 사례($t\approx13$ s) 기술.
- **실기 실험**: iCub 에서 momentum 기반 balancing controller, DCM 기반 walking controller 와 결합한 teleoperation.
- **단일 RGB-D 적용성**: 입력이 link **회전**이다. RGB-D skeleton 에서는 upper arm·forearm 의 방향(2-DoF)은 keypoint 로 얻지만 **축 둘레 twist 는 관측되지 않는다**(본 조사자의 평가). 따라서 link 방향 벡터 정렬(= SEW-Mimic 식 limb-vector 정렬; 다른 파트 담당)로 약화하거나 hand keypoint 로 forearm twist 를 추정해야 한다.
- **PiPER 6-DoF 에 필요한 변경 (본 조사자의 평가)**: (1) "사람 link ↔ 로봇 link 대응 + 고정 회전 ${}^{\mathcal H}R_{\mathcal R}$" 구조는 PiPER 에서 upper arm ↔ link 2, forearm ↔ link 3(+4), hand ↔ gripper 로 정의하면 그대로 쓸 수 있다. (2) 그러나 회전만 맞추므로 **EE 위치 정확도가 보장되지 않는다** — 조립에는 gripper 위치 task 를 최우선으로 추가하고 link 회전 task 는 낮은 가중치로 둬야 하며, 6-DoF 에서는 그 경우 link 회전 task 가 거의 반영되지 않는다. (3) 저자가 정리한 configuration-space vs task-space retargeting 의 장단점은 본 프로젝트의 설계 선택(direct joint mapping vs 6D IK)을 설명하는 근거로 인용하기 좋다.
- **코드 / 라이선스**: N/A(본 조사에서 확인하지 않음).
- **한계 (저자)**: balancing 에서는 CoM reference 가 사람과 독립이고 retargeting 은 postural space 에서만; walking 에서는 상체만 retarget.

#### Joint-space(direct joint-angle) mapping 의 대표 참조 (간략)

- 정의: 사람 skeleton 에서 기하적으로 joint angle(어깨 3, 팔꿈치 1, …)을 계산해 로봇 joint 에 offset·scale 을 두고 직접 대응시키는 방식. [Darvish2019WBGR] §II-B1 이 이 방식의 구조와 세 가지 한계를 정리한다(위 항목).
- 본 조사에서 **확인된** 최근 사례: [ChasiPesantez2026Retrofit] (monocular 2D keypoint → KUKA A1–A3, 5.39 Hz, A1 오차 큼), [Ihnatovich2026NICO] (MediaPipe 3D landmark → 해석기하 → NICO motor; workshop), [Xiang2025FRSE] 의 전처리 단계(사람 팔 7 joint angle → virtual humanoid arm FK).
- 초기 대표 사례(서지만 확인): [Kofman2005] (vision-based human–robot interface). Kinect skeleton → NAO 류의 joint-angle mapping 논문은 다수 존재하나, 본 조사에서 본문까지 검증한 "정전" 한 편을 특정하지 못했다(미검증 목록 참조).
- **PiPER 관련 (본 조사자의 평가)**: direct joint mapping 은 elbow 형상이 자동으로 닮는다는 장점이 있지만 PiPER 는 어깨가 2축(yaw + pitch)뿐이라 사람 어깨 3-DoF 중 upper-arm twist 를 표현할 joint 가 없다. 그 결과 사람의 swivel 은 PiPER J1(yaw)과 섞여 나타나며 EE 위치가 크게 어긋난다. 조립 작업에는 coarse 모드 이상으로 쓰기 어렵다.

### Object-centric retargeting

> **Parallel-gripper bimanual assembly 에서 "object-centric" 의 의미 (본 조사자의 평가)**
> dexterous hand 논문에서 object-centric 은 "손가락–물체 접촉 기하 보존"을 뜻하지만, parallel gripper 에서는 접촉 기하가 grasp 한 번으로 고정되므로 문제는 **물체(또는 공구/부품)의 6D pose 궤적을 재현**하는 것으로 단순화된다. 즉 사람 손목 pose ${}^{W}T_{hand}(t)$ 를 gripper 에 복사하는 대신, (i) RGB-D 로 조작 대상 부품의 pose ${}^{W}T_{obj}(t)$ 를 추적하고, (ii) grasp 시점에 고정된 ${}^{obj}T_{grip}$ 를 써서 ${}^{W}T_{grip}^{cmd}(t)={}^{W}T_{obj}^{des}(t)\,{}^{obj}T_{grip}$ 를 명령하거나, (iii) 양팔 조립에서는 두 부품의 **상대 pose** ${}^{objA}T_{objB}(t)$ 를 1차 task 로 두고 절대 pose 는 2차로 두는 구조가 된다. 아래 논문들은 대부분 humanoid/dexterous hand 대상의 offline 데이터 생성 기법이지만, "무엇을 보존할 것인가"의 정의와 수식은 이 설정에 그대로 옮길 수 있다.

#### OmniRetarget — interaction mesh 의 Laplacian deformation 최소화 [Yang2025OmniRetarget]

- **서지**: Lujie Yang, Xiaoyu Huang, Zhen Wu, Angjoo Kanazawa, Pieter Abbeel, Carmelo Sferrazza, C. Karen Liu, Rocky Duan, Guanya Shi, "OmniRetarget: Interaction-Preserving Data Generation for Humanoid Whole-Body Loco-Manipulation and Scene Interaction," arXiv:2509.26633 (v1 2025-09-30, 최신 개정 2026-06-15).
- **분류**: arXiv-only (arXiv 페이지에 journal-ref 없음; 게재 venue 는 본 조사에서 확인하지 못함).
- **링크**: https://arxiv.org/abs/2509.26633 · project https://omniretarget.github.io · code(프로젝트 페이지 링크) https://github.com/amazon-far/holosoma · dataset https://huggingface.co/datasets/omniretarget/OmniRetarget_Dataset
- **출처 범위**: **full text (arXiv HTML)** §III 및 부록 일부.
- **문제 / 한계 (저자)**: 사람 motion 을 RL 의 kinematic reference 로 retarget 할 때 embodiment gap 때문에 foot skating, penetration 같은 artifact 가 생기고, 기존 방법(PHC, GMR, VideoMimic 등)은 human–object, human–environment interaction 을 무시한다. 가장 가까운 IMMA 는 비공개이고 kinematic limit·환경·물체 상호작용을 다루지 않는다.
- **핵심 아이디어**: 사람 keypoint + 물체·지형 표면 샘플점으로 **interaction mesh**(Delaunay tetrahedralization)를 만들고, 사람 mesh 와 로봇 mesh 의 **Laplacian coordinate 차이**를 최소화하면서 hard kinematic constraint 를 만족하는 로봇 구성을 frame 별로 푼다. 상호작용이 보존되므로 한 demonstration 을 다른 embodiment·지형·물체 구성으로 augmentation 가능.
- **핵심 수식**:
  - $L(p_{t,i})=p_{t,i}-\sum_{j\in\mathcal{N}(i)}w_{ij}\,p_{t,j}$, $\ w_{ij}=1/\lvert\mathcal{N}(i)\rvert$.
  - $q_t^\star=\arg\min_{q_t}\sum_i\lVert L(p^{source}_{t,i})-L(p^{target}_{t,i}(q_t))\rVert^2+\lVert q_t-q_{t-1}\rVert_Q^2$
    s.t. $\phi_j(q_t)\ge0\ \forall j$; $\ q_{min}\le q_t\le q_{max}$; $\ v_{min}dt\le q_t-q_{t-1}\le v_{max}dt$; $\ p^F_t=p^F_{t-1}$ (stance foot).
  - 변수: $p_{t,i}\in\mathbb{R}^3$ [m] = frame $t$ 의 $i$번째 keypoint(사람/로봇 신체점 + 물체·환경 샘플점), $\mathcal{N}(i)$ = mesh 상 이웃, $L(\cdot)\in\mathbb{R}^3$ [m] = Laplacian coordinate, $q_t$ = floating base pose(quaternion + 병진) + joint angle, $p^{target}_{t,i}(q_t)=f_i(q_t)$ = FK, $Q$ = 시간 smoothness 가중 행렬, $\phi_j$ [m] = $j$번째 collision pair 의 signed distance, $q_{min/max}$, $v_{min/max}$ = 구성·속도 한계, $dt$ [s], $p^F_t$ [m] = 발 위치(원본 motion 의 수평 속도 < 1 cm/s 이면 stance).
  - 풀이: frame 순차 SQP 형(부록: 매 step 최대 10회 Sequential SOCP), 이전 frame 해로 warm start, Drake autodiff.
  - 중요한 구현 지침(부록): robot–object interaction 에서는 interaction mesh 를 **물체의 local frame** 에서 구성해야 Laplacian coordinate 가 물체의 전역 회전·병진에 불변이 된다.
- **학습 요소 / 데이터**: retargeting 자체는 학습 없음(최적화). 하류에서 proprioceptive RL policy(reward 5항, curriculum 없음). 입력 데이터: OMOMO, LAFAN1, in-house MoCap; 8시간 이상 궤적 생성(OMOMO box carrying 2.78 h, in-house 1 h, LAFAN1 4.6 h 공개 예정이라 기술).
- **Hardware**: Unitree G1 실기(최대 30 s parkour·loco-manipulation); kinematic pipeline 은 G1, H1, Booster T1 지원.
- **연산 시간**: 본문에서 frame 당 시간 수치는 확인하지 못함(N/A). 참고로 [Besset2026OTRetarget] 이 측정한 OmniRetarget 의 시간은 **470 ms/frame(locomotion), 749 ms/frame(object carrying)** — 제3자 측정값.
- **정확도**: PHC/GMR/VideoMimic 대비 penetration, foot skating, contact preservation 지표에서 우수(Table II; 수치는 본 조사에서 기록하지 않음). 제약 선형화로 인한 미세 penetration 이 간혹 발생.
- **단일 RGB-D 적용성**: 입력으로 사람 keypoint **와 물체 mesh·pose** 가 필요하다. 단일 RGB-D 로는 물체 6D pose tracking 과 사전 mesh 가 추가로 있어야 한다(본 조사자의 평가).
- **PiPER 6-DoF 에 필요한 변경 (본 조사자의 평가)**: (1) offline·frame 당 수백 ms 수준이므로 **실시간 teleoperation 에 그대로 쓸 수 없다.** (2) parallel gripper 는 mesh 노드가 사실상 wrist(TCP) 하나뿐이라 interaction mesh 의 장점(다점 접촉 보존)이 줄고, "물체 local frame 에서의 gripper 상대 위치 보존"으로 환원된다 — 이는 위 박스의 ${}^{obj}T_{grip}$ 고정과 같다. (3) 가져올 가치가 큰 것은 hard constraint 목록(충돌 $\phi_j\ge0$, joint·속도 한계)과 "물체 frame 에서 표현하라"는 지침이다. (4) 양팔 조립에서는 두 부품의 샘플점을 한 mesh 에 넣어 부품 간 상대 배치를 보존하는 cost 로 쓸 수 있으나 6D 상대 pose task 가 더 직접적이다.
- **코드 / 라이선스**: 프로젝트 페이지가 링크하는 `amazon-far/holosoma` 저장소의 LICENSE 는 **Apache-2.0**. (OmniRetarget retargeting 코드가 그 저장소의 어느 부분인지는 본 조사에서 확인하지 않음.)
- **한계**: 제약 선형화에 따른 미세 penetration(저자). [Besset2026OTRetarget] 의 지적: 물체 궤적을 고정하고 장면을 키 비율로 scaling 하며, OMOMO 424개 sequence 에서 infeasible 보고.

#### DexOAK — interaction-graph Laplacian + amortized object-aware retargeter [Spinola2026DexOAK]

- **서지**: Federica Spinola, Robert Katzschmann, Cordelia Schmid, "DexOAK: Object-Aware Kinematic Retargeting," arXiv:2610.26762, 2026-10-19. (ETH Zürich Soft Robotics Lab 등)
- **분류**: arXiv-only. **링크**: https://arxiv.org/abs/2610.26762 · project https://fspinola.github.io/dexoak/ · GitHub: 본문에서 확인되지 않음(N/A).
- **출처 범위**: **full text (arXiv HTML)** §III, §V 일부, §VI.
- **문제 / 한계 (저자)**: hand-only kinematic retargeting(AnyTeleop-Vector, ManipTrans imitator 등)은 사람 손 pose 만 맞춰 물체에 대한 접촉이 어긋나고, 이후 RL 이 접촉을 "발견"해야 한다. 동시대의 Laplacian 기반 pipeline 은 새 frame·demonstration 마다 재최적화가 필요하다. 최적화는 초기화에 민감하다.
- **핵심 아이디어**: (1) hand keypoint + **object anchor** 를 한 graph 로 묶은 interaction-graph Laplacian 최적화로 seed reference 생성. (2) 그 결과를 feed-forward network 로 amortize(supervised). (3) contact·non-penetration·self-collision loss 로 label 없이 fine-tune. (4) 출력을 residual RL 의 base action 으로 사용.
- **핵심 수식**:
  - source/target 노드 집합: $\mathcal{S}_t=\{k^1_t,\dots,k^{M_h}_t\}\cup\{o^1_t,\dots,o^{M_o}_t\}$, $\mathcal{T}_t(w_t,q_t)=\{r^1_t,\dots,r^{M_h}_t\}\cup\{o^1_t,\dots,o^{M_o}_t\}$, $r^i_t=w_t\,\mathrm{FK}^i(q_t)$.
  - $\Delta_i=\dfrac{1}{\lvert\mathcal{N}(i)\rvert}\sum_{j\in\mathcal{N}(i)}(x_i-x_j)$; $\ \mathcal{L}_{IG}=\dfrac1N\sum_{i=1}^N\lVert\Delta_i(\mathcal{S}_t)-\Delta_i(\mathcal{T}_t(w_t,q_t))\rVert_2^2$.
  - $\min_{w_t,q_t}\ \mathcal{L}_{IG}+\mathcal{L}_{coll}+\mathcal{L}_{temp}\quad\text{s.t.}\ q_t\in\mathcal{Q},\ \lvert q_t-q^\star_{t-1}\rvert\preceq\mathbf{v}_{max}\,dt$.
  - $\mathcal{L}_{coll}=\sum_c\max(0,-g_c(w_t,q_t))^2$; $\ \mathcal{L}_{temp}=\lVert q_t-q^\star_{t-1}\rVert_2^2+\lVert p_t-p^\star_{t-1}\rVert_2^2+d_{rot}^2(R^\star_{t-1},R_t)$.
  - 변수: $k^i_t\in\mathbb{R}^3$ [m] = 사람 손 keypoint(fingertip, wrist; $M_h$ 개), $o^i_t\in\mathbb{R}^3$ [m] = 물체 point cloud 에서 뽑은 anchor($M_o=64$), $r^i_t$ [m] = 대응 로봇 점, $w_t=(R_t,p_t)\in SE(3)$ = 로봇 wrist pose, $q_t\in\mathbb{R}^J$ [rad] = hand joint, $\mathrm{FK}^i$ = root frame 에서의 점 $i$ FK, $N=M_h+M_o$, $\mathcal{N}(i)$ = Delaunay edge 이웃(매 frame 재계산, robot graph 는 같은 edge 재사용), $g_c$ [m] = collision pair $c$ 의 거리 − safety margin(robot–object 5 mm, self 8 mm), $d_{rot}$ [rad] = $SO(3)$ geodesic 거리, $\mathbf{v}_{max}\in\mathbb{R}^J$ [rad/s], $\mathcal{Q}$ = joint limit 집합, $^\star$ = 이전 frame 최적해. solver = SLSQP.
  - OmniRetarget 대비 차이(저자): wrist 한 노드가 아닌 finger 수준 노드; 장면의 모든 물체를 한 graph 에; 사람 keypoint 를 키 비율로 scaling 하지 않고 **물체 기준 실제 scale 유지**.
- **학습 요소 / 데이터**: retargeter = PointNet 형 encoder(64-128-256 shared MLP + max pool, 1,024점 object cloud) + keypoint 21개/손 + joint·wrist MLP decoder(512×3), autoregressive. supervised 600 epoch(AdamW, cosine) 후 object-aware fine-tune($\mathcal{L}_{surf},\mathcal{L}_{part},\mathcal{L}_{dir},\mathcal{L}_{coll},\mathcal{L}_{temp},\mathcal{L}_{anc}$). 데이터: OakInk-v2(ManipTrans 의 77 sequence / 42 object 세트), ARCTIC. 하류 residual RL(ManipTrans, DexMachina).
- **Hardware**: 시뮬레이션 — Allegro(16 DoF), Inspire(6 finger DoF) + floating 6-DoF wrist. 실기 — **UR5 + right Allegro**, open-loop replay.
- **연산 시간**: 학습된 retargeter **108.9 Hz** vs in-domain optimizer 15.5 Hz (7배).
- **정확도**: Inspire hand — OakInk-v2 성공률 39.5 % → 48.4 %, ARCTIC ADD-AUC 62.7 % → 77.9 %. Allegro(OakInk-v2 right hand): hand-only reference 는 RL 성공률 최대 20.6 %, object-aware 는 48.2 %(ManipTrans 의 2.3배). 실기 open-loop replay **46/56** 성공(5개 task).
- **단일 RGB-D 적용성**: 입력이 MoCap 의 hand keypoint + object point cloud 다. 저자가 향후 과제로 "RGB video 에서 재구성한 hand–object 궤적" 을 명시 → 현재는 단일 RGB-D 입력으로 검증되지 않음.
- **PiPER 6-DoF 에 필요한 변경 (본 조사자의 평가)**: finger 수준 접촉 보존이 핵심이라 parallel gripper 에는 과하다. 옮길 수 있는 것은 (1) "물체 anchor 를 공유 노드로 두면 Laplacian coordinate 가 물체 상대 배치를 부호화한다"는 정식화 — gripper 의 두 jaw tip + TCP 를 hand 노드로 두면 grasp 위치·방향 보존 cost 가 된다, (2) "사람 keypoint 를 scaling 하지 말고 물체 기준 true scale 을 유지하라"는 설계 — 조립 정밀도 관점에서 중요, (3) $\mathcal{L}_{coll}$ 의 hinge 형과 margin 값. 108.9 Hz 는 online 사용 가능성을 시사하나 parallel gripper 용 재학습이 필요하다.
- **코드 / 라이선스**: 공개 여부 본문에서 확인되지 않음 / N/A.
- **한계 (저자)**: MoCap 입력 의존; dynamics 보정은 task·hand 별 residual RL 이 필요(공유 policy 는 향후 과제). 실기는 open-loop replay.

#### OTRetarget — optimal transport 로 표면 interaction target 을 전달, 로봇과 물체 pose 를 함께 최적화 [Besset2026OTRetarget]

- **서지**: Guillaume Besset, Erwann Carn, Timothée Carecchio, Valentin Tordjman-Levavasseur, Fabian Schramm, Yann de Mont-Marin, Justin Carpentier, Ajay Suresha Sathya, "OTRetarget: Joint Robot and Object Motion Retargeting via Optimal Transport," arXiv:2609.36602, 2026-09-29 (9 pages).
- **분류**: arXiv-only. **링크**: https://arxiv.org/abs/2609.36602 · project / GitHub: 본문에서 확인되지 않음(N/A).
- **출처 범위**: **full text (arXiv HTML)** §III, §IV 일부.
- **문제 / 한계 (저자)**: 접촉이 많은 loco-manipulation 에서 retargeting 오류가 치명적. skeleton motion 만으로는 interaction 이 기술되지 않고, **물체 궤적을 고정하면 새 embodiment 로의 적응이 제한**된다(팔이 짧은 로봇은 상자를 잡으려면 팔을 더 벌려야 함). interaction mesh 는 장면·demonstration scaling 에 의존.
- **핵심 아이디어**: 표면 interaction 을 (signed distance $d$, 최근접 표면점 = witness point $\bm{w}$, 상대 방향 $\bm{n}$) 의 proximity triple 로 표현하고, 사람–로봇 표면 point cloud 간 대응을 **entropic optimal transport**(Sinkhorn)로 구해 이 target 을 로봇으로 전달. constrained IK 에서 **로봇 구성 $q_t$ 와 모든 물체 pose $T^o_t$ 를 함께** 최적화 — 장면이나 demonstration 을 scaling 하지 않는다.
- **핵심 수식**:
  - $\min_{q_t,\{T^o_t\}}\ E^{int}+E^{sty}_r+E^{sty}_o+\lVert q_t\ominus q_{t-1}\rVert^2\quad\text{s.t.}\ \mathcal{C}(q_t,\{T^o_t\})$. $q_t\in\mathcal{Q}\simeq\mathbb{R}^{n_q}$ = 시각 $t$ 의 로봇 구성, $\{T^o_t\}\in SE(3)^{n_o}$ = 조작되는 모든 물체의 pose, $E^{int}(q_t,\{T^o_t\})$ = target interaction 이탈 비용, $E^{sty}_r(q_t)$, $E^{sty}_o(\{T^o_t\})$ = 로봇·물체의 style(추출된 skeleton·물체 궤적) 이탈 비용, $\ominus$ = 구성 공간의 차, $\mathcal{C}$ = joint limit, joint 속도 한계, 물체별 속도 한계, 충돌 회피(자기충돌 포함).
  - proximity triple: $d_{c,p}=\Phi_c(\bm{x}_{c,p})$ [m], $\bm{w}_{c,p}=W_c(\bm{x}_{c,p})\in\mathbb{R}^3$ [m], $\bm{n}_{c,p}$ = witness→probe 단위벡터. $\bm{x}_{c,p}$ = probe 점, $c$ = channel(지면 또는 물체), $\Phi_c$ = signed distance field, $W_c$ = 최근접 표면점 사상(물체 주변 1 cm voxel grid, 표면에서 15 cm 까지 offline 계산).
  - OT: $P^\star=\arg\min_{P\in\Pi(a,b)}\langle P,C\rangle+\varepsilon_{ot}\sum_{i,p}P_{ip}(\log P_{ip}-1)$, $\Pi(a,b)=\{P\ge0:P\mathbf{1}=a,P^\top\mathbf{1}=b\}$, $\varepsilon_{ot}=0.1$. $P$ = 사람 표면 샘플 $i$ ↔ 로봇 표면 샘플 $p$ 의 transport plan, $C$ = cost 행렬, $a,b$ = marginal.
  - hard non-penetration: $d_{c,p}\ge-\varepsilon_{col}$, $\varepsilon_{col}=0.3$ mm. interaction 가중 kernel 폭 $\sigma=13$ cm.
  - solver: trust-region SQP(Gauss–Newton Hessian, 제약 선형화), 결정변수 = 로봇 속도 증분 $\delta v$ + 물체당 $\delta\xi_o\in\mathbb{R}^6$; 첫 frame 50회, 이후 warm start 6회; Pinocchio 해석 Jacobian + ProxQP.
- **학습 요소 / 데이터**: retargeting 은 학습 없음. 평가: AMASS(CMU, SFU) 2,027 motion, OMOMO 4,421 sequence, 자체 2-object RGB-D sequence(pnp14). 하류 RL whole-body policy.
- **Hardware**: Unitree G1 실기(양손 box pick-and-place 등). 연산: AMD Threadripper PRO 7955WX 단일 코어.
- **연산 시간**: 비최적화 Python 구현으로 median **21.5 ms/frame**(locomotion), **63.8 ms/frame**(object carrying). 같은 sequence 에서 OmniRetarget 470 / 749 ms, GMR 3.2 / 2.5 ms.
- **정확도**: OMOMO 에서 robot–object interaction Jaccard **87 %**, depth error **8.7 mm** (OmniRetarget 28 %, 29.3 mm). pnp14 RL: 수정한 학습 설정에서 성공률 48 %(25 cm object termination).
- **단일 RGB-D 적용성**: 저자 스스로 "own two-object RGB-D sequence" 를 평가에 포함 → RGB-D 로 얻은 사람+물체 데이터에 적용한 사례가 있다(취득·재구성 세부는 본 조사에서 확인하지 않음). 물체 mesh/SDF 가 필요.
- **PiPER 6-DoF 에 필요한 변경 (본 조사자의 평가)**: **"물체 pose 도 결정변수로 둔다"** 는 점이 조립에 유용하다 — 사람이 보여준 부품 궤적을 로봇의 도달 범위·자세 한계에 맞게 조금 바꾸되 부품 간 상대 관계(삽입 축 정렬 등)는 보존하는 정식화로 쓸 수 있다. 20–60 ms/frame 은 저자도 "online retargeting 을 향한 추가 최적화가 필요"하다고 한 수준이지만, 고정 base 6-DoF 팔 2대 + 물체 2개는 humanoid 보다 문제 규모가 훨씬 작다. parallel gripper 에서는 probe 를 jaw 내면에만 두면 된다. SDF 사전 계산이 필요하므로 부품 CAD 가 있어야 한다.
- **코드 / 라이선스**: 공개 여부 본문에서 확인되지 않음 / N/A.
- **한계 (저자)**: 실시간 미달(구현 최적화 필요); 사람 part ↔ 로봇 link 대응은 수동 지정.

#### Kallakuri 2026 — "Retargeting the Object, Not the Hand" [Kallakuri2026ObjectNotHand]

- **서지**: Nagasrikanth Kallakuri, "Human Demonstrations as Post-Training Data for Any Robot Body: Retargeting the Object, Not the Hand," arXiv:2610.20351, 2026-10-14 (16 pages + 56-page supplement). 소속: Dxtr AI Co. (단독 저자이자 창업자).
- **분류**: arXiv-only (기업 단독 저자 technical paper; peer review 미확인).
- **링크**: https://arxiv.org/abs/2610.20351 · 결과 일부 열람 https://playground.dxtr.co · GitHub: N/A.
- **출처 범위**: **full text (arXiv HTML)** §2, §5, §10 및 Table 5.
- **문제 / 한계 (저자)**: 사람 demonstration 은 주로 VLA pretraining 에만 쓰이고 target embodiment 의 post-training 데이터로 쓰기 어렵다. 손 경로를 복사하면 몸이 바뀌는 순간 ground truth 가 사라진다 — "저가 팔의 jaw gripper 에 scaling 한 손 경로는 그 팔이 무엇을 해야 하는지에 대한 추측"이며, 로봇 간 비교도 불가능하다. 기존 pipeline 은 실패·폐기된 episode 를 조용히 버린다.
- **핵심 아이디어**: 손이 아니라 **물체의 motion** 을 retarget. 휴대폰 capture 로부터 body-free record — 물체 pose 시계열(미터 단위, 재scaling 없음), contact interval, 재구성된 3D object, support plane·scene bound — 를 만들고, URDF + 짧은 descriptor 로 주어진 임의의 로봇을 이 record 에 대해 풀어 시뮬레이션에서 물체 경로 재현 여부로 채점. 각 (robot, episode) 쌍에 pass / named failure / **refusal**(동작 생성 전에 이유와 함께 거부) 중 하나를 부여.
- **Pipeline**: capture → record → (per robot) 기하적 grasp 후보 생성(friction cone half-angle 21.8° at $\mu=0.40$, 학습 모델 없음) → **sweep coverage**(demonstrated path 중 strict IK 로 풀리는 비율)로 grasp 순위 → frame 별 EE target 을 damped least squares 로 풀이(팔 체인 joint 만 사용, 나머지는 고정) → kinematic replay(물체를 grasp link 에 부착) → tube 채점.
- **핵심 수식 / 기준**: 물체 경로 오차 tube = 위치 ±50 mm, 자세 ±15°; scored contact frame 의 **85 % 이상**이 tube 안이고 failure mode 가 없으면 pass. (형식적 수식보다는 기준값 위주; 세부 상수는 supplement §S1 — 본 조사 미열람.)
- **학습 요소**: 없음(grasp 후보도 기하적).
- **Hardware**: 휴대폰 capture(부착물 없음). 로봇은 **시뮬레이션**: Franka Panda(7), PR2(7), myCobot 280(6), Unitree G1(7, multi-finger), UR5e(6), Apptronik Apollo(7, welded hand), Fanuc LR Mate 200iD(6), SO-101(5). 실기 실험 없음(저자: sim-to-robot 은 별도 질문).
- **연산 시간**: N/A.
- **정확도 / 결과**: 42 capture × 8 robot 중 157 쌍 — pass 31.2 %, fail 52.2 %, refused 14.0 %, unauditable 2.5 % (kinematic feasibility, in simulation). refusal 을 무시하고 실행한 13쌍은 13/13 실패. grasp 를 sweep coverage 로 순위 매기면 33 % 의 쌍이 pass, grasp quality 로 순위 매기면 13 % 가 pass(§6.2). 로봇의 description 만으로 결과를 예측하는 것은 추측보다 거의 낫지 않다고 보고(§6.4).
- **단일 RGB-D 적용성**: capture 장치는 휴대폰이다(본문 비교표에서 타 방법은 "RGB-D human video" 로 분류). 단일 RGB-D 카메라로 물체 6D pose + contact interval 을 얻을 수 있으면 같은 record 를 구성할 수 있다(본 조사자의 평가). rigid object 가정이 필수.
- **PiPER 6-DoF 에 필요한 변경 (본 조사자의 평가)**: 본 프로젝트(저가 6-DoF + parallel jaw)와 문제의식이 가장 가깝다. (1) 6-DoF·5-DoF 저가 팔(myCobot 280, SO-101)이 대상에 포함되어 있고, "wrist 가 모든 자세에 도달하지 못하면 위치를 추종하고 달성한 자세를 보고한다"는 처리 규칙이 있다 — PiPER 의 orientation 한계에 대한 실용적 fallback. (2) **refusal 사전 판정**(jaw stroke < 물체 폭, reach < sweep 등)은 teleoperation 에서도 "이 grasp 로는 이후 궤적을 못 따라간다"는 사전 경고로 쓸 수 있다. (3) grasp 를 sweep coverage 로 고르는 것은 6-DoF 팔의 좁은 dexterous workspace 에서 특히 중요하다. (4) 단, offline·kinematic 수준이고 양손 간 물체 전달(hand-to-hand transfer)은 "object not rigid" 로 **거부**되므로 양팔 조립에는 확장이 필요하다. (5) tube ±50 mm / ±15° 는 조립 정밀도와 거리가 멀다.
- **코드 / 라이선스**: 코드 공개 여부 N/A. 일부 episode 결과는 playground 사이트에서 열람 가능하다고 기술. 논문 라이선스 CC BY 4.0.
- **한계 (저자)**: 결과는 kinematic(접촉 물리·jaw 폐합은 상위 tier); 단일 시연자 42 capture(19.2분)로 모집단 비율 추정 불가; rigid object 만; deformable·hand-to-hand transfer 거부; mobile base 는 torso 고정으로 풀이.

#### DexMV — 영상에서 hand·object pose 를 뽑아 robot demonstration 으로 변환 (초기 대표 사례) [Qin2022DexMV]

- **서지**: Yuzhe Qin, Yueh-Hua Wu, Shaowei Liu, Hanwen Jiang, Ruihan Yang, Yang Fu, Xiaolong Wang, "DexMV: Imitation Learning for Dexterous Manipulation from Human Videos," arXiv:2108.05877 (v1 2021-08-12, 최신 2022-07-06).
- **분류**: arXiv 로만 확인(게재 venue 는 본 조사에서 arXiv 페이지로 확인되지 않음 → 미검증 목록 참조). **링크**: https://arxiv.org/abs/2108.05877 · project https://yzqin.github.io/dexmv
- **출처 범위**: **초록만**.
- **핵심 (초록)**: (i) multi-finger hand 의 dexterous manipulation 시뮬레이션과 (ii) 같은 작업을 하는 사람 손 영상을 기록하는 vision 시스템으로 구성된 platform. 영상에서 **3D hand pose 와 object pose** 를 추출하고 demonstration translation 으로 robot demonstration 으로 변환, 여러 imitation learning 알고리즘을 benchmark. demonstration 이 RL 단독으로는 못 푸는 작업을 풀게 함.
- **수식 / hardware / rate / 정확도 / 코드·라이선스 / 한계**: N/A (초록만 확인).
- **PiPER 관련 (본 조사자의 평가)**: "영상에서 hand pose 와 object pose 를 **함께** 추출한다"는 구성의 초기 대표 사례로, object-centric 계열의 출발점으로 인용할 만하다. parallel gripper 조립에는 hand→gripper 변환부가 달라지므로 구조적 참조에 그친다.

#### 소결: object-centric 계열에서 본 프로젝트로 가져올 것 (본 조사자의 평가)

- **보존 대상의 계층**: (1) 부품 간 상대 pose(조립의 본질) > (2) 부품의 절대 pose 궤적 > (3) gripper–부품 상대 pose(grasp 후 고정) > (4) 사람 손목 pose > (5) 사람 elbow/arm configuration. (1)–(3)은 [Kallakuri2026ObjectNotHand]·[Besset2026OTRetarget] 의 관점, (4)–(5)는 앞 절들의 관점이다. PiPER 6-DoF 에서는 (1)–(3)이 6D 를 모두 소모하므로 (5)는 IK branch 선택으로만 반영된다.
- **표현**: 상호작용 량은 물체 local frame 에서 표현한다([Yang2025OmniRetarget] 부록). 사람 motion 을 로봇 크기로 scaling 하지 말고 물체 기준 true scale 을 유지한다([Spinola2026DexOAK], [Besset2026OTRetarget], [Kallakuri2026ObjectNotHand] 공통).
- **실시간성**: 네 방법 모두 offline 데이터 생성용이다(OTRetarget 20–60 ms/frame, DexOAK 학습 retargeter 108.9 Hz 가 online 에 가장 가깝다). teleoperation 에서는 "RGB-D 물체 pose tracking → 고정 ${}^{obj}T_{grip}$ → 6D IK" 의 단순 경로가 현실적이며, 위 논문들의 cost 는 사전 검증(reachability/refusal)과 사후 보정에 쓰는 것이 타당하다.
- **전제 조건**: rigid 부품, 부품 mesh/CAD, 단일 RGB-D 로의 6D pose tracking(gripper·손에 의한 occlusion 이 주된 위험).

---

## 4. 최적화 기반 retargeting / IK, bimanual retargeting, 정밀 teleoperation 보조 기법

<!-- 03_retargeting.md : 최적화 기반 retargeting / IK, bimanual retargeting, 정밀 teleoperation 보조 기법 -->
<!-- 조사 기준일: 2026-11-25. 서지 정보는 arXiv abs 페이지, Crossref API, PMLR proceedings, PubMed, 공식 GitHub README/LICENSE(raw.githubusercontent.com), PyPI JSON으로 대조하였다. -->
<!-- 표기 규칙: "N/A" = 원 출처에 해당 항목이 보고되지 않았거나 본 조사에서 원문으로 확인하지 못함. "(본 조사자의 평가)" = 출처에 없는 조사자의 기술적 판단. -->

### 최적화 기반 retargeting / IK

이 절의 방법들은 공통적으로 "사람 쪽에서 얻은 task-space 목표(손목 pose, keypoint 위치/방향 벡터)를 로봇 joint 공간의 최적화 문제로 푼다"는 구조를 가진다. 차이는 (i) 목표를 무엇으로 정의하는가(end-effector pose / keypoint 위치 / keypoint 벡터), (ii) 전역 비선형 최적화인가 1차 선형화한 differential IK(QP)인가, (iii) 제약을 hard constraint로 두는가 가중합 목적함수로 "relax"하는가이다. PiPER와 같은 6-DoF 팔은 6차원 pose task에 대해 여유 자유도가 0이므로, (iii)의 선택이 실제 거동을 좌우한다 (본 조사자의 평가).

요약 비교표 (세부 근거는 각 항목 참조):

| 항목 | 목표 정의 | 풀이 방식 | 제약 처리 | 보고된 계산 시간 | 코드 / 라이선스 |
|---|---|---|---|---|---|
| AnyTeleop / dex-retargeting | 손: keypoint vector, 팔: 손목 6D pose | 손: NLopt SLSQP, 팔: CuRobo motion generation | joint limit(bound), 충돌(CuRobo) | retargeting 9±7 ms, motion 8±3 ms (desktop) | dex-retargeting MIT |
| GMR | key body 위치 + 방향 | mink differential IK, 2단계 | joint limit, (repo) velocity limit | N/A (논문), README는 real-time 주장 | MIT |
| PHC/H2O 계열 | 12개 joint 위치 | SMPL shape fitting + Adam gradient descent | 휴리스틱 필터 + sim-to-data | N/A (offline) | PHC: BSD 3-Clause Clear |
| mink / pink | frame/posture/CoM task | QP 기반 differential IK | 위치/속도 limit, 충돌 limit | N/A (README) | Apache-2.0 |
| RelaxedIK / CollisionIK / RangedIK | EE pose + smoothness + 충돌 등 가중합 | 비선형 최적화 (SLSQP / PANOC) | groove/swamp loss로 relax, joint bound | RelaxedIK 평균 17 ms | MIT |
| xr_teleoperate / Open-TeleVision / Bunny-VisionPro | 양 손목 6D pose | Pinocchio+CasADi(IPOPT) / CLIK / 가중 최적화 | joint bound, (Bunny) 특이점·충돌 cost | Bunny: IK only 0.74 ms, 전체 15.93 ms | Apache-2.0 / Apache-2.0 / MIT |

---

#### AnyTeleop / dex-retargeting

- **서지**: Yuzhe Qin, Wei Yang, Binghao Huang, Karl Van Wyk, Hao Su, Xiaolong Wang, Yu-Wei Chao, Dieter Fox, "AnyTeleop: A General Vision-Based Dexterous Robot Arm-Hand Teleoperation System", Robotics: Science and Systems (RSS) 2023. arXiv:2307.04577. [qin2023anyteleop]
- **분류**: peer-reviewed conference (RSS 2023; arXiv comment 및 dex-retargeting README의 BibTeX로 확인).
- **링크**: 논문 https://arxiv.org/abs/2307.04577 , 프로젝트 https://yzqin.github.io/anyteleop/ , 코드(retargeting 부분) https://github.com/dexsuite/dex-retargeting [dexretargeting2023]
- **다루는 문제**: 카메라만으로 arm-hand 로봇을 teleoperation하되, 특정 로봇/시뮬레이터/카메라 구성에 종속되지 않는 단일 시스템.
- **저자가 말하는 기존 방법의 한계**: 기존 vision 기반 teleoperation 시스템은 특정 로봇 모델과 배치 환경에 맞춰 설계되어 로봇 종류와 환경이 늘어나면 확장되지 않는다. DexPilot [handa2020dexpilot]의 팔 제어는 Riemannian Motion Policy(RMP)의 가속도장에 의존하는데, "특정 end-effector pose를 향한 가속도는 자연스러운 궤적을 보장하지 않는다"고 서술한다. 또한 비교 대상인 Qin et al.의 이전 시스템은 팔 궤적을 retargeting으로 생성하여 self-collision이 발생할 수 있다고 지적한다.
- **핵심 아이디어 / 파이프라인**: teleoperation server가 4개 모듈로 구성된다.
  1. Hand pose detection: 입력 RGB 또는 RGB-D → 출력 (a) 손목 frame 기준 finger keypoint 위치, (b) 카메라 frame 기준 손목 6D pose. Finger keypoint는 MediaPipe(21개 3D keypoint, CPU real-time). RGB-D인 경우 keypoint pixel의 depth로 카메라 frame 3D 위치를 얻고 PnP로 손목 pose 추정. RGB only인 경우 FrankMocap 방식의 weak-perspective scale 예측 network를 추가.
  2. Detection fusion: 다중 카메라일 때, 첫 $N=50$ frame의 손 검출로 카메라 간 상대 회전($SO(3)$)을 auto-calibration하고, SMPL-X hand shape parameter의 초기 평균 대비 오차를 신뢰도로 써서 가장 신뢰도 높은 카메라의 **상대 운동(relative motion)** 을 선택한다. 저자는 "RGB only에서 절대 위치는 부정확하지만 연속 frame 간 상대 운동은 더 강건하다"고 명시한다. 이 때문에 extrinsic calibration이 필요 없다.
  3. Hand pose retargeting: finger keypoint → 로봇 hand joint position (아래 식).
  4. Motion generation: 손목 Cartesian pose(25 Hz) → collision-free joint-space trajectory(120 Hz). **CuRobo** [sundaralingam2023curobo]를 사용하며, 생성된 궤적은 시뮬레이션/실제 로봇의 impedance controller가 실행한다.
- **핵심 수식** (논문 Eq. 1, vector retargeting):
  $$\min_{q_t}\ \sum_{i=0}^{N}\left\lVert \alpha\, v_t^{i} - f_i(q_t)\right\rVert^2 + \beta \left\lVert q_t - q_{t-1}\right\rVert^2 \quad \text{s.t.}\quad q_l \le q_t \le q_u$$
  - $q_t\in\mathbb{R}^{n}$ [rad]: 시각 $t$의 로봇 hand joint position ($n$ = hand DoF).
  - $v_t^{i}\in\mathbb{R}^{3}$ [m]: 검출된 사람 손 keypoint로 계산한 $i$번째 keypoint vector (예: 손목→fingertip, fingertip→fingertip).
  - $f_i(\cdot):\mathbb{R}^{n}\to\mathbb{R}^{3}$ [m]: 로봇 hand의 $i$번째 keypoint vector를 주는 forward kinematics.
  - $\alpha\in\mathbb{R}$ [무차원]: 사람-로봇 손 크기 차이를 보정하는 scaling factor.
  - $\beta\in\mathbb{R}$: temporal smoothness penalty 가중치 [논문에 단위 미기재; 식 형태상 m$^2$/rad$^2$].
  - $q_l, q_u\in\mathbb{R}^{n}$ [rad]: joint 하한/상한.
  - 논문은 "이 모듈은 로봇 hand만 고려한다"고 명시한다. 즉 팔은 이 최적화에 들어가지 않는다.
- **dex-retargeting 라이브러리의 세 optimizer** (`src/dex_retargeting/optimizer.py`, main 브랜치를 직접 읽어 확인):
  - `PositionOptimizer`: 로봇 link 위치와 목표 keypoint 위치 사이의 Huber(SmoothL1, 기본 `huber_delta=0.02`) 거리 + `norm_delta=4e-3` 가중의 이전 해와의 차이 제곱. README는 hand-object pose dataset의 offline 후처리(DexMV 류) 용도로 안내.
  - `VectorOptimizer`: 위 Eq. 1의 구현. 제곱 오차 대신 Huber loss를 쓰고, `scaling`($\alpha$) 기본 1.0. README는 영상 기반 teleoperation 용도로 안내.
  - `DexPilotOptimizer`: DexPilot [handa2020dexpilot]식 비용. fingertip 간 거리가 `project_dist=0.03` m 미만이면 "projected" 상태로 전환하고 `escape_dist=0.05` m 초과 시 해제하는 hysteresis를 두며, projected 상태의 벡터에 큰 가중치(코드상 200, 400)를 준다 (`eta1=1e-4`, `eta2=3e-2`). 코드 주석에 "원 DexPilot과 달리 제곱 거리 대신 Huber loss를 쓴다"고 적혀 있다.
  - 세 optimizer 모두 NLopt의 `LD_SLSQP`를 사용하고 joint limit은 bound로 처리한다.
- **학습 요소 / 학습 데이터**: retargeting과 motion generation 자체에는 없음. 인식 단계에서 MediaPipe hand detector와 (RGB only일 때) weak-perspective scale 예측 network, SMPL-X shape 예측을 사용. 이들의 학습 데이터는 논문 본문에서 N/A.
- **하드웨어 / 계산 시간** (논문 Table II; 모든 모듈을 한 컴퓨터에서 동시 실행):

  | 모듈 | Desktop (RTX 3090, i9-10980XE) | Laptop (RTX 2070, i7-8750) |
  |---|---|---|
  | Hand pose (RGB) | 26±5 ms | 34±5 ms |
  | Hand pose (RGB-D) | 27±5 ms | 35±5 ms |
  | Fusion | 1±0 ms | 1±0 ms |
  | Retargeting | 9±7 ms | 10±9 ms |
  | Motion | 8±3 ms | 11±5 ms |

  hand pose detection 설계 최대 주파수 25 Hz, motion generation 권장 120 Hz. 저자는 모든 모듈을 한 컴퓨터에서 돌리면 120 Hz 달성이 어려웠고, 제어 모듈을 별도 머신에 두어 해결했다고 적는다. End-to-end latency는 N/A.
- **정량 결과 / 실제 로봇 실험**: XArm6 + Allegro hand, Intel RealSense 카메라 1대로 Robotic Telekinesis의 10개 과제를 과제당 10회 수행. 성공률 AnyTeleop / Telekinesis(해당 논문 보고값): Pickup Box 1.0/0.9, Pickup Fabric Toy 1.0/0.9, Box Rotation 0.6/0.6, Scissor Pickup 0.8/0.7, Cup Stack 0.9/0.6, Two Cup Stacking 0.7/0.3, Pouring Cubes 0.7/0.7, Cup Into Plate 1.0/0.8, Open Drawer 1.0/0.9, Open Drawer and Pickup 0.9/0.6. SAPIEN 시뮬레이션에서 50개 demonstration으로 DAPG를 학습했을 때 arm-hand 과제 성공률(%) Relocate 70.0±9.8, Flip Mug 53.7±24.0, Open Door 79.7±15.5. 위치 정확도(mm) 지표는 N/A.
- **단일 RGB-D 카메라 적용 가능성**: 직접 해당한다. 실제 로봇 실험과 imitation learning 실험 모두 단일 카메라(실험은 단일 RealSense, baseline 비교는 단일 RGB-D) 설정이다. 단, 손 pose만 추적하므로 elbow/상완 정보는 사용하지 않는다.
- **PiPER 6-DoF 적용 시 필요한 변경 (본 조사자의 평가)**:
  - hand retargeting(Eq. 1)은 parallel gripper에는 과하다. thumb–index fingertip 거리 하나를 gripper stroke로 사상하는 1차원 mapping으로 대체하거나, Open-TeleVision처럼 gripper용 vector optimizer 설정을 쓰는 정도면 충분하다.
  - 팔 쪽은 CuRobo(GPU 필요)를 그대로 쓰거나, 장애물이 단순하다면 mink/pink류 QP differential IK로 대체할 수 있다. 6-DoF 팔은 여유 자유도가 없어 CuRobo의 "자연스러운 궤적" 이점이 nullspace가 아니라 궤적 시간 최적화/충돌 회피에서만 나온다.
  - AnyTeleop의 "초기 frame 대비 상대 운동" 방식은 extrinsic calibration 오차에 둔감하다는 장점이 있으나, 정밀 조립에서는 누적 drift를 clutch/재초기화로 관리해야 한다(정밀 teleoperation 절 참조).
  - 양팔 구성은 AnyTeleop에서는 "operator 2명이 각자 로봇 1대"의 collaborative 설정으로만 다뤄지며 한 사람의 양손 → 양팔 결합은 다루지 않는다.
- **코드 / 라이선스**: dex-retargeting은 MIT License (LICENSE 파일: "The MIT License (MIT) Copyright (c) 2023 Yuzhe Qin"). PyPI 최신 버전 0.5.0 (2025-04-05 업로드; numpy >= 2.0 지원). AnyTeleop 전체 시스템(검출·fusion·CuRobo 연동 server)의 공개 저장소는 본 조사에서 확인하지 못함.
- **한계 / 실패 사례** (논문 Sec. VIII): (i) 빠른 손 동작에서 tracking loss가 발생하여 정지 후 재검출이 일어난다(대책: operator가 천천히 움직임). (ii) self-occlusion 시 hand pose가 불안정하다(대책: 다중 카메라). README FAQ는 URDF parser마다 joint 순서가 다르므로 joint name으로 명시적으로 매핑하라고 경고한다.

---

#### GMR (General Motion Retargeting)

- **서지**: João Pedro Araújo, Yanjie Ze, Pei Xu, Jiajun Wu, C. Karen Liu, "Retargeting Matters: General Motion Retargeting for Humanoid Motion Tracking", 2026 IEEE International Conference on Robotics and Automation (ICRA), pp. 6097–6104, DOI 10.1109/ICRA57385.2026.11697263. arXiv:2510.02252 (2025-10-02). [araujo2026gmr]
- **분류**: peer-reviewed conference. ICRA 2026 게재는 Crossref DOI 레코드(제목·저자 5인·쪽수 일치)로 확인하였다. arXiv abs 페이지와 저장소 README의 BibTeX는 여전히 arXiv preprint로만 표기되어 있다.
- **링크**: 논문 https://arxiv.org/abs/2510.02252 , 프로젝트 https://jaraujo98.github.io/retargeting_matters , 코드 https://github.com/YanjieZe/GMR
- **다루는 문제**: 사람 motion을 humanoid reference trajectory로 변환하는 retargeting 품질이 RL motion tracking policy의 성능에 미치는 영향의 정량 평가, 그리고 artifact를 줄이는 retargeting 방법.
- **저자가 말하는 기존 방법의 한계**: retargeting에서 생긴 foot sliding, self-penetration, 물리적으로 불가능한 동작이 reference에 그대로 남고, 이를 RL policy가 reward engineering과 domain randomization으로 보정하도록 방치된다. PHC 방식은 contact 상태를 고려하지 않아 floating, foot sliding, 바닥 관통이 생기며, SMPL은 사람 몸 표현이라 형태 차이가 큰 로봇을 잘 덮지 못한다. ProtoMotions 방식은 전역 axis-aligned scaling을 쓴다.
- **파이프라인 (5단계)**:
  1. Human–robot key body matching: 사용자 정의 mapping $\mathcal{M}$ (torso, head, legs, feet, arms, hands)과 위치/방향 오차 가중치.
  2. Cartesian rest pose alignment: rest pose에서 사람 body 방향이 로봇 body 방향과 일치하도록 방향 offset(일부 body는 위치 offset도) 부여.
  3. Non-uniform local scaling (논문 Eq. 2, 3).
  4. Rotation constraint 중심의 1단계 IK (Eq. 4, 5).
  5. Rotation + translation constraint의 2단계 fine-tuning IK (Eq. 6).
  - 입력: 사람 skeleton의 body pose 시퀀스 (BVH, SMPL(-X) 등). 출력: 로봇 generalized coordinate $\mathbf{q}$ (root translation, root rotation, joint 값) 시퀀스.
- **핵심 수식**:
  - Scaling (Eq. 2):
    $$\mathbf{p}_b^{\text{target}} = \frac{h}{h_{\text{ref}}}\, s_b\left(\mathbf{p}_j^{\text{source}} - \mathbf{p}_{\text{root}}^{\text{source}}\right) + \frac{h}{h_{\text{ref}}}\, s_{\text{root}}\,\mathbf{p}_{\text{root}}^{\text{source}}$$
    - $\mathbf{p}_b^{\text{target}}\in\mathbb{R}^3$ [m]: 로봇 key body $b$의 목표 위치. $\mathbf{p}_j^{\text{source}}\in\mathbb{R}^3$ [m]: 대응하는 사람 body $j$의 위치. $\mathbf{p}_{\text{root}}^{\text{source}}\in\mathbb{R}^3$ [m]: 사람 root 위치.
    - $h$ [m]: source skeleton의 키. $h_{\text{ref}}$ [m]: scaling factor 설정 시 가정한 기준 키.
    - $s_b$ [무차원]: body $b$별 local scale factor. $s_{\text{root}}$ [무차원]: root translation scale. 저자는 root translation을 균일 scale로 처리하는 것이 foot sliding 방지에 결정적이라고 서술한다.
  - 1단계 (Eq. 4):
    $$\min_{\mathbf{q}}\ \sum_{(i,j)\in\mathcal{M}} (w_1)^{R}_{i,j}\left\lVert R_i^{h}\ominus R_j(\mathbf{q})\right\rVert_2^2 + \sum_{(i,j)\in\mathcal{M}_{\text{ee}}} (w_1)^{p}_{i,j}\left\lVert \mathbf{p}_i^{\text{target}} - \mathbf{p}_j(\mathbf{q})\right\rVert_2^2 \quad\text{s.t.}\quad \mathbf{q}^{-}\le\mathbf{q}\le\mathbf{q}^{+}$$
    - $\mathbf{q}\in\mathbb{R}^{n_q}$: 로봇 generalized coordinate (root 위치 [m], root 방향, joint 각 [rad]).
    - $R_i^{h}\in SO(3)$: 사람 body $i$의 방향. $R_j(\mathbf{q})\in SO(3)$, $\mathbf{p}_j(\mathbf{q})\in\mathbb{R}^3$ [m]: forward kinematics로 얻은 로봇 body $j$의 방향/위치.
    - $R_i\ominus R_j\in\mathbb{R}^3$ [rad]: 두 방향 차이의 exponential-map(회전 벡터) 표현.
    - $\mathcal{M}_{\text{ee}}\subset\mathcal{M}$: end-effector(손, 발)만의 부분집합. $(w_1)^{p}_{i,j}, (w_1)^{R}_{i,j}\ge 0$: 1단계 위치/방향 가중치.
    - $\mathbf{q}^{-},\mathbf{q}^{+}$: joint 하한/상한. 저자는 "비인간적 동작을 피하려면 이 범위를 더 좁혀야 할 때가 있다"고 적는다.
  - mink로 푸는 differential IK (Eq. 5):
    $$\min_{\dot{\mathbf{q}}}\ \left\lVert e(\mathbf{q}) + J(\mathbf{q})\,\dot{\mathbf{q}}\right\rVert_W^2 \quad\text{s.t.}\quad \mathbf{q}^{-}\le \mathbf{q}+\dot{\mathbf{q}}\,\Delta t\le\mathbf{q}^{+}$$
    - $e(\mathbf{q})\in\mathbb{R}^{m}$: Eq. 4의 오차를 쌓은 벡터 ($m$ = task 차원 합). $J(\mathbf{q})=\partial e/\partial\mathbf{q}\in\mathbb{R}^{m\times n_v}$. $\dot{\mathbf{q}}\in\mathbb{R}^{n_v}$ [rad/s, root는 m/s]. $W\in\mathbb{R}^{m\times m}$: 가중치 행렬. $\Delta t$ [s]: solver parameter이며 reference frame 간격과 같을 필요가 없다.
    - 수렴 조건: cost 변화 < 0.001 또는 최대 10회 반복.
  - 2단계 (Eq. 6)는 1단계 해를 초기값으로, 다른 가중치 $(w_2)$를 쓰며 **모든** key body의 위치 오차를 포함한다.
  - 시퀀스 적용: frame별 순차 적용, 이전 frame 해를 초기값으로 사용. 전체 후 FK로 최소 body 높이를 구해 global translation에서 빼 floating/관통을 보정.
- **학습 요소**: retargeting 자체에는 없음. 평가에 쓰인 tracking policy는 BeyondMimic으로 학습(RL).
- **하드웨어 / 계산 시간**: 평가는 IsaacSim(학습), MuJoCo/ROS(sim2sim), 대상 로봇 Unitree G1. Retargeting 처리 속도는 논문 본문에서 N/A. README는 "real-time high-quality retargeting"과 TWIST teleoperation 지원을 특징으로 내세우지만 수치는 제시하지 않는다.
- **정량 결과**: LAFAN1 부분집합 21개 motion. 11개 motion은 모든 retargeting 방법에서 성공률 98% 초과. 차이가 나는 예: "Dance 1/2"에서 PHC는 sim2sim 0%, GMR은 100%; "Run (stop & go)" sim2sim에서 PHC 74, GMR 100, ProtoMotions 26, Unitree 100. GMR의 약점: "Dance 5"에서 sim 96, sim-dr 92.75, sim2sim 51 (허리 roll/pitch 값의 급격한 jump가 원인이라고 저자가 분석). User study($N=20$)에서 GMR은 PHC, ProtoMotions보다 원본에 충실하다고 평가되었고 Unitree 데이터보다는 낮았다. 실제 로봇 실험 결과는 본문 발췌 범위에서 N/A (평가는 시뮬레이션 중심).
- **단일 RGB-D 카메라 적용 가능성**: 저장소가 2025-09-16부터 GVHMR(monocular video → SMPL)을 입력으로 지원한다고 README에 기재. 다만 이는 전신 humanoid용이며 손목 6D 정밀도는 보장하지 않는다.
- **PiPER 6-DoF 적용 시 필요한 변경 (본 조사자의 평가)**:
  - GMR의 설계 대상은 floating-base humanoid다. 고정 base 6-DoF 팔 2대에는 root 관련 항(root scaling, 높이 보정)이 불필요하다.
  - 가져올 만한 요소는 (a) body별 non-uniform scaling(상완/전완 길이 비율이 PiPER link 길이와 다르므로 손목 위치 scale과 elbow 위치 scale을 분리), (b) "방향 먼저, 위치 나중"의 2단계 가중치 schedule, (c) 이전 frame 해 warm start이다.
  - 6-DoF에서 손목 pose(6D) + elbow 위치(3D)를 모두 task로 주면 over-constrained가 되므로 elbow 항은 낮은 가중치의 soft task로만 둘 수 있다.
  - mink 기반이므로 MuJoCo MJCF 모델이 필요하다(PiPER MJCF 유무는 본 조사 범위 밖).
- **코드 / 라이선스**: MIT (LICENSE 파일 및 README 명시). README 배지 버전 0.2.0. 2026-01-12 기준 17종 humanoid 지원, 2025-08-24부터 velocity limit 기본 활성(`use_velocity_limit=True`, 기본 $3\pi$ rad/s)이라고 README에 기재.
- **한계 / 실패 사례**: 드물게 joint 값의 급격한 jump가 발생(Dance 5). reference의 시작 frame이 policy 성능에 크게 영향(Table III: "Walk 2" 시작 frame 0에서 GMR 64%, frame 7에서 100%). 충돌(self-intersection)은 최적화에 명시적으로 포함되지 않는다(논문 식 기준).

---

#### PHC-style keypoint position matching (PHC / H2O / OmniH2O)

- **서지**:
  - Zhengyi Luo, Jinkun Cao, Alexander Winkler, Kris Kitani, Weipeng Xu, "Perpetual Humanoid Control for Real-time Simulated Avatars", ICCV 2023, pp. 10861–10870. arXiv:2305.06456. [luo2023phc]
  - Tairan He, Zhengyi Luo, Wenli Xiao, Chong Zhang, Kris Kitani, Changliu Liu, Guanya Shi, "Learning Human-to-Humanoid Real-Time Whole-Body Teleoperation", IROS 2024, pp. 8944–8951. arXiv:2403.04436. [he2024h2o]
  - Tairan He, Zhengyi Luo, Xialin He, Wenli Xiao, Chong Zhang, Weinan Zhang, Kris M. Kitani, Changliu Liu, Guanya Shi, "OmniH2O: Universal and Dexterous Human-to-Humanoid Whole-Body Teleoperation and Learning", CoRL 2024, PMLR 270:1516–1540. arXiv:2406.08858. [he2024omnih2o]
- **분류**: 셋 다 peer-reviewed conference (Crossref / PMLR로 확인).
- **링크**: https://arxiv.org/abs/2305.06456 , https://arxiv.org/abs/2403.04436 , https://arxiv.org/abs/2406.08858 , 코드 https://github.com/ZhengyiLuo/PHC , 프로젝트 https://omni.human2humanoid.com
- **다루는 문제**: PHC는 대규모 motion capture(AMASS)를 물리 시뮬레이션 avatar가 추종하도록 하는 RL controller. H2O/OmniH2O는 이를 실제 humanoid(Unitree H1)의 whole-body teleoperation으로 확장. 본 조사에서 관심 있는 부분은 이들이 공유하는 **retargeting 전처리**다.
- **기존 방법의 한계 (H2O 저자 서술)**: 사람과 humanoid는 kinematic 구조·체형·dynamics가 달라, 사람 local joint angle을 그대로 복사하면 kinematic tree 차이 때문에 end-effector 위치가 크게 어긋난다. 또한 naive하게 retarget한 데이터에는 humanoid가 수행 불가능한 motion이 다수 포함된다.
- **파이프라인 (H2O Sec. IV-A; OmniH2O는 "H2O와 유사한 retargeting 과정"을 쓴다고 명시)**:
  1. SMPL shape fitting: 사람–humanoid 간 대응이 있는 12개 joint를 선택하고, 공통 rest pose에서 joint 거리가 최소가 되도록 SMPL shape parameter에 gradient descent를 적용하여 humanoid 구조에 가장 가까운 체형 $\boldsymbol{\beta}'$를 찾는다.
  2. Keypoint 위치 matching: 원래의 translation $\mathbf{p}$와 pose $\boldsymbol{\theta}$에 fitted shape $\boldsymbol{\beta}'$를 적용해 body keypoint 위치를 얻고, 12개 joint 위치 차이를 Adam optimizer로 최소화하여 humanoid joint 값을 구한다.
  3. 휴리스틱 필터(예: 바닥에 앉는 동작 제거) 후, privileged motion imitator로 추종 불가능한 시퀀스를 걸러내는 "sim-to-data" 정제.
- **핵심 수식**: H2O 논문은 retargeting 목적함수를 식으로 적지 않고 문장으로만 기술한다. 문장을 식으로 옮기면 다음과 같다 (기호는 본 조사자가 부여; 원문에 식 번호 없음).
  $$\boldsymbol{\beta}' = \arg\min_{\boldsymbol{\beta}} \sum_{k=1}^{12}\left\lVert \mathbf{x}_k^{\text{SMPL}}(\boldsymbol{\beta},\boldsymbol{\theta}_{\text{rest}}) - \mathbf{x}_k^{\text{robot}}(\mathbf{q}_{\text{rest}})\right\rVert^2,\qquad \mathbf{q}_t^{*} = \arg\min_{\mathbf{q}_t}\sum_{k=1}^{12}\left\lVert \mathbf{x}_k^{\text{SMPL}}(\boldsymbol{\beta}',\boldsymbol{\theta}_t,\mathbf{p}_t) - \mathbf{x}_k^{\text{robot}}(\mathbf{q}_t)\right\rVert^2$$
  - $\boldsymbol{\beta}\in\mathbb{R}^{10}$: SMPL shape parameter [무차원]. $\boldsymbol{\theta}\in\mathbb{R}^{24\times 3}$ [rad]: SMPL pose parameter. $\mathbf{p}$ [m]: root translation.
  - $\mathbf{x}_k^{\text{SMPL}}, \mathbf{x}_k^{\text{robot}}\in\mathbb{R}^3$ [m]: $k$번째 대응 joint의 위치. $\mathbf{q}_t$: humanoid generalized coordinate (joint 각 [rad] 포함).
  - 노름의 종류와 가중치는 원문에서 N/A.
- **학습 요소 / 학습 데이터**: retargeting 최적화 자체는 학습이 아님. 이후 단계의 motion imitator는 RL로 학습하며 데이터는 AMASS(13k 시퀀스 → retarget 후 10k 시퀀스, H2O 기준).
- **하드웨어 / 계산 시간**: H2O 실제 배치는 Unitree H1, 1080p webcam(RGB) + HybrIK 3D pose estimator 30 Hz, 로봇 선속도 추정에 motion capture 50 Hz, 내장 센서 200 Hz. Retargeting 최적화의 처리 시간은 N/A (offline 전처리).
- **정량 결과**: retargeting 단독의 정확도 지표는 N/A. H2O는 fitted shape $\boldsymbol{\beta}'$ 사용 여부에 따른 정성 비교(미사용 시 "in-toed" 불안정 동작)를 Fig. 3으로 제시. GMR 논문 [araujo2026gmr]의 독립 평가에서 PHC retargeting은 "Dance 1", "Dance 2"에서 지면 관통(한 사례에서 60 cm) artifact가 있었고 해당 motion의 policy 성공률이 0%였다.
- **단일 RGB-D 카메라 적용 가능성**: H2O는 단일 RGB 카메라 + 3D pose estimator로 real-time teleoperation을 시연했다. 그러나 OmniH2O 저자는 H2O에 대해 "RGB 기반 pose 추정의 지연과 부정확성 때문에 단순 이동 과제만 지원하고 dexterous manipulation에 필요한 정밀도가 부족하다"고 평가하고 VR headset 입력으로 전환했다. 정밀 조립을 목표로 하는 본 프로젝트에 중요한 경고다.
- **PiPER 6-DoF 적용 시 필요한 변경 (본 조사자의 평가)**:
  - 이 계열은 "keypoint **위치**만 맞춘다"는 점이 본질이다. 6-DoF 팔 + gripper의 조립 작업에서는 tool 방향이 필수이므로 위치 전용 matching은 부적합하고, 최소한 손목 방향 항을 추가해야 한다(GMR이 바로 그 보완이다).
  - SMPL shape fitting은 "로봇의 link 길이 비율에 맞는 가상의 사람 체형을 먼저 구한다"는 발상으로, 어깨–팔꿈치–손목 3점만 쓰는 팔 retargeting에서는 상완/전완 길이 비율 scale 2개를 구하는 문제로 축소된다.
  - Adam 기반 batch 최적화는 offline 데이터셋 변환용이며 real-time 제어 loop에는 differential IK가 더 적합하다.
- **코드 / 라이선스**: PHC 저장소 LICENSE는 "BSD 3-Clause Clear License, Copyright (c) 2023 Carnegie Mellon University". H2O/OmniH2O 저장소(LeCAR-Lab/human2humanoid)의 LICENSE는 본 조사에서 main 브랜치 경로로 확인하지 못함(N/A).
- **한계**: contact 상태 미고려(floating, foot sliding, 관통; GMR 저자 지적), SMPL로 표현하기 어려운 형태의 로봇에 부적합, 방향 오차 미고려.

---

#### mink / pink / Pinocchio 와 QP 기반 differential IK

이 항목은 논문이 아니라 도구이므로 필드를 formulation / solver / limit / 언어 / 라이선스 / 버전 / 지원 로봇 / 속도로 조정한다.

**표준 formulation.** pink README가 적는 문제는 다음과 같다 [caron2026pink]:
$$\min_{v\in\mathfrak{c}}\ \sum_{\text{task } e}\left\lVert J_e(q)\,v + \alpha\, e(q)\right\rVert_{W_e}^2 \quad\text{s.t.}\quad v_{\min}(q)\le v\le v_{\max}(q)$$
- $q\in\mathcal{C}$: configuration (고정 base $n$-DoF 팔이면 $q\in\mathbb{R}^{n}$ [rad]).
- $v\in\mathfrak{c}$: configuration 공간의 tangent 속도 ($\mathbb{R}^{n}$ [rad/s]).
- $e(q)\in\mathbb{R}^{m_e}$: task residual (예: 위치 task면 $e=p^{\star}-p(q)$ [m], frame task면 6차원 [m, rad]).
- $J_e(q)=\partial e/\partial q\in\mathbb{R}^{m_e\times n}$: task Jacobian.
- $\alpha$: 오차 감쇠 gain ($J_e v=\dot e=-\alpha e$의 1차 오차 동역학; README는 범위와 단위를 명시하지 않는다. $v$가 [rad/s]이면 $\alpha$는 [1/s]).
- $W_e\in\mathbb{R}^{m_e\times m_e}$: task 가중치. pink 예제 주석은 position cost 단위를 [cost]/[m], orientation cost 단위를 [cost]/[rad]로 적는다. 즉 서로 다른 단위의 task를 공통 "cost" 단위로 환산하는 역할이다.
- $v_{\min}(q), v_{\max}(q)$: joint 위치 limit과 속도 limit을 한 step $\Delta t$ 기준의 속도 bound로 합친 것. 예(본 조사자의 표기): $v_{\max}=\min\{\dot q_{\max},\ (q_{\max}-q)/\Delta t\}$ (GMR Eq. 5의 $\mathbf{q}^-\le\mathbf{q}+\dot{\mathbf{q}}\Delta t\le\mathbf{q}^+$가 같은 형태).

단일 end-effector task에 damping을 더한 흔한 형태는 $\min_{\dot q}\ \lVert J\dot q - v^{\star}\rVert_W^2+\lambda\lVert\dot q\rVert^2$ 이며 ($J\in\mathbb{R}^{6\times n}$, $v^{\star}\in\mathbb{R}^{6}$ [m/s, rad/s], $\lambda>0$), limit이 없을 때의 해는 damped least-squares $\dot q=J^{\top}(JJ^{\top}+\lambda I)^{-1}v^{\star}$와 같다. 특이점 근처에서 damping으로 joint 속도 발산을 막는 발상의 표준 인용은 Nakamura & Hanafusa (1986) [nakamura1986dls]이고, 부등식(limit)을 task-priority 구조 안에 QP로 넣는 표준 인용은 Kanoun, Lamiraux & Wieber (IEEE T-RO 2011) [kanoun2011kinematic]와 Escande, Mansard & Wieber의 hierarchical QP (IJRR 2014) [escande2014hqp]이다. 이 세 문헌은 서지(Crossref)만 대조했으며 본문은 본 조사에서 열람하지 않았다.

**mink** [zakka2026mink]
- 저자/형태: Kevin Zakka, "Mink: Python inverse kinematics based on MuJoCo", software. README의 citation은 version 1.4.0, 2026년 10월, license Apache-2.0. PyPI 최신 1.4.0 (2026-11-01 업로드). 논문 형태 출판물은 확인되지 않음 → software citation으로만 분류.
- 링크: https://github.com/kevinzakka/mink , 문서 https://kevinzakka.github.io/mink/
- Formulation: "task(목표), limit(부등식), constraint(등식)"을 주면 매 step QP를 풀어 속도를 구하고, 이를 짧은 time step으로 적분해 다음 configuration을 얻는다 (README). pink의 직접 port라고 README Acknowledgements에 명시.
- Task: `FrameTask`, **`RelativeFrameTask`**(다른 frame 기준의 pose), `ComTask`, `PostureTask`, `LookAtTask`, `AxisAlignTask`, `EqualityConstraintTask`(MuJoCo equality로 closed chain), `DampingTask`, `KineticEnergyRegularizationTask`, `DofFreezingTask`.
- Limit: `ConfigurationLimit`(joint 위치), `VelocityLimit`, `FreeJointVelocityLimit`, `CollisionAvoidanceLimit`(geom 쌍 간; dm_robotics의 LSQP controller에서 가져옴).
- Constraint: task를 hard equality로 걸 수 있고, 실현 불가능하면 `NoSolutionFound`. `Elastic`으로 감싸면 L1 penalty로 완화되어 feasibility가 유지된다.
- Solver: `solve_ik(configuration, tasks, dt, "daqp")` 형태. README 예제는 DAQP.
- 언어: Python (frame transform과 frame task의 error/Jacobian은 native C 코드 사용이라고 README에 기재).
- 지원 로봇(예제): UR5e, Franka Panda, KUKA iiwa14, dual Panda, dual iiwa14, flying dual UR5e, Unitree G1, Shadow Hand, iiwa14+Allegro, Apptronik Apollo, Agility Cassie 등. MuJoCo 모델이 있으면 일반적으로 적용 가능.
- 속도: README에 수치 N/A. MIRROR [li2026mirror]의 독립 실험에서 OSQP 기반 단일 QP differential IK가 40-DoF humanoid 상체 문제에서 0.58±0.05 ms로 보고된 것이 규모 감각에 참고가 된다(이는 mink 자체의 측정이 아니다).
- 라이선스: Apache-2.0 (LICENSE 확인).

**pink** [caron2026pink]
- 저자/형태: Stéphane Caron 외 다수 기여자, "Pink: Python inverse kinematics based on Pinocchio", software. README citation은 version 4.4.0, 2026. PyPI `pin-pink` 최신 4.4.0 (2026-09-09 업로드). 저장소는 README 배지 기준 `pink-kinematics/pink` 조직으로 표시된다(요청에 적힌 `stephane-caron/pink` 경로로도 README가 내려받아진다).
- 링크: https://github.com/stephane-caron/pink , 문서 https://pink-kinematics.github.io/pink/
- Formulation: 위 표준식. `solve_ik`가 로봇 모델에서 읽은 configuration limit과 velocity limit을 모두 처리한다고 README에 명시. `FloatingBaseVelocityLimit` 지원.
- Task: `FrameTask`(position_cost, orientation_cost를 scalar 또는 3D 벡터로 지정 → body frame 축별 anisotropic 가중치 가능), `PostureTask` 등. README 예제 목록에 "UR5 with end-effector limits", "Yumi with spherical self-collision avoidance", "Iiwa with whole-body self-collision avoidance" 등 barrier 기반 예제가 있다.
- Solver: `solve_ik(..., solver="quadprog")` (README 예제; qpsolvers 계열 backend).
- 언어: Python (Pinocchio C++ 위). 라이선스: Apache-2.0.
- 특성/한계 (README): "local method"이며 global IK를 풀지 않는다. 전역 최적 또는 configuration limit에 걸린 local optimum으로 수렴할 수 있다고 명시.
- 속도: README에 수치 N/A.

**Pinocchio** [carpentier2019pinocchio]
- 서지: Justin Carpentier, Guilhem Saurel, Gabriele Buondonno, Joseph Mirabel, Florent Lamiraux, Olivier Stasse, Nicolas Mansard, "The Pinocchio C++ library: A fast and flexible implementation of rigid body dynamics algorithms and their analytical derivatives", IEEE/SICE International Symposium on System Integration (SII) 2019, pp. 614–619. peer-reviewed conference.
- 링크: https://github.com/stack-of-tasks/pinocchio
- 기능 (README): forward kinematics와 그 해석적 미분, forward/inverse dynamics와 해석적 미분, centroidal dynamics, constrained dynamics; CppAD/CasADi automatic differentiation 지원; 충돌 검출은 coal 라이브러리. Python binding 제공.
- IK와의 관계: Pinocchio 자체는 IK solver가 아니라 kinematics/Jacobian 계산 backend다. pink(QP), Open-TeleVision(CLIK), xr_teleoperate(CasADi+IPOPT)가 모두 Pinocchio 위에 구현되어 있다.
- 언어: C++ (Eigen) + Python. 라이선스: BSD 2-Clause (LICENSE: "Copyright (c) 2014-2023, CNRS"). PyPI `pin` 최신 4.1.0 (2026-07-08 업로드).

**PyRoki** [kim2025pyroki]
- 서지: Chung Min Kim, Brent Yi, Hongsuk Choi, Yi Ma, Ken Goldberg, Angjoo Kanazawa, "PyRoki: A Modular Toolkit for Robot Kinematic Optimization", IROS 2025, pp. 1312–1319. arXiv:2505.03728. peer-reviewed conference (Crossref 확인).
- 링크: https://arxiv.org/abs/2505.03728 , https://pyroki-toolkit.github.io/ , https://github.com/chungmin99/pyroki
- Formulation: kinematic 변수와 cost를 조합해 nonlinear least squares로 풀며, Levenberg–Marquardt solver(jaxls)를 사용. manifold(Lie group) 위 최적화와 Augmented Lagrangian 기반 hard constraint 지원. cost 예: end-effector pose, self/world collision, manipulability; 임의 cost를 autodiff 또는 해석 Jacobian으로 정의 가능.
- 플랫폼: JAX 기반으로 CPU/GPU/TPU. URDF 입력, collision primitive(capsule 등) 자동 생성.
- 보고 성능: batched IK에서 cuRobo 대비 1.4–1.7배 빠르고 더 낮은 오차로 수렴한다고 초록에 기재.
- 응용: IK, trajectory optimization, hand/humanoid motion retargeting 예제.
- 한계 (README): JAX JIT가 첫 실행과 입력 shape 변경 시 재컴파일됨, sampling 기반 planner 없음, 충돌이 많은 장면에서는 cuRobo 등보다 느릴 가능성, revolute/continuous/prismatic/fixed joint만 지원, closed-loop 기구 미지원.
- 라이선스: MIT (LICENSE: "Copyright (c) 2025 Chung Min Kim"). PyPI 패키지는 확인되지 않음(README는 git clone 후 `pip install -e .` 안내).

**cuRobo** [sundaralingam2023curobo]
- 서지: Balakumar Sundaralingam 외 11인(NVIDIA), "cuRobo: Parallelized Collision-Free Minimum-Jerk Robot Motion Generation", arXiv:2310.17274 (62쪽 technical report). 학회판은 "CuRobo: Parallelized Collision-Free Robot Motion Generation", ICRA 2023, pp. 8112–8119 [sundaralingam2023curoboicra].
- Formulation: collision-free motion generation을 전역 motion optimization으로 두고, 다수의 seed를 GPU에서 병렬 최적화(L-BFGS step 방향 + parallel noisy line search + particle 기반 solver). 로봇 volume은 sphere 집합으로 근사.
- 보고 성능 (초록): motion generation 평균 50 ms 이내, 기존 trajectory optimization 대비 60배 빠름, geometric planner 20 ms 이내, collision-free IK 7000 queries/s 초과. 실제 UR5e, UR10에서 Jetson AGX Orin으로 궤적 실행을 검증.
- 한계 (논문 Sec. 8.1): 정지 상태에서 출발하는 "full motion planning"에 한정되며, 고정 solve rate가 필요한 reactive motion generation은 어려운 문제에서 solve time이 길어질 수 있어 미해결이라고 저자가 적는다.
- 현황 (2026-11-25 README): 저장소가 cuRoboV2로 재작성되어 v1 API가 바뀌었고(v1 사용자는 `v0.7.8` tag 고정 권고), 인용 대상이 "cuRoboV2-Fast: Fast Torque-Limited Collision-Free Motion Planning" (arXiv:2611.06913, Sundaralingam, Murali, Birchfield, 2026-11-04) [sundaralingam2026curobov2]로 바뀌었다. README는 라이선스를 Apache 2.0으로 명시하며 LICENSE 파일도 Apache License 2.0 본문이다. (v1 시기의 라이선스 조건은 본 조사에서 확인하지 않음.)
- AnyTeleop과의 관계: AnyTeleop [qin2023anyteleop]의 팔 motion generation 모듈이 CuRobo를 사용.

**PiPER 6-DoF 관점의 도구 선택 (본 조사자의 평가)**
- 두 팔 각각 6-DoF, 고정 base → 변수 12개. mink/pink 수준의 QP는 CPU에서 kHz급으로 풀릴 규모이므로 GPU 기반 cuRobo/PyRoki의 batch 이점은 크지 않다. 반대로 cuRobo는 조립 지그·부품과의 충돌 회피가 필요할 때 의미가 있다.
- 6-DoF 팔은 6D pose task를 hard equality로 걸면 limit과 충돌할 때 QP가 infeasible해진다. mink의 `Elastic` constraint, 또는 position cost > orientation cost의 가중 task로 두는 구성이 안전하다.
- mink의 `RelativeFrameTask`와 dual-arm 예제는 Bimanual 절의 relative task를 그대로 구현할 수 있는 가장 짧은 경로다.
- differential IK는 local method이므로(pink README) 큰 자세 변화 후 joint limit에 붙는 현상이 생길 수 있다. MIRROR [li2026mirror]의 continuation 병렬 QP가 이 문제를 겨냥한다.

---

#### RelaxedIK

- **서지**: Daniel Rakita, Bilge Mutlu, Michael Gleicher, "RelaxedIK: Real-time Synthesis of Accurate and Feasible Robot Arm Motion", Robotics: Science and Systems (RSS) 2018, Pittsburgh. DOI 10.15607/RSS.2018.XIV.043. [rakita2018relaxedik]
- **분류**: peer-reviewed conference.
- **링크**: 논문 http://www.roboticsproceedings.org/rss14/p43.html , 코드 https://github.com/uwgraphics/relaxed_ik_core (Rust), 문서 https://uwgraphics.github.io/relaxed_ik_core/
- **다루는 문제**: 매 update마다 end-effector pose 목표를 받아 joint 각을 내는 per-update IK를 teleoperation 같은 real-time 상황에 쓸 때, pose 정확도뿐 아니라 motion feasibility(joint-space 불연속, self-collision, kinematic singularity 회피)를 동시에 달성하는 것.
- **저자가 말하는 기존 방법의 한계**: 표준 IK solver(Trac-IK 등)는 pose만 맞추므로 연속 호출 시 joint 공간 불연속·특이점·self-collision이 발생한다. Nullspace로 부가 목표를 달성하는 방식은 여유 자유도가 있는 로봇이 필요하고 부가 목표를 항상 2순위로 만든다(HRI 2017 논문의 서술). Real-time motion planner는 느리고 pose 추종 오차가 크다.
- **핵심 아이디어**: IK를 가중합 비선형 최적화로 두고, end-effector pose matching조차 hard constraint가 아닌 하나의 목적항으로 취급한다. 각 항을 동일한 범위로 정규화하는 parametric loss("Groove")를 써서, 더 중요한 항과 충돌할 때 덜 중요한 항이 자동으로 "relax"되게 한다.
- **입출력**: 입력 = 목표 end-effector 위치 $p_g\in\mathbb{R}^3$ [m], 목표 방향 quaternion $q_g$, 이전 해 이력. 출력 = joint configuration $\Theta\in\mathbb{R}^{n}$ [rad].
- **핵심 수식** (CollisionIK 논문 Eq. 1–3에 정리된 형태; RelaxedIK 원 논문과 동일 구조):
  $$\Theta^{*}=\arg\min_{\Theta}\ \mathbf{f}(t,\Theta)\quad\text{s.t.}\quad \mathbf{c}(\Theta)\ge\mathbf{0},\ \ l_i\le\Theta_i\le u_i\ \ \forall i,\qquad \mathbf{f}(t,\Theta)=\sum_{j=1}^{J} w_j\, f_j(t,\Theta,\Omega_j)$$
  $$f_j(t,\Theta,\Omega_j)=(-1)^{n}\exp\!\left(\frac{-(\chi_j(t,\Theta)-s)^2}{2c^2}\right)+r\,(\chi_j(t,\Theta)-s)^4$$
  - $\Theta\in\mathbb{R}^{n}$ [rad]: joint configuration ($n$ = DoF). $l_i,u_i$ [rad]: joint 하/상한.
  - $w_j>0$ [무차원]: $j$번째 목적항의 가중치(중요도). $J$: 목적항 개수.
  - $\chi_j(t,\Theta)\in\mathbb{R}$: 목적항의 원 scalar 값(단위는 항마다 다름: 위치 오차 [m], 방향 오차 [rad], joint 속도 norm [rad/update] 등).
  - $\Omega_j=\{n,s,c,r\}$: Groove loss parameter. $n\in\{0,1\}$은 Gaussian 부호, $s$는 수평 이동(목표값), $c$는 Gaussian 폭, $r$은 4차 다항식 계수. RelaxedIK 논문은 위치·방향·smoothness 항에 $n=1, s=0, c=0.2, r=5.0$을 사용했다고 적는다.
  - $\mathbf{c}(\Theta)\ge 0$: 부등식 제약(특이점 회피, joint 속도 제한).
  - 주요 목적항: 위치 $\chi_p(\Theta)=\lVert p_g-FK(\Theta)\rVert_2$ [m]; 방향 $\chi_o(\Theta)=\mathrm{disp}(q_g, q[\widehat{FK}(\Theta)])$ [rad], $\mathrm{disp}(q_1,q_2)=\log(q_1^{-1}*q_2)$의 크기이며 anti-podal quaternion 둘 중 작은 쪽을 선택; smoothness $\chi_v=\lVert\dot\Theta\rVert_2$, $\chi_a=\lVert\ddot\Theta\rVert_2$, $\chi_j=\lVert\dddot\Theta\rVert_2$ (최근 4개 해의 backward finite difference); end-effector 속도 $\chi_e=\lVert \dot{FK}(\Theta)\rVert_2$.
  - Hard constraint: joint 속도 $|\dot\Theta_i|\le v_i\ \forall i$ ($v_i$는 한 update당 joint 속도 한계). 특이점은 Jacobian의 condition number $c=\sigma_N/\sigma_1$(최소/최대 singular value 비)를 preprocessing 단계에서 통계적으로 분석해 임계값 이하를 금지하는 hard constraint로 처리.
- **학습 요소 / 학습 데이터**: self-collision cost를 근사하는 neural network 1개. 로봇별 preprocessing(약 20–30분)에서 무작위 configuration의 link 간 거리 기반 potential 함수를 계산해 학습 데이터로 삼는다. 이 근사로 충돌 비용 평가가 두 자릿수 이상 빨라졌다고 저자가 서술.
- **하드웨어 / 계산 시간**: Intel Xeon W-2145 3.7 GHz, 64 GB RAM. 원 prototype은 Python + Cython. 평균 solve time 17 ms (Trac-IK는 2 ms). 평가 로봇: Fanuc LR Mate 200iC(5-DoF), UR5(6-DoF), Kinova Jaco(6-DoF), Sawyer(7-DoF), KUKA IIWA 7(7-DoF), DRC-Hubo+ arm(7-DoF), Hubo+ arm+waist(8-DoF).
- **정량 결과** (논문 Fig. 3 집계): RelaxedIK(A) 위치 오차 0.004±0.003 m, 방향 오차 0.009±0.016 rad, joint 불연속 0, 특이점 0, self-collision 0. Trac-IK 위치 오차 0.005±0.005 m, 방향 오차 0.023±0.040 rad, 불연속 2,260, 특이점 633, self-collision 1,350. Real-time motion planning 위치 오차 0.252±0.241 m. 실험은 시뮬레이션 기반 궤적 추종이며, 이 논문 자체의 실제 로봇 정량 실험은 N/A.
- **단일 RGB-D 카메라 적용 가능성**: solver는 입력 장치와 무관하다(손목 6D pose stream만 필요). markerless 입력의 noise에 대해서는 end-effector 속도 항 $\chi_e$가 "real-time filter처럼 작동해 fine motion의 jitter를 줄인다"고 저자가 서술한 점이 유용하다.
- **PiPER 6-DoF 적용 시 필요한 변경 (본 조사자의 평가)**:
  - 6-DoF 팔(UR5, Jaco 6-DoF)이 평가에 포함되어 있어 구조적 장애는 없다. 여유 자유도가 없는 팔에서 smoothness·특이점 회피를 얻으려면 pose 정확도를 내주는 것 외에 방법이 없으며, RelaxedIK는 그 trade-off를 가중치로 명시화한다.
  - 정밀 조립에서는 "relax"가 곧 위치 오차이므로, 접근 구간과 삽입 구간에서 가중치 profile을 달리해야 한다(예: 삽입 축 방향 위치와 축 정렬 방향은 높은 가중치, 축 둘레 회전은 RangedIK식 허용 범위).
  - PiPER용 설정 파일(URDF, collision 파일, self-collision NN)은 제공 목록(UR5, Sawyer, Jaco7, IIWA7, Panda, Yumi, Baxter, Hubo)에 없으므로 `uwgraphics/relaxed_ik`의 preprocessing 절차로 생성해야 한다.
  - 출력이 joint position이므로 PiPER의 joint-position 명령 모드와 직접 연결된다.
- **코드 / 라이선스**: `relaxed_ik_core`는 Rust 구현, MIT License (LICENSE: "Copyright (c) 2020 UW Graphics Group"). Wrapper: ROS1, Unity, CoppeliaSim, MuJoCo. README는 master 브랜치를 "CollisionIK Core"로 소개하고 `ranged-ik` 브랜치가 더 최근에 유지되며 최신 Rust와 호환된다고 안내한다. 버전 번호(release tag)는 README에 N/A.
- **한계** (논문): 일반 비선형 제약 최적화이므로 수렴·결과에 대한 증명이 없다. Dynamics(힘/모멘트) 미고려. 표준 IK solver보다 느리다.

---

#### CollisionIK

- **서지**: Daniel Rakita, Haochen Shi, Bilge Mutlu, Michael Gleicher, "CollisionIK: A Per-Instant Pose Optimization Method for Generating Robot Motions with Environment Collision Avoidance", ICRA 2021, pp. 9995–10001. arXiv:2102.13187. [rakita2021collisionik]
- **분류**: peer-reviewed conference (Crossref 확인).
- **링크**: https://arxiv.org/abs/2102.13187 , 코드 https://github.com/uwgraphics/relaxed_ik_core (master 브랜치), 영상 https://youtu.be/rdMl1gOPNoM
- **다루는 문제 / 기존 한계**: per-instant(per-frame) pose 최적화는 빠르고 단순하지만 시간적 일관성(jerky motion)과 feasibility(환경 충돌)가 부족해 결국 motion planner나 trajectory optimizer가 필요했다. 이를 planner 없이 per-instant 최적화만으로 해결하려 한다.
- **핵심 아이디어**: RelaxedIK의 가중합 구조에 환경 충돌 회피를 **하나의 목적항**으로 추가. 기본 7개 목적항(EE 위치, EE 방향, joint 속도, 가속도, jerk 최소화, self-collision 회피, 환경 충돌 회피) + 1개 제약(특이점 회피).
- **환경 표현**: 장애물은 point cloud로 입력 → QuickHull로 convex hull 변환 → 매 시각 rigid transform 갱신. 로봇 link는 convex shape(기본 capsule)으로 감싼다.
- **핵심 수식** (Eq. 4):
  $$\chi_c(t,\Theta)=\sum_{\mathbf{e}_k\in\mathcal{A}}\sum_{n=1}^{N}\frac{(5\epsilon)^2}{\mathrm{dis}\big(\mathbf{e}_k(t),\mathbf{l}_n(t,\Theta)\big)^2}$$
  - $\mathbf{e}_k(t)$: 시각 $t$의 $k$번째 장애물 convex hull. $\mathcal{A}$: 현재 고려 대상인 장애물 집합. $\mathbf{l}_n(t,\Theta)$: $n$번째 link를 감싼 convex shape ($N$ = link 수).
  - $\mathrm{dis}(\cdot,\cdot)$ [m]: 두 convex shape 사이 거리. $\epsilon$ [m]: 충돌/비충돌 cutoff 거리(prototype은 $\epsilon=0.02$).
  - 이 $\chi_c$가 Groove loss에 들어가 가중합의 한 항이 된다.
- **학습 요소**: self-collision 근사 NN(RelaxedIK에서 계승). 환경 충돌 항은 학습 없음.
- **하드웨어 / 계산 시간**: AMD Ryzen 7 2700X 3.70 GHz, 16 GB RAM. Rust 구현, PANOC solver(OpEn 라이브러리), 충돌 연산 ncollide3d, gradient는 finite differencing. 평균 solve time 수치는 본 조사의 발췌 범위에서 N/A.
- **실험**: 시뮬레이션 로봇 5종(UR5 6-DoF, Sawyer 7, Jaco 7, IIWA 7, Hubo+ torso+arm 8)에서 3개 benchmark(Around Table, Square Tracing, Isolated Rotations), 로봇·조건별 10회. 비교 대상 RelaxedIK, MoveIt Cartesian Controller. 실제 로봇 실험 없음(저자가 한계로 명시).
- **단일 RGB-D 카메라 적용 가능성**: 장애물 입력이 point cloud이므로 RGB-D depth로 작업대/지그를 장애물로 넣는 구성이 형식상 가능하다. 단, 저자는 "합성 데이터로 시뮬레이션에서만 시험했고 실제 sensing의 noise를 고려하지 않았다"고 명시한다.
- **PiPER 적용 (본 조사자의 평가)**: 양팔이 좁은 조립 공간을 공유하므로 "상대 팔의 link"를 동적 장애물로 넣는 용도가 실용적이다. 다만 README의 표에 따르면 CollisionIK 기능은 ROS1 wrapper에서만 지원되어 ROS 2 환경에서는 직접 core crate를 호출해야 한다.
- **코드 / 라이선스**: MIT (RelaxedIK와 동일 저장소).
- **한계** (논문 VI-A): local minima에 갇히기 쉽다(Experiment 2에서 관찰). 실제 sensing/noisy data 미검증.

---

#### RangedIK

- **서지**: Yeping Wang, Pragathi Praveena, Daniel Rakita, Michael Gleicher, "RangedIK: An Optimization-based Robot Motion Generation Method for Ranged-Goal Tasks", ICRA 2023, pp. 9700–9706. arXiv:2302.13935. [wang2023rangedik]
- **분류**: peer-reviewed conference (arXiv comment 및 Crossref 확인). 주의: 요청문에는 저자가 "Wang, Rakita, Mutlu, Gleicher"로 적혀 있으나 실제 저자는 Wang, Praveena, Rakita, Gleicher이다.
- **링크**: https://arxiv.org/abs/2302.13935 , 코드 https://github.com/uwgraphics/relaxed_ik_core/tree/ranged-ik
- **다루는 문제**: real-time motion generation에서 task를 세 범주 — (1) 단일 목표값(specific-goal), (2) 구간 내 모든 값이 동등하게 유효(ranged-goal, equally valid), (3) 허용 구간 + 선호 목표값 — 로 나누고 하나의 틀에서 처리. 구간을 허용하는 task가 주는 여유를 다른 task 달성에 활용한다.
- **저자가 말하는 기존 방법의 한계**: semi-constrained motion planner(Descartes 등)는 Cartesian tolerance를 다루지만 teleoperation 같은 real-time 상황에 부적합. Trac-IK는 Cartesian 오차를 재정의해 tolerance를 처리하지만 real-time 생성 시 끊기는(choppy) 동작이 된다. Task-priority IK는 nullspace projection을 위해 충분한 kinematic redundancy가 필요하다. RelaxedIK는 모든 목적항이 단일 목표값만 가진다.
- **핵심 수식**:
  - 문제 (Eq. 4, 5): $\mathbf{q}^{*}=\arg\min_{\mathbf{q}} F(\boldsymbol{\chi}(\mathbf{q}))\ \text{s.t.}\ l_i\le q_i\le u_i$, $F(\boldsymbol{\chi})=\sum_{j=1}^{J} w_j f_j(\chi_j(\mathbf{q}))$. 여기서 $\mathbf{q}\in\mathbb{R}^{n}$ [rad], $\chi_j(\mathbf{q})\in\mathbb{R}$는 task 값, $w_j\in\mathbb{R}$는 가중치, $J$는 task 수.
  - Groove (specific-goal, Eq. 9): $f_g(\chi,g,\Omega)=-e^{-(\chi-g)^2/2c^2}+a_2(\chi-g)^m$. $g$: 목표값(단위는 $\chi$와 동일), $c$: Gaussian 표준편차, $a_2$: 다항식 계수, $m\in 2\mathbb{Z}^+$: 다항식 차수.
  - Swamp (ranged-goal, equally valid, Eq. 10): $f_r(\chi,l,u,\Omega)=(a_1+a_2\chi'^{\,m})\left(1-e^{-\chi'^{\,n}/b^{n}}\right)-1$, $\chi'=(2\chi-l-u)/(u-l)$. $l,u$: 허용 구간의 하/상한, $\chi'\in[-1,1]$이면 구간 내부, $a_1$: wall 높이, $b$: wall 위치(저자는 $1-\exp(-1/b^n)=0.95$를 풀어 정함), $n\in 2\mathbb{Z}^+$: wall 경사.
  - Swamp Groove (ranged-goal + 선호 목표, Eq. 11): $f_{rg}(\chi,l,u,g,\Omega)=-e^{-(\chi-g)^2/2c^2}+a_2(\chi-g)^m+a_1\left(1-e^{-\chi'^{\,n}/b^{n}}\right)$. $g$는 구간 중심일 필요는 없으나 $[l,u]$ 안에 있어야 한다.
  - End-effector pose task (Eq. 12, 13): $\chi_P(\mathbf{q},t,i)=\{\mathbf{R}^{-1}(t)[\boldsymbol{\Psi}_p(\mathbf{q})-\mathbf{p}(t)]\}_i$ [m], $\chi_R(\mathbf{q},t,i)=\{\mathbf{S}[\mathbf{R}^{-1}(t)\boldsymbol{\Psi}_R(\mathbf{q})]\}_i$ [rad]. $[\mathbf{p}(t),\mathbf{R}(t)]$: 목표 pose, $\boldsymbol{\Psi}_p,\boldsymbol{\Psi}_R$: FK의 위치/방향, $\mathbf{S}$: 회전행렬 → scaled-axis 벡터 변환, $\{\cdot\}_i$: $i$번째 성분($i\in\{x,y,z\}$). 즉 **목표 frame 기준으로 축별 6개 scalar task**로 분해하고 각 축에 Groove(정확히 추종) 또는 Swamp(허용 범위)를 따로 지정한다.
- **학습 요소**: 없음 (본문에 언급된 범위).
- **하드웨어 / 계산 시간**: Intel Core i7-11800H 2.30 GHz, 16 GB RAM. CollisionIK 라이브러리 기반, PANOC solver. Solve time 수치는 본 조사의 발췌 범위에서 N/A (목표 pose는 30 Hz로 공급).
- **실험**: 시뮬레이션 UR5(6-DoF), Sawyer(7-DoF). 4개 benchmark의 Cartesian tolerance (Table I):

  | Benchmark | x [m] | y [m] | z [m] | rx [rad] | ry [rad] | rz [rad] |
  |---|---|---|---|---|---|---|
  | Writing | 0 | 0 | 0 | ±π/6 | ±π/6 | ±∞ |
  | Spraying | ±0.05 | ±0.05 | 0 | 0 | 0 | 0 |
  | Wiping | 0 | 0 | 0 | 0 | 0 | ±∞ |
  | Filling | ±0.05 | 0 | ±0.05 | 0 | ±∞ | 0 |

  각 benchmark 2,000 pose, 10회 반복, 총 480,000개 해. UR5에서 RangedIK: 평균 위치 오차 0.0021±0.002 m, 방향 오차 0.005±0.003 rad, joint 속도 0.042±0.02 rad/s, tolerance 초과 횟수 0. 저자는 "비여유(non-redundant) UR5와 여유 Sawyer 모두 RangedIK의 이득을 보았다", RelaxedIK보다 정확하고 매끄러우며 manipulability가 높고, Trac-IK보다 가속도·jerk가 작다고 결론짓는다. 실제 로봇은 camera-in-hand 로봇의 시연(정량 지표 N/A).
- **단일 RGB-D 카메라 적용 가능성**: 입력 무관(목표 pose + 축별 허용 범위). markerless 추정에서 불확실성이 큰 성분(예: 손목 roll, 카메라 광축 방향 depth)을 "허용 범위가 넓은 task"로 지정하는 방식으로 직접 활용할 수 있다 (본 조사자의 평가).
- **PiPER 6-DoF 적용 시 필요한 변경 (본 조사자의 평가)**: 본 조사 범위에서 6-DoF 팔에 가장 직접적으로 유효한 발상이다.
  - 6-DoF 팔은 6D pose를 정확히 맞추면 자유도가 남지 않지만, task가 요구하지 않는 성분(parallel gripper의 접근 축 둘레 회전, 축대칭 부품의 yaw 등)을 Swamp로 풀어 주면 그만큼 "기능적 여유 자유도"가 생겨 joint limit·특이점·self-collision 회피에 쓸 수 있다. 저자의 UR5 결과가 이를 뒷받침한다.
  - 조립 단계별로 허용 범위 표를 바꾸는 mode switching(접근: 방향 허용 넓게 / 삽입: 삽입 축 정렬 엄격, 축 둘레 자유)이 필요하다.
  - 한계로 저자가 든 "장면별 parameter·가중치 tuning 필요"가 그대로 부담이 된다.
- **코드 / 라이선스**: `ranged-ik` 브랜치, MIT (해당 브랜치 LICENSE 확인).
- **한계** (논문 VII-A): 현재 시각의 feasibility만 보므로 foresight가 없다. Local minima 가능. 모든 task를 목적항으로 다루므로 장면별 tuning 필요.

---

#### Rakita et al. HRI 2017 (relaxed mimicry teleoperation)

- **서지**: Daniel Rakita, Bilge Mutlu, Michael Gleicher, "A Motion Retargeting Method for Effective Mimicry-based Teleoperation of Robot Arms", ACM/IEEE HRI 2017, pp. 361–370. DOI 10.1145/2909824.3020254. [rakita2017motion]
- **분류**: peer-reviewed conference (Crossref 확인; 저자 preprint PDF로 본문 열람).
- **링크**: https://doi.org/10.1145/2909824.3020254 , preprint https://graphics.cs.wisc.edu/Papers/2017/RMG17/hri17-preprint.pdf
- **다루는 문제**: 초보 사용자가 자기 손의 6-DoF 동작으로 로봇 팔을 직접 조종하는 mimicry 기반 teleoperation.
- **저자가 말하는 기존 방법의 한계**: 손 pose를 end-effector 목표로 매 step 직접 사상하는 방식은 실패한다. 사람 팔과 로봇의 kinematics가 달라 매끄러운 손 동작이 크고 불연속적인 로봇 동작을 요구하게 되기 때문이다. 저자는 Jacobian pseudoinverse, DLS, S-DLS, SQP, IKFast로 시험했고 "pilot study에서 naive 접근은 모든 시도에서 실패(속도 한계 위반)"했다고 보고한다.
- **핵심 아이디어**: end-effector 목표를 정확히 맞추지 않아도 "직접 조종하는 느낌"은 유지된다. 빠르고 큰 동작에서는 정확한 궤적 재현보다 매끄러움·연속성·특이점 회피가 중요하므로, 그 순간 중요하지 않은 목표의 가중치를 동적으로 낮춘다.
- **파이프라인**: (a) 손 pose 측정(6-DoF) → (b) 로봇 작업공간의 end-effector 목표 pose로 spatial mapping → (c) 제약 최적화 IK로 joint 각 계산 → 로봇에 joint position 명령.
- **핵심 수식** (Sec. 4의 spatial mapping):
  $${}^{r}p = {}^{r}p_0 + s\,({}^{h}p - {}^{h}p_0)$$
  - ${}^{r}p\in\mathbb{R}^3$ [m]: 로봇 end-effector 목표 위치. ${}^{r}p_0$ [m]: 로봇 end-effector 초기 위치.
  - ${}^{h}p, {}^{h}p_0\in\mathbb{R}^3$ [m]: 사용자 손의 현재/초기 위치.
  - $s$ [무차원]: 위치 변위 scale. 로봇 작업공간이 사람 팔과 크게 다른 scale일 때 사용.
  - 방향: 초기 손 방향 ${}^{h}q_0$ 대비 quaternion displacement를 로봇 end-effector frame에서 재현(방향 변위는 scale 없이 그대로 복사).
  - 입력 장치의 버튼 하나를 **clutch**로 써서 위치 사상을 일시 분리하고 재중심화(re-centering)한다.
  - IK는 joint limit과 특이점 회피를 hard constraint로, EE 위치·방향·joint/EE 공간 smoothness를 목적함수로 두며, 가중치를 매 계산마다 조정한다.
- **학습 요소**: 없음.
- **하드웨어 / 계산 시간**: Universal Robots UR5(6-DoF) + Robotiq 85 gripper, 입력은 HTC Vive controller(트리거 = gripper, 버튼 = clutch). UR5 controller는 최대 125 Hz로 joint target 수신. 240 Hz 고속 영상으로 측정한 end-to-end latency 130–140 ms.
- **정량 결과 / 실제 로봇 실험**: 24명(남 11, 여 13) within-participants 실험, 3개 home-care 과제(빈 병 치우기, 상 차리기, 장난감 정리). 비교 대상은 Geomagic Touch 6-DoF stylus, UR5 touchscreen. Relaxed mimicry가 모든 과제·모든 pairwise 비교에서 유의하게 우수했고, 전체 과제를 stylus보다 평균 약 3분, touchscreen보다 약 5분 빨리 완료.
- **단일 RGB-D 카메라 적용 가능성**: 저자는 "video tracking 같은 다른 motion capture가 더 자연스러운 움직임을 줄 수 있지만 Vive controller의 강건성과 setup 용이성 때문에 선택했다"고 적는다. 즉 방법 자체는 손 6D pose stream만 요구하나 markerless 입력은 검증되지 않았다.
- **PiPER 6-DoF 적용 (본 조사자의 평가)**: 실험 로봇이 6-DoF UR5이므로 "non-redundant 팔에서 naive IK는 실패하고 relaxed IK가 필요하다"는 실증으로 그대로 읽힌다. 위치는 초기 기준 상대 변위 + scale $s$ + clutch, 방향은 scale 없이 복사하는 사상 규칙은 PiPER 시스템의 기본 mapping으로 채택할 만하다. 단, 이 논문은 단일 팔이며 손가락 동작은 고려하지 않는다(저자 한계).
- **코드 / 라이선스**: 이 논문 전용 코드 공개는 N/A. 후속 구현은 relaxed_ik_core(MIT).
- **한계** (논문): 각 구성요소의 기여를 분리 평가하지 않았다. 손의 6-DoF rigid pose만 고려한다.

---

#### Rakita et al. Science Robotics 2019 (bimanual shared control)

- **서지**: Daniel Rakita, Bilge Mutlu, Michael Gleicher, Laura M. Hiatt, "Shared control–based bimanual robot manipulation", Science Robotics 4(30), eaaw0955, 2019. DOI 10.1126/scirobotics.aaw0955. [rakita2019shared]
- **분류**: peer-reviewed journal (Crossref 확인; 저자 preprint PDF로 본문 열람). 주의: 요청문에는 저자 3인으로 암시되어 있으나 Laura M. Hiatt가 제4저자다.
- **링크**: https://doi.org/10.1126/scirobotics.aaw0955 , preprint https://graphics.cs.wisc.edu/Papers/2019/RMGH19/
- **다루는 문제**: 초보 사용자가 양팔 로봇을 real-time으로 조종해 복잡한 bimanual 과제를 수행하도록 돕는 shared control.
- **저자가 말하는 기존 방법의 한계**: 기존 양팔 제어는 두 팔을 "단일 팔 방법의 동시 실행"으로 보거나(충돌 회피 정도의 제한된 협응), 물체를 두 손으로 잡아 안정화하는 것 같은 단일 기능만 제공한다. 이는 사람 뇌가 bimanual 동작을 중앙화된 action semantics로 다루는 방식과 다르다.
- **핵심 아이디어 / 파이프라인**:
  1. Bimanual action vocabulary: 사람의 양손 조작 데이터(OptiTrack, 111분, 50만 개 이상의 hand pose, 80 Hz)의 kinematic pattern 분석(주성분)으로 4개 action 도출 — **fixed offset**(두 손이 한 물체를 잡아 상대 offset 불변), **one hand fixed**(한 손이 고정, 다른 손이 그에 대해 조작), **self-handover**, **one hand seeking**.
  2. Action 추론: 최근 손 동작 stream으로부터 sequence-to-sequence recurrent neural network가 현재 action을 추론.
  3. Assistance mode: 추론된 action에 맞는 제약을 control loop에 주입. Fixed offset 모드에서는 조작 중인 물체의 proxy 좌표 frame을 추정하고, 두 end-effector가 이 proxy frame에 대해 **동일한 상대 translation/rotation offset을 유지**하도록 높은 중요도의 목적항을 추가한다. Self-handover 모드에서는 두 end-effector 사이 거리가 적절하도록 보장한다.
  4. Retargeting 자체는 RelaxedIK로 수행(본문 Sec. 2.3.1).
- **핵심 수식**: 각 assistance mode의 수식은 Supplementary Materials에 있다고 본문이 밝히며, 본 조사에서는 Supplementary를 열람하지 못했다 → N/A.
- **학습 요소 / 학습 데이터**: action 분류 RNN. 학습 데이터는 위 양손 motion capture 데이터(bilateral filter로 전처리).
- **하드웨어**: 실험 로봇은 본문에서 "Hubo robot"으로 지칭된다(relaxed_ik_core README의 지원 목록에 Rainbow Robotics Hubo+ 15-DoF가 있다). 입력 장치·제어 주기·latency의 세부 수치는 본 조사의 발췌 범위에서 N/A.
- **정량 결과**: 두 차례 user study(초보 참가자)에서 제안 방법이 비보조 양팔 조종 및 단일 팔 인터페이스보다 과제 성공이 높았다고 초록·본문이 서술. 구체 수치는 본 조사의 발췌 범위에서 N/A.
- **단일 RGB-D 카메라 적용 가능성**: 방법은 양손 6D pose stream만 사용하므로 형식상 가능. 다만 action 분류기는 mocap 품질의 데이터로 학습되었으므로 markerless noise에서의 분류 정확도는 재검증이 필요하다 (본 조사자의 평가).
- **PiPER 6-DoF 적용 (본 조사자의 평가)**:
  - 정밀 조립은 "one hand fixed"(한 팔이 base 부품을 고정, 다른 팔이 삽입)와 "fixed offset"(두 팔이 한 부품을 함께 운반)의 반복이다. 이 논문의 핵심 교훈은 "사용자가 두 손으로 독립적으로 넣는 입력만으로는 inter-hand 제약을 충분히 정확히 만족시키기 어렵다"는 것이며, markerless 입력에서는 이 문제가 더 심해진다.
  - RNN 기반 자동 mode 추론 대신, 초기에는 gesture/foot pedal 같은 명시적 mode 전환으로 fixed-offset 제약(Bimanual 절의 relative task)을 켜고 끄는 것이 구현·검증 면에서 안전하다.
  - one hand fixed 모드는 고정 손의 jitter를 제거하는 효과도 있어 단일 카메라의 한 손 occlusion 구간 대처에도 쓸 수 있다.
- **코드 / 라이선스**: 이 논문 전용 코드는 N/A.
- **한계** (논문 3.2): kinematics만 고려(force/torque 미포함), 손 pose 수준만 고려(손가락 미포함), assistance mode가 수작업 설계·휴리스틱.

---

#### Unitree xr_teleoperate / Open-TeleVision / Bunny-VisionPro 의 팔 IK

세 시스템 모두 XR headset(Apple Vision Pro 등)의 손목 pose를 입력으로 쓰는 공통 baseline이며, 팔 IK 구현이 서로 다르다.

**Open-TeleVision** [cheng2024opentelevision]
- 서지: Xuxin Cheng, Jialong Li, Shiqi Yang, Ge Yang, Xiaolong Wang, "Open-TeleVision: Teleoperation with Immersive Active Visual Feedback", CoRL 2024, PMLR 270:2729–2749. arXiv:2407.01512. peer-reviewed conference (PMLR 확인).
- 링크: https://arxiv.org/abs/2407.01512 , https://github.com/OpenTeleVision/TeleVision
- 팔 제어 (논문 서술): 사람 손목 pose를 로봇 좌표계로 변환하되, **위치는 "로봇 head 대비 end-effector 상대 위치 = 사람 head 대비 손목 상대 위치"** 가 되게 하고, **방향은 Vision Pro 초기화 시의 절대 방향**에 맞춘다. 저자는 이 차별적 처리가 로봇 head가 사람 head를 따라 움직일 때 end-effector의 안정성을 보장한다고 설명한다. IK는 Pinocchio 기반 Closed-Loop Inverse Kinematics(CLIK). 입력 EE pose는 Pinocchio의 $SE(3)$ interpolation으로 구현한 $SE(3)$ group filter로 평활화. 팔의 manipulability가 한계에 가까워지면 joint 각 offset을 Jacobian의 nullspace에 투영해 더한다.
- 손 제어: dex-retargeting의 vector optimizer를 dexterous hand와 gripper 형태 모두에 사용 (AnyTeleop Eq. 1과 같은 식).
- 하드웨어 / 속도: Unitree H1(7-DoF 팔 ×2, 6-DoF Inspire hand), Fourier GR-1(1-DoF jaw gripper). 전체 loop 60 Hz, 눈당 480×640 stereo video.
- 단일 RGB-D 적용: 손목 pose 출처가 Vision Pro이므로 직접 대응하지 않는다. 다만 "head 기준 상대 위치" 사상은 카메라 기준이 아닌 operator 몸 기준 frame으로 손목을 표현한다는 점에서, 단일 RGB-D에서 torso/어깨 keypoint를 기준 frame으로 삼는 설계의 근거가 된다 (본 조사자의 평가).
- PiPER 적용 (본 조사자의 평가): nullspace 투영에 의한 manipulability 보정은 7-DoF 전제다. 6-DoF PiPER에는 nullspace가 없어 이 보정이 무효이며, 대신 가중 IK(아래 xr_teleoperate, Bunny) 또는 RangedIK식 완화가 필요하다.
- 라이선스: Apache-2.0 (LICENSE: "Copyright [2024] [Xuxin Cheng, Jialong Li, Shiqi Yang, Ge Yang and Xiaolong Wang]").
- 한계 (논문): haptic feedback 부재 등.

**Unitree xr_teleoperate** [unitree2025xrteleoperate]
- 형태: Unitree Robotics의 공개 저장소(논문 아님). https://github.com/unitreerobotics/xr_teleoperate . Apple Vision Pro, PICO 4 Ultra Enterprise, Meta Quest 3 지원. README는 Open-TeleVision, dex-retargeting, vuer, Pinocchio, CasADi 위에 구축되었다고 명시.
- 팔 IK (`teleop/robot_control/robot_arm_ik.py`, main 브랜치를 직접 읽어 확인; 파일의 첫 번째 IK class 기준): Pinocchio의 CasADi interface(`pinocchio.casadi`)로 양 손목 frame의 오차 함수를 symbolic하게 만들고, CasADi `Opti` + IPOPT로 다음을 푼다.
  $$\min_{q}\ 50\,\lVert e_{\text{trans}}(q;T_L,T_R)\rVert^2 + \lVert e_{\text{rot}}(q;T_L,T_R)\rVert^2 + 0.02\,\lVert q\rVert^2 + 0.1\,\lVert q-q_{\text{last}}\rVert^2 \quad\text{s.t.}\quad q_{\min}\le q\le q_{\max}$$
  - $q\in\mathbb{R}^{n_q}$ [rad]: 양팔(reduced model)의 joint position. $T_L,T_R\in SE(3)$: 좌/우 손목 목표 pose(4×4 동차 변환).
  - $e_{\text{trans}}\in\mathbb{R}^{6}$ [m]: 좌·우 손목 위치 오차를 쌓은 벡터. $e_{\text{rot}}\in\mathbb{R}^{6}$ [rad]: 좌·우 방향 오차(회전 log)를 쌓은 벡터.
  - $q_{\text{last}}$ [rad]: 이전 해(초기값이자 smoothing 기준). 가중치 50 / 1 / 0.02 / 0.1은 코드의 상수.
  - IPOPT 설정: `max_iter=30`, `tol=1e-4`, `acceptable_tol=5e-4`, warm start. 해는 가중 이동 평균 filter(가중치 [0.4, 0.3, 0.2, 0.1])를 거친다.
  - 즉 **양팔을 하나의 최적화 변수로 묶어 동시에** 풀지만, 목적함수에 inter-hand 상대 pose 항은 없다.
- 설치 요건: README는 conda로 `pinocchio=3.1.0` 설치를 안내. 최신 release 버전 번호는 README에서 특정하지 못함(N/A; "v1.1 이상" 언급만 확인).
- 라이선스: Apache-2.0 (LICENSE: "Copyright [2025] [HangZhou YuShu TECHNOLOGY CO.,LTD.]").
- PiPER 적용 (본 조사자의 평가): 이 구조(Pinocchio + CasADi + IPOPT, 위치 가중치 ≫ 방향 가중치, 이전 해 정규화)는 URDF만 있으면 로봇을 바꿔 쓸 수 있어 PiPER용 baseline으로 가장 이식하기 쉽다. 위치 50 : 방향 1 가중치는 6-DoF에서 "방향을 먼저 포기"하는 relax 정책에 해당한다. 속도 limit과 충돌 항이 없다는 점은 보완이 필요하다. IPOPT 30회 반복의 solve time은 저장소에 수치가 없다(N/A).

**Bunny-VisionPro** [ding2025bunny]
- 서지: Runyu Ding, Yuzhe Qin, Jiyue Zhu, Chengzhe Jia, Shiqi Yang, Ruihan Yang, Xiaojuan Qi, Xiaolong Wang, "Bunny-VisionPro: Real-Time Bimanual Dexterous Teleoperation for Imitation Learning", IROS 2025, pp. 12248–12255. arXiv:2407.03162. peer-reviewed conference (Crossref 확인).
- 링크: https://arxiv.org/abs/2407.03162 , https://dingry.github.io/projects/bunny_visionpro , https://github.com/Dingry/BunnyVisionPro
- 저자가 말하는 기존 한계: 전통적 방식은 closed-form IK + nullspace 탐색으로 특이점 등을 다루지만 "전형적인 7-DoF 팔의 1-DoF nullspace는 충분한 유연성을 주지 못할 수 있다". 따라서 IK의 강한 제약을 완화하는 최적화로 정식화한다.
- 팔 제어 수식 (Eq. 4–6):
  $$L_{\text{arm}}=L_{\text{ik}}+L_{\text{sin}}+L_{\text{col}},\qquad L_{\text{ik}}=\beta_{\text{pos}}\lVert p_{\text{ee}}-p_{\text{wrist}}\rVert_2+\beta_{\text{rot}}\cdot\arccos\!\left(2\langle q_{\text{ee}},q_{\text{wrist}}\rangle^2-1\right)$$
  $$L_{\text{sin}}=\begin{cases}1-\dfrac{\sqrt{\det[\mathbf{J}\mathbf{J}^{\top}]}}{\lambda}, & s_0<s_{\text{low}}\\[4pt] 0, & \text{otherwise}\end{cases},\qquad L_{\text{col}}=\frac{1}{\sum_{i=1}^{m}\sum_{j=1}^{m}\mathrm{dist}(e_i,e_j)\,\mathbb{1}(e_i,e_j)+\epsilon}$$
  - $p_{\text{ee}},p_{\text{wrist}}\in\mathbb{R}^3$ [m]: 로봇 end-effector 위치와 사람 손목 위치. $q_{\text{ee}},q_{\text{wrist}}$: 각각의 단위 quaternion. $\langle\cdot,\cdot\rangle$: 내적. $\arccos(2\langle\cdot,\cdot\rangle^2-1)$ [rad]는 두 방향 사이의 회전각.
  - $\beta_{\text{pos}},\beta_{\text{rot}}$: 위치/방향 오차 균형 가중치(값은 본문에서 N/A).
  - $\mathbf{J}\in\mathbb{R}^{6\times n}$: spatial Jacobian. $\sqrt{\det[\mathbf{J}\mathbf{J}^{\top}]}$: manipulability index. $s_0$: 최소 singular value. $s_{\text{low}}$: 특이점 penalty의 trigger 임계값. $\lambda$: temperature factor.
  - $e_i$: link를 근사하는 sphere($m$개). $\mathrm{dist}$ [m]: sphere 간 Euclidean 거리. $\mathbb{1}(\cdot,\cdot)$: 충돌 검사 필요 여부 indicator(같은 link, 부모–직계 자식 link 쌍은 제외). $\epsilon$: 수치 안정화 상수.
- Bimanual 초기화 모드 (Appendix A): 두 로봇 손 사이 거리가 두 사람 손 사이 거리와 일치하도록 유지해야 하지만 초기 거리가 다를 수 있으므로 정렬 모드를 제공한다 — `ALIGN_SEPARATELY`(각 팔 독립), `ALIGN_CENTER`(두 로봇 EE의 중점을 두 사람 손의 중점에 정렬), `ALIGN_LEFT` / `ALIGN_RIGHT`(한쪽 손 기준 정렬). 사상은 "초기 human frame 대비 움직임을 초기 robot frame에서 재현"하는 상대 방식이며 예시로 "오른손을 0.1 m 전진하면 로봇 오른쪽 EE도 같은 양 이동"을 든다(1:1 scale).
- 하드웨어 / 계산 시간 (Table 1, CPU i7-12700KF): Motion Control IK only 0.74 ms, + collision 7.85 ms, + singularity 10.42 ms, + collision + singularity 15.93 ms. Retargeting(loop joint 처리 포함) 3.43 ms. 저자는 특이점·충돌 회피 포함 60 Hz 초과 real-time을 주장. 로봇: UFactory xArm-7 ×2 + 6-DoF Ability hand ×2 (24-DoF), RealSense L515 ×2.
- 정량 결과: Telekinesis benchmark 10개 과제에서 성공 횟수(10회 중) Bunny-VisionPro 10,10,9,7,10,9,10,10,10,10 (AnyTeleop 10,10,6,8,9,7,7,10,10,9). 실제 로봇 bimanual 장기 과제와 imitation learning 실험 포함.
- 단일 RGB-D 적용: 손목 pose 출처가 Vision Pro. 팔 제어 모듈은 손목 pose만 받으므로 입력을 RGB-D 추정으로 교체하는 것은 구조상 가능하나 검증된 바 없다.
- PiPER 적용 (본 조사자의 평가): $L_{\text{arm}}$의 세 항은 6-DoF에도 그대로 정의된다($\mathbf{J}\in\mathbb{R}^{6\times 6}$이면 $\sqrt{\det[\mathbf{JJ}^\top]}=|\det\mathbf{J}|$). 6-DoF에서는 $L_{\text{sin}}$이 활성화되는 순간 pose 추종 오차가 반드시 발생하므로, 조립 작업 영역이 특이점에서 멀도록 base 배치를 정하는 것이 선행되어야 한다. `ALIGN_CENTER` 초기화는 두 PiPER base 간격이 사람 어깨 폭과 다를 때의 표준 처리로 채택할 만하다.
- 라이선스: MIT (LICENSE: "Copyright (c) 2024. BunnyVisionPro Authors").
- 한계 (논문): 손가락 self-occlusion 시 Vision Pro tracking이 부정확해 명령이 떨림; 가벼운 접촉의 haptic 변화를 느끼기 어려움.

---

### Bimanual retargeting

두 손을 각각 독립된 6D pose 목표로 두 팔에 사상하면, 각 팔의 추종 오차가 서로 무관하게 발생하므로 **두 end-effector 사이의 상대 pose 오차는 두 팔 오차의 합**이 된다. 조립(한 손이 base 부품을 잡고 다른 손이 삽입)에서 과제 성패를 결정하는 것은 world 기준 절대 pose가 아니라 이 상대 pose다. 이 절은 (1) 상대/절대 변수로 양팔 task space를 다시 쓰는 고전 formulation, (2) 2024–2026년 teleoperation 시스템이 inter-hand 관계를 실제로 어떻게 처리하는지를 정리한다.

본 조사의 검색 범위(arXiv/웹 검색, 2024–2026)에서는 **vision 기반 teleoperation retargeting의 IK 목적함수에 inter-hand 상대 pose 항을 명시적으로 넣은 논문을 찾지 못했다.** 확인된 사례는 (a) 초기화 단계에서 두 손 간격을 맞추는 정렬/scale 규칙(Bunny-VisionPro, Duan et al.), (b) 추론된 bimanual action에 따라 fixed-offset 목적항을 켜는 shared control(Rakita et al. 2019), (c) 물체 상태를 추종하게 하여 상대 관계를 간접적으로 보존하는 simulation RL(DexMachina, ManipTrans)이다. 따라서 아래 고전 formulation을 teleoperation IK에 직접 결합하는 것이 본 프로젝트의 설계 여지로 남는다 (본 조사자의 평가).

#### Cooperative task space (Chiacchio–Chiaverini–Siciliano)

- **서지**: P. Chiacchio, S. Chiaverini, B. Siciliano, "Direct and Inverse Kinematics for Coordinated Motion Tasks of a Two-Manipulator System", ASME Journal of Dynamic Systems, Measurement, and Control 118(4):691–697, 1996. DOI 10.1115/1.2802344. [chiacchio1996direct]
- **분류**: peer-reviewed journal. 서지는 Crossref로 확인했으나 **원문은 열람하지 못했다.** 아래 수식은 이 formulation을 재서술한 Almeida & Karayiannidis (arXiv:1905.01248, arXiv comment상 ISRR 2019 채택) [almeida2019asymmetric] Sec. 3.2의 Eq. 1–5에서 옮긴 것이다. 관련 개관으로 Smith et al.의 dual-arm manipulation survey [smith2012dualarm]와 Springer Handbook of Robotics의 "Cooperative Manipulation" 장 [caccavale2016cooperative]이 있다(둘 다 서지만 확인).
- **다루는 문제**: 두 manipulator의 협조 동작을 각 팔의 end-effector 변수 대신 물리적 의미가 있는 **absolute**(두 손이 함께 옮기는 물체의 운동)와 **relative**(한 end-effector의 다른 end-effector에 대한 운동) 변수로 기술.
- **기존 한계 (Adorno et al.의 역사 서술)**: Uchiyama & Dauchez의 원 정식화는 "물체를 단단히 잡고 있다"는 가정이 필요했고, Chiacchio et al.이 이 가정을 완화하여 cooperative task space를 정의했다.
- **핵심 수식**:
  $$\mathbf{p}_a=\tfrac{1}{2}(\mathbf{p}_1+\mathbf{p}_2),\quad \mathbf{R}_a=\mathbf{R}_1\,\mathbf{R}_{k_{1,2}}\!\left(\tfrac{\vartheta_{1,2}}{2}\right),\qquad \mathbf{p}_r=\mathbf{p}_2-\mathbf{p}_1,\quad \mathbf{R}_r={}^{1}\mathbf{R}_2=\mathbf{R}_1^{\top}\mathbf{R}_2$$
  $$\mathbf{v}_a=\tfrac{1}{2}(\mathbf{v}_1+\mathbf{v}_2),\qquad \mathbf{v}_r=\mathbf{v}_2-\mathbf{v}_1,\qquad \begin{bmatrix}\mathbf{v}_a\\ \mathbf{v}_r\end{bmatrix}=\underbrace{\begin{bmatrix}\tfrac12 I_6 & \tfrac12 I_6\\ -I_6 & I_6\end{bmatrix}}_{L_{\text{cts}}\in\mathbb{R}^{12\times 12}}\begin{bmatrix}\mathbf{v}_1\\ \mathbf{v}_2\end{bmatrix}$$
  - $\mathbf{p}_i\in\mathbb{R}^3$ [m], $\mathbf{R}_i\in SO(3)$: 팔 $i\in\{1,2\}$ end-effector의 위치/방향(공통 기준 frame).
  - $\mathbf{p}_a,\mathbf{R}_a$: absolute frame의 위치/방향. $\mathbf{R}_{k}(\vartheta)$: 축 $k$ 둘레 각 $\vartheta$ 회전. $k_{1,2}$ (단위 벡터), $\vartheta_{1,2}$ [rad]: ${}^{1}\mathbf{R}_2$의 angle-axis 표현. 즉 absolute 방향은 두 방향의 "중간" 회전.
  - $\mathbf{p}_r$ [m], $\mathbf{R}_r$: relative 위치/방향.
  - $\mathbf{v}_i=[\dot{\mathbf{p}}_i^{\top}\ \boldsymbol{\omega}_i^{\top}]^{\top}\in\mathbb{R}^6$ [m/s, rad/s]: end-effector twist. $\mathbf{v}_a,\mathbf{v}_r\in\mathbb{R}^6$: absolute/relative twist.
  - $L_{\text{cts}}$는 정방·비특이이므로 $(\mathbf{v}_a,\mathbf{v}_r)$로부터 $(\mathbf{v}_1,\mathbf{v}_2)$를 유일하게 복원한다: $\mathbf{v}_1=\mathbf{v}_a-\tfrac12\mathbf{v}_r$, $\mathbf{v}_2=\mathbf{v}_a+\tfrac12\mathbf{v}_r$.
  - 각 팔 Jacobian $J_i\in\mathbb{R}^{6\times n_i}$, $\mathbf{v}_i=J_i\dot{\mathbf{q}}_i$ ($\dot{\mathbf{q}}_i\in\mathbb{R}^{n_i}$ [rad/s])를 대입하면
    $$J_a=\tfrac12\begin{bmatrix}J_1 & J_2\end{bmatrix}\in\mathbb{R}^{6\times(n_1+n_2)},\qquad J_r=\begin{bmatrix}-J_1 & J_2\end{bmatrix}\in\mathbb{R}^{6\times(n_1+n_2)}$$
    을 얻는다(위 두 식에서 대입으로 유도; Almeida & Karayiannidis는 여기에 twist 기준점을 옮기는 행렬 $W$를 추가로 곱한 $J_{\text{cts}}=L_{\text{cts}}WJ$ 형태로 쓴다).
- **학습 요소**: 없음.
- **하드웨어 / 계산 시간 / 정량 결과**: 원문 미열람으로 N/A.
- **단일 RGB-D 카메라 적용 가능성 (본 조사자의 평가)**: 사람 쪽에서도 같은 변환을 적용해 $(\mathbf{p}_a^{h},\mathbf{R}_a^{h},\mathbf{p}_r^{h},\mathbf{R}_r^{h})$를 만들 수 있다. 한 카메라가 두 손을 동시에 관측하면 extrinsic calibration 오차 같은 공통 오차는 $\mathbf{p}_r^{h}$에서 상쇄되지만, 손마다 독립적인 depth noise와 occlusion 오차는 상쇄되지 않는다.
- **PiPER 6-DoF 적용 시 필요한 변경 (본 조사자의 평가)**:
  - $n_1=n_2=6$이면 $[J_a;J_r]\in\mathbb{R}^{12\times 12}$로 정방이다. Relative(6) + absolute(6)를 모두 정확히 맞추면 여유가 없다. 그러나 CTS로 쓰는 실익은 **가중치를 변수별로 줄 수 있다**는 데 있다. 조립 mode에서는 relative task에 높은 가중치, absolute task에 낮은 가중치를 주어 limit·특이점으로 인한 오차가 absolute 쪽으로 빠지게 한다:
    $$\min_{\dot{\mathbf{q}}\in\mathbb{R}^{12}}\ \lVert J_r\dot{\mathbf{q}}-(\mathbf{v}_r^{\star}+K_r\mathbf{e}_r)\rVert_{W_r}^2+\lVert J_a\dot{\mathbf{q}}-(\mathbf{v}_a^{\star}+K_a\mathbf{e}_a)\rVert_{W_a}^2+\lambda\lVert\dot{\mathbf{q}}\rVert^2\quad\text{s.t.}\quad \dot{\mathbf{q}}_{\min}\le\dot{\mathbf{q}}\le\dot{\mathbf{q}}_{\max},\ \ \mathbf{q}_{\min}\le\mathbf{q}+\dot{\mathbf{q}}\Delta t\le\mathbf{q}_{\max}$$
    ($\mathbf{e}_r,\mathbf{e}_a\in\mathbb{R}^6$ [m, rad]: relative/absolute pose 오차, $K_r,K_a\in\mathbb{R}^{6\times6}$ [1/s]: gain, $W_r\succ W_a$: 가중치, $\lambda>0$: damping, $\Delta t$ [s]: 제어 주기. 이 식은 본 조사자의 조합이며 특정 논문의 식이 아니다.)
  - mink의 `RelativeFrameTask`(한 frame의 pose를 다른 frame 기준으로 지정)와 dual-arm 예제가 이 구성의 구현 수단이다 [zakka2026mink].
  - 두 PiPER base 사이의 변환(base-to-base extrinsic)이 부정확하면 로봇 쪽 relative pose 계산 자체가 틀어지므로, 조립 정밀도 요구 수준의 base 간 calibration이 선행되어야 한다.
- **코드 / 라이선스**: Chiacchio et al. 원 논문 코드 N/A. Almeida & Karayiannidis는 github.com/diogoalmeida 아래의 "asymmetric manipulation" 저장소를 논문 각주에 적고 있다(PDF 텍스트 추출상 정확한 저장소명 표기와 라이선스는 본 조사에서 미확인).
- **한계**: 대칭적 absolute 정의는 두 팔이 relative 운동을 반반씩 분담하게 만든다. 한 팔만 움직이는 비대칭 분담이 필요한 경우(one hand fixed)에 대해 Almeida & Karayiannidis는 asymmetric relative motion space와 extended relative Jacobian을 제안한다.

#### Relative Jacobian

- **서지**: C. L. Lewis, "Trajectory generation for two robots cooperating to perform a task", IEEE ICRA 1996, vol. 2, pp. 1626–1631, DOI 10.1109/ROBOT.1996.506945 [lewis1996trajectory]; Rodrigo S. Jamisola, Rodney G. Roberts, "A more compact expression of relative Jacobian based on individual manipulator Jacobians", Robotics and Autonomous Systems 63:158–164, 2015, DOI 10.1016/j.robot.2014.08.011 [jamisola2015relative].
- **분류**: peer-reviewed conference / journal. 두 문헌 모두 서지만 Crossref로 확인했고 **원문은 열람하지 못했다.** 아래 내용은 Almeida & Karayiannidis [almeida2019asymmetric]의 서술(Eq. 25–28)에 근거한다. 참고로 Almeida & Karayiannidis는 relative Jacobian formulation의 출처로 Lewis & Maciejewski (1990, IEEE International Conference on Systems Engineering)를 인용한다.
- **핵심 아이디어**: 양팔 시스템을 하나의 kinematic chain으로 보고 **relative 운동만을 primary task**로 삼는다. Absolute 운동은 relative Jacobian의 redundant space에 속하게 되어 secondary task(self-collision/장애물 회피, joint limit 회피)에 쓸 수 있다.
- **핵심 수식**:
  $$\mathbf{v}_r=J_r\dot{\mathbf{q}},\qquad \dot{\mathbf{q}}=J_r^{\dagger}\mathbf{v}_r+(I_{2n}-J_r^{\dagger}J_r)\boldsymbol{\zeta},\qquad \dim\mathcal{N}(J_r)\ \ge\ \dim\mathcal{N}(J_1)+\dim\mathcal{N}(J_2)$$
  - $J_r\in\mathbb{R}^{6\times 2n}$: relative Jacobian ($n$ = 각 팔 DoF). $\dot{\mathbf{q}}\in\mathbb{R}^{2n}$ [rad/s]: 양팔 joint 속도. $J_r^{\dagger}$: pseudoinverse. $\boldsymbol{\zeta}\in\mathbb{R}^{2n}$: 임의의 secondary 속도. $\mathcal{N}(\cdot)$: nullspace. $\mathrm{rank}(J_r)\le 6$.
- **PiPER 6-DoF 적용 (본 조사자의 평가)**: 이 부등식이 6-DoF 팔에 주는 의미가 크다. 팔 하나는 $\dim\mathcal{N}(J_i)=0$(비특이 자세)이지만, relative task만 primary로 두면 $J_r\in\mathbb{R}^{6\times 12}$이므로 nullspace가 최소 6차원이다. 즉 **non-redundant 팔 2대가 relative task에 대해서는 redundant 시스템이 된다.** 조립에서 "두 부품의 상대 pose"만 엄격히 제어하고 "작업 위치 전체"는 nullspace에 맡기면 joint limit·특이점·충돌 회피를 위한 자유도가 확보된다. 단, operator가 지시한 absolute 위치에서 벗어나는 것을 허용해야 하므로 시각 피드백과의 일관성이 떨어질 수 있다.
- **그 밖의 필드**: 학습 요소 없음. 하드웨어·계산 시간·정량 결과·코드는 원문 미열람으로 N/A.

#### Cooperative dual task-space (Adorno et al.)

- **서지**: Bruno Vilhena Adorno, Philippe Fraisse, Sébastien Druon, "Dual position control strategies using the cooperative dual task-space framework", IEEE/RSJ IROS 2010, pp. 3955–3960. DOI 10.1109/IROS.2010.5650218. [adorno2010dual]
- **분류**: peer-reviewed conference (Crossref 확인; HAL 공개본 lirmm-00535889로 본문 열람).
- **링크**: https://hal-lirmm.ccsd.cnrs.fr/lirmm-00535889v1
- **다루는 문제**: cooperative task space를 dual quaternion으로 표현하여 위치와 방향을 하나의 연산자로 다루는 compact한 양팔 표현.
- **기존 한계 (저자 서술)**: Chiacchio et al.은 방향을 별도로 표현했고 Caccavale et al.이 quaternion으로 확장했다. 저자는 여기서 더 나아가 translation과 rotation을 dual quaternion 하나로 표현한다.
- **핵심 수식** (Definition 1):
  $$\underline{x}_r=\underline{x}_2^{*}\,\underline{x}_1,\qquad \underline{x}_a=\underline{x}_2\,\underline{x}_r^{1/2}$$
  - $\underline{x}_1,\underline{x}_2$: 두 팔 end-effector pose를 나타내는 단위 dual quaternion (8개 실수 성분; rotation quaternion + translation [m] 정보). $\underline{x}_2^{*}$: conjugate.
  - $\underline{x}_r$: relative dual position (팔 2의 frame에서 본 팔 1의 pose). $\underline{x}_r^{1/2}$: $\underline{x}_r$의 회전각의 절반과 translation의 절반에 해당하는 변환. $\underline{x}_a$: absolute dual position.
  - Task Jacobian: $\dot{\underline{u}}_d=J_{\text{task}}\dot{\boldsymbol{\theta}}_R$, $\boldsymbol{\theta}_R=[\boldsymbol{\theta}_1^{\top}\ \boldsymbol{\theta}_2^{\top}]^{\top}$ [rad] (양팔 joint 벡터). Relative dual position의 Jacobian은 $\dot{\underline{x}}_r=\dot{\underline{x}}_2^{*}\underline{x}_1+\underline{x}_2^{*}\dot{\underline{x}}_1$을 Hamilton operator로 전개하여 각 팔의 dual-quaternion Jacobian으로부터 얻는다.
- **제어 primitive**: relative dual position control, relative distance control 등 task 변수의 일부만 지정하는 전략을 제시. 저자는 "12-DoF 미만의 로봇에서는 absolute와 relative dual position을 모두 지정하면 secondary task를 수행할 수 없다"고 명시한다.
- **학습 요소**: 없음.
- **하드웨어 / 실험**: HOAP-3 humanoid로 풍선 잡기, 물 따르기 과제. Relative distance control의 추종 오차는 무시할 수준이었고, full dual position control에서는 "양팔 시스템이 이 task 정의에 대해 underactuated"여서 absolute 변수 추종 오차가 더 컸다고 보고. 계산 시간 N/A.
- **단일 RGB-D 카메라 적용 가능성**: teleoperation 입력을 다루지 않음(N/A).
- **PiPER 6-DoF 적용 (본 조사자의 평가)**: "12-DoF 미만이면 absolute+relative 동시 지정 시 여유 없음"이라는 저자 진술은 6+6=12-DoF인 PiPER 양팔이 정확히 경계선에 있음을 뜻한다. Relative distance(1D)만, 또는 relative pose(6D)만 엄격히 거는 primitive를 조립 단계에 따라 선택하는 운용이 합리적이다. Dual quaternion 표현은 구현 라이브러리 의존성이 생기므로, 일반적인 $SE(3)$ log 오차로 같은 task를 정의해도 충분하다.
- **코드 / 라이선스**: 논문에 코드 언급 N/A.
- **한계**: kinematic 제어만 다루며 힘은 다루지 않는다(저자가 본문에서 명시).

#### 2024–2026 teleoperation 시스템의 inter-hand 처리

**Bunny-VisionPro의 bimanual 초기화 모드** [ding2025bunny] — 앞 절 참조. 요지: "두 로봇 손 사이 거리를 두 사람 손 사이 거리와 일치시켜야 자연스러운 협조가 된다"는 요구를 IK 제약이 아니라 **초기화 시점의 정렬 규칙**(`ALIGN_CENTER` 등)으로 처리한다. 이후에는 각 팔이 독립적으로 $L_{\text{arm}}$을 최소화하므로, 운용 중 상대 pose는 각 팔의 추종 정확도에 맡겨진다.

**Duan et al. (MR 기반 semi-autonomous bimanual telemanipulation)** [duan2026mr]
- 서지: Shifei Duan, Zhe Wang, Francesco De Pace, Minas Liarokapis, "Scalable, Intuitive, Mixed Reality-Based Semi-Autonomous Robotic Telemanipulation for the Execution of a Fine-Grained Bimanual Task", arXiv:2610.25006 (2026-10-18).
- 분류: arXiv comment에 "Accepted to IROS 2026"이라고 저자가 기재. Proceedings 레코드는 본 조사에서 확인하지 못했으므로 **arXiv-only(저자 표기상 IROS 2026 채택)** 로 분류.
- 문제 / 기존 한계: 기존 telemanipulation은 operator 숙련도에 크게 의존하고 시연 과제가 단순하여 산업 응용의 정밀도 요구를 충족하지 못한다. Bimanual 과제는 한 팔의 misalignment가 다른 팔과의 동기화 요구 때문에 누적되어 오차 허용도가 훨씬 낮다.
- Retargeting 수식 (Eq. 1–3):
  $$s=\frac{\lVert p_{R,\text{robot}}^{0}-p_{L,\text{robot}}^{0}\rVert}{\lVert p_{R,\text{hand}}^{0}-p_{L,\text{hand}}^{0}\rVert},\qquad p_{\text{robot}}^{t}=p_{\text{robot}}^{0}+s\,(p_{\text{hand}}^{t}-p_{\text{hand}}^{0}),\qquad R_{\text{robot}}^{t}=R_{\text{robot}}^{0}\,A\,(R_{\text{hand}}^{0})^{\top}R_{\text{hand}}^{t}\,A^{\top}$$
  - $p_{L/R,\text{robot}}^{0}, p_{L/R,\text{hand}}^{0}\in\mathbb{R}^3$ [m]: calibration 시점의 좌/우 로봇 EE 위치와 좌/우 사람 손목 위치. $s$ [무차원]: **로봇 EE 간 거리와 사람 손목 간 거리의 비**로 정한 scale factor.
  - $p_{\text{hand}}^{t}, p_{\text{robot}}^{t}$ [m]: 시각 $t$의 손목 위치와 EE 목표 위치. $R^{t}_{\text{hand}}, R^{t}_{\text{robot}}\in SO(3)$: 방향. $A=(R_{\text{robot}}^{0})^{\top}R_{\text{hand}}^{0}$: 정렬 행렬.
  - 즉 양손 간 초기 거리 비로 전체 변위 scale을 정하므로, 위치 변위에 관해서는 사람 양손의 상대 기하가 로봇 양팔에 **닮음(similarity) 변환**으로 보존된다. 손 pose에는 low-pass filter를 적용(종류·cutoff는 N/A).
- 정밀 보조 (Trajectory Execution Control, Algorithm 1): 자율 궤적 실행 중 사용자 입력 증분 $\lVert\vec\Delta\rVert>\epsilon$이 감지되면 실행 속도를 0으로 두고 궤적에 증분을 더하며, 입력이 2초간 없으면 정상 속도로 재개한다. Pinch-and-drag gesture로 translation, 양손 pinch 후 회전으로 orientation을 조정.
- 하드웨어: 6-DoF UR5e ×2, 각각 parallel jaw gripper + wrist RealSense D435i, 전방 D435i 1대, Apple Vision Pro. 제어 50 Hz. Cartesian compliance controller.
- 정량 결과: 과제는 connector를 enclosure에 **1 mm tolerance**로 삽입하는 bimanual peg-in-hole. 데이터 수집 시 삽입 성공률 TEC 1.00, Hybrid Telemanipulation 0.91, Conventional Telemanipulation 0.81. 각 방식 30개 demonstration으로 학습한 ACT policy의 30회 rollout 전체 성공률: CT 0.03(1/30), HT 0.67(20/30), TEC 0.77(23/30).
- 단일 RGB-D 적용: 손 추적은 Vision Pro. 물체 pose 추정에는 RGB-D + FoundationPose를 사용.
- PiPER 적용 (본 조사자의 평가): **6-DoF 팔 2대 + parallel gripper + 1 mm 조립**이라는 설정이 본 프로젝트와 가장 가깝다. 핵심 시사점은 (i) 순수 teleoperation(CT)으로는 1 mm 삽입 성공률이 낮고 policy 학습 데이터 품질도 낮다는 것, (ii) 삽입 직전의 미세 조정을 "증분 입력 + 일시 정지" 방식으로 분리하면 성공률이 오른다는 것이다. inter-hand 거리 비 scale은 구현이 한 줄이므로 기본값으로 채택할 만하다.
- 코드 / 라이선스: 본문에서 자체 코드 저장소 N/A (Vision Pro streaming은 Improbable-AI/VisionProTeleop 사용).
- 한계: TEC는 수정이 잦을수록 정지가 늘어 실행 시간이 가장 길다(저자 서술).

**UniBiDex** [li2026unibidex]
- 서지: Zhongxuan Li, Zeliang Guo, Jun Hu, David Navarro-Alarcon, Jia Pan, Hongmin Wu, Peng Zhou, "UniBiDex: A Unified Teleoperation Framework for Robotic Bimanual Dexterous Manipulation", arXiv:2601.04629 (2026-01-08). arXiv-only.
- 사상 (Eq. 1–2): 각 측 $i\in\{L,R\}$에 대해 ${}^{V}\Delta T_{C_i}(t)=({}^{V}T_{C_i}^{0})^{-1}\,{}^{V}T_{C_i}(t)$, ${}^{R}T_{E_i}^{\text{des}}(t)={}^{V}\Delta T_{C_i}(t)\,{}^{R}T_{E_i}^{0}$. 여기서 ${}^{V}T_{C_i}(t)\in SE(3)$는 virtual base frame에서의 controller pose, ${}^{V}T_{C_i}^{0}$는 $t=0$의 controller pose, ${}^{R}T_{E_i}^{0}$는 $t=0$의 로봇 EE pose, ${}^{R}T_{E_i}^{\text{des}}(t)$는 EE 목표 pose. 즉 팔별 **초기 pose 대비 상대 $SE(3)$ 변위** 사상이며 scale은 1.
- IK (Eq. 3): $\Delta\mathbf{q}_i^{\text{task}}=\arg\min_{\Delta\mathbf{q}}\ \lVert J_i\Delta\mathbf{q}-\mathbf{e}_i^{\text{cart}}\rVert^2+\omega_q\lVert\Delta\mathbf{q}-\Delta\mathbf{q}_{C_i}\rVert^2+\mu^2\lVert\Delta\mathbf{q}\rVert^2$. $J_i\in\mathbb{R}^{6\times 7}$: 팔 $i$의 geometric Jacobian, $\mathbf{e}_i^{\text{cart}}=\mathrm{Log}({}^{R}T_{E_i}(t)^{-1}\,{}^{R}T_{E_i}^{\text{des}}(t))^{\vee}\in\mathbb{R}^6$ [m, rad], $\Delta\mathbf{q}_{C_i}$ [rad]: leader arm의 joint 증분(VR mode에서는 0), $\omega_q$: joint matching 가중치, $\mu$: damping.
- Bimanual coordination: 사전 기록한 "최적 양팔 configuration" 집합 $\mathcal{Q}_{\text{ref}}$(실험에서는 10개, 과제당 5–10분의 1회 calibration)에서 현재 상태에 가장 가까운 쌍 $(q_L^{*},q_R^{*})$을 골라, nullspace 증분 $\Delta q_{i,\text{null}}=k_n(I-J_i^{\dagger}J_i)\Delta q_i^{\text{task}}$로 각 팔을 그쪽으로 끌어당긴다.
- **inter-hand 상대 pose 제약은 없다.** 저자 스스로 선행 연구에 대해 "팔 간 협조가 단순 휴리스틱에 의존한다"고 비판하지만, 제안 방법도 reference configuration 쌍을 통한 간접 협조다.
- 실험: 7-DoF 팔 2대, Meta Quest 3(VR mode) 및 GELLO 방식 leader arm. 4명 × 2 mode × 5회 주방 정리 장기 과제. 전체 과제 성공 UniBiDex(VR) 24/40, Naive VR 18/40, UniBiDex(leader–follower) 30/40.
- PiPER 적용 (본 조사자의 평가): nullspace 기반 coordination은 dual 7-DoF의 여유 자유도를 전제하므로 6-DoF PiPER에는 그대로 적용되지 않는다. $\mathcal{Q}_{\text{ref}}$ 아이디어는 "선호 자세 쪽으로 약하게 끌어당기는 posture task"로 QP에 낮은 가중치로 넣을 수 있으나 그만큼 EE 오차가 생긴다.
- 코드 / 라이선스: 논문은 하드웨어·소프트웨어 공개를 주장하나 저장소 URL과 라이선스는 본 조사에서 확인하지 못함(N/A).

**MIRROR** [li2026mirror]
- 서지: Junheng Li, Lizhi Yang, Aaron D. Ames, "MIRROR: Visual Motion Imitation via Real-time Retargeting and Teleoperation with Parallel Differential Inverse Kinematics", arXiv:2603.23995 (2026-03-25, "8 pages, 7 figures"). arXiv-only.
- 문제 / 기존 한계: differential IK는 빠르지만 local 선형화에 의존하여 joint limit, 특이점, 활성화된 충돌 경계 근처에서 갇힌다(basin-dependent). Global IK는 탈출 가능하지만 real-time에 너무 느리다.
- 파이프라인: (1) Stereolabs ZED 2i stereo camera의 Body Tracking(Body38 skeleton) → 3D keypoint → body frame 변환 → confidence gating / jump rejection / multi-body rejection을 갖춘 low-pass filter. (2) Task-space command scaling 및 continuation. (3) GPU 병렬 distributed differential IK + self-collision CBF + Lyapunov 기반 후보 선택.
- 핵심 수식:
  - Filter (Eq. 1): $\bar p_t=\bar p_{t-1}$ (invalid일 때); $\lambda_{\text{jr}}p_t+(1-\lambda_{\text{jr}})\bar p_{t-1}$ ($\lVert p_t-\bar p_{t-1}\rVert>\tau_{\text{jr}}$일 때); $\alpha_{\text{jr}}p_t+(1-\alpha_{\text{jr}})\bar p_{t-1}$ (그 외). $p_t\in\mathbb{R}^3$ [m]: 측정 keypoint, $\bar p_t$: filter 상태, $\tau_{\text{jr}}$ [m]: jump 임계값, $\lambda_{\text{jr}}\ll\alpha_{\text{jr}}$ [무차원]: 혼합 계수.
  - Scaling (Eq. 2): $x_d^{\text{pos}}=\beta_t(p_t-p_c)+x_c$. $p_c$ [m]: skeleton body anchor 위치, $x_c$ [m]: 로봇 torso CoM, $\beta_t$ [무차원]: keypoint별 scale.
  - Continuation (Eq. 3): $x_d(\alpha)=(1-\alpha)x+\alpha x_d$, $\alpha\in[0,1]$, 격자 $\alpha_j=j/K$.
  - 병렬 QP (Eq. 7–10), 각 팔 chain·각 $\alpha_j$마다:
    $$\Delta q(\alpha_j)\in\arg\min_{\Delta q}\ \tfrac12\lVert J(q)\Delta q-\alpha_j e(q)\rVert_{W_x}^2+\tfrac12\lVert\Delta q\rVert_{W_q}^2\quad\text{s.t.}\quad \nabla h_i(q)^{\top}\Delta q\ge-\gamma h_i(q),\ \ \Delta q_{\min}\le\Delta q\le\Delta q_{\max},\ \ q_{\min}\le q+\Delta q\le q_{\max}$$
    $q\in\mathbb{R}^{n}$ [rad], $\Delta q$ [rad]: joint 증분, $e(q)=x_d-x(q)$: 최종 목표 오차, $J(q)$: task Jacobian, $W_x,W_q\succ0$: 대각 가중치, $h_i(q)=\lVert x_i^{\text{pos}}(q)-c_o(q)\rVert^2-\rho_i^2$ [m$^2$]: self-collision 안전 함수(추적점 $x_i^{\text{pos}}$와 body sphere 중심 $c_o$, $\rho_i=R_o+r_i+m$: sphere 반경 + 팔 두께 + margin [m]), $\gamma>0$: discrete-time CBF gain.
  - 선택 규칙 (Eq. 11–15): $V(q)=\tfrac12 e^{\top}We$, 예측 $\hat V^{+}(\Delta q)=\tfrac12(e-J\Delta q)^{\top}W(e-J\Delta q)$, 조건 $\hat V^{+}(\Delta q(\alpha_j))\le V(q)-\eta$ ($\eta>0$)를 만족하는 후보만 채택.
- 학습 요소: IK에는 없음. 인식은 ZED SDK의 body tracking(학습 기반, 데이터 N/A).
- 하드웨어 / 계산 시간: Westwood Robotics THEMIS V2 Pro(40 actuated DoF) 상체. Desktop Intel Ultra 9 285K + RTX 5090. CPU QP는 OSQP, GPU batch는 PyTorch 자체 ADMM solver. Table I solve time: Global IK(SQP) 176.57±4.20 ms; Monolithic QP 0.58±0.05 ms; Distributed QP 0.94±0.06 ms; 제안 방법(K=4096, η=0.0005) 4.10±0.04 ms. Latency: 인식 front-end부터 로봇이 joint 명령을 받기까지 평균 54.9 ms(tethered desktop); 영상 frame 분석으로 측정한 사람 동작 → 로봇 동작 end-to-end 약 170 ms(PD mode), 약 250 ms(WBC mode). 저자는 비교로 H2O 약 373 ms, HumanPlus 약 340 ms를 인용.
- 정량 결과 (시뮬레이션 250회 무작위 시행, 50-step 추종): 평균 손 추종 오차 16–22 mm 수준(예: K=4096, η=0.0005에서 16.67±7.58 mm, 최종 10.30±4.45 mm). Self-collision 위반 Monolithic QP 135/250 → 제안 방법 18/250(η=0.0005), 3/250(η=0.001). Stagnation 44/250 → 17/250, 7/250. η를 키우면 안전성은 오르고 추종 오차는 커진다. 실제 로봇은 왼손 추종 오차를 대표 시행 그림으로만 제시(수치 N/A).
- **inter-hand 상대 pose 보존**: 다루지 않는다. 오히려 "각 팔 chain별로 분산된 QP"로 푼다. 요청문에서 이 논문이 relative-pose 보존의 예로 거론되었으나 본문 확인 결과 해당하지 않는다.
- 단일 RGB-D 적용: stereo camera 1대(ZED 2i)의 3D skeleton을 쓰므로 "단일 depth 센서 + markerless"라는 점에서 본 프로젝트와 가장 유사한 입력 조건이다. Filter 설계(confidence gating, jump rejection)는 그대로 참고할 수 있다. 다만 저자의 자체 비교에서 vision 추정은 VR(Quest 3)보다 고주파 noise가 크다고 보고되며, 손목 **방향** 추적 정확도는 보고되지 않았다.
- PiPER 적용 (본 조사자의 평가): 6-DoF 팔은 nullspace가 없어 joint limit에 붙는 stagnation이 7-DoF보다 잦을 것으로 예상되므로 continuation + 후보 선택 발상이 유효하다. 변수가 팔당 6개로 작아 GPU 없이 CPU에서 수십 개 $\alpha_j$를 순차로 풀어도 real-time 범위일 가능성이 높다(MIRROR의 단일 QP 0.58 ms 기준의 추정이며 검증 필요). 평균 16 mm대의 추종 오차는 조립 정밀도와 거리가 멀다는 점도 함께 읽어야 한다.
- 코드 / 라이선스: 본문에서 저장소 N/A.
- 한계: 상체 retargeting만 시연. CBF 제약이 QP에 명시되어도 큰 step, 추종 성능, controller 지연 때문에 closed-loop invariance는 보장되지 않는다고 저자가 명시.

**DexMachina / ManipTrans (물체 상대 관계를 통한 간접 보존)** [mandi2026dexmachina; li2025maniptrans]
- 서지: Zhao Mandi, Yifan Hou, Dieter Fox, Yashraj Narang, Ajay Mandlekar, Shuran Song, "DexMachina: Functional Retargeting for Bimanual Dexterous Manipulation", ICML 2026, PMLR 306:86198–86213 (arXiv:2505.24853). Kailin Li, Puhao Li, Tengyu Liu, Yuyang Li, Siyuan Huang, "ManipTrans: Efficient Dexterous Bimanual Manipulation Transfer via Residual Learning", CVPR 2025, pp. 6991–7003 (arXiv:2503.21860). 둘 다 peer-reviewed conference (PMLR / Crossref 확인).
- 요지 (초록 기준): DexMachina는 "functional retargeting", 즉 사람 hand–object demonstration의 **물체 상태**를 추종하는 dexterous policy를 학습하며, 강도가 감쇠하는 virtual object controller curriculum을 쓴다. ManipTrans는 hand 궤적을 모방하는 generalist imitator를 사전 학습한 뒤 interaction 제약하에 residual module을 fine-tune하는 2단계 방법으로, 3.3K episode의 DexManipNet을 구축했다.
- 본 프로젝트와의 관계 (본 조사자의 평가): 두 방법 모두 simulation RL 기반의 offline 변환이며 multi-finger hand를 대상으로 한다. Real-time teleoperation retargeting은 아니다. 다만 "양손의 상대 관계는 손 pose가 아니라 물체(들)의 상태로 정의하는 편이 기능적으로 옳다"는 관점은, 조립에서 relative task를 gripper frame이 아닌 **잡힌 부품 frame 사이**에 정의해야 한다는 설계 지침으로 이어진다. 세부 방법·수식·수치는 object-centric 담당 조사에서 다루므로 여기서는 N/A로 둔다.

**Rakita et al. 2019의 fixed-offset assistance** [rakita2019shared] — 앞 절 참조. 본 조사에서 확인한 범위에서, teleoperation 중에 inter-hand 상대 translation/rotation offset 유지를 **목적항으로 명시적으로 추가**한 유일한 사례다(수식은 Supplementary에 있어 미확인).

---

### 정밀 teleoperation 보조 기법

Markerless 단일 RGB-D 입력은 손목 위치·방향 추정에 mm–cm 수준의 noise와 수십 ms 이상의 지연을 갖는다(예: MIRROR가 보고한 vision 추정의 고주파 noise, AnyTeleop의 hand pose 26–35 ms). 정밀 조립은 mm 이하의 상대 위치 제어를 요구한다. 이 간극은 retargeting/IK만으로는 메워지지 않으며, 사상 규칙(mapping) 자체에 scaling·clutching·filtering을 넣어 해결하는 것이 surgical teleoperation에서 확립된 방식이다 (본 조사자의 평가).

#### Absolute vs relative (incremental) mapping, clutching

- **정의와 출처별 수식**:
  - Relative mapping + scale + clutch (Rakita et al. HRI 2017 [rakita2017motion]): ${}^{r}p={}^{r}p_0+s({}^{h}p-{}^{h}p_0)$. 기호 정의는 해당 항목 참조. Clutch 버튼을 누르면 위치 사상이 분리되고, 놓는 순간의 손 위치와 로봇 위치가 새로운 $({}^{h}p_0,{}^{r}p_0)$가 된다(re-centering).
  - Relative $SE(3)$ mapping (UniBiDex [li2026unibidex] Eq. 1–2): ${}^{R}T_{E}^{\text{des}}(t)=\big(({}^{V}T_{C}^{0})^{-1}\,{}^{V}T_{C}(t)\big)\,{}^{R}T_{E}^{0}$.
  - Head-relative absolute mapping (Open-TeleVision [cheng2024opentelevision]): 위치는 "head 기준 손목 상대 위치"를 그대로, 방향은 절대 방향.
  - Relative motion의 강건성 (AnyTeleop [qin2023anyteleop]): RGB only에서 절대 위치는 부정확하나 연속 frame 간 상대 운동은 더 강건하다는 관찰에 근거해 상대 운동을 전달.
- **Clutch의 canonical 출처**: da Vinci 계열 시스템의 master clutch는 Guthart & Salisbury, "The Intuitive telesurgery system: overview and application", IEEE ICRA 2000, vol. 1, pp. 618–621 [guthart2000intuitive]가 표준 인용이며, teleoperation 일반의 scaling·indexing(clutching)은 Springer Handbook of Robotics의 "Telerobotics" 장(Niemeyer, Preusche, Stramigioli, Lee, 2016, pp. 1085–1108) [niemeyer2016telerobotics]에서 다룬다. **두 문헌은 서지만 Crossref로 확인했고 본문은 열람하지 못했다.** Clutch 사용의 정량적 측면은 SIMS [yoon2025sims]가 "clutch 횟수와 총 clutch 시간"을 성능 지표로 채택하고, 고정된 작은 scale에서 "빈번한 clutching으로 동작이 단편화·반복된다"고 보고한 데서 확인된다.
- **Markerless 시스템에서의 clutch 구현 사례**: OPEN TEACH [iyer2024openteach]는 hand tracking 기반 VR teleoperation에서 "pause 기능"(operator가 teleoperation을 잠시 멈추고 자세를 고친 뒤 재개)을 도입했고, gripper 개폐는 pinch 거리 임계값 + toggle 방식으로 처리한다. Duan et al. [duan2026mr]은 pinch-and-drag gesture가 유지되는 동안만 증분을 전달하는 방식으로 사실상 gesture clutch를 구현했다.
- **단일 RGB-D 카메라 적용 (본 조사자의 평가)**: Controller 버튼이 없으므로 clutch 신호를 무엇으로 줄지가 설계 쟁점이다. 후보는 (i) 비조작 손의 gesture, (ii) foot pedal, (iii) 음성, (iv) 손이 미리 정한 "중립 영역"을 벗어날 때 자동 clutch. 조작 손의 pinch를 clutch로 쓰면 gripper 명령과 충돌한다. Clutch 해제 시 손목 추정 jitter가 그대로 초기 offset에 들어가므로, 해제 순간의 기준 pose는 수 frame 평균으로 잡아야 한다.
- **PiPER 적용 (본 조사자의 평가)**: PiPER의 end-pose 명령 모드를 쓰면 relative mapping의 누적 목표를 그대로 보낼 수 있으나, joint limit/특이점 처리를 직접 통제하려면 joint-position 명령 + 자체 IK가 낫다. Clutch 중에는 IK 목표를 동결하고 이전 joint 해를 유지한다.

#### Motion scaling (surgical teleoperation의 근거)

- **Prasad et al. 2004** [prasad2004motionscaling]: Sunil M. Prasad, Sandip M. Prasad, Hersh S. Maniar, Celeste Chu, Richard B. Schuessler, Ralph J. Damiano Jr., "Surgical robotics: impact of motion scaling on task performance", Journal of the American College of Surgeons 199(6):863–868, 2004. peer-reviewed journal (PubMed 초록으로 내용 확인).
  - 설계: 수술 경험이 없는 15명. 29-gauge 바늘로 미세 과녁(원 지름 0.5, 1.5, 2.5 mm) 6개의 중심을 찌르는 과제. 로봇 시스템을 3가지 motion scaling으로 설정하여 기존 laparoscopic 기구와 정확도 비교.
  - 결과: tremor filtration만 적용한 1:1 scaling은 비보조 laparoscopic 대비 유의한 차이 없음. 2.5:1과 7:1 scaling은 정확도를 유의하게 향상(둘 다 p < 0.001). Motion scaling은 양손 성능을 균등화(p = 0.03).
  - 결론(저자): 로봇 수술의 정확도 향상에서 주된 역할은 tremor filtration이 아니라 **motion scaling**이다.
- **Cassilly et al. 2004** [cassilly2004optimizing]: Ryan Cassilly, Michael D. Diodato, Michael Bottros, Ralph J. Damiano Jr., "Optimizing motion scaling and magnification in robotic surgery", Surgery 136(2):291–294, 2004. peer-reviewed journal (PubMed 초록 확인).
  - 설계: 12명, 카메라 배율 3.5×, 6.5×, 9.5× 각각에서 motion scaling 10:1, 5:1, 1:1 비교. 미세 과녁 6개 찌르기의 정확도와 완료 시간.
  - 결과: 3.5×에서는 차이 없음. 6.5×에서 5:1이 1:1보다 총 오류가 적고 10:1은 유의하게 느림. 9.5×에서 10:1이 1:1보다 오류가 적고 시간 차이 없음. 전체적으로 10:1과 5:1이 오류가 적고, 5:1이 10:1보다 완료 시간이 짧음.
  - 결론(저자): motion scaling은 높은 배율에서 오류를 줄이지만 과제 완료 시간을 늘릴 수 있으므로 scaling과 배율을 함께 최적화해야 한다.
- **표기 주의**: surgical 문헌의 "5:1"은 master(손) 5 단위 이동당 slave(기구) 1 단위 이동이다. 로봇 teleoperation 논문의 $s$(로봇 변위/손 변위) 표기로는 $s=0.2$에 해당한다. SIMS는 dVRK에서 MSF 0.2와 0.4를 "임상적으로 의미 있는 범위"로 사용한다.
- **수식**: $\Delta p_{\text{robot}}=s\,\Delta p_{\text{hand}}$, $s\in(0,1]$ [무차원]. 손 위치 추정 noise의 표준편차 $\sigma_h$ [m]는 로봇 목표에서 $s\,\sigma_h$로 줄어든다(선형 사상의 직접적 귀결).
- **2025년 robot-learning 맥락의 연구**: Donghao Shi, Sihan Jin, Chenguang Yang, Zhenyu Lu, Qinchuan Li, "Exploring the Synergistic Effects of Teleoperation Scaling Ratio and Learning From Demonstration", IEEE Transactions on Automation Science and Engineering 22:15106–15115, 2025, DOI 10.1109/TASE.2025.3565317 [shi2025scaling]. 제목상 scaling ratio가 demonstration 학습에 미치는 영향을 다루는 것으로 보이나 **서지만 Crossref로 확인했고 초록·본문은 열람하지 못했다** → 내용 N/A.
- **단일 RGB-D / PiPER 적용 (본 조사자의 평가)**:
  - Markerless 손목 위치 noise가 수 mm라면, $s=0.2$–$0.4$의 scale로 로봇 목표 noise를 1 mm 내외로 낮출 수 있다는 것이 scaling의 1차적 가치다. Prasad et al.의 "filter보다 scaling이 정확도에 더 크게 기여"한다는 결과는 사람 손떨림에 대한 것이지만, 측정 noise에 대해서도 같은 선형 논리가 성립한다.
  - 대가로 작업 범위가 $s$배로 줄어 clutch가 잦아진다(SIMS의 관찰). 따라서 "접근 = 큰 scale, 삽입 = 작은 scale"의 전환이 필요하다.
  - 방향에는 scale을 적용하지 않는 것이 관례다(Rakita et al. 2017, Duan et al. 2026 모두 방향은 1:1 복사). 방향 정밀도가 필요하면 RangedIK식 허용 범위나 축 고정(constraint)을 쓰는 편이 낫다.
  - Bimanual에서 두 손에 같은 $s$를 쓰면 inter-hand 상대 변위도 $s$배로 줄어, 두 손 사이의 시각-운동 대응이 깨진다. Duan et al.처럼 inter-hand 거리 비로 $s$를 정하거나, CTS 변수에서 relative와 absolute에 서로 다른 scale($s_r$, $s_a$)을 주는 설계를 검토할 수 있다.

#### Velocity-dependent / intention-driven scaling (PRISM, SIMS)

- **PRISM** [frees2007prism]: Scott Frees, G. Drew Kessler, Edwin Kay, "PRISM interaction for enhancing control in immersive virtual environments", ACM Transactions on Computer-Human Interaction 14(1), Article 2, 2007. peer-reviewed journal. 초록(Crossref)만 확인: 손 불안정성으로 인한 정확도 저하에 대해, 손과 조작 대상 사이의 control/display(C/D) ratio를 동적으로 조정하여 **느리게 움직일 때는 제어를 높이고 빠르게 움직일 때는 직접적·비구속적 상호작용**을 제공한다. Translation과 rotation 모두에 적용하고 user study로 효과를 보였다고 기술. 구체적 속도 임계값과 수식은 본문 미열람으로 N/A.
- **SIMS** [yoon2025sims]: Jeonghyeon Yoon, Sanghyeok Park, Hyojae Park, Cholin Kim, Michael C. Yip, Minho Hwang, "SIMS: Surgeon-Intention-driven Motion Scaling for Efficient and Precise Teleoperation", arXiv:2503.01216 (v2: 2025-10-13). arXiv-only (venue 기재 없음).
  - 문제 / 기존 한계: 고정 motion scaling factor(MSF)는 정밀도와 효율 사이의 trade-off를 만든다. 작은 MSF는 섬세한 조작에 유리하나 큰 이동이 느리고, 큰 MSF는 그 반대다. 기존 가변 scaling 연구는 작업공간 영역 정보나 단일 kinematic feature(속도)에 의존한다고 저자가 지적.
  - 방법: kinematic feature 3개 — $f_1$ TCP 선속도 [m/s], $f_2$ tool motion alignment(TCP 속도 벡터와 tool 방향의 정렬), $f_3$ dual-arm coordination — 를 fuzzy C-means clustering으로 fine / neutral / coarse 의도로 분류하고(60 Hz), ramp 함수로 MSF를 갱신한다: fine이면 감소, coarse이면 증가, neutral이면 유지. 양팔에 독립 적용. 최근 궤적 위주의 data selection으로 사용자 적응. Feature 분산 척도로 $QCD=(Q_3-Q_1)/(Q_3+Q_1)$ ($Q_1,Q_3$: 1·3 사분위수) 사용.
  - 학습 요소 / 데이터: fuzzy C-means 모델. 초기화 데이터는 각 참가자가 nominal MSF로 peg transfer를 2회 수행한 기록.
  - 하드웨어: da Vinci Research Kit(dVRK), 60 Hz 기록.
  - 정량 결과: $n=10$, FLS 과제 3종(peg transfer, stitching, knot tying), 조건 = 고정 MSF 0.2 / 고정 MSF 0.4 / SIMS(0.2–0.4 가변). SIMS는 고정 MSF 대비 충돌을 평균 83% 감소, 정신적·신체적 workload(NASA-TLX) 감소, 과제 완료 효율 유지. 고정 작은 scale은 빈번한 clutching, 고정 큰 scale은 과증폭과 떨림(충돌 위험 증가)을 보였다고 기술.
  - 단일 RGB-D / PiPER 적용 (본 조사자의 평가): $f_3$(양팔 협조도)를 scale 결정에 쓰는 점이 bimanual 조립과 잘 맞는다 — 두 손이 가까워지고 상대 속도가 낮아지면 자동으로 fine scale. 다만 markerless 입력에서는 속도 feature 자체가 noisy하므로 1€ filter 등으로 평활한 속도를 써야 하고, scale 전환 시 목표 pose가 불연속하지 않도록 증분(relative) 사상 위에서 scale만 바꿔야 한다.
  - 코드 / 라이선스: N/A.
  - 한계: 수술 훈련 과제와 dVRK에 한정된 검증; 참가자는 수술 비전문가.

#### 1€ filter (speed-adaptive low-pass)

- **서지**: Géry Casiez, Nicolas Roussel, Daniel Vogel, "1 € Filter: A Simple Speed-based Low-pass Filter for Noisy Input in Interactive Systems", Proceedings of the SIGCHI Conference on Human Factors in Computing Systems (CHI 2012), pp. 2527–2530. DOI 10.1145/2207676.2208639. [casiez2012oneeuro]
- **분류**: peer-reviewed conference (Crossref 확인; HAL 공개본 hal-00670496으로 본문 열람).
- **링크**: https://gery.casiez.net/1euro/ (다국어 구현 목록), https://inria.hal.science/hal-00670496
- **다루는 문제**: noisy 입력 신호를 filtering할 때 jitter 감소와 lag 증가 사이의 trade-off.
- **저자가 말하는 기존 한계**: filtering은 필연적으로 lag를 만든다. 사람은 **느리게 움직일 때는 jitter에, 빠르게 움직일 때는 lag에** 민감하므로 고정 cutoff의 low-pass filter로는 둘을 동시에 만족시키기 어렵다. Kalman 계열 예측 filter는 구현·tuning이 어렵다.
- **핵심 수식** (논문 Eq. 4–7):
  $$\hat X_i=\alpha X_i+(1-\alpha)\hat X_{i-1},\qquad \alpha=\frac{1}{1+\tau/T_e},\qquad \tau=\frac{1}{2\pi f_c},\qquad f_c=f_{c_{\min}}+\beta\,\lvert\dot{\hat X}_i\rvert$$
  - $X_i$: $i$번째 원 측정값(단위는 신호에 따름, 예: [m]). $\hat X_i$: filter 출력.
  - $\alpha\in(0,1]$ [무차원]: smoothing factor. $T_e$ [s]: sampling 주기(timestamp로부터 자동 계산 가능). $\tau$ [s]: 시정수.
  - $f_c$ [Hz]: cutoff 주파수. $f_{c_{\min}}$ [Hz]: 최소 cutoff(저속 jitter 결정). $\beta$ [Hz/(신호 단위/s)]: 속도 계수(고속 lag 결정).
  - $\dot{\hat X}_i$: 원 신호의 차분으로 구한 속도를 **고정 cutoff 1 Hz**로 low-pass한 값(저자 구현).
- **Tuning 절차** (저자 제시): $\beta=0$, $f_{c_{\min}}=1$ Hz에서 시작 → 대상을 정지 또는 매우 느리게 움직이며 jitter가 사라지고 lag가 허용될 때까지 $f_{c_{\min}}$ 조정 → 빠르게 움직이며 lag가 줄 때까지 $\beta$ 증가. "고속 lag가 문제면 $\beta$를 올리고, 저속 jitter가 문제면 $f_{c_{\min}}$을 내린다." 회전 입력은 회전축과 각을 따로 filtering한다고 기술.
- **학습 요소**: 없음. **계산 비용**: 기본 산술 몇 줄(저자 표현). 정량 비교는 다른 filter 대비 동일 jitter 감소량에서 lag가 작다는 것(수치는 본 조사 발췌 범위에서 N/A).
- **코드 / 라이선스**: 저자 페이지에 Python(BSD), C(MIT), C++(BSD) 등 다수 구현이 나열되어 있다. 페이지는 Unreal Engine, Meta Horizon SDK, Vicon Tracker 등에서도 제공된다고 기재. 개별 저장소의 LICENSE 파일은 본 조사에서 직접 열어 확인하지 못함.
- **단일 RGB-D / PiPER 적용 (본 조사자의 평가)**:
  - 손목 위치 3축에 축별로 적용하는 것이 기본. 방향은 quaternion을 직접 성분별로 filtering하면 단위 노름이 깨지므로, 이전 출력 대비 상대 회전의 각속도 크기로 $f_c$를 정하고 slerp 비율 $\alpha$로 보간하는 형태로 옮겨야 한다(Open-TeleVision의 $SE(3)$ interpolation filter와 같은 계열).
  - 1€ filter는 scaling과 상보적이다. Scaling은 noise 진폭을 $s$배로 줄이고, 1€ filter는 저속 구간의 잔여 jitter를 제거한다. 조립의 삽입 구간은 저속이므로 $f_{c_{\min}}$이 실질적 정밀도를 결정한다.
  - Filter lag는 아래 latency 예산에 더해진다. $f_{c_{\min}}=1$ Hz이면 시정수 $\tau\approx 0.16$ s로, 정지 근처에서 100 ms대의 추가 지연이 생긴다는 점을 감안해야 한다.
  - 다른 시스템의 대안: xr_teleoperate는 IK 해(joint 공간)에 가중 이동 평균 [0.4, 0.3, 0.2, 0.1]을 적용, MIRROR는 jump rejection을 갖춘 고정 계수 low-pass, RelaxedIK는 IK 목적함수의 EE 속도 항으로 평활.

#### Latency가 teleoperation 성능에 미치는 영향

- **고전**: T. B. Sheridan, W. R. Ferrell, "Remote Manipulative Control with Transmission Delay", IEEE Transactions on Human Factors in Electronics HFE-4(1):25–29, 1963 [sheridan1963delay]; T. B. Sheridan, "Space teleoperation through time delay: review and prognosis", IEEE Transactions on Robotics and Automation 9(5):592–606, 1993 [sheridan1993space]. 둘 다 서지만 Crossref로 확인(본문 미열람).
- **Lum et al. 2009** [lum2009latency]: M. J. H. Lum, J. Rosen, H. King, D. C. W. Friedman, T. S. Lendvay, A. S. Wright, M. N. Sinanan, B. Hannaford, "Teleoperation in surgical robotics – network latency effects on surgical performance", IEEE EMBC 2009, pp. 6860–6863. peer-reviewed conference (PubMed 초록 확인).
  - Raven 수술 로봇, FLS block transfer 과제. 현장 실험의 네트워크 지연은 16–172 ms. 실험실의 고정 지연 0–0.5 s 실험에서 지연 증가에 따라 완료 시간과 tool tip 궤적 길이가 유의하게 증가(α < 0.02). 지연 0.25 s와 0.5 s에서 완료 시간은 무지연 대비 **1.45배, 2.04배**, 궤적 길이는 **1.28배, 1.53배**. 숙련 외과의와 비외과의 사이에 오류 수·완료 시간·경로 길이의 통계적 차이 없음.
- **Anvari et al. 2005** [anvari2005latency]: Mehran Anvari 외 9인, "The impact of latency on surgical precision and task completion during robotic-assisted remote telepresence surgery", Computer Aided Surgery 10(2):93–99, 2005. peer-reviewed journal (PubMed 초록 확인).
  - 외과의 5명, 최대 500 ms의 4가지 지연, 3가지 수술 과제. 500 ms에서도 모든 과제 완료 가능했으나 지연이 클수록 오류율과 과제 완료 시간이 증가. 외과의·과제 간 편차가 큼.
- **Xu et al. 2014** [xu2014latency]: Song Xu, Manuela Perez, Kun Yang, Cyril Perrenot, Jacques Felblinger, Jacques Hubert, "Determination of the latency effects on surgical performance and the acceptable latency levels in telesurgery using the dV-Trainer simulator", Surgical Endoscopy 28(9):2569–2576, 2014. peer-reviewed journal (PubMed 초록 확인).
  - 의대생 16명, dV-Trainer simulator, 지연 0–1,000 ms(100 ms 간격, 무작위·맹검). 완료 시간·동작량·오류가 지연에 따라 점진적으로 증가했고 평균 시간·동작량에 지수 회귀가 적합($R^2>0.98$). 저자 결론: **≤200 ms가 이상적, 300 ms도 적합, 400–500 ms는 수용 가능하나 피로, 600–700 ms는 어렵고, 800–1,000 ms는 매우 어렵다.**
- **Teleoperation 시스템이 보고한 end-to-end latency (비교 기준)**:

  | 시스템 | 입력 | 보고된 latency | 측정 방법 |
  |---|---|---|---|
  | Rakita et al. 2017 [rakita2017motion] | HTC Vive controller → UR5 | 130–140 ms | 240 Hz 고속 영상, 첫 움직임 frame 비교 |
  | MIRROR [li2026mirror] | ZED 2i stereo → THEMIS | 약 170 ms (PD), 약 250 ms (WBC); 인식→명령 54.9 ms | 영상 frame 분석 / 모듈 계측 |
  | H2O (MIRROR의 인용값) | RGB camera → Unitree H1 | 약 373 ms | MIRROR 논문이 인용 |
  | HumanPlus (MIRROR의 인용값) | RGB camera → humanoid | 약 340 ms | MIRROR 논문이 인용 |
  | AnyTeleop [qin2023anyteleop] | RGB(-D) → xArm6 | end-to-end N/A; 모듈 합 약 44 ms (26+1+9+8, desktop) | 모듈별 profiling |

- **단일 RGB-D / PiPER 적용 (본 조사자의 평가)**: surgical 문헌의 "≤200 ms 이상적" 기준에 비추어, markerless pipeline(카메라 노출·전송 + pose 추정 + filter lag + IK + CAN 전송 + 팔 응답)이 200 ms 안에 들어오는지를 Rakita et al.의 고속 영상 방식으로 실측하는 것을 초기 검증 항목으로 둘 만하다. Lum et al.의 결과(250 ms에서 완료 시간 1.45배)는 지연이 주로 속도/효율을 떨어뜨림을 보여 주며, 정밀도 저하는 operator가 "move-and-wait"로 보상하는 한 상대적으로 작다. 따라서 삽입 구간에서는 scale을 낮추고 속도를 포기하는 전략이 지연에 대해서도 유리하다. PiPER 팔 자체의 명령 추종 지연과 CAN 주기는 본 조사 범위에서 확인하지 않았다(N/A).

#### 2024–2026 robot-learning teleoperation 시스템의 정밀 보조 설계 보고

| 시스템 | 분류 | 입력 / 로봇 | scaling | clutch / pause | 정밀 과제와 결과 |
|---|---|---|---|---|---|
| OPEN TEACH [iyer2024openteach] | CoRL 2024 (PMLR 270:2372–2395) | Meta Quest 3 hand tracking / Franka + Allegro hand, Hello Stretch 등 (실제 4종, 시뮬레이션 2종 setup) | "resolution adjustment feature" — 고정밀 과제(예: 티백 집기)에서 성능 향상을 준다고 기술. 수치는 Appendix A에 있다고 하며 본 조사 발췌 범위에서 N/A | pause 기능(일시 정지·자세 재정렬·재개); gripper는 pinch toggle | 정량적 정밀도 N/A |
| Duan et al. [duan2026mr] | arXiv (저자 표기 IROS 2026) | Apple Vision Pro / UR5e ×2 + parallel gripper | inter-hand 거리 비 $s$ | 증분 입력 시 궤적 실행 정지, 2 s 무입력 시 재개 | 1 mm tolerance bimanual 삽입: 수집 성공률 CT 0.81 / HT 0.91 / TEC 1.00 |
| Bunny-VisionPro [ding2025bunny] | IROS 2025 | Apple Vision Pro / xArm-7 ×2 + Ability hand | 1:1 (예시 기준) | 초기화 모드 4종 | Telekinesis 10개 과제 중 9개에서 9/10 이상 |
| UniBiDex [li2026unibidex] | arXiv | Quest 3 controller 또는 leader arm / 7-DoF ×2 | 1:1 (상대 $SE(3)$) | N/A | 장기 과제 전체 성공 24/40 (VR), 30/40 (leader) |
| Human-Robot Copilot [yan2026copilot] | arXiv (2604.03613) | 약 1,000 USD의 leader device / 산업·연구용 manipulator | leader–follower 간 "scaling factor"로 fine-grained 제어(값 N/A) | policy 실행 중 human 개입 gating | Tower of Hanoi 삽입 등 고정밀 과제에서 fine-tuning 효과 보고(수치 N/A) |
| SIMS [yoon2025sims] | arXiv | dVRK MTM / PSM | 0.2–0.4 가변 | clutch 횟수를 지표로 사용 | 충돌 평균 83% 감소 |

- OPEN TEACH 서지: Aadhithya Iyer, Zhuoran Peng, Yinlong Dai, Irmak Guzey, Siddhant Haldar, Soumith Chintala, Lerrel Pinto, "OPEN TEACH: A Versatile Teleoperation System for Robotic Manipulation", CoRL 2024, PMLR 270:2372–2395, arXiv:2403.07870. 코드 https://github.com/aadhithya14/Open-Teach , MIT License (LICENSE 확인). 저자는 pause 도입 이유를 "사람 손이 로봇보다 자유도가 적다"는 점에서 찾으며, 최대 90 Hz streaming을 보고한다(Stretch는 5 Hz 제어).
- Human-Robot Copilot 서지: Rui Yan, Zaitian Gongye, Lars Paulsen, Xuxin Cheng, Xiaolong Wang, "Human-Robot Copilot for Data-Efficient Imitation Learning", arXiv:2604.03613 (2026-04-04). arXiv-only. Vision 기반이 아니라 leader device 기반이므로 본 프로젝트에는 scaling 설계의 참고로만 유효하다.
- **관찰 (본 조사자의 평가)**: 조사한 2024–2026 robot-learning teleoperation 논문 다수는 scale 값·clutch 규칙·filter parameter를 본문에 수치로 보고하지 않는다. 수치가 명시된 것은 surgical 계열(SIMS의 0.2–0.4)과 Duan et al.의 거리 비 정의 정도다. 따라서 본 프로젝트의 scale·filter parameter는 문헌 값 차용이 아니라 자체 user study(예: Prasad et al.식 과녁 찌르기, 또는 peg-in-hole clearance별 성공률)로 정해야 한다.

#### 종합: PiPER 양팔 markerless 시스템을 위한 설계 함의 (본 조사자의 평가)

아래는 이 문서에서 검토한 출처들을 조합한 조사자의 판단이며, 어느 한 논문의 결론이 아니다.

1. **사상 규칙**: 위치는 clutch 가능한 relative mapping + scale, 방향은 1:1 상대 회전 복사(Rakita et al. 2017; Duan et al. 2026). 양손의 초기 정렬은 `ALIGN_CENTER`식 중점 정렬(Bunny-VisionPro), scale은 inter-hand 거리 비를 기본값으로 하되(Duan et al.) 삽입 mode에서 0.2–0.4 수준으로 낮추는 2단 또는 가변 구성(Prasad et al.; Cassilly et al.; SIMS).
2. **Filtering**: 손목 위치·방향에 1€ filter(또는 $SE(3)$ interpolation filter)와 jump rejection(MIRROR). Filter lag를 latency 예산에 포함하여 end-to-end 200 ms 이하를 목표로 실측(Xu et al.; Rakita et al.의 측정법).
3. **IK 구조**: 12-DoF 양팔을 하나의 QP differential IK로 풀고(mink/pink), task를 CTS의 relative/absolute로 분해하여 relative에 높은 가중치를 준다(Chiacchio et al.; Almeida & Karayiannidis). 6-DoF 팔의 무여유 문제는 (a) hard equality 대신 가중/elastic task, (b) 과제가 요구하지 않는 축의 허용 범위(RangedIK), (c) relative task만 primary로 두어 absolute를 nullspace로 쓰는 mode(relative Jacobian)로 완화한다.
4. **Mode 전환**: "one hand fixed"와 "fixed offset"을 명시적 mode로 두고(Rakita et al. 2019), 삽입 직전에는 증분 입력 + 일시 정지형 미세 조정(Duan et al.)을 제공한다.
5. **한계 인식**: 본 조사에서 확인한 markerless(카메라 기반) 팔 teleoperation의 보고 정밀도는 cm 단위 오차 수준(MIRROR 시뮬레이션 평균 16 mm대)이거나 미보고이며, 1 mm 조립은 XR headset + 6-DoF 팔 + 반자율 보조 조합에서만 보고되었다(Duan et al.). 단일 RGB-D만으로 mm 조립을 달성했다는 정량 근거는 이 조사 범위에서 찾지 못했다.

---

## 5. 분석: 6-DoF 팔이 6D EE pose 를 추종하면 elbow imitation 에 쓸 자유도가 남지 않는 이유

이 절 전체는 **(본 조사자의 유도)** 이다. PiPER 의 수치는 `04_piper_official_facts.md` 의 공식 modified DH (K.4) 를 사용했고, 5.3절의 구조적 성질은 그 DH 로 무작위 2,000개 자세에서 수치 확인했다 (잔차 $10^{-16}$ m 수준. 순수 Python 계산, URDF 의 0.088 mm wrist 어긋남은 무시).

### 5.1 일반론: self-motion manifold 의 차원

- joint 공간 $\mathcal{Q}\subset\mathbb{R}^n$ ($n=6$, [rad]), task 공간 $SE(3)$ (차원 $m=6$).
- forward kinematics $f:\mathcal{Q}\to SE(3)$, $T=f(q)=\begin{bmatrix}R(q)&p(q)\\0&1\end{bmatrix}$, $R\in SO(3)$, $p\in\mathbb{R}^3$ [m].
- geometric Jacobian $J(q)\in\mathbb{R}^{6\times n}$: $\begin{bmatrix}v\\\omega\end{bmatrix}=J(q)\dot q$, $v$ [m/s], $\omega$ [rad/s].

목표 pose $T_d$ 에 대한 해집합 (self-motion manifold):

$$\mathcal{M}(T_d)=\{q\in\mathcal{Q}\mid f(q)=T_d\}$$

$q^\star\in\mathcal{M}(T_d)$ 에서 $\operatorname{rank}J(q^\star)=m$ 이면 implicit function theorem 에 의해 $\mathcal{M}$ 은 $q^\star$ 근방에서

$$\dim\mathcal{M}=n-m$$

차원의 매끄러운 manifold 이다.

- 7-DoF: $n-m=1$. 해가 곡선 (원) 을 이루고, 이 곡선의 좌표가 swivel/SEW angle $\psi\in S^1$ 이다. 사람의 $\psi_h$ 를 따라갈 수 있다.
- **6-DoF: $n-m=0$. 해는 고립점들의 유한 집합이다.** $\det J(q^\star)\neq0$ 이면 $f$ 는 $q^\star$ 근방에서 local diffeomorphism 이므로, $T_d$ 를 고정한 채 $q$ 를 연속적으로 움직일 수 없다.

속도 수준에서 같은 내용:

$$\dot q=J^{+}\dot x_d+\underbrace{(I-J^{+}J)}_{N}\,\dot q_{sec},\qquad \operatorname{rank}N=n-\operatorname{rank}J$$

6-DoF 에서 $J\in\mathbb{R}^{6\times6}$ 가 정칙이면 $J^{+}=J^{-1}$, $N=0$ 이다. 2.2절의 AEAC 나 Open-TeleVision 식 nullspace 보정 같은 secondary 항 $\dot q_{sec}$ 는 어떤 값을 넣어도 0 으로 투영된다.

### 5.2 IK branch 의 개수

- 일반 6R 팔의 IK 해는 최대 16개 (대수적 상한).
- 연속 3축이 한 점에서 만나는 (Pieper) 구조는 위치부와 방향부로 분리되어 최대 8개: shoulder (front/back) $\times$ elbow (up/down) $\times$ wrist (flip/no-flip).

PiPER (공식 modified DH 기준, K.4, K.5):
- $z_1\perp z_2$ 가 한 점에서 교차 ($a_2=0,d_2=0$), $z_2\parallel z_3$ ($\alpha_3=0$, $a_3=0.28503$ m), elbow offset $a_4=-0.02198$ m, $d_4=0.25075$ m, 축 4-5-6 이 wrist center 에서 교차 ($a_5=a_6=0$, $d_5=0$), $d_6=0.091$ m.
- wrist center: $p_c=p_d-d_6\,R_d\,\hat z$ ($\hat z=[0,0,1]^\top$, flange frame 의 z 축이 joint6 축).
- 위치부: $q_1$ 은 $p_c$ 의 방위각으로 2개 ($\operatorname{atan2}(p_{c,y},p_{c,x})$ 와 그 $+\pi$), $(q_2,q_3)$ 는 평면 2-link 문제로 2개. link 길이는 $l_1=a_3=0.28503$ m, $l_2=\sqrt{a_4^2+d_4^2}=0.25171$ m (우리 계산).
- 방향부: $R_{3}^{6}=R_0^3(q_1,q_2,q_3)^\top R_d$ 에서 $(q_4,q_5,q_6)$ 가 2개 ($q_5\to-q_5$, $q_4,q_6\to\pm\pi$ 이동).
- 합계 최대 $2\times2\times2=8$ 개. joint limit (K.2: $q_2\in[0,180]$ deg, $q_3\in[-170,0]$ deg, $q_5\in\pm70$ deg 등 단방향이거나 좁은 범위) 을 적용하면 실제로 남는 branch 는 더 적다. 몇 개가 남는지는 pose 마다 다르며 본 조사에서 workspace 전체에 대해 세지는 않았다.

각 branch $k$ 에서 로봇 elbow 위치 $e_r^{(k)}=p_{J3}(q^{(k)})$ 와 swivel angle $\psi_r^{(k)}$ 가 정해진다. 사람의 $\psi_h$ 는 연속값이므로 일반적으로

$$\min_k d_{S^1}\big(\psi_h,\psi_r^{(k)}(T_d)\big)>0$$

이고, 이 잔차는 $T_d$ 가 주어지면 제어로 줄일 수 없다.

branch 사이의 이동: 서로 다른 branch 는 singularity ($\det J=0$) 를 지나야만 연속적으로 연결된다 (PiPER 형에서는 shoulder singularity $p_c$ 가 joint1 축 위, elbow singularity 팔 완전 신전/접힘, wrist singularity $q_5=0$). 따라서 EE 를 $T_d$ 에 둔 채 branch 를 바꾸면 EE 가 반드시 궤적에서 벗어난다. teleoperation 에서는 clutch 가 풀린 (로봇이 사람을 추종하지 않는) 구간에서만 branch 를 바꿔야 한다.

### 5.3 PiPER 고유의 더 강한 제약: arm plane 은 항상 joint1 축을 포함한다

로봇의 "shoulder" $s_r$ = joint2 원점, "elbow" $e_r$ = joint3 원점, "wrist" $w_r$ = wrist center $p_c$ 로 두면, $z_2\parallel z_3$ 이고 joint2 원점이 joint1 축 위에 있으므로

$$\hat n(q_1)^\top(e_r-s_r)=0,\qquad \hat n(q_1)^\top(w_r-s_r)=0,\qquad \hat n(q_1)=[-\sin q_1,\ \cos q_1,\ 0]^\top$$

이다 (base frame, joint1 축이 $\hat z$ 일 때). 즉 S-E-W 삼각형은 항상 joint1 축을 포함하는 평면 안에 있다. elbow offset $a_4$ 도 이 평면 안의 offset 이다.

여기서 세 가지 결론이 나온다.

1. **elbow 위치는 wrist center 위치만으로 결정된다.** $(q_1,q_2,q_3)$ 3개가 $p_c\in\mathbb{R}^3$ 3차원을 담당하므로 위치부에도 redundancy 가 없다. $p_c$ 가 주어지면 $e_r$ 는 (front/back) $\times$ (up/down) 의 최대 4개 점 중 하나다.
2. **tool 축 둘레의 roll 을 풀어도 elbow 는 움직이지 않는다.** parallel gripper 의 approach 축이 joint6 축 (flange z) 과 같으므로 (K.3: TCP offset 이 link6 의 +z 방향), roll 자유도는 $q_6$ 그 자체다. $p_c$ 가 변하지 않으므로 $e_r$ 도 변하지 않는다. "5-DoF task 로 줄이면 elbow 를 맞출 수 있다" 는 일반론은 PiPER 에서 roll 축에 대해서는 성립하지 않는다.
3. **elbow 를 움직이려면 wrist center 를 움직여야 하고, 그러려면 TCP 위치를 유지한 채 tool 축을 기울여야 한다.** TCP 를 $p_{tcp}=p_c+(d_6+l_t)R\hat z$ ($l_t$ [m]: flange 에서 TCP 까지의 offset. 공식 소스에 0.13–0.145 m 가 혼재, K.3) 로 두면

$$p_c=p_{tcp}-(d_6+l_t)\,R\,\hat z$$

이므로 $p_{tcp}$ 를 고정하고 tool 축 방향 $R\hat z\in S^2$ 를 원하는 방향 $\hat a_d$ 주위의 cone $\angle(R\hat z,\hat a_d)\le\epsilon$ 안에서 고르면 $p_c$ 는 반지름 $(d_6+l_t)$ 인 구면 조각 위를 움직인다. 이 2차원 자유도가 PiPER 에서 "TCP 위치를 지키면서 팔 모양을 바꿀" 수 있는 전부다. 허용 기울기 $\epsilon$ [rad] 에 대해 wrist center 의 이동 범위는 대략 $(d_6+l_t)\,\epsilon$ [m] 이다 (예: $d_6+l_t=0.23$ m 로 가정하면 $\epsilon=0.1$ rad 에서 약 23 mm. 이 수치는 $l_t$ 가정값에 따른 예시다).

추가 함의: 사람의 arm plane 은 어깨점을 지나는 임의 방향의 평면이지만 PiPER 의 arm plane 은 joint1 축을 포함하는 평면족 (1-parameter, $q_1$) 뿐이다. 따라서 **base 장착 방향** 이 모방 가능한 팔 모양의 집합을 결정한다. tabletop 수직 장착에서는 arm plane 이 항상 수직면이므로 사람이 팔꿈치를 옆으로 드는 동작 (arm plane 이 수평에 가까움) 은 어떤 branch 로도 표현할 수 없다.

### 5.4 남는 선택지

#### (a) Branch 선택 (EE 6D hard, elbow 는 이산 선택)

$$k^\star=\arg\min_{k\in\mathcal{K}(T_d)}\Big[w_\psi\,d_{S^1}\big(\psi_h,\psi_r^{(k)}\big)^2+w_c\lVert q^{(k)}-q_{prev}\rVert^2+w_l\,\phi_{lim}(q^{(k)})\Big]$$

- $\mathcal{K}(T_d)$: joint limit 을 만족하는 closed-form IK 해의 index 집합 (PiPER 는 최대 8개)
- $\psi_h,\psi_r^{(k)}$ [rad]: 사람과 로봇 branch $k$ 의 swivel/SEW angle (같은 정의로 계산. 3절 [Elias2024SEW] 의 stereographic 정의 권장), $d_{S^1}$: 원 위의 각도 차
- $q_{prev}\in\mathbb{R}^6$ [rad]: 직전 명령, $\phi_{lim}$: joint limit 여유에 대한 penalty (무차원), $w_\psi,w_c,w_l$: 가중치
- hysteresis: 현재 branch 의 cost 에 여유 $\eta$ 를 빼서 잦은 전환을 막는다. 전환은 clutch 해제 구간에서만 허용하고, 전환 시에는 joint 공간 보간 (MOVE J 또는 속도 제한된 `JointCtrl`) 으로 이동한다.
- PiPER 에서는 5.3절 때문에 $\psi_r^{(k)}$ 가 사실상 {elbow-up, elbow-down} $\times$ {front, back} 의 구분이다. 선행 사례: [Lopez2023TAICHI] (UR 의 8개 해), [Li2025RMG], [Xiang2025FRSE].

#### (b) Orientation 성분 완화 (task 차원 축소)

task 를 $m<6$ 으로 줄이면 $\dim\mathcal{M}=6-m>0$ 이 된다.

$$\min_q\ \lVert p_{tcp}(q)-p_d\rVert^2_{W_p}+w_a\big(1-\hat a(q)^\top\hat a_d\big)+w_r\,g\big(\theta_{roll}(q)-\theta_{roll,d}\big)+w_e\,\omega_a\,\mathcal{L}_{elbow}(q)\quad\text{s.t. }q_{min}\le q\le q_{max}$$

- $p_{tcp}(q)\in\mathbb{R}^3$ [m]: TCP 위치, $p_d$: 목표, $W_p\in\mathbb{R}^{3\times3}$: 위치 가중 행렬
- $\hat a(q)=R(q)\hat z$: tool approach 축 단위벡터, $\hat a_d$: 목표 방향, $\theta_{roll}$ [rad]: approach 축 둘레 roll
- $g(\cdot)$: 허용 범위 안에서는 평탄하고 밖에서 급증하는 loss (RangedIK 의 swamp/groove 계열, 4절 [wang2023rangedik])
- $\mathcal{L}_{elbow}(q)$: elbow 유사도 항. 예: 2.2절의 $\lVert n_r(q)-R_{rh}n_h\rVert^2$ 또는 2.3절의 $1-n^{robot}\cdot n^{ref}$. $\omega_a$: 2.2절의 adaptive weight (사람 팔이 펴지면 0)
- 5.3절에 따라 PiPER 에서 elbow 에 영향을 주는 것은 **tilt 허용 ($w_a$ 를 낮추거나 cone 허용)** 이지 roll 허용이 아니다. roll 허용은 $q_6$ 의 limit ($\pm120$ deg 또는 $\pm170$ deg, 소스마다 다름) 회피에는 유용하다.
- 조립에서 peg 의 축 방향은 대개 정확해야 하므로 tilt 허용은 접근 구간에서만 쓸 수 있다.

#### (c) Weighted / prioritized task (속도 수준 QP)

$$\min_{\dot q}\ \lVert J_p\dot q-v_d\rVert^2_{W_p}+\lVert J_o\dot q-\omega_d\rVert^2_{W_o}+w_e\omega_a\lVert J_e\dot q-v_e\rVert^2+\lambda\lVert\dot q\rVert^2\quad\text{s.t. }\ \frac{q_{min}-q}{\Delta t}\le\dot q\le\frac{q_{max}-q}{\Delta t},\ \ |\dot q|\le\dot q_{max}$$

- $J_p,J_o\in\mathbb{R}^{3\times6}$: TCP 의 위치, 방향 Jacobian. $J_e\in\mathbb{R}^{3\times6}$: elbow 점의 위치 Jacobian (PiPER 에서는 4–6열이 0)
- $v_d$ [m/s], $\omega_d$ [rad/s]: 목표 twist ($v_d=k_p e_p+\dot p_{ff}$ 등), $v_e$ [m/s]: elbow 목표 속도
- $W_p,W_o\in\mathbb{R}^{3\times3}$: 가중 행렬, $\lambda$: damping, $\Delta t$ [s]: 제어 주기 (PiPER 는 0.005 s 권장, S.4.3), $\dot q_{max}$ [rad/s]
- 엄격한 우선순위로 쓰면 $\dot q=J_1^{+}\dot x_1+N_1(J_2N_1)^{+}(\dot x_2-J_2J_1^{+}\dot x_1)$, $N_1=I-J_1^{+}J_1$. $J_1$ 을 6D 전체로 두면 $N_1=0$ 이라 2순위가 사라진다. $J_1=J_p$ (위치만) 로 두면 $\operatorname{rank}N_1=3$ 이고 방향과 elbow 가 이 3차원을 나눠 쓴다.
- 가중합 (soft) 방식은 elbow 항이 켜진 만큼 EE 오차가 생긴다. 보고된 크기: 7-DoF 에서도 +9.8 mm [Tan2026HumanLike], 1.85 → 4.58 mm [Chen2025HLIK].

#### (d) Phase 에 따른 전환

$$w_e(t)=w_{e,max}\cdot\sigma\big(\text{clutch},\ \lVert v_{hand}\rVert,\ d_{obj}\big)\cdot\omega_a(h)$$

- free-space 이동 (손 속도 $\lVert v_{hand}\rVert$ 큼, 물체까지 거리 $d_{obj}$ 큼): (b)/(c) 로 팔 모양을 느슨하게 모방해 예측 가능성과 충돌 회피를 얻는다.
- 정밀 구간 (저속, 물체 근접, 또는 operator 가 precision mode 선택): $w_e=0$, 6D hard 추종 + branch 고정 + motion scaling (4절).
- 같은 생각의 선행 사례: ObjRetarget 의 $w(t)$ (2.3절), Tan 의 $\omega_a$ (2.2절), Rakita 2019 의 mode 전환 (4절).

#### (e) Elbow 대신 다른 것을 모방한다

- 6-DoF 에서 사람이 "팔 모양으로 전달하려는 의도" 는 대개 (i) 어느 쪽에서 접근하는가 (approach 방향), (ii) 팔꿈치를 위로 둘 것인가 아래로 둘 것인가 (장애물 회피) 두 가지다. (i) 은 forearm 방향 $\mathbf{l}$ 을 tool approach 축 $\hat a_d$ 의 prior 로 사상하면 6D pose 안에 흡수된다. (ii) 는 (a) 의 이산 선택으로 충분하다.
- 양팔 조립에서는 elbow 유사도보다 **양 gripper 의 상대 pose** $T_{rel}=T_L^{-1}T_R$ 와 물체 기준 pose 가 과제 성공을 좌우한다 (4절 cooperative task space, 3절 object-centric 소결).

### 5.5 요약

| 구성 | task 차원 $m$ | $\dim\mathcal{M}$ | PiPER 에서 elbow 에 미치는 효과 |
|---|---|---|---|
| 6D pose hard | 6 | 0 | 없음. 최대 8개 branch 중 선택만 가능 |
| 위치 3 + approach 축 2 (roll free) | 5 | 1 | 없음 ($q_6$ 만 자유) |
| 위치 3 + roll 1 + tilt cone 허용 | 4 + 부등식 | 최대 2 | wrist center 가 반지름 $(d_6+l_t)$ 구면 조각 위를 이동, elbow 는 그에 따라 arm plane 안에서 이동 |
| 위치 3 만 | 3 | 3 | 위와 같되 tilt 무제한. 방향 추종 포기 |
| 가중합 | (soft) | (해당 없음) | elbow 가중치만큼 EE 오차 발생 |

---

## 6. PiPER 용 retargeting 방법 shortlist (순위)

이 절은 **(본 조사자의 평가)** 이다. 평가 기준: (i) 정밀 조립에 필요한 EE 정확도, (ii) 6-DoF 무여유 구조와의 정합 (5절), (iii) 단일 RGB-D 입력의 noise 에 대한 강건성, (iv) PiPER 인터페이스 제약 (`04_piper_official_facts.md`), (v) 구현 가능성 (공개 코드, license).

### 순위 1. Clutch + scale 을 갖춘 상대 6D TCP pose 사상 → 양팔 QP differential IK → 200 Hz `JointCtrl`

- 사상: $p_d=p_{r,0}+s\,R_{rh}(p_h-p_{h,0})$, $R_d=\big(R_{rh}\,R_hR_{h,0}^\top R_{rh}^\top\big)R_{r,0}$. 기호: $p_h,R_h$ 는 현재 사람 손의 위치 [m] 와 방향, $p_{h,0},R_{h,0}$ 는 clutch 를 잡은 시점의 값, $p_{r,0},R_{r,0}$ 는 그 시점의 로봇 TCP pose, $R_{rh}\in SO(3)$ 는 camera frame 에서 로봇 base frame 으로의 회전. 즉 위치는 clutch 시점 손 위치 $p_{h,0}$ 대비 변위에 scale $s$ (무차원) 를 곱하고, 방향은 clutch 시점 대비 상대 회전을 1:1 로 복사한다 (4절 [rakita2017motion], [duan2026mr], 2.4절 식 8 의 상대 palm 회전 전달과 같은 구조).
- 풀이: 12-DoF (6 × 2) 를 하나의 QP 로 (5.4 (c)). 도구는 mink (MuJoCo, Apache-2.0) 또는 pink/Pinocchio (Apache-2.0 / BSD-2). AgileX 공식 예제도 pinocchio + casadi 를 쓴다 (K.7).
- 기술적 이유
  - 조립 정밀도는 EE pose 정확도가 결정한다. 사람 팔 모양을 cost 에 넣은 방법은 모두 EE 오차 증가를 보고했다 (2.5절).
  - 절대 사상은 단일 RGB-D 의 metric 오차 (cm 단위) 를 그대로 로봇에 전달한다. 상대 사상 + scale $s<1$ 은 그 오차를 $s$ 배로 줄이고 clutch 로 작업공간 불일치를 해소한다.
  - PiPER 의 `EndPoseCtrl` 은 controller 내부 analytical IK 가 "현재 위치에 가장 가까운 해" 를 고르며 다중해 근처에서 joint 가 튄다는 maintainer 답변이 있고 (S.9, piper_sdk #100, #96, #111), SDK soft joint limit 도 적용되지 않는다. 따라서 IK 를 host 에서 풀고 `JointCtrl` 로 보내야 branch 와 limit 을 우리가 통제할 수 있다.
  - 공식 답변상 feedback 과 권장 제어 주기가 200 Hz 이다 (S.4.3, #130). 카메라 (30–90 Hz) 입력을 filter 한 뒤 200 Hz 로 보간해 보내는 구조 (2.2절의 90 Hz solve + 200 Hz 출력) 가 그대로 맞는다.
  - QP 는 joint 위치/속도 limit 을 hard 로 다룬다. PiPER 는 $q_2,q_3$ 가 단방향 범위이고 $q_5$ 범위가 좁아 limit 처리가 필수다.
- 주의: 6×6 Jacobian 은 wrist singularity ($q_5\approx0$) 와 팔 신전에서 ill-conditioned 가 된다. damping 또는 2.2절의 J-PARSE 식 singular value 처리를 넣는다.

### 순위 2. Closed-form all-branch IK + elbow 유사도 기반 branch 선택 (hysteresis, clutch 시점에만 전환)

- 5.2절의 wrist-center 분리 해법을 직접 구현하거나 (PiPER 는 DH 상 Pieper 구조), EAIK 로 URDF 에서 자동 유도 (3절 [Ostermeier2025EAIK], BSD-3-Clause. 단 URDF 의 0.088 mm wrist 어긋남 때문에 `hasKnownDecomposition()` 결과를 먼저 확인해야 하고, 필요하면 DH 모델로 넣는다).
- 용도: (i) clutch 를 잡는 순간 사람의 elbow up/down 에 맞는 branch 로 초기화, (ii) 순위 1 의 differential IK 가 limit 이나 singularity 에 걸렸을 때 재초기화, (iii) 목표 pose 의 도달 가능성 사전 검사.
- 기술적 이유: 6D pose 를 지키면서 팔 모양을 반영할 수 있는 유일한 방법이 branch 선택이다 (5.2절). 6-DoF 팔에서의 실증 선행 사례가 있다 ([Lopez2023TAICHI]: 단일 RGB-D, UR 계열).
- 한계: 선택지가 이산적이고, PiPER 의 limit 때문에 실제로 남는 branch 가 적을 수 있다. 본 조사에서 그 개수를 세지 않았으므로 구현 첫 단계에서 workspace sweep 으로 확인해야 한다.

### 순위 3. Free-space 구간 전용: tolerance 기반 완화 IK + adaptive elbow 항

- 5.4 (b) 의 cost 에 RangedIK 식 허용 범위 (4절 [wang2023rangedik], MIT) 와 AEAC 식 가중치 $\omega_a$ (2.2절, MIT repo) 를 결합한다. PiPER 에서는 tilt cone 허용이 elbow 를 움직이는 유일한 통로다 (5.3절).
- 기술적 이유: 이동 구간에서 로봇 팔 모양이 operator 의 예상과 일치하면 충돌 회피와 조작 예측성이 좋아진다 (SEW-Mimic 의 Glass Gap 사례). RangedIK 저자들은 non-redundant UR5 에서도 이득을 보고했다 (4절).
- 정밀 구간에서는 반드시 끈다 (5.4 (d)). 켜고 끄는 전환이 불연속이 되지 않도록 $w_e$ 를 연속적으로 변화시킨다.

### 순위 4. 조립 구간 전용: 양팔 relative task (cooperative task space) + object-centric 목표

- QP 의 task 를 absolute ($T_L$ 또는 두 gripper 의 중점) 와 relative ($T_{rel}=T_L^{-1}T_R$) 로 분해하고 relative 에 높은 가중치를 준다 (4절 [chiacchio1996direct], [adorno2010dual]). 물체 pose 를 추적할 수 있으면 목표를 "gripper–부품 상대 pose" 로 바꾼다 (3절 object-centric 소결).
- 기술적 이유
  - 두 팔의 base 간 calibration 오차와 각 팔의 절대 오차가 있어도 (piper_sdk #127: 두 대에서 같은 Cartesian 궤적이 2–3 cm 어긋난다는 사용자 보고, maintainer 답변 없음) 상대 task 는 두 손의 상대 측정만 정확하면 된다.
  - 12-DoF 로 6D relative task 를 풀면 6 자유도의 여유가 생긴다. 6-DoF 팔 하나의 무여유 문제를 양팔 system 수준에서 완화하는 방법이다.
  - 사람 양손의 상대 pose 는 단일 카메라에서 공통 오차 (카메라 extrinsic, 전역 depth bias) 가 상쇄되어 절대 pose 보다 정확할 가능성이 있다. 이 가정은 `02_pose_hand_estimation.md` 의 수치로 검증해야 한다.
- 선행 사례의 한계: 2024–2026 vision teleoperation 논문 중 IK 에 명시적 inter-hand relative-pose 항을 넣은 것은 본 조사에서 찾지 못했다 (4절).

### 순위 5. (비교 baseline) SEW-Mimic 식 orientation alignment 의 6-DoF 변형

- upper arm 방향 $\mathbf{u}$ → $(q_1,q_2)$, forearm 방향 $\mathbf{l}$ → $q_3$ (평면 내 성분만), 손 방향 $\mathbf{H}$ → $(q_4,q_5,q_6)$ 의 순차 정렬.
- 기술적 이유: 계산이 가장 빠르고 scale calibration 이 필요 없다. 그러나 PiPER 에서는 $\mathbf{l}$ 의 평면 밖 성분을 맞출 수 없어 최적성이 깨지고 (2.1절), EE 위치를 제어하지 않으므로 조립에는 쓸 수 없다. "팔 모양 모방" 의 상한을 보여 주는 비교군과 초기 demo 용도로만 둔다.

### 순위 6. (비교 baseline) 사람 joint 각의 직접 joint-space 사상

- 구현이 가장 단순하지만 6-DoF non-anthropomorphic 팔에서는 사람 joint 와 로봇 joint 의 대응이 없고 EE pose 가 통제되지 않는다 (3절 joint-space mapping 항목). 권장하지 않는다.

### 채택하지 않는 것과 그 이유

| 방법 | 이유 |
|---|---|
| GMR / PHC 식 keypoint 위치 matching | humanoid motion tracking 용. EE 정확도가 목적이 아니며 6-DoF tabletop 팔에 대응 keypoint 가 부족하다 |
| ObjRetarget, Geometry-Preserving 의 pipeline 전체 | offline 이다. 개별 cost 항 (arm-plane soft 항, bilateral 관계, 상대 palm 회전, observability 가중치) 만 가져온다 |
| `EndPoseCtrl` 로 pose 를 직접 전송 | controller IK 의 branch 선택과 limit 처리를 통제할 수 없다 (S.9) |
| 7-DoF 용 swivel-angle null-space 제어 그대로 | $N=0$ 이라 작동하지 않는다 (5.1절) |

### 구현 순서 제안

1. 공식 modified DH 로 FK 와 closed-form IK (8 branch) 를 구현하고 SDK `GetFK` 와 대조 (K.4, S.5).
2. 한 팔: 상대 사상 + QP differential IK + `JointCtrl` 200 Hz, One Euro filter, clutch/scale.
3. branch 선택과 limit 통계 (workspace sweep).
4. 양팔 12-DoF QP + relative task.
5. free-space 용 tolerance/elbow 항과 phase 전환.
6. 비교 실험: 순위 5, 6 baseline 대 순위 1–4.

---

## 7. 확인하지 못한 항목

### 7.1 핵심 논문

- [Xiang2025IROS]: IEEE Xplore full text 를 읽지 못했다. 방법의 수식, 로봇 모델, pose estimator, rate, "최대 위치 오차 17.03 %" 의 정의는 모두 N/A. 3절의 선행 논문 [Xiang2025FRSE] 와 같은 알고리즘을 쓰는지도 미확인. preprint, code, project page 를 찾지 못했다.
- [Kong2026SEWMimic]: 게재 venue 미확인 (arXiv-only 로 분류). 코드와 license 미확인 (논문은 "review 후 공개" 라고만 적음). project page 의 live demo 와 benchmark 내용은 읽지 않았다. 부록은 일부 (perpendicular wrist, hardware) 만 읽었다. policy learning 성공률의 수치는 부록 그림에만 있어 기록하지 못했다.
- [Lai2026ObjRetarget]: IROS 2026 게재 주장 미확인. 코드 미확인. $w(t)$ 의 식과 가중치 수치는 논문에 없다. 선행 retargeting 연구 [30] (arm 초기화) 는 읽지 않았다.
- [Yang2026GeometryPreserving]: venue, code 미확인. cost 가중치 $\lambda$ 와 observability 가중치의 식은 논문에 없다.
- [Tan2026HumanLike]: venue 미확인. GitHub repo 의 내용이 논문 전체를 재현하는지는 열어 보지 않았다 (license 와 push 날짜만 API 로 확인). $\delta$, $w_{max}$, $\gamma$, gain 수치는 논문 본문에 없다.

### 7.2 3절, 4절 (하위 조사에서 넘어온 목록)

- abstract 만 읽은 것: Yang et al. IROS 2024, Zhou et al. T-Mech 2026, Shi et al. Biomimetics 2026, Chasi-Pesantez et al. Robotics 2026, Zhao et al. 2023, TAICHI (abstract + README), PRISM, Prasad 2004, Cassilly 2004, Lum 2009, Anvari 2005, Xu 2014, DexMachina, ManipTrans.
- 서지만 확인하고 본문을 읽지 못한 것: Kreutz-Delgado 1992, Shimizu 2008 (내용은 Elias & Wen 의 서술을 따름), Chiacchio 1996 (수식은 Almeida & Karayiannidis 의 재서술), Lewis 1996, Jamisola & Roberts 2015, Kanoun 2011, Escande 2014, Nakamura & Hanafusa 1986, Guthart & Salisbury 2000, Sheridan 계열, DexPilot, Li et al. Mechatronics 2023 (낮은 신뢰도).
- 저자의 arXiv comment 로만 "accepted" 인 것 (arXiv-only 로 분류): Duan et al. (IROS 2026 주장), Almeida & Karayiannidis (ISRR 2019 주장). OmniRetarget, DexMV 도 arXiv 로만 확인.
- 보고되지 않아 N/A 인 수치: GMR 의 retargeting rate, CollisionIK/RangedIK solve time, mink/pink solve rate, Open-TeleVision 의 IK 단독 시간.
- 코드 공개 여부 미확인: AnyTeleop 전체 system, DexOAK, OTRetarget, Kallakuri, UniBiDex, MIRROR, SIMS, Duan et al., HL-IK.
- 각 fragment 안의 세부 미확인 표기 ("N/A", "미확인") 는 해당 항목에 그대로 남겨 두었다.

### 7.3 5절, 6절

- 5절의 PiPER 구조 결론은 공식 modified DH 에 근거한 유도와 수치 확인이다. 실물 로봇에서 검증한 것이 아니다.
- joint limit 적용 후 실제로 남는 IK branch 수, tilt 허용으로 얻는 elbow 가동 범위의 실제 크기는 계산하지 않았다.
- TCP offset $l_t$ 는 공식 소스에 0.13 / 0.1358 / 0.1425 / 0.145 m 가 혼재하며 grasp center 는 실측이 필요하다.
- "양손 상대 pose 가 절대 pose 보다 정확하다" 는 가정은 검증하지 않았다.
- PiPER 를 카메라 기반 markerless 로 teleoperate 한 논문은 찾지 못했다.
