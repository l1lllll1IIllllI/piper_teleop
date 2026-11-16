# 문헌 조사: 접촉이 많은 로봇 조립(펙 삽입)을 위한 모방학습 + 안전/진행 필터 + 힘 정보 + 실패 복구

- **조사 기준일(cutoff): 2026-10-27**
- 범위: 모방학습(IL) 정책 구조/학습법, 힘 인지 조립 정책, 센서리스 힘 추정, 접촉 동역학/월드모델, 실패 감지·복구, 안정 IL·신경 인증서(Lyapunov/CBF/CLF), 접촉 제약 안전 필터
- 연구 설정 가정: Windows 네이티브 Python 3.12, RTX 3090 1장, MuJoCo 기반 자체 환경 또는 robosuite, 제한된 시간
- 비교 축: **No F/T** vs **측정 손목 F/T** vs **추정 힘(센서리스)**

## 0. 검증 표기 규칙

| 표기 | 의미 |
|---|---|
| **[V-repo]** | 이번 조사에서 공식 프로젝트 페이지 또는 GitHub 저장소를 직접 열어 코드 URL·내용을 확인함 |
| **[V-paper]** | arXiv/학회 페이지로 논문 존재·저자·핵심 내용을 확인했으나 코드는 확인 못 함(또는 코드 없음) |
| **[U]** | 미검증(검색 요약/2차 출처/기억에 의존). 인용 전 반드시 재확인 필요 |

주의: 2026년 arXiv 항목(예: 2606.xxxxx, 2609.xxxxx)은 검색 결과 기반으로 abstract 페이지를 연 것만 [V-paper]로 표기했다. 수치(성공률 등)는 대부분 abstract 기준이며 표 원문은 확인하지 않았다.

공통 용어:
- **손목 F/T**: 6축 힘/토크 센서(ATI 등) 측정값. MuJoCo에서는 `force`/`torque` 센서로 정답 제공 가능.
- **촉각 이미지(tactile)**: GelSight/MCTac 등 광학 촉각 센서의 이미지·마커 변형. **손목 F/T와 다른 모달리티**로 취급.
- **외부 관절 토크(τ_ext)**: 관절 토크 센서(Franka) 또는 전류·동역학 모델로 추정. 손목 렌치로 변환하려면 자코비안 역변환 필요.
- **"정확 재현"**: 공개 코드/데이터/환경을 그대로 돌려 논문 수치를 재현. **"아이디어 이식"**: 핵심 메커니즘만 본 연구의 MuJoCo 펙 삽입 환경에 재구현.

---

## 1. 정책 구조(architecture) vs 학습 방법(learning method) — 별도의 축

> 정책 **구조**(MLP/GMM/RNN/Diffusion/ACT/Flow)와 **학습법**(BC / 오프라인 RL / 온라인 RL / 잔차 RL)은 직교한다. 예: "Diffusion 구조 + BC" = Diffusion Policy, "Diffusion 구조 + PPO 미세조정" = DPPO, "Diffusion(BC, 동결) + 가우시안 MLP 잔차(PPO)" = ResiP.

### 1-A. 정책 구조

| 방법 | 학습 시 센서·정답 | 실행 시 센서 | 예측 물리량 | 조립/복구 관련성 | 코드·데이터 | 공정 재현 가능 부분 | 정확 재현 vs 이식 |
|---|---|---|---|---|---|---|---|
| **BC-MLP / BC-GMM** (robomimic 계열) | 관측(저차원 상태 또는 이미지) + 전문가 행동 | 동일 관측 | 없음(행동만) | 디버그용 하한선. GMM은 다봉 행동 일부 처리 | robomimic (MIT) https://github.com/ARISE-Initiative/robomimic **[V-repo]**. README는 BC-Transformer·IQL(v0.3)·Diffusion Policy(v0.5, 2025-06)를 명시. BC/BC-RNN/GMM은 이전 버전부터 포함된 것으로 알려져 있으나 이번 페이지에서는 명시 확인 못함 **[U]** | 자체 환경에서 50~200줄로 재구현 가능. 관측에 F/T 채널만 넣고 빼면 3조건 비교 가능 | **아이디어 이식**(자체 구현 권장). robomimic 자체는 Docker가 Python 3.9 기준, Windows 공식 지원 확인 못함 |
| **BC-RNN** (robomimic, Mandlekar et al. 2021) | 동일 + 시퀀스 | 관측 이력 | 없음 | robomimic 벤치마크(Square=펙/너트 삽입 유사)에서 강한 기준선. 힘 이력 처리에 자연스러움(추정 힘의 지연 보상) | 위와 동일 **[U: 알고리즘 목록 미명시]** | LSTM 정책 자체 구현 | 이식 |
| **Diffusion Policy** (Chi et al., RSS 2023) | 관측 + 행동 청크 | 관측 | 없음(행동 청크) | 다봉성 처리, 접촉 조립에서 강한 IL 기준선. 단, 행동 청크 개루프 실행 → 접촉 반응 늦음(ResiP·RDP의 동기) | https://github.com/real-stanford/diffusion_policy (MIT) **[V-repo]**. robomimic 과제·Push-T, low_dim 설정 존재. Linux/Ubuntu 20.04 기준, Windows 안내 없음 | CNN-UNet 모델·DDIM 샘플러 코드만 가져와 자체 루프에서 학습(Py3.12에서 torch+diffusers로 충분) | 모델 코드 **부분 이식**, 수치 재현은 비대상 |
| **ACT** (Zhao et al., RSS 2023) | 관절 위치·이미지 + 행동 청크(CVAE) | 동일 | 없음 | 양팔 삽입(Bimanual Insertion) 시뮬 과제 포함 → 삽입과 직접 관련 | https://github.com/tonyzhaozh/act (MIT) **[V-repo]**. Python 3.8.10, `mujoco==2.3.7`, `dm_control==1.0.14` 고정 | 시간 앙상블(temporal ensembling)·청크 구조를 이식. sim 환경은 MuJoCo라 참고 가능 | 원 코드 그대로는 Py3.12 비호환 가능성 큼 → 이식 |
| **Flow-matching 정책**: FlowPolicy (3D, consistency FM), ManiFlow (CoRL 2025), VITA (2507.13231) 등 | 관측 + 행동 | 동일 | 없음 | 1~2 스텝 추론 → 고주파 접촉 제어 루프에 유리 | FlowPolicy https://github.com/zql-kk/FlowPolicy **[U: 검색 요약]**; ManiFlow 프로젝트 maniflow-policy.github.io **[U]** | Diffusion Policy 백본에서 손실만 rectified-flow로 교체하는 수준으로 이식 가능 | 이식 |
| **최신(2025~2026) 힘·월드모델 결합 구조** — FAWAM, ContactDP 등 | §2, §4 참조 | | | | | | |

### 1-B. 학습 방법

| 방법 | 학습 시 필요 | 실행 시 | 조립 관련성 | 코드 | 공정 재현 가능 부분 | 정확 vs 이식 |
|---|---|---|---|---|---|---|
| **IQL** (Kostrikov et al., ICLR 2022) | **(s, a, r, s', terminal) 전이 튜플 필수**. 즉 ① 보상 r(희소 성공 보상 가능하나 데이터에 라벨 필요), ② 다음 관측 s', ③ **terminal 플래그**(실제 종료 vs 시간 제한 timeout 구분 필수 — timeout을 terminal로 넣으면 V 부트스트랩이 왜곡됨). 정책 추출은 advantage-weighted BC. 성공 데모만 있으면 BC와 거의 동일 → **실패/준최적 데이터 혼합이 있어야 의미** | 관측만(가치망 불필요) | 실패·복구 데이터(재시도 궤적)를 함께 쓰는 오프라인 기준선으로 적합 | 공식(JAX) https://github.com/ikostrikov/implicit_q_learning → 현재 Offline-Reinforcement-Learning 조직 **[V-paper: 검색 요약에서 확인, 저장소 미열람]**. 공식 코드는 MuJoCo 보상을 (최대-최소 리턴)으로 정규화. robomimic v0.3에 IQL 포함 **[V-repo]** (robomimic hdf5는 rewards/dones/next_obs 필드를 가짐 — 기억 기반 **[U]**) | PyTorch 단일 파일 재구현(expectile τ=0.7~0.9, β=3~10). 성공 데모 + 섭동/실패 롤아웃에 희소 보상 라벨링 | 이식(알고리즘은 단순·표준) |
| **DPPO** (Ren et al., ICLR 2025) | 사전학습 Diffusion Policy + 온라인 환경 상호작용 + 보상 | 관측 | Furniture-Bench(one_leg, lamp, round_table) 조립 미세조정 결과 보유 | https://github.com/irom-lab/dppo (MIT) **[V-repo]**. Python 3.8(Furniture-Bench 미사용 시 3.10 가능), **Linux + NVIDIA 명시**. 비교 기준선: DAWR, DIPO, IDQL, DQL, QSM | 디노이징 체인을 MDP로 보는 PPO 구현을 자체 환경에 이식 가능하나 구현 부담 큼 | 이식(Windows에서 원 코드 실행 비권장) |
| **ResiP** (Ankile, Simeonov, Shenfeld, Torne, Agrawal; "From Imitation to Refinement – Residual RL for Precise Assembly", arXiv 2407.16677) | 동결된 BC Diffusion(UNet, 행동 청크) + 시뮬 온라인 PPO + 보상(희소 성공) | 관측(상태 → 교사-학생 증류로 RGB) | **가장 직접적인 조립 잔차 RL 경쟁작**. 청크 개루프를 닫힌 루프 잔차로 보정. factory_peg_hole 과제 포함 | https://github.com/ankile/robust-rearrangement (MIT) **[V-repo]**. FurnitureBench 포크 + **IsaacGym Preview 4**, Python 3.8, Ubuntu 가정. S3에 데모(과제·난이도별 50개)·BC 가중치·RL 가중치 공개 | 잔차 PPO 구조(작은 가우시안 MLP, 잔차 스케일 제한, 기본정책 동결)를 MuJoCo 펙 삽입에 이식 | **정확 재현 불가(IsaacGym/Linux)** → 이식 |
| **Policy Decorator** (Yuan et al., ICLR 2025) | 대형 IL 정책(BeT/Diffusion) + 희소보상 온라인 RL | 관측 | 잔차 RL + 제한된 탐색(controlled exploration). ManiSkill 조립류 포함 | https://github.com/tongzhoumu/policy_decorator **[V-repo: 프로젝트 페이지에서 링크 확인]**. ManiSkill/Adroit. RL 알고리즘명은 페이지에 미기재(SAC 계열로 알려짐 **[U]**) | off-policy 잔차(SAC) 대안으로 이식 | 이식 |
| **ReinFlow** (NeurIPS 2025, 2505.22094) | Flow 정책 + 온라인 RL | 관측 | Flow 정책 미세조정 | reinflow.github.io (코드 공개 명시) **[U: GitHub URL 미확인]** | Flow 구조를 쓸 경우만 | 이식 |
| 기타 잔차 RL: "Accelerating Residual RL with Uncertainty Estimation"(2506.17564), "What Makes Value Learning Efficient in Residual RL?"(2602.10539) | | | 잔차 RL 효율 개선 | **[U]** | 참고만 | — |

---

## 2. 힘 인지(Force-aware) 조립/접촉 정책 — F/T를 입력으로

| 논문 | 학습 시 센서·정답 | 실행 시 센서 | 예측 물리량 | 조립/복구 관련성 | 코드·데이터 | 공정 재현 가능 부분 | 정확 vs 이식 |
|---|---|---|---|---|---|---|---|
| **FoAR** (He, Fang, Chen, Fang, Lu; RA-L 2025, arXiv 2411.15753) | 점군(RGB-D) + 고주파 **손목/TCP F/T** + 행동 + 접촉 여부 라벨(미래 접촉 예측기) | 점군 + F/T | **미래 접촉 확률**(force 사용 가중치 게이팅) | 비접촉 구간 F/T 노이즈 억제 → 삽입 전·후 단계 분리에 직결 | https://github.com/Alan-Heoooh/FoAR **[V-repo]**: train/eval 코드, RISE 기반, 샘플 데이터(peeling, wiping) Google Drive. 데이터 파일 `force_torque_tcp_joint_timestamp.npy` | **접촉 예측 게이팅 모듈**(F/T 인코딩 × σ(접촉확률))을 우리 정책에 추가. 접촉 라벨은 MuJoCo contact로 자동 생성 | 이식(RISE·실로봇 의존) |
| **ForceMimic / HybridIL** (Liu et al., arXiv 2410.07554) | 핸드헬드 ForceCapture로 수집한 포즈 + **6축 F/T** | F/T + 시각 | **목표 힘**(하이브리드 힘-위치 제어 출력) | 껍질 벗기기 등 힘 추종 과제. 삽입보다 표면 접촉 | https://github.com/ForceMimic/forcecapture, https://github.com/ForceMimic/hybridil **[V-repo: 프로젝트 페이지 링크]**. 데이터는 이메일 요청 | 힘/위치 하이브리드 행동 공간 아이디어 | 이식 |
| **Adaptive Compliance Policy (ACP)** (Hou, Liu, Chi, …, Song; arXiv 2410.09309) | GoPro RGB + **ATI mini-45 F/T(최대 7 kHz)** + 행동 | 동일 | **기준 포즈, 가상 목표 포즈, 강성(stiffness)** → 어드미턴스 제어기에 전달 | 컴플라이언스 조절은 삽입 재밍 방지·안전과 직결. CBF/어드미턴스 결합의 좋은 기반 | https://github.com/yifan-hou/adaptive_compliance_policy (MIT) **[V-repo]**: 학습 코드, flip-up·vase-wiping 데이터·체크포인트, Ubuntu 22.04. 하드웨어 드라이버는 별도 C++ 저장소 | "가상 목표 + 강성" 행동 파라미터화를 MuJoCo 어드미턴스/임피던스 제어기에 이식 → 안전 필터가 강성 상한을 걸기 용이 | 이식 |
| **Reactive Diffusion Policy (RDP)** (Xue, Ren, Chen et al.; RSS 2025, arXiv 2503.02881) | 시각 + **촉각(GelSight Mini/MCTac) 또는 힘(RDP-Force, TCP 렌치)** + 행동, TactAR AR 원격조작 | 동일 | 없음(잠재 행동 청크 + 고주파 보정) | 느린 정책(1–2 Hz) + 빠른 토크나이저(>20 Hz) 계층 → 청크 개루프 문제의 IL 측 해법. ResiP와 대비 | https://github.com/xiaoxiaoxh/reactive_diffusion_policy **[V-repo]**, 데이터 https://huggingface.co/datasets/WendiChen/reactive_diffusion_policy_dataset. Ubuntu 22.04 + ROS2, PyTorch 1.13.1, RTX 3090 예시 | slow-fast 구조를 F/T 버전으로 이식(촉각 없이 손목 F/T만 사용) | 이식(실로봇·ROS2 의존) |
| **FACTR** (Liu, Li, Shaw, Tao, Salakhutdinov, Pathak; RSS 2025, arXiv 2502.17432) | 힘 피드백 양방향 원격조작 데모 + **팔로워의 외부 관절 토크**(손목 F/T 아님) + 이미지 | 이미지 + 외부 관절 토크 | 없음 | **시각 입력을 점차 흐리게 하는 커리큘럼**으로 힘 모달리티 무시(modality collapse) 방지 → F/T 비교 실험의 공정성에 중요 | 하드웨어 https://github.com/JasonJZLiu/FACTR_Hardware, 원격조작 https://github.com/RaindragonD/factr_teleop, 학습 https://github.com/RaindragonD/factr (Apache-2.0) **[V-repo]**. 데이터 미공개 | 블러/노이즈 커리큘럼을 모든 F/T 조건(측정/추정)에 동일 적용 | 이식 |
| **FACTR 2 / NEXT** (Oh, Liu, …, Pathak; arXiv 2606.12406, 2026-06) | 10분 자유공간 운동 데이터(관절 상태, 전류×토크상수) | 관절 상태 + 모터 전류 | **외부 관절 토크** | 센서 없는 상용 팔에서 힘 입력 정책 학습. FIRST(접촉 구간 재샘플링) | https://github.com/philiphan0109/factr2_next **[V-repo: 프로젝트 페이지 링크]**. Piper, YAM, Franka(비교용) | §3 참조 — **추정 힘 조건의 핵심 참고** | 이식(LSTM 자유공간 토크 모델) |
| **FILIC** (Ge et al., arXiv 2509.17053) | Transformer IL + 관절 토크 → 자코비안 역변환 + 디지털 트윈 보정 | 관절 토크 | **EE 렌치 추정** | 임피던스 토크 제어 이중 루프 | https://github.com/OpenGHz/mujoco-wrench-estimator (MIT) **[V-repo]**: **Python 3.10–3.12, numpy, mujoco≥2.3.7** — 본 연구 환경과 그대로 호환 | 추정 힘 조건의 "모델 기반 추정기" 기준선으로 그대로 사용 가능 | **정확 재사용 가능(추정기 라이브러리)**, 정책은 이식 |
| **AugInsert** (Diaz et al., IROS 2025, arXiv 2410.14968) | 시각 + F/T + 데이터 증강 | 동일 | 없음 | **펙-인-홀**, 요인별 강건성 평가. F/T가 가장 정보량 큰 모달리티라고 보고 | 프로젝트 https://rpm-lab-umn.github.io/auginsert/ **[V-paper]**, 코드 링크 미확인 | 요인 분해 평가 프로토콜(초기 오차, 마찰, 클리어런스 등) | 이식 |
| **ContactDP** (Xing, Yao, Romeres, Jha — MERL; arXiv 2609.23800, 2026-09) | 손목 RGB + 손끝 촉각 + **손목 F/T** | 동일 | 없음(보정 동작) + 하이브리드 위치-힘 제어기 | **타이트 커넥터 삽입**. abstract 기준 F/T 추가로 성공률 40.0–70.4% → 87.4–93.2%, 촉각 추가 시 95.8–100% | 코드 없음 **[V-paper]** | No F/T vs F/T 비교 설계 자체가 본 연구와 동형 → 결과 비교 대상 | 이식(코드 없음) |
| **FAWAM** (He et al., arXiv 2606.08555, 2026) | 시각 + 6축 F/T 이력 + 미래 렌치(정답) | 동일 | **미래 EE 렌치 궤적** | 예측 렌치를 실행 시 참조로 잔차 보정 | 코드 미확인 **[V-paper: 검색 요약]** | §4 참조 | 이식 |
| 기타: Symmetric Models for Visual Force Policy Learning (2308.14670) — 펙 삽입에서 F/T가 성능을 크게 올림 **[U]**; Vision-Force Admittance Learning (2609.14133) **[U]** | | | | | | | |

---

## 3. 센서리스 힘 추정 (관절 토크/전류/행동 이력 기반)

| 방법 | 학습 시 정답 | 실행 시 센서 | 예측 물리량 | 관련성 | 코드 | 공정 재현 | 정확 vs 이식 |
|---|---|---|---|---|---|---|---|
| **일반화 운동량 관측기(GMO, momentum observer)** — De Luca/Haddadin 계열 고전(예: Haddadin et al., "Robot Collisions: A Survey on Detection, Isolation, and Identification", T-RO 2017) **[U: 기억 기반]** | 없음(동역학 모델 M, C, g 필요) | 관절 위치·속도 + 관절 토크(또는 전류) | 외부 관절 토크(1차 저역통과된 τ_ext) | 가속도 미분 불필요. 충돌/재밍 감지 신호로도 사용 | 표준 수식 | **MuJoCo에서 정확 구현 가능**(`mj_fullM`, `qfrc_bias`, `qfrc_actuator` 사용). 정답은 `qfrc_constraint`/손목 센서 | 정확 구현 |
| **모델 기반 렌치 추정 (FILIC 추정기)** | 없음 | 관절 q, q̇, τ | EE 렌치(최소제곱) | 바로 사용 가능 | https://github.com/OpenGHz/mujoco-wrench-estimator **[V-repo]** | 그대로 사용 | 정확 재사용 |
| **학습 잔차 관측기**: MOB-Net (arXiv 2402.11221, 휴머노이드; 모델 불확실성 토크 학습 → GMO에 피드백) **[U: 2차 요약만 확인]**; NN 마찰 보상 + GMO (2301.13413) **[U]** | 자유공간(무접촉) 데이터에서 τ_meas − τ_model | 관절 상태 + τ/전류 | 외부 관절 토크 | 마찰·모델 오차 보정 | 미확인 | 자유공간 롤아웃으로 잔차 MLP/LSTM 학습 | 이식 |
| **NEXT (FACTR 2)** | 10분 자유공간 데이터에서 측정 토크(전류×K) | 관절 상태 + 전류 | τ_ext = τ_meas − LSTM(관절 상태) | 위 아이디어의 최신 실증(정책 학습 개선) | https://github.com/philiphan0109/factr2_next **[V-repo 링크]** | MuJoCo에 마찰·백래시·전류 노이즈를 넣고 동일 절차 | 이식 |
| **행동/상태 이력 기반 암묵적 힘 추정** — "Learning a Unified Policy for Position and Force Control in Legged Loco-Manipulation" (Zhi et al., CoRL 2025, arXiv 2505.20829) | 시뮬 RL(힘 명령·외란) | 고유감각 이력 | 외력(정책 내부 추정) | 힘 센서 없이 IL 데이터에 접촉 정보 부여(+~39.5%) | **[V-paper: 검색 요약]** | "명령 위치 − 실제 위치(추종 오차) × 강성" 형태의 **임피던스 기반 힘 대리변수**를 추가 조건으로 사용 가능 | 이식 |
| **임피던스 추종 오차 기반 힘 추정** (고전, 별도 논문 지정 없음) | 없음 | 명령/실제 EE 포즈, 강성 K | F ≈ K(x_cmd − x) | 가장 값싼 "추정 힘" 기준선 | — | 정확 구현 | 정확 |

**본 연구 권장**: 추정 힘 조건을 2단계로 분리 — (E1) 모델 기반(GMO 또는 FILIC 추정기, 동역학 모델 오차 주입), (E2) 학습 잔차(NEXT 방식 LSTM, 자유공간 데이터만 사용). 정답(손목 F/T)은 **평가용으로만** 사용하여 누설(leak) 방지.

---

## 4. 접촉 동역학 / 월드모델 (힘 예측) — 촉각 이미지와 손목 F/T 구분

| 논문 | 학습 시 | 실행 시 | 예측 물리량 | 모달리티 | 관련성 | 코드 | 재현 |
|---|---|---|---|---|---|---|---|
| **FAWAM** (2606.08555) | 시각 + 6축 F/T 이력, 미래 렌치 라벨 | 시각 + F/T | 미래 행동 + **미래 EE 렌치** | **손목 F/T** | 예측 렌치 vs 실측 차이로 잔차 보정 → **진행/안전 필터의 예측 모델로 직접 활용 가능**. abstract: 비전-only 대비 +36.25%p | 미확인 **[V-paper(검색)]** | 렌치 예측 헤드 이식 |
| **AdaWorldPolicy** (2602.20057) | Cosmos Predict2 월드모델 + 행동 전문가 + 힘 예측기 | 시각 + 힘 | 미래 영상 + 힘 | 힘(센서 종류 미확인) | 대형 모델 → 3090 단일로 비현실적 | **[U]** | 참고만 |
| **Facet-0** (2609.01596) | 렌치를 디코딩 보조 타깃으로 | | 1-step 렌치(보조) | F/T | 보조 손실로서 렌치 예측 | **[U]** | 보조 손실 이식 쉬움 |
| **TacForeSight/TacForceWM** (2606.11184) | 촉각 + 손목 F/T 조건 | | **미래 촉각 잠재** | **촉각 이미지(손목 F/T는 조건)** | 본 연구(촉각 없음)와 모달리티 다름 | **[U]** | 비대상 |
| **OmniVTA** (2603.19201), **VTAM** (2603.23481), **VT-WAM** (2607.02503), N0-TWAM | 시각+촉각 대규모 데이터 | | 미래 촉각/시각 | **촉각 이미지** | 모달리티 붕괴(modality collapse) 대응(가상 힘 예측 목표) 아이디어만 참고 | **[U]** | 비대상 |
| **Safety-Critical Control for Smoothed Implicit Contact Dynamics** (2605.21138) | 접촉 모델(평활화된 암묵적 접촉) | 상태 | **접촉력**(1차 테일러 근사) → 이산시간 CBF | 모델 기반 | §7 참조, 힘 제약 CBF의 이론적 기반 | **[U: 검색 요약]** | 이식 |

**구분 원칙**: 본 연구는 손목 F/T(또는 추정 렌치) 6차원만 다루므로, 촉각 월드모델은 "아이디어 참고" 범주로 한정. 실용적 선택은 **정책에 미래 렌치 예측 보조 헤드 추가(FAWAM/Facet-0 방식)** → 예측 렌치를 CBF의 h(x) 계산에 사용.

---

## 5. 실패 감지 및 복구

| 논문 | 학습 시 | 실행 시 | 예측량 | 조립/복구 관련성 | 코드·데이터 | 공정 재현 | 정확 vs 이식 |
|---|---|---|---|---|---|---|---|
| **AHA + FailGen** (Duan et al., ICLR 2025, 2410.00371) | RLBench 성공 데모를 절차적 섭동 → 실패 궤적·언어 설명 | 이미지(VLM) | 실패 여부 + 언어 이유 | **FailGen의 섭동 기반 실패 데이터 생성**은 IQL/실패 감지기 학습 데이터 생성에 바로 이식 가능 | https://github.com/NVlabs/AHA **[V-repo 링크]**. 데이터셋 URL 미기재 | 섭동 유형(그립 미끄럼, 위치 오프셋, 회전 오차, 조기 해제)을 펙 삽입에 정의 | 이식(VLM 부분 비대상) |
| **RACER** (Dai et al., 2409.14674) | 증강 RLBench 실패·복구 궤적 + 풍부한 언어 지시 | 시각 + 언어 | 복구 지시 | 실패→복구 궤적 증강 개념 | https://github.com/sled-group/RACER, 데이터 https://huggingface.co/datasets/Yinpei/augmented_rlbench **[V-repo]** | "실패 상태에서 전문가 복구 데모 삽입" 데이터 증강 | 이식 |
| **Sentinel** (Agia et al., CoRL 2024/PMLR 270, 2410.04640) | 성공 롤아웃 | 정책 샘플(행동 청크) + VLM | 시간적 행동 일관성 통계, 진행 정체 | 생성 정책의 불안정/정체 감지 — **진행(progress) 필터와 개념적으로 동일** | 프로젝트 sites.google.com/stanford.edu/sentinel, GitHub 미확인 **[V-paper]** | 연속 청크 간 분포 거리(MMD 등) 감지기 — 정책만 있으면 구현 가능 | 이식 |
| **FIPER** (Römer et al., NeurIPS 2025, 2510.09459) | **성공 롤아웃만**(실패 데이터 불필요), conformal 보정 | 정책 임베딩 + 행동 청크 샘플 | RND 기반 OOD 점수 + 청크 엔트로피 | 실패 데이터 없이 예측 → 본 연구의 실패 감지 기준선에 적합 | 프로젝트 tum-lsy.github.io/fiper_website(코드 공개 명시) **[U: GitHub URL 미확인]** | RND + conformal 임계값은 단순 → 재구현 가능 | 이식 |
| **Failure Forecasting for Rhythmic Insertion** (Liu, Zhang, Chang, Boularias; IROS 2025, 2507.06519) | 시뮬 성공·실패 데이터 | 6D 포즈 추적 | 실패 예측 | **삽입 + "들어올리고 재시도(lift-and-retry)"** 복구 — 본 연구 복구 기준선의 가장 단순한 형태 | 프로젝트 jaysparrow.github.io/rit, 코드 미확인 **[V-paper]** | 실패 예측 분류기 + lift-retry 매크로 | 이식 |
| **Compliance-Enabled Failure Recovery** (Shirasaka, Beltran-Hernandez, Hamaya, Ushiku — OMRON SINIC X; 2509.17666) | 접촉 형성(contact formation) 스킬 시퀀스 + VLM | **힘 센서 없이** 소프트 손목 + 카메라 | 실패 모드 분류 → 스킬/목표 재선택 | 삽입 실패 복구. 시뮬 83% | 프로젝트 omron-sinicx.github.io/compliance-enabled-failure-recovery **[V-paper]** | 컴플라이언스가 재시도 안전을 보장한다는 논지 → CBF 힘 상한과 연결 | 이식 |
| **Task-aware DMP for failure detection & recovery** (2609.23151) | 단일 텔레오퍼레이션 데모 | F/T | 단계 분류 + 마하라노비스 힘 이상치 | 접근/정렬/삽입 단계, 정렬 실패 시 나선 탐색. 3 mm 오프셋 복구 | **[U: 검색 요약]** | 힘 이상치 감지(마하라노비스)는 F/T·추정 힘 모두에 공정 적용 가능 | 이식 |
| 기타: Interpreting Contact Interactions to Overcome Failure in Robot Assembly (2101.02725), 압입 실패 복구(2307.08274), Recovery-focused curriculum TD3 **[U]** | | | | | | | |

---

## 6. 안정 모방학습 & 신경 인증서 (Lyapunov / CLF / CBF)

| 논문 | 학습 시 | 실행 시 | 인증서 | 조립 관련성 | 코드 | 공정 재현 | 정확 vs 이식 |
|---|---|---|---|---|---|---|---|
| **SNDS — Globally Stable Neural Imitation Policies** (Abyaneh, Sosa Guzmán, Lin, McGill; 2403.04118) | 위치 데모(목표점 수렴) | 상태(EE 위치) | 정책과 함께 학습한 **신경 Lyapunov 후보**(전역 안정) | 펙 삽입의 "목표 포즈로의 수렴 = 진행" 필터에 해당. 단, 1차 동역학 DS 형태라 접촉력은 다루지 않음 | https://github.com/aminabyaneh/stable-imitation-policy (MIT) **[V-repo]**: SNDS, PLYDS, SDS-EF 포함 | 저차원 EE 위치 DS로 접근·정렬 단계 진행 필터 학습 | 코드 일부 재사용 가능(의존성 확인 필요) / 대부분 이식 |
| **ABC-DS** (2403.08178) / **S²-NNDS** (2511.20593) | 데모 + 장애물 기술 | 상태 | SOS 다항 배리어 / 신경 Lyapunov+배리어 + split conformal 확률 보장 | "ABC-style" = 배리어 인증 DS. 안정+안전 동시 학습 | **[V-paper(검색)]**, 코드 미확인 | 신경 V·h 공동 학습 손실 이식 | 이식 |
| **Learning CBFs from Expert Demonstrations** (Robey et al., 2004.03315); 후속 Robust Output CBF (Lindemann et al., 2111.09971) | **안전한 전문가 궤적만**(+ 경계 근처 반례 샘플링), 동역학 모델 | 상태 | 신경/커널 CBF h(x), 립시츠 조건 하 보장 | 성공 데모가 "안전 집합"을 정의 → 데모 분포 밖 접촉 상태 억제 | 공식 코드 **확인 못함 [U]** | 손실(데모에서 h≥γ, 반례에서 h≤−γ, CBF 미분 조건) 이식 | 이식 |
| **Learning Neural CBFs from Demonstrations via Inverse Constraint Learning** (2510.21560) | 데모 | 상태 | 신경 CBF | 최신 Robey 계열 | **[U]** | | 이식 |
| **Dawson, Gao, Fan — Safe Control with Learned Certificates (survey)** (2202.11762, T-RO) | — | — | Lyapunov/Barrier/Contraction 총정리 | 설계 지침(손실 설계, 검증) | MIT REALM `neural_clbf` 저장소가 있는 것으로 알려짐 **[U]** | 서베이 | — |
| **Learning CLFs from demonstrations (stability-certified IRL)** (2405.08756) | 데모 | | CLF | 보장이 추종 제어기로 넘어가지 않는다는 한계 지적 | **[U]** | | 이식 |
| **S²Diff — Safe and Stable Control via Lyapunov-Guided Diffusion** (NeurIPS 2025, 2509.25375) | 모델 기반 | | 인증서 + diffusion | IL 아님. diffusion에 인증서를 넣는 방식 참고 | **[U]** | | 참고 |
| **Learned Lyapunov Shielding for Adaptive Control** (2605.06934) | 잔차 SAC + Cholesky 2차형 Lyapunov + PINN | 관절 상태 | QP 없이 닫힌형 아핀 제약 투영 | **잔차 RL + 학습 Lyapunov 필터** 조합의 선례(조립 아님, 궤적 추종) | 코드 없음 **[V-paper]** | 닫힌형 단일 제약 투영은 실시간 필터로 그대로 차용 가능 | 이식 |
| Spacecraft CBF-CLF-informed IL (2603.18910), ArgoJ/lyapunov-certified-imitation-learning (GitHub) | | | | 도메인 다름 | **[U]** | | 참고 |

**공백(gap)**: 이번 조사에서 "IL 삽입 정책 + 학습된 Lyapunov/CBF 진행·안전 필터 + 센서리스 추정 힘"을 모두 결합한 논문은 **찾지 못함**(2026-10 기준, 확장 검색 1회 포함). 본 연구의 기여 지점으로 주장 가능하나 최종 투고 전 재검색 필요.

---

## 7. 접촉 제약 안전 필터 (힘 상한 CBF, 어드미턴스+CBF, Diffusion+CBF)

| 논문 | 필터 입력 | 제약 | 조립 관련성 | 코드 | 재현 |
|---|---|---|---|---|---|
| **CBF for contact force / force-closure in grasping** (2411.07833) | 손가락 힘, 외란 관측기(DOB) | 접촉력 상·하한 | DOB 기반 CBF가 최선 → **추정 힘 + CBF** 조합의 직접 선례 | **[V-paper(검색)]** | 이식: h(x)=F_max − ‖F̂‖, F̂는 DOB/GMO |
| **Safety-Critical Control for Smoothed Implicit Contact Dynamics** (2605.21138) | 접촉 모델 | 접촉력 상한(이산시간 CBF + 강건 조임) | 접촉 모델이 있는 시뮬(MuJoCo)에서 그대로 적용 가능 | **[U]** | 이식 |
| **ContactRL** (Mulkana et al., 2512.03707) | 힘 피드백 보상 + **운동에너지 CBF(eCBF) 실드** | 접촉 전 운동에너지 상한 → 간접적 힘 제한(<10 N) | 접촉 모델 불필요. 삽입 "접근 속도" 제한에 적합 | 코드 없음 **[V-paper]** | 정확 수식 이식 쉬움 |
| **LatentCBF** (2511.18606, CMU) | 학습 잠재 상태 | 학습된 안전 값함수 → 매끄러운 CBF | **Diffusion Policy 필터링** 하드웨어 실증 | **[V-paper(검색)]** | 개념 참고 |
| **PACS** (Römer et al., ICRA 2026, 2511.06385) | Diffusion 행동 시퀀스 + 집합 기반 도달성 | 경로 일관 제동 | CBF 대비 최대 +68% 성공률 → **CBF가 IL 분포를 깨는 문제**를 지적, 본 연구 비교 시 반드시 논의 | 프로젝트 tum-lsy.github.io/pacs **[V-paper]** | 아이디어(청크 경로 위에서 감속) |
| **SafeDiffuser** (Xiao et al., ICLR 2025, 2306.00148) | 디노이징 과정 내 CBF 제약 | 상태 제약 | 계획 diffusion의 샘플 단계에 CBF 삽입 — 사후 투영 대안 | 프로젝트 페이지 접속 실패(404), 코드 **[U]** | 이식 |
| **Dense Contact Barrier Functions** (2601.02686) | 객체 중심 학습 배리어 | 밀집 클러터 접촉 | 시뮬만 | **[U]** | 참고 |
| **어드미턴스 + 힘 제한 (고전)**: 어드미턴스/임피던스 펙 삽입, Zero Wrench Control + Wrench DOB (2601.04881) | F/T 또는 DOB | 렌치 0 추종 | **학습 없는 강한 기준선**(learning-free). 추정 힘 조건과 동일한 DOB 사용 | **[U: 검색 요약]** | 정확 구현 가능 |
| 서베이: Safe Learning for Contact-Rich Robot Tasks (2512.11908); Safe RL with Lyapunov/Barrier review (2508.09128) | | | 배리어 기반 행동 투영 = 접촉 진입 시 힘 허용 범위 유지 | **[U]** | — |

**본 연구 필터 설계 권장(이식)**: 
1. 하위 제어기 = 작업공간 어드미턴스(또는 임피던스). 정책 출력 = Δ포즈(+선택적 강성, ACP 방식).
2. 힘 CBF: h_F = F_max² − ‖F̂‖², F̂ ∈ {측정 F/T, 추정(GMO/NEXT), 예측 렌치(FAWAM식 헤드)}. 어드미턴스 모델 하에서 F̂ 변화율을 행동에 대해 선형화 → 1-제약 QP 또는 닫힌형 투영(2605.06934 방식).
3. 진행 CLF/신경 Lyapunov: V(x)=학습(SNDS식) 또는 삽입 깊이 기반 수작업 → "감소 조건 위반 지속 시 실패 플래그" → 복구 트리거.
4. No F/T 조건에서는 h_F를 계산할 수 없으므로, **(a) 에너지 CBF(ContactRL식)로 대체** 또는 **(b) 필터 없음**으로 명시해 비교 공정성 확보.

---

## 8. 환경·실행 제약 점검 (Windows 네이티브 Py3.12, RTX 3090)

| 자원 | 상태 | 비고 |
|---|---|---|
| MuJoCo 공식 Python 바인딩 | Windows 휠 제공(일반적으로 알려짐) **[U: 이번에 미확인]** | 자체 환경 권장 |
| robosuite 1.5 | **macOS/Linux 공식, Windows는 별도 설치 안내(mujoco.dll, EGL 설정 수정)** **[V-repo: 설치 문서]** | 가능하나 마찰 예상. 펙 삽입은 NutAssembly(정사각 너트-펙, 클리어런스 큼) 또는 TwoArmPegInHole 존재 |
| robomimic | Docker Python 3.9 기준, robosuite 1.5 지원(v0.4+) **[V-repo]** | 알고리즘 코드 참고/이식용 |
| diffusion_policy, DPPO, ResiP | **Linux 가정**(ResiP·DPPO-Furniture는 IsaacGym) **[V-repo]** | 정확 재현 불가 → 이식 |
| ACT | Py3.8 + mujoco 2.3.7 고정 **[V-repo]** | 이식 |
| mujoco-wrench-estimator | **Py3.10–3.12, mujoco≥2.3.7** **[V-repo]** | 그대로 사용 가능 |
| 실로봇 의존 코드(FoAR, RDP, ACP, FACTR) | ROS/ROS2, Ubuntu | 아이디어 이식만 |

---

## 9. 권장 최소 비교 세트

공통 조건(공정성): 동일 데모 집합(스크립트 전문가 또는 텔레오퍼레이션, 성공 데모 N=100~200 + FailGen식 섭동/복구 롤아웃), 동일 행동 공간(Δ EE 포즈 → 어드미턴스 제어기), 동일 관측(고유감각 + 펙/구멍 포즈 추정치, 선택적 이미지). **각 방법을 F/T 3조건(None / 측정 손목 F/T(노이즈·바이어스·저역통과 주입) / 추정 렌치)으로 교차**하고, FACTR식 모달리티 커리큘럼을 F/T 조건 모두에 동일 적용. 평가 지표: 성공률, 최대/평균 접촉력, 힘 상한 위반 비율, 삽입 시간, 실패 감지 지연·오탐률, 복구 후 성공률. 시드 ≥3, 에피소드 ≥100/조건.

| 순서 | 역할 | 권장 방법 | 근거 | 구현 방식 | 대략 비용(3090) |
|---|---|---|---|---|---|
| ① | **빠른 디버그 BC 기준선** | **BC-MLP (저차원, 행동 1스텝 또는 짧은 청크)** + 선택적 BC-RNN | 수 분 학습, 파이프라인·F/T 입력 정규화 디버그 | 자체 구현(robomimic 설계 참고) | 분 단위 |
| ② | **강한 재현 가능 IL 기준선** | **Diffusion Policy (CNN-UNet, low-dim, DDIM 10~16스텝, 행동 청크 + 시간 앙상블)** | 조립 IL 사실상 표준, MIT 코드, ResiP/DPPO/FoAR 등 후속의 기반 | real-stanford 모델 코드 이식(학습 루프 자체 작성) | 수 시간 |
| ③ | **오프라인 RL 기준선** | **IQL** (DP 또는 MLP 정책 추출) | 성공+실패/복구 데이터 혼합 활용. **필요: 보상 라벨(희소 성공 + 선택적 힘 페널티), s', terminal(timeout과 구분)** | PyTorch 단일 파일(robomimic IQL 참고) | 수 시간 |
| ④ | **온라인/잔차 RL 기준선** | **ResiP 방식 잔차 PPO** (동결 DP 위 가우시안 MLP 잔차, 잔차 크기 클리핑) | 조립 정밀도 향상에 대해 직접 보고된 방법, 코드 MIT로 설계 확인 가능 | MuJoCo 병렬 env(CPU 프로세스 8~32개)로 이식. 대안: Policy Decorator(off-policy) | 수 시간~1일 |
| ⑤ | **가장 직접적인 최신 경쟁작** | **힘 인지 DP: FoAR식 접촉 예측 게이팅 + (추정 힘 조건에서는) FACTR 2/NEXT·FILIC 추정기**. 안전 측 비교로 **DP + 사후 CBF 투영 vs PACS식 경로 일관 감속** 중 1개 | ContactDP(2026, 코드 없음)·FAWAM(2026)이 가장 가깝지만 코드 미확인 → 공개 코드가 있는 FoAR·FILIC·NEXT 조합으로 "재현 가능한 최신 경쟁작" 구성 | 게이팅 모듈 이식 + 추정기 그대로 사용 | ②와 유사 |

**제안 방법(본 연구)**: ② 또는 ④ 위에 [힘 CBF + 진행 CLF/신경 Lyapunov 필터] + [FIPER/Sentinel식 실패 감지 → lift-and-retry 또는 학습 복구 정책]을 얹고, ①~⑤를 F/T 3조건에서 비교.

**시간이 더 부족할 경우 축소안**: ①(BC-MLP) → ②(DP) → ④(잔차 PPO) → 제안법. IQL은 실패 데이터가 확보된 경우에만 추가. DPPO·ReinFlow·ACT·Flow 정책은 범위 밖으로 두고 관련 연구로만 언급.

---

## 10. 재검증 필요 목록 (투고 전)

- robomimic의 BC/BC-RNN/GMM 지원 및 hdf5 rewards/dones/next_obs 필드 — 문서 직접 확인
- IQL 공식 저장소 현재 위치(Offline-Reinforcement-Learning/implicit_q_learning) 및 라이선스
- Robey et al. CBF-from-demos 공식 코드 존재 여부, Dawson `neural_clbf` 저장소
- FIPER, ReinFlow, ManiFlow, FlowPolicy, SafeDiffuser의 정확한 GitHub URL
- 2026년 논문(FAWAM, ContactDP, TacForeSight, 2605.21138, 2609.23151 등)의 최종 버전·코드 공개 여부
- MOB-Net(2402.11221) 원문 확인(현재 2차 요약만)
- 고전 운동량 관측기 문헌(Haddadin et al. 2017 T-RO) 서지 정보
