# 접촉 조립 벤치마크 조사 (2026-10-27)

**프로젝트 맥락**: 매니퓰레이터 peg/부품 삽입용 모방학습 정책 + CBF/CLF/Neural Lyapunov 안전·진행 필터, 입력 조건 비교(F/T 없음 / 손목 F/T 측정값 / 추정 힘), 실패 탐지·복구.
**환경 제약**: 학습은 Windows 11 네이티브(Python 3.12, RTX 3090), 이후 Ubuntu에서 MuJoCo 실행. 개발과 평가는 같은 MuJoCo 환경에서 하는 것을 강하게 선호.

**표기**: ✅ 공식 문서·논문·저장소에서 확인함 / ⚠️ 부분 확인 또는 추론 / ❓ 확인 못 함

---

## 1. 데이터셋 · 시뮬레이터 · 평가 프로토콜 구분

| 후보 | 데이터셋 | 시뮬레이터 | 평가 프로토콜 |
|---|---|---|---|
| FurnitureBench | 실로봇 시연 5,100개, 219.6시간 (원본 .pkl) | FurnitureSim (Isaac Gym Preview 4) | AprilTag 포즈로 부품 쌍 조립 판정, 단계별 보상 |
| robomimic + robosuite | PH/MH/MG HDF5 | robosuite (MuJoCo) | 환경의 `_check_success`, 정책 롤아웃 성공률 |
| MimicGen | 생성 시연 약 48k개 (core 약 26k개) | robosuite v1.4.1 + mimicgen 환경 | 동일한 `_check_success`, 과제별 horizon |
| Isaac Lab Factory/Forge/AutoMate | (AutoMate: 스크립트로 분해한 궤적) | Isaac Sim / PhysX | RL 성공률(삽입 깊이 기준) |
| ManiSkill3 | PegInsertionSide 시연 | SAPIEN | 0.015 m 이내 삽입 |
| REASSEMBLE / REBOOT / FMB / PRISM | 실로봇 데이터만 | 없음 | 오프라인 지표 (분할, 이상 탐지 등) |
| NIST ATB | 없음 (CAD만) | 없음 | 실물 시험 프로토콜 템플릿 |
| LABIT (2026-10) | 기준 방법 실행 로그 (성공·실패, F/T) | MuJoCo | 프리미티브·하위조립 단위 성공, 힘 에너지·평활도 |
| 자체 MuJoCo 삽입 환경 | 직접 생성 | MuJoCo 3.x | 직접 정의 |

---

## 2. 비교표

| 후보 | 조립 작업 적합성 | 시연 데이터 | F/T 데이터 | 실패·복구 데이터 | 엔진 | Windows 호환성 | 기준 방법 재현성 | 도입 비용 |
|---|---|---|---|---|---|---|---|---|
| **FurnitureBench / FurnitureSim** | 높음 (가구 8종 + one_leg, 장기 과제·다단계 삽입·나사 체결) | 실로봇 5,100개 / 219.6 h ✅. 원본 크기는 무작위성 수준별 약 223–499 GB ✅ | **없음**. 관절 토크(`joint_torques`)만 기록됨 ✅ | 성공 시연만 있음 ✅. 수집 중 오류 메타데이터는 있음 ⚠️ | Isaac Gym Preview 4 (지원 종료) ✅ | **불가**. Ubuntu 20.04 + Py3.8 전용 ✅ | 중간 (BC/IQL 등 공개. Isaac Gym 고정 필요) | 높음 (OS·엔진이 다르고 MuJoCo로 옮겨야 함) |
| **robomimic + robosuite** (Square=NutAssemblySquare, Can, ToolHang, Transport) | 중간. Square는 느슨한 "너트를 기둥에 끼우기"이고 ToolHang은 정밀 삽입에 가까움 | PH 200개, MH 300개 (6명 × 50) ✅. v1.5.1용 재생성본 ✅ | **데이터셋에는 없음** (obs 키에 F/T 없음 ⚠️). robosuite 그리퍼에 손목 F/T 센서가 기본 포함되고 `robot.ee_force/ee_torque`로 읽을 수 있음 (observable로는 미등록) ✅ | 없음. MH도 **전부 성공 시연**이고 worse/okay/better 품질 라벨만 있음 ✅ | MuJoCo (robosuite 1.5.2는 `mujoco>=3.3,<3.10`) ✅ | **가능**. 공식 지원은 아니며 Windows 설치 우회 절차가 문서화됨 (EGL→WGL, mujoco.dll 복사, C:\tmp) ✅. mujoco 3.3.0 cp312 win_amd64 휠 있음 ✅ | **높음** (BC-RNN, Diffusion Policy 등 사실상 표준) | **낮음** |
| **MimicGen** | 높음. ThreePieceAssembly, Square D0–D2, NutAssembly, Threading, Coffee (포드 삽입), Kitchen 등 ✅ | 소스 120개 (과제당 10개), core 약 26k개 (12과제/26변형), robot 16k개, 전체 약 48k개, HF 저장소 149 GB ✅ | 없음 ⚠️ | 생성 중 실패한 시도는 버려지고 성공만 공개됨 ⚠️ | MuJoCo, robosuite **v1.4.1 (커밋 b9d8d3d)**. v1.5 이상은 **미지원** ✅ | **문제 있음**. 공식 OS는 Linux/macOS. 권장 MuJoCo 2.3.2에는 **cp312 휠이 없음** (cp311까지) ✅ → Py3.10/3.11 별도 환경이 필요 | 높음 (BC-RNN 결과 공개) | 중간 (버전 고정 환경을 따로 둬야 함) |
| **Isaac Lab Factory / Forge / AutoMate** | 매우 높음 (PegInsert, GearMesh, NutThread, AutoMate 100종 플러그) ✅ | AutoMate는 분해 궤적을 시연으로 사용. Factory/Forge는 RL ✅ | Forge는 힘 센싱·과도한 힘 패널티 포함 ✅ | Forge에 성공 예측 기능 있음 ✅. 복구 데이터셋은 없음 | PhysX (Isaac Sim 5.x) ✅ | Isaac Lab은 Windows 11 공식 지원, Py3.11 ✅. AutoMate는 CUDA가 필요하고 Windows 동작은 명시되지 않음 ⚠️. VRAM 16 GB 권장이라 3090은 충족 | 중간~높음 (RL 기준 방법) | 높음 (MuJoCo 아님. 개발과 평가가 같은 엔진이어야 한다는 원칙에 어긋남) |
| **IndustReal** | 높음 (peg, gear) | 없음 (RL) | sim 힘 ⚠️ | 없음 | Isaac Gym (지원 종료) ✅ | 불가 ⚠️ | 낮음 (Isaac Gym 폐기) | 높음 |
| **ManiSkill3 PegInsertionSide / PlugCharger / AssemblingKits** | 중간~높음 (여유 3 mm, 절반 삽입이면 성공) ✅ | PegInsertionSide·PlugCharger 시연 있음. AssemblingKits는 없음 ✅ | 문서에 언급 없음 ❓ | 없음 | SAPIEN/PhysX ✅ | Windows는 CPU 시뮬만 가능하고 GPU 병렬 시뮬은 불가 ✅ | 높음 (기준 방법 공개) | 중간 (MuJoCo 아님) |
| **Meta-World** (assembly-v3, peg-insert-side-v3) | 낮음~중간 (Sawyer, 느슨한 접촉) ⚠️ | 스크립트 정책 ⚠️ | 없음 ⚠️ | 없음 | MuJoCo ⚠️ | Windows 공식 미지원 ("PR은 받음") ✅ | 높음 (RL/메타RL) | 낮음이지만 적합성이 낮음 |
| **REASSEMBLE** (RSS 2025) | 높음 (NIST ATB1 17종: 커넥터, 기어, 너트, peg의 삽입·제거) ✅ | 실로봇 4,551개, 781분, FR3, 햅틱 원격조작 ✅ | **있음**. 손목 6축 AIDIN AFT200 ✅ (샘플링 주파수는 논문에 없음 ❓) | **실패 516개** (4,035개 성공) + 복구 성격의 동작 포함, 스킬 분할 라벨 ✅ | 없음 (실데이터만) | 데이터 분석은 OS 무관 | 오프라인 과제 (분할, 이상 탐지) | 중간 (오프라인 F/T·실패 탐지 검증용) |
| **REBOOT** (2026, arXiv 2609.22591) | 높음 (정밀 조립 18과제, NIST ATB1 기반) ✅ | 실로봇 2,160개 (전문가 1,080 + 복구 1,080), WidowX AI 양팔 ✅ | **없음**. 논문이 향후 과제로 명시 ✅ | **있음**. 실패 단계, 실패 유형(misalignment/jamming 등), 복구 타임스탬프 ✅ | 없음 | 무관 | 단계별 지표 제공 ✅ | 중간. 라이선스 표기가 CC BY-NC-SA와 CC-BY로 엇갈림 ⚠️ |
| **FMB** (IJRR 2024) | 높음 (삽입 6,750개 등) ✅ | 실로봇 22,550개, Panda, 356 GiB ✅ | **있음**. `eef_force`, `eef_torque` 각 3차원 (단위·좌표계 미기재) ✅ | ❓ | 없음 | 무관 | 중간 | 높음 (용량이 큼) |
| **PRISM** (2026, arXiv 2608.17962) | 높음 (전자부품 plug/unplug 등 25과제 이상) ✅ | 실로봇 5,000개 이상, 45 h ✅ | **있음** + 촉각 ✅ | ❓ | 없음 | 무관 | ❓ | ❓ |
| **NIST ATB 1–4** | 매우 높음 (표준 과제보드) ✅ | 없음 | 없음 | 없음 | 없음 (CAD/STL만, sim 모델 언급 없음) ✅ | 무관 | 프로토콜 템플릿 ✅ | 자산을 MJCF로 옮기는 비용 |
| **LABIT** (2026-10, arXiv 2610.16398) | 매우 높음 (59 프리미티브: 삽입, 나사, 압입, 스냅, 클램프) ✅ | 기준 방법 5회 실행 로그 ✅ | **sim F/T 2 kHz** ✅ | 성공·실패 사례 공개 ✅ | **MuJoCo** (timestep 0.5 ms) ✅ | ROS 2 기반. OS 명시 없음 ❓ | 기준 방법 1개, 레벨 1만 평가 ✅ | ❓ 코드 저장소가 명시되지 않음. 프로젝트 허브만 있음 |
| **자체 최소 MuJoCo 삽입 환경** | 높음 (여유·형상·마찰을 직접 조절) | 스크립트 + 원격조작 + 노이즈·교란 주입으로 직접 생성 | MJCF `<force>/<torque>` 센서로 정확히 제어 가능 | 실패 주입·복구 라벨을 설계 단계에서 넣을 수 있음 | MuJoCo 3.3+ | **완전 호환** (Py3.12 휠 있음) | 낮음 (외부 비교 기준이 없음) | 낮음~중간 |

---

## 3. 후보별 노트

### 3.1 FurnitureBench / FurnitureSim
- 엔진: FurnitureSim은 **Isaac Gym Preview 4**, Factory의 SDF 접촉을 사용함. 설치 요건은 Ubuntu 20.04, Python 3.8, PyTorch 1.12.1+cu113, NVIDIA RTX이며 Windows 언급은 없음. NVIDIA는 Isaac Gym 지원을 종료하고 Isaac Lab을 권장함.
  - https://github.com/clvrai/furniture-bench (MIT 라이선스, "Ubuntu and Python 3.8+")
  - https://clvrai.github.io/furniture-bench/docs/getting_started/installing_furniture_sim.html
  - https://developer.nvidia.com/isaac-gym
- 로봇과 제어: Franka Panda 7DoF + 기본 그리퍼. 정책은 **10 Hz**로 8D 행동을 냄 (Δpos 3, Δquat 4, gripper 1, 범위 [-1,1], 위치 ±10 cm 클리핑). PyTorch OSC가 약 333 Hz로 토크를 계산하고 1 kHz로 출력함. Polymetis 기반.
  - https://ar5iv.labs.arxiv.org/html/2305.12821
- 데이터: 5,100개 성공 시연, 219.6 h. 관측은 wrist·front 224×224 이미지와 `robot_state`(ee_pos, ee_quat, ee_pos_vel, ee_ori_vel, joint_positions, joint_velocities, joint_torques, gripper_width). **F/T 센서 필드는 없음.** 실패·복구 시연도 없고, 무작위성은 초기 배치 수준(low/med/high)으로만 줌.
  - https://clvrai.github.io/furniture-bench/docs/tutorials/dataset.html
- 성공 판정: AprilTag 포즈로 부품 쌍의 상대 포즈를 계산해 임계값(코사인 유사도 0.96, 축별 7 mm) 안이면 +1.
- 데이터셋 자체의 라이선스는 문서에서 찾지 못함 ❓ (코드는 MIT).

### 3.2 robomimic 데이터셋 + robosuite
- robosuite 최신 버전: **1.5.2 (2025-12-24, PyPI)**. `setup.py`가 `mujoco>=3.3.0,<3.10`으로 고정됨. 3.10에서 `mj_fullM` 시그니처가 바뀌어 컨트롤러가 깨지기 때문이라는 주석이 있음.
  - https://pypi.org/project/robosuite/
  - https://raw.githubusercontent.com/ARISE-Initiative/robosuite/master/setup.py
- Windows: 공식 지원 OS는 macOS/Linux. 다만 "Installing on Windows" 절에 우회 절차가 있음 (`C:\tmp` 생성, `mujoco.dll`을 robosuite/utils로 복사, `binding_utils.py`의 `"egl"`을 `"wgl"`로 변경). mujoco 3.3.0은 cp312 win_amd64 휠을 제공함.
  - https://robosuite.ai/docs/installation.html
  - https://pypi.org/pypi/mujoco/3.3.0/json
- 조립 성격의 robosuite 과제: NutAssembly(Square/Round/양쪽), TwoArmPegInHole(양팔), Stack. robomimic의 "Square"는 NutAssemblySquare임. 정밀도가 가장 높은 과제는 ToolHang(PH만 제공).
  - https://robosuite.ai/docs/modules/environments.html
- F/T: 모든 그리퍼 모델의 손목에 force-torque 센서가 기본으로 들어 있음. `Robot.ee_force` / `ee_torque` 속성이 `get_sensor_measurement`로 값을 읽지만, **기본 observable로는 등록되어 있지 않음.** 따라서 커스텀 observable을 추가해야 함. 또한 MuJoCo의 force 센서 값에는 그리퍼와 쥔 물체의 무게·관성이 섞여 있으므로 중력 보상 또는 바이어스 제거가 필요함.
  - https://robosuite.ai/docs/modules/sensors.html
  - https://github.com/ARISE-Initiative/robosuite/blob/master/robosuite/robots/robot.py
- robomimic 데이터셋: PH 200개, MH 300개(6명 × 50, **모두 성공**, worse/okay/better 필터 키), MG(Lift/Can, SAC 체크포인트 롤아웃, 성공·실패가 섞인 것으로 알려짐 ⚠️). 현재 데이터셋은 robosuite v1.5.1 기준으로 재생성됨.
  - https://robomimic.github.io/docs/datasets/robomimic_v0.1.html
  - https://www.tensorflow.org/datasets/catalog/robomimic_mh
- **F/T를 붙이는 방법**: HDF5에 MuJoCo state가 저장되어 있으므로 F/T observable을 넣은 환경에서 재생해 obs를 다시 추출할 수 있음. 단, state를 그대로 설정하고 `mj_forward`만 하는 방식은 접촉력이 warm-start 등에 의존해 실제 롤아웃과 다를 수 있음. **행동 재생**이 더 정확하지만 궤적이 발산할 위험이 있음. 이 부분은 검증이 필요함 ⚠️.

### 3.3 MimicGen
- 과제(DATASET_REGISTRY에서 확인 ✅): core는 hammer_cleanup(d0,d1), kitchen(d0,d1), coffee(d0–d2), coffee_preparation(d0,d1), nut_assembly(d0), mug_cleanup(d0,d1), pick_place(d0), square(d0–d2), stack(d0,d1), stack_three(d0,d1), threading(d0–d2), three_piece_assembly(d0–d2). robot 변형은 square/threading d0·d1 × {panda, sawyer, iiwa, ur5e}. large_interpolation 6개.
  - https://github.com/NVlabs/mimicgen/blob/main/mimicgen/__init__.py
- 규모: 소스 120개, core 약 26k개, object 2k개, robot 약 16k개, interpolation 약 6k개, 전체 약 48k개. HF 저장소는 149 GB.
  - https://huggingface.co/datasets/amandlek/mimicgen_datasets
- 의존성: robosuite 커밋 `b9d8d3de…`(v1.4.1 브랜치도 가능), **v1.5 이상 미지원**(컨트롤러 규약 변경), robomimic 커밋 `d0b37cf…`, **MuJoCo 2.3.2 권장**(2.3.5는 렌더링 깨짐, 2.3.7은 Sawyer 동역학 변경, 3.x는 미검증), Python 3.8 권장, OS는 macOS/Linux.
  - https://mimicgen.github.io/docs/introduction/installation.html
- **Windows + Py3.12 문제**: mujoco 2.3.2 휠은 cp37~cp311까지만 있음 (cp312 없음).
  - https://pypi.org/pypi/mujoco/2.3.2/json
  - 결과적으로 Py3.10 또는 3.11 conda 환경을 따로 두어야 하고, Windows에서 robosuite 1.4.1에도 EGL 우회가 필요할 것으로 예상됨 ⚠️.
- 라이선스: 코드는 NVIDIA Source Code License(비상업), 데이터는 CC-BY 4.0.
- 활용 아이디어: MimicGen의 객체 중심 서브태스크 변환은 자체 삽입 환경에서 **여유·초기분포를 바꾼 시연을 대량 생성**하는 데 쓸 수 있음. ThreePieceAssembly/Threading 환경 클래스를 robosuite 1.5로 옮기는 것은 MJCF와 환경 코드만 이식하면 가능해 보이지만 확인하지 않음 ❓.

### 3.4 Isaac Lab Factory / Forge / AutoMate, IndustReal
- 환경 ID: `Isaac-Factory-{PegInsert,GearMesh,NutThread}-Direct-v0`, `Isaac-Forge-*`(힘 센싱, 과도한 힘 패널티, 동역학 무작위화, 성공 예측), `Isaac-AutoMate-{Assembly,Disassembly}-Direct-v0`(100종 플러그). AutoMate는 CUDA가 필요함.
  - https://isaac-sim.github.io/IsaacLab/v2.2.0/source/overview/environments
- Isaac Lab은 Windows 11 x64 공식 지원, Isaac Sim 5.x는 Python 3.11 필요, RAM 32 GB / VRAM 16 GB 권장.
  - https://isaac-sim.github.io/IsaacLab/v2.3.0/source/setup/installation/index.html
- IndustReal은 Isaac Gym 기반이라 지원이 종료됨. 저장소 경로는 확인하지 못함 (github.com/NVlabs/industreal → 404) ❓.
- 이 프로젝트에서의 위치: Forge는 힘 기반 안전(과도한 힘 패널티)과 성공 예측 측면에서 개념적으로 가장 가까운 선행 연구임. 다만 MuJoCo 단일 엔진 원칙과 맞지 않으므로 **관련 연구·비교 참고용**으로만 둠.

### 3.5 ManiSkill3
- PegInsertionSide-v1: 여유 3 mm, 0.015 m 이내 삽입이면 성공, 100 스텝, 시연 있음. PlugCharger-v1: 시연 있음. AssemblingKits-v1: 시연 없음. 힘 센싱 언급은 없음.
  - https://maniskill.readthedocs.io/en/latest/tasks/table_top_gripper/index.html
- Windows는 CPU 시뮬과 렌더링만 지원하고 GPU 시뮬은 미지원.
  - https://maniskill.readthedocs.io/en/latest/user_guide/getting_started/installation.html

### 3.6 Meta-World
- 50과제, Python 3.11–3.13, Linux/macOS 테스트. Windows는 공식 미지원.
  - https://github.com/Farama-Foundation/Metaworld
- assembly·peg-insert-side 과제의 세부 정의(Sawyer, 성공 기준)는 이번에 확인하지 못함 ❓. 조립 정밀도가 낮아 주 평가 과제로는 부적합하다고 판단함.

### 3.7 실로봇 F/T·실패 데이터셋 (오프라인 검증용)
- **REASSEMBLE**: FR3, 손목 AIDIN AFT200-D80-C, 이벤트 카메라, 마이크, 다시점 RGB. 4,551개 중 4,035개 성공. Cartesian 임피던스 제어, omega.6 햅틱 원격조작. 시연별 HDF5. TU Wien 저장소(Zenodo/researchdata) v1.0.0 (2025-04-25).
  - https://arxiv.org/html/2502.05086v2
  - https://researchdata.tuwien.ac.at/records/0ewrv-8cb44
  - https://tuwien-asl.github.io/REASSEMBLE_page/
- **REBOOT**: 실로봇이고 **F/T 없음**. 실패 유형과 복구 라벨이 가장 풍부함. 데이터는 HF `REBOOT26`, 코드는 github.com/anon-robo-account/REBOOT.
  - https://arxiv.org/html/2609.22591v1
- **FMB**: `eef_force` / `eef_torque` 필드 있음 (단위·좌표계 미기재), 356.63 GiB.
  - https://www.tensorflow.org/datasets/catalog/fmb
  - https://arxiv.org/abs/2401.08553
- **PRISM**: F/T와 촉각 포함, 25과제 이상, 5,000개 이상. 로봇과 실패 데이터 여부는 확인하지 못함 ❓.
  - https://arxiv.org/abs/2608.17962
- 이 데이터셋들은 sim 정책의 학습·평가 환경으로는 쓸 수 없음. **실패 탐지기의 F/T 특징 설계를 검증하고 sim과 실제의 F/T 분포를 비교**하는 용도에 한정됨.

### 3.8 NIST ATB / LABIT
- NIST ATB1–4: CAD·STL과 벤치마크 템플릿 제공. 시뮬레이션 모델은 없음.
  - https://www.nist.gov/el/intelligent-systems-division-73500/robotic-grasping-and-manipulation-assembly/assembly
- LABIT (arXiv 2610.16398, 2026-10): MuJoCo, convex decomposition, 0.5 ms timestep, F/T 2 kHz, 59 프리미티브, 성공·실패 데이터 공개. 로봇 기종과 코드 저장소·라이선스는 명시되어 있지 않음.
  - https://arxiv.org/html/2610.16398v1
  - https://irp-hka.github.io/robotic-assembly-benchmark/
  - 공개된 지 2주 남짓이라 **자산을 실제로 받을 수 있는지 확인이 필요함** ❓.

### 3.9 기타 (2025–2026 방법 논문, 벤치마크는 아님)
- FILIC (arXiv 2509.17053): MuJoCo 삽입, 관절 토크로 힘을 추정. 코드는 github.com/OpenGHz/mujoco-wrench-estimator. 이 프로젝트의 **"추정 힘" 조건 구현에 참고**할 만함 (내용 미검증 ⚠️).
- Vision-Force ACT: MuJoCo 양팔 peg-in-hole, 양 손목 6축 F/T. 코드 공개 여부는 확인하지 못함 ❓.
- MuJoCo Playground: ALOHA peg insertion 데모가 있으나 MJX/JAX 기반임. Windows에서 JAX GPU를 쓸 수 있는지는 확인하지 못함 ❓.
  - https://playground.mujoco.org/
- MuJoCo Menagerie: Panda, FR3, UR5e, iiwa14 모델 제공 (Apache-2.0 / BSD-3). 삽입 환경은 없음.
  - https://github.com/google-deepmind/mujoco_menagerie

### 3.10 자체 최소 MuJoCo 삽입 환경
- 구성: robosuite 1.5 환경 서브클래스(권장) 또는 Menagerie Panda + 자체 OSC. MJCF 손목 site에 `<force>`/`<torque>` 센서를 둠. peg/hole 여유는 0.1–2 mm로 파라미터화하고, 사각·원형·키 형상을 지원함.
- 실패 주입: 초기 자세 오차, 파지 미끄러짐, 마찰·강성 무작위화, 외란 힘. 복구 라벨(후퇴 후 재정렬)도 넣음.
- "추정 힘" 조건: `qfrc_actuator`와 역동역학의 잔차로 외력을 추정하는 momentum observer를 둠. 이렇게 하면 측정 F/T와 같은 환경에서 비교할 수 있음.
- 장점은 개발과 평가가 같은 엔진이라는 점, Py3.12 Windows와 Ubuntu에서 그대로 돈다는 점, 정밀 접촉 파라미터를 통제할 수 있다는 점. 단점은 외부 비교 기준이 없다는 점이고, robomimic Square·ToolHang으로 이를 보완함.
- 주의: MuJoCo의 soft contact는 매우 작은 여유에서 관통하거나 jamming을 과소평가할 수 있음. `timestep`, `impratio`, `cone=elliptic`, `noslip`, 메시 convex 분해 설정을 검증해야 함.

---

## 4. 추천

### (1) 첫 개발 과제: robosuite 1.5.x `NutAssemblySquare` (robomimic Square PH/MH, v1.5.1 데이터셋)
- Windows + Py3.12 + mujoco 3.3.x 조합이 그대로 동작하고, BC-RNN/Diffusion 기준 방법을 재현할 수 있어 파이프라인 검증에 적합함.
- 손목 F/T observable(`ee_force`/`ee_torque`, 바이어스 제거 포함)을 추가하고, 시연을 행동 재생으로 다시 추출해 "No F/T / 측정 F/T / 추정 힘" 세 가지 입력을 만듦.
- CBF/CLF 필터 인터페이스(OSC 명령 위에 QP 필터)를 이 단계에서 먼저 구현함.
- MH의 worse 시연을 "준실패" 분포로 활용할 수 있음. 실제 실패 데이터는 아님.

### (2) 주 평가 과제: robosuite 1.5 기반 자체 정밀 peg-in-hole 환경 (같은 엔진·컨트롤러)
- 여유를 sweep하고(예: 2 → 1 → 0.5 → 0.2 mm), 형상을 바꾸고, 실패를 주입하고, 복구 시연과 라벨을 함께 생성함.
- 시연 생성은 스크립트와 원격조작 소스를 받아 MimicGen 방식으로 증강함. MimicGen 코드는 v1.4 전용이므로 알고리즘만 가져오거나, Py3.10/3.11 별도 환경에서 실행함.
- 보조 외부 비교 과제로 **ToolHang(PH)** 를 둠. 가능하면 MimicGen **ThreePieceAssembly / Threading** 을 Py3.11 + robosuite 1.4.1 별도 환경에서 함께 평가함 (같은 MuJoCo 계열이지만 버전이 다름).
- 지표: 성공률, 최대·적분 접촉력, 안전 제약 위반률, 실패 탐지 지연과 정밀도·재현율, 복구 성공률.

### (3) 후속 가구·양팔 과제
- 양팔: robosuite **TwoArmPegInHole** (같은 스택, 비용이 가장 낮음).
- 가구·장기 과제: (a) **LABIT** (MuJoCo, F/T, 다단계 조립). 자산을 확보할 수 있으면 1순위. (b) FurnitureBench `one_leg` 를 MuJoCo로 옮김. 메시(3D 프린팅용 모델)는 공개되어 있으므로 MJCF로 만들고 Panda와 10 Hz Δpose 규약을 맞춤. FurnitureSim 원본은 Ubuntu에서 참고 평가용으로만 씀.
- 실로봇 오프라인 검증: REASSEMBLE(F/T와 실패)로 실패 탐지기를 검증하고, REBOOT(실패 유형·복구 라벨)로 실패 분류 체계를 설계함.

---

## 5. FurnitureBench 데이터를 MuJoCo에서 쓸 때의 구체적 호환성 문제

| 항목 | FurnitureBench | MuJoCo/robosuite 측 | 문제·조치 |
|---|---|---|---|
| 로봇 모델 | 실제 Franka Panda (Polymetis, 실제 마찰·감속기 동역학) | Menagerie Panda / robosuite Panda MJCF | 링크 관성, 관절 감쇠·마찰, 그리퍼(Franka 핸드 vs robosuite PandaGripper)의 손가락 형상과 폭 범위가 다름. TCP 오프셋을 다시 맞춰야 함 |
| 관측 의미 | `ee_pos/ee_quat`(로봇 베이스 기준), `ee_pos_vel`, `ee_ori_vel`, `gripper_width`, `joint_torques`, 224×224 wrist/front 이미지 | robosuite `robot0_eef_pos/quat`(월드 기준), `gripper_qpos`(손가락 2개의 관절 위치) | 기준 좌표계가 베이스냐 월드냐, 쿼터니언 순서(robosuite는 xyzw, 다른 쪽은 확인 필요 ❓), 그리퍼 폭과 qpos 변환, 카메라 내외부 파라미터와 시점 차이 (이미지 정책은 사실상 옮길 수 없음) |
| 행동 의미 | 8D: Δpos(m, ±10 cm 클리핑) + Δquat + gripper, [-1,1] | robosuite OSC_POSE: 6D Δpos·Δaxis-angle(스케일 0.05 m / 0.5 rad 등) + gripper | 쿼터니언을 axis-angle로 변환하고 스케일·클리핑을 다시 맞춰야 함. delta의 기준 프레임(베이스 vs EE)과 절대·상대 의미, 그리퍼 명령의 부호와 연속·이진 여부 확인 필요 |
| 좌표계 | 로봇 베이스 원점, AprilTag 기준의 테이블 좌표 | MJCF 월드 원점, 테이블 높이가 다름 | 베이스→월드 변환, 테이블·부품 초기 포즈를 다시 매핑해야 함 |
| 제어 주기 | 정책 10 Hz, OSC 약 333 Hz 계산 / 1 kHz 출력 | robosuite 기본 control_freq 20 Hz, 시뮬 500 Hz (timestep 0.002) | control_freq=10으로 맞춤. 저수준 주기·지연이 다르므로 같은 Δ명령에서도 궤적이 다름 |
| 저수준 제어기 | 커스텀 PyTorch OSC (게인·널스페이스 구현은 코드 확인 필요 ❓), 실제 토크 제어 | robosuite OSC (kp=150 기본, 임계감쇠) | 게인, 감쇠, 널스페이스, 토크 한계가 달라 같은 행동이 다른 접촉력을 냄. 행동 재생 시 성공이 보장되지 않음 |
| 기하 | 3D 프린팅 가구 메시, FurnitureSim은 SDF 접촉 | MuJoCo는 convex 접촉 (SDF 플러그인은 3.x에 있음) | 나사산·홈 등 비볼록 형상을 convex 분해해야 함. 정밀 여유가 사라지거나 jamming이 과도하게 생길 수 있음. 나사 체결(회전 삽입)은 특히 어려움 |
| 물성 | 실제 PLA 마찰, 테이블 고정 방식 | MuJoCo soft contact (solref/solimp) | 마찰계수·접촉 강성을 다시 식별해야 함 |
| 성공 판정 | AprilTag 상대 포즈 (cos > 0.96, 축별 < 7 mm), 사람이 단계를 판정 | 시뮬레이션 정답 포즈 | 임계값은 그대로 쓸 수 있음. 다만 사람 판정과 태그 노이즈가 없으므로 sim 판정이 더 엄격하거나 관대할 수 있음 |
| F/T | 없음 (joint_torques만 있음) | sim F/T 센서 | 실제 데이터로 F/T 조건을 만들 수 없음. joint_torques로 외력을 추정하려면 Panda 동역학 모델과 마찰 보상이 필요하고 오차가 큼 |
| 실패·복구 | 성공 시연만 있음 | — | 실패 탐지·복구 학습 데이터로는 쓸 수 없음 |
| 용량·형식 | .pkl, 무작위성 수준별 223–499 GB | HDF5 (robomimic) | 변환 스크립트가 필요하고 디스크 부담이 큼 |

**결론**: FurnitureBench 데이터를 MuJoCo 정책 학습에 그대로 쓰는 것은 권장하지 않음. 쓸 수 있는 부분은 **가구 형상·과제 정의·성공 판정 규약**을 가져와 MuJoCo에서 시연을 다시 생성하는 것 정도임.

---

## 6. 확인하지 못한 사항
- FurnitureBench 데이터셋 자체의 라이선스, 쿼터니언 순서, 저수준 OSC 게인.
- robomimic sim 데이터셋 HDF5의 정확한 obs 키 목록 (F/T가 없다는 것은 문서로 직접 확인하지 못했고 추론임). MG 데이터셋에 실패 궤적이 포함되는지.
- MimicGen 환경을 MuJoCo 3.x / robosuite 1.5에서 쓸 수 있는지 (공식 문서상 미검증·미지원).
- robosuite 1.5.2가 Windows + Py3.12에서 실제로 설치·동작하는지 (설치 금지 지침에 따라 실행하지 않음). 문서의 우회 절차가 1.5에도 필요한지.
- AutoMate가 Windows에서 동작하는지. IndustReal 저장소 위치.
- Meta-World assembly 과제의 세부 정의. ManiSkill 과제의 F/T 지원 여부.
- REASSEMBLE F/T 샘플링 주파수와 데이터셋 총용량. FMB F/T의 단위·좌표계. PRISM의 로봇 기종과 실패 데이터 여부. REBOOT의 라이선스 불일치.
- LABIT 코드와 MJCF 자산의 실제 공개 여부, 라이선스, 로봇 기종.
- FILIC 및 Vision-Force ACT 코드의 품질과 재현성.
