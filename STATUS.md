# 상태 문서 (2026-10-27 기준)

## 실행 환경 (이 세션에서 확인)
- Windows 11 Pro 10.0.26300, Ryzen 9 5950X (16C/32T), RAM 64 GB, RTX 3090 24 GB, 드라이버 610.74
- Python 3.12.10 (venv `.venv`), torch 2.11.0+cu128 (CUDA 사용 가능), mujoco 3.17.0 — 전체 버전 `requirements.lock.txt`
- 디스크 C: 여유 약 263 GB. 데이터·결과는 저장소 내부 상대경로(`data/`, `runs/`)
- **git, gh 미설치** → Git 저장소 아님, GitHub 인증·원격 없음. 모든 run 은 `git_commit=null`, `reproducible_from_commit=false`, 코드 상태는 `code_fingerprint`(소스 sha256)로만 식별
- WSL Ubuntu-22.04 가 설치돼 있으나(Stopped) 사용하지 않음 — 모든 학습은 Windows 네이티브. 별도 Ubuntu 실행 머신은 확인되지 않음
- 기존 폴더 `../nlc_kinematic` 은 무관한 차량 NLC 프로젝트 — 변경·등록하지 않음

## 완료 (실제 실행·로그 존재)
| 항목 | 근거 |
|---|---|
| 벤치마크·문헌 조사 | `docs/benchmark_survey.md`, `docs/literature_survey.md`, 결정 `docs/design_decisions.md` |
| 개발 환경 구현·검증 (센서 부호·무게보정·추정기·성공 판정·렌더링) | `runs/check_env/check_env.json` (legacy 등록) |
| 시연 400개 생성 (생성 데이터, 전문가 성공 91.8 %) + 재실행 일치 검증 | `data/peg_dev_v1/data_manifest.json`, `data_validation.json`, `episodes.csv` |
| BC-MLP × F/T 4조건 × seed 3 학습 + test 100 ep 평가 | `runs/EXP-001..004/`, `EXPERIMENTS.csv` |
| 전문가 참조 평가 | `runs/EXP-000/` |
| 학습 중단(`--stop_after`) → 실패한 재개 시도 → 재개 완료 (같은 run_id, segment 3개) | `runs/DEV-SMOKE/` |
| 실험 관리 체계 (manifest·집계·검증·HTML/그래프·미팅 요약) + synthetic 검증 16/16 | `casil/expman/`, `tests/test_expman.py`, `reports/` |
| 실패 영상 closed-loop 재실행 (CSV 와 결과 일치 9/9) | `runs/*/…/videos/index.json` |
| setpoint_lead 제거 ablation: EXP-005/006 × seed 3 학습 + test | `runs/EXP-005,006/`, `experiments/notes/G2-lead-ablation.md` |
| 보정 제어기(lead 제한·이산 CBF·접촉 중 횡 속도 제한) 7설정 × EXP-002 의 3 run, test 평가 | `runs/EXP-010..016/`, `experiments/notes/G3-safety-filter.md` |
| 임피던스 동역학 기반 횡 속도 이산 CBF (정확 투영) 3설정 × 3 run + 단위 검증 | `runs/EXP-017..019/`, `tests/test_filters.py` |
| 마찰 인지(μ_min·F_z,meas 유효 lead) 속도 CBF 3설정 × 3 run + 접촉 중 예측 오차 검증 | `runs/EXP-020..022/`, 그룹 G3b |
| 적응형 μ 추정 속도 CBF 3설정 × 3 run **val 점검만** (사전 고정 진입 조건 실패 → test 미실행) | `runs/EXP-023..025/` (evals/*__val__*), G3 노트 |
| 적응형 μ 개정 1(구멍에서 26 mm 이상에서만 갱신) val 통과 → test, 단 μ̂ 갱신 0회로 EXP-020..022 와 900/900 동일 | `runs/EXP-026..028/`, `scripts/check_adaptive_gate.py` |

## 실제 결과 요약 (해석은 `experiments/notes/G1-ft-access-bc-mlp.md`, 가설 표기)
- G1: F/T 정보 조건 간 안전 성공률 차이(+0.027 ~ +0.037 vs none)는 paired CI 가 0 을 포함 → **미확인**. 30 N 위반 에피소드 8.7–10.7 %.
- G2: setpoint_lead 제거 시 안전 성공률 하락 (none −0.143, measured −0.080, CI 0 제외), lead 없을 때 측정 F/T 가 +0.090 회복.
- G3: 준정적 힘 모델의 lead 제한·CBF 는 위반을 유의하게 줄이지 못함(25 N 설정은 개입 0 %). 위반은 구멍 진입 순간의 횡 충격 spike 로 모델 밖. 접촉 중 횡 속도 제한(1 mm/step)은 위반 0.087→0.053(미확인) 대신 성공 −0.050(확인).
- G3 속도 CBF: 위반 0.087→0.000(확인)이지만 성공 0.853→0.09–0.11. 자유운동 모델이 마찰을 무시해 정지마찰을 넘는 횡력을 막는 교착(보수성 과잉).
- G3b 마찰 인지 속도 CBF: 성공 0.29 / 0.50 / 0.59 (EXP-017..019 대비 +0.20 ~ +0.48, 확인), 위반 0.000 / 0.013 / 0.003 (재발 소폭, 기준 대비 여전히 감소 확인). 교착 해소는 μ<0.55 에피소드에 국한(성공 0.59–0.98 vs μ≥0.55 0.04–0.28) — μ_min 가정의 보수성.
- 적응형 μ 추정(EXP-023..025): val 에서 μ̂ 가 실제 μ 를 최대 1.6–2.4 배 초과(주원인: 구멍 가장자리 걸림을 마찰 정지로 오판) → test 진입 조건 실패, test 미실행.
- 개정 1(EXP-026..028): 진입 조건 통과했지만 정책의 접촉이 전부 구멍 추정 위치 3.8 mm 이내라 μ̂ 가 한 번도 갱신되지 않음 → 결과가 EXP-020..022 와 에피소드 단위로 동일. 걸림/마찰 구별 관측이 필요.
- 개정 2 후보(측정 F/T 횡 방향으로 구별): 전제 검증에서 AUC 0.35–0.65 로 구별 불가 → 구현·등록하지 않음 (`scripts/analyze_rim_vs_friction.py`).

## 방향 전환 (2026-10-28): 양팔 Piper 가구조립 → 이케아 챌린지(UTTER, Unitree G1)
- 설계 초안: `docs/bimanual_ikea_plan.md` (챌린지 규칙 원문 확인, 하드웨어 Piper ×2·RealSense·손목 F/T 없음)
- 트위스트온 다리 나사 모델 `casil/envs/twist_thread.py` + 단위 검증 `tests/test_twist_thread.py` 8/8 통과 (피치·조임·손상 매개변수는 실물 측정 전 임시값)
- Piper MJCF (mujoco_menagerie `agilex_piper`, MIT) — 사용자 허가 후 `third_party/agilex_piper` 에 내려받음 (90 파일, 34.6 MB, `_download_manifest.json`)
- 양팔 UTTER 개발 환경 v0 `casil/envs/bimanual_utter.py` + 검증 `tests/test_bimanual_env.py` 4/4 (파지·들기까지). 정책 인터페이스·나사 체결 시연은 아직 없음
- 도달성 분석 `scripts/reach_study.py`: 임시 배치에서는 '세운 다리를 위에서 잡고 돌리기'가 대부분 구멍에서 불가
- 배치 확정 `scripts/layout_search.py`: 간격 70 cm · 둘 다 정면 · 베이스 높이 **+35 cm** (탐색은 30 cm 를 골랐으나 조이기 시작 높이 TCP 0.42 m 가 30 cm 에서 도달 한계 0.40 m 밖이라 상향) → 환경 기본값 반영, 실기를 여기에 맞추기로 함 (사용자)
- **나사 모델 갱신 (2026-10-28, `tests/test_twist_thread.py` 13/13)**: 조임 판정 시 weld 잠금(놓아도 유지·과토크 손상·풀면 해제),
  동축 기울기 강성(횡 강성은 2e3 으로 낮춤 — 2e4 에서 손을 뗀 다리가 양적분 불안정으로 튐), 구멍 입구 45° 모따기 1.5 mm ⚠️(가정)
- **T1 을 T1a(넣기: 나사 맞물림까지) / T1b(물린 상태에서 조이기) / full(연결) 로 분리** `casil/tasks/t1_twist_leg.py`
  - 전문가 개선: 넣을 땐 가볍게 쥠(8 N, 모따기 자기정렬) · 조일 땐 최대로 쥠, 순응 하강(xy 고정 해제), 쪼기(peck) 탐색,
    '누른 채 반 바퀴' 탐침으로 맞물림 확인, 직전 쪼기 멈춘 높이 대비 하강으로 후보 판정(손 안 미끄러짐 상쇄)
  - **스크립트 전문가 기준선** (`scripts/eval_t1.py`, 개발에 쓰지 않은 seed 100000–100049, n=50, Wilson 95% CI, 결과 `results/t1/`):
    | 조건 | 성공 | 95% CI | 손상 | 비고 |
    |---|---|---|---|---|
    | T1a 넣기 (그리퍼 20 N) | 36/50 = 0.72 | [0.58, 0.83] | 0 | 맞물림 평균 7.0 s, 전문가 판단 정확 1.00, 실패 14 = 탐색 시간 초과 |
    | T1b 조이기 (10 N) | 0/50 | [0, 0.07] | 0 | 완전 체결까지 가지만 그리퍼가 0.25 N·m 에서 미끄러져 조임 판정(0.4) 미달 |
    | T1b 조이기 (20 N) | 50/50 | [0.93, 1.0] | 0 | 잠금 평균 13.0 s, 재파지 3 회 (T1b 는 초기 무작위성이 상판 위치뿐) |
    | full 연결 (20 N) | 26/50 = 0.52 | [0.39, 0.65] | 0 | 잠금 평균 19.3 s. 실패 = 넣기 실패 14 + 넣은 뒤 잠금 미달 10 |
  - **전문가 개선 (2026-10-28, 개발 세트 seed 0–47 에서만 진단·조정, 보류 50 개는 마지막에 1 회 측정)**:
    - 쪼기 탐색 때 이동 중엔 세게 쥐고(다리 진자 흔들림 제거) 천천히 옮기기, 누를 때만 가볍게 → dev 삽입 25/48 → 43/48 (오인지 0)
    - 조임 정지 기준 0.4 → 0.5 N·m (모델 잠금 기준과 같아 경계에서 멈추던 실패 제거). 탐색 시간 15→20 s 는 +1/48 뿐이라 미채택
    - dev full: 16/48 → 40/48
    | 보류 세트 (seed 100000–100049) | 이전 | 개선 후 | 95% CI (개선 후) |
    |---|---|---|---|
    | T1a 넣기 (20 N) | 36/50 | **44/50** | [0.76, 0.94] (맞물림 평균 4.2 s, 판단 정확 1.00) |
    | T1b 조이기 (20 N) | 50/50 | 50/50 | [0.93, 1.0] |
    | full 연결 (20 N) | 26/50 | **44/50** | [0.76, 0.94] (잠금 평균 17.5 s, 손상 0) |
    full 짝 비교(같은 50 초기조건): 실패→성공 21, 성공→실패 3 (부호 검정 p ≈ 3e-4). 남은 실패 6 = 모두 탐색 시간 초과.
    주의: 보류 세트는 개선 전 기준선 측정에 한 번 쓰였음(에피소드별 실패 내용은 보지 않음).
    남은 한계: 20 N 그리퍼로 전달되는 비틀림 토크 ≈ 0.40–0.44 N·m 가 조임 기준(0.4, 임시값)과 거의 같아 dev 에서 3/48 은 끝까지 넣고도 잠금 미달
  - 조건: 나사 피치·조임/손상 토크·모따기·그리퍼 힘·다리/상판 치수 일부는 실물 확인 전 임시값 → 수치는 이 가정 하의 시뮬레이션 결과
  - 영상: `videos/t1_full_seed100000.mp4` (성공 예). 보기: `scripts/view_t1.py --mode full --grip 20 --seed N --record | --live`
  - 해결한 것: 그리퍼 조임력·손가락 대칭 구속 강성·부품 접촉 강성, 서보 적분(접촉 중 고정), 엔코더 기반 xy 보정, 손목(joint6)만으로 회전·재파지, 나사 모델 동축 강성(물린 다리 기울기 < 3°)
  - 남은 문제: (1) 체결 후 손을 떼면 체결 반발로 일부 풀림(정지마찰 없음 — 외력형 강모 마찰은 다리 회전 관성이 작아 1 ms 에서 떨림 → weld equality 잠금 예정),
    (2) 조임 판정이 손상 전에 안 걸림(seed 3: 5 N·m 손상), (3) 구멍 추정 오차 ≥ ~0.7 mm 에서도 나선 탐색 실패 다수(seed 1·2·4·5), (4) 상판이 반동으로 2–4° 회전(다른 팔 지지 없음)
  - 결과 보기: `scripts/view_t1.py --seed N --record` → `videos/t1_seedN.mp4`, `--live` → MuJoCo 3D 뷰어
- 갠트리 개발 환경(CASIL-PegInsert-Dev)의 μ 추정 갈래는 종료

## Video-to-Robot 파이프라인 통합 (2026-10-28 지시서, Phase 0–1)
- Phase 0: 환경 `reports/environment_audit.md` (CPU 는 Ryzen 9 **5900X** — 위 5950X 표기 오류, WSL2 시작 불가: 가상화 꺼짐, git 없음).
  지정 파일 중 `양팔협응_latent_action_인수인계_261006.html`(Documents\카카오톡 받은 파일)만 존재 — 계획 문서이며 코드 없음.
  `Codex_BiCoord_End_to_End_Research_Prompt.md`, `bicoord_c1_v2_windows.zip` 은 이 PC 에서 찾지 못함 → Latent Action 모델 코드 없음.
  방법 비교(검증 출처 포함): `docs/video2robot_methods_verified.md`
- Phase 1 (exp001): EgoInfinity 공식 예제(손 복원 완료 클립) → 공식 4 로봇 리타게팅을 **Windows 네이티브로 실행 성공**
  (`experiments/exp001_public_reproduction/`). IK 수렴률 franka 0.94–1.00, g1 0.75–1.00 (실행마다 변동 — 시드 미고정).
  RGB→손 복원 단계는 MANO 등록·Linux(EGL) 필요로 미실행.
- Phase 3 (exp003): 같은 예제 클립의 손 궤적 → **Piper 양팔** 리타게팅 (`casil/retarget/piper.py`, `scripts/retarget_to_piper.py`,
  설정 `configs/retarget_piper.json`, 단위 검증 `tests/test_piper_retarget.py` 5/5). 위치 IK 양팔 63/63, 충돌 0,
  자세까지 성공 왼 0 % / 오 65 % (사람 왼손 자세가 Piper 손목 범위 밖), 동역학 재생 추종 오차 최대 27–33 mm.
  카메라→로봇 변환은 가정(중력 + 사람이 카메라를 마주 봄)이며 실제 외부 보정 아님. 물체·조립 지표 없음.
- Phase 2 (exp002): Windows 손 궤적 추출기(MediaPipe + MoGe-2, `casil/video/hand_extract.py`) — IKEA ASM Lack 사이드 테이블 영상 1 개(개발용)
  정답 22 프레임 대비 손목 2D 오차 중앙값 5.7/6.4 px, 3D 33 cm (MoGe 깊이 축척 −14 % 가 주원인, 축척 보정 미구현), 검출 86 %.
  추출 궤적 → Piper 리타게팅까지 끝까지 실행 (위치 IK 98.6/100 %), 그러나 자세 오차 120–135°·결측 구간 순간이동·충돌 프레임 존재 → 다음 수정 대상.
  설치: mediapipe 1.2.0, moge 3.0.0(MoGe-2 가중치 1.32 GB, MIT), torchvision 0.26, remotezip.
- Phase 4 (데이터셋): `datasets/processed/bimanual_v1.h5` (680 MB, Git 제외 대상) — 스키마 `casil/datasets/bimanual_h5.py`,
  기록기 `casil/datasets/recorder.py`, 생성 `scripts/build_dataset.py`, 설명 `datasets/processed/README.md`.
  52 에피소드·46,008 스텝: train = T1 sim 전문가 40(성공 36/실패 4) + IKEA 영상 리타게팅 1, val = sim 10(성공 7/실패 3) + EgoInfinity 예제 1.
  영상 유래 2 개는 success='unverified'(물체·조립 판정 없음) → BC 기본 로더에서 제외. test 는 사용자 촬영 영상 전용으로 비움.
  검증 오류 0 (경고 2: 영상 에피소드 object_pose 결측). `tests/test_dataset.py` 10/10 PASS
  (검증기가 고의 오류 4종 검출, train 통계만으로 정규화·val 재사용, chunk/이미지 형태, DataLoader 1 스텝 역전파).
  BC 샘플 train 33,452 / val 6,179 (성공 sim 만). T1 은 한 팔만 써서 관측 20 차원 중 10, 행동 14 중 6 차원만 변화 — 정책 학습 결과 아님.
- Phase 5 (exp004, `experiments/exp004_bc_t1/README.md`): 데이터셋 v2 `bimanual_v2_state.h5` (schema 1.1: 관측-행동 시간 정렬 개정 —
  v1 은 행동이 한 칸 늦게 기록됨, 손목 토크·추정 구멍·실제 서보 명령 추가, 222 에피소드, 오류 0).
  상태 기반 ChunkMLP + temporal ensembling, MuJoCo 롤아웃 물리 판정 held-out(seed 100000–100049):
  **35/50, 38/50** (학습 seed 0/1) vs 스크립트 전문가 44/50. 손상 0. 실패 대부분 삽입 단계. val(n=20) 18/20 은 낙관 편향.
  단위 검증 `tests/test_bc_t1.py` 4/4, 행동 재생 검증 4/4.
  BC 실패 진단(`diagnose_bc_t1.py`): 12/12 가 맞물림 전 그리퍼 완전 열기 → 다리 떨어뜨림. 개선안(이력 1.4 s / 손 최저 높이 기억)은
  val 100 seed 에서 80·79/100 으로 기준선 86/100 보다 낫지 않아 채택 안 함 (held-out 미실행).
- **환경 버그 수정 (2026-10-29)**: `T1Task.reset` 이 나머지 다리 3 개를 겹친 채 생성 → 리셋 직후 튕겨 날아가 상판에 부딪힘.
  y 방향 나란히 배치로 수정. 수정 후 재평가 held-out: 전문가 41/50 (이전 44), BC 34/50·36/50 (이전 35·38).
  이전 결과(T1 평가, 데이터셋 v1/v2, BC 학습 데이터)는 이 교란이 있는 조건에서 만들어짐.
- T2 필요성 (`results/t2_need/README.md`): 버그 수정 후 지지 없이 μ 0.1 에서도 17/20 성공 → 상판 누르기 불필요.
  구현한 누르기 팔은 오히려 1–3/20 으로 망침 (원인 미분석).
- 단계 조건부 정책 (exp004 README 2026-10-29 절): 데이터셋 v3(단계 라벨), val 100 에서 학습 seed 0: 92 vs 기준선 74,
  seed 1: 71 vs 86 — seed 편차가 커서 우위 미확인, held-out 미실행. 끼우기 실패는 줄고 잠금 전 놓기가 새 실패 유형.
  진단(`scripts/diagnose_release_t1.py`): 놓기 실패는 잠금 경계 0.1–0.6° 앞에서 멈춘 것. 놓기 시점은 전문가와 같은 손목 토크 ≈0.5 단서로
  정해지며 성공·실패 구별 불가 → 전문가 조임 종료 기준의 여유 부족이 원인 (전문가도 같은 실패 5/100). 임시 파라미터에 민감.
- 데이터셋 v4 (전문가 조임 후 6° 추가, dev 선택): val 100 기준선 88·91 vs 단계 조건부 71·83 → 단계 조건부 기각, 기준선 확정.
  held-out(프로토콜 고정 후 1 회) 기준선 37·41/50 vs v4 전문가 42/50 — 통계적 차이 없음. 남은 실패는 대부분 끼우기.
- 구멍 도달 범위 (`scripts/reach_holes.py`, results/reach/20261029-113459/README.md): 현재 기본 상판 위치(0.38, 0)에서는 먼 구멍 2 개에
  어떤 팔도 닿지 않음. 상판 중심 x ≈ 0.22 로 당기면 4 개 모두 같은 쪽 팔로만 닿음 → 구멍마다 담당 팔 고정, 건네주기는 도달 때문엔 불필요,
  번갈아 쥐고 조이기는 실제 구멍 위치에서 불가. T1 학습 위치(구멍을 중앙에)는 실제 구멍 위치와 다름.
  ※ 이 작업 중 기존 `scripts/reach_study.py`(10-27)를 실수로 덮어썼다가 대화 기록 원본으로 복원(컴파일 확인), 새 스크립트는 `reach_holes.py`.
- **T4 (구멍 4 개, 팔마다 2 개, 두 팔 동시)** `casil/tasks/t4_four_legs.py`, `results/t4/README.md`: 배치 검사로 팔 간격 70 → **74 cm**
  (70 cm 는 상판-받침대 겹침), 상판 중심 x 0.205. 다리 공급·실패 다리 치우기는 오라클. dev 48: 4 개 성공 9/48, 구멍별 잠김
  L 먼 43·가까운 30, R 먼 33·가까운 23 /48. 병목 = 베이스 옆 가까운 구멍 넣기(다리 끝 8–11 mm 계통 오차). T1 전문가에 `tilt_k` 옵션 추가(기본 0, 효과 없어 미사용),
  기존 T1 결과 재현 확인(seed 100000–100002 동일).
  가까운 구멍 개선: T1 전문가에 다리 끝 적응 보정 옵션 `tip_bias_k`(엔코더 추정 다리 끝 오차 평균만큼 탐색 중심 이동, 보정/원래 중심 번갈아, 기본 꺼짐) 추가.
  `--expert_kw '{"tip_bias_k":1.5,"tip_bias_after":6,"insert_time":25}'` 로 T4 dev 48: 4 개 성공 9 → **17/48** (Wilson 0.23–0.50),
  L 먼 36·가까운 36, R 먼 44·가까운 30, 손상 0. L 먼 구멍은 43 → 36 하락(미분석). 정착 대기·손목만 적분·기울기 선보정은 효과 없어 삭제.
  **다리 집어 세우기 기술** `casil/tasks/leg_pick.py` (`eval_t4.py --supply pick`): 눕힌 다리 윗끝을 잡아 5 N 으로 들어 중력 피벗 → 바닥 고정 정렬 지그
  (깔때기+스터드 주머니, 팔별 (0.06, ±0.50))에서 수직으로 세우고 쥔 길이를 엔코더로 측정(오차 ≤ 1.1 mm) → 직교 경로로 운반. 바닥 condim 6 + 구름 마찰(⚠️ 미측정).
  배치: 다리 줄 |y| 0.56(먼저)·0.46, 스터드 끝 x 0.55. 집기 단독 48/48, T4 dev 48: 집기 95/96, **4 개 성공 10/48** (오라클 17/48, Wilson 0.12–0.34),
  L 먼 34·가까운 37, R 먼 29·가까운 34, 손상 0, 상판 이동 ≤ 6 mm. 집은 다리의 손 안 기울기(≤ 1.2°)로 넣기가 오라클보다 약함. 넣기 실패 다리 치우기는 여전히 오라클.
  기본 모델(지그 없음)·오라클 경로는 재현 동일 확인.
  집은 다리 넣기 개선(저녁): 원인은 운반(높이 0.48 먼 지점 도달 한계 → 손 4° 기울며 다리가 패드 따라 4 mm 미끄러짐). 운반 0.44·ㄱ자 경로, 놓은 뒤 바깥쪽 후퇴,
  치우기 전 나사 해제+mj_forward(NaN 수정). R 먼 29 → 36/48 회복했으나 **4 개 성공 9/48** (보정 +1 mm 12/48, 오판 증가로 미채택) — 가까운 구멍이 병목.
  **카메라 추정 (2026-10-30)** `casil/perception/depth_parts.py`, `eval_t4.py --perception camera`: 장면의 RealSense 자리 깊이 영상 한 장(1280×720, 잡음 옵션)으로
  구멍 4 개(평면 적합 + '평면보다 깊은' 덩어리, 시선 방향은 가까운 가장자리+반폭)와 눕힌 다리(연결 성분 → 윗마루 띠 PCA, 끝 = 몸통 먼 끝 + stud_len)를
  추정. dev 12: 구멍 1.0 mm, 다리 끝 가로 0.7 mm·축 0.18° (잡음 2–3 mm 에서도 동일), 참값+잡음 가정보다 정확. T4 dev 48 (pick): **13/48** (잡음 가정 9/48,
  CI 겹침), L 먼 48·가까운 43, R 먼 46·**가까운 14**. 고정 치우침 실험: R 가까운 구멍은 구멍 추정이 −x 로 0.7 mm 만 치우쳐도 10 → 2/12 (L 은 무관)
  → 병목은 추정기가 아니라 가까운 구멍 넣기의 1 mm 민감도. 집기 직전 재촬영 없음, 추정 실패 0/48, `tests/test_depth_parts.py`, 기본 경로 재현 동일.
  **민감도 원인 분석 (2026-10-30, 코드 변경 없음, results/t4/README.md)**: 첫 누르기 때 끝은 두 팔 모두 구멍에서 ~8 mm (손 기울기 3 + 손 안 피벗 5);
  누르는 중 명령 추종 이득 y 0.5, x L 0.7 / **R 0.3** 이라 R 의 x 잔차가 안 고쳐짐. 비대칭 원인 = 두 팔 손목 시작각이 같아(−2.89) 손가락 축이 거울상이 아님
  (L 3°, R 147°) → R 만 다리 피벗에 −x 2 mm. R 손목을 거울상(−0.25)으로 두면 R 가까운 첫 오차 7.9 → 3.3 mm, −x 치우침에서 2/12 → 10/11 넣음
  (반대로 L 에 주면 L 이 나빠짐). 단 손목 범위 반감으로 먼 구멍 잠김이 무너져 진단일 뿐, 수정 후보 (a)~(c) 는 README 에.
  **수정 (a) 적용 (2026-10-30)** `T4Config.near_q6_start={"R": -0.25}` (가까운 구멍 넣기만 거울상 손목각, 조이기 재파지는 전 범위, 기본 {} 불변,
  `tests/test_t4_near_q6.py`): dev 48 카메라 추정 **13 → 30/48** (Wilson 0.48–0.75, CI 안 겹침), R 가까운 14 → 33 (남은 실패: 넣기 10, 조였으나 안 잠김 4,
  집기 1). 팔-다른 다리 접촉 4 → 7 에피소드. 기본값 seed 0–2 재현 동일.
  **held-out 확인 (2026-10-31, seed 100000–100047, 각 1 회)**: 수정 전 13/48 (0.17–0.41) → 수정 후 **32/48 (0.53–0.78)**, R 가까운 15 → 35, 먼 구멍 48/48 유지,
  손상 0, 짝 비교 부호 검정 p = 0.0002 (전만 성공 3 / 후만 22). 팔-다른 다리 접촉 3 → 3 (dev 의 증가는 시드 잡음). 현재 배치의 카메라 pick 권장값으로 채택
  (`--t4_kw '{"near_q6_start": {"R": -0.25}}'`, T4Config 기본값은 {} 유지). 남은 R 가까운 실패 13 (넣기 10, 조였으나 안 잠김 3).
  **남은 실패 원인 분석 (2026-10-31, results/t4/README.md)**: dev+held-out 28 건 중 27 = 손목 −0.25 에서 손 기울기 기반 끝 보정이 y 로 −10~−14 mm
  틀림(다리가 패드 면을 따라 피벗) → 넣기 실패 20 + 손이 축에서 13 mm 벗어난 채 조여 미끄러짐 4, 그리고 놓기 때 xy 누적 보정 `_corr` 감김으로 손이
  11 mm 튀어 잠긴 다리를 쳐 풀림 3. 첫 누르기 끝−구멍은 (−2.9, −3.4) ± (0.6, 1.3) mm 로 일정 (26 건 중 23).
  **수정 (가) 구현 (2026-10-31)**: `T4Config.near_search_prior={"R": [0.0029, 0.0034]}` + `near_tip_bias_max={"R": 0.005}` (가까운 구멍만, 탐색점을
  사전 오프셋 순으로, 보정 상한 5 mm; `ScriptedTwister._search_points`, `tests/test_t4_search_prior.py`, 기본 경로 회귀 동일). dev 48: 30 → **41/48**
  (Wilson 0.73–0.93), R 가까운 33 → 46/47, 짝 비교 p = 0.003. (나) `release_no_corr` 옵션도 구현했으나 dev 에서 (가) 대비 차이 없음(40/48) → 채택 안 함.
  held-out: 32 → **40/48** (0.70–0.91), R 가까운 35 → **48/48** (p = 0.0002), 그러나 L 가까운 44 → 40 → 전체 짝 비교 p = 0.096 (dev 와 합치면 p < 0.001).
  새 L 실패 5 시드는 모두 R 가까운이 즉시 들어가 R 조임(76–90 s)과 L 탐색(71–97 s)이 겹친 경우 → (가) 채택(R 병목 해결), 다음 병목 = R 조이기 중 L 가까운 넣기.
  **L 가까운 분석 + 수정 (다) (2026-10-31)**: 'R 조임이 상판을 움직인다' 가설은 기각(L 넣기 동안 실제 구멍−추정 구멍 변화 0). L 가까운은 첫 누르기 끝−구멍
  (−2.4, +7.9) mm 로 탐색 격자(±6 mm) 밖이라 보정 쪼기·탐침 운에 의존하는 경계 상태였음. `_search_points(prior)` 를 '격자 중심 = 사전값' 으로 바꾸고 L 사전값
  (dev 0–11 추적) 추가, R 사전값은 dev 전용 통계 (2.6, 3.2) 로 재정의: dev 30 → **45/48** (0.83–0.98, L 가까운 48/48), held-out 32 → **45/48** (0.83–0.98,
  (a) 대비 짝 비교 p = 0.002, 수정 전 13/48 대비 1/33). **채택** (`near_search_prior {"R": [0.0026, 0.0032], "L": [0.0024, -0.0079]}`). 남은 실패는
  '조였으나 안 잠김' (dev 1, held-out 3)·먼 구멍 넣기 1·집기 1. 손상 0.
  ※ 작업 중 기존 `scripts/train_bc.py`(갠트리 BC)를 실수로 덮어썼다가 대화 기록의 Write+Edit 재적용으로 복원(컴파일 확인). 새 스크립트는 `train_bc_t1.py`.
- **T4 기술 단위 BC 기준선 (exp005, 2026-10-31~11-01, `experiments/exp005_t4_skill_bc/README.md`)**: T4 의 '넣기+조이기+놓기' 구간만 학습 정책으로 교체
  (`T4Config.skill_policy`, `casil/policies/skill_bc.py`; 집기·운반·치우기·평가는 그대로, 기본값 {} = 전문가, seed 0–2 회귀 동일). 데이터셋
  `datasets/processed/t4_skill_v1.h5` (채택 설정 전문가, train seed 300000+ 192 ep · val 500000+ 24 ep, 팔 틱 기록 `casil/datasets/t4_skill.py`, 성공 구간 756).
  관측 23(자기 팔 비특권 + 추정 구멍 + 지그 측정값 + 팔/구멍 one-hot) × 이력 → 행동 7 × chunk 16, ChunkMLP L1. val 24 로 선택: temporal ensembling 은 해로움
  (이산 전이 뭉개짐 → 그리퍼 중간값), 열린 고리 8 스텝 + 그리퍼 3 값 양자화 + 이력 1.8 s (hist 10 stride 10) + 놓기 종료 15 mm. 프로토콜 고정 후
  held-out 1 회: **학습 seed 0 29/48 (0.46–0.73), seed 1 32/48 (0.53–0.78) vs 전문가 45/48** (짝 비교 p 0.0004 / 0.002), 손상 0. dev: 34/48 · 34/48 (seed 0·1).
  다리 하나 기준 85–95 % (먼 94–98, 가까운 83–92). 남은 실패 = L 가까운 탐색에서 '제자리/사전값 자리' 선택의 평균(다봉성) 7 + 잠그기 전 놓기 10–13.
  → 정책 구조 어블레이션(ACT·Diffusion Policy)의 동기. 실기 사양서 `docs/real_rig_setup.md`, 배치 그림 `reports/real_rig/`.
- **정책 구조 어블레이션 (exp005, 2026-11-01, `experiments/exp005_t4_skill_bc/README.md` §어블레이션, `ablation_protocol.json`)**: 같은 데이터·평가·실행 규약으로
  ChunkMLP(L1) vs ACT형(CVAE transformer, `casil/policies/skill_arch.py`) vs Diffusion Policy(1D UNet, DDPM 100 / DDIM). val 24 로 실행 방식 선택: ACT 는 앙상블(11)
  대신 8 스텝(17·23), Diffusion 은 DDIM 10(4·14) 대신 50(22·24). 규약 고정 후 held-out 1 회: **Diffusion 47·44/48 (전문가 45/48 과 짝 비교 p 0.63·1.0,
  MLP 29·32 대비 p <0.0001·0.0075)**, ACT 30·33/48 (MLP 와 같음, p 1.0; seed 1 은 dev 44 → held-out 33 으로 dev 과대평가 사례). 손상 0. Diffusion 은 MLP 의
  두 실패 유형(L 가까운 다봉 평균, 잠그기 전 놓기)이 사라졌고 남은 실패는 timeout(안 놓음·못 잠금) 1·4 건. 부작용: 다른 다리 접촉 에피소드 11·15 (전문가 4),
  상판 이동 최대 8.4 mm (전문가 2.6) → 안전층 축 항목. 영상 `videos/t4_skillbc_diff_s1_ddim50_seed0.mp4`, 그림 `reports/exp005_skill_bc/`.
- **입력 어블레이션 (exp005, 2026-11-01~02, `experiments/exp005_t4_skill_bc/README.md` §입력 어블레이션, `input_ablation_protocol.json`)**: 채택 Diffusion 에서
  손목 토크 추정(wrist_tau) / 지그 측정값(tip_off_x·y, grasp_off) / 둘 다를 빼고 (`skill_bc.py feat_keep_idx`, `train_skill_bc.py --drop_feats`, 단위 검증
  `tests/test_skill_input_ablation.py`) 같은 데이터·구조·학습·실행 규약으로 학습 6 개 → val 24 → dev 48 → held-out 48 (val 로 선택 없음). held-out: **토크 제거 46·47,
  지그 제거 46·42, 둘 다 제거 48·46 / 48 vs 기준 47·44, 전문가 45** — 모든 짝 비교 p ≥ 0.25, 세 조건 모두 기준·전문가와 구별되지 않음. 이 시뮬 분포에서는 토크도 지그
  측정도 held-out 성능에 필요 없음('토크 없이 조임 완료 못 잡음' 가설 미지지: 잠그기 전 놓기 1 건). 지그 제거 seed 1 만 dev 41·held-out 42 로 낮고 시리즈 전체의
  손상 3 건(val 1·dev 2, 모두 L 가까운 구멍에서 잠긴 뒤 과조임)이 이 모델 — seed 편차와 제거 효과를 2 seed 로 못 가름, 지그 열은 train 에서 거의 상수(0.1–0.4 mm)라
  실로봇 파지 편차에 대한 결론 아님. 채택 변경 없음(23 열 유지). 부작용(다른 다리 접촉 12–23, 상판 이동 ≤ 8.1 mm)은 기준과 같음 → 안전층 축. 그림
  `reports/exp005_skill_bc/input_ablation_train_20261101.png`·`input_ablation_rollout_20261102.png`, 영상 `videos/t4_skillbc_diff_notaujig_s0_seed0.mp4`.
- **안전층 — 손목 토크 CBF (exp005, 2026-11-02, `experiments/exp005_t4_skill_bc/README.md` §안전층, `safety_protocol.json`, `casil/control/skill_safety.py`,
  `tests/test_skill_safety.py`)**: 원안 §6 '추정 토크로 체결 토크 상한' 의 첫 구현. 손상 3 건(지그 제거 s1 val·dev) 추적 → 잠긴 다리를 꽉 쥔 채 손목을 계속 돌리다
  stick-slip 충격(한 스텝 4.4 N·m); 손 힘은 ≤ 14 N 으로 정상이라 **손 외력 CBF(15–25 N, 추정기 RMS 2.6 N 검증)는 전제가 약하고 val 0/24 로 제외**. 손목 토크 CBF
  (h = 1.2 − |τ6|, 속도 유지 서보 모델로 Δq6 clip, 비특권) 는 val 23/24 (기준 21, 손상 1 → 0), dev **s0 46→47 · s1 45→42 (p 0.375) · 지그 제거 s1 41(손상 2)→47 (p 0.031)**,
  held-out **47→46 · 44→45 · 42→43 (모두 p 1.0, 손상 0→0)**, 개입 1 % 스텝. 즉 held-out 비용 없음, 손상 감소 근거는 val·dev 의 3 건뿐(held-out 기준이 이미 0), 보장 아님
  (나사 최대 토크 여전히 max 2.75 < 4.0, 측정 손목 토크가 상한을 넘은 구간 2/573). **채택(실행기만, 사용자 결정)**: `eval_skill.ps1` 기본 `-TauCap 1.2`; 코드 기본값·
  전문가 기준선·이전 결과는 미변경 (이전 정책 결과는 모두 필터 없음, 재현 `-TauCap 0`). 실측 파라미터로 바뀌면 τ_cap 재선택. 그림 `reports/exp005_skill_bc/safety_20261102.png`.
- **안전층 2 — 접근 속도 CBF 진단 (exp005, 2026-11-02, `approach_speed_diagnosis.json`)**: 궤적 재실행 기록 도구(`t4_traj_record.py`, 원 결과와 동일 재현)·3D 궤적 그림
  (`t4_traj_3d.py`, `reports/exp005_skill_bc/traj3d_*_seed12_20261102.png`) 추가. 삽입 축력 max 97 N (기준 150) 이고, 다른 다리 접촉 14 사건은 모두 스크립트 운반·놓은 뒤 대기
  중 손가락 스침(정책 구간 0, 1–2 N) → **정책에 거는 접근 속도 CBF 는 대상 없음, 구현·평가 안 함**. 실기 삽입 충격은 실측 뒤 재검토, 운반 경로 여유는 스크립트 개선 항목.
  ※ 평가 6 개 동시 실행 시 워커 72 개 × OpenBLAS 24 스레드로 메모리 할당 실패 → 워커 사망·Pool 정지(약 4 시간 손실). `analysis_scripts/eval_skill.ps1` 에
  OPENBLAS/OMP/MKL 스레드 1 고정, 3 개 동시 실행으로 재실행.

## 단일 Piper 실기 준비 (exp006, 2026-11-02 지시문 — A–E 완료, 최종 정리 `experiments/exp006_single_piper_real/FINAL_SUMMARY.md`)
- 2026-11-03 정정: 제품 = FLISAT·MAMMUT 어린이 의자(사용자 치수 그림), 손목 D435 확정(고정 카메라 선택), PC 직접 제어 가능. 의자 재탐색: 뒤집기 0/1512
  (J5 ±70° 한계), 세움·기울임 0–45° 가능(0.30–0.95 m). 다리 0.24 m 면 손목 D435 최소 거리 0.3 m 때문에 구멍 깊이 측정 불가 → 고정 카메라 권장.
- E (평가 기록, 2026-11-03): `casil/single_arm/{eval_record,eval_convert,torque_timeline}.py`, 실기 시험지 양식, `tests/test_eval_record.py` 통과.
  기존 결과 190 기록 변환(`results/eval_records/exp006_e_20261103/`, 원 summary 와 일치). 시뮬 토크 시간축(dev seed 12): 개입 0.85 %,
  나사 토크 진단 최대 0.47 N·m, 예측 손목 토크가 관측의 중앙 4.7 배 (측정 시점 차이 — CBF 보수적).
- D (배포, 2026-11-03): `deploy/` — 메시지 형식·실행 감독·dry-run 실행기·읽기 전용 SDK 백엔드·현장 도구·numpy 정책 런타임(torch 대비 1e-5)·
  Xavier 오프라인 묶음(`..\xavier_bundle_20261103b`, 휠 6 개 + sha256). `tests/test_deploy_runtime.py` 통과 (가짜 팔·루프백만, 명령 전송 코드 없음).
  PC 지연 재측정: 단일 팔 DDIM50 CPU 237 ms(p95 278). 스텝 감소 val 재검증(`ddim_steps_protocol.json`): DDIM30 23/24(후보, p95 167 ms),
  DDIM20 16/24(탈락), 기준 DDIM50 22/24 — 양팔 T4 모델 기준, held-out 미사용.
- C (영상→Piper→데이터, 2026-11-03): `casil/single_arm/{calib,video2piper,robot_plan,kin_expert,demo_dataset}.py`, 명령 `video_to_piper.py`·`expert_baseline.py`·
  `build_demo_dataset.py`, `tests/test_video2piper.py` 통과 (합성 정답: 회전각 오차 중앙 5.3° — 손 고쳐 잡기마다 누적, 진행 1.2 mm).
  전문가 기준선 20/20 (`results/single_arm_demo/`), 공개 Lack 예제는 미보정·라벨 없음으로 제외(품질 보고만). 데이터는 계획(운동학) — 접촉 검증·실영상 없음.
- B (촬영·기록 준비): `experiments/exp006_single_piper_real/capture_guide.md`, 테이크·라벨 양식, `casil/single_arm/{video_io,video_qc,splits}.py`
  + `tests/test_video_io_qc.py` 7/7 (임시 합성 영상만 — 사람 영상 아직 없음, 합성 결과는 시연 성과 아님).
- 조건: Piper 1 대, 베이스 = 작업면 높이, 손목 RealSense 1 대, UTTER·FLISAT·MAMMUT 다리 결합. 실기 명령 전송 없음, 사람 영상 없음.
- 감사·명세: `experiments/exp006_single_piper_real/README.md` (기록과 코드 대조, 재사용 범위), `spec/products.json`·`spec/rig_assumptions.json` (값마다 확인 상태·출처).
  ※ 위 43 행 "나사 체결 시연은 아직 없음" 은 이후 T1·T4 로 해소됨 (원문 보존).
- 도구: `casil/single_arm/reach.py` (새 파일) + `tests/test_single_arm_reach.py` 8/8, 탐색 `reach_sweep.py`, 배치 검사 `reach_check.py`.
- 가정 치수 탐색 (`results/single_arm_reach/`, 그림 `reports/exp006_single_arm/`): 상판을 뒤집어 위에서 끼우기는 모든 위치 불가.
  상판을 세우거나 15–45° 기울이면 구멍 수평 거리 0.45–1.0 m 에서 가능. 한 번 쥐고 회전 SDK J6 ±120° 면 240° (1 바퀴당 재파지 1), MJCF ±180° 면 360°.
  동축 파지 중 손목 카메라는 구멍 중심을 못 봄 (다리가 가림) → 구멍은 쥐기 전에 측정해야 함.

## 진행 중
없음 (실행 중인 프로세스 없음).

## 미실행 / 미구현
- 보정 제어기 중 CLF, NLF, Neural CBF — 미구현. 적응형 μ 속도 CBF 는 원안 val 실패, 개정 1 은 추정기 미작동 (걸림 판정 개정 미구현)
- CBF 값의 스텝별 시계열 CSV 저장 (에피소드 단위 cbf_h_norm_min·cbf_active_rate·ctrl_model_err_mean 만 기록)
- 실패 감지·복구 계층, 학습 기반 force estimator / local dynamics model, world model
- Diffusion Policy, BC-RNN, ACT, IQL, DPPO/ResiP 계열
- 매니퓰레이터(주 평가) 환경, robosuite 설치 검증, 외란 일반화 평가
- **GitHub 동기화**: git/gh 없음 → 미실행. 업로드 스크립트·주기 업로드 callback 미구현. 현재 가능한 것은 `scripts/package_inference.py` 로 추론/재개 zip + sha256 manifest 생성(로컬)
- **Ubuntu 실행·OS 간 일치 검사**: 미실행 (Ubuntu 머신 미확인). 같은 OS 내 재실행 일치만 확인됨
- MuJoCo 대화형 뷰어 실행 스크립트 (현재는 오프스크린 mp4 녹화만)

## 다음 단계에 필요한 사용자 결정
1. Git for Windows 설치와 GitHub 저장소(비공개) 지정·로그인 — 로그인은 사용자가 직접
2. Ubuntu 실행 머신(별도 PC / WSL 사용 여부)
