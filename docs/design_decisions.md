# 설계 결정 (2026-10-27 기준)

조사 원문: [benchmark_survey.md](benchmark_survey.md), [literature_survey.md](literature_survey.md) (조사 기준일 2026-10-27, 서브에이전트 조사 — 미검증 항목은 각 문서에 표시).

## 1. 벤치마크 선정

| 역할 | 결정 | 근거 / 상태 |
|---|---|---|
| 개발용 작업 | **CASIL-PegInsert-Dev** (자체 MuJoCo, 3축 갠트리 + 정사각 펙, 틈새 0.6 mm) | Windows 네이티브에서 즉시 실행·검증됨. 힘 정보 4조건(없음/측정/추정/정답)을 같은 물리에서 정보 접근만 바꿔 비교 가능. **공식 벤치마크 아님.** 매니퓰레이터가 아니므로(회전·관절 토크 없음) 결과 일반화 불가 |
| 주 평가 작업 | (미구현) 7-DoF 매니퓰레이터(MuJoCo, 예: Menagerie Panda) 펙 삽입 — 동일 MuJoCo, 관절 토크 기반 추정기 포함 | 조사 결과 robosuite 1.5.x 는 Windows 공식 지원이 아니고(우회 절차만 있음) 실행 검증 전. robosuite `NutAssemblySquare`+robomimic Square 는 외부 비교용 후보로 유지 |
| 후속 | 가구/양팔: LABIT(2026-10, MuJoCo, sim F/T) 우선 검토, FurnitureBench one_leg 형상 이식은 대안 | FurnitureBench 는 Isaac Gym Preview 4 + Ubuntu20/Py3.8 전용, 데이터에 F/T 없음 → Windows 개발 경로에 부적합 |

FurnitureBench 데이터는 현재 사용하지 않는다 (호환성 문제 목록은 benchmark_survey.md).

## 2. 정책 구조 × 학습 알고리즘 (두 축 분리)

| 순서 | 정책 구조 | 학습 알고리즘 | 상태 |
|---|---|---|---|
| 1 디버그 기준 | MLP | BC | **실행됨** (EXP-001..004) |
| 2 강한 IL 기준 | Diffusion (CNN-UNet, low-dim) | BC | 미구현 — 공식 코드는 Linux 전제, 모델 코드 이식 예정 |
| 3 offline RL | MLP | IQL | 미구현 — 데이터에 reward·next obs·terminal/timeout 구분 저장 완료 (실패 궤적 33개 포함) |
| 4 online/residual | MLP base + residual | PPO (ResiP 방식) | 미구현 — 별도 트랙(환경 상호작용 수 별도 보고) |
| 5 최신 경쟁 | force-aware DP (FoAR 식 게이팅) | BC | 미구현 — 아이디어 이식(정확 재현 아님) |

## 3. 힘 정보 접근 권한 (개발 환경)

| 조건 | 정책 입력 | 실행 시 출처 | 비고 |
|---|---|---|---|
| none | 힘 없음 (고유수용 + setpoint lead + 노이즈 구멍 추정) | — | 접촉 물리는 동일. setpoint lead 는 임피던스 힘의 간접 정보를 포함함(명시) |
| measured_ft | 손목 F/T 3축 힘 | 펙 상단 site 센서, 무게 보정, 노이즈 0.2 N, bias ~N(0,0.3 N), LPF α=0.5 | 관성 미보정. 손목 wrench ≠ 물체 간 접촉력 |
| estimated_ft | 운동량 관측기 출력 | 모터 힘(이득 오차 ±3 %, 노이즈 0.3 N) + 관절 속도, 1 kHz | 학습 없음(해석적). 학습 추정기는 미구현 |
| privileged_oracle | 정답 접촉력 | mj_contactForce 합 | 참고 상한 전용 |

보정 제어기는 아직 없음 → controller_force_input = not_applicable. 평가기는 정답 접촉력을 사용하지만 `priv_*` 키는 정책 입력 생성(`build_obs`)에서 읽지 않는다.

## 4. 행동 공간과 CBF 유도 (구현: `casil/control/filters.py`, 결과: `experiments/notes/G3-safety-filter.md`)

구현된 형태: 축별 h_i^± = F_lim ∓ F_i, 막힘 모델 F_{k+1} = F_k − Kp Δx_d, 이산 조건 h_{k+1} ≥ (1−γ)h_k ⇒ Δ 의 축별 상·하한 → QP 해 = clip.
F_k 출처: 측정 F/T(EXP-012/013) 또는 임피던스 모델 −Kp·lead(EXP-014). 결과적으로 이 작업의 30 N 위반(구멍 진입 순간의 횡 충격)은 이 모델 밖이었다.
아래는 최초 설계 메모(유지).

- 행동: 직교 setpoint 증분 Δx_d ∈ [−4, 4] mm/step (20 Hz), 하위 PD 임피던스 1 kHz, Kp = 800 N/m, Kd = 60 Ns/m.
- 준정적 접촉에서 F ≈ Kp (x − x_d) (구속 방향). 따라서 힘 제약 h = F_max − Kp·|x_d − x| 는 **setpoint lead 만으로 계산 가능한 모델 기반 상한**이고,
  이산 CBF 조건 h_{k+1} ≥ (1−γ) h_k 는 Δx_d 에 대한 선형 부등식이 된다. 이는 측정 힘이 아니라 임피던스 모델 가정에 의존하므로 'geometric/model-based' 로 분류하고,
  충격·마찰·관성 항에 의한 위반은 실험으로 따로 측정해야 한다 (보장으로 주장하지 않음).
