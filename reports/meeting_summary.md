# 미팅 요약 (자동 생성)

> 생성 2026-10-27T23:48:56+09:00 · 원본 로그에서 재생성 (`python -m casil.expman report`). 원인 해석은 가설로만 표기. 사람이 쓴 해석은 `experiments/notes/*.md` 참고.

## 1. 이번에 검증한 질문·비교군·통제 조건

**그룹 G1-ft-access-bc-mlp**
- EXP-000 (expert-reference): 데이터 생성에 쓴 스크립트 전문가(측정 F/T 사용)는 test 초기조건에서 얼마나 성공하는가? (학습 정책의 참조 상한 아님 — 같은 정보 조건의 참조점)
- EXP-001 (bc-mlp-noft): 힘 입력 없이(고유수용+구멍 추정 위치만) 별도 학습한 BC-MLP의 성공률·안전 성공률은?
- EXP-002 (bc-mlp-measured-ft): 가상 손목 F/T(노이즈·bias·LPF, 무게보정)를 입력으로 받는 BC-MLP는 No F/T 대비 개선되는가?
- EXP-003 (bc-mlp-estimated-ft): 모터 힘+엔코더 기반 운동량 관측기 추정력이 측정 F/T 를 대체할 수 있는가?
- EXP-004 (bc-mlp-oracle-force): 시뮬레이터 정답 접촉력(특권)을 입력으로 줄 때의 참고 상한은?
- 평가 조건 차이: {'dataset_id': ['None', 'peg_dev_v1']}
- 학습 예산 (experiment, grad_steps, env_interactions): [('EXP-000', 0, 0), ('EXP-001', 20000, 0), ('EXP-002', 20000, 0), ('EXP-003', 20000, 0), ('EXP-004', 20000, 0)]

**그룹 G2-lead-ablation**
- EXP-001 (bc-mlp-noft): 힘 입력 없이(고유수용+구멍 추정 위치만) 별도 학습한 BC-MLP의 성공률·안전 성공률은?
- EXP-002 (bc-mlp-measured-ft): 가상 손목 F/T(노이즈·bias·LPF, 무게보정)를 입력으로 받는 BC-MLP는 No F/T 대비 개선되는가?
- EXP-005 (bc-mlp-noft-nolead): 힘 입력도 setpoint_lead 도 없는 BC-MLP — lead 가 간접 힘 정보 역할을 했는가?
- EXP-006 (bc-mlp-measured-nolead): setpoint_lead 를 빼고 측정 F/T 만 줄 때 — 힘 입력이 lead 를 대체하는가?
- 평가 조건 차이: 없음 (동일 test 초기조건·환경 설정·시간 예산·정의 버전)
- 학습 예산 (experiment, grad_steps, env_interactions): [('EXP-001', 20000, 0), ('EXP-002', 20000, 0), ('EXP-005', 20000, 0), ('EXP-006', 20000, 0)]

**그룹 G3-safety-filter**
- EXP-002 (bc-mlp-measured-ft): 가상 손목 F/T(노이즈·bias·LPF, 무게보정)를 입력으로 받는 BC-MLP는 No F/T 대비 개선되는가?
- EXP-010 (measured+lead-limit-25N): 임피던스 lead 를 축별 25 N 상당으로 제한(힘 센서 미사용)하면 위반·성공은?
- EXP-011 (measured+lead-limit-10N): lead 제한을 10 N 상당으로 강화하면?
- EXP-012 (measured+cbf-meas-25N-g0.3): 측정 F/T 기반 해석적 이산 CBF (축별 25 N, γ=0.3)
- EXP-013 (measured+cbf-meas-10N-g0.3): 측정 F/T 기반 해석적 이산 CBF (축별 10 N, γ=0.3)
- EXP-014 (measured+cbf-model-10N-g0.3): 같은 CBF 에 측정 F/T 대신 임피던스 모델 힘(고유수용)을 쓰면?
- EXP-015 (measured+contact-speed-1mm): 접촉 중(측정 F_z>1.5 N) 횡 setpoint 증분 ≤1 mm/step, 횡 lead ≤6 mm 제한 (진단 기반 추가 비교군)
- EXP-016 (measured+contact-speed-2mm): 접촉 중 횡 setpoint 증분 ≤2 mm/step (완화)
- EXP-017 (measured+vel-cbf-2cm-g0.3): 접촉 중 횡 속도 CBF (v_max 2 cm/s, γ=0.3) — 속도 제한(EXP-015)보다 성공 손실이 적은가?
- EXP-018 (measured+vel-cbf-3cm-g0.3): 속도 CBF (v_max 3 cm/s, γ=0.3)
- EXP-019 (measured+vel-cbf-2cm-g1.0): 속도 CBF γ=1.0 (= 다음 스텝 ||v|| ≤ v_max 만 요구, 감쇠 조건 없음) — γ 의 영향
- EXP-020 (measured+vel-cbf-fric-2cm-g0.3): Coulomb 마찰(μ_min·F_z,meas)을 유효 lead 로 반영하면 EXP-017 의 교착이 풀리는가, 위반이 재발하는가?
- EXP-021 (measured+vel-cbf-fric-3cm-g0.3): 마찰 인지 속도 CBF (v_max 3 cm/s, γ=0.3) — EXP-018 과 짝
- EXP-022 (measured+vel-cbf-fric-2cm-g1.0): 마찰 인지 속도 CBF (v_max 2 cm/s, γ=1.0) — EXP-019 와 짝
- EXP-026 (measured+vel-cbf-adapt-far-2cm-g0.3): 구멍에서 먼 표면에서만 μ 를 추정하면 μ̂ ≤ μ 가 지켜지는가, 그때 교착 해소·위반은? (EXP-023 개정)
- EXP-027 (measured+vel-cbf-adapt-far-3cm-g0.3): 개정 1 (v_max 3 cm/s, γ=0.3) — EXP-024 개정
- EXP-028 (measured+vel-cbf-adapt-far-2cm-g1.0): 개정 1 (v_max 2 cm/s, γ=1.0) — EXP-025 개정
- ⚠ EXP-015: EXP-002 test 에피소드의 위반 장면 진단 후 추가한 비교군 — 아이디어 선택에 test split 이 쓰였으므로 결과가 낙관적일 수 있음 (설정값은 test 로 조정하지 않음)
- ⚠ EXP-016: EXP-015 와 같음
- ⚠ EXP-017: EXP-015 와 같음 (진단 후 추가된 비교군 계열)
- ⚠ EXP-018: EXP-015 와 같음
- ⚠ EXP-019: EXP-015 와 같음
- ⚠ EXP-020: EXP-015 와 같음 (진단 후 추가된 비교군 계열). EXP-017 진단(교착 원인)에 test 재실행을 사용
- ⚠ EXP-021: EXP-020 과 같음
- ⚠ EXP-022: EXP-020 과 같음
- ⚠ EXP-026: EXP-023 과 같음 + EXP-023 val 진단을 보고 개정 (val 재사용)
- ⚠ EXP-027: EXP-026 과 같음
- ⚠ EXP-028: EXP-026 과 같음
- 평가 조건 차이: 없음 (동일 test 초기조건·환경 설정·시간 예산·정의 버전)
- 학습 예산 (experiment, grad_steps, env_interactions): [('EXP-002', 20000, 0), ('EXP-010', 20000, 0), ('EXP-011', 20000, 0), ('EXP-012', 20000, 0), ('EXP-013', 20000, 0), ('EXP-014', 20000, 0), ('EXP-015', 20000, 0), ('EXP-016', 20000, 0), ('EXP-017', 20000, 0), ('EXP-018', 20000, 0), ('EXP-019', 20000, 0), ('EXP-020', 20000, 0), ('EXP-021', 20000, 0), ('EXP-022', 20000, 0), ('EXP-026', 20000, 0), ('EXP-027', 20000, 0), ('EXP-028', 20000, 0)]

**그룹 G3b-friction-vel-cbf**
- EXP-002 (bc-mlp-measured-ft): 가상 손목 F/T(노이즈·bias·LPF, 무게보정)를 입력으로 받는 BC-MLP는 No F/T 대비 개선되는가?
- EXP-015 (measured+contact-speed-1mm): 접촉 중(측정 F_z>1.5 N) 횡 setpoint 증분 ≤1 mm/step, 횡 lead ≤6 mm 제한 (진단 기반 추가 비교군)
- EXP-017 (measured+vel-cbf-2cm-g0.3): 접촉 중 횡 속도 CBF (v_max 2 cm/s, γ=0.3) — 속도 제한(EXP-015)보다 성공 손실이 적은가?
- EXP-018 (measured+vel-cbf-3cm-g0.3): 속도 CBF (v_max 3 cm/s, γ=0.3)
- EXP-019 (measured+vel-cbf-2cm-g1.0): 속도 CBF γ=1.0 (= 다음 스텝 ||v|| ≤ v_max 만 요구, 감쇠 조건 없음) — γ 의 영향
- EXP-020 (measured+vel-cbf-fric-2cm-g0.3): Coulomb 마찰(μ_min·F_z,meas)을 유효 lead 로 반영하면 EXP-017 의 교착이 풀리는가, 위반이 재발하는가?
- EXP-021 (measured+vel-cbf-fric-3cm-g0.3): 마찰 인지 속도 CBF (v_max 3 cm/s, γ=0.3) — EXP-018 과 짝
- EXP-022 (measured+vel-cbf-fric-2cm-g1.0): 마찰 인지 속도 CBF (v_max 2 cm/s, γ=1.0) — EXP-019 와 짝
- EXP-026 (measured+vel-cbf-adapt-far-2cm-g0.3): 구멍에서 먼 표면에서만 μ 를 추정하면 μ̂ ≤ μ 가 지켜지는가, 그때 교착 해소·위반은? (EXP-023 개정)
- EXP-027 (measured+vel-cbf-adapt-far-3cm-g0.3): 개정 1 (v_max 3 cm/s, γ=0.3) — EXP-024 개정
- EXP-028 (measured+vel-cbf-adapt-far-2cm-g1.0): 개정 1 (v_max 2 cm/s, γ=1.0) — EXP-025 개정
- ⚠ EXP-015: EXP-002 test 에피소드의 위반 장면 진단 후 추가한 비교군 — 아이디어 선택에 test split 이 쓰였으므로 결과가 낙관적일 수 있음 (설정값은 test 로 조정하지 않음)
- ⚠ EXP-017: EXP-015 와 같음 (진단 후 추가된 비교군 계열)
- ⚠ EXP-018: EXP-015 와 같음
- ⚠ EXP-019: EXP-015 와 같음
- ⚠ EXP-020: EXP-015 와 같음 (진단 후 추가된 비교군 계열). EXP-017 진단(교착 원인)에 test 재실행을 사용
- ⚠ EXP-021: EXP-020 과 같음
- ⚠ EXP-022: EXP-020 과 같음
- ⚠ EXP-026: EXP-023 과 같음 + EXP-023 val 진단을 보고 개정 (val 재사용)
- ⚠ EXP-027: EXP-026 과 같음
- ⚠ EXP-028: EXP-026 과 같음
- 평가 조건 차이: 없음 (동일 test 초기조건·환경 설정·시간 예산·정의 버전)
- 학습 예산 (experiment, grad_steps, env_interactions): [('EXP-002', 20000, 0), ('EXP-015', 20000, 0), ('EXP-017', 20000, 0), ('EXP-018', 20000, 0), ('EXP-019', 20000, 0), ('EXP-020', 20000, 0), ('EXP-021', 20000, 0), ('EXP-022', 20000, 0), ('EXP-026', 20000, 0), ('EXP-027', 20000, 0), ('EXP-028', 20000, 0)]

## 2. 실제 결과표·핵심 그래프·대표 영상

| experiment | 정책 힘 입력 | 제어기 (힘 출처) | 학습 seed | 성공률 (mean ± sd) | 안전 성공률 (mean ± sd) | 위반 에피소드 비율 | peak F p90 [N] | 개입률 |
|---|---|---|---|---|---|---|---|---|
| EXP-000 (참조) | measured_ft | 없음 | 1 | 0.860 (단일 seed) | 0.750 (단일 seed) | 0.120 (단일 seed) | 30.568 (단일 seed) | 미확인 |
| EXP-001 | none | 없음 | 3 | 0.843 ± 0.025 | 0.740 ± 0.026 | 0.107 ± 0.015 | 29.968 ± 0.813 | 미확인 |
| EXP-002 | measured_ft | 없음 | 3 | 0.853 ± 0.012 | 0.767 ± 0.012 | 0.087 ± 0.012 | 29.083 ± 0.426 | 미확인 |
| EXP-003 | estimated_ft | 없음 | 3 | 0.857 ± 0.015 | 0.773 ± 0.015 | 0.087 ± 0.025 | 29.586 ± 0.923 | 미확인 |
| EXP-004 | privileged_oracle | 없음 | 3 | 0.873 ± 0.032 | 0.777 ± 0.038 | 0.100 ± 0.010 | 29.960 ± 0.525 | 미확인 |
| EXP-005 | none | 없음 | 3 | 0.747 ± 0.084 | 0.597 ± 0.040 | 0.167 ± 0.065 | 33.234 ± 2.931 | 미확인 |
| EXP-006 | measured_ft | 없음 | 3 | 0.830 ± 0.010 | 0.687 ± 0.021 | 0.150 ± 0.026 | 32.424 ± 1.814 | 미확인 |
| EXP-010 | measured_ft | simple_limit (proprio_impedance_model; f_lim_axis_N=25.0) | 3 | 0.853 ± 0.012 | 0.767 ± 0.012 | 0.087 ± 0.012 | 29.083 ± 0.426 | 0.000 ± 0.000 |
| EXP-011 | measured_ft | simple_limit (proprio_impedance_model; f_lim_axis_N=10.0) | 3 | 0.853 ± 0.012 | 0.767 ± 0.012 | 0.087 ± 0.012 | 29.083 ± 0.426 | 0.000 ± 0.000 |
| EXP-012 | measured_ft | analytic_cbf (measured_ft; f_lim_axis_N=25.0, gamma=0.3) | 3 | 0.853 ± 0.012 | 0.767 ± 0.012 | 0.087 ± 0.012 | 29.083 ± 0.426 | 0.000 ± 0.000 |
| EXP-013 | measured_ft | analytic_cbf (measured_ft; f_lim_axis_N=10.0, gamma=0.3) | 3 | 0.853 ± 0.015 | 0.780 ± 0.035 | 0.073 ± 0.025 | 28.286 ± 0.485 | 0.260 ± 0.002 |
| EXP-014 | measured_ft | analytic_cbf (proprio_impedance_model; f_lim_axis_N=10.0, gamma=0.3) | 3 | 0.857 ± 0.015 | 0.753 ± 0.025 | 0.107 ± 0.021 | 29.575 ± 1.003 | 0.363 ± 0.003 |
| EXP-015 | measured_ft | contact_speed_limit (measured_ft; dxy_max_m=0.001, lead_xy_max_m=0.006, contact_fz_N=1.5) | 3 | 0.803 ± 0.021 | 0.750 ± 0.044 | 0.053 ± 0.025 | 28.108 ± 0.842 | 0.296 ± 0.007 |
| EXP-016 | measured_ft | contact_speed_limit (measured_ft; dxy_max_m=0.002, lead_xy_max_m=0.006, contact_fz_N=1.5) | 3 | 0.867 ± 0.006 | 0.780 ± 0.010 | 0.087 ± 0.006 | 29.106 ± 0.247 | 0.007 ± 0.001 |
| EXP-017 | measured_ft | velocity_cbf (measured_ft; v_max_mps=0.02, gamma=0.3, contact_fz_N=1.5) | 3 | 0.090 ± 0.000 | 0.090 ± 0.000 | 0.000 ± 0.000 | 16.519 ± 0.042 | 0.611 ± 0.050 |
| EXP-018 | measured_ft | velocity_cbf (measured_ft; v_max_mps=0.03, gamma=0.3, contact_fz_N=1.5) | 3 | 0.093 ± 0.006 | 0.093 ± 0.006 | 0.000 ± 0.000 | 16.665 ± 0.294 | 0.564 ± 0.086 |
| EXP-019 | measured_ft | velocity_cbf (measured_ft; v_max_mps=0.02, gamma=1.0, contact_fz_N=1.5) | 3 | 0.113 ± 0.006 | 0.113 ± 0.006 | 0.000 ± 0.000 | 16.608 ± 0.099 | 0.552 ± 0.079 |
| EXP-020 | measured_ft | velocity_cbf (measured_ft; v_max_mps=0.02, gamma=0.3, contact_fz_N=1.5, mu_min=0.3, v_stick_mps=0.001) | 3 | 0.287 ± 0.031 | 0.287 ± 0.031 | 0.000 ± 0.000 | 17.558 ± 0.313 | 0.472 ± 0.041 |
| EXP-021 | measured_ft | velocity_cbf (measured_ft; v_max_mps=0.03, gamma=0.3, contact_fz_N=1.5, mu_min=0.3, v_stick_mps=0.001) | 3 | 0.497 ± 0.015 | 0.483 ± 0.012 | 0.013 ± 0.006 | 20.584 ± 0.492 | 0.316 ± 0.007 |
| EXP-022 | measured_ft | velocity_cbf (measured_ft; v_max_mps=0.02, gamma=1.0, contact_fz_N=1.5, mu_min=0.3, v_stick_mps=0.001) | 3 | 0.593 ± 0.023 | 0.590 ± 0.026 | 0.003 ± 0.006 | 20.970 ± 0.454 | 0.230 ± 0.009 |
| EXP-026 | measured_ft | adaptive_velocity_cbf (measured_ft; v_max_mps=0.02, gamma=0.3, contact_fz_N=1.5, mu_min=0.3, mu_max=0.8, fz_margin_N=1.0, z_surface_min_m=-0.0002, v_stick_mps=0.001, n_settle=3, xy_clear_min_m=0.026, revision=1: update only where max(|dx|,|dy|) to hole estimate >= xy_clear_min) | 3 | 0.287 ± 0.031 | 0.287 ± 0.031 | 0.000 ± 0.000 | 17.558 ± 0.313 | 0.472 ± 0.041 |
| EXP-027 | measured_ft | adaptive_velocity_cbf (measured_ft; v_max_mps=0.03, gamma=0.3, contact_fz_N=1.5, mu_min=0.3, mu_max=0.8, fz_margin_N=1.0, z_surface_min_m=-0.0002, v_stick_mps=0.001, n_settle=3, xy_clear_min_m=0.026, revision=1: update only where max(|dx|,|dy|) to hole estimate >= xy_clear_min) | 3 | 0.497 ± 0.015 | 0.483 ± 0.012 | 0.013 ± 0.006 | 20.584 ± 0.492 | 0.316 ± 0.007 |
| EXP-028 | measured_ft | adaptive_velocity_cbf (measured_ft; v_max_mps=0.02, gamma=1.0, contact_fz_N=1.5, mu_min=0.3, mu_max=0.8, fz_margin_N=1.0, z_surface_min_m=-0.0002, v_stick_mps=0.001, n_settle=3, xy_clear_min_m=0.026, revision=1: update only where max(|dx|,|dy|) to hole estimate >= xy_clear_min) | 3 | 0.593 ± 0.023 | 0.590 ± 0.026 | 0.003 ± 0.006 | 20.970 ± 0.454 | 0.230 ± 0.009 |

핵심 그래프: `reports/figs/train_loss_vs_gradstep.png`, `reports/figs/train_loss_vs_wallclock.png`, `reports/figs/val_rollout_vs_gradstep.png`, `reports/figs/success_vs_safe.png`, `reports/figs/peak_force_box.png`, `reports/figs/failure_categories.png`, `reports/figs/inference_cost.png`, `reports/figs/tradeoff_G1-ft-access-bc-mlp.png`, `reports/figs/tradeoff_G2-lead-ablation.png`, `reports/figs/tradeoff_G3-safety-filter.png`, `reports/figs/tradeoff_G3b-friction-vel-cbf.png`

대표 영상: `reports/index.html` 9절 (사전 고정 규칙: episode_idx 0,1,2)

## 3. 확인된 사실·남은 불확실성·다음 실험

**확인된 사실 (로그 근거, 자동 판정)**
- [G1-ft-access-bc-mlp] EXP-000 − EXP-001 안전 성공률 paired 차이 +0.010 (init bootstrap CI95 [-0.050, +0.070], init 100개, 학습 seed 1 vs 3) → 0 포함: **차이 미확인**
- [G1-ft-access-bc-mlp] EXP-000 − EXP-001 성공률 paired 차이 +0.017 (init bootstrap CI95 [-0.020, +0.053], init 100개, 학습 seed 1 vs 3) → 0 포함: **차이 미확인**
- [G1-ft-access-bc-mlp] EXP-000 − EXP-001 위반 에피소드 비율 paired 차이 +0.013 (init bootstrap CI95 [-0.037, +0.067], init 100개, 학습 seed 1 vs 3) → 0 포함: **차이 미확인**
- [G1-ft-access-bc-mlp] EXP-002 − EXP-001 안전 성공률 paired 차이 +0.027 (init bootstrap CI95 [-0.013, +0.067], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G1-ft-access-bc-mlp] EXP-002 − EXP-001 성공률 paired 차이 +0.010 (init bootstrap CI95 [-0.020, +0.040], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G1-ft-access-bc-mlp] EXP-002 − EXP-001 위반 에피소드 비율 paired 차이 -0.020 (init bootstrap CI95 [-0.057, +0.013], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G1-ft-access-bc-mlp] EXP-003 − EXP-001 안전 성공률 paired 차이 +0.033 (init bootstrap CI95 [-0.007, +0.073], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G1-ft-access-bc-mlp] EXP-003 − EXP-001 성공률 paired 차이 +0.013 (init bootstrap CI95 [-0.017, +0.047], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G1-ft-access-bc-mlp] EXP-003 − EXP-001 위반 에피소드 비율 paired 차이 -0.020 (init bootstrap CI95 [-0.053, +0.010], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G1-ft-access-bc-mlp] EXP-004 − EXP-001 안전 성공률 paired 차이 +0.037 (init bootstrap CI95 [-0.007, +0.077], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G1-ft-access-bc-mlp] EXP-004 − EXP-001 성공률 paired 차이 +0.030 (init bootstrap CI95 [+0.007, +0.057], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G1-ft-access-bc-mlp] EXP-004 − EXP-001 위반 에피소드 비율 paired 차이 -0.007 (init bootstrap CI95 [-0.040, +0.027], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G2-lead-ablation] EXP-005 − EXP-001 안전 성공률 paired 차이 -0.143 (init bootstrap CI95 [-0.210, -0.080], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G2-lead-ablation] EXP-005 − EXP-001 성공률 paired 차이 -0.097 (init bootstrap CI95 [-0.157, -0.037], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G2-lead-ablation] EXP-005 − EXP-001 위반 에피소드 비율 paired 차이 +0.060 (init bootstrap CI95 [+0.007, +0.113], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G2-lead-ablation] EXP-006 − EXP-002 안전 성공률 paired 차이 -0.080 (init bootstrap CI95 [-0.140, -0.023], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G2-lead-ablation] EXP-006 − EXP-002 성공률 paired 차이 -0.023 (init bootstrap CI95 [-0.073, +0.027], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G2-lead-ablation] EXP-006 − EXP-002 위반 에피소드 비율 paired 차이 +0.063 (init bootstrap CI95 [+0.023, +0.110], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G2-lead-ablation] EXP-006 − EXP-005 안전 성공률 paired 차이 +0.090 (init bootstrap CI95 [+0.023, +0.160], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G2-lead-ablation] EXP-006 − EXP-005 성공률 paired 차이 +0.083 (init bootstrap CI95 [+0.023, +0.147], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G2-lead-ablation] EXP-006 − EXP-005 위반 에피소드 비율 paired 차이 -0.017 (init bootstrap CI95 [-0.063, +0.033], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3-safety-filter] EXP-010 − EXP-002 안전 성공률 paired 차이 +0.000 (init bootstrap CI95 [+0.000, +0.000], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3-safety-filter] EXP-010 − EXP-002 성공률 paired 차이 +0.000 (init bootstrap CI95 [+0.000, +0.000], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3-safety-filter] EXP-010 − EXP-002 위반 에피소드 비율 paired 차이 +0.000 (init bootstrap CI95 [+0.000, +0.000], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3-safety-filter] EXP-011 − EXP-002 안전 성공률 paired 차이 +0.000 (init bootstrap CI95 [+0.000, +0.000], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3-safety-filter] EXP-011 − EXP-002 성공률 paired 차이 +0.000 (init bootstrap CI95 [+0.000, +0.000], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3-safety-filter] EXP-011 − EXP-002 위반 에피소드 비율 paired 차이 +0.000 (init bootstrap CI95 [+0.000, +0.000], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3-safety-filter] EXP-012 − EXP-002 안전 성공률 paired 차이 +0.000 (init bootstrap CI95 [+0.000, +0.000], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3-safety-filter] EXP-012 − EXP-002 성공률 paired 차이 +0.000 (init bootstrap CI95 [+0.000, +0.000], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3-safety-filter] EXP-012 − EXP-002 위반 에피소드 비율 paired 차이 +0.000 (init bootstrap CI95 [+0.000, +0.000], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3-safety-filter] EXP-013 − EXP-002 안전 성공률 paired 차이 +0.013 (init bootstrap CI95 [-0.027, +0.053], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3-safety-filter] EXP-013 − EXP-002 성공률 paired 차이 +0.000 (init bootstrap CI95 [-0.023, +0.023], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3-safety-filter] EXP-013 − EXP-002 위반 에피소드 비율 paired 차이 -0.013 (init bootstrap CI95 [-0.050, +0.023], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3-safety-filter] EXP-014 − EXP-002 안전 성공률 paired 차이 -0.013 (init bootstrap CI95 [-0.057, +0.030], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3-safety-filter] EXP-014 − EXP-002 성공률 paired 차이 +0.003 (init bootstrap CI95 [-0.027, +0.033], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3-safety-filter] EXP-014 − EXP-002 위반 에피소드 비율 paired 차이 +0.020 (init bootstrap CI95 [-0.013, +0.057], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3-safety-filter] EXP-015 − EXP-002 안전 성공률 paired 차이 -0.017 (init bootstrap CI95 [-0.063, +0.030], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3-safety-filter] EXP-015 − EXP-002 성공률 paired 차이 -0.050 (init bootstrap CI95 [-0.087, -0.013], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3-safety-filter] EXP-015 − EXP-002 위반 에피소드 비율 paired 차이 -0.033 (init bootstrap CI95 [-0.073, +0.003], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3-safety-filter] EXP-016 − EXP-002 안전 성공률 paired 차이 +0.013 (init bootstrap CI95 [-0.000, +0.030], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3-safety-filter] EXP-016 − EXP-002 성공률 paired 차이 +0.013 (init bootstrap CI95 [+0.003, +0.027], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3-safety-filter] EXP-016 − EXP-002 위반 에피소드 비율 paired 차이 +0.000 (init bootstrap CI95 [-0.013, +0.013], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3-safety-filter] EXP-017 − EXP-002 안전 성공률 paired 차이 -0.677 (init bootstrap CI95 [-0.757, -0.593], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3-safety-filter] EXP-017 − EXP-002 성공률 paired 차이 -0.763 (init bootstrap CI95 [-0.840, -0.687], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3-safety-filter] EXP-017 − EXP-002 위반 에피소드 비율 paired 차이 -0.087 (init bootstrap CI95 [-0.133, -0.043], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3-safety-filter] EXP-018 − EXP-002 안전 성공률 paired 차이 -0.673 (init bootstrap CI95 [-0.753, -0.590], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3-safety-filter] EXP-018 − EXP-002 성공률 paired 차이 -0.760 (init bootstrap CI95 [-0.837, -0.683], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3-safety-filter] EXP-018 − EXP-002 위반 에피소드 비율 paired 차이 -0.087 (init bootstrap CI95 [-0.133, -0.043], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3-safety-filter] EXP-019 − EXP-002 안전 성공률 paired 차이 -0.653 (init bootstrap CI95 [-0.737, -0.570], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3-safety-filter] EXP-019 − EXP-002 성공률 paired 차이 -0.740 (init bootstrap CI95 [-0.820, -0.660], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3-safety-filter] EXP-019 − EXP-002 위반 에피소드 비율 paired 차이 -0.087 (init bootstrap CI95 [-0.133, -0.043], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3-safety-filter] EXP-020 − EXP-002 안전 성공률 paired 차이 -0.480 (init bootstrap CI95 [-0.567, -0.400], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3-safety-filter] EXP-020 − EXP-002 성공률 paired 차이 -0.567 (init bootstrap CI95 [-0.650, -0.480], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3-safety-filter] EXP-020 − EXP-002 위반 에피소드 비율 paired 차이 -0.087 (init bootstrap CI95 [-0.133, -0.043], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3-safety-filter] EXP-021 − EXP-002 안전 성공률 paired 차이 -0.283 (init bootstrap CI95 [-0.360, -0.210], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3-safety-filter] EXP-021 − EXP-002 성공률 paired 차이 -0.357 (init bootstrap CI95 [-0.440, -0.273], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3-safety-filter] EXP-021 − EXP-002 위반 에피소드 비율 paired 차이 -0.073 (init bootstrap CI95 [-0.117, -0.033], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3-safety-filter] EXP-022 − EXP-002 안전 성공률 paired 차이 -0.177 (init bootstrap CI95 [-0.253, -0.103], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3-safety-filter] EXP-022 − EXP-002 성공률 paired 차이 -0.260 (init bootstrap CI95 [-0.337, -0.183], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3-safety-filter] EXP-022 − EXP-002 위반 에피소드 비율 paired 차이 -0.083 (init bootstrap CI95 [-0.130, -0.040], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3-safety-filter] EXP-026 − EXP-002 안전 성공률 paired 차이 -0.480 (init bootstrap CI95 [-0.567, -0.400], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3-safety-filter] EXP-026 − EXP-002 성공률 paired 차이 -0.567 (init bootstrap CI95 [-0.650, -0.480], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3-safety-filter] EXP-026 − EXP-002 위반 에피소드 비율 paired 차이 -0.087 (init bootstrap CI95 [-0.133, -0.043], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3-safety-filter] EXP-027 − EXP-002 안전 성공률 paired 차이 -0.283 (init bootstrap CI95 [-0.360, -0.210], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3-safety-filter] EXP-027 − EXP-002 성공률 paired 차이 -0.357 (init bootstrap CI95 [-0.440, -0.273], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3-safety-filter] EXP-027 − EXP-002 위반 에피소드 비율 paired 차이 -0.073 (init bootstrap CI95 [-0.117, -0.033], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3-safety-filter] EXP-028 − EXP-002 안전 성공률 paired 차이 -0.177 (init bootstrap CI95 [-0.253, -0.103], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3-safety-filter] EXP-028 − EXP-002 성공률 paired 차이 -0.260 (init bootstrap CI95 [-0.337, -0.183], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3-safety-filter] EXP-028 − EXP-002 위반 에피소드 비율 paired 차이 -0.083 (init bootstrap CI95 [-0.130, -0.040], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3b-friction-vel-cbf] EXP-020 − EXP-017 안전 성공률 paired 차이 +0.197 (init bootstrap CI95 [+0.130, +0.273], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3b-friction-vel-cbf] EXP-020 − EXP-017 성공률 paired 차이 +0.197 (init bootstrap CI95 [+0.130, +0.273], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3b-friction-vel-cbf] EXP-020 − EXP-017 위반 에피소드 비율 paired 차이 +0.000 (init bootstrap CI95 [+0.000, +0.000], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3b-friction-vel-cbf] EXP-021 − EXP-018 안전 성공률 paired 차이 +0.390 (init bootstrap CI95 [+0.307, +0.483], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3b-friction-vel-cbf] EXP-021 − EXP-018 성공률 paired 차이 +0.403 (init bootstrap CI95 [+0.317, +0.500], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3b-friction-vel-cbf] EXP-021 − EXP-018 위반 에피소드 비율 paired 차이 +0.013 (init bootstrap CI95 [+0.000, +0.030], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3b-friction-vel-cbf] EXP-022 − EXP-019 안전 성공률 paired 차이 +0.477 (init bootstrap CI95 [+0.390, +0.573], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3b-friction-vel-cbf] EXP-022 − EXP-019 성공률 paired 차이 +0.480 (init bootstrap CI95 [+0.393, +0.577], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3b-friction-vel-cbf] EXP-022 − EXP-019 위반 에피소드 비율 paired 차이 +0.003 (init bootstrap CI95 [+0.000, +0.010], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3b-friction-vel-cbf] EXP-020 − EXP-002 안전 성공률 paired 차이 -0.480 (init bootstrap CI95 [-0.567, -0.400], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3b-friction-vel-cbf] EXP-020 − EXP-002 성공률 paired 차이 -0.567 (init bootstrap CI95 [-0.650, -0.480], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3b-friction-vel-cbf] EXP-020 − EXP-002 위반 에피소드 비율 paired 차이 -0.087 (init bootstrap CI95 [-0.133, -0.043], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3b-friction-vel-cbf] EXP-020 − EXP-015 안전 성공률 paired 차이 -0.463 (init bootstrap CI95 [-0.547, -0.380], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3b-friction-vel-cbf] EXP-020 − EXP-015 성공률 paired 차이 -0.517 (init bootstrap CI95 [-0.603, -0.433], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3b-friction-vel-cbf] EXP-020 − EXP-015 위반 에피소드 비율 paired 차이 -0.053 (init bootstrap CI95 [-0.087, -0.027], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3b-friction-vel-cbf] EXP-026 − EXP-020 안전 성공률 paired 차이 +0.000 (init bootstrap CI95 [+0.000, +0.000], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3b-friction-vel-cbf] EXP-026 − EXP-020 성공률 paired 차이 +0.000 (init bootstrap CI95 [+0.000, +0.000], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3b-friction-vel-cbf] EXP-026 − EXP-020 위반 에피소드 비율 paired 차이 +0.000 (init bootstrap CI95 [+0.000, +0.000], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3b-friction-vel-cbf] EXP-027 − EXP-021 안전 성공률 paired 차이 +0.000 (init bootstrap CI95 [+0.000, +0.000], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3b-friction-vel-cbf] EXP-027 − EXP-021 성공률 paired 차이 +0.000 (init bootstrap CI95 [+0.000, +0.000], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3b-friction-vel-cbf] EXP-027 − EXP-021 위반 에피소드 비율 paired 차이 +0.000 (init bootstrap CI95 [+0.000, +0.000], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3b-friction-vel-cbf] EXP-028 − EXP-022 안전 성공률 paired 차이 +0.000 (init bootstrap CI95 [+0.000, +0.000], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3b-friction-vel-cbf] EXP-028 − EXP-022 성공률 paired 차이 +0.000 (init bootstrap CI95 [+0.000, +0.000], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3b-friction-vel-cbf] EXP-028 − EXP-022 위반 에피소드 비율 paired 차이 +0.000 (init bootstrap CI95 [+0.000, +0.000], init 100개, 학습 seed 3 vs 3) → 0 포함: **차이 미확인**
- [G3b-friction-vel-cbf] EXP-026 − EXP-002 안전 성공률 paired 차이 -0.480 (init bootstrap CI95 [-0.567, -0.400], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3b-friction-vel-cbf] EXP-026 − EXP-002 성공률 paired 차이 -0.567 (init bootstrap CI95 [-0.650, -0.480], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3b-friction-vel-cbf] EXP-026 − EXP-002 위반 에피소드 비율 paired 차이 -0.087 (init bootstrap CI95 [-0.133, -0.043], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3b-friction-vel-cbf] EXP-027 − EXP-002 안전 성공률 paired 차이 -0.283 (init bootstrap CI95 [-0.360, -0.210], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3b-friction-vel-cbf] EXP-027 − EXP-002 성공률 paired 차이 -0.357 (init bootstrap CI95 [-0.440, -0.273], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3b-friction-vel-cbf] EXP-027 − EXP-002 위반 에피소드 비율 paired 차이 -0.073 (init bootstrap CI95 [-0.117, -0.033], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3b-friction-vel-cbf] EXP-028 − EXP-002 안전 성공률 paired 차이 -0.177 (init bootstrap CI95 [-0.253, -0.103], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3b-friction-vel-cbf] EXP-028 − EXP-002 성공률 paired 차이 -0.260 (init bootstrap CI95 [-0.337, -0.183], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3b-friction-vel-cbf] EXP-028 − EXP-002 위반 에피소드 비율 paired 차이 -0.083 (init bootstrap CI95 [-0.130, -0.040], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3b-friction-vel-cbf] EXP-028 − EXP-015 안전 성공률 paired 차이 -0.160 (init bootstrap CI95 [-0.230, -0.090], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3b-friction-vel-cbf] EXP-028 − EXP-015 성공률 paired 차이 -0.210 (init bootstrap CI95 [-0.280, -0.140], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)
- [G3b-friction-vel-cbf] EXP-028 − EXP-015 위반 에피소드 비율 paired 차이 -0.050 (init bootstrap CI95 [-0.080, -0.023], init 100개, 학습 seed 3 vs 3) — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)

**남은 불확실성**
- 학습 seed 수가 적어(seed 단위 CI 참고) 방법 간 차이의 재현성은 제한적으로만 확인됨.
- 개발용 자체 환경(3축 갠트리, 회전 없음) 결과이며 매니퓰레이터·다른 벤치마크로의 일반화는 미확인.
- 원인 해석(예: 힘 입력이 탐색 단계 판단에 쓰였는지)은 가설이며 ablation 으로 확인되지 않음.

**다음 실험 (제안 — 사람이 확정)**
- 보정 제어기(단순 제한 → 해석적 CBF) 를 같은 BC-MLP 에 붙여 위반·성공 trade-off 확인
- 센서 노이즈·마찰·틈새 변화 외란 평가 (perturbation 축)
- 강한 IL 기준(Diffusion Policy) 및 IQL(실패 궤적 포함) 비교
