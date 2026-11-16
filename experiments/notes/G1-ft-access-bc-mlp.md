# notes — G1-ft-access-bc-mlp

> 초안 작성: Claude (2026-10-27). 사람이 검토·수정할 것. 자동 갱신 도구는 이 파일을 덮어쓰지 않는다.
> 원인 해석은 **가설**로 표시한다. 수치 원본: `reports/report_data.json`, `runs/EXP-00*/**/evals/*__test__*/eval_episodes.csv`.

## 질문
같은 접촉 물리·같은 시연 데이터에서, BC-MLP 정책에 주는 힘 정보만 바꾸면(none / 측정 손목 F/T / 운동량 관측기 추정 / 정답 접촉력) 성공률·안전 성공률이 달라지는가?

## 변경
- 공통: CASIL-PegInsert-Dev, 데이터 peg_dev_v1 (스크립트 전문가 + DART, 성공 궤적 290개만 학습), MLP 3×256, BC(MSE), 20k grad step, 학습 seed 0·1·2.
- 변경: `policy_force_input` 만 (none 은 힘 입력 없이 **별도 학습** — sensor dropout 아님). 보정 제어기 없음.
- checkpoint 선택: validation rollout(val split 30 ep) 안전 성공률 → test 는 선택에 사용 안 함.
- 평가: test split 100 초기조건(seed 200000–200099), 모든 방법 동일 → paired 비교.

## 관측
- 안전 성공률(평균 ± sd, seed 3): none 0.740±0.026, measured 0.767±0.012, estimated 0.773±0.015, oracle 0.777±0.038. 참조 전문가(측정 F/T, seed 무관 1회) 0.75.
- none 대비 paired 차이(init bootstrap CI95): measured +0.027 [−0.013, +0.067], estimated +0.033 [−0.007, +0.073], oracle +0.037 [−0.007, +0.077] → **모두 0 포함, 차이 미확인.**
- 한계(30 N) 위반 에피소드 비율 8.7–10.7 %, peak 접촉력 p90 ≈ 29–30 N (전문가 12 %). 실패는 대부분 search_stall (`reports/figs/failure_categories.png`).
- validation rollout 곡선은 5k step 부터 평탄 (`reports/figs/val_rollout_vs_gradstep.png`).
- 실패 영상(first_failures 규칙): 각 실험 seed0 run 의 `videos/*_fail_rerun.mp4`.

## 해석과 한계
- 가설 1: "No F/T" 정책도 `setpoint_lead`(= x_d − x)와 속도를 관측하므로, 준정적 접촉에서 Kp·lead ≈ 접촉력인 **간접 힘 정보**를 갖는다. 그래서 힘 입력의 이득이 작게 나타났을 수 있다.
- 가설 2: 정책이 전문가(측정 F/T 기반 FSM)를 거의 그대로 모방해 성능 상한이 전문가 수준(≈0.75 안전 성공)에 묶였다. 힘 정보의 가치는 전문가가 힘을 얼마나 쓰는지에 의존한다.
- 위반은 정책 이전에 전문가 시연 자체에 있다(전문가 위반 12 %) → BC 만으로는 안전 제약을 학습하지 못하는 구조. 보정 제어기 필요성의 근거 후보.
- 미확인: 3 seed 로 seed 간 변동 추정이 거칠다. 개발용 갠트리(회전·관절 토크 없음) 결과이며 매니퓰레이터로 일반화 불가.

## 다음 실험
1. 정보 ablation: `setpoint_lead` 를 관측에서 제거한 none / measured 조건 — 가설 1 검증.
2. 같은 BC-MLP(measured) + 단순 lead 제한(|Kp·lead| ≤ F_max) → + 해석적 이산 CBF — 위반 감소와 성공률 trade-off.
3. 외란 평가(마찰·틈새·센서 bias·hole 추정 오차 확대) — 힘 정보의 가치가 커지는 조건 탐색.
4. 강한 IL 기준(Diffusion Policy) 및 실패 궤적을 쓰는 IQL 로 '알고리즘 선택' 효과 분리.
