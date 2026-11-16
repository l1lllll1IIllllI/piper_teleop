"""실험 관리 스키마 (버전·열 정의·허용값·지표 정의).

원칙
- manifest.json 이 각 run 의 기준 정보다. EXPERIMENTS.csv 는 집계기가 재생성하는 파생물이다.
- 빈 칸(null)은 '기록 없음/적용 불가', 0 은 실제 0 이다. 추측으로 채우지 않는다.
"""
SCHEMA_VERSION = "casil-expman/1.0"

STATUSES = ("planned", "running", "completed", "failed", "interrupted", "unknown")

# 힘 정보 접근 권한 (정책·보정 제어기 각각)
FORCE_INPUTS = ("none", "measured_ft", "estimated_ft", "privileged_oracle", "geometric_only",
                "proprio_impedance_model",   # 힘 센서 없이 Kp·(x_d − x) 로 추정한 임피던스 모델 힘 (고유수용만 사용)
                "not_applicable")
CBF_TYPES = ("none", "simple_limit", "analytic_cbf", "neural_cbf")
CLF_TYPES = ("none", "analytic_clf", "neural_lyapunov")
RECOVERY_TYPES = ("none", "stop", "retract_retry", "mode_based", "learned")

# 실험 축: config_resolved.yaml 의 'axes' 섹션 키 (폴더명으로 추정하지 않는다)
AXES = ("task", "simulator", "env_version", "dataset_id", "policy_arch", "algorithm",
        "policy_force_input", "controller_force_input", "cbf", "clf", "recovery")

EXPERIMENTS_COLUMNS = [
    "experiment_id", "alias", "run_id", "question", "comparison_group",
    "task", "simulator", "env_version", "dataset_id", "policy_arch", "algorithm",
    "policy_force_input", "controller_force_input", "system_force_access", "cbf", "clf", "recovery",
    "train_seed", "status", "status_source", "start_time", "end_time", "resume_segments",
    "grad_steps", "env_interactions", "train_wall_s",
    "config_path", "log_dir", "checkpoint_dir", "eval_ids", "video_dir",
    "git_commit", "git_dirty", "code_fingerprint", "reproducible_from_commit",
    "error", "kind", "schema_version", "synthetic",
]

EPISODE_COLUMNS = [
    "eval_id", "run_id", "experiment_id", "checkpoint_id", "checkpoint_step", "eval_purpose", "split",
    "episode_idx", "env_seed", "init_id", "perturbation", "env_overrides_json",
    "success", "safe_success", "primary_termination", "failure_category", "event_flags",
    "steps_to_success", "episode_len_steps", "episode_sim_time_s", "episode_wall_time_s",
    "peak_contact_force_N", "peak_wrist_force_N", "peak_wrist_torque_Nm", "force_limit_N",
    "viol_steps", "viol_duration_s", "viol_max_excess_N",
    "final_xy_err_m", "max_depth_m", "final_depth_m", "progress_frac",
    "stall_flag", "stall_duration_s",
    "recovery_attempts", "recovery_successes",
    "action_correction_mean", "intervention_rate", "opt_failures",
    "policy_time_ms_mean", "controller_time_ms_mean",
    "video_path", "definitions_version",
    # ctrl_defs/1.1 추가 열 (이전 CSV 에는 없음 → null)
    "cbf_active_rate", "cbf_h_norm_min", "ctrl_model_err_mean",
]

TRAIN_METRIC_BASE = ["segment", "grad_step", "env_steps", "wall_s", "epoch"]

# 지표 정의 (버전과 함께 기록)
DEFINITIONS = {
    "version": "defs/1.0",
    "contact_force": "펙 geom 의 모든 접촉에 대한 mj_contactForce 합 (world frame, 펙이 받는 힘), ||·||_2, 1 kHz 물리 스텝마다 샘플. 정답(특권) 값 — 평가 전용",
    "wrist_ft": "펙 상단 site 의 force/torque 센서. 펙 무게 보정, 관성 미보정, 노이즈·bias 포함, 정책 주기(20 Hz) 1차 LPF(alpha=0.5). 손목 wrench 이며 물체 간 접촉력과 다르다",
    "force_limit": "||F_contact|| <= 30 N (물리 스텝 단위 peak 로 판정)",
    "success": "펙 끝이 구멍 내부(|dx|,|dy| < 반폭+틈새)이고 삽입 깊이 >= 0.85 * 30 mm",
    "safe_success": "success 이면서 에피소드 전체에서 force_limit 위반 0회, 제한 시간 200 스텝(10 s) 이내",
    "stall": "첫 접촉 이후 최대 삽입 깊이가 0.5 mm 이상 증가하지 않은 최장 연속 구간; 3 s 이상이면 stall_flag",
    "primary_termination": "success | timeout (위반·정체는 종료시키지 않고 event_flags 로 기록)",
    "failure_category": "never_contact | search_stall(깊이<=1mm) | insertion_jam(깊이>1mm) | none(성공)",
    "progress_frac": "clip(최대 삽입 깊이 / (0.85*30 mm), 0, 1)",
    # 보정 제어기 지표 (ctrl_defs/1.0 — 성공·안전 정의와 독립적으로 추가, defs/1.0 결과와 비교 가능)
    "ctrl_defs_version": "ctrl_defs/1.1",
    "cbf_active_rate": "제약이 활성(예: 접촉 판정)인 정책 스텝 비율",
    "cbf_h_norm_min": "활성 스텝에서 h/h_scale 의 에피소드 최소값 (힘 CBF: h/F_lim, 속도 CBF: h/v_max²; 음수 = 정책 주기 샘플에서 제약 밖)",
    "ctrl_model_err_mean": "속도 CBF: 활성 스텝에서 예측 v_xy,{k+1} 과 다음 관측 v_xy 의 차 ||·|| 평균 [m/s] (임피던스 자유운동 모델 오차)",
    "action_correction_mean": "정책 스텝 평균 ||Δx_d,filtered − Δx_d,policy||_2 [mm]",
    "intervention_rate": "보정량 > 0 인 정책 스텝 비율",
    "opt_failures": "제약 상·하한이 행동 한계(|Δ|<=4 mm)와 충돌해 만족 불가였던 정책 스텝 수 (포화 처리)",
    "controller_time_ms_mean": "필터 계산 시간 평균 [ms] (CPU, 정책 추론 시간과 분리)",
}

# 현재 환경에서 계측되지 않는(추가 계측 필요) 지표
NOT_YET_INSTRUMENTED = [
    "grasp_slip / 물체 이탈 (현재 펙이 갠트리에 용접되어 발생 불가)",
    "회전 정렬 오차 (갠트리에 회전 자유도 없음)",
    "관절 토크 한계 위반 (매니퓰레이터 모델 도입 후)",
    "복구 시도·성공 (복구 계층 미구현 — recovery=none 인 run 은 빈 값)",
    "행동 보정량·개입률·최적화 실패·제어기 계산시간: 보정 제어기가 있는 run 만 기록, 없으면 빈 값",
    "CBF 값의 에피소드 시계열·제약 residual (현재 스텝별 h_min 은 영상 오버레이에만 표시, CSV 미저장)",
    "CLF/NLF 값·변화량·slack (CLF/NLF 미구현)",
]
