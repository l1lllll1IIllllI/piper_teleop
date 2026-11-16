# 평가 기록 요약 (casil-eval 1.0)

출처 × split × 설정 별. 출처·설정을 합친 값 없음. '—' = 측정·판정 안 함 (또는 그 기록에 해당 칸 없음).

| 출처/split/설정 | 에피소드 | 에피소드 성공 | 구멍 맞물림 | 구멍 완전 체결 | 판정자 | 손상 | 실패 유형 | 안전층 개입률(중앙) | 추론 p95 ms(중앙) | IK 실패(중앙) | 나사 토크 시뮬 진단 최대(중앙) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| human_video/unsplit/- | 1 | — | — | — | — | — | — | — | — | — | — |
| kinematic_expert/unsplit/kinexp_candidate_h0_v2_20261103|layout_template.json:horizontal_0.90m_z0.15 | 20 | — | — | — | — | — | — | — | — | 0 | — |
| real_robot_dry_run/unsplit/open_loop_replay | 1 | — | — | — | — | — | — | 0 | 0 | — | — |
| sim_t4/heldout/heldout_skill_diffs0_ddim50_exec8_snap_lift15 | 48 | 47/48 (0.98) [0.891–0.996] | 191/192 (0.99) [0.971–0.999] | 190/192 (0.99) [0.963–0.997] | sim_privileged | 0/192 (0.00) [0.0–0.02] | {"timeout": 1, "not_engaged": 1} | — | — | — | — |
| sim_t4/heldout/heldout_skill_diffs0_ddim50_exec8_snap_lift15_tcbf12 | 48 | 46/48 (0.96) [0.86–0.988] | 190/192 (0.99) [0.963–0.997] | 190/192 (0.99) [0.963–0.997] | sim_privileged | 0/192 (0.00) [0.0–0.02] | {"not_engaged": 2} | 0.009 | — | — | 0.52 |
| sim_t4/val/val_skill_diffs0_ddim20_exec8_snap_lift15 | 24 | 16/24 (0.67) [0.467–0.82] | 96/96 (1.00) [0.962–1.0] | 88/96 (0.92) [0.844–0.957] | sim_privileged | 0/96 (0.00) [0.0–0.038] | {"released_early": 7, "timeout": 1} | — | — | — | 0.524 |
| sim_t4/val/val_skill_diffs0_ddim30_exec8_snap_lift15 | 24 | 23/24 (0.96) [0.798–0.993] | 96/96 (1.00) [0.962–1.0] | 95/96 (0.99) [0.943–0.998] | sim_privileged | 0/96 (0.00) [0.0–0.038] | {"released_early": 1} | — | — | — | 0.5205 |
| sim_t4/val/val_skill_diffs0_ddim50_exec8_snap_lift15_rerun | 24 | 22/24 (0.92) [0.742–0.977] | 95/96 (0.99) [0.943–0.998] | 94/96 (0.98) [0.927–0.994] | sim_privileged | 0/96 (0.00) [0.0–0.038] | {"timeout": 1, "not_engaged": 1} | — | — | — | 0.526 |
