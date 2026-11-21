# 발표 자료 미디어 (2026-11-17)

시뮬 영상 원본과 렌더 스크립트: `~/casil/results/exp007/videos/`, `~/casil/experiments/exp007_g1_ikea_dual_piper/analysis_scripts/render_{insert,twist}_video.py`

| 파일 | 내용 |
|---|---|
| sim_insert_compare_side.webm / _still.png | 같은 사람 궤적(seed 810005, 궤적 #5, 조준 4 mm, 손목 보정)에서 보조 없음 · 명령 수준 CBF · 실측 상태 깔때기+속도 제한 비교 (실패 · 실패 · 성공) |
| sim_insert_overview.webm / _still.png | 같은 에피소드의 전체 장면 (실측 상태 깔때기 + 속도 제한) |
| sim_twist_demo.webm / _still.png | 학습 데이터용 조이기 시연 (StatTwist, seed 800008, 완전 체결, 8배속) |
| fig_gap / fig_speed / fig_eps / fig_budget .png | 결과 그림 (PDF는 reports/figures/deck/) |
| eq_cbf / eq_actual / geom_cbf / geom_actual / il_rl .png | CBF-QP 유도 수식·도식, 학습 구조 비교 |
| system_architecture_v3.png | 전체 아키텍처 |
| policy_compare_alone.webm / _still.png | 가이드 없음 · 명령 가이드 · 실제 위치 가이드 데모(각 69개)로 배운 세 로봇이 처음 보는 위치(seed 810004)에서 혼자 꽂기 (실패 · 실패 · 성공) |
| learning_story.webm / learning_story_*.png | 로봇 팔이 배우는 과정 한 편: IKEA-ASM 사람 손 영상 → 그 손으로 만든 로봇 데모(가이드 없음 실패 · 실제 위치 가이드 성공) → 600번 중 440개 데모 모으기 → 학습 곡선 → 학습 단계별 혼자 꽂기. 스크립트 `render_learning_story.py` |
| g1gap_story.webm / g1gap_story_*.png | 실제 로봇은 명령대로 안 간다: G1 IKEA 데이터의 명령 vs 실제 손끝 → 시뮬 PiPER 에 넣는 방법 → 같은 시작 위치에서 어긋남 없음 / 옆만 / 옆+회전 (가이드 멈춤) → 크기별 40번 시범 → 정리. 스크립트 `render_g1gap_story.py` |
