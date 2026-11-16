# results/single_arm_demo — exp006 C 영상→Piper 데이터 경로 (2026-11-03)

모두 **계획(운동학) 데이터**다. 실행·물리 접촉 검증 결과가 아니며, 배치·치수는 가정값(spec/layout_template.json 첫 구멍: 상판 세움, 구멍 (0.90, 0, 0.15) m)이다.
사람이 촬영한 영상은 아직 없다.

| 폴더·파일 | 내용 |
|---|---|
| **kinexp_candidate_h0_v2_20261103/** | **현재판.** 계획 관절 여유 0.07 rad + 시작 손목 각 여유 0.3 rad (D 단계 실행 감독과 맞춤). 20/20 사용 가능, 손목 범위 ±1.92 rad |
| **dataset_kinexp_v2_20261103.h5** (+ _norm_train.json, _manifest.json) | 현재판 데이터셋 (전문가 20, 공개 예제는 제외 기록만) |
| kinexp_candidate_h0_margin_20261103/ | 수정 중간판 — 여유만 넣고 시작 각 미수정 → 9/20 (정렬 중 손목 하한 IK 실패). 쓰지 말 것 |
| kinexp_candidate_h0_20261103/ (수정 전) | 운동학 전문가 기준선 20 에피소드 (3 바퀴 가정). 20/20 사용 가능, 로봇 재파지 중앙 5 회, 시간 배율 k ≈ 2.9 |
| public_ikea_lack_dev3_qc_20261103/ | 공개 IKEA ASM Lack dev3 손 추출 결과에 사람 영상 경로 적용 — 마커·라벨 없음 → 미보정·라벨 없음으로 **제외** (품질 보고만). 개발 확인용, 사용자 데이터와 섞지 않음 |
| dataset_kinexp_20261103.h5 | 위 둘을 모은 single_arm_demo 1.0 (h5 에는 전문가 20 만; 공개 예제는 manifest 에 제외 이유와 함께) |
| dataset_kinexp_20261103_norm_train.json | 정규화 통계 — train split 10 에피소드만 |
| dataset_kinexp_20261103_manifest.json | 에피소드별 출처·split·제외 이유, 출처 × split 비교 지표 |

npz·h5 는 .gitignore 대상.
