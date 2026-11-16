# results/single_arm_reach — exp006 A 도달성 탐색 (2026-11-02)

모두 가정 치수 운동학 결과 (IK + 정적 충돌 + 회전 연속성 + 손목 카메라 가시성). 실기 측정·체결 성공 아님.
해석·가정·판정 기준은 `experiments/exp006_single_piper_real/README.md` 5 절.

| 폴더 | 관절 한계 | 손목 카메라 | 점 수 | 가능 점 | 시간 |
|---|---|---|---|---|---|
| sweep_d405_conservative_20261102 | MJCF ∩ SDK (J6 ±120°) | d405 가정 장착 | 2916 | 627 | 1931 s (8 프로세스) |
| sweep_nocam_conservative_20261102 | MJCF ∩ SDK | 없음 | 2916 | 630 | 2133 s (7) |
| sweep_nocam_mjcf_20261102 | MJCF (J6 ±180°) | 없음 | 2916 | 630 | 1741 s (7) |

| sweep_stool_flipped_d435_20261103 | MJCF ∩ SDK | d435 (공식 사양) | 1512 | 0 | 의자 뒤집기, 다리 0.24·0.28 m, 기울기 0·10·20° × 기우는 방향 3 |
| sweep_stool_edge_tilt_d435_20261103 | MJCF ∩ SDK | d435 | 2916 | 981 | 의자 좌판 26×26 cm 를 세움·기울임, 다리 0.24·0.28 m |

각 폴더: config.json (인자), points.jsonl (점마다 자세별 IK·충돌·회전각·카메라), summary.json (다리 길이 × 축 기울기 요약).
