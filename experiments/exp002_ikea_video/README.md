# exp002 — IKEA 조립 영상 → 양손 3D 궤적 (Windows 네이티브 베이스라인, 2026-10-28)

## 데이터 (개발용 — held-out 아님)
- IKEA ASM (CC BY-NC 4.0) `Lack_Side_Table/0007_black_table_02_01_2019_08_16_13_18`, dev3(정면 위쪽) RGB 1920×1080, 25 fps, 78 s.
  사람이 뒤집은 상판에 다리를 돌려 끼우는 장면 (UTTER 과제와 같은 동작).
- 63 GB 묶음 zip 에서 HTTP Range(remotezip)로 이 영상(89.6 MB)만 추출. 카메라 내부 파라미터 `ColorIns.txt` (fx=fy=1081.37).
- 정답: IKEA ASM 수작업 pose2d(COCO 17 몸 관절, 손목 포함) + pose3d(cm, dev3 카메라 좌표 — 투영해 2D 정답과 일치 확인) **22 프레임**.

## 방법 (`casil/video/hand_extract.py`, `scripts/process_ikea_video.py`)
MediaPipe Hand Landmarker(양손, 자동 관심 영역 확대) → MoGe-2 ViT-L metric 깊이(손목 주변 중앙값, 깊이 A) + 손 크기 기반 평행이동(깊이 B, 교차 확인)
→ 카메라 좌표 21 관절 3D, 손목 자세(공식 clip_io 정의), 신뢰도, 결측 NaN. 중력 = MoGe 점군 최대 수평면 법선. 좌우는 직전 위치로 일관성 교정.
물체 6D 자세·접촉은 **미구현(missing 으로 저장)**.

## 결과 (`lack_side_0007_dev3/metrics.json`, 978 프레임 @12.5 fps, 처리 약 5 분)
| 지표 | 왼손 | 오른손 | 종류 |
|---|---|---|---|
| 검출 비율(전체 프레임) | 0.86 | 0.86 | 프록시 |
| 정답 프레임 검출률 | 0.73 | 0.73 | 정답 대비 |
| 손목 2D 오차 중앙값 | 5.7 px | 6.4 px | 정답 대비 |
| 손목 3D 오차 중앙값 (깊이 A) | 35.6 cm | 28.8 cm | 정답 대비 |
| 손목 3D 오차 중앙값 (깊이 B) | 62.6 cm | 56.6 cm | 정답 대비 |
| 깊이 오차 중앙값 (A) | −34.5 cm | −28.1 cm | 정답 대비 |
| 좌우 라벨 뒤바뀜 | 1/16 | 0/16 | 정답 대비 |
- **3D 오차의 주원인 = MoGe-2 깊이 축척**: 정답/추정 깊이비 중앙값 1.14 (IQR 1.12–1.17, 32 쌍)로 일정.
  진단용으로 정답에서 구한 축척 하나를 적용하면 3D 오차 중앙값 32.5 → 5.7 cm (p90 16.8 cm) — **정답을 쓴 상한이며 성능으로 보고하지 않음**.
  → 실사용에는 metric 보정 필요: (실기) RealSense 깊이, (RGB 영상) 길이를 아는 물체 1 개(예: Lack 상판 55 cm)로 축척 결정 — 미구현.
- 손 2D 는 몸 관절 손목 정답과 정의가 약간 다름(MANO 손목 vs COCO 손목) → 수 px 차이는 정의 차이 포함.

## 산출물
`human_data.npz`(프레임별 timestamp·양손 3D·손목 자세·2D·신뢰도·유효 플래그·깊이 A/B, object_pose/contact = NaN(missing)),
`clip/`(EgoInfinity 클립 형식 + rgb.mp4 → Piper 리타게팅 입력), `overlay.mp4`, `traj3d_timeline.png`, `gt_rows.json`, `metrics.json`, `run_info.json`
- 재현: `python scripts/process_ikea_video.py --video <avi> --intrinsics <ColorIns.txt> --pose_gt <dev3> --out <dir>`
