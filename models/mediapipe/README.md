# MediaPipe Hand Landmarker 모델 (각 PC 에서 직접 받기)

이 폴더에 `hand_landmarker.task` 가 있어야 다음이 돌아갑니다.
- `casil/teleop_sim/virtual_realsense.py`: 가상 카메라에서 원본 HumanTracker 를 돌릴 때 쓰는 mediapipe tasks 대역
  - 테스트 `test_upstream_human_tracker_runs_unmodified_on_virtual_camera_and_tracks_displacement`
- `casil/video/hand_extract.py`
- `casil/single_arm/video_qc.py`

모델 파일은 저장소에 올리지 않습니다. 재배포 라이선스 문구를 공식 자료에서 확인하지 못했기 때문입니다.

## 받는 법 (Linux)

```bash
mkdir -p models/mediapipe
wget -O models/mediapipe/hand_landmarker.task https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task
sha256sum models/mediapipe/hand_landmarker.task
```

- 다운로드 주소: Google MediaPipe Hand Landmarker 문서 (developers.google.com/edge/mediapipe/solutions/vision/hand_landmarker) 의 float16 latest 주소입니다.
- 이전 실험(Windows)에서 쓴 파일:
  - 크기: 7,819,105 바이트
  - SHA-256: `FBC2A30080C3C557093B5DDFC334698132EB341044CCEE322CCF8BCF3607CDE1`
- 해시가 다를 때:
  - `latest` 주소의 내용이 바뀐 것입니다.
  - 테스트는 돌아가도, 손 추적 수치가 이전 결과와 조금 달라질 수 있습니다.

`mediapipe` 패키지도 필요합니다. Windows 실험 환경은 mediapipe 1.2.0 (tasks API) 이었습니다.
