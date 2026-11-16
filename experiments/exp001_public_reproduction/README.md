# exp001 — EgoInfinity 공개 예제 재현 (Experiment A, 2026-10-28)

## 무엇을 재현했나 / 안 했나
- **재현함**: 공식 저장소에 포함된 예제 클립 `retarget/examples/-QALmP1nHtM_678.2_682.2`(손 복원 완료 상태: 카메라 좌표 MANO 21 관절 `hand_joints.bin`, `hand_meta.json`, `scene.json`(초점거리·중력·FPS), 배경용 `depth.mp4`)
  → 공식 `retarget/scripts/test.py`(수정 없음) → 공식 로봇 4종(franka 양팔 FR3, g1, robonaut2, xlerobot) 관절 궤적 + MuJoCo 오프스크린 영상 + 지표.
- **재현 안 함**: RGB 영상 → 깊이(MoGe-2)·중력(GeoCalib)·손 복원(YOLO+WiLoR+MANO)·물체(SAM3/SAM2/SAM 3D) 단계.
  막힌 이유: MANO 모델은 개인 등록·동의 필요(사용자 조치), SAM3.1 가중치는 HF 접근 승인 필요, WiLoR 렌더러·SAM 워커는 EGL·유닉스 소켓 등 Linux 전제, WSL2 는 이 PC 에서 가상화가 꺼져 시작 불가.
- Piper 는 공식 지원 로봇이 아님 (exp003 에서 별도 구현 예정).

## 실행 환경·명령
- Windows 11 네이티브, `casil/.venv` (Python 3.12.10, torch 2.11.0+cu128, MuJoCo 3.17.0) — 공식 고정 버전(MuJoCo 3.6.0, torch 2.4.1, Python 3.10)과 다름
- 코드: `third_party/EgoInfinity_src/EgoInfinity-main` (main 브랜치 zip, sha256 은 `_download_manifest.json`)
- Windows 필수 우회: `PYTHONUTF8=1` (공식 코드가 MJCF 를 `read_text()` 기본 인코딩(cp949)으로 읽어 franka 에서 `UnicodeDecodeError` — `run_franka_fail_cp949.log`)
- 재현 명령: `python scripts/run_public_demo.py [--rep N]`

## 결과 (IK 수렴률 = 63 프레임 중 손목 목표에 수렴한 비율, 양손 평균)
| 로봇 | 첫 실행(콘솔 기록만) | 기본 실행 | rep1 | rep2 | rep3 | 범위 |
|---|---|---|---|---|---|---|
| franka (양팔 FR3) | — (cp949 실패) | 1.000 | 1.000 | 0.992 | 0.944 | 0.94–1.00 |
| g1 | 0.833 | 0.992 | 0.937 | 1.000 | 0.754 | 0.75–1.00 |
| robonaut2 | 0.857 | 1.000 | 0.929 | 0.984 | 1.000 | 0.86–1.00 |
| xlerobot | 0.230 | 0.286 | 0.222 | 0.246 | 0.294 | 0.22–0.29 |
- **재현성 주의**: 같은 입력·같은 코드로도 실행마다 결과가 다름(g1 최대 25 %p). 루트 프레임 추정기(flow matching)가 표본을 뽑고 시드를 고정하지 않음. 첫 실행 파일은 이후 실행에 덮어써져 콘솔 값만 남음.
- 기본 실행 franka 수렴 프레임 평균 손목 오차: 위치 왼 5.2 mm / 오 3.2 mm, 자세 7.0 / 4.5 mrad (`summary.json`, 각 `rep*/summary.json`)
- **지표의 의미**: 로봇 IK 가 '추정된 손목 궤적을 로봇 기준으로 옮긴 목표'를 얼마나 따라갔는지(내부 지표). 사람 손 정답 대비 정확도가 아니며, 물체 조작·조립 성공과 무관.

## 산출물
`<robot>/trajectory.npz`(팔 7 관절·손가락 관절, FPS), `root_frames.npz`, `input_viz.mp4`(입력 위 손목 궤적·루트 프레임), `robot_sim.mp4`(MuJoCo 렌더), `metrics.npz`, `run_<robot>.log`
