# exp006 단일 Piper 실기 준비 — 최종 정리 (2026-11-03)

지시문(2026-11-02)의 최종 산출물 1–7 에 답한다. 상세 근거는 [README.md](README.md) 절 번호로 연결한다.
**사람 조립 영상·실측값·Xavier·LAN·실제 SDK 실행은 아직 없다.** 모든 수치는 시뮬·합성·가정 치수·같은 PC 루프백 결과다.
실기에 이동 명령을 보내는 코드는 만들지 않았다.

## 1. 현재 구현 상태와 재사용 범위 (README 1 절)
| 구성 | 상태 | 단일 팔 실기에 쓰는 방법 |
|---|---|---|
| 손 추출 (MediaPipe + MoGe-2) | 동작. 축척 보정·물체 추정 없음 | 그대로. 축척은 새 마커 보정(calib.py)으로 |
| 리타게팅 (양팔, 가정 좌표) | 동작. 외부 보정 아님 | IK 기법만. 새 경로는 구멍 기준 다리 궤적 (video2piper·robot_plan) |
| 깊이 부품 추정 | 고정 외부 카메라 시뮬 전용 | 아이디어만 |
| 양팔 장면·T4·Diffusion 정책 | 시뮬 성공률은 양팔·특정 배치 결과 | 구조·학습 코드 재사용. 관측·행동은 실기 신호로 다시 정의 |
| 손목 토크 CBF 1.2 N·m | 시뮬 서보 모델 값 | 실기에 넣지 않음. 실측 뒤 다시 정함 |

## 2. 새 단일 팔 실험 설정과 도달성 검사 (README 2–5 절)
- 제품·장비 명세: `spec/products.json`, `spec/rig_assumptions.json`. 값마다 확인 상태와 출처를 적었다.
- **같은 높이 베이스에서 상판을 뒤집어 위에서 끼우는 방식은 불가하다.** 2026-11-03 에 제품이 의자(다리 약 25 cm)로 정정된 뒤에도 0/1512 점이다. 원인은 손목 J5 ±70° 한계다.
- 상판(좌판)을 세우거나 15–45° 기울이면 가능하다. 의자 기준 구멍 수평 거리는 0.30–0.95 m, 테이블 기준은 0.45–1.0 m 다.
- 손목 D435 는 최소 거리 0.3 m 때문에 다리가 짧으면(0.24 m) 삽입 전 자세에서 구멍 깊이를 못 잰다. 고정 카메라로 재는 것을 권한다.
- 한 번 쥐고 돌릴 수 있는 각은 SDK 손목 한계 ±120° 면 240° (1 바퀴에 재파지 1 회), MJCF ±180° 면 360° 다.
- 동축으로 쥔 동안 손목 카메라는 구멍 중심을 못 본다. 구멍은 쥐기 전에 잰다.
- 실제 배치 검사: `python experiments/exp006_single_piper_real/analysis_scripts/reach_check.py <layout.json>` (양식 `spec/layout_template.json`).

## 3. 촬영·보정 가이드 (README 7 절)
- [capture_guide.md](capture_guide.md): 테이크 1 개 = 다리 1 개를 끝까지 조립한다. 상판은 로봇 실험과 같은 자세로 고정한다.
- 기준 마커는 AprilTag 12 cm 이상이다. 구멍 위치는 마커 좌표에서 잰다.
- 장치 타임스탬프를 남기고, 세션(그룹) 단위로 학습·검증·최종평가를 나눈다. 실패·재파지·가림도 라벨로 기록한다.
- 촬영 직후 검사: `video_qc.py` → `video_split.py`.

## 4. 영상→Piper→학습 데이터 코드와 검증 (README 8 절)
- 경로: 보정(calib) → 다리 궤적(video2piper) → Piper 계획·재파지·검사·시간 정렬(robot_plan) → 데이터셋(demo_dataset).
  - 출처 표시, 그룹 분할, train 만 정규화한다.
  - 운동학 전문가 기준선(kin_expert)이 같은 경로를 지난다.
- 검증 (합성 정답):
  - 다리 회전각 오차 중앙 5.3° — 손 고쳐 잡기마다 누적되는 한계가 있다
  - 진행량 1.2 mm
  - 깊이 축척 보정을 빼면 구속 잔차가 104 mm 로 드러난다
  - 제외 규칙 동작
- 전문가 기준선 20/20 은 계획이다 (`results/single_arm_demo/kinexp_candidate_h0_v2_20261103`). 공개 영상 예제는 미보정·라벨 없음으로 제외됐다.

## 5. Xavier 오프라인 배포와 PC 추론 연결 (README 9 절, deploy/README.md)
- 메시지 'casil-piper-msg 1', 실행 감독(오래된 관측·지연·한계·통신 두절), dry-run 실행기, 읽기 전용 SDK 백엔드, 현장 도구를 만들었다.
- numpy 정책 런타임은 PyTorch 없이 돌고, torch 와의 차이는 1e-5 이내다.
- 묶음: `C:\Users\PC\Desktop\Claude\xavier_bundle_20261103b`. 설치 순서는 그 안의 `BUNDLE_README.md` 에 있다.
- 지연 (PC, 단일 팔): DDIM 50 은 CPU 237 ms (p95 278), DDIM 30 은 142 ms (p95 167) 다.
- val 재검증: DDIM 30 은 23/24 로 후보, DDIM 20 은 16/24 로 탈락이다.

## 6. 평가와 기록 (README 10 절)
- 공통 평가 기록 casil-eval 1.0: 판정자 필수, 시뮬·실측 나사 토크 분리, 출처·설정별 집계.
- 실기 시험지(`spec/real_trial_template.json`)에 판정 절차가 들어 있다.
- 토크 검증 공통 시간축은 원래·적용 명령, 예측·관측 손목 토크, 개입, 나사 토크(시뮬 진단 / 실측)를 담는다.
- 기존 결과 190 기록을 변환했다: `results/eval_records/exp006_e_20261103/summary.md`.

## 7. 실제 실험 전에 필요한 입력·측정 (한 번에)
2026-11-03 받은 것: FLISAT·MAMMUT 의자 치수 그림, 손목 카메라 D435, PC 직접 제어 가능. Piper 항목(4)은 여전히 미확인.
1. UTTER 실물이 테이블인지 의자인지, 각 실물의 라벨 번호.
2. 제품마다 다음 치수:
   - 상판 두께
   - 모서리→구멍 중심 거리 (두 방향)
   - 구멍 입구 지름·깊이
   - 다리 끝 단면 (원형 지름 / 사각 폭)
   - 상판 면→다리 끝 길이
   - 스터드·나사 규격과 길이
   - 손으로 끝까지 조일 때 회전 수
   - (있으면) 체결 토크 렌치 값
3. 지그 계획: 상판을 세울지 기울일지, 가능한 각도·구멍 높이, 베이스→구멍 거리 (도달성 결과의 0.45–1.0 m 범위 참고).
4. Piper: 펌웨어 버전, SDK 로 읽은 관절 한계(특히 J6), 쓰려는 제어 모드, 그리퍼 모델·손가락 길이·힘 설정 범위.
5. 손목 D435 장착 위치(link6 플랜지 기준 mm)·방향과 사진. 고정 카메라를 둔다면 기종과 위치.
5-1. 의자 다리: 좌판 아래 결합 위치(모서리에서 거리), 다리 기울기 각, 다리 끝 지름 (MAMMUT 은 끝이 굵어 손가락 70 mm 안에 드는지).
5-2. PC 직접 제어 시: Ubuntu 를 쓸 수 있는지, 아니면 Windows 에서 CAN 을 시도할지, CAN 어댑터 종류.
6. 베이스와 작업면 높이 차가 정말 0 인지, 작업면 크기와 베이스 둘레 여유.
7. Xavier:
   - `verify.json` (묶음 설치 결과)
   - pip 유무
   - CAN 어댑터 종류와 인식 여부
   - PC 와 유선 LAN 연결 가능 여부
8. 사람 영상 촬영 카메라 기종과 RGB-D 기록 가능 여부.

## 8. 다음에 실행할 명령 (순서대로)
```
# PC — 실측 배치 검사 (spec/layout_template.json 을 복사해 실측값 입력, measured: true)
python experiments/exp006_single_piper_real/analysis_scripts/reach_check.py <my_layout.json>
# Xavier — 묶음 설치·점검 (USB 로 옮긴 뒤)
bash install_xavier.sh
python3 verify_xavier.py > verify.json
# Xavier — 팔 상태 읽기 (CAN 활성화는 사용자가: piper-can activate can0 1000000)
python3 code/deploy/tools/state_read.py --backend sdk --can can0 --seconds 10 --out state.jsonl
python3 code/deploy/tools/command_preview.py --traj <에피소드.npz> --backend sdk --steps 50
# PC — 촬영 뒤 품질 검사·분할
python experiments/exp006_single_piper_real/analysis_scripts/video_qc.py <user_video 폴더> --out results/video_qc/<날짜> --hands
python experiments/exp006_single_piper_real/analysis_scripts/video_split.py <user_video 폴더> --frozen <user_video>/frozen_test.json --out results/video_qc/<날짜>/split.json --qc results/video_qc/<날짜>/qc_summary.json
```
실제 이동 명령 단계는 위 결과(관절 부호·영점, 지연, 배치 검사)를 확인한 뒤 따로 정한다.
