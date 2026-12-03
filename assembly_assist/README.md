# assembly_assist: 교시 보조 (집기 → 맞추기 → 조이기), 시뮬레이션

양팔 PiPER 와 UTTER 다리 하나로, 조작자가 손의 큰 움직임만 주면 로봇이 다리 집기 · 소켓에 맞추기 · 나사 조이기를 넘겨받는 흐름을 MuJoCo 에서 돌린다.
결과와 한계는 [docs/ASSEMBLY_ASSIST_REPORT_KR.md](../docs/ASSEMBLY_ASSIST_REPORT_KR.md) 에 있다.

**이 폴더의 코드는 시뮬레이션만 움직인다. 실제 로봇으로 지령을 보내는 부분은 없다.**

## 준비

```bash
bash assembly_assist/plugin/build.sh          # 나사 형상 접촉 플러그인 (libthread_sdf.so)
bash scripts/fetch_piper_mujoco_model.sh      # 공개 PiPER 모델 (third_party/, 이미 받았으면 생략)
```

- `~/teleop_env`: mujoco, numpy, opencv, matplotlib
- `~/teleop_env_wilor`: torch, transformers (SAM 2.1 `facebook/sam2.1-hiera-base-plus` 가 미리 받아져 있어야 한다. `leg_vision.py` 의 `SAM_PY`)

## 실행

```bash
cd assembly_assist
# 전체 흐름 한 번 (다리 위치 · 놓인 각 · 소켓 오차를 seed 로 무작위)
MUJOCO_GL=egl ~/teleop_env/bin/python teach_assist.py --seed 236 --rand-all --print 200
# 조이기만 (다리를 쥐고 소켓 위에 든 상태에서 시작). LEG_YAW = 나사산 위상 (deg), 인자 = 소켓 위치 오차 (mm)
LEG_YAW=225 MUJOCO_GL=egl ~/teleop_env/bin/python eval_screw.py out.json 5 5
# 영상
MUJOCO_GL=egl ~/teleop_env/bin/python record_teach.py --seed 236 --off -4.7 3.5 --yaw 331 --speed 4 --out demo.mp4
# 보고서 그림 (평가 JSON 이 든 폴더 → 그림 폴더)
~/teleop_env/bin/python make_report_figs.py <data> <out>
```

카메라 (SAM) 를 쓰는 실행은 한 번에 10 개까지만 병렬로 돌린다.

## 파일

| 파일 | 하는 일 |
|---|---|
| `teach_assist.py` | 전체 흐름: reach → pick → carry → approach → insert → release. 조작자 대역 (`Operator`) |
| `piper_bimanual.py` | 맞추기 · 조이기 실행: 힘 추정, 옆 힘 따라가기, 감싼 채 손 되돌리기, 감시-되잡기, 물리기 전에는 왼손이 다리 윗부분을 받치기 (`LeftSupport`) |
| `engage_skill.py` | 동작의 상태 기계: land · sink · settle · screw · seek · search · unjam |
| `leg_vision.py` | RGB-D 한 대로 다리 재기 (SAM 2.1 + depth 원기둥 맞춤), 거친 위치에서 찾기 |
| `hand_force.py` | 관절 토크로 손끝 힘 추정 |
| `piper_scene.py`, `piper_engage.py` | 장면 (양팔, 상판, 다리, 카메라) 과 시작 상태 |
| `plugin/thread_sdf.c` | 나사 형상의 SDF 접촉 (MuJoCo 플러그인) |
| `eval_screw.py`, `record_teach.py`, `make_report_figs.py` | 평가, 영상, 그림 |
| `g1_operator.py` | 공개 원격조작 시연 (G1 UTTER) 에서 손 궤적과 단계별 시간을 뽑아 보는 분석 |
| `sam_server.py` | SAM 2.1 분할 서버 (다른 Python 환경에서 파이프로 주고받음) |

## 주요 설정 (환경 변수로 바꿔 시험할 수 있다)

| 이름 | 기본값 | 뜻 |
|---|---|---|
| `UTTER_DIMS` | `cam` | 나사 · 소켓 · 다리 치수의 출처. `cam` = 카메라 영상에서 잰 값 (보고서 5.1 ~ 5.3 의 수치), `ruler` = 자로 잰 값 + 공개 STL 의 나사 (보고서 5.4. 소켓 블록의 폭 · 높이는 가정값) |
| `START_AZ` | 30 | 다리를 내려놓을 때의 손 방위각 (deg). 팔의 관절 여유가 가장 큰 곳 |
| `SEEK` | 0.5 | 물리기 전 범위 끝에서 거꾸로 돌려 보는 최대 바퀴. 0 이면 하지 않음 |
| `CAGE` | 0.006 | 다시 쥘 때 손가락을 다리 굵기보다 양쪽으로 벌리는 틈 (m) |
| `RETREAT` | 0.004 | 되돌아가는 동안 손을 툴 축 뒤로 빼는 거리 (m) |
| `GRIP_OUT` | 0.016 | 다리를 접촉면 가운데보다 손끝 쪽에서 쥐는 거리 (m) |
| `V_JOINT` | 60 | 되돌아갈 때 관절 지령의 빠르기 한계 (deg/s) |
| `LEAN_CATCH` | 3.5 | 놓아 둔 다리가 이만큼 기울면 되잡음 (deg) |
| `F_SINK`, `F_PRE` | 1.5, 2.0 | 가라앉힐 때 / 물리기 전 돌릴 때 옆 힘을 따라가기 시작하는 크기 (N) |
| `FINGER_TC` | 0.004 | 두 손가락을 묶는 구속의 시상수 (s) |
| `SUPPORT` | 1 | 나사가 물리기 전에 오른손이 고쳐 쥘 때, 왼손이 상판을 놓고 다리 윗부분을 쥐어 준다. 0 이면 하지 않음. **전체 흐름 (`teach_assist.py`, `record_teach.py`) 에서는 이 값과 상관없이 꺼져 있고 `--support` 로 켠다** (전체 흐름에서는 아직 나빠짐: 보고서 5.3) |
| `SKILL_TIMEOUT` | 240 (받치기를 끄면 180) | 맞추기 · 조이기를 그만두는 시간 (s) |
| `SUP_AXIS`, `SUP_PRESS`, `CAGE_SUP` | 0, 0, `CAGE` | 받치기의 시험용 설정 (받친 다리는 다리 축 위를 쥐기, 왼손이 쥔 뒤 내려 누르는 양 m, 받치는 동안 오른손가락을 벌리는 틈 m). 효과를 확인하지 못해 꺼 둠 |
