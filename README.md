# CASIL — Contact Assembly Safe Imitation Learning

접촉 조립(펙 삽입)에서 모방학습 정책 + 안전 제약(CBF)·진행 제어(CLF/NLF)·복구 계층의 효과를 분리 검증하는 연구 코드.
현재 상태는 [STATUS.md](STATUS.md), 선정 근거는 [docs/](docs/) 참고.

## 설치

Windows (PowerShell):
```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -m pip install torch --index-url https://download.pytorch.org/whl/cu128
```
Ubuntu (bash):
```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python -m pip install torch --index-url https://download.pytorch.org/whl/cu128
```
아래 명령은 저장소 루트에서 실행한다 (`python` = 위 venv 의 python).

## 실행 순서

```bash
python scripts/check_env.py --out runs/check_env              # 1) 환경·센서·성공 판정·렌더링 검증
python scripts/gen_demos.py --n 400 --out data/peg_dev_v1    # 2) 스크립트 전문가 시연 생성 (생성 데이터)
python scripts/train_bc.py --experiment EXP-002 --seed 0 --set axes.policy_force_input=measured_ft   # 3) 학습 1개
python scripts/train_bc.py --resume runs/EXP-002/<run_id>    #    중단된 run 을 같은 run_id 로 이어서 학습
python scripts/evaluate.py --run runs/EXP-002/<run_id> --n 100   # 4) test 평가 (validation 기준 선택 checkpoint)
python scripts/run_batch_ft.py --seeds 0 1 2 --parallel 4    #    F/T 4조건 x seed 일괄 학습+평가
python scripts/evaluate.py --expert --experiment EXP-000 --n 100 # 전문가 참조 평가
python scripts/run_batch_ft.py --conds EXP-005=none EXP-006=measured_ft --extra "obs.exclude=[setpoint_lead]"   # 관측 ablation
python scripts/eval_filtered.py --experiment EXP-013 --base_run runs/EXP-002/<run_id> --filter cbf --f_lim 10 --gamma 0.3   # 보정 제어기 평가
python scripts/run_batch_filters.py --parallel 6             #    G3 필터 설정 7개 × EXP-002 의 run 전부
python scripts/record_episodes.py --run runs/EXP-013/<run_id> --k 1   # 첫 실패 에피소드 closed-loop 재실행 녹화
```

## 실험 관리 (`python -m casil.expman <command>`)

| 명령 | 역할 |
|---|---|
| `scan` | runs/**/manifest.json + registry/legacy/*.json 탐색, 상태와 판정 근거 출력 |
| `register-legacy --path <dir> --experiment <ID> [--kind ..] [--note ..]` | 표준 형식이 아닌 기존 결과를 **옮기지 않고** 참조 등록 (중복 등록 안 함) |
| `validate` | 로그 검증 → `reports/validation.json` (NaN, 부분 기록, 상태 불일치, 누락 파일, 축 불일치, git 재현성) |
| `aggregate` | `EXPERIMENTS.csv` 재생성 (lock + 원자적 교체, 집계기만 씀) |
| `report` | `EXPERIMENTS.csv` + `reports/index.html` + `reports/figs/*.png|svg` + `reports/meeting_summary.md` |

- 보고서 열기: `reports/index.html` 을 브라우저로 직접 연다 (웹서버·외부 CDN 불필요).
- 새 실험 등록: `experiments/registry.yaml` 에 experiment_id·질문·comparison_group·의도 축을 추가 → `train_bc.py --experiment <ID>` 로 실행하면
  `runs/<ID>/<run_id>/` 에 `config_resolved.yaml, manifest.json, heartbeat.json, train_metrics.csv, tb/, checkpoints/, evals/<eval_id>/, videos/, notes.md` 가 자동 생성된다.
  다른 학습 스크립트는 `casil.expman.run.RunContext` 와 `casil.eval.runner.evaluate` 를 쓰면 같은 형식이 된다.
- 식별자: `experiment_id`(구성) / `run_id = <exp>_s<seed>_<시각>_<rand>`(실행) / `eval_id = <run_id>__<split>__<step>`(평가). resume 은 같은 run_id 의 새 segment 로 기록된다.
- 사람이 쓰는 해석: `runs/**/notes.md`, `experiments/notes/<group>.md` (자동 갱신이 덮어쓰지 않음).
- 검증 테스트(synthetic fixture, 실제 결과와 분리): `python tests/test_expman.py`

## Git 에 포함/제외
포함: 코드, 설정, 스키마, `manifest.json`·`config_resolved.yaml`·`train_metrics.csv`·`evals/**`(에피소드 CSV 포함)·`notes.md`, 데이터 manifest, `EXPERIMENTS.csv`, `reports/`.
제외(.gitignore): `.venv`, `*.hdf5`, `checkpoints/`, `videos/`, `tb/`, `logs/`. 대용량 파일의 배포 방식은 STATUS.md 의 "GitHub 동기화" 항목 참고.
