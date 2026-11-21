#!/bin/bash
# 잔차 보조자 (Residual Copilot 기준선) 학습 두 개 — exp007, 2026-11-18. 시뮬 전용.
# ablation_pilot.py (작업자 16) 가 끝나길 기다렸다가 시작 (CPU 몫: 이 둘 합쳐 환경 프로세스 8 개 = 4 + 4).
#   gap0: G1 어긋남 없음 / gap1: G1 어긋남 배율 1.0, 회전 성분 없음
# 예산: 각 7 시간 또는 환경 200 만 걸음 중 먼저 닿는 쪽. 결과: ~/casil/runs/exp007_copilot_<tag>/ (train_log.json · episodes.jsonl · *.pt)
cd "$(dirname "$0")"
export CASIL_PIPER_TELEOP=$HOME/piper_teleop MUJOCO_GL=egl
PY=$HOME/casil_env/bin/python
RUNS=$HOME/casil/runs
while pgrep -f '^[^ ]*python[^ ]* ablation_pilot\.py' > /dev/null; do sleep 60; done
echo "$(date '+%F %T') ablation_pilot 끝 → 학습 시작"
COMMON="--envs 4 --hours 7 --max_steps 2000000 --horizon 256 --resume 1"
nohup $PY train_residual_copilot.py --tag gap0 $COMMON > $RUNS/exp007_copilot_gap0.log 2>&1 &
nohup $PY train_residual_copilot.py --tag gap1 $COMMON --disturb 1.0 --rot 0 > $RUNS/exp007_copilot_gap1.log 2>&1 &
wait
echo "$(date '+%F %T') 학습 둘 다 끝"
