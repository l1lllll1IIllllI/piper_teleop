#!/bin/bash
# Residual Copilot 환경에서, 다른 과제에서 학습한 copilot 을 끼워 돌린다 (보조를 잘못 골랐을 때의 성공률)
#   bash open_eval/rc_run_cross.sh <seed> <과제:보조과제> [<과제:보조과제> ...]     한 번에 넘긴 것들을 20 s 간격으로 같이 띄운다 (4 개 이하로)
ROOT=/home/user/woo/piper_teleop_ws/piper_teleop
SEED=$1; shift
cd $ROOT/third_party/Residual_Copilot || exit 1
T0=$(date +%s)
for pair in "$@"; do
  task=${pair%%:*}; ct=${pair##*:}
  name=${task}_kNNPilot_ResidualCopilot-from-${ct}_64_s${SEED}
  LD_PRELOAD=/lib/x86_64-linux-gnu/libgomp.so.1 .venv/bin/python ../../open_eval/rc_play_fusion.py --task $task --pilot kNNPilot --copilot ResidualCopilot --copilot-task $ct \
      --num_envs 64 --seed $SEED --headless --out $ROOT/open_eval/results/rc/$name.json > $ROOT/outputs/rc_cross/logs/$name.log 2>&1 &
  sleep 20
done
wait
for pair in "$@"; do
  task=${pair%%:*}; ct=${pair##*:}
  name=${task}_kNNPilot_ResidualCopilot-from-${ct}_64_s${SEED}
  echo "== $name"; grep -a "성공 [0-9]*/64\|Error\|error:\|Traceback\|size mismatch\|Failed to create" $ROOT/outputs/rc_cross/logs/$name.log | tail -3 | cut -c1-220
done
echo "걸린 시간 $(( ($(date +%s) - T0) / 60 )) 분"
