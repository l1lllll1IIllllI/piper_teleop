#!/bin/bash
# 4 단계 (2026-11-18): 처음 보는 시험 위치 100곳 (820000–) 평가. 학습기마다 따로 저장.
#   TAG=g1lat10 CONDS=none_all,... DIST=1.0 ROT=0 WORKERS=10 bash run_stage4_eval.sh
#   CONDS 항목은 <cond>_<all|eq>; seed 는 all 이면 0 1 2, eq 면 0 만.
cd "$(dirname "$0")"
export CASIL_PIPER_TELEOP=/home/robot/piper_teleop MUJOCO_GL=egl
PY=$HOME/casil_env/bin/python
for arch in ${ARCHS:-mlp act dp}; do
  P=""
  for cv in ${CONDS//,/ }; do
    S="0 1 2"; [[ $cv == *_eq ]] && S="0"
    for s in $S; do P="$P,${cv}_${TAG}_${arch}_s${s}"; done
  done
  echo "[$(date +%H:%M:%S)] 시험 평가 $TAG · $arch"
  $PY eval_insert_policy.py --policies "${P#,}" --deploy off --n 100 --seed0 820000 --workers ${WORKERS:-10} \
      --disturb ${DIST:-0} --rot ${ROT:-0} --out $HOME/casil/results/exp007/insert_policy_test_${OUTTAG:-$TAG}_${arch}.json
done
echo "[$(date +%H:%M:%S)] 시험 평가 끝 ($TAG)"
