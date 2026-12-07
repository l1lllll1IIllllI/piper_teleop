#!/bin/bash
# 그림 1 의 ② 단계 판단 VLM (SmolVLM2 500M) 학습: 두 가지를 차례로 돌린다
#   1 vlm_step        영상 3 장 (2 초 전, 1 초 전, 지금) 을 보고 단계를 답함  (본 모델)
#   2 vlm_step_1img   영상 1 장만 보고 답함                                   (지난 장면이 도움이 되는지)
# 각 학습은 먼저 "학습 전의 VLM 그대로" 를 평가해 찍고, epoch 마다 검증 결과를 찍는다.
# 화면 내용은 vt_model/runs/<이름>/train.log 에도 남는다. 멈추려면 Ctrl+C.
# 쓰는 법:  ./vt_model/run_vlm_step.sh [epoch 수, 기본 10]
cd "$(dirname "$0")/.."
PY=~/lerobot_env/bin/python
E=${1:-10}
N=2
i=0
run() {
  name=$1; shift; i=$((i + 1))
  mkdir -p vt_model/runs/$name
  $PY -I vt_model/train_step_vlm.py --out vt_model/runs/$name --epochs $E --run-index $i --run-total $N "$@" 2>&1 \
    | grep --line-buffered -v -i "UserWarning\|warnings.warn\|FutureWarning" | tee vt_model/runs/$name/train.log
}
run vlm_step --images 3
run vlm_step_1img --images 1
echo "모든 학습 끝: $(date)" | tee vt_model/runs/DONE_vlm
