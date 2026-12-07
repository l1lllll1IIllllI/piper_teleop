#!/bin/bash
# 비전 교시 모델 밤샘 학습: 여섯 가지를 차례로 돌린다
#   1 full          영상 + 망가뜨린 사람 명령  (본 모델)
#   2 no_image      영상 없이                  (영상이 도움이 되는지)
#   3 policy_only   사람 명령 없이             (모델 혼자 하는 기준선)
#   4 full_seed1    본 모델, 다른 seed         (결과가 흔들리는 정도)
#   5 full_val01    본 모델, 검증 episode 를 0, 1 로 바꿈 (특정 episode 에 맞은 결과가 아닌지)
#   6 full_real     본 모델, 잡음을 HO-Cap 에서 잰 실제 손 추정 오차로 바꿈
# 화면에 나오는 내용은 vt_model/runs/<이름>/train.log 에도 남는다. 멈추려면 Ctrl+C.
# 쓰는 법:  ./vt_model/run_overnight.sh [epoch 수, 기본 150]
cd "$(dirname "$0")/.."
PY=~/lerobot_env/bin/python
E=${1:-150}
N=6
i=0
run() {
  name=$1; shift; i=$((i + 1))
  mkdir -p vt_model/runs/$name
  $PY -I vt_model/train_vt.py --out vt_model/runs/$name --epochs $E --run-index $i --run-total $N "$@" 2>&1 \
    | grep --line-buffered -v -i "UserWarning\|warnings.warn\|enable_nested_tensor" | tee vt_model/runs/$name/train.log
}
run full
run no_image --no-image
run policy_only --policy-only
run full_seed1 --seed 1
run full_val01 --val-episodes 0,1
run full_real --noise real
echo "모든 학습 끝: $(date)" | tee vt_model/runs/DONE
