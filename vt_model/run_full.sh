#!/bin/bash
# 공개 G1 UTTER 전체 (받아진 episode 전부) 로 다시 학습한다. 내려받기가 끝난 뒤에 돌린다.
#   1 단계: 영상을 10 Hz 배열로 바꿈 (533 편이면 약 240 GB, 1 시간쯤)
#   2 단계: 본 모델 (실제 손 오차 잡음) 과 정책만 학습한 기준선
# 검증은 맨 뒤 53 편 (episode 480 ~ 532). 쓰는 법:  ./vt_model/run_full.sh [epoch 수, 기본 30]
cd "$(dirname "$0")/.."
PY=~/lerobot_env/bin/python
E=${1:-30}
D=datasets/derived/g1_utter_10hz_full
[ -f $D/meta.json ] || $PY -I vt_model/prep_g1.py --out $D --procs 20 || exit 1
N=2
i=0
run() {
  name=$1; shift; i=$((i + 1))
  mkdir -p vt_model/runs/$name
  $PY -I vt_model/train_vt.py --data $D --out vt_model/runs/$name --epochs $E --val-episodes 480-532 --run-index $i --run-total $N "$@" 2>&1 \
    | grep --line-buffered -v -i "UserWarning\|warnings.warn\|enable_nested_tensor" | tee vt_model/runs/$name/train.log
}
run all_full_real --noise real
run all_policy_only --policy-only
echo "모든 학습 끝: $(date)" | tee vt_model/runs/DONE_full
