#!/bin/bash
# 3 단계 (2026-11-18): 학습기 비교 — 데모 폴더 하나에 대해 MLP · ACT · DP × 조건 × 학습 seed 3 (GPU, 차례로).
#   DEMOS=insert_demos_g1lat10 TAG=g1lat10 CONDS=none,cmd_cbf_cam,ours2_cam,none_filt bash run_stage3_train.sh
#   이름: runs/exp007_insert_<cond>_<all|eq>_<TAG>_<arch>_s<seed>   (eq 는 seed 0 만)
cd "$(dirname "$0")"
export CASIL_PIPER_TELEOP=/home/robot/piper_teleop
PY=$HOME/casil_env/bin/python
D=$HOME/casil/datasets/derived/$DEMOS
for seed in 0 1 2; do
  for arch in mlp act dp; do
    case $arch in mlp) EP=150;; act) EP=80;; dp) EP=150;; esac
    V=all; [ $seed -eq 0 ] && [ "${EQ:-1}" = 1 ] && V=all,eq
    echo "[$(date +%H:%M:%S)] $TAG · $arch · seed $seed · $V"
    $PY train_insert_policy.py --demos "$D" --conds $CONDS --variants $V --arch $arch --epochs $EP --seed $seed --tag _${TAG}_${arch}_s${seed}
  done
done
echo "[$(date +%H:%M:%S)] 학습 끝 ($TAG)"
