#!/bin/bash
# B축 다시 하기: 공개 G1 데이터에서 잰 '명령 vs 실제' 어긋남을 시뮬 PiPER 에 넣고 데모 수집 → 학습 → 평가 (2026-11-18).
#   SCALE=1.0 ROT=0 CONDS=none,cmd_cbf_cam,ours2_cam TAG=g1lat10 bash run_g1gap_rerun.sh
# 출력: datasets/derived/insert_demos_<TAG>/ , runs/exp007_insert_<cond>_<all|eq>_<TAG>/ , results/exp007/insert_policy_val_<TAG>.json
set -e
cd "$(dirname "$0")"
export CASIL_PIPER_TELEOP=/home/robot/piper_teleop MUJOCO_GL=egl
PY=$HOME/casil_env/bin/python
N=${N:-600}; SCALE=${SCALE:-1.0}; ROT=${ROT:-0}; CONDS=${CONDS:-none,cmd_cbf_cam,ours2_cam}; TAG=${TAG:-g1lat10}
D=$HOME/casil/datasets/derived/insert_demos_$TAG
echo -e "\n\033[1m[$(date +%H:%M:%S)] 어긋남 배율 $SCALE (회전 $ROT) — 데모 수집 ($CONDS × $N)\033[0m"
$PY collect_insert_demos.py --conds $CONDS --seed0 800000 --n $N --out "$D" --disturb $SCALE --rot $ROT
echo -e "\033[1m[$(date +%H:%M:%S)] 학습\033[0m"
$PY train_insert_policy.py --demos "$D" --conds $CONDS --variants all,eq --epochs 150 --batch 256 --tag _$TAG
echo -e "\033[1m[$(date +%H:%M:%S)] 평가 (처음 보는 시작 위치 60)\033[0m"
P=$(for c in ${CONDS//,/ }; do for v in all eq; do printf "%s_%s_%s," $c $v $TAG; done; done)
$PY eval_insert_policy.py --policies ${P%,} --deploy off,on2 --n 60 --out $HOME/casil/results/exp007/insert_policy_val_$TAG.json --disturb $SCALE --rot $ROT
echo -e "\n\033[32m[$(date +%H:%M:%S)] 모두 끝\033[0m"
