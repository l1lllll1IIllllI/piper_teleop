#!/bin/bash
# 5 단계 (2026-11-18): 잔차 RL 보조 끝나면 → 검증 → 보조 데모 수집 → (3b 학습 끝나면) 보조 데모 학습 → 남은 시험 평가.
cd "$(dirname "$0")"
export CASIL_PIPER_TELEOP=/home/robot/piper_teleop MUJOCO_GL=egl
PY=$HOME/casil_env/bin/python; R=$HOME/casil/results/exp007; D=$HOME/casil/datasets/derived
while pgrep -f run_train_copilot.sh >/dev/null; do sleep 60; done
echo "[$(date +%H:%M:%S)] 잔차 보조 검증 (val 60곳, 보조 없음과 짝)"
$PY train_residual_copilot.py --eval --ckpt $HOME/casil/runs/exp007_copilot_gap0/best.pt --seeds 810000-810059 --workers 10 --base 1 --eval_out $R/copilot_val_gap0.jsonl | grep -a "성공"
$PY train_residual_copilot.py --eval --ckpt $HOME/casil/runs/exp007_copilot_gap1/best.pt --seeds 810000-810059 --workers 10 --base 1 --disturb 1.0 --rot 0 --eval_out $R/copilot_val_gap1.jsonl | grep -a "성공"
echo "[$(date +%H:%M:%S)] 잔차 보조 데모 수집"
$PY collect_insert_demos.py --conds copilot_gap0 --n 600 --workers 10 --out $D/insert_demos_v2_g0 --disturb 0
$PY collect_insert_demos.py --conds copilot_gap1 --n 600 --workers 10 --out $D/insert_demos_g1lat10 --disturb 1.0 --rot 0
while pgrep -f run_stage3b_train.sh >/dev/null; do sleep 60; done
echo "[$(date +%H:%M:%S)] 잔차 보조 데모 학습"
DEMOS=insert_demos_v2_g0 TAG=v2g0 CONDS=copilot_gap0 EQ=0 bash run_stage3_train.sh
DEMOS=insert_demos_g1lat10 TAG=g1lat10 CONDS=copilot_gap1 EQ=0 bash run_stage3_train.sh
while pgrep -f run_stage4_eval.sh >/dev/null; do sleep 60; done
echo "[$(date +%H:%M:%S)] 남은 시험 평가"
TAG=v2g0 CONDS=none_all,cmd_cbf_cam_all,ours2_cam_all,attract_cam_all,none_eq,cmd_cbf_cam_eq,ours2_cam_eq,attract_cam_eq,none_filt_all,ours2_cam_raw_all,cmd_cbf_cam_raw_all,copilot_gap0_all DIST=0 WORKERS=16 bash run_stage4_eval.sh
TAG=g1lat10 OUTTAG=g1lat10x CONDS=attract_cam_all,copilot_gap1_all DIST=1.0 ROT=0 WORKERS=16 bash run_stage4_eval.sh
echo "[$(date +%H:%M:%S)] 5 단계 끝"
