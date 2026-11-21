#!/bin/bash
# 3 단계 뒤쪽 (2026-11-18): 어긋남 없음 데모(v2_g0) 학습 + 데이터 쪽 변형 + g1lat10 끌어당김. GPU 차례로.
cd "$(dirname "$0")"
DEMOS=insert_demos_v2_g0 TAG=v2g0 CONDS=none,cmd_cbf_cam,ours2_cam,attract_cam bash run_stage3_train.sh
DEMOS=insert_demos_v2_g0 TAG=v2g0 CONDS=none_filt,ours2_cam_raw,cmd_cbf_cam_raw EQ=0 bash run_stage3_train.sh
DEMOS=insert_demos_g1lat10 TAG=g1lat10 CONDS=attract_cam EQ=0 bash run_stage3_train.sh
echo "[$(date +%H:%M:%S)] 3b 끝"
