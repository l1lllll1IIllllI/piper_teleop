#!/bin/bash
# 그림 1 의 ② 단계 판단 VLM 본 모델 (영상 3 장: 2 초 전, 1 초 전, 지금) 만 공개 G1 UTTER 전체로 학습한다.
# run_vlm_full.sh 의 첫 학습이 GPU driver 오류 (Xid 8) 로 죽어서 따로 만든 것. 달라진 점:
#   - epoch (3,000 step, 약 13 분) 이 끝날 때마다 state.pt 를 남기고, 죽으면 30 초 뒤 거기서부터 이어서 다시 시작한다 (최대 5 번)
#   - 다시 실행해도 이어서 한다. 처음부터 다시 하려면 vt_model/runs/vlm_step_full/state.pt 를 지운다
# 배열 (datasets/derived/g1_utter_2hz_448_full) 은 이미 만들어져 있어야 한다. 멈추려면 Ctrl+C.
# 쓰는 법:  ./vt_model/run_vlm_3img.sh [epoch 수, 기본 16]
cd "$(dirname "$0")/.."
trap 'echo; echo "사용자가 멈춤"; exit 130' INT
PY=~/lerobot_env/bin/python
E=${1:-16}
D=datasets/derived/g1_utter_2hz_448_full
name=vlm_step_full
[ -f $D/meta.json ] || { echo "$D 가 없습니다. 먼저 ./vt_model/run_vlm_full.sh 로 배열을 만드세요"; exit 1; }
mkdir -p vt_model/runs/$name
for try in 1 2 3 4 5; do
  $PY -I vt_model/train_step_vlm.py --data $D --out vt_model/runs/$name --epochs $E --epoch-steps 3000 --val-episodes 480-532 --max-val 5000 --resume 2>&1 \
    | grep --line-buffered -v -i "UserWarning\|warnings.warn\|FutureWarning\|unauthenticated requests" | tee -a vt_model/runs/$name/train.log
  st=${PIPESTATUS[0]}
  if [ $st -eq 0 ]; then
    echo "학습 끝: $(date)" | tee vt_model/runs/DONE_vlm_3img
    exit 0
  fi
  echo "[$name] 학습이 중간에 죽음 ($try 번째, $(date)). 30 초 뒤 마지막으로 끝낸 epoch 에서 이어서 다시 시작" | tee -a vt_model/runs/$name/train.log
  sleep 30
done
echo "[$name] 5 번 죽어서 그만둠: $(date)" | tee -a vt_model/runs/$name/train.log
exit 1
