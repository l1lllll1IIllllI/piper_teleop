#!/bin/bash
# 그림 1 의 ② 단계 판단 VLM (SmolVLM2 500M) 을 공개 G1 UTTER 전체 (533 편) 로 학습한다.
#   1 단계: 영상을 2 Hz, 448 x 336 배열로 바꿈 (약 190 GB, 10 ~ 15 분). 이미 있으면 건너뜀
#   2 단계: vlm_step_full        영상 3 장 (2 초 전, 1 초 전, 지금) 을 보고 단계를 답함  (본 모델)
#   3 단계: vlm_step_full_1img   영상 1 장만 보고 답함                                   (지난 장면이 도움이 되는지)
# 학습은 episode 0 ~ 479, 검증은 맨 뒤 53 편 (480 ~ 532) 에서 뽑은 5,000 표본.
# 한 epoch 은 3,000 step (약 13 분) 으로 끊고, 끝날 때마다 검증 결과를 찍는다. 16 epoch 이면 학습 표본을 약 2 바퀴.
# 화면 내용은 vt_model/runs/<이름>/train.log 에도 남는다. 멈추려면 Ctrl+C.
# 쓰는 법:  ./vt_model/run_vlm_full.sh [epoch 수, 기본 16]
cd "$(dirname "$0")/.."
PY=~/lerobot_env/bin/python
E=${1:-16}
D=datasets/derived/g1_utter_2hz_448_full
[ -f $D/meta.json ] || $PY -I vt_model/prep_g1.py --out $D --size 336x448 --stride 15 --procs 20 || exit 1
N=2
i=0
run() {
  name=$1; shift; i=$((i + 1))
  mkdir -p vt_model/runs/$name
  $PY -I vt_model/train_step_vlm.py --data $D --out vt_model/runs/$name --epochs $E --epoch-steps 3000 --val-episodes 480-532 --max-val 5000 \
      --run-index $i --run-total $N "$@" 2>&1 \
    | grep --line-buffered -v -i "UserWarning\|warnings.warn\|FutureWarning\|unauthenticated requests" | tee vt_model/runs/$name/train.log
}
run vlm_step_full --images 3
run vlm_step_full_1img --images 1
echo "모든 학습 끝: $(date)" | tee vt_model/runs/DONE_vlm_full
