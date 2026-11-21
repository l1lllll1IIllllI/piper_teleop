#!/bin/bash
# 6 단계 (2026-11-18): g1lat10 의 '같은 개수' 비교를 다시. 앞 학습은 품질 필터(62개)까지 같이 넣어 eq 가 62개로 줄었음 → 3조건만 (126개), seed 3.
cd "$(dirname "$0")"
export CASIL_PIPER_TELEOP=/home/robot/piper_teleop MUJOCO_GL=egl
PY=$HOME/casil_env/bin/python; D=$HOME/casil/datasets/derived/insert_demos_g1lat10
for seed in 0 1 2; do for arch in mlp act dp; do
  case $arch in mlp) EP=150;; act) EP=80;; dp) EP=150;; esac
  echo "[$(date +%H:%M:%S)] eq126 · $arch · seed $seed"
  $PY train_insert_policy.py --demos $D --conds none,cmd_cbf_cam,ours2_cam --variants eq --arch $arch --epochs $EP --seed $seed --tag _g1lat10q_${arch}_s${seed}
done; done
while kill -0 648689 2>/dev/null; do sleep 60; done    # 5 단계 평가와 CPU 를 다투지 않게 (pid 로 기다림 — pgrep -f 는 실행한 셸 명령 글자까지 잡음)
for arch in mlp act dp; do
  P=""; for c in none cmd_cbf_cam ours2_cam; do for s in 0 1 2; do P="$P,${c}_eq_g1lat10q_${arch}_s${s}"; done; done
  echo "[$(date +%H:%M:%S)] 시험 평가 eq126 · $arch"
  $PY eval_insert_policy.py --policies "${P#,}" --deploy off --n 100 --seed0 820000 --workers 16 --disturb 1.0 --rot 0 \
      --out $HOME/casil/results/exp007/insert_policy_test_g1lat10q_${arch}.json
done
echo "[$(date +%H:%M:%S)] 6 단계 끝"
