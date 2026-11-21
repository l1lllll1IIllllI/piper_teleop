#!/bin/bash
# 7 단계 (2026-11-20): 정책에 '추종 어긋남' (지금 명령 − 실측 관절) 을 보여 주면 옆 1배에서 가이드 데모의 장점이 살아나나.
#   OBS=trk LABEL=meas|cmd TAG=g1trk DEMOS=insert_demos_g1lat10 DIST=1.0 ARCHS="mlp act" bash run_stage7_trk.sh
#   3조건 (none, cmd_cbf_cam, ours2_cam) × all,eq (eq = 3조건 최소 개수) × seed 0 1 2 → 시험 위치 100곳.
cd "$(dirname "$0")"
export CASIL_PIPER_TELEOP=/home/robot/piper_teleop MUJOCO_GL=egl
PY=$HOME/casil_env/bin/python; D=$HOME/casil/datasets/derived/$DEMOS; R=$HOME/casil/results/exp007
CONDS=${CONDS:-none,cmd_cbf_cam,ours2_cam}; VARS=${VARS:-all,eq}
for seed in 0 1 2; do for arch in $ARCHS; do
  case $arch in mlp) EP=150;; act) EP=80;; dp) EP=150;; esac
  echo "[$(date +%H:%M:%S)] $TAG · $arch · seed $seed"
  $PY train_insert_policy.py --demos $D --conds $CONDS --variants $VARS --arch $arch --epochs $EP --seed $seed --obs $OBS --label $LABEL --tag _${TAG}_${arch}_s${seed} > /dev/null 2>&1 || echo "  학습 실패"
done; done
[ -n "$WAIT_PID" ] && while kill -0 $WAIT_PID 2>/dev/null; do sleep 30; done     # 평가는 앞 평가가 끝난 뒤 (CPU)
for arch in $ARCHS; do
  P=""; for c in ${CONDS//,/ }; do for v in ${VARS//,/ }; do for s in 0 1 2; do P="$P,${c}_${v}_${TAG}_${arch}_s${s}"; done; done; done
  echo "[$(date +%H:%M:%S)] 시험 평가 $TAG · $arch"
  $PY eval_insert_policy.py --policies "${P#,}" --deploy off --n 100 --seed0 820000 --workers ${WORKERS:-16} --disturb ${DIST:-0} --rot 0 \
      --out $R/insert_policy_test_${TAG}_${arch}.json > $R/stage7_eval_${TAG}_${arch}.log 2>&1
done
echo "[$(date +%H:%M:%S)] 끝 ($TAG)"
