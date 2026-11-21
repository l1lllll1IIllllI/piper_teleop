#!/bin/bash
# 2 단계 (2026-11-18): 시범 (ablation_pilot) 이 끝나면 학습기 비교용 데모를 모은다 (CPU 10 프로세스 — 나머지는 잔차 보조 PPO 몫).
#   어긋남 없음: none · cmd_cbf_cam · ours2_cam · attract_cam × 600 → insert_demos_v2_g0 (행동 라벨 두 가지: 필터 후 act · 필터 앞 act_raw)
#   옆 어긋남 1 배: 기존 insert_demos_g1lat10 에 attract_cam 600 추가
#   그 뒤 끌어당김 고정구 시범 묶음 (ablation_pilot --sets attract)
cd "$(dirname "$0")"
export CASIL_PIPER_TELEOP=/home/robot/piper_teleop MUJOCO_GL=egl
PY=$HOME/casil_env/bin/python
while pgrep -f ablation_pilot.py >/dev/null; do sleep 30; done
echo "[$(date +%H:%M:%S)] 데모 수집: 어긋남 없음"
$PY collect_insert_demos.py --conds none,cmd_cbf_cam,ours2_cam,attract_cam --seed0 800000 --n 600 --workers 10 --out $HOME/casil/datasets/derived/insert_demos_v2_g0
echo "[$(date +%H:%M:%S)] 데모 수집: 옆 어긋남 1 배, attract_cam"
$PY collect_insert_demos.py --conds attract_cam --seed0 800000 --n 600 --workers 10 --out $HOME/casil/datasets/derived/insert_demos_g1lat10 --disturb 1.0 --rot 0
echo "[$(date +%H:%M:%S)] 끌어당김 시범"
$PY ablation_pilot.py --sets attract --n 60 --workers 10 --out $HOME/casil/results/exp007/ablation_pilot_v1.jsonl
echo "[$(date +%H:%M:%S)] 2 단계 끝"
