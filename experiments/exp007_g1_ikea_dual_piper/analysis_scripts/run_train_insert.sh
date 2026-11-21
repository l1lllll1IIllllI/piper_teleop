#!/bin/bash
# B축 시범: 데모 수집이 끝나기를 기다렸다가 (진행률 표시) 조건별 꽂기 정책 학습을 터미널에서 실행 (2026-11-18).
DEMOS=$HOME/casil/datasets/derived/insert_demos_v1
N=${N:-600}
cd "$(dirname "$0")"
echo -e "\033[1mB축 시범 · 보조 조건별 꽂기 정책 학습\033[0m"
echo "데모 수집이 끝나면 자동으로 학습을 시작합니다 (조건마다 ${N}회)."
while true; do
  line=""; all=1
  for c in none cmd_cbf ours; do
    f=$DEMOS/$c/summary.jsonl
    n=$(wc -l < "$f" 2>/dev/null || echo 0); s=$(grep -c '"success": true' "$f" 2>/dev/null || echo 0)
    line="$line  $c ${n}/${N} (성공 ${s})"
    [ "$n" -lt "$N" ] && all=0
  done
  printf "\r[%s] 데모 수집 중:%s   " "$(date +%H:%M:%S)" "$line"
  [ $all -eq 1 ] && break
  sleep 5
done
echo; echo -e "\033[32m데모 수집 완료 → 학습 시작\033[0m"
$HOME/casil_env/bin/python train_insert_policy.py --demos "$DEMOS" --conds none,cmd_cbf,ours --variants all,eq --epochs 150 --batch 256
echo; echo "학습 끝. 이 창은 닫아도 됩니다."
