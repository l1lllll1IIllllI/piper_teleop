#!/bin/bash
# 공개 G1 UTTER 조립 시연 (BitRobot/G1_WBT_Dex1_Building-Children-Table, CC BY 4.0, 전체 약 212 GB) 을 받는다.
# 이미 받은 파일은 건너뛰므로 중간에 끊겨도 다시 돌리면 이어서 받는다. 멈추려면 Ctrl+C.
cd "$(dirname "$0")/.."
export HF_HUB_DISABLE_XET=1   # xet 방식이 이 회선에서 거의 멈춰서, 파일을 보통 HTTP 로 받는다
~/lerobot_env/bin/python -I - <<'PY'
from huggingface_hub import snapshot_download
p = snapshot_download(repo_id="BitRobot/G1_WBT_Dex1_Building-Children-Table", repo_type="dataset",
                      local_dir="datasets/external/G1_UTTER_lerobot", max_workers=12)
print("다 받음:", p)
PY
du -sh datasets/external/G1_UTTER_lerobot
