"""
공개 G1 UTTER 시연에서 수치 (손끝 자세, gripper, 단계 label) 만 10 Hz 로 뽑아 npz 하나로 — 융합 재생 평가 (eval_fusion_replay.py) 의 입력

    ee_state (N, 12)   골반 기준 손끝 자세, 손마다 [위치 3 (m), 방향 3].  ee_action (N, 12) 목표값
    hand_state (N, 2)  gripper (5.5 열림 ~ 0 닫힘).  task (N,) 단계 번호.  episode (N,), frame (N,) 30 Hz 프레임 번호
    robot_q (N, 36)    root 위치 3 + quaternion (w, x, y, z) 4 + 관절 29

실행:  ~/lerobot_env/bin/python -I open_eval/extract_g1_lowdim.py --episodes 480-532
"""

import argparse
import glob
import os

import numpy as np
import pandas as pd

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(REPO, "datasets/external/G1_UTTER_lerobot")

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--episodes", default="480-532")
    ap.add_argument("--stride", type=int, default=3, help="30 Hz 에서 몇 프레임마다 (3 → 10 Hz)")
    ap.add_argument("--out", default=os.path.join(REPO, "datasets/derived/g1_val_lowdim_10hz.npz"))
    a = ap.parse_args()
    lo, _, hi = a.episodes.partition("-")
    eps = set(range(int(lo), int(hi or lo) + 1))
    parts = []
    for f in sorted(glob.glob(os.path.join(SRC, "data/*/*.parquet"))):
        d = pd.read_parquet(f)
        d = d[d["episode_index"].isin(eps) & (d["frame_index"] % a.stride == 0)]
        if len(d):
            parts.append(d)
    d = pd.concat(parts).sort_values(["episode_index", "frame_index"])
    col = lambda c: np.stack(d[c].to_numpy()).astype(np.float64)
    tasks = pd.read_parquet(os.path.join(SRC, "meta/tasks.parquet"))
    names = [None] * len(tasks)
    for name, row in tasks.iterrows():
        names[int(row["task_index"])] = str(name)
    np.savez(a.out, ee_state=col("observation.state.ee_state"), ee_action=col("action.ee_action"), hand_state=col("observation.state.hand_state"),
             robot_q=col("observation.state.robot_q_current"),
             task=d["task_index"].to_numpy(), episode=d["episode_index"].to_numpy(), frame=d["frame_index"].to_numpy(), tasks=np.array(names), hz=30.0 / a.stride)
    print("saved", a.out, len(d), "rows,", d["episode_index"].nunique(), "episodes")
