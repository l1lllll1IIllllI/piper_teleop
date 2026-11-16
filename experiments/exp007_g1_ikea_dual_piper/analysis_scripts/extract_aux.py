"""보조 추출 (pubdata 환경): 에피소드별 (1) 모든 '조이기' 프레임 (2) 모든 '다리 집기' 프레임 의 q·hand_cmd.
용도: 다리당 실제 조이기 회전 수 (나사 임시값 검증), 집기 순간 손 높이로 작업면 높이 추정. 출력은 datasets_public/derived 에만.
"""
import glob
import os
import sys

import numpy as np
import pandas as pd

ROT, PICK, INS = "rotate leg to tighten", "pick table leg", "insert table leg to table base"


def main(root, out):
    tasks = pd.read_parquet(os.path.join(root, "meta", "tasks.parquet"))
    name = {int(v): k for k, v in tasks["task_index"].items()}
    arr = {}
    for f in sorted(glob.glob(os.path.join(root, "data", "*", "*.parquet"))):
        df = pd.read_parquet(f, columns=["observation.state.robot_q_current", "action.hand_cmd", "episode_index", "task_index"])
        for ep, d in df.groupby("episode_index"):
            lab = np.array([name[int(t)] for t in d["task_index"].to_numpy()])
            seg = np.r_[0, np.cumsum(lab[1:] != lab[:-1])]              # 구간 번호
            for key, want in (("rot", ROT), ("pick", PICK), ("ins", INS)):
                k = lab == want
                if not k.any():
                    continue
                arr[f"e{ep:04d}/{key}_q"] = np.stack(d["observation.state.robot_q_current"].to_numpy()[k]).astype(np.float32)
                arr[f"e{ep:04d}/{key}_h"] = np.stack(d["action.hand_cmd"].to_numpy()[k]).astype(np.float32)
                arr[f"e{ep:04d}/{key}_seg"] = seg[k].astype(np.int32)
            arr[f"e{ep:04d}/n_insert_seg"] = np.array(len(set(seg[lab == INS])), np.int32)
    np.savez_compressed(out, **arr)
    print("episodes", len({k.split('/')[0] for k in arr}), "saved", out, f"{os.path.getsize(out) / 1e6:.0f} MB")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
