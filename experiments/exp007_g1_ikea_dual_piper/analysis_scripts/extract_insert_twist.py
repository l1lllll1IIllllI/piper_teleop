"""공개 데이터 BitRobot/G1_WBT_Dex1_Building-Children-Table (CC-BY-4.0, rev 4b5961c) 에서 '다리 꽂기 → 조이기' 연속 구간 추출.

실행 환경: pandas/pyarrow 가 있는 별도 가상환경 (external/envs/pubdata). casil .venv 에는 pandas 를 설치하지 않는다 (lock 유지).
    external/envs/pubdata/Scripts/python.exe -I extract_insert_twist.py <dataset_root> <out.npz>

구간(block) 정의: 라벨 'insert table leg to table base' 구간 시작부터, 이어지는 insert/rotate-leg 라벨 구간이 끝날 때까지
(다른 라벨이 나오면 끝). 조이기(rotate leg to tighten) 가 하나도 없는 block 은 버림.
출력은 공개 데이터 파생물 → datasets_public/derived 에만 저장 (사용자 데이터와 섞지 않음).
"""
import glob
import json
import os
import sys

import numpy as np
import pandas as pd

INSERT, ROTATE = "insert table leg to table base", "rotate leg to tighten"
COLS = ["observation.state.ee_state", "observation.state.hand_state", "observation.state.robot_q_current",
        "action.ee_action", "action.hand_cmd", "timestamp", "frame_index", "episode_index", "task_index"]


def main(root, out):
    tasks = pd.read_parquet(os.path.join(root, "meta", "tasks.parquet"))
    name = {int(v): k for k, v in tasks["task_index"].items()}
    blocks = []
    for f in sorted(glob.glob(os.path.join(root, "data", "*", "*.parquet"))):
        df = pd.read_parquet(f, columns=COLS)
        for ep, d in df.groupby("episode_index"):
            lab = np.array([name[int(t)] for t in d["task_index"].to_numpy()])
            n = len(lab)
            i = 0
            k = 0
            while i < n:
                if lab[i] != INSERT:
                    i += 1
                    continue
                j = i
                while j < n and lab[j] in (INSERT, ROTATE):
                    j += 1
                sl = slice(i, j)
                if np.any(lab[sl] == ROTATE):
                    g = lambda c: np.stack(d[c].to_numpy()[sl]).astype(np.float32)
                    blocks.append(dict(
                        episode=int(ep), block=k, frame0=int(d["frame_index"].to_numpy()[i]),
                        t=d["timestamp"].to_numpy()[sl].astype(np.float64),
                        phase=(lab[sl] == ROTATE).astype(np.int8),          # 0 꽂기, 1 조이기
                        ee=g("observation.state.ee_state"), ee_act=g("action.ee_action"),
                        hand=g("observation.state.hand_state"), hand_cmd=g("action.hand_cmd"),
                        q=g("observation.state.robot_q_current")))
                    k += 1
                i = j
    os.makedirs(os.path.dirname(out), exist_ok=True)
    arrays = {}
    for b_i, b in enumerate(blocks):
        for key in ("t", "phase", "ee", "ee_act", "hand", "hand_cmd", "q"):
            arrays[f"b{b_i:05d}/{key}"] = b[key]
    index = [dict(i=b_i, episode=b["episode"], block=b["block"], frame0=b["frame0"], n=len(b["t"]),
                  sec_insert=float((b["phase"] == 0).sum() / 30), sec_rotate=float((b["phase"] == 1).sum() / 30))
             for b_i, b in enumerate(blocks)]
    arrays["index_json"] = np.frombuffer(json.dumps(dict(
        source="https://huggingface.co/datasets/BitRobot/G1_WBT_Dex1_Building-Children-Table",
        revision="4b5961c6f8b97ececa75ee73041b30bcbf463ae2", license="CC-BY-4.0",
        attribution="BitRobot, Unitree, Lightwheel AI, Singapore Institute of Technology — 2026 Humanoid IKEA Assembly Challenge dataset",
        fps=30, fields=dict(ee="observation.state.ee_state (12)", ee_act="action.ee_action (12)", hand="observation.state.hand_state (2, 5.5 open → 0 close)",
                            hand_cmd="action.hand_cmd (2)", q="observation.state.robot_q_current (36: root xyz, root quat wxyz, 29 joints)"),
        blocks=index), ensure_ascii=False).encode("utf-8"), dtype=np.uint8)
    np.savez_compressed(out, **arrays)
    sec = np.array([[b["sec_insert"], b["sec_rotate"]] for b in index])
    print(f"blocks {len(blocks)} from {len({b['episode'] for b in index})} episodes; insert sec median {np.median(sec[:, 0]):.1f}, rotate sec median {np.median(sec[:, 1]):.1f}")
    print("saved", out, f"{os.path.getsize(out) / 1e6:.1f} MB")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
