"""
공개 G1 UTTER 조립 시연 (LeRobot 형식) → 학습용 배열 (10 Hz)

만드는 것 (out 폴더)
    frames.u8      (N, 168, 224, 3) uint8 memmap — cam_0 영상 (크기는 --size, 간격은 --stride 로 바꿈)
    lowdim.npz     ee_state (N, 12), hand_state (N, 2), q (N, 17: 허리 3 + 왼팔 7 + 오른팔 7), ee_action (N, 12), hand_cmd (N, 2),
                   q_des (N, 17), task (N,), episode (N,), step (N,)  — 모두 같은 순서
    meta.json      episode 별 시작 위치와 길이, task 이름

원본은 30 Hz. 3 프레임마다 하나를 쓴다. 영상이 디스크에 있는 episode 만 처리한다.

실행:  ~/lerobot_env/bin/python -I vt_model/prep_g1.py
"""

import argparse
import glob
import json
import os
import time
from multiprocessing import Pool

import cv2
import numpy as np
import pandas as pd

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(REPO, "datasets/external/G1_UTTER_lerobot")
OUT = os.path.join(REPO, "datasets/derived/g1_utter_10hz")
CAM = "observation.images.cam_0"
STRIDE = 3                      # 30 Hz → 10 Hz
H, W = 168, 224
JOINTS = slice(7 + 12, 7 + 29)  # robot_q 36 = root 7 + 관절 29 (다리 12, 허리 3, 왼팔 7, 오른팔 7) → 허리와 두 팔 17 개


def decode(job):
    path, t0, n_frames, out_path, offset, total = job
    cap = cv2.VideoCapture(path)
    cap.set(cv2.CAP_PROP_POS_FRAMES, int(round(t0 * 30.0)))
    mm = np.memmap(out_path, dtype=np.uint8, mode="r+", shape=(total, H, W, 3))
    k = 0
    for i in range(n_frames):
        ok = cap.grab()
        if not ok:
            break
        if i % STRIDE == 0:
            ok, img = cap.retrieve()
            if not ok:
                break
            mm[offset + k] = cv2.resize(img, (W, H), interpolation=cv2.INTER_AREA)[:, :, ::-1]
            k += 1
    mm.flush()
    cap.release()
    return k


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=OUT)
    ap.add_argument("--procs", type=int, default=10, help="영상을 푸는 process 수")
    ap.add_argument("--size", default=f"{H}x{W}", help="저장할 영상 크기, 높이x너비 (VLM 용은 336x448)")
    ap.add_argument("--stride", type=int, default=STRIDE, help="원본 30 Hz 에서 몇 프레임마다 하나를 쓸지 (3 → 10 Hz, 15 → 2 Hz)")
    ap.add_argument("--episodes", default="", help="처리할 episode (예: 0-9). 비우면 전부")
    a = ap.parse_args()
    H, W = (int(x) for x in a.size.split("x"))        # Pool 을 만들기 전에 바꿔야 자식 process 에도 적용된다 (fork)
    STRIDE = a.stride
    only = set()
    for x in filter(None, a.episodes.split(",")):
        lo, _, hi = x.partition("-")
        only |= set(range(int(lo), int(hi or lo) + 1))
    os.makedirs(a.out, exist_ok=True)

    # 파일마다 읽자마자 3 프레임에 하나만 남긴다 (전체 533 편은 630 만 행이라 통째로 올리지 않는다)
    df = []
    for f in sorted(glob.glob(os.path.join(SRC, "data/*/*.parquet"))):
        d = pd.read_parquet(f)
        df.append(d[d["frame_index"] % STRIDE == 0])
    df = pd.concat(df)
    ep = pd.concat([pd.read_parquet(f) for f in sorted(glob.glob(os.path.join(SRC, "meta/episodes/*/*.parquet")))]).set_index("episode_index")
    tasks = pd.read_parquet(os.path.join(SRC, "meta/tasks.parquet"))
    task_names = [None] * len(tasks)
    for name, row in tasks.iterrows():
        task_names[int(row["task_index"])] = str(name)

    jobs, parts, meta_eps, offset = [], [], [], 0
    for e, g in df.groupby("episode_index"):
        if only and int(e) not in only:
            continue
        r = ep.loc[e]
        vid = os.path.join(SRC, "videos", CAM, f"chunk-{int(r[f'videos/{CAM}/chunk_index']):03d}", f"file-{int(r[f'videos/{CAM}/file_index']):03d}.mp4")
        if not os.path.exists(vid):
            continue
        sub = g.sort_values("frame_index")
        if len(sub) != (int(r["length"]) + STRIDE - 1) // STRIDE:
            continue                                   # 수치 데이터가 덜 받아진 episode
        parts.append(sub)
        jobs.append([vid, float(r[f"videos/{CAM}/from_timestamp"]), int(r["length"]), None, offset, None])
        meta_eps.append(dict(episode=int(e), start=offset, length=len(sub)))
        offset += len(sub)

    total = offset
    fpath = os.path.join(a.out, "frames.u8")
    np.memmap(fpath, dtype=np.uint8, mode="w+", shape=(total, H, W, 3)).flush()
    for j in jobs:
        j[3], j[5] = fpath, total
    print(f"episode {len(jobs)} 편, {total:,} 장 ({H} x {W}, {30.0 / STRIDE:g} Hz) → {fpath}  ({total * H * W * 3 / 1e9:.0f} GB)", flush=True)
    t0, got, short = time.time(), [], 0
    with Pool(min(a.procs, len(jobs))) as pool:
        for n, k in enumerate(pool.imap(decode, [tuple(j) for j in jobs]), 1):
            got.append(k)
            short += int(k != meta_eps[n - 1]["length"])
            if n % 10 == 0 or n == len(jobs):
                el = time.time() - t0
                print(f"  영상 풀기 {n} / {len(jobs)} 편 ({n / len(jobs) * 100:4.1f} %)  걸린 시간 {el / 60:5.1f} 분  남은 시간 약 {el / n * (len(jobs) - n) / 60:5.1f} 분"
                      f"  (장 수가 모자란 episode {short} 편)", flush=True)
    for m, k in zip(meta_eps, got):
        m["decoded"] = int(k)

    sub = pd.concat(parts)
    col = lambda c: np.stack(sub[c].to_numpy()).astype(np.float32)
    q, qd = col("observation.state.robot_q_current"), col("action.robot_q_desired")
    np.savez(os.path.join(a.out, "lowdim.npz"),
             ee_state=col("observation.state.ee_state"), hand_state=col("observation.state.hand_state"), q=q[:, JOINTS],
             ee_action=col("action.ee_action"), hand_cmd=col("action.hand_cmd"), q_des=qd[:, JOINTS],
             task=sub["task_index"].to_numpy().astype(np.int64), episode=sub["episode_index"].to_numpy().astype(np.int64),
             step=sub["frame_index"].to_numpy().astype(np.int64))
    json.dump(dict(total=total, hz=30.0 / STRIDE, shape=[H, W, 3], episodes=meta_eps, tasks=task_names, camera=CAM),
              open(os.path.join(a.out, "meta.json"), "w"), ensure_ascii=False, indent=1)
    print("saved", a.out, total)
