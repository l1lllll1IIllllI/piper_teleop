"""
demos/<task>/episode_* (demo_recorder.py 형식) → LeRobot 데이터셋

학습 환경에서 실행 (teleop 환경이 아님):
    ~/lerobot_env/bin/python scripts/demos_to_lerobot.py demos/leg_to_socket --out datasets/leg_to_socket

하는 일
    1. meta.json 의 success 가 true 인 episode 만 쓴다 (--include-failed 로 전부)
    2. 기록은 메인 루프 주기 (24 ~ 30 Hz, 간격이 일정하지 않음) → --fps (기본 20) 의 일정한 시각으로 다시 뽑는다 (가장 가까운 step)
    3. 영상이 빠진 step 은 직전 영상으로 채운다
    4. 정책 입력 = 손목 카메라 영상 + state. 메인 카메라 (사람을 비춤) 는 기본으로 넣지 않는다: 실행 때는 사람이 없다 (--with-main 으로 포함)

출력 feature
    observation.state                 (7·팔 수,) float32   팔마다 관절각 6 (rad) + 그리퍼 열림 (0 ~ 1)
    action                            (7·팔 수,) float32   팔마다 목표 관절각 6 (rad) + 그리퍼 명령 (0 ~ 1)
    observation.images.wrist_<side>   (480, 640, 3) video
"""

import argparse
import glob
import json
import os
import shutil
import sys

import cv2
import numpy as np


def joint_names(arms):
    return [f"{a}_{n}" for a in arms for n in ("j1", "j2", "j3", "j4", "j5", "j6", "gripper")]


def resample_indices(t, fps):
    """일정 주기의 시각마다 가장 가까운 원본 step 번호"""

    t = np.asarray(t, dtype=float) - t[0]
    grid = np.arange(0.0, t[-1] + 1e-9, 1.0 / fps)
    idx = np.searchsorted(t, grid)
    idx = np.clip(idx, 1, len(t) - 1)
    left_closer = (grid - t[idx - 1]) <= (t[idx] - grid)
    return np.where(left_closer, idx - 1, idx)


def load_image(ep_dir, cam, i, have, cache):
    """i 번째 step 의 영상 (RGB). 없으면 그 앞에서 가장 가까운 것"""

    j = i
    while j >= 0 and not have[j]:
        j -= 1
    if j < 0:                                   # 맨 앞이 비었으면 뒤에서 찾음
        j = int(np.argmax(have))
    if cache.get("j") != (cam, j):
        img = cv2.imread(os.path.join(ep_dir, cam, f"{j:06d}.jpg"))
        if img is None:
            raise FileNotFoundError(f"{ep_dir}/{cam}/{j:06d}.jpg")
        cache["j"], cache["img"] = (cam, j), cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
    return cache["img"]


def main():

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("demo_dir", help="demos/<task>")
    ap.add_argument("--out", required=True, help="LeRobot 데이터셋을 만들 폴더 (있으면 --overwrite 필요)")
    ap.add_argument("--fps", type=int, default=20)
    ap.add_argument("--task-text", default=None, help="언어 지시문 (기본: 폴더 이름)")
    ap.add_argument("--with-main", action="store_true", help="사람을 비추는 메인 카메라 영상도 정책 입력에 넣음")
    ap.add_argument("--include-failed", action="store_true")
    ap.add_argument("--overwrite", action="store_true")
    args = ap.parse_args()

    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    eps = sorted(glob.glob(os.path.join(args.demo_dir, "episode_*")))
    metas = []
    for ep in eps:
        mp = os.path.join(ep, "meta.json")
        if not os.path.exists(mp) or not os.path.exists(os.path.join(ep, "steps.npz")):
            continue
        m = json.load(open(mp))
        if m.get("success", True) or args.include_failed:
            metas.append((ep, m))
    if not metas:
        sys.exit(f"쓸 수 있는 episode 가 없음: {args.demo_dir}")

    arms = metas[0][1]["arms"]
    cams = [c for c in metas[0][1]["cameras"] if c.startswith("wrist_") or (c == "main" and args.with_main)]
    for ep, m in metas:
        if m["arms"] != arms or any(c not in m["cameras"] for c in cams):
            sys.exit(f"episode 구성이 다름 (팔 또는 카메라): {ep} — 같은 구성으로 모은 것만 한 데이터셋으로")
    if not [c for c in cams if c.startswith("wrist_")]:
        print("[!] 손목 카메라 영상이 없는 시연입니다. 영상 없이 state 만으로 학습하게 됩니다.")

    if os.path.exists(args.out):
        if not args.overwrite:
            sys.exit(f"{args.out} 가 이미 있음 (--overwrite)")
        shutil.rmtree(args.out)

    dim = 7 * len(arms)
    names = joint_names(arms)
    features = {
        "observation.state": {"dtype": "float32", "shape": (dim,), "names": names},
        "action": {"dtype": "float32", "shape": (dim,), "names": names},
    }
    shapes = {}
    for c in cams:
        first = sorted(glob.glob(os.path.join(metas[0][0], c, "*.jpg")))[0]
        h, w = cv2.imread(first).shape[:2]
        shapes[c] = (h, w)
        features[f"observation.images.{c}"] = {"dtype": "video", "shape": (h, w, 3), "names": ["height", "width", "channels"]}

    task_text = args.task_text or os.path.basename(os.path.normpath(args.demo_dir)).replace("_", " ")
    ds = LeRobotDataset.create(
        repo_id="local/" + os.path.basename(os.path.normpath(args.out)), fps=args.fps, features=features,
        root=args.out, robot_type="dual_piper" if len(arms) == 2 else "piper", use_videos=True)

    total = 0
    for ep, m in metas:
        z = np.load(os.path.join(ep, "steps.npz"))
        idx = resample_indices(z["t"], args.fps)
        cache = {c: {} for c in cams}
        for i in idx:
            frame = {
                "observation.state": z["state"][i].astype(np.float32),
                "action": z["action"][i].astype(np.float32),
                "task": task_text,
            }
            for c in cams:
                frame[f"observation.images.{c}"] = load_image(ep, c, int(i), z[f"has_{c}"], cache[c])
            ds.add_frame(frame)
        ds.save_episode()
        total += len(idx)
        print(f"{os.path.basename(ep)}: {m['n_steps']} step ({m['mean_hz']} Hz) → {len(idx)} 프레임 ({args.fps} Hz)")

    ds.finalize()
    print(f"\n완료: episode {len(metas)} 개, {total} 프레임 ({total / args.fps:.0f} s) → {args.out}")
    print(f"팔 {arms}, 카메라 {cams}, 지시문 \"{task_text}\"")


if __name__ == "__main__":
    main()
