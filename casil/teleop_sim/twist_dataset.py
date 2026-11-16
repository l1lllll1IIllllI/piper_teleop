"""재생 기록(replay_twist rec npz) → 오른팔 조이기 정책 학습 배열 (exp007).

관측 (30 Hz, 실기에서 얻을 수 있는 것만 — 다리·구멍 위치는 '인식' 가정 ⚠️):
  qR(6) · 그리퍼 열림 gR(1) · 손목 토크 tauR(1) · TCP 기준 다리 축 위 점(3) · TCP 기준 구멍(3) · 다리 축 방향(3)
  → OBS_DIM = 17
행동: Δq = 다음 명령 관절(cmdR) − 현재 측정 관절(qR) (6) + 그리퍼 명령(1, 0 닫힘 / 1 열림) → ACT_DIM = 7
"""
from __future__ import annotations

import glob
import json
import os

import numpy as np

OBS_DIM, ACT_DIM = 17, 7


def obs_from(q, g, tau, tcp, leg_tip, leg_axis, hole):
    s = (tcp[2] - leg_tip[2]) / max(leg_axis[2], 0.3)
    p_axis = leg_tip + s * leg_axis
    return np.concatenate([q, [g], [tau], p_axis - tcp, hole - tcp, leg_axis]).astype(np.float32)


def episode_arrays(rec):
    T = len(rec["t"])
    O = np.stack([obs_from(rec["qR"][t], rec["gR"][t], rec["tauR"][t], rec["tcpR"][t], rec["leg_tip"][t], rec["leg_axis"][t], rec["hole"][t])
                  for t in range(T)])
    A = np.concatenate([rec["cmdR"] - rec["qR"], rec["gcmdR"][:, None]], 1).astype(np.float32)
    return O, A


HAND_OBS_DIM, HAND_ACT_DIM = OBS_DIM + 3, 2


def hand_extra(yaw_hist, closed_hist, fps=30.0):
    """손 수준 관측 추가분: [현재 잡기 명령, 마지막 잡기/놓기 변경 이후 손 회전(rad), 그 경과 시간(s)]."""
    c = bool(closed_hist[-1])
    j = len(closed_hist) - 1
    while j > 0 and bool(closed_hist[j - 1]) == c:
        j -= 1
    return np.array([float(c), yaw_hist[-1] - yaw_hist[j], (len(closed_hist) - 1 - j) / fps], np.float32)


def hand_episode_arrays(rec, yaw, closed):
    """rec(재생 기록) + 그 에피소드의 손 입력(yaw[k], closed[k]) → (O (T, 20), A (T, 2) = [절대 손 yaw, 잡기])."""
    ks = rec["k"].astype(int)
    # 마지막 변경 위치를 한 번에 계산 (hand_extra 와 같은 값, O(T))
    last = np.zeros(len(closed), int)
    for k in range(1, len(closed)):
        last[k] = last[k - 1] if bool(closed[k]) == bool(closed[k - 1]) else k
    O, A = [], []
    for t, k in enumerate(ks):
        base = obs_from(rec["qR"][t], rec["gR"][t], rec["tauR"][t], rec["tcpR"][t], rec["leg_tip"][t], rec["leg_axis"][t], rec["hole"][t])
        ex = np.array([float(closed[k]), yaw[k] - yaw[last[k]], (k - last[k]) / 30.0], np.float32)
        O.append(np.concatenate([base, ex]))
        A.append([yaw[k], float(closed[k])])
    return np.array(O, np.float32), np.array(A, np.float32)


def build_statgen_hand(gen_dir, out_path, splits=(("train", 800000), ("val", 810000)), cycles=60):
    """손 수준 데이터: 통계 시연의 손 입력은 seed 로 결정 (StatTwist(seed, cycles)) → 기록 프레임 k 와 맞춰 복원."""
    from casil.teleop_sim.replay import StatTwist
    out, index = {}, []
    for f in sorted(glob.glob(os.path.join(gen_dir, "rec", "s*.npz"))):
        sd = int(os.path.basename(f)[1:-4])
        split = [name for name, base in splits if base <= sd < base + 10000]
        if not split:
            continue
        rt = StatTwist(sd, cycles=cycles)
        O, A = hand_episode_arrays(dict(np.load(f)), rt.yaw["R"], rt.closed["R"])
        out[f"b{sd}/obs"], out[f"b{sd}/act"] = O, A
        index.append(dict(i=sd, seed=sd, split=split[0], n=len(O)))
    out["index_json"] = np.frombuffer(json.dumps(dict(obs_dim=HAND_OBS_DIM, act_dim=HAND_ACT_DIM, action="hand", blocks=index,
                                                      split="seed range")).encode(), dtype=np.uint8)
    np.savez_compressed(out_path, **out)
    return {s: sum(b["split"] == s for b in index) for s, _ in splits}


def build_statgen(gen_dir, out_path, splits=(("train", 800000), ("val", 810000), ("test", 820000))):
    """통계 생성 시연(gen_statgen_demos.py) → 학습 배열. 분할 = seed 구간 (생성 때 고정)."""
    summ = {}
    for p in glob.glob(os.path.join(gen_dir, "summary_w*.jsonl")):
        for l in open(p, encoding="utf-8"):
            r = json.loads(l)
            summ[r["seed"]] = r
    out, index = {}, []
    for f in sorted(glob.glob(os.path.join(gen_dir, "rec", "s*.npz"))):
        sd = int(os.path.basename(f)[1:-4])
        split = [name for name, base in splits if base <= sd < base + 10000]
        if not split:
            continue
        O, A = episode_arrays(dict(np.load(f)))
        out[f"b{sd}/obs"], out[f"b{sd}/act"] = O, A
        index.append(dict(i=sd, seed=sd, split=split[0], n=len(O), turns=summ.get(sd, {}).get("turns")))
    out["index_json"] = np.frombuffer(json.dumps(dict(obs_dim=OBS_DIM, act_dim=ACT_DIM, blocks=index, split="seed range")).encode(), dtype=np.uint8)
    np.savez_compressed(out_path, **out)
    return {s: sum(b["split"] == s for b in index) for s, _ in splits}


def build(rec_dir, out_path, split_seed=0, val_frac=0.1, test_frac=0.1):
    """블록 단위로 train/val/test 를 나눔 (같은 G1 에피소드는 같은 쪽으로 — 에피소드 번호로 분할)."""
    files = sorted(glob.glob(os.path.join(rec_dir, "rec", "b*.npz")))
    summ = {}
    for p in glob.glob(os.path.join(rec_dir, "summary_w*.jsonl")):
        for l in open(p, encoding="utf-8"):
            r = json.loads(l)
            summ[r["i"]] = r
    eps = sorted({summ[int(os.path.basename(f)[1:6])]["episode"] for f in files})
    rng = np.random.default_rng(split_seed)
    perm = rng.permutation(eps)
    n_val, n_test = int(len(eps) * val_frac), int(len(eps) * test_frac)
    split_of = {e: ("val" if k < n_val else "test" if k < n_val + n_test else "train") for k, e in enumerate(perm)}
    out = {}
    index = []
    for f in files:
        i = int(os.path.basename(f)[1:6])
        rec = dict(np.load(f))
        O, A = episode_arrays(rec)
        out[f"b{i:05d}/obs"], out[f"b{i:05d}/act"] = O, A
        index.append(dict(i=i, episode=summ[i]["episode"], split=split_of[summ[i]["episode"]], n=len(O),
                          turns=summ[i]["turns"], turn_ratio=summ[i]["turn_ratio"]))
    out["index_json"] = np.frombuffer(json.dumps(dict(obs_dim=OBS_DIM, act_dim=ACT_DIM, blocks=index,
                                                      split="by G1 episode", seed=split_seed)).encode(), dtype=np.uint8)
    np.savez_compressed(out_path, **out)
    n = {s: sum(b["split"] == s for b in index) for s in ("train", "val", "test")}
    return n
