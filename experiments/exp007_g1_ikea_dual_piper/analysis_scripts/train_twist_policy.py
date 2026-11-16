"""오른팔 조이기 정책 학습 (공개 G1 데이터 → Piper 재생 성공분). 구조는 casil/policies/skill_arch.py 재사용 (diffusion/mlp).

입력: 이력 hist 프레임(간격 stride)의 관측(정규화) → 출력: 다음 chunk 프레임 행동(정규화). 30 Hz.
분할은 twist_dataset.build 의 G1 에피소드 단위 train/val/test. val 손실로 체크포인트 선택, test 는 시뮬 평가에서 1 회.
"""
import argparse
import json
import os
import sys
import time

import numpy as np
import torch

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
sys.path.insert(0, ROOT)
from casil.policies.skill_arch import build_model  # noqa: E402


def load(path):
    z = np.load(path)
    meta = json.loads(bytes(z["index_json"]).decode())
    eps = {s: [] for s in ("train", "val", "test")}
    for b in meta["blocks"]:
        key = f"b{b['i']}" if f"b{b['i']}/obs" in z.files else f"b{b['i']:05d}"
        eps[b["split"]].append((z[key + "/obs"], z[key + "/act"]))
    return eps, meta


def windows_hand(eps, hist, stride, chunk):
    """손 수준: Y_j = [손 yaw(t+1+j) − 손 yaw(t), 잡기(t+1+j)] — 실행기가 yaw(t) + Y_j 로 손 입력을 만듦."""
    X, Y = [], []
    for O, A in eps:
        T = len(O)
        for t in range(T - 1):
            idx = [max(t - k * stride, 0) for k in range(hist)]
            fut = [min(t + 1 + k, T - 1) for k in range(chunk)]
            y = A[fut].copy()
            y[:, 0] -= A[t, 0]
            X.append(O[idx].reshape(-1)); Y.append(y)
    return np.array(X, np.float32), np.array(Y, np.float32)


def windows(eps, hist, stride, chunk):
    """행동 chunk 는 모두 '예측 시점 t 의 측정 관절' 기준: Y_k = 명령(t+k) − q(t) (+ 그리퍼). 실행기(twist_policy)가
    q_target = q(t) + Y_k 로 쓰는 것과 맞춤. (이전 버전은 Y_k = 명령(t+k) − q(t+k) 로 학습해 실행과 어긋남 — 2026-11-10 수정)"""
    X, Y = [], []
    for O, A in eps:
        T = len(O)
        cmd = A[:, :6] + O[:, :6]               # 절대 명령 관절 (twist_dataset: A = cmd − q)
        for t in range(T):
            idx = [max(t - k * stride, 0) for k in range(hist)]
            fut = [min(t + k, T - 1) for k in range(chunk)]
            y = A[fut].copy()
            y[:, :6] = cmd[fut] - O[t, :6]
            X.append(O[idx].reshape(-1)); Y.append(y)
    if not X:
        return np.zeros((0, hist * eps_dim[0]), np.float32), np.zeros((0, chunk, eps_dim[1]), np.float32)
    return np.array(X, np.float32), np.array(Y, np.float32)


eps_dim = [17, 7]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--arch", default="diffusion")
    ap.add_argument("--hist", type=int, default=4)
    ap.add_argument("--stride", type=int, default=3)
    ap.add_argument("--chunk", type=int, default=16)
    ap.add_argument("--epochs", type=int, default=60)
    ap.add_argument("--batch", type=int, default=512)
    ap.add_argument("--lr", type=float, default=3e-4)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    torch.manual_seed(a.seed); np.random.seed(a.seed)
    eps, meta = load(a.data)
    od, ad = meta["obs_dim"], meta["act_dim"]
    eps_dim[0], eps_dim[1] = od, ad
    win = windows_hand if meta.get("action") == "hand" else windows
    Xtr, Ytr = win(eps["train"], a.hist, a.stride, a.chunk)
    Xva, Yva = win(eps["val"], a.hist, a.stride, a.chunk)
    O_all = np.concatenate([O for O, _ in eps["train"]]); A_all = Ytr.reshape(-1, Ytr.shape[-1])
    stats = dict(o_mu=O_all.mean(0), o_sd=O_all.std(0) + 1e-6, a_mu=A_all.mean(0), a_sd=A_all.std(0) + 1e-6)
    nx = lambda X: ((X.reshape(len(X), a.hist, od) - stats["o_mu"]) / stats["o_sd"]).reshape(len(X), a.hist * od)
    ny = lambda Y: (Y - stats["a_mu"]) / stats["a_sd"]
    Xtr, Ytr, Xva, Yva = nx(Xtr), ny(Ytr), nx(Xva), ny(Yva)
    cfg = dict(arch=a.arch, hist=a.hist, stride=a.stride, chunk=a.chunk, width=512, depth=4, unet_dims=(64, 128, 256),
               ddpm_steps=100, ddim_steps=10, x0_clip=8.0, obs_dim=od, act_dim=ad, fps=30, action=meta.get("action", "joint"))
    dev = "cuda" if torch.cuda.is_available() else "cpu"
    model = build_model(cfg, od, ad).to(dev)
    opt = torch.optim.AdamW(model.parameters(), lr=a.lr, weight_decay=1e-4)
    tX, tY = torch.tensor(Xtr, device=dev), torch.tensor(Ytr, device=dev)
    vX, vY = torch.tensor(Xva, device=dev), torch.tensor(Yva, device=dev)
    lossf = (lambda m, x, y: m.loss(x, y)) if a.arch == "diffusion" else (lambda m, x, y: torch.nn.functional.l1_loss(m(x).view_as(y), y))
    best, log = None, []
    os.makedirs(a.out, exist_ok=True)
    t0 = time.time()
    for ep in range(a.epochs):
        model.train()
        perm = torch.randperm(len(tX), device=dev)
        tl = []
        for s in range(0, len(perm), a.batch):
            j = perm[s:s + a.batch]
            l = lossf(model, tX[j], tY[j]); opt.zero_grad(); l.backward(); opt.step(); tl.append(l.item())
        model.eval()
        with torch.no_grad():
            torch.manual_seed(1234)
            vl = float(np.mean([lossf(model, vX[s:s + 4096], vY[s:s + 4096]).item() for s in range(0, len(vX), 4096)])) if len(vX) else float("nan")
        log.append(dict(epoch=ep, train=float(np.mean(tl)), val=vl))
        if np.isnan(vl):          # val 없음(점검용) → 마지막 epoch 저장
            vl = float(-ep)
        if best is None or vl < best:
            best = vl
            torch.save(dict(model=model.state_dict(), cfg=cfg, stats={k: v.tolist() for k, v in stats.items()}, epoch=ep, val=vl), os.path.join(a.out, "best.pt"))
        print(f"ep {ep} train {np.mean(tl):.4f} val {vl:.4f} ({time.time() - t0:.0f}s)", flush=True)
    json.dump(dict(args=vars(a), cfg=cfg, n_train=len(Xtr), n_val=len(Xva), n_blocks={k: len(v) for k, v in eps.items()}, log=log, best_val=best),
              open(os.path.join(a.out, "train_log.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
