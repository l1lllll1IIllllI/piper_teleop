"""Phase 5: T1 상태 기반 BC (ChunkMLP) 학습 → experiments/exp004_bc_t1/<run>/ (model.pt, train_log.json, config.json)
(scripts/train_bc.py 는 이전 갠트리 BC-MLP 실험용 — 별개)

  python scripts/train_bc_t1.py --data datasets/processed/bimanual_v2_state.h5 --run mlp_h3_c16
train 의 성공 sim 에피소드로만 학습, 정규화 통계도 train 에서만. val 손실은 기록만 (모델 선택은 val seed 롤아웃 성공률로 — eval_bc.py).
"""
import argparse, json, sys, time
from pathlib import Path
import numpy as np
import torch
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from casil.policies.bc import ChunkDataset, ChunkMLP, PhaseChunkMLP, OBS_DIM


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default="datasets/processed/bimanual_v2_state.h5")
    ap.add_argument("--run", required=True)
    ap.add_argument("--hist", type=int, default=3)
    ap.add_argument("--stride", type=int, default=5)
    ap.add_argument("--chunk", type=int, default=16)
    ap.add_argument("--width", type=int, default=512)
    ap.add_argument("--depth", type=int, default=4)
    ap.add_argument("--dropout", type=float, default=0.1)
    ap.add_argument("--epochs", type=int, default=60)
    ap.add_argument("--bs", type=int, default=512)
    ap.add_argument("--lr", type=float, default=3e-4)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--memory", action="store_true", help="기억 특징(지금까지 손 최저 높이) 추가 — casil.policies.bc.add_memory")
    ap.add_argument("--phase", action="store_true", help="단계 조건부 정책 (분류기 + 단계 one-hot 행동 정책), 데이터셋 v3 필요")
    ap.add_argument("--cls_w", type=float, default=0.5, help="분류 손실 가중")
    a = ap.parse_args()
    out = ROOT / "experiments" / "exp004_bc_t1" / a.run
    if out.exists():
        sys.exit(f"이미 존재 (덮어쓰지 않음): {out}")
    out.mkdir(parents=True)
    torch.manual_seed(a.seed); np.random.seed(a.seed)
    dev = "cuda" if torch.cuda.is_available() else "cpu"
    tr = ChunkDataset(ROOT / a.data, "train", a.hist, a.stride, a.chunk, memory=a.memory, phase=a.phase)
    va = ChunkDataset(ROOT / a.data, "val", a.hist, a.stride, a.chunk, stats=tr.stats, memory=a.memory, phase=a.phase)
    frame_dim = tr.X.shape[1] // a.hist
    print(f"train {tr.n_episodes} 에피소드 {len(tr)} 샘플, val {va.n_episodes} 에피소드 {len(va)} 샘플, device {dev}")
    dl = torch.utils.data.DataLoader(tr, batch_size=a.bs, shuffle=True, drop_last=True)
    if a.phase:
        model = PhaseChunkMLP(frame_dim * a.hist, a.chunk, a.width, a.depth, a.dropout).to(dev)
    else:
        model = ChunkMLP(frame_dim * a.hist, a.chunk, a.width, a.depth, a.dropout).to(dev)
    opt = torch.optim.AdamW(model.parameters(), lr=a.lr, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, a.epochs * len(dl))
    Xv, Yv = va.Xn.to(dev), va.Yn.to(dev)
    Pv = va.P.to(dev) if a.phase else None
    log, w0 = [], time.time()
    for ep in range(a.epochs):
        model.train(); tot = 0.0
        for b in dl:
            x, y = b[0].to(dev), b[1].to(dev)
            if a.phase:
                p = b[2].to(dev)
                loss = torch.nn.functional.l1_loss(model.act(x, p), y) + a.cls_w * torch.nn.functional.cross_entropy(model.cls(x), p)
            else:
                loss = torch.nn.functional.l1_loss(model(x), y)
            opt.zero_grad(); loss.backward(); opt.step(); sched.step()
            tot += loss.item()
        model.eval()
        with torch.no_grad():
            sl = [slice(i, i + 8192) for i in range(0, len(Xv), 8192)]
            fwd = (lambda s: model.act(Xv[s], Pv[s])) if a.phase else (lambda s: model(Xv[s]))
            vl = float(torch.cat([torch.nn.functional.l1_loss(fwd(s), Yv[s], reduction="none").mean((1, 2)) for s in sl]).mean())
            acc = float(torch.cat([(model.cls(Xv[s]).argmax(1) == Pv[s]).float() for s in sl]).mean()) if a.phase else None
        log.append(dict(epoch=ep + 1, train_loss=tot / len(dl), val_l1=vl, val_phase_acc=acc))
        if (ep + 1) % 10 == 0 or ep == 0:
            print(f"epoch {ep + 1}: train {tot / len(dl):.4f}  val L1 {vl:.4f}" + (f"  val 단계 정확도 {acc:.3f}" if a.phase else "") + f"  ({time.time() - w0:.0f} s)")
    cfg = dict(vars(a), obs_dim=OBS_DIM, frame_dim=frame_dim, n_train_episodes=tr.n_episodes, n_val_episodes=va.n_episodes, n_train_samples=len(tr))
    torch.save(dict(model=model.state_dict(), stats=tr.stats, cfg=cfg), out / "model.pt")
    (out / "train_log.json").write_text(json.dumps(log, indent=1), encoding="utf-8")
    (out / "config.json").write_text(json.dumps(cfg, ensure_ascii=False, indent=1), encoding="utf-8")
    print("저장:", out, f"학습 {time.time() - w0:.0f} s")


if __name__ == "__main__":
    main()
