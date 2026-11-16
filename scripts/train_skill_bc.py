"""T4 기술 단위 상태 기반 BC (SkillChunkMLP) 학습 → experiments/exp005_t4_skill_bc/<run>/ (model.pt, train_log.json, config.json)

  python scripts/train_skill_bc.py --data datasets/processed/t4_skill_v1.h5 --run mlp_h3_c16_s0 --seed 0
train 의 성공 구간으로만 학습, 정규화 통계도 train 에서만. val 손실은 기록만 (모델 선택은 val seed T4 롤아웃 — scripts/eval_t4.py).
"""
import argparse, json, sys, time
from pathlib import Path
import numpy as np
import torch
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from casil.policies.skill_bc import SkillChunkDataset, SkillChunkMLP, OBS_DIM, ACT_DIM


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default="datasets/processed/t4_skill_v1.h5")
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
    ap.add_argument("--arms", default="L,R", help="학습에 쓰는 팔 (기본 둘 다, 팔 one-hot 으로 구별)")
    # 정책 구조 어블레이션 (casil/policies/skill_arch.py)
    ap.add_argument("--arch", default="mlp", choices=["mlp", "act", "diffusion"])
    ap.add_argument("--d_model", type=int, default=128); ap.add_argument("--nhead", type=int, default=4)
    ap.add_argument("--enc_layers", type=int, default=3); ap.add_argument("--dec_layers", type=int, default=3)
    ap.add_argument("--z_dim", type=int, default=32); ap.add_argument("--kl_w", type=float, default=10.0, help="act: KL 가중 (ACT 기본 10)")
    ap.add_argument("--unet_dims", default="64,128,256"); ap.add_argument("--ddpm_steps", type=int, default=100); ap.add_argument("--ddim_steps", type=int, default=10)
    ap.add_argument("--x0_clip", type=float, default=8.0)
    # 입력 어블레이션: 관측 열 제거 (casil/policies/skill_bc.py FEAT_NAMES 의 이름, 쉼표 구분). 예 wrist_tau | tip_off_x,tip_off_y,grasp_off
    ap.add_argument("--drop_feats", default="", help="제거할 관측 이름 (쉼표 구분, 기본 없음)")
    a = ap.parse_args()
    drop_feats = tuple(s for s in a.drop_feats.split(",") if s)
    out = ROOT / "experiments" / "exp005_t4_skill_bc" / a.run
    if out.exists():
        sys.exit(f"이미 존재 (덮어쓰지 않음): {out}")
    out.mkdir(parents=True)
    torch.manual_seed(a.seed); np.random.seed(a.seed)
    dev = "cuda" if torch.cuda.is_available() else "cpu"
    arms = tuple(a.arms.split(","))
    tr = SkillChunkDataset(ROOT / a.data, "train", a.hist, a.stride, a.chunk, arms=arms, drop_feats=drop_feats)
    va = SkillChunkDataset(ROOT / a.data, "val", a.hist, a.stride, a.chunk, stats=tr.stats, arms=arms, drop_feats=drop_feats)
    obs_dim = len(tr.keep)
    print(f"train {tr.n_segments} 구간 {len(tr)} 샘플, val {va.n_segments} 구간 {len(va)} 샘플, device {dev}, 관측 {obs_dim}/{OBS_DIM} 열"
          + (f" (제거 {','.join(drop_feats)})" if drop_feats else ""))
    dl = torch.utils.data.DataLoader(tr, batch_size=a.bs, shuffle=True, drop_last=True)
    from casil.policies.skill_arch import build_model, ACTPolicy
    cfg = dict(vars(a), unet_dims=tuple(int(v) for v in a.unet_dims.split(",")), drop_feats=list(drop_feats), obs_dim=obs_dim, act_dim=ACT_DIM,
               n_train_segments=tr.n_segments, n_val_segments=va.n_segments, n_train_samples=len(tr))
    model = build_model(cfg, obs_dim, ACT_DIM).to(dev)
    print(f"arch {a.arch}, 파라미터 {sum(p.numel() for p in model.parameters()) / 1e6:.2f} M")
    opt = torch.optim.AdamW(model.parameters(), lr=a.lr, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, a.epochs * len(dl))
    Xv, Yv = va.Xn.to(dev), va.Yn.to(dev)

    def train_loss(x, y):
        if a.arch == "act":
            pred, mu, logvar = model(x, y)
            return torch.nn.functional.l1_loss(pred, y) + a.kl_w * ACTPolicy.kl(mu, logvar)
        if a.arch == "diffusion":
            return model.loss(x, y)
        return torch.nn.functional.l1_loss(model(x), y)

    def val_l1():
        """val: 실행과 같은 결정적 예측(act: z=0, diffusion: DDIM 샘플) 의 L1. diffusion 은 비용 때문에 앞 8192 샘플만."""
        with torch.no_grad():
            n = min(len(Xv), 8192) if a.arch == "diffusion" else len(Xv)
            return float(torch.cat([torch.nn.functional.l1_loss(model(Xv[s]), Yv[s], reduction="none").mean((1, 2))
                                    for s in (slice(i, min(i + 8192, n)) for i in range(0, n, 8192))]).mean())
    log, w0 = [], time.time()
    for ep in range(a.epochs):
        model.train(); tot = 0.0
        for x, y in dl:
            x, y = x.to(dev), y.to(dev)
            loss = train_loss(x, y)
            opt.zero_grad(); loss.backward(); opt.step(); sched.step()
            tot += loss.item()
        model.eval()
        vl = val_l1()
        log.append(dict(epoch=ep + 1, train_loss=tot / len(dl), val_l1=vl))
        if (ep + 1) % 10 == 0 or ep == 0:
            print(f"epoch {ep + 1}: train {tot / len(dl):.4f}  val L1 {vl:.4f}  ({time.time() - w0:.0f} s)")
    torch.save(dict(model=model.state_dict(), stats=tr.stats, cfg=cfg), out / "model.pt")
    (out / "train_log.json").write_text(json.dumps(log, indent=1), encoding="utf-8")
    (out / "config.json").write_text(json.dumps(cfg, ensure_ascii=False, indent=1), encoding="utf-8")
    print("저장:", out, f"학습 {time.time() - w0:.0f} s")


if __name__ == "__main__":
    main()
