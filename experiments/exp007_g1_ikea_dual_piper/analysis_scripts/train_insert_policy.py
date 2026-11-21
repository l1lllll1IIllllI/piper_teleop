"""B축 시범 ②: 보조 조건별 꽂기 데모로 정책 학습 (exp007, 2026-11-18). 터미널에서 진행 상황을 보기 좋게 출력.

데이터: collect_insert_demos.py 출력 (<demos>/<cond>/s<seed>.npz) 중 성공한 데모만.
  분할: seed 800000–800539 = train, 800540–800599 = val (체크포인트 선택용).
  변형 all = 성공 데모 전부 (같은 수집 시도 수 = 같은 수집 시간), eq = 세 조건 모두 같은 수 (가장 적은 조건 수에 맞춰 무작위 추출).
모델: MLP (casil/policies/skill_arch, width 512 · depth 4), 관측 이력 4프레임 (간격 3) → 다음 16프레임 행동 (Δq = 명령(t+k) − q(t)).
저장: runs/exp007_insert_<cond>_<variant>/best.pt (twist_policy.Policy 로 읽히는 형식) + train_log.json

    ~/casil_env/bin/python train_insert_policy.py --demos ~/casil/datasets/derived/insert_demos_v1 --conds none,cmd_cbf,ours --variants all,eq

구조 비교 (2026-11-18): --arch {mlp, act, dp} (기본 mlp = 위 동작 그대로). 같은 데모·창·정규화·분할, 모델만 바뀜.
  act = ACT (casil/policies/insert_act.py, 손실 L1 + 10·KL), dp = Diffusion Policy (casil/policies/insert_dp.py, 손실 잡음 MSE, EMA 저장).
  act/dp 는 lr 기본값 1e-4 (--lr 로 바꿈), 걸음 단위 warmup 500 + cosine. val 은 세 구조 모두 '실행 때 나오는 행동' 의 L1
  (act: z = 0, dp: EMA 가중치 · DDIM 10 · 고정 seed) 이라 서로 비교 가능. --arch act/dp 에 --tag 를 안 주면 tag = _<arch> (MLP 결과 덮어쓰기 방지).
    ~/casil_env/bin/python train_insert_policy.py --demos ~/casil/datasets/derived/insert_demos_v1 --conds ours --variants all --arch act --tag _act
"""
import argparse
import glob
import json
import os
import sys
import time

import numpy as np
import torch
from tqdm import tqdm

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
sys.path.insert(0, ROOT)
from casil.policies.skill_arch import build_model  # noqa: E402
from casil.policies import insert_arch  # noqa: E402
from casil.policies.insert_act import lr_lambda  # noqa: E402
from casil.policies.insert_dp import EMA  # noqa: E402

ARCH_LABEL = {"act": "ACT (CVAE + transformer)", "dp": "Diffusion Policy (1D UNet, DDIM)"}
NEW_ARGS = ("arch",)        # mlp 일 때 train_log.json 의 args 에서 빼는 새 옵션 (기존 출력과 같게)

VAL0 = 800540
NAMES = {"none": "보조 없음", "cmd_cbf": "명령 수준 CBF", "ours": "실측 상태 + 속도 제한 (우리)",
         "cmd_cbf_cam": "명령 CBF + 손목 카메라", "ours2_cam": "실측 상태 (멈춤 대신 어김 최소) + 카메라 (우리)"}
B, D, G, Y, C, R, X = "\033[1m", "\033[2m", "\033[32m", "\033[33m", "\033[36m", "\033[31m", "\033[0m"


def load_demos(path, cond):
    eps = []
    for f in sorted(glob.glob(os.path.join(path, cond, "s*.npz"))):
        z = np.load(f)
        if bool(z["success"]):
            eps.append((int(os.path.basename(f)[1:-4]), z["obs"], z["act"]))
    return eps


def windows(eps, hist, stride, chunk, label="meas"):
    """label: 'meas' = 미래 명령 − 지금 실측 관절 (기존) / 'cmd' = 미래 명령 − 지금 명령 (숨은 추종 어긋남이 라벨에 안 섞임, 2026-11-20)."""
    X_, Y_ = [], []
    for _, O, A in eps:
        T = len(O)
        cmd = A + O[:, :6]
        for t in range(T):
            idx = [max(t - k * stride, 0) for k in range(hist)]
            fut = [min(t + k, T - 1) for k in range(chunk)]
            X_.append(O[idx].reshape(-1)); Y_.append(cmd[fut] - (cmd[t] if label == "cmd" else O[t, :6]))
    return np.array(X_, np.float32), np.array(Y_, np.float32)


def train_one(name, tr, va, out, a, job, n_jobs):
    od, ad = tr[0][1].shape[1], tr[0][2].shape[1]
    Xtr, Ytr = windows(tr, a.hist, a.stride, a.chunk, a.label)
    Xva, Yva = windows(va, a.hist, a.stride, a.chunk, a.label)
    O_all = np.concatenate([O for _, O, _ in tr])
    st = dict(o_mu=O_all.mean(0), o_sd=O_all.std(0) + 1e-6, a_mu=Ytr.reshape(-1, ad).mean(0), a_sd=Ytr.reshape(-1, ad).std(0) + 1e-6)
    nx = lambda X_: ((X_.reshape(len(X_), a.hist, od) - st["o_mu"]) / st["o_sd"]).reshape(len(X_), -1) if len(X_) else np.zeros((0, a.hist * od), np.float32)
    ny = lambda Y_: (Y_ - st["a_mu"]) / st["a_sd"] if len(Y_) else np.zeros((0, a.chunk, ad), np.float32)
    cfg = dict(arch="mlp", hist=a.hist, stride=a.stride, chunk=a.chunk, width=512, depth=4, dropout=0.1, obs_dim=od, act_dim=ad, fps=30, action="joint")
    mlp = a.arch == "mlp"
    if not mlp:     # act/dp: 구조·학습 하이퍼파라미터를 cfg 에 담아 best.pt 에 저장 (dp 는 train 행동의 차원별 최소·최대 (z-score 공간) → 모델 안에서 [-1, 1] 로 옮김)
        Yn = ny(Ytr).reshape(-1, ad)
        cfg = insert_arch.make_cfg(a.arch, a.hist, a.stride, a.chunk, od, ad,
                                   **(dict(x0_lo=Yn.min(0).tolist(), x0_hi=Yn.max(0).tolist()) if a.arch == "dp" else {}))
        cfg["train"].update(lr=a.lr, batch=a.batch, epochs=a.epochs, seed=a.seed)
    cfg.update(obs_mode=a.obs, label=a.label)      # 평가 쪽 (eval_insert_policy) 이 읽어 관측·기준을 맞춤
    dev = "cuda" if torch.cuda.is_available() else "cpu"
    torch.manual_seed(a.seed)
    model = (build_model(cfg, od, ad) if mlp else insert_arch.build_model(cfg)).to(dev)
    ema, sched_step = None, None
    if mlp:
        opt = torch.optim.AdamW(model.parameters(), lr=a.lr, weight_decay=1e-4)
        sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, a.epochs)
    else:           # 걸음 단위 warmup + cosine (diffusion_policy 원본과 같은 모양), dp 는 EMA
        tc = cfg["train"]
        opt = torch.optim.AdamW(model.parameters(), lr=a.lr, weight_decay=tc["weight_decay"], betas=tuple(tc["betas"]))
        sched = None
        sched_step = torch.optim.lr_scheduler.LambdaLR(opt, lr_lambda(tc["warmup"], ((len(Xtr) + a.batch - 1) // a.batch) * a.epochs))
        if a.arch == "dp":
            ema = EMA(model, tc["ema_power"], tc["ema_max"])
    net = lambda: ema.model if ema is not None else model        # 저장·val 에 쓰는 가중치 (dp = EMA)
    tX, tY = torch.tensor(nx(Xtr), device=dev), torch.tensor(ny(Ytr), device=dev)
    vX, vY = torch.tensor(nx(Xva), device=dev), torch.tensor(ny(Yva), device=dev)
    n_par = sum(p.numel() for p in model.parameters())
    print(f"\n{B}{C}━━━ [{job}/{n_jobs}] {name} ━━━{X}")
    print(f"  데모   train {len(tr)}개 · val {len(va)}개   →  샘플 train {len(Xtr):,} · val {len(Xva):,}")
    if mlp:
        print(f"  모델   MLP 512×4 ({n_par / 1e6:.2f} M 파라미터) · 입력 {a.hist}×{od} → 출력 {a.chunk}×{ad} · 장치 {dev}")
        print(f"  학습   epoch {a.epochs} · batch {a.batch} · lr {a.lr} (cosine) · 손실 L1 (정규화된 Δq)")
    else:
        lossname = f"L1 + {cfg['kl_w']:g}·KL" if a.arch == "act" else "잡음 예측 MSE (DDPM 100)"
        print(f"  모델   {ARCH_LABEL[a.arch]} ({n_par / 1e6:.2f} M 파라미터) · 입력 {a.hist}×{od} → 출력 {a.chunk}×{ad} · 장치 {dev}")
        print(f"  학습   epoch {a.epochs} · batch {a.batch} · lr {a.lr} (warmup {cfg['train']['warmup']} + cosine) · 손실 {lossname}"
              f" · val = 실행 행동 L1{' (EMA · DDIM ' + str(cfg['ddim_steps']) + ')' if a.arch == 'dp' else ' (z = 0)'}")
    os.makedirs(out, exist_ok=True)
    best, best_ep, log, t0 = None, -1, [], time.time()
    n_b = (len(tX) + a.batch - 1) // a.batch
    step, step_log = 0, []

    def val_l1():   # act/dp: 실행 때와 같은 predict (dp 는 고정 seed 로 잡음 → epoch 끼리 비교 가능)
        g = torch.Generator(device=dev); g.manual_seed(0)
        return float(np.mean([torch.nn.functional.l1_loss(net().predict(vX[s:s + 8192], generator=g), vY[s:s + 8192]).item()
                              for s in range(0, len(vX), 8192)])) if len(vX) else float("nan")

    def snap(tag_):     # 학습 과정 영상용 중간 저장
        d_ = os.path.join(a.runs, f"{os.path.basename(out)}_{tag_}"); os.makedirs(d_, exist_ok=True)
        torch.save(dict(model=net().state_dict(), cfg=cfg, stats={k: v.tolist() for k, v in st.items()}, step=step), os.path.join(d_, "best.pt"))
    if 0 in a.save_steps:
        snap("st0")
    for ep in range(a.epochs):
        model.train()
        perm = torch.randperm(len(tX), device=dev)
        tl, parts = [], {}
        bar = tqdm(range(n_b), desc=f"  epoch {ep + 1:3d}/{a.epochs}", unit="batch", leave=False, ncols=100,
                   bar_format="{desc} |{bar}| {n_fmt}/{total_fmt} batch  {postfix}")
        t_ep = time.time()
        for b in bar:
            j = perm[b * a.batch:(b + 1) * a.batch]
            if mlp:
                loss = torch.nn.functional.l1_loss(model(tX[j]).view_as(tY[j]), tY[j])
            else:
                loss, pt = model.loss(tX[j], tY[j])
                for k_, v_ in pt.items():
                    parts.setdefault(k_, []).append(v_)
            opt.zero_grad(); loss.backward(); opt.step()
            if sched_step is not None:
                sched_step.step()
            if ema is not None:
                ema.step(model)
            tl.append(loss.item()); step += 1; step_log.append(tl[-1])
            if step in a.save_steps:
                snap(f"st{step}")
            if b % 5 == 0:
                bar.set_postfix_str(f"loss {np.mean(tl[-20:]):.4f}")
        if sched is not None:
            sched.step()
        t_ep = time.time() - t_ep
        model.eval()
        with torch.no_grad():
            if mlp:
                vl = float(np.mean([torch.nn.functional.l1_loss(model(vX[s:s + 8192]).view_as(vY[s:s + 8192]), vY[s:s + 8192]).item()
                                    for s in range(0, len(vX), 8192)])) if len(vX) else float("nan")
            else:
                vl = val_l1()
        improved = best is None or np.isnan(vl) or vl < best   # val 데모가 없으면 마지막 epoch 저장
        if improved:
            best, best_ep = vl, ep
            torch.save(dict(model=net().state_dict(), cfg=cfg, stats={k: v.tolist() for k, v in st.items()}, epoch=ep, val=vl), os.path.join(out, "best.pt"))
        if mlp:
            log.append(dict(epoch=ep, train=float(np.mean(tl)), val=vl))
        else:       # act: 손실 성분 (l1, kl) 도 기록. sec_train = 이 epoch 학습 걸음 시간 (val 제외)
            log.append(dict(epoch=ep, train=float(np.mean(tl)), val=vl, sec_train=round(t_ep, 2),
                            **{k_: float(torch.stack(v_).mean()) for k_, v_ in parts.items()}))
        if a.save_epochs and (ep + 1) in a.save_epochs:     # 학습 과정 영상용 중간 저장 (epoch 번호는 1부터)
            d_ = os.path.join(a.runs, f"{os.path.basename(out)}_ep{ep + 1}"); os.makedirs(d_, exist_ok=True)
            torch.save(dict(model=net().state_dict(), cfg=cfg, stats={k: v.tolist() for k, v in st.items()}, epoch=ep, val=vl), os.path.join(d_, "best.pt"))
        el = time.time() - t0
        eta = el / (ep + 1) * (a.epochs - ep - 1)
        mark = f"{G}★ 최고{X}" if improved else f"{D}(최고 {best:.4f} @ {best_ep + 1}){X}"
        if improved or (ep + 1) % 5 == 0 or ep == 0 or ep + 1 == a.epochs:
            tqdm.write(f"  epoch {ep + 1:3d}/{a.epochs}  train {np.mean(tl):.4f}  val {Y}{vl:.4f}{X}  {mark}   경과 {el:5.0f}s · 남음 {eta:4.0f}s")
    json.dump(dict(name=name, cfg=cfg, n_demo_train=len(tr), n_demo_val=len(va), n_train=len(Xtr), n_val=len(Xva), best_val=best, best_epoch=best_ep,
                   train_seeds=[s for s, _, _ in tr], log=log, step_loss=step_log, batches_per_epoch=n_b,
                   args={k: v for k, v in vars(a).items() if not (mlp and k in NEW_ARGS)}), open(os.path.join(out, "train_log.json"), "w"), indent=1)
    print(f"  {G}완료{X}: 최고 val {best:.4f} (epoch {best_ep + 1}) · {time.time() - t0:.0f}s → {out}/best.pt")
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--demos", required=True)
    ap.add_argument("--conds", default="none,cmd_cbf,ours")
    ap.add_argument("--variants", default="all,eq")
    ap.add_argument("--hist", type=int, default=4)
    ap.add_argument("--stride", type=int, default=3)
    ap.add_argument("--chunk", type=int, default=16)
    ap.add_argument("--epochs", type=int, default=150)
    ap.add_argument("--batch", type=int, default=256)
    ap.add_argument("--lr", type=float, default=None, help="기본: mlp 3e-4, act/dp 1e-4")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--runs", default=os.path.join(ROOT, "runs"))
    ap.add_argument("--save_epochs", default="", help="중간 저장할 epoch (1부터, 쉼표) — 예 1,5,15,40,150")
    ap.add_argument("--save_steps", default="", help="중간 저장할 학습 단계(batch 수, 0 = 학습 전) — 예 0,20,50,100")
    ap.add_argument("--obs", choices=("base", "trk"), default="base", help="trk = 관측에 추종 어긋남 (지금 명령 − 실측 관절, 6) 추가 — 실제 PiPER 도 둘 다 읽힘 (2026-11-20)")
    ap.add_argument("--label", choices=("meas", "cmd"), default="meas", help="행동 기준: meas = 실측 관절 (기존), cmd = 지금 명령")
    ap.add_argument("--tag", default="", help="결과 폴더 이름 뒤에 붙일 말")
    ap.add_argument("--arch", choices=("mlp",) + insert_arch.ARCHS, default="mlp",
                    help="mlp (기존) · act (ACT) · dp (Diffusion Policy). act/dp 에 --tag 가 없으면 tag = _<arch>")
    a = ap.parse_args()
    if a.lr is None:
        a.lr = 3e-4 if a.arch == "mlp" else insert_arch.TRAIN_LR[a.arch]
    if a.arch != "mlp" and not a.tag:
        a.tag = f"_{a.arch}"
    torch.set_num_threads(2)        # CPU 는 거의 안 씀 (데이터 전부 GPU) — 다른 시뮬 작업 방해 않게
    a.save_epochs = [int(x) for x in a.save_epochs.split(",") if x]
    a.save_steps = [int(x) for x in a.save_steps.split(",") if x]
    conds, variants = a.conds.split(","), a.variants.split(",")
    data = {c: load_demos(a.demos, c) for c in conds}
    if a.obs == "trk":       # 기록의 act_t = cmd_t − q_t (그 프레임에 낸 명령 − 그 뒤 실측) = 그 순간의 추종 어긋남
        data = {c: [(s_, np.concatenate([O, A], 1).astype(np.float32), A) for s_, O, A in E_] for c, E_ in data.items()}
    split = {c: ([e for e in data[c] if e[0] < VAL0], [e for e in data[c] if e[0] >= VAL0]) for c in conds}
    n_eq = min(len(split[c][0]) for c in conds)
    print(f"{B}B축 시범: 보조 조건별 꽂기 정책 학습{X}  ({time.strftime('%Y-%m-%d %H:%M')})")
    print(f"  데모 폴더 {a.demos}")
    for c in conds:
        print(f"  · {NAMES.get(c, c):24s} 성공 데모 train {len(split[c][0]):3d} · val {len(split[c][1]):3d}")
    print(f"  변형: all = 성공 데모 전부 / eq = 조건마다 train {n_eq}개로 맞춤")
    jobs = [(v, c) for v in variants for c in conds]
    res = {}
    for k, (v, c) in enumerate(jobs, 1):
        tr, va = split[c]
        if v == "eq":
            rng = np.random.default_rng(a.seed)
            tr = [tr[i] for i in sorted(rng.choice(len(tr), n_eq, replace=False))]
        res[f"{c}_{v}"] = train_one(f"{NAMES.get(c, c)} · {v}", tr, va, os.path.join(a.runs, f"exp007_insert_{c}_{v}{a.tag}"), a, k, len(jobs))
    print(f"\n{B}전체 완료{X}")
    for k_, v_ in res.items():
        print(f"  {k_:16s} 최고 val L1 {v_:.4f}")


if __name__ == "__main__":
    main()
