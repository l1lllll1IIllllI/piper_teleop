"""BC-MLP 학습 (RunContext 표준 기록 + TensorBoard + 원자적 checkpoint + resume).

예)
  python scripts/train_bc.py --experiment EXP-001 --seed 0 --set axes.policy_force_input=none
  python scripts/train_bc.py --resume runs/EXP-001/<run_id>          # 같은 run 의 다음 segment 로 이어서 학습
"""
import argparse, copy, json, os, sys, time
from pathlib import Path
import numpy as np, h5py, torch, yaml

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from casil.expman.run import RunContext, atomic_write_json, now_iso
from casil.expman.provenance import REPO_ROOT, rel, sha256_file
from casil.policies.bc_mlp import MLP, BCPolicyRunner, FORCE_DATA_KEY, FORCE_ENV_MODE, base_obs_keys
from casil.eval.runner import evaluate


def set_by_path(d, path, value):
    ks = path.split(".")
    for k in ks[:-1]:
        d = d.setdefault(k, {})
    d[ks[-1]] = yaml.safe_load(value)


def load_split(h5_path, split, force_input, only_success, obs_keys):
    X, Y, n_traj = [], [], 0
    fk = FORCE_DATA_KEY[force_input]
    with h5py.File(h5_path, "r") as f:
        for name in f["data"]:
            g = f["data"][name]
            if g.attrs["split"] != split or (only_success and not g.attrs["success"]):
                continue
            T = g["actions"].shape[0]
            parts = [g["obs"][k][:T] for k in obs_keys]
            if fk is not None:
                parts.append(f[fk[0]][name][fk[1]][:T] if fk[0] == "priv" else g["obs"][fk[1]][:T])
            X.append(np.concatenate(parts, 1)); Y.append(g["actions"][:])
            n_traj += 1
    return np.concatenate(X).astype(np.float32), np.concatenate(Y).astype(np.float32), n_traj


def atomic_torch_save(obj, path: Path):
    tmp = path.with_name("." + path.name + ".tmp")
    torch.save(obj, tmp)
    torch.load(tmp, map_location="cpu", weights_only=False)   # 읽기 검증 후 교체
    os.replace(tmp, path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="configs/bc_mlp.yaml")
    ap.add_argument("--experiment", default=None)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--set", nargs="*", default=[])
    ap.add_argument("--resume", default=None, help="이어서 학습할 run 디렉터리 (같은 run_id, 새 segment)")
    ap.add_argument("--stop_after", type=int, default=None, help="(검증용) 이 grad step 에서 interrupted 로 중단")
    args = ap.parse_args()

    if args.resume:
        cfg = yaml.safe_load((Path(args.resume) / "config_resolved.yaml").read_text(encoding="utf-8"))
        man = json.loads((Path(args.resume) / "manifest.json").read_text(encoding="utf-8"))
        experiment_id, seed = man["experiment_id"], man["train_seed"]
    else:
        cfg = yaml.safe_load(open(args.config, encoding="utf-8"))
        for s in args.set:
            k, v = s.split("=", 1)
            set_by_path(cfg, k, v)
        experiment_id, seed = args.experiment, args.seed
        cfg["seed"] = seed
        dm = json.loads(Path(cfg["data"]["manifest"]).read_text(encoding="utf-8"))
        cfg["data_manifest"] = dict(dataset_id=dm["dataset_id"], sha256=dm["sha256"], path=cfg["data"]["path"], kind=dm["kind"])
    force_input = cfg["axes"]["policy_force_input"]
    tc = cfg["train"]
    dev = tc["device"] if torch.cuda.is_available() else "cpu"

    metric_cols = ["train_loss", "lr", "steps_per_s", "gpu_mem_mb", "val_loss", "val_action_saturation",
                   "val_rollout_success", "val_rollout_safe_success"]
    with RunContext(experiment_id, cfg, seed, kind="train", resume_dir=args.resume, metric_columns=metric_cols) as run:
        torch.manual_seed(seed); np.random.seed(seed)
        obs_keys = base_obs_keys((cfg.get("obs") or {}).get("exclude"))
        Xtr, Ytr, ntr = load_split(cfg["data"]["path"], "train", force_input, cfg["data"]["use_only_success"], obs_keys)
        Xva, Yva, nva = load_split(cfg["data"]["path"], "val", force_input, cfg["data"]["use_only_success"], obs_keys)
        run.manifest["data_usage"] = dict(train_traj=ntr, train_transitions=len(Xtr), val_traj=nva, val_transitions=len(Xva),
                                          normalization="train split only", pretrained=None, extra_data=None)
        model = MLP(Xtr.shape[1], Ytr.shape[1], tuple(cfg["model"]["hidden"]), cfg["model"]["dropout"]).to(dev)
        model.obs_mean.copy_(torch.as_tensor(Xtr.mean(0))); model.obs_std.copy_(torch.as_tensor(Xtr.std(0) + 1e-6))
        opt = torch.optim.AdamW(model.parameters(), lr=tc["lr"], weight_decay=tc["weight_decay"])
        sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=tc["grad_steps"])
        run.manifest["model"] = dict(params=sum(p.numel() for p in model.parameters()), in_dim=Xtr.shape[1], obs_keys=obs_keys + (["force"] if force_input != "none" else []),
                                     action="Δsetpoint/max_delta in [-1,1]^3", action_chunk=1, feedback_hz=20)
        step, best = 0, run.manifest.get("best_checkpoint")
        ck_dir = run.dir / "checkpoints"
        if args.resume:
            rs = sorted(ck_dir.glob("resume_*.pt"))
            if not rs:
                raise RuntimeError("재개용 checkpoint 없음")
            ck = torch.load(rs[-1], map_location="cpu", weights_only=False)
            model.load_state_dict(ck["model"]); opt.load_state_dict(ck["optimizer"]); sched.load_state_dict(ck["scheduler"])
            torch.set_rng_state(ck["rng_torch"]); np.random.set_state(ck["rng_numpy"])
            if ck.get("rng_cuda") is not None and dev == "cuda":
                torch.cuda.set_rng_state(ck["rng_cuda"])
            step = ck["grad_step"]
            run.set_resumed_from(rel(rs[-1]), step)
        from torch.utils.tensorboard import SummaryWriter
        tb = SummaryWriter(str(run.dir / "tb"), purge_step=step if step > 0 else None)
        Xtr_t, Ytr_t = torch.as_tensor(Xtr, device=dev), torch.as_tensor(Ytr, device=dev)
        Xva_t, Yva_t = torch.as_tensor(Xva, device=dev), torch.as_tensor(Yva, device=dev)
        g = torch.Generator(device=dev); g.manual_seed(seed * 1000 + step)
        t_start = time.time(); wall_base = run.manifest["counters"].get("train_wall_s", 0.0) if args.resume else 0.0
        if dev == "cuda":
            torch.cuda.reset_peak_memory_stats()
        loss_acc, n_acc, t_log = 0.0, 0, time.time()

        def save_ckpts(step):
            infer = dict(model=model.state_dict(), in_dim=Xtr.shape[1], out_dim=Ytr.shape[1], hidden=cfg["model"]["hidden"],
                         policy_arch="mlp", algorithm="bc", policy_force_input=force_input, obs_keys=run.manifest["model"]["obs_keys"],
                         grad_step=step, run_id=run.run_id, data_sha256=cfg["data_manifest"]["sha256"])
            p_inf = ck_dir / f"infer_{step:07d}.pt"
            atomic_torch_save(infer, p_inf)
            resume = dict(model=model.state_dict(), optimizer=opt.state_dict(), scheduler=sched.state_dict(), grad_step=step,
                          rng_torch=torch.get_rng_state(), rng_numpy=np.random.get_state(),
                          rng_cuda=torch.cuda.get_rng_state() if dev == "cuda" else None)
            atomic_torch_save(resume, ck_dir / f"resume_{step:07d}.pt")
            for old in sorted(ck_dir.glob("resume_*.pt"))[:-2]:   # 재개용은 최근 2개만 유지
                old.unlink()
            return p_inf

        while step < tc["grad_steps"]:
            model.train()
            idx = torch.randint(0, len(Xtr_t), (tc["batch_size"],), device=dev, generator=g)
            loss = torch.mean((model(Xtr_t[idx]) - Ytr_t[idx]) ** 2)
            if not torch.isfinite(loss):
                run.anomaly("nonfinite_loss", grad_step=step)
                raise FloatingPointError(f"NaN/Inf loss at step {step}")
            opt.zero_grad(set_to_none=True); loss.backward(); opt.step(); sched.step()
            step += 1
            loss_acc += loss.item(); n_acc += 1
            do_rollout = step % tc["rollout_eval_every"] == 0 or step == tc["grad_steps"]
            if step % tc["log_every"] == 0 or do_rollout:
                row = dict(grad_step=step, env_steps=0, epoch=round(step * tc["batch_size"] / len(Xtr), 3),
                           train_loss=loss_acc / n_acc, lr=sched.get_last_lr()[0],
                           steps_per_s=n_acc / (time.time() - t_log),
                           gpu_mem_mb=(torch.cuda.max_memory_allocated() / 2**20) if dev == "cuda" else None)
                if step % tc["val_loss_every"] == 0 or do_rollout:
                    model.eval()
                    with torch.no_grad():
                        row["val_loss"] = torch.mean((model(Xva_t) - Yva_t) ** 2).item()
                        row["val_action_saturation"] = torch.mean((model(Xva_t).abs() > 0.98).float()).item()
                if do_rollout:
                    p_inf = save_ckpts(step)
                    model.eval()
                    pol = BCPolicyRunner(copy.deepcopy(model).cpu(), force_input, "cpu", obs_keys=run.manifest["model"]["obs_keys"])
                    eid = f"{run.run_id}__val__{step:07d}"
                    sm = evaluate(pol, force_mode=FORCE_ENV_MODE[force_input], out_dir=run.dir / "evals" / eid, eval_id=eid,
                                  run_id=run.run_id, experiment_id=experiment_id, checkpoint_id=p_inf.name, checkpoint_step=step,
                                  split="val", n_episodes=tc["rollout_eval_episodes"], eval_purpose="train_time_val")
                    row.update(val_rollout_success=sm["success_rate"], val_rollout_safe_success=sm["safe_success_rate"])
                    key = (sm["safe_success_rate"], -row.get("val_loss", 1e9), step)
                    if best is None or tuple(best["key"]) <= key:
                        best = dict(checkpoint=rel(p_inf), grad_step=step, key=list(key), selected_by="val_rollout_safe_success, -val_loss, step")
                        run.manifest["best_checkpoint"] = best
                for k, v in row.items():
                    if isinstance(v, (int, float)) and k != "grad_step" and v is not None:
                        tb.add_scalar(k, v, step)
                run.update_counters(grad_steps=step, train_wall_s=round(wall_base + time.time() - t_start, 2))
                run.log_metrics(row)
                run.save_manifest()
                run.heartbeat(step)
                loss_acc, n_acc, t_log = 0.0, 0, time.time()
            if args.stop_after and step >= args.stop_after:
                save_ckpts(step)
                run.update_counters(grad_steps=step, train_wall_s=round(wall_base + time.time() - t_start, 2))
                tb.close()
                run.finish("interrupted", error=f"--stop_after {args.stop_after} (의도된 중단: resume 검증용)")
                return
        tb.close()
        run.update_counters(grad_steps=step, train_wall_s=round(wall_base + time.time() - t_start, 2))
        print(json.dumps(dict(run_dir=rel(run.dir), best=best), ensure_ascii=False))


if __name__ == "__main__":
    main()
