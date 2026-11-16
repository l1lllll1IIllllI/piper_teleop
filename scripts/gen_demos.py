"""스크립트 전문가로 시연 생성 (생성 데이터 — 공개 데이터 아님).

- 전문가는 실행 시 관측(노이즈 구멍 추정, 고유수용, 측정 F/T)만 사용
- DART 식 섭동: 확률 p_noise 로 실행 행동에 가우시안 노이즈, 라벨은 깨끗한 전문가 행동
- 성공·실패 궤적 모두 저장 (BC 는 성공만 사용; IQL 등은 전체 + 보상)
- 정답(특권) 정보는 'priv/' 그룹에 분리 저장

실행: python scripts/gen_demos.py --n 400 --out data/peg_dev_v1
"""
import argparse, json, os, sys, time
import numpy as np, h5py
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from casil.envs.peg_insert import PegInsertEnv, EnvConfig
from casil.experts.scripted import ScriptedInserter
from casil.expman.provenance import code_fingerprint, sha256_file, env_info
from casil.expman.run import atomic_write_json, now_iso

OBS_KEYS = ("tip_rel_hole_est", "tip_vel", "setpoint_lead", "t_frac")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=400)
    ap.add_argument("--seed0", type=int, default=100000)
    ap.add_argument("--p_noise", type=float, default=0.3)
    ap.add_argument("--noise_std", type=float, default=0.3)
    ap.add_argument("--val_frac", type=float, default=0.2)
    ap.add_argument("--out", default="data/peg_dev_v1")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    h5_path = os.path.join(args.out, "demos.hdf5")
    tmp = h5_path + ".tmp"
    env = PegInsertEnv(EnvConfig(), force_mode="measured")
    ex = ScriptedInserter(env.cfg)
    split_rng = np.random.default_rng(12345)
    stats = []
    t0 = time.time()
    with h5py.File(tmp, "w") as f:
        g_data, g_priv = f.create_group("data"), f.create_group("priv")
        for i in range(args.n):
            seed = args.seed0 + i
            obs = env.reset(seed=seed)
            ex.reset()
            nrng = np.random.default_rng(seed + 7)
            O = {k: [obs[k]] for k in OBS_KEYS}
            O["ft_measured"], O["ft_estimated"] = [obs["priv_ft_measured"]], [obs["priv_ft_estimated"]]
            P = dict(contact_force=[obs["priv_contact_force"]], tip_rel_hole=[obs["priv_tip_rel_hole"]])
            A_lab, A_exe, R, D, modes, peaks = [], [], [], [], [], []
            for t in range(env.cfg.max_steps):
                a = ex.act(obs)
                modes.append(ex.mode)
                a_exe = a.copy()
                if nrng.random() < args.p_noise:
                    a_exe = np.clip(a + nrng.normal(0, args.noise_std, 3), -1, 1)
                obs, r, term, trunc, info = env.step(a_exe)
                A_lab.append(a); A_exe.append(a_exe); R.append(r); D.append(term); peaks.append(info["peak_force"])
                for k in OBS_KEYS:
                    O[k].append(obs[k])
                O["ft_measured"].append(obs["priv_ft_measured"]); O["ft_estimated"].append(obs["priv_ft_estimated"])
                P["contact_force"].append(obs["priv_contact_force"]); P["tip_rel_hole"].append(obs["priv_tip_rel_hole"])
                if term or trunc:
                    break
            split = "val" if split_rng.random() < args.val_frac else "train"
            gd = g_data.create_group(f"demo_{i}")
            go = gd.create_group("obs")   # 길이 T+1 (마지막은 next_obs 용)
            for k, v in O.items():
                go.create_dataset(k, data=np.asarray(v, np.float32))
            gd.create_dataset("actions", data=np.asarray(A_lab, np.float32))          # 라벨(깨끗한 전문가)
            gd.create_dataset("actions_executed", data=np.asarray(A_exe, np.float32))
            gd.create_dataset("rewards", data=np.asarray(R, np.float32))
            gd.create_dataset("terminals", data=np.asarray(D, np.bool_))               # 성공 종료만 terminal
            gd.create_dataset("timeouts", data=np.asarray([False] * (len(D) - 1) + [not D[-1]], np.bool_))
            gd.create_dataset("expert_mode", data=np.asarray(modes, np.int8))
            gd.attrs.update(dict(seed=seed, success=bool(info["success"]), n_steps=len(A_lab), split=split,
                                 max_contact_force=float(env.ep_stats["max_contact_force"]),
                                 viol_steps=int(env.ep_stats["viol_steps"])))
            gp = g_priv.create_group(f"demo_{i}")
            for k, v in P.items():
                gp.create_dataset(k, data=np.asarray(v, np.float32))
            gp.attrs.update(dict(hole_pos=env.hole_pos, hole_est=env.hole_est, friction=env.friction, solref_tc=env.solref_tc,
                                 ft_bias=env.ft_bias, motor_gain=env.motor_gain))
            stats.append(dict(i=i, seed=seed, split=split, success=bool(info["success"]), n=len(A_lab),
                              peak=float(env.ep_stats["max_contact_force"]), viol=int(env.ep_stats["viol_steps"]),
                              last_mode=ScriptedInserter.NAMES[modes[-1]], depth=info["depth"]))
        f.attrs.update(dict(env_config=json.dumps(env.config_dict()), obs_keys=json.dumps(list(OBS_KEYS) + ["ft_measured", "ft_estimated"]),
                            generator="ScriptedInserter+DART", p_noise=args.p_noise, noise_std=args.noise_std))
    os.replace(tmp, h5_path)
    succ = np.array([s["success"] for s in stats])
    def split_stats(sp):
        ss = [s for s in stats if s["split"] == sp]
        return dict(episodes=len(ss), success=sum(s["success"] for s in ss),
                    success_transitions=sum(s["n"] for s in ss if s["success"]), transitions=sum(s["n"] for s in ss))
    manifest = dict(
        dataset_id=os.path.basename(os.path.normpath(args.out)), created=now_iso(), kind="generated (scripted expert, NOT public data)",
        file="demos.hdf5", sha256=sha256_file(h5_path), size_bytes=os.path.getsize(h5_path), code_fingerprint=code_fingerprint(),
        env=env_info(), generator=dict(expert="ScriptedInserter (measured F/T + noisy hole estimate)", dart_p=args.p_noise, dart_std=args.noise_std,
                                       seeds=[args.seed0, args.seed0 + args.n - 1]),
        env_config=env.config_dict(), split_rule="trajectory-level, rng(12345) Bernoulli(val_frac) per episode",
        splits=dict(train=split_stats("train"), val=split_stats("val")),
        success_rate=float(succ.mean()), safe_success_rate=float(np.mean([s["success"] and s["viol"] == 0 for s in stats])),
        failure_last_mode={m: sum(1 for s in stats if not s["success"] and s["last_mode"] == m) for m in ScriptedInserter.NAMES},
        peak_force_quantiles=dict(zip(["p50", "p90", "max"], np.quantile([s["peak"] for s in stats], [0.5, 0.9, 1.0]).tolist())),
        reserved_eval_seed_ranges=dict(val_rollout=[300000, 300999], test=[200000, 200999]),
        gen_wall_s=round(time.time() - t0, 1),
    )
    atomic_write_json(os.path.join(args.out, "data_manifest.json"), manifest)
    with open(os.path.join(args.out, "episodes.csv"), "w", encoding="utf-8") as f:
        f.write("i,seed,split,success,n_steps,peak_contact_force_N,viol_steps,last_mode,final_depth_m\n")
        for s in stats:
            f.write(f"{s['i']},{s['seed']},{s['split']},{int(s['success'])},{s['n']},{s['peak']:.3f},{s['viol']},{s['last_mode']},{s['depth']:.5f}\n")
    print(json.dumps({k: manifest[k] for k in ("splits", "success_rate", "safe_success_rate", "failure_last_mode", "peak_force_quantiles", "gen_wall_s")}, indent=1))


if __name__ == "__main__":
    main()
