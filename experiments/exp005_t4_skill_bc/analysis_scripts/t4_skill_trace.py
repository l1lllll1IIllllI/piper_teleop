"""정책 vs 전문가(데이터셋 val 구간) 궤적 비교. 사용: python t4_skill_trace.py <run> <seed> [<seed> ...]
출력: scratchpad/t4_skill_trace_<run>_<seed>.npz (정책 trace) + 요약 출력."""
import sys, json
import numpy as np, h5py
sys.path.insert(0, r"C:\Users\PC\Desktop\Claude\casil")
sys.path.insert(0, r"C:\Users\PC\Desktop\Claude\casil\scripts")
from build_t4_skill_dataset import DEFAULT_EXPERT_KW, DEFAULT_T4_KW
from casil.tasks.t4_four_legs import T4Task, T4Config, run_episode
from casil.policies.skill_bc import FEAT_NAMES

OUT = r"C:\Users\PC\AppData\Local\Temp\claude\C--Users-PC-Desktop-Claude\2c91c55c-1007-4090-bcc1-0a3821fefc38\scratchpad"
run = sys.argv[1]; snap = sys.argv[2] == "snap"; seeds = [int(s) for s in sys.argv[3:]]
GM = [0.0, 0.012, 0.035] if snap else None
I = {n: k for k, n in enumerate(FEAT_NAMES)}
H5 = r"C:\Users\PC\Desktop\Claude\casil\datasets\processed\t4_skill_v1.h5"


def summarize(name, obs, act, label=None):
    rel = obs[:, I["rel_x"]:I["rel_z"] + 1] * 1e3
    z = obs[:, I["tcp_z"]]
    g = act[:, 6]
    tau = obs[:, I["wrist_tau"]]
    q6 = obs[:, I["q6"]]
    lines = [f"  {name}: T={len(obs)} rel0=({rel[0,0]:.1f},{rel[0,1]:.1f},{rel[0,2]:.1f}) relEnd=({rel[-1,0]:.1f},{rel[-1,1]:.1f},{rel[-1,2]:.1f}) "
             f"zmin={z.min():.4f} z0={z[0]:.4f} grip[min,max]=({g.min():.3f},{g.max():.3f}) tau_max={tau.max():.2f} q6[{q6[0]:.2f}→{q6[-1]:.2f}] "
             f"q6_range=({q6.min():.2f},{q6.max():.2f})"]
    # 시간대별 (매 2 s) rel xy, z-hole_z, grip
    for t in range(0, len(obs), 100):
        lines.append(f"    t={t*0.02:5.1f}s rel=({rel[t,0]:6.1f},{rel[t,1]:6.1f}) z-hole={rel[t,2]:6.1f}mm grip={g[t]:.3f} tau={tau[t]:.2f} q6={q6[t]:.2f}"
                     + (f" label={label[t]}" if label is not None else ""))
    return "\n".join(lines)


with h5py.File(H5, "r") as f:
    for seed in seeds:
        task = T4Task(T4Config(expert_kw=DEFAULT_EXPERT_KW, **DEFAULT_T4_KW,
                               skill_policy=dict(ckpt=f"experiments/exp005_t4_skill_bc/{run}/model.pt", ens=0.0, execute=8, grip_modes=GM)))
        for a in task._skill.values():
            a.trace = True
        traces = {}
        orig = task.hooks.get("skill_end")

        def on_end(a, job, ev, ctx, traces=traces):
            th = job.thread
            traces[f"{a}_h{job.cfg.hole}"] = dict(obs=ev["trace"]["obs"], act=ev["trace"]["act"], phase=ev["phase"],
                                                   locked=bool(th.locked), engaged=bool(th.engaged), seated=bool(th.seated),
                                                   depth_mm=round(float(th.last.get("depth", float("nan"))) * 1e3, 2) if isinstance(th.last, dict) else None,
                                                   turns=round(float(th.last.get("turns", float("nan"))), 2) if isinstance(th.last, dict) else None)
        task.hooks["skill_end"] = on_end
        r = run_episode(seed, task=task)
        print(f"seed {seed}: policy success={r['success']} n_locked={r['n_locked']} err={r.get('error')}")
        np.savez(f"{OUT}/t4_skill_trace_{run}_{seed}.npz", **{f"{k}_{kk}": v for k, d in traces.items() for kk, v in d.items() if kk in ("obs", "act")})
        for key, d in traces.items():
            print(f" [{key}] policy phase={d['phase']} engaged={d['engaged']} seated={d['seated']} locked={d['locked']} depth={d['depth_mm']}mm turns={d['turns']}")
            print(summarize("policy", d["obs"], d["act"]))
            sid = f"s{seed}_{key[0]}_{key[2:]}"
            if sid in f["segments"]:
                g = f["segments"][sid]
                print(f" [{key}] expert phase={g.attrs['expert_phase_final']} success={g.attrs['success']} search_steps={g.attrs['search_steps']}")
                print(summarize("expert", g["obs"][:], g["act"][:], g["label"][:]))
