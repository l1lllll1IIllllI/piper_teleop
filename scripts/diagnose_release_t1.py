"""단계 조건부 BC 의 '잠기기 전 놓기' 실패 진단: val 실패·성공 seed 를 다시 실행하며 놓기(3) 전환 순간의 상태를 기록.
진단에만 시뮬레이터 특권 정보(나사 φ, φ_seat, seated, locked)를 쓴다 — 정책 입력에는 넣지 않음.
잠금 조건 (casil.envs.twist_thread): seated 이후 φ − φ_seat ≥ tau_tight / k_seat (= 0.4 / 5 rad ≈ 4.6°).

  python scripts/diagnose_release_t1.py --run v3_phase_s1 --tag val100_ens
→ <run>/eval_<tag>/release_diagnosis.json (+ 같은 데이터셋 val 전문가 에피소드의 놓기 전환 순간 손목 토크)
"""
import argparse, csv, json, os, sys
from multiprocessing import Pool
import numpy as np
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)


def diag(args):
    seed, ckpt = args
    import torch; torch.set_num_threads(1)
    from casil.tasks.t1_twist_leg import T1Task, T1Config
    from casil.envs.bimanual_utter import BimanualUtterEnv, SceneSpec
    from casil.policies.bc import BCRunner
    task = T1Task(T1Config(mode="full"), env=BimanualUtterEnv(scene=SceneSpec(gripper_force=20.0)))
    env = task.env; d = env.data
    pol = BCRunner(ckpt, temporal_ens=0.1)
    log = []
    orig = pol._update_phase

    def upd(prob):                                     # 매 제어 스텝 (추론 직전 관측 기준) 기록
        orig(prob)
        th = task.thread
        log.append(dict(t=d.time - task.t0, phase=pol.cur, p=prob.tolist(), tau_w=float(env.wrist_torque_est("L")),
                        q6=float(d.qpos[env.qadr["L"]][5]), grip=float(d.qpos[task.j7["L"]]),
                        seated=bool(th.seated), locked=bool(th.locked), engaged=bool(th.engaged),
                        past_seat_deg=None if th.phi_seat is None else float(np.degrees(th.phi - th.phi_seat))))
    pol._update_phase = upd
    pol.run(task, seed)
    out = dict(seed=seed, locked=bool(task.thread.locked), engaged=bool(task.thread.engaged))
    ph = np.array([r["phase"] for r in log])
    rel = np.where(ph == 3)[0]
    if len(rel):
        i = rel[0]; r = log[i]
        w = log[max(0, i - 25):i + 1]                  # 전환 전 0.5 s
        q6 = np.array([x["q6"] for x in log[max(0, i - 50):i + 1]])
        t_seat = next((x["t"] for x in log if x["seated"]), None)
        out.update(t_release=r["t"], seated_at_release=r["seated"], locked_at_release=r["locked"],
                   past_seat_deg_at_release=r["past_seat_deg"], tau_w_at_release=r["tau_w"],
                   tau_w_max_0p5s=max(x["tau_w"] for x in w), p_release_at_switch=r["p"][3],
                   p_release_first_gt_half=next((x["t"] for x in log if x["phase"] == 1 and x["p"][3] > 0.5), None),
                   q6_rate_last1s_dps=float(np.degrees(q6[-1] - q6[0]) / max(1e-9, 0.02 * (len(q6) - 1))),
                   t_seated=t_seat, past_seat_deg_max_before=max([x["past_seat_deg"] or -1e9 for x in log[:i + 1]]))
    out["t_locked"] = next((x["t"] for x in log if x["locked"]), None)
    return out


def expert_release_torque(h5):
    """데이터셋 val 성공 전문가 에피소드: 단계 라벨 1→3 전환 스텝의 왼손 손목 토크 (전문가 놓기 조건: ≥0.5 가 0.1 s 또는 ≥1.2)."""
    import h5py
    out = []
    with h5py.File(h5, "r") as f:
        for g in f["episodes"].values():
            if g.attrs["split"] != "val" or str(g.attrs["success"]).lower() != "true":
                continue
            lab = g["labels"]["expert_phase"][:]; tw = g["observations"]["left_wrist_torque"][:]
            i = np.where(lab == 3)[0]
            if len(i):
                out.append(dict(tau_w_at_label3=float(tw[i[0]]), tau_w_max_0p5s=float(tw[max(0, i[0] - 25):i[0] + 1].max())))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", default="v3_phase_s1")
    ap.add_argument("--tag", default="val100_ens")
    ap.add_argument("--n_ok", type=int, default=15)
    a = ap.parse_args()
    rd = os.path.join(ROOT, "experiments", "exp004_bc_t1", a.run)
    od = os.path.join(rd, f"eval_{a.tag}")
    outp = os.path.join(od, "release_diagnosis.json")
    if os.path.exists(outp):
        sys.exit(f"이미 존재 (덮어쓰지 않음): {outp}")
    rows = list(csv.DictReader(open(os.path.join(od, "episodes.csv"), encoding="utf-8")))
    fail = [int(r["seed"]) for r in rows if r["success"] != "True" and r["engaged"] == "True"]   # 맞물렸지만 못 잠근 실패
    ok = [int(r["seed"]) for r in rows if r["success"] == "True"][:a.n_ok]
    with Pool(12) as p:
        res = p.map(diag, [(s, os.path.join(rd, "model.pt")) for s in fail + ok])
    out = dict(run=a.run, tag=a.tag, fail_engaged=res[:len(fail)], success_sample=res[len(fail):],
               expert_val=expert_release_torque(os.path.join(ROOT, "datasets", "processed", "bimanual_v3_state.h5")))
    json.dump(out, open(outp, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    for k in ("fail_engaged", "success_sample"):
        for r in out[k]:
            print(k[:4], json.dumps({x: (round(v, 3) if isinstance(v, float) else v) for x, v in r.items()}, ensure_ascii=False))
    ex = out["expert_val"]
    print("expert", len(ex), "tau_w@label3 min/med", np.min([e["tau_w_at_label3"] for e in ex]), np.median([e["tau_w_at_label3"] for e in ex]))


if __name__ == "__main__":
    main()
