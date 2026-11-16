"""T4 에피소드 재실행 + 궤적·접촉 기록 (진단, 특권). 결과 폴더와 같은 설정·시드로 다시 돌려 (시뮬·DDIM 샘플링 결정론적)
접촉 집계(on_chunk, 제어 주기 0.02 s 묶음 끝) 시점마다 두 팔 TCP·그리퍼 명령·단계·다리 자세·상판 위치와 '다른 다리' 접촉(팔 링크·다리·법선력)을 기록한다.
정책·전문가·T4 코드는 바꾸지 않음 (task._contacts 를 인스턴스에서 감쌈).

  python t4_traj_record.py --out <dir> --seeds 12,27 [--run diffusion_h10st10_c16_s0] [--tau_cap 1.2] [--procs 4]
  --run 없으면 스크립트 전문가 (DEFAULT_EXPERT_KW), --tau_cap 0 이면 필터 없음 (정책일 때만 의미).

출력 <out>/seed{seed}.npz: t (N,), tcp_L/tcp_R (N,3), grip_L/grip_R (N,), phase_L/phase_R (N,) int8, cur_L/cur_R (N,) int8 (-1 = 없음),
  leg_pos (N,4,3) 다리 몸체 원점, leg_ax (N,4,3) 다리 축(몸체 z), top (N,3)
     <out>/seed{seed}.json: run_episode 결과(log 포함) + contacts [t, arm, 팔 링크, 다리, 법선력 N, 그 팔 단계] + meta (stud_len, leg_len, 설정)
단계 코드 (팔마다): 0 = 다리 없음 (대기·치우기 뒤), 1 = 집기·운반 (current 있음, 기술 구간 아님), 2 = 기술 구간 (넣기·조이기·놓기 = 정책 또는 전문가)
"""
import argparse, json, os, sys
from multiprocessing import Pool
import numpy as np

ROOT = r"C:\Users\PC\Desktop\Claude\casil"
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "scripts"))


def one(args):
    seed, run, tau_cap, out = args
    import mujoco
    os.chdir(ROOT)
    from build_t4_skill_dataset import DEFAULT_EXPERT_KW, DEFAULT_T4_KW
    from casil.tasks.t4_four_legs import T4Task, T4Config, run_episode, ARMS
    kw = dict(DEFAULT_T4_KW)
    if run:
        pol = dict(ckpt=f"experiments/exp005_t4_skill_bc/{run}/model.pt", ens=0.0, execute=8, grip_modes=[0.0, 0.012, 0.035], done_lift=0.015,
                   infer_kw={"ddim_steps": 50})
        if tau_cap > 0:
            pol["safety"] = {"kind": "wrist_torque_cbf", "tau_cap": tau_cap, "gamma": 1.0}
        kw["skill_policy"] = pol
    task = T4Task(T4Config(expert_kw=DEFAULT_EXPERT_KW, **kw))
    env, m = task.env, task.env.model
    rows, contacts = [], []
    orig = task._contacts

    def phase(a):
        if task.ctx.get(a) is not None:
            return 2
        return 1 if task.current.get(a) is not None else 0

    def rec():
        orig()                                   # 원래 집계 (지표 동일)
        d = env.data
        ph = {a: phase(a) for a in ARMS}
        row = dict(t=float(d.time - task.t0))
        for a in ARMS:
            row[f"tcp_{a}"] = env.tcp_pose(a)[0].copy()
            row[f"grip_{a}"] = float(d.ctrl[env.grip[a]])
            row[f"phase_{a}"] = ph[a]
            row[f"cur_{a}"] = -1 if task.current.get(a) is None else int(task.current[a])
        row["leg_pos"] = np.stack([d.xpos[task.leg_body[i]] for i in range(4)]).copy()
        row["leg_ax"] = np.stack([d.xmat[task.leg_body[i]].reshape(3, 3)[:, 2] for i in range(4)]).copy()
        row["top"] = d.qpos[task.top_q:task.top_q + 3].copy()
        rows.append(row)
        f6 = np.zeros(6)
        for i in range(d.ncon):                  # task._contacts 와 같은 판정 ('다른 다리' = 그 팔이 지금 다루지 않는 다리)
            con = d.contact[i]
            b1, b2 = m.geom_bodyid[con.geom1], m.geom_bodyid[con.geom2]
            for a in ARMS:
                mine = (b1 in task.arm_bodies[a], b2 in task.arm_bodies[a])
                if not any(mine):
                    continue
                arm_b, other = (b1, b2) if mine[0] else (b2, b1)
                for l, bl in task.leg_body.items():
                    if other == bl and l != task.current[a]:
                        mujoco.mj_contactForce(m, d, i, f6)
                        contacts.append([row["t"], a, m.body(arm_b).name, l, round(abs(float(f6[0])), 2), ph[a]])

    task._contacts = rec                         # run() 이 Lockstep(on_chunk=self._contacts) 를 만들 때 이 함수를 씀
    r = run_episode(seed, task=task)
    T = len(rows)
    arr = dict(t=np.array([x["t"] for x in rows]), leg_pos=np.stack([x["leg_pos"] for x in rows]), leg_ax=np.stack([x["leg_ax"] for x in rows]),
               top=np.stack([x["top"] for x in rows]))
    for a in ARMS:
        arr[f"tcp_{a}"] = np.stack([x[f"tcp_{a}"] for x in rows])
        arr[f"grip_{a}"] = np.array([x[f"grip_{a}"] for x in rows])
        arr[f"phase_{a}"] = np.array([x[f"phase_{a}"] for x in rows], np.int8)
        arr[f"cur_{a}"] = np.array([x[f"cur_{a}"] for x in rows], np.int8)
    np.savez_compressed(os.path.join(out, f"seed{seed}.npz"), **arr)
    u = env.u
    meta = dict(run=run, tau_cap=tau_cap, stud_len=float(u.stud_len), leg_len=float(u.leg_len), leg_r=float(u.leg_r), n_rows=T,
                holes_true=[h.tolist() for h in task.holes_true], plan=task.plan, legs_of=task.legs_of)
    json.dump(dict(meta=meta, result=r, contacts=contacts), open(os.path.join(out, f"seed{seed}.json"), "w", encoding="utf-8"),
              ensure_ascii=False, default=lambda o: o.item() if hasattr(o, "item") else (o.tolist() if hasattr(o, "tolist") else str(o)))
    return seed, r["success"], r["n_locked"], r["arm_other_leg_steps"], len(contacts), T


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--seeds", required=True, help="쉼표 목록")
    ap.add_argument("--run", default="")
    ap.add_argument("--tau_cap", type=float, default=0.0)
    ap.add_argument("--procs", type=int, default=4)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    seeds = [int(s) for s in a.seeds.split(",")]
    for s in seeds:
        assert not os.path.exists(os.path.join(a.out, f"seed{s}.npz")), f"이미 있음: seed{s}"
    with Pool(min(a.procs, len(seeds))) as p:
        for seed, ok, nl, al, nc, T in p.imap_unordered(one, [(s, a.run, a.tau_cap, a.out) for s in seeds]):
            print(f"seed {seed}: success={ok} n_locked={nl} arm_other_leg_steps={al} 접촉행 {nc} 기록행 {T}", flush=True)


if __name__ == "__main__":
    main()
