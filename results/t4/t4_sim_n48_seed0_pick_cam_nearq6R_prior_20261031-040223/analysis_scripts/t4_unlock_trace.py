"""조였다 풀린 R 가까운 다리(leg 3, hole 1) 원인: 원래 설정 그대로 돌리며 Lockstep on_chunk 에서 leg 3 과 팔의 접촉, 잠김 전이 기록.
  python t4_unlock_trace.py seed[,seed...] → t4_unlock_trace_<seeds>.json"""
import sys, os, json
import numpy as np, mujoco
from multiprocessing import Pool
from casil.tasks.t4_four_legs import T4Task, T4Config, run_episode

EXPERT = {"tip_bias_k": 1.5, "tip_bias_after": 6, "insert_time": 25}


class UnlockTask(T4Task):
    def _contacts(self):
        super()._contacts()
        m, d = self.env.model, self.env.data
        t = float(d.time - self.t0)
        th = self.env.threads[1 * 4 + 3]
        rec = self.__dict__.setdefault("_rec", dict(contacts=[], lock=[], last_locked=False))
        if bool(th.locked) != rec["last_locked"]:
            last = th.last or {}
            rec["lock"].append(dict(t=round(t, 3), locked=bool(th.locked), tau=last.get("tau"), f_axial=last.get("f_axial"),
                                    current=dict(self.current), q6=float(d.qpos[self.env.qadr["R"]][5]), grip=float(d.ctrl[self.env.grip["R"]])))
            rec["last_locked"] = bool(th.locked)
        leg3 = self.leg_body[3]
        f6 = np.zeros(6)
        for i in range(d.ncon):
            con = d.contact[i]
            b1, b2 = m.geom_bodyid[con.geom1], m.geom_bodyid[con.geom2]
            if leg3 not in (b1, b2):
                continue
            other = b2 if b1 == leg3 else b1
            for a in ("L", "R"):
                if other in self.arm_bodies[a]:
                    mujoco.mj_contactForce(m, d, i, f6)
                    c = rec["contacts"]
                    g1, g2 = m.geom(con.geom1).name, m.geom(con.geom2).name
                    if c and c[-1]["arm"] == a and c[-1]["g"] == (g1, g2) and t - c[-1]["t_end"] < 0.05:
                        c[-1]["t_end"] = round(t, 3); c[-1]["n"] += 1; c[-1]["maxN"] = max(c[-1]["maxN"], abs(float(f6[0])))
                    else:
                        c.append(dict(arm=a, g=(g1, g2), t=round(t, 3), t_end=round(t, 3), n=1, maxN=abs(float(f6[0])),
                                      locked=bool(th.locked), current=dict(self.current),
                                      hand=np.round(self.env.tcp_pose(a)[0], 4).tolist(), leg_top=np.round(d.xpos[leg3], 4).tolist()))


def one(seed):
    t = UnlockTask(T4Config(supply_mode="pick", perception="camera", expert_kw=EXPERT, near_q6_start={"R": -0.25}))
    r = run_episode(seed, task=t)
    rec = t.__dict__.get("_rec", {})
    p1 = [p for p in r["per_leg"] if p["hole"] == 1][0]
    log = [x for x in r["log"]["R"] if x["hole"] == 1][0]
    return dict(seed=seed, n_locked=r["n_locked"], r_near=p1, r_log=dict(t_start=log["t_start"], t_end=log["t_end"], phase=log.get("phase")),
                other_leg=(r["arm_other_leg_steps"], r["arm_other_leg_maxN"]), lock=rec.get("lock", []), contacts=rec.get("contacts", []))


if __name__ == "__main__":
    seeds = [int(s) for s in sys.argv[1].split(",")]
    with Pool(min(12, len(seeds))) as p:
        rs = p.map(one, seeds)
    for r in rs:
        print(f"\nseed {r['seed']}: n_locked {r['n_locked']} R near locked {r['r_near']['locked']} t_locked {r['r_near']['t_locked']} R log {r['r_log']} other {r['other_leg']}")
        for l in r["lock"]:
            print("  lock", l)
        for c in r["contacts"]:
            print("  contact", c)
    out = os.path.join(os.path.dirname(__file__), f"t4_unlock_trace_{'_'.join(str(s) for s in seeds)}.json")
    json.dump(rs, open(out, "w"), default=str)
    print("saved", out)
