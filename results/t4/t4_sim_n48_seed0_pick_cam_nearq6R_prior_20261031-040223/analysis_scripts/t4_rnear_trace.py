"""T4 pick+camera+near_q6_start R −0.25 에서 지정 시드의 R 가까운 구멍(h1) 넣기·조이기·놓기 추적.
  python t4_rnear_trace.py seed[,seed...] [leg_time] → t4_rnear_trace_<seeds>[_lt<leg_time>].json
넣기: 누르기마다 실제 다리 끝−실제 구멍, 명령, 보정. 조이기·놓기·놓은 뒤 2 s: q6, 나사 phi/깊이/seated/locked/weld 토크, 그립.
"""
import sys, os, json, threading
import numpy as np
from multiprocessing import Pool
import casil.tasks.t4_four_legs as T4
from casil.tasks.t4_four_legs import T4Task, T4Config, run_episode
from casil.tasks.t1_twist_leg import ScriptedTwister

EXPERT = {"tip_bias_k": 1.5, "tip_bias_after": 6, "insert_time": 25}
TRACES = []
_lock = threading.Lock()
LEG_TIME = 40.0


class TracedTwister(ScriptedTwister):
    def run(self, task):
        self.trace, self.n_goto, self._t_last = [], 0, -1.0
        self.hole_err = (np.asarray(task.info["hole_est"])[:2] - np.asarray(task.info["hole_true"])[:2]) * 1e3
        try:
            ev = super().run(task)
            if task.cfg.hole == 1 and task.cfg.arm == "R":
                self.label = 4                                             # 놓은 뒤 3 s: 새 목표 없이(원래 실행과 같게) 스텝만 진행하며 관찰
                for _ in range(30):
                    self._wait(task, 0.1)
                    self._sample(task, float(task.env.data.time - task.t0))
        except BaseException:
            import traceback; traceback.print_exc()
            raise
        if task.cfg.hole == 1 and task.cfg.arm == "R":
            th = task.thread
            with _lock:
                TRACES.append(dict(arm="R", hole=1, ev={k: v for k, v in ev.items() if not isinstance(v, np.ndarray)},
                                   hole_err_mm=np.round(self.hole_err, 2).tolist(), q6_hi=float(task.env.jrange["R"][5, 1]),
                                   final=dict(engaged=bool(th.engaged), seated=bool(th.seated), locked=bool(th.locked),
                                              lock_count=int(th.lock_count), phi=float(th.phi or 0), t_locked=th.t_locked),
                                   samples=self.trace))
        return ev

    def _goto(self, task, xyz, q6, secs, integrate=False, until=None, correct_xy=True):
        r = super()._goto(task, xyz, q6, secs, integrate, until, correct_xy)
        self.n_goto += 1
        self._q6_cmd = q6
        if task.cfg.hole != 1 or task.cfg.arm != "R":
            return r
        env, a, d, th = task.env, task.cfg.arm, task.env.data, task.thread
        t = float(d.time - task.t0)
        if self.label == 0:
            off = task.grasp_offset()
            hole = task.info["hole_est"]
            z_press = hole[2] - self.press + off
            kind = "press" if abs(xyz[2] - z_press) < 1e-7 and correct_xy == self.press_correct_xy else None
            if kind is None and secs == 0.3:
                kind = "descend"
            if kind is None and (secs == 0.8 and integrate):
                kind = "align"
            if kind is None:
                return r
            Rt = d.xmat[th.top].reshape(3, 3)
            hole_now = d.xpos[th.top] + Rt @ th.hp
            tip = d.xpos[th.leg]
            p, R = self._pose(task)
            self.trace.append(dict(kind=kind, t=round(t, 3), n=self.n_goto,
                                   cmd_m_est=np.round((np.asarray(xyz)[:2] - hole[:2]) * 1e3, 2).tolist(),
                                   hand_m_cmd=np.round((p[:2] - np.asarray(xyz)[:2]) * 1e3, 2).tolist(),
                                   tip_m_hole=np.round((tip[:2] - hole_now[:2]) * 1e3, 2).tolist(),
                                   tip_dz=round(float(tip[2] - hole_now[2]) * 1e3, 2),
                                   tcp_tilt_off=np.round(R[:2, 2] * off * 1e3, 2).tolist(),
                                   corr=np.round(self._corr * 1e3, 2).tolist(), q6=round(float(q6), 3),
                                   engaged=bool(th.engaged), grip=round(float(d.ctrl[env.grip[a]]), 4)))
            return r
        if t - self._t_last < 0.1:
            return r
        self._sample(task, t)
        return r

    def _sample(self, task, t):
        env, a, d, th = task.env, task.cfg.arm, task.env.data, task.thread
        q6 = self._q6_cmd
        self._t_last = t
        last = th.last or {}
        self.trace.append(dict(kind="twist", label=self.label, t=round(t, 2), q6=round(float(d.qpos[env.qadr[a]][5]), 3),
                               q6_cmd=round(float(q6), 3), phi=round(float(th.phi or 0), 3), depth=round(float(last.get("depth", 0)) * 1e3, 2),
                               engaged=bool(th.engaged), seated=bool(th.seated), locked=bool(th.locked), lock_count=int(th.lock_count),
                               tau=round(float(last.get("tau", 0)), 3), tau_wrist=round(float(env.wrist_torque_est(a)), 3),
                               grip=round(float(d.ctrl[env.grip[a]]), 4), hand_z=round(float(self._pose(task)[0][2]), 4),
                               corr=np.round(self._corr * 1e3, 2).tolist(), hand_xy=np.round(self._pose(task)[0][:2], 4).tolist(),
                               leg_xy=np.round(d.xpos[th.leg][:2], 4).tolist()))


T4.ScriptedTwister = TracedTwister


def one(seed):
    TRACES.clear()
    t = T4Task(T4Config(supply_mode="pick", perception="camera", expert_kw=EXPERT, near_q6_start={"R": -0.25}, leg_time=LEG_TIME))
    r = run_episode(seed, task=t)
    p1 = [p for p in r["per_leg"] if p["hole"] == 1][0]
    return dict(seed=seed, n_locked=r["n_locked"], locked=[p["locked"] for p in r["per_leg"]], r_near=p1, error=r.get("error"),
                phases=[x.get("phase") for a in "LR" for x in r["log"][a]], other_leg=(r["arm_other_leg_steps"], r["arm_other_leg_maxN"]),
                traces=list(TRACES))


def _init(lt):
    global LEG_TIME
    LEG_TIME = lt


if __name__ == "__main__":
    seeds = [int(s) for s in sys.argv[1].split(",")]
    lt = float(sys.argv[2]) if len(sys.argv) > 2 else 40.0
    with Pool(min(12, len(seeds)), initializer=_init, initargs=(lt,)) as p:
        rs = p.map(one, seeds)
    for r in rs:
        print(f"seed {r['seed']}: n_locked {r['n_locked']} locked {r['locked']} R near {r['r_near']} phases {r['phases']} other {r['other_leg']} error {r['error']}")
    tag = "_".join(str(s) for s in seeds[:4]) + (f"_etc{len(seeds)}" if len(seeds) > 4 else "")
    out = os.path.join(os.path.dirname(__file__), f"t4_rnear_trace_{tag}{'' if lt == 40.0 else f'_lt{lt:g}'}.json")
    json.dump(rs, open(out, "w"))
    print("saved", out)
