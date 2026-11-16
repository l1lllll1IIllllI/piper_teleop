"""R 조이기 중 L 가까운 구멍(h0) 넣기 실패 추적. 상판 자세(xy·yaw) 0.1 s 마다, L h0 누르기마다 끝−실제구멍·실제구멍−추정구멍,
두 팀 단계 전이 시각(넣기/조이기/놓기). 설정 var: 'prior' = (a)+(가), 'a' = (a) 만.
  python t4_lnear_trace.py seed[,seed...] var → t4_lnear_trace_<var>_<seeds>.json"""
import sys, os, json, threading
import numpy as np, mujoco
from multiprocessing import Pool
import casil.tasks.t4_four_legs as T4
from casil.tasks.t4_four_legs import T4Task, T4Config, run_episode
from casil.tasks.t1_twist_leg import ScriptedTwister

EXPERT = {"tip_bias_k": 1.5, "tip_bias_after": 6, "insert_time": 25}
CFG = {"a": dict(near_q6_start={"R": -0.25}),
       "prior": dict(near_q6_start={"R": -0.25}, near_search_prior={"R": [0.0029, 0.0034]}, near_tip_bias_max={"R": 0.005})}
REC = dict(presses=[], phases=[])
_lock = threading.Lock()


class TracedTwister(ScriptedTwister):
    def run(self, task):
        self._last_label = None
        self.hole_err = (np.asarray(task.info["hole_est"])[:2] - np.asarray(task.info["hole_true"])[:2]) * 1e3
        ev = super().run(task)
        with _lock:
            REC["phases"].append(dict(arm=task.cfg.arm, hole=task.cfg.hole, kind="end", t=round(float(task.env.data.time - task.t0_abs), 2),
                                      ev={k: v for k, v in ev.items() if not isinstance(v, np.ndarray)}, hole_err_mm=np.round(self.hole_err, 2).tolist()))
        return ev

    def _goto(self, task, xyz, q6, secs, integrate=False, until=None, correct_xy=True):
        r = super()._goto(task, xyz, q6, secs, integrate, until, correct_xy)
        d = task.env.data
        t = float(d.time - task.t0_abs)
        if self.label != self._last_label:
            with _lock:
                REC["phases"].append(dict(arm=task.cfg.arm, hole=task.cfg.hole, kind=f"label{self.label}", t=round(t, 2)))
            self._last_label = self.label
        if not (task.cfg.arm == "L" and task.cfg.hole == 0 and self.label == 0):
            return r
        off = task.grasp_offset()
        hole = task.info["hole_est"]
        z_press = hole[2] - self.press + off
        if abs(xyz[2] - z_press) > 1e-7 or correct_xy != self.press_correct_xy:
            return r
        th = task.thread
        Rt = d.xmat[th.top].reshape(3, 3)
        hole_now = d.xpos[th.top] + Rt @ th.hp
        tip = d.xpos[th.leg]
        p, R = self._pose(task)
        with _lock:
            REC["presses"].append(dict(t=round(t, 2), cmd_m_est=np.round((np.asarray(xyz)[:2] - hole[:2]) * 1e3, 2).tolist(),
                                       hole_now_m_est=np.round((hole_now[:2] - hole[:2]) * 1e3, 2).tolist(),
                                       tip_m_hole=np.round((tip[:2] - hole_now[:2]) * 1e3, 2).tolist(),
                                       tip_m_est=np.round((tip[:2] - hole[:2]) * 1e3, 2).tolist(),
                                       tip_dz=round(float(tip[2] - hole_now[2]) * 1e3, 2), tilt_off=np.round(R[:2, 2] * off * 1e3, 2).tolist(),
                                       corr=np.round(self._corr * 1e3, 2).tolist(), engaged=bool(th.engaged)))
        return r


T4.ScriptedTwister = TracedTwister


class TopTask(T4Task):
    def reset(self, seed):
        super().reset(seed)
        self.env._t0_task = self.t0      # LegJob 에 과제 시작 시각 전달 (로그 시각과 같은 기준)

    def _contacts(self):
        super()._contacts()
        d = self.env.data
        t = float(d.time - self.t0)
        rec = self.__dict__.setdefault("_top", dict(t_last=-1.0, rows=[]))
        if t - rec["t_last"] < 0.1:
            return
        rec["t_last"] = t
        q = d.qpos[self.top_q:self.top_q + 7]
        qr, dq = np.zeros(4), np.zeros(3)
        mujoco.mju_negQuat(qr, self.top_init[3:]); mujoco.mju_mulQuat(qr, q[3:], qr); mujoco.mju_quat2Vel(dq, qr, 1.0)
        rec["rows"].append([round(t, 2), *np.round((q[:2] - self.top_init[:2]) * 1e3, 3).tolist(), round(float(np.degrees(dq[2])), 4), round(float(q[2] - self.top_init[2]) * 1e3, 3)])


_orig_init = T4.LegJob.__init__


def _legjob_init(self, env, *a, **k):
    _orig_init(self, env, *a, **k)
    self.t0_abs = getattr(env, "_t0_task", 0.0)


T4.LegJob.__init__ = _legjob_init


def one(args):
    seed, var = args
    REC["presses"].clear(); REC["phases"].clear()
    t = TopTask(T4Config(supply_mode="pick", perception="camera", expert_kw=EXPERT, **CFG[var]))
    r = run_episode(seed, task=t)
    return dict(seed=seed, var=var, n_locked=r["n_locked"], per_leg=r["per_leg"], error=r.get("error"),
                log={a: [{k: x.get(k) for k in ("hole", "t_start", "t_end", "phase", "search_steps", "regrasps")} for x in r["log"][a]] for a in "LR"},
                top_shift_mm=r["top_shift_mm"], top_rot_deg=r["top_rot_deg"], presses=list(REC["presses"]), phases=list(REC["phases"]),
                top=t.__dict__.get("_top", {}).get("rows", []))


if __name__ == "__main__":
    seeds = [int(s) for s in sys.argv[1].split(",")]
    var = sys.argv[2]
    with Pool(min(12, len(seeds))) as p:
        rs = p.map(one, [(s, var) for s in seeds])
    for r in rs:
        print(f"seed {r['seed']} {r['var']}: n_locked {r['n_locked']} L0 {[q for q in r['per_leg'] if q['hole']==0][0]['locked']} "
              f"R1 {[q for q in r['per_leg'] if q['hole']==1][0]['locked']} presses {len(r['presses'])} top_rows {len(r['top'])} err {r['error']}")
    out = os.path.join(os.path.dirname(__file__), f"t4_lnear_trace_{var}_{'_'.join(str(s) for s in seeds[:3])}{'_etc%d' % len(seeds) if len(seeds) > 3 else ''}.json")
    json.dump(rs, open(out, "w"))
    print("saved", out)
