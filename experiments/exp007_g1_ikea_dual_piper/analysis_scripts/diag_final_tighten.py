"""마지막 조임 실패 계측 (exp007, 2026-11-11).

정책(손 수준 MLP) 또는 전문가(StatTwist 손 입력)를 HandExecutor 로 시뮬 시간 실행하면서 물리 10 스텝(10 ms)마다 기록:
  나사 상태(turns·깊이·seated·잠금·φ−φ_seat·축력·나사 토크), 손가락→다리 접촉 토크(구멍 축 둘레)·쥐는 힘, 상판 구멍벽→다리 토크,
  툴 회전각 ψ(구멍 축 둘레, 다리 φ 와 같은 기준) → 미끄러짐 = Δψ − Δφ, 손목 관절 토크·추종 오차, 상판 이동.
30 Hz 프레임마다: 손 yaw 명령, 잡기 명령, CloseGate 실제 상태, teleop 경고.
계측은 읽기만 함 (mj_contactForce 등) — 같은 seed 면 평가(eval_twist_policy)와 같은 궤적이어야 함 (재현 확인용으로 결과 요약 출력).
"""
import argparse
import json
import os
import sys
import time

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, ROOT); sys.path.insert(0, HERE)


def _angle_about(A, W, V):
    W = W - (W @ A) * A
    V = V - (V @ A) * A
    return float(np.arctan2(np.cross(W, V) @ A, W @ V))


class Probe:
    def __init__(self, sim, every=10):
        self.sim, self.every, self.n = sim, every, 0
        m = sim.model
        self.th = sim.threads[0]
        body = lambda g: m.geom_bodyid[g]
        self.fing_bodies = {m.body(f"R/link{i}").id for i in (6, 7, 8)}
        self.top_body = sim.top
        self.leg_body = sim.leg
        self.rows = []
        self.psi = None
        self.hole0 = sim.hole_world(sim.hole_R).copy()
        self._body = body
        self.events, self._lc, self._was_locked = [], self.th.lock_count, self.th.locked

    def _contacts(self, P, A):
        m, d = self.sim.model, self.sim.data
        tau_f = tau_t = squeeze = 0.0
        f6 = np.zeros(6)
        for i in range(d.ncon):
            c = d.contact[i]
            b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            if self.leg_body not in (b1, b2):
                continue
            other = b2 if b1 == self.leg_body else b1
            mujoco.mj_contactForce(m, d, i, f6)
            F = c.frame.reshape(3, 3).T @ f6[:3]          # 세계 좌표, geom1 → geom2 에 작용
            if b1 == self.leg_body:
                F = -F                                    # 다리에 작용하는 힘
            tq = float(np.cross(c.pos - P, F) @ A)
            if other in self.fing_bodies:
                tau_f += tq
                squeeze += abs(f6[0])
            elif other == self.top_body:
                tau_t += tq
        return tau_f, tau_t, squeeze

    def __call__(self):
        self.n += 1
        th = self.th
        # 매 스텝: 잠금/해제 사건 (10 ms 표본으로는 한 스텝짜리 잠금을 놓침). 잠긴 위치의 예압 = k_seat·(φ − φ_seat) — 감쇠항 제외
        if th.lock_count != self._lc:
            self._lc = th.lock_count
            st = th.last or {}
            pre = np.nan if th.phi_seat is None else th.spec.k_seat * (th.phi - th.phi_seat)
            self.events.append(dict(kind="lock", t=self.sim.time, preload=float(pre), omega=float(st.get("omega", np.nan)),
                                    grip_open=self.sim.gripper_opening("R")))
        elif self._was_locked and not th.locked:
            self.events.append(dict(kind="unlock", t=self.sim.time, tau_A=float((th.last or {}).get("tau", np.nan)),
                                    grip_open=self.sim.gripper_opening("R")))
        self._was_locked = th.locked
        if self.n % self.every:
            return
        sim, d = self.sim, self.sim.data
        P, A, S, U, ang = th._geometry()
        Rt = d.xmat[sim.top].reshape(3, 3)
        W = Rt @ th.hr
        _, Rtool = sim.tcp_world("R")
        a = _angle_about(A, W, Rtool[:, 2])
        if self.psi is None:
            self.psi = a
        else:
            self.psi += (a - (self.psi % (2 * np.pi)) + np.pi) % (2 * np.pi) - np.pi
        st = th.last or {}
        tau_seat = 0.0
        if th.phi_seat is not None and th.phi is not None and th.phi > th.phi_seat:
            tau_seat = th.spec.k_seat * (th.phi - th.phi_seat)
        tau_f, tau_t, sq = self._contacts(P, A)
        r = sim.act["R"]
        tip, lax, _ = sim.leg_pose()
        ptcp, _ = sim.tcp_world("R")
        rel = ptcp - tip
        hgt = float(rel @ lax)                               # 스터드 끝에서 다리 축을 따라 잰 TCP 높이 (다리 윗면 = stud_len + leg_len)
        self.rows.append([
            sim.time, st.get("turns", 0.0), st.get("depth", np.nan), float(th.seated), float(th.locked), float(th.engaged),
            np.nan if th.phi is None else th.phi, np.nan if th.phi_seat is None else th.phi_seat, tau_seat,
            st.get("f_axial", 0.0), st.get("tau", 0.0), self.psi, tau_f, tau_t, sq,
            *d.actuator_force[r], d.actuator_force[sim.grip["R"]], sim.gripper_opening("R"),
            *(sim.q_ref["R"] - d.qpos[sim.qadr["R"]]),
            1000 * np.linalg.norm(sim.hole_world(sim.hole_R)[:2] - self.hole0[:2]),
            float(sim.model.dof_frictionloss[sim._leg_dof + 3]), float(th.damaged),
            hgt, float(np.linalg.norm(rel - hgt * lax)), float(np.degrees(np.arccos(np.clip(lax[2], -1, 1)))),
        ])


COLS = ["t", "turns", "depth", "seated", "locked", "engaged", "phi", "phi_seat", "tau_seat", "f_ax", "tau_thread", "psi_tool",
        "tau_fing", "tau_top", "squeeze"] + [f"act{i}" for i in range(1, 7)] + ["act_grip", "grip_open"] + \
       [f"qerr{i}" for i in range(1, 7)] + ["top_moved_mm", "frictionloss", "damaged", "tcp_h", "tcp_lat", "leg_tilt"]


def run(seed, mode, ckpt, max_sec, every, overrides):
    from gen_statgen_demos import env_params
    from casil.teleop_sim.replay import HandExecutor, StatTwist
    from casil.teleop_sim.scene import DualPiperSim, SimSpec
    from casil.teleop_sim.twist_policy import Policy, _HandHist, _obs, _result
    sc = SimSpec(**overrides.get("sim", {}))
    sim = DualPiperSim(sc)
    for k, v in overrides.get("thread", {}).items():
        for t in sim.threads:
            setattr(t.spec, k, v)
    ex = HandExecutor(sim, seed, env_params(seed), realtime=False, **overrides.get("executor", {}))
    if not ex.ok:
        return dict(seed=seed, success=False, reason=getattr(ex, "reason", "engage fail")), None, None
    probe = Probe(sim, every)
    step0 = sim.step

    def step(n=1):
        for _ in range(n):
            step0(1)
            probe()
    sim.step = step
    frames = []
    t_tight = None
    if mode == "policy":
        pol = Policy(ckpt)
        pol.reset()
        H = _HandHist()
        obs = lambda: np.concatenate([_obs(sim), H.extra()])
        ex.step(0.0, True)
        chunk, j, base = None, 0, 0.0
    else:
        rt = StatTwist(seed, cycles=60)
        k = 0
    while sim.time < max_sec:
        if mode == "policy":
            pol.push(obs())
            if chunk is None or j >= pol.execute:
                chunk = pol.predict(); j, base = 0, H.yaw[-1]
            y, c = base + chunk[j, 0], bool(chunk[j, 1] > 0.5)
            ex.step(y, c); H.add(y, c); j += 1
        else:
            if k >= rt.T:
                break
            y, c = float(rt.yaw["R"][k]), bool(rt.closed["R"][k]); k += 1
            ex.step(y, c)
        frames.append([sim.time, y, float(c), float(ex.gate.closed), float(bool(ex.tele["R"].warn))])
        if t_tight is None and sim.threads[0].tight:
            t_tight = sim.time
        if (t_tight is not None and sim.time - t_tight > 0.5) or sim.thread_best()["damaged"]:
            break
    res = _result(sim, ex.hole, t_tight, sim.time, dict(mode=mode))
    th = sim.threads[0]
    locks = [e for e in probe.events if e["kind"] == "lock"]
    res.update(seed=seed, lock_events=probe.events, n_lock=len(locks), n_release=ex.n_release, n_reengage=ex.n_reengage, release_log=ex.release_log,
               final_preload=(locks[-1]["preload"] if (locks and th.locked) else None),
               # 진짜 조임: 잠긴 위치의 스프링 예압이 기준의 90 % 이상 (감쇠항 c_seat·ω 로만 기준을 넘긴 잠금 제외)
               tight_static=bool(locks and th.locked and locks[-1]["preload"] >= 0.9 * th.spec.tau_tight))
    return res, np.array(probe.rows), np.array(frames)


def strokes(R, F):
    """잡은 구간(게이트 실제 닫힘) 별: 툴 회전 Δψ, 다리 회전 Δφ, 미끄러짐, 최대 seat 토크, 최대 손가락 토크, 평균 쥐는 힘."""
    c = R[:, COLS.index("t")]
    gate = np.interp(c, F[:, 0], F[:, 3]) > 0.5
    out = []
    i = 0
    n = len(R)
    while i < n:
        j = i
        while j < n and gate[j] == gate[i]:
            j += 1
        seg = R[i:j]
        g = lambda name: seg[:, COLS.index(name)]
        out.append(dict(closed=bool(gate[i]), t0=float(g("t")[0]), t1=float(g("t")[-1]), turns0=float(g("turns")[0]), turns1=float(g("turns")[-1]),
                        dpsi_deg=float(np.degrees(g("psi_tool")[-1] - g("psi_tool")[0])),
                        dphi_deg=float(np.degrees(np.nan_to_num(g("phi")[-1] - g("phi")[0]))),
                        seated0=bool(g("seated")[0]), max_tau_seat=float(np.max(g("tau_seat"))),
                        max_tau_fing=float(np.max(np.abs(g("tau_fing")))), med_tau_fing=float(np.median(g("tau_fing"))),
                        squeeze=float(np.median(g("squeeze"))), max_f_ax=float(np.max(np.abs(g("f_ax")))),
                        med_tau_top=float(np.median(g("tau_top"))), locked_any=bool(np.any(g("locked") > 0))))
        i = j
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", choices=["policy", "expert"], default="policy")
    ap.add_argument("--seeds", type=int, nargs="+", required=True)
    ap.add_argument("--ckpt", default=os.path.join(ROOT, "runs", "exp007v2h_hand_mlp_s0", "best.pt"))
    ap.add_argument("--max_sec", type=float, default=230.0)
    ap.add_argument("--every", type=int, default=10)
    ap.add_argument("--overrides", default="{}", help='JSON, 예: {"sim": {"gripper_force": 30}, "thread": {"tau_tight": 0.3}}')
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    ov = json.loads(a.overrides)
    for sd in a.seeds:
        t0 = time.time()
        res, R, F = run(sd, a.mode, a.ckpt, a.max_sec, a.every, ov)
        res["wall"] = round(time.time() - t0, 1)
        if R is not None:
            np.savez_compressed(os.path.join(a.out, f"{a.mode}_{sd}.npz"), rows=R, frames=F, cols=np.array(COLS))
            res["strokes"] = strokes(R, F)
        with open(os.path.join(a.out, f"{a.mode}_{sd}.json"), "w", encoding="utf-8") as f:
            json.dump(dict(result=res, overrides=ov), f, ensure_ascii=False, indent=1, default=float)
        print(json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in res.items() if k != "strokes"}, ensure_ascii=False), flush=True)
