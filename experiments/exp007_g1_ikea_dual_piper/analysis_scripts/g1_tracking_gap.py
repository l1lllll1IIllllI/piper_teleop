"""공개 G1 IKEA 챌린지 데이터에서 '명령 vs 실제' 어긋남 재기 (exp007, 2026-11-18).

데이터: BitRobot/G1_WBT_Dex1_Building-Children-Table (CC-BY-4.0; BitRobot, Unitree, Lightwheel AI, Singapore Institute of Technology —
2026 Humanoid IKEA Assembly Challenge), 숫자 부분만 datasets/public/g1_ikea_challenge/ 에 받음.
  action.robot_q_desired = 로봇에 보낸 명령 관절값, observation.state.robot_q_current = 잰 관절값 (36 = 루트 7 + 관절 29).
허리 3 + 오른팔 7 관절로 골반 좌표 FK (menagerie g1.xml, 다리·루트 제외) → 오른손 '끝점'의 명령 위치와 실제 위치 차이 (mm), 손 축 각도 차이 (°).
끝점 = 손목 마지막 링크 + 데이터 ee_state 에 맞춘 고정 오프셋 (최소제곱).
시간 지연: 에피소드마다 명령을 s 프레임 늦췄을 때 차이가 가장 작은 s (0–15 프레임 = 0–0.5 s).
속도: 명령 끝점 속도 (mm/s, 5 프레임 중심차분).

    ~/casil_env/bin/python g1_tracking_gap.py   → results/exp007/g1_tracking_gap_v1.json (+ npz 표본)
"""
import glob
import json
import os
import sys

import numpy as np
import pyarrow.parquet as pq

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, ROOT)
from casil.teleop_sim.g1_data import G1FK  # noqa: E402

DATA = os.path.join(ROOT, "datasets/public/g1_ikea_challenge")
OUT = os.path.join(ROOT, "results/exp007/g1_tracking_gap_v1")
TASKS = {0: "insert", 1: "move_to_table", 2: "flip", 3: "tighten", 4: "pick", 5: "rotate_base", 6: "whole", 7: "move_base"}
SUB = 2                        # 15 Hz 로 표본
COLS = ["observation.state.robot_q_current", "action.robot_q_desired", "observation.state.ee_state", "observation.state.hand_state",
        "action.hand_cmd", "task_index", "episode_index", "frame_index"]


class FKArm(G1FK):
    """다리·루트를 0 으로 두고 허리+팔만 넣는 FK (골반 좌표). 다리 명령은 균형 제어용이라 손 위치 비교에서 뺀다."""

    def tool(self, q29, off):
        m, d = self.m, self.d
        P = np.zeros((len(q29), 3)); R = np.zeros((len(q29), 3, 3))
        for t in range(len(q29)):
            d.qpos[:] = 0.0; d.qpos[3] = 1.0
            d.qpos[self.qadr[12:]] = q29[t, 12:]
            self.mj.mj_kinematics(m, d)
            Rw = d.xmat[self.wrist["R"]].reshape(3, 3)
            P[t] = d.xpos[self.wrist["R"]] - d.xpos[self.pelvis] + Rw @ off
            R[t] = Rw
        return P, R


def load(f):
    t = pq.read_table(f, columns=COLS).to_pandas()
    g = lambda c: np.stack(t[c].values).astype(np.float64)
    return dict(q=g(COLS[0]), qd=g(COLS[1]), ee=g(COLS[2]), hand=g(COLS[3]), hcmd=g(COLS[4]),
                task=t.task_index.values, ep=t.episode_index.values, fr=t.frame_index.values)


def fit_offset(fk, D):
    """ee_state 오른손 위치 ≈ 손목 위치 + R_w @ o → o 최소제곱 (실제 관절값 사용)."""
    idx = np.arange(0, len(D["q"]), 50)
    m, d = fk.m, fk.d
    A, b = [], []
    for t in idx:
        d.qpos[:] = 0.0; d.qpos[3] = 1.0; d.qpos[fk.qadr] = D["q"][t, 7:]
        fk.mj.mj_kinematics(m, d)
        Rp = d.xmat[fk.pelvis].reshape(3, 3); pp = d.xpos[fk.pelvis]
        Rw = Rp.T @ d.xmat[fk.wrist["R"]].reshape(3, 3); pw = Rp.T @ (d.xpos[fk.wrist["R"]] - pp)
        A.append(Rw); b.append(D["ee"][t, 6:9] - pw)
    A, b = np.concatenate(A), np.concatenate(b)
    o, *_ = np.linalg.lstsq(A, b, rcond=None)
    res = np.linalg.norm((A @ o - b).reshape(-1, 3), axis=1)
    return o, float(np.median(res))


def best_lag(qd, q, smax=15):
    e = [np.median(np.linalg.norm(qd[: len(qd) - s] - q[s:], axis=1)) for s in range(smax + 1)]
    return int(np.argmin(e)), e


def main():
    fk = FKArm()
    files = sorted(glob.glob(os.path.join(DATA, "data/*/*.parquet")))
    off, off_res = fit_offset(fk, load(files[0]))
    print("끝점 오프셋 (손목 좌표, m)", off.round(4), "ee_state 대비 잔차 중앙", round(1000 * off_res, 1), "mm", flush=True)
    rows = {k: [] for k in ("ep", "task", "err_mm", "ang_deg", "v_mm_s", "lag_err_mm", "grip_closed", "jerr_deg", "arm_err_mm", "arm_ang_deg", "arm_lagfree_mm")}
    lags = []
    for fi, f in enumerate(files):
        D = load(f)
        for e in np.unique(D["ep"]):
            s = np.flatnonzero(D["ep"] == e)
            s = s[np.argsort(D["fr"][s])]
            q, qd = D["q"][s, 7:], D["qd"][s, 7:]
            arm = slice(22, 29)
            lag, curve = best_lag(qd[:, 22:29], q[:, 22:29])          # 오른팔 7 관절로 지연 추정
            lags.append(dict(ep=int(e), lag_frames=lag, err_lag0=float(curve[0]), err_best=float(curve[lag])))
            k = np.arange(0, len(s), SUB)
            Pc, Rc = fk.tool(q[k], off)
            Pd, Rd = fk.tool(qd[k], off)
            kk = np.clip(k - lag, 0, len(s) - 1)                      # 지연을 뺀 비교: 실제(t) vs 명령(t − lag)
            Pl, _ = fk.tool(qd[kk], off)
            qa = q[k].copy(); qa[:, 22:29] = qd[k][:, 22:29]            # 팔만 명령값 (허리는 실제) → 팔 추종 어긋남
            Pa, Ra = fk.tool(qa, off)
            qa2 = q[kk].copy(); qa2[:, 22:29] = qd[kk][:, 22:29]; qa2[:, 12:15] = q[k][:, 12:15]
            qa2[:, :22] = q[k][:, :22]
            Pal, _ = fk.tool(qa2, off)                                  # 팔만, 지연 뺀 것
            err = 1000 * np.linalg.norm(Pd - Pc, axis=1)
            cosang = np.clip((np.einsum("tij,tij->t", Rd, Rc) - 1) / 2, -1, 1)
            v = np.zeros(len(k))
            if len(k) > 4:
                v[2:-2] = 1000 * np.linalg.norm(Pd[4:] - Pd[:-4], axis=1) / (4 * SUB / 30.0)
            rows["ep"].append(np.full(len(k), e)); rows["task"].append(D["task"][s][k])
            rows["err_mm"].append(err); rows["ang_deg"].append(np.degrees(np.arccos(cosang))); rows["v_mm_s"].append(v)
            rows["lag_err_mm"].append(1000 * np.linalg.norm(Pl - Pc, axis=1))
            rows["arm_err_mm"].append(1000 * np.linalg.norm(Pa - Pc, axis=1))
            rows["arm_ang_deg"].append(np.degrees(np.arccos(np.clip((np.einsum("tij,tij->t", Ra, Rc) - 1) / 2, -1, 1))))
            rows["arm_lagfree_mm"].append(1000 * np.linalg.norm(Pal - Pc, axis=1))
            rows["grip_closed"].append(D["hcmd"][s][k, 1] < 2.25)
            rows["jerr_deg"].append(np.degrees(np.abs(qd[k][:, arm] - q[k][:, arm])))
        print(f"[{fi + 1}/{len(files)}] 에피소드 누계 {len(lags)}", flush=True)
    R = {k: np.concatenate(v) for k, v in rows.items()}
    np.savez_compressed(OUT + ".npz", offset=off, **R)

    def stat(sel):
        if not np.any(sel):
            return None
        q = lambda x, p: float(np.percentile(x[sel], p))
        return dict(n=int(sel.sum()), err_mm_med=q(R["err_mm"], 50), err_mm_p90=q(R["err_mm"], 90), err_mm_p99=q(R["err_mm"], 99),
                    ang_deg_med=q(R["ang_deg"], 50), ang_deg_p90=q(R["ang_deg"], 90),
                    lagfree_err_mm_med=q(R["lag_err_mm"], 50), lagfree_err_mm_p90=q(R["lag_err_mm"], 90),
                    v_mm_s_med=q(R["v_mm_s"], 50),
                    arm_err_mm_med=q(R["arm_err_mm"], 50), arm_err_mm_p90=q(R["arm_err_mm"], 90), arm_err_mm_p99=q(R["arm_err_mm"], 99),
                    arm_ang_deg_med=q(R["arm_ang_deg"], 50), arm_ang_deg_p90=q(R["arm_ang_deg"], 90),
                    arm_lagfree_mm_med=q(R["arm_lagfree_mm"], 50), arm_lagfree_mm_p90=q(R["arm_lagfree_mm"], 90))
    out = dict(note="err = 허리+오른팔 모두 명령값, arm_err = 오른팔만 명령값(허리는 실제). 공개 G1 IKEA 챌린지 데이터 (BitRobot/G1_WBT_Dex1_Building-Children-Table, CC-BY-4.0). 오른손 끝점: 명령 관절값 FK vs 잰 관절값 FK (골반 좌표, 허리+오른팔).",
               offset_m=off.tolist(), offset_fit_residual_mm=1000 * off_res, n_episodes=len(lags), sub_hz=30 / SUB,
               all=stat(np.ones(len(R["err_mm"]), bool)),
               by_task={TASKS[t]: stat(R["task"] == t) for t in TASKS},
               insert_grip_closed=stat((R["task"] == 0) & R["grip_closed"]), tighten_grip_closed=stat((R["task"] == 3) & R["grip_closed"]),
               lag=dict(frames_med=float(np.median([l["lag_frames"] for l in lags])), frames_p10=float(np.percentile([l["lag_frames"] for l in lags], 10)),
                        frames_p90=float(np.percentile([l["lag_frames"] for l in lags], 90)),
                        joint_err_rad_lag0_med=float(np.median([l["err_lag0"] for l in lags])), joint_err_rad_best_med=float(np.median([l["err_best"] for l in lags]))),
               joint_err_deg_right_arm_med=np.median(R["jerr_deg"], 0).round(2).tolist(),
               joint_err_deg_right_arm_p90=np.percentile(R["jerr_deg"], 90, 0).round(2).tolist())
    bins = [0, 10, 25, 50, 100, 200, 400, 1e9]
    out["by_speed_insert_tighten"] = []
    sel0 = np.isin(R["task"], [0, 3])
    for a, b in zip(bins[:-1], bins[1:]):
        s_ = sel0 & (R["v_mm_s"] >= a) & (R["v_mm_s"] < b)
        st = stat(s_)
        if st:
            out["by_speed_insert_tighten"].append(dict(v_lo=a, v_hi=None if b > 1e8 else b, **st))
    json.dump(out, open(OUT + ".json", "w"), indent=1, ensure_ascii=False)
    print(json.dumps({k: out[k] for k in ("all", "lag")}, indent=1, ensure_ascii=False))
    for t in ("insert", "tighten", "pick"):
        print(t, out["by_task"][t])
    for r in out["by_speed_insert_tighten"]:
        print(r)


if __name__ == "__main__":
    main()
