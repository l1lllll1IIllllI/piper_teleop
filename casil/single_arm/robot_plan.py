"""구멍 좌표계 다리 궤적(LegTraj) → 단일 Piper 관절 계획 + 검사 + 학습용 시간 정렬 (2026-11-02, exp006 C).

사람 영상 경로(video2piper)와 운동학 전문가 기준선(kin_expert)이 같은 함수를 지난다 → 두 출처를 같은 기준으로 비교.
- 파지: 동축 파지 (TCP z = 다리 축, TCP = 자유단 + 축·grip_depth). 축 둘레 파지 각 ψ 는 로봇이 고름 (손목 여유 최대).
- 회전–재파지–회전: 맞물린 뒤 joint6 이 한계(여유 j6_margin) 에 닿으면 로봇 재파지를 끼워 넣음 (열기 → 손목 되감기 → 닫기).
  끼워 넣은 프레임은 origin = robot_regrasp, 원 영상 시각 t_src = NaN → 사람이 보여 준 동작과 데이터에서 구분.
- 검사: 프레임마다 IK(2 mm·3°), 관절 한계, 정적 충돌(팔–환경·다리·자기·카메라), 관절 속도·가속도.
  속도·가속도 한계를 넘으면 전체를 일정 배율 k 로 느리게 (k 기록, 상한 넘으면 표시).
- 시간 정렬: control_hz 격자로 다시 표본 → obs_k = 상태(q_k, 그리퍼, TCP, 구멍 추정) , act_k = 다음 격자 목표 (q_{k+1}, 그리퍼_{k+1}).
  여기의 q 는 '계획(운동학)' 이며 실행·물리 검증 결과가 아니다 (obs_source = planned_kinematic). 접촉 시뮬 검증은 아직 없음.
⚠️ vmax·amax·control_hz·그리퍼 폭은 가정값 — Piper 실측·SDK 확인 전.
"""
from __future__ import annotations
from dataclasses import dataclass, asdict
import numpy as np
from scipy.spatial.transform import Rotation
from casil.single_arm.reach import SingleArmScene, Fixture, LegGeom, ReachCfg, HOME_Q
from casil.single_arm.calib import se3, hole_frame

OBS_NAMES = [f"q{i}" for i in range(1, 7)] + ["grip", "tcp_x", "tcp_y", "tcp_z", "hole_x", "hole_y", "hole_z", "axis_x", "axis_y", "axis_z"]
ACT_NAMES = [f"q{i}_target" for i in range(1, 7)] + ["grip_target"]
ALIGN = "obs_k = 격자 시각 t_k 의 계획 상태, act_k = t_{k+1} 의 절대 관절 목표·그리퍼 목표 (마지막 프레임은 유지)"
ORIGINS = ["human_core", "human_pause", "robot_regrasp", "robot_release", "expert"]


@dataclass
class RobotCfg:
    limits: str = "conservative"
    cam: str = "none"
    vmax: float = 2.0             # rad/s ⚠️ 가정 (제품 페이지는 J5 225°/s 만 표기)
    amax: float = 10.0            # rad/s² ⚠️ 가정
    control_hz: float = 50.0      # ⚠️ 가정 (실기 제어 주기 미확인)
    j6_margin: float = 0.10
    regrasp_open_s: float = 0.4
    regrasp_unwind_s: float = 0.8
    regrasp_close_s: float = 0.4
    release_open_s: float = 0.4
    retreat_s: float = 0.6
    retreat_m: float = 0.03
    grip_open: float = 0.07       # m, piper_sdk gripper_range 상한
    grip_closed: float = 0.0      # 닫기 명령 (실제 멈춤 폭 = 다리 굵기, 힘 미모델)
    k_max: float = 4.0
    max_regrasps: int = 30
    psi_candidates: int = 12
    coll_check: bool = True
    smooth_sigma_s: float = 0.06      # ⚠️ 관절 궤적 평활 (구간 경계 완화). 평활에 의한 TCP 편차는 summary 에 기록
    smooth_dev_tol_m: float = 0.002
    limit_margin: float = 0.07        # rad, 실행 감독 여유 0.05 + 평활·스플라인 여유 0.02


@dataclass
class Layout:
    hole: tuple = (0.90, 0.0, 0.15)     # 베이스 좌표 (m) ⚠️ 실측 전 후보
    d: tuple = (1.0, 0.0, 0.0)
    fixture: Fixture = None
    leg: LegGeom = None
    name: str = "candidate"
    measured: bool = False


def _rz(a):
    return Rotation.from_euler("z", a).as_matrix()


class Planner:
    def __init__(self, layout: Layout, cfg: RobotCfg):
        self.L, self.c = layout, cfg
        self.fx = layout.fixture or Fixture(mode="top_flipped" if abs(layout.d[2]) > 0.99 else "top_on_edge")
        self.leg = layout.leg or LegGeom()
        self.sc = SingleArmScene(self.fx, self.leg, layout.hole, layout.d, ReachCfg(limits=cfg.limits, cam=cfg.cam))
        # 실행 감독(deploy/piper_runtime/supervisor.py limit_margin 0.05)이 거부하지 않게 계획도 같은 여유 + 스플라인 여유 안에서 푼다
        #  (여유 없이 만든 계획은 J6 −2.09 rad 까지 가서 루프백 시험에서 전부 거부됨 — 2026-11-03)
        self.sc.lim = self.sc.lim + np.array([cfg.limit_margin, -cfg.limit_margin])
        self.T_base_H = hole_frame(layout.hole, layout.d)
        self.lo, self.hi = self.sc.lim[5, 0] + cfg.j6_margin, self.sc.lim[5, 1] - cfg.j6_margin
        self.L_full = self.leg.L_out + self.leg.seat_depth

    def tcp_target(self, T_H_leg, psi):
        T = self.T_base_H @ T_H_leg
        Rl, tip = T[:3, :3], T[:3, 3]
        free_end = tip - Rl[:, 2] * self.L_full
        return free_end + Rl[:, 2] * self.leg.grip_depth, Rl @ _rz(psi), Rl, free_end

    def solve(self, T_H_leg, psi, q0):
        pos, R, Rl, fe = self.tcp_target(T_H_leg, psi)
        q, pe, re = self.sc.ik(pos, R, q0, iters=80)
        ok = self.sc.ok_pose(pe, re)
        if not ok:                                                          # 재시작 (직전 자세에 가까운 해)
            rng = np.random.default_rng(0)
            best = None
            for qs in [HOME_Q] + [rng.uniform(self.sc.lim[:, 0], self.sc.lim[:, 1]) for _ in range(8)]:
                qq, pp, rr = self.sc.ik(pos, R, qs, iters=150)
                if self.sc.ok_pose(pp, rr) and (best is None or np.linalg.norm(qq - q0) < np.linalg.norm(best[0] - q0)):
                    best = (qq, pp, rr)
            if best is not None:
                q, pe, re = best; ok = True
        coll = None
        if self.c.coll_check:
            self.sc.set_leg_pose(Rl, fe)
            coll = self.sc.collisions(q, None)
        return q, ok, pe, re, coll

    def choose_psi(self, T_H_leg, sgn):
        best = None
        for k in range(self.c.psi_candidates):
            psi = 2 * np.pi * k / self.c.psi_candidates
            q, ok, pe, re, coll = self.solve(T_H_leg, psi, HOME_Q)
            if not ok or (coll is not None and any(coll.values())):
                continue
            head = (self.hi - q[5]) if sgn >= 0 else (q[5] - self.lo)
            buf = min(q[5] - self.lo, self.hi - q[5])
            # 시작 손목이 한계에 붙으면 정렬·삽입 중 작은 회전도 못 함 (2026-11-03: q6 = 하한에서 정렬 IK 실패) → 양쪽 0.3 rad 여유 우선
            score = (buf >= 0.3, head)
            if best is None or score > best[0]:
                best = (score, psi, q)
        return best

    def plan(self, leg_traj):
        c = self.c
        sel = np.where(np.isfinite(leg_traj.T_leg).all(axis=(1, 2)))[0]
        res = dict(excluded_reasons=list(leg_traj.info.get("excluded_reasons", [])))
        if len(sel) < 2:
            res["excluded_reasons"].append("다리 궤적 없음")
            return res
        fin = leg_traj.theta[sel]; fin = fin[np.isfinite(fin)]
        sgn = float(np.sign(fin[-1] - fin[0])) if len(fin) > 1 and fin[-1] != fin[0] else 1.0      # 조이는 회전 방향
        # 시작: 로봇이 닿는 첫 프레임부터 (사람이 더 멀리서 다리를 가져온 앞부분은 잘라내고 기록 — 로봇은 자기 접근 자세에서 시작)
        ch, n0 = None, 0
        for n0 in list(range(0, len(sel), 5)) + [len(sel) - 1]:
            ch = self.choose_psi(leg_traj.T_leg[sel[n0]], sgn)
            if ch is not None:
                break
        if ch is None:
            res["excluded_reasons"].append("시작 자세 IK·충돌 불가 (모든 프레임)")
            return res
        while n0 > 0:                                                       # 5 걸음 사이를 한 프레임씩 앞으로
            c2 = self.choose_psi(leg_traj.T_leg[sel[n0 - 1]], sgn)
            if c2 is None:
                break
            ch, n0 = c2, n0 - 1
        trimmed = sel[:n0]
        tp = sorted({str(p) for p in leg_traj.phase[trimmed]})
        res["trimmed_start"] = dict(frames=int(n0), seconds=float(leg_traj.t[sel[n0]] - leg_traj.t[sel[0]]) if n0 else 0.0, phases=tp)
        if set(tp) & {"insert", "engage", "twist", "seat_check"} or (n0 and leg_traj.engaged[sel[n0 - 1]]):
            res["excluded_reasons"].append(f"start_unreachable_in_key_phase: 잘린 앞부분 단계 {tp}")
            return res
        sel = sel[n0:]
        _, psi, q = ch
        rows = []
        tcur, tprev = 0.0, leg_traj.t[sel[0]]
        n_regrasp = 0

        def add(t, q, grip, origin, phase, flags, t_src, ok=True, coll=None, pe=0.0, re=0.0):
            rows.append(dict(t=t, q=np.array(q, float), grip=grip, origin=origin, phase=phase, flags=int(flags), t_src=t_src,
                             ik_ok=bool(ok), coll=bool(coll is not None and any(coll.values())), pe=pe, re=re))

        grip = c.grip_closed
        for n, k in enumerate(sel):
            T_H_leg = leg_traj.T_leg[k]
            tcur += leg_traj.t[k] - tprev; tprev = leg_traj.t[k]
            qn, ok, pe, re, coll = self.solve(T_H_leg, psi, q)
            engaged = bool(leg_traj.engaged[k])
            near_lim = (sgn > 0 and q[5] > self.hi - 0.3) or (sgn < 0 and q[5] < self.lo + 0.3)
            need = (ok and not (self.lo <= qn[5] <= self.hi)) or (not ok and near_lim)      # 한계 밖 해, 또는 한계 근처에서 IK 실패
            if engaged and need and n_regrasp < c.max_regrasps:
                # 로봇 재파지: 다리는 직전 자세에 둔 채 열기 → 손목 되감기 → 닫기
                n_regrasp += 1
                Tprev = leg_traj.T_leg[sel[n - 1]] if n > 0 else T_H_leg
                no = max(1, int(round(c.regrasp_open_s * c.control_hz)))
                for i in range(1, no + 1):
                    add(tcur + c.regrasp_open_s * i / no, q, c.grip_closed + (c.grip_open - c.grip_closed) * i / no, "robot_regrasp", "regrasp_release", 0, np.nan)
                tcur += c.regrasp_open_s
                d6 = (q[5] - self.lo) if sgn > 0 else (self.hi - q[5])
                psi_new = psi - sgn * d6
                q0 = q.copy(); q0[5] -= sgn * d6
                qu, oku, peu, reu, collu = self.solve(Tprev, psi_new, q0)
                nu = max(1, int(round(c.regrasp_unwind_s * c.control_hz)))
                for i in range(1, nu + 1):
                    add(tcur + c.regrasp_unwind_s * i / nu, q + (qu - q) * i / nu, c.grip_open, "robot_regrasp", "regrasp_grasp", 0, np.nan,
                        oku, collu if i == nu else None, peu, reu)
                tcur += c.regrasp_unwind_s
                nc = max(1, int(round(c.regrasp_close_s * c.control_hz)))
                for i in range(1, nc + 1):
                    add(tcur + c.regrasp_close_s * i / nc, qu, c.grip_open + (c.grip_closed - c.grip_open) * i / nc, "robot_regrasp", "regrasp_grasp", 0, np.nan)
                tcur += c.regrasp_close_s
                psi, q = psi_new, qu
                tcur += (leg_traj.t[k] - leg_traj.t[sel[n - 1]]) if n > 0 else 1.0 / c.control_hz     # 겹치지 않게 한 간격 뒤
                qn, ok, pe, re, coll = self.solve(T_H_leg, psi, q)
            if not ok:
                qn = q                                                       # 억지로 맞추지 않음: 직전 자세 유지 + 실패 표시
            add(tcur, qn, grip, leg_traj.origin[k], leg_traj.phase[k], leg_traj.flags[k], leg_traj.t[k], ok, coll, pe, re)
            q = qn
        # 놓기 + 축 반대로 빼기
        no = max(1, int(round(c.release_open_s * c.control_hz)))
        for i in range(1, no + 1):
            add(tcur + c.release_open_s * i / no, q, c.grip_closed + (c.grip_open - c.grip_closed) * i / no, "robot_release", "release", 0, np.nan)
        tcur += c.release_open_s
        Tlast = leg_traj.T_leg[sel[-1]]
        nr = max(1, int(round(c.retreat_s * c.control_hz)))
        pos0, R0, _, _ = self.tcp_target(Tlast, psi)
        dvec = self.T_base_H[:3, 2]
        for i in range(1, nr + 1):
            qq, pe, re = self.sc.ik(pos0 - dvec * c.retreat_m * i / nr, R0, q, iters=60)
            ok = self.sc.ok_pose(pe, re)
            add(tcur + c.retreat_s * i / nr, qq if ok else q, c.grip_open, "robot_release", "retreat", 0, np.nan, ok, None, pe, re)
            if ok:
                q = qq
        # 균일 격자 → 짧은 평활(구간 경계의 속도 계단 완화, 평활 σ 는 가정값) → 속도·가속도 → 일정 배율 k 로 늦춤 → 최종 격자
        t = np.array([r["t"] for r in rows]); Q = np.stack([r["q"] for r in rows]); Gr = np.array([r["grip"] for r in rows])
        assert np.all(np.diff(t) > 0), "행 시각이 단조 증가하지 않음"
        hz = c.control_hz
        from scipy.ndimage import gaussian_filter1d
        from scipy.interpolate import CubicSpline
        dtr = np.diff(t)
        vrow = np.abs(np.diff(Q, axis=0)) / dtr[:, None]
        vmax0 = float(vrow.max()) if len(vrow) else 0.0
        k_v = max(1.0, vmax0 / c.vmax)                                      # ① 속도 기준으로 먼저 늦춤
        held = np.array([r["origin"] in ("human_core", "human_pause", "expert") for r in rows])   # 다리를 쥔 구간 (손 연 재파지·놓기 제외)

        def grid(kk):
            tt = np.arange(0.0, t[-1] * kk + 1e-9, 1.0 / hz)
            Q0 = np.stack([np.interp(tt / kk, t, Q[:, j]) for j in range(6)], 1)
            Qs = gaussian_filter1d(Q0, c.smooth_sigma_s * hz, axis=0, mode="nearest") if c.smooth_sigma_s > 0 else Q0   # ② 늦춘 시간축에서 평활
            return tt, Q0, Qs

        tt, Q0, Qs = grid(k_v)
        a0 = np.diff(Qs, n=2, axis=0) * hz * hz
        amax0 = float(np.max(np.abs(a0))) if len(a0) else 0.0
        k_a = max(1.0, 1.02 * np.sqrt(amax0 / c.amax))                      # ③ 가속도가 넘으면 더 늦춤 (a ∝ 1/k², 스플라인 오버슈트 2 % 여유)
        k = k_v * k_a
        tg = np.arange(0.0, tt[-1] * k_a + 1e-9, 1.0 / hz)
        Qg = CubicSpline(tt, Qs, axis=0)(np.clip(tg / k_a, 0, tt[-1]))     # 선형 보간은 격자 사이 꺾임으로 가속도를 부풀림
        i0 = np.clip(np.searchsorted(t, tt / k_v, side="right") - 1, 0, len(rows) - 1)
        contact = {"insert", "engage", "twist", "seat_check"}
        chk = [i for i in range(0, len(tt), 2) if held[i0[i]]]
        devs = [(float(np.linalg.norm(self.sc._fk(Qs[i])[0] - self.sc._fk(Q0[i])[0])), i) for i in chk]
        dev_all, i_all = max(devs, default=(0.0, 0))
        devc = [x for x in devs if str(rows[i0[x[1]]]["phase"]) in contact]       # 판정은 접촉 구간만 (자유 공간 정렬의 평활 편차는 기록만)
        dev, i_dev = max(devc, default=(0.0, 0))
        dev_where = dict(t_s=float(tt[i_dev]), origin=str(rows[i0[i_dev]]["origin"]), phase=str(rows[i0[i_dev]]["phase"]),
                         all_held_max_m=dev_all, all_held_where_phase=str(rows[i0[i_all]]["phase"]))
        G = np.interp(tg / k, t, Gr)
        idx = np.clip(np.searchsorted(t, tg / k, side="right") - 1, 0, len(rows) - 1)
        cat = lambda key: np.array([rows[i][key] for i in idx])
        tcp = np.stack([self.sc._fk(qq)[0] for qq in Qg])
        hole = np.asarray(self.L.hole, float); d = np.asarray(self.L.d, float) / np.linalg.norm(self.L.d)
        obs = np.concatenate([Qg, G[:, None], tcp, np.tile(hole, (len(tg), 1)), np.tile(d, (len(tg), 1))], 1)
        act = np.concatenate([np.vstack([Qg[1:], Qg[-1:]]), np.r_[G[1:], G[-1:]][:, None]], 1)
        vg = np.diff(Qg, axis=0) * c.control_hz
        ag = np.diff(vg, axis=0) * c.control_hz
        t_src = cat("t_src")
        ik_fail = int(sum(not r["ik_ok"] for r in rows)); coll_n = int(sum(r["coll"] for r in rows))
        t_src = np.where(np.isfinite(t_src), t_src, np.nan)
        res.update(t=tg, obs=obs.astype(np.float32), act=act.astype(np.float32), q=Qg, grip=G, tcp=tcp,
                   origin=cat("origin"), phase=cat("phase"), flags=cat("flags").astype(np.uint16), t_src=t_src,
                   ik_ok=cat("ik_ok"), coll=cat("coll"),
                   summary=dict(n_rows=len(rows), n_steps=len(tg), duration_s=float(tg[-1]), time_scale_k=float(k),
                                too_fast_or_noisy=bool(k > c.k_max), vmax_before_scale=vmax0, amax_before_scale=amax0,
                                vmax_after=float(np.max(np.abs(vg))) if len(vg) else 0.0, amax_after=float(np.max(np.abs(ag))) if len(ag) else 0.0,
                                trimmed_start=res["trimmed_start"], smooth_tcp_dev_max_m=dev, smooth_tcp_dev_where=dev_where,
                                time_scale_k_v=float(k_v), time_scale_k_a=float(k_a), robot_regrasps=n_regrasp, ik_fail_rows=ik_fail, collision_rows=coll_n,
                                frac_human_core=float(np.mean(cat("origin") == "human_core")),
                                frac_robot_added=float(np.mean(np.isin(cat("origin"), ["robot_regrasp", "robot_release"]))),
                                j6_range_used=[float(Qg[:, 5].min()), float(Qg[:, 5].max())], j6_limits=[float(self.sc.lim[5, 0]), float(self.sc.lim[5, 1])],
                                obs_source="planned_kinematic (실행·물리 검증 아님)", align=ALIGN, robot_cfg=asdict(c),
                                layout=dict(name=self.L.name, hole=list(self.L.hole), d=list(self.L.d), measured=self.L.measured)))
        if ik_fail:
            res["excluded_reasons"].append(f"ik_fail_rows={ik_fail}")
        if coll_n:
            res["excluded_reasons"].append(f"collision_rows={coll_n}")
        if dev > c.smooth_dev_tol_m:
            res["excluded_reasons"].append(f"smooth_tcp_dev={dev * 1000:.1f} mm > {c.smooth_dev_tol_m * 1000:.0f} mm")
        if k > c.k_max:
            res["excluded_reasons"].append(f"time_scale_k={k:.2f} > {c.k_max} (추정 잡음 또는 너무 빠른 동작)")
        res["usable"] = not res["excluded_reasons"]
        return res
