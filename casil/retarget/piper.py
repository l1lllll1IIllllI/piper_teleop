"""사람 손 3D 궤적(카메라 좌표 MANO 21 관절) → Piper 양팔 관절 궤적 (MuJoCo, 우리 양팔 환경 기준).

입력은 EgoInfinity 클립 형식(hand_joints.bin / hand_meta.json / scene.json)을 그대로 쓴다 — 손목 자세 정의도 공식 clip_io 재사용.
EgoInfinity 공식 retarget 과의 차이: 카메라→로봇 루트 변환을 학습된 추정기(로봇별 학습 필요, JAX/MJX) 대신
'중력 + 사람이 카메라를 마주 봄' 가정의 명시적 사람-몸 좌표 + 작업공간 중심 정렬로 정한다 (configs/retarget_piper.json).
실기 배치가 정해지면 카메라 외부 보정(extrinsic)으로 교체할 자리.

출력 원칙: IK 가 허용오차 안에 못 들어오면 억지로 맞추지 않고 실패로 표시(관절은 직전 값 유지), 추정 불가 값은 NaN.
"""
from __future__ import annotations
import json, sys
from dataclasses import dataclass
from pathlib import Path
import numpy as np
import mujoco

from casil.envs.bimanual_utter import BimanualUtterEnv, SceneSpec, ARMS, HOME_Q

ROOT = Path(__file__).resolve().parents[2]
RETARGET_DIR = ROOT / "third_party" / "EgoInfinity_src" / "EgoInfinity-main" / "retarget"


def load_clip(clip_dir):
    """공식 SamplesSequence 로 클립 로드 → (손목 7D 궤적 L/R, 21 관절, g_cam, fps, focal)."""
    if str(RETARGET_DIR) not in sys.path:
        sys.path.insert(0, str(RETARGET_DIR))
    from utils.clip_io import SamplesSequence
    s = SamplesSequence(clip_dir)
    J = s.joints_world                                   # (T, max_h, 21, 3)
    joints = {"left": np.full((s.n_frames, 21, 3), np.nan, np.float32), "right": np.full((s.n_frames, 21, 3), np.nan, np.float32)}
    for t in range(s.n_frames):
        for slot in range(J.shape[1]):
            f = int(s.hand_is_right[t, slot])
            if f >= 0:
                joints["right" if f == 1 else "left"][t] = J[t, slot]
    return dict(wrist={"left": s._left_traj, "right": s._right_traj}, joints=joints, g_cam=s.g_cam, fps=s.fps,
                focal=s.focal, n=s.n_frames, clip_id=s.path.name)


def quat_wxyz_to_mat(q):
    m = np.zeros(9)
    mujoco.mju_quat2Mat(m, np.asarray(q, float))
    return m.reshape(3, 3)


@dataclass
class HumanToRobotFrame:
    R: np.ndarray        # 카메라 → 로봇 월드 회전
    c_cam: np.ndarray    # 카메라 좌표의 기준점(두 손목 평균)
    w0: np.ndarray       # 로봇 월드의 대응점
    scale: float

    def pos(self, p_cam):
        return self.w0 + self.scale * (self.R @ (np.asarray(p_cam) - self.c_cam))

    def rot(self, R_cam):
        return self.R @ R_cam


def build_frame(clip, cfg):
    up = -np.asarray(clip["g_cam"], float); up /= np.linalg.norm(up)
    fwd = np.array([0, 0, -1.0]) - (np.array([0, 0, -1.0]) @ up) * up      # 사람 전방 = 카메라 쪽 수평
    fwd /= np.linalg.norm(fwd)
    left = np.cross(up, fwd)
    R = np.stack([fwd, left, up], 0)                                       # 행 = 로봇 x,y,z 축의 카메라 좌표 표현
    pts = np.concatenate([clip["wrist"][s][:, :3] for s in ("left", "right")])
    c = np.nanmean(pts, 0)
    return HumanToRobotFrame(R, c, np.asarray(cfg["frame"]["workspace_center_m"], float), float(cfg["frame"]["scale"]))


def hand_to_tcp_rot(R_hand):
    """손목 프레임(x 옆, y 손가락, z 손바닥 법선) → TCP 프레임(z 접근 = 손가락, y 닫힘축 = 손바닥 법선)."""
    z = R_hand[:, 1]; y = R_hand[:, 2]; x = np.cross(y, z)
    return np.stack([x, y, z], 1)


def rot_err(Ra, Rb):
    return float(np.arccos(np.clip((np.trace(Ra.T @ Rb) - 1) / 2, -1, 1)))


class PiperRetargeter:
    def __init__(self, cfg, scene: SceneSpec | None = None):
        self.cfg = cfg
        self.env = BimanualUtterEnv(scene=scene)
        m, d = self.env.model, self.env.data
        # 이 클립에는 가구가 없으므로 상판·다리를 작업공간 밖으로 (충돌 검사는 팔·받침대·바닥 대상)
        for name in ["top_free"] + [f"leg{i}_free" for i in range(4)]:
            a = m.jnt_qposadr[m.joint(name).id]
            d.qpos[a:a + 3] = [3.0 + 0.3 * (name != "top_free"), 3.0, 0.05]
        mujoco.mj_forward(m, d)
        self.side_arm = {"left": "L", "right": "R"}

    # ---------------- IK
    def _ik_hier(self, arm, pos, R, q0, iters=150, damping=1e-4, max_step=0.2):
        """계층형 IK: 1순위 TCP 위치, 2순위 자세(위치 자코비안의 널스페이스에서만).
        가중합 IK 는 도달 불가 자세가 위치를 끌어당겨 위치 오차가 1 cm 를 넘음 (예제 클립 왼손 — 2026-10-28)."""
        env = self.env; m = env.model
        dd = mujoco.MjData(m); dd.qpos[:] = env.data.qpos
        q = np.asarray(q0, float).copy()
        lo, hi = env.jrange[arm][:, 0], env.jrange[arm][:, 1]
        sid, dof = env.tcp[arm], env.dadr[arm]
        jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        for _ in range(iters):
            dd.qpos[env.qadr[arm]] = q
            mujoco.mj_kinematics(m, dd); mujoco.mj_comPos(m, dd)
            ep = pos - dd.site_xpos[sid]
            Rc = dd.site_xmat[sid].reshape(3, 3)
            er = 0.5 * (np.cross(Rc[:, 0], R[:, 0]) + np.cross(Rc[:, 1], R[:, 1]) + np.cross(Rc[:, 2], R[:, 2])) if R is not None else np.zeros(3)
            mujoco.mj_jacSite(m, dd, jp, jr, sid)
            Jp, Jr = jp[:, dof], jr[:, dof]
            Jp_pinv = Jp.T @ np.linalg.inv(Jp @ Jp.T + damping * np.eye(3))
            dq = Jp_pinv @ ep
            if R is not None:
                N = np.eye(6) - Jp_pinv @ Jp
                JrN = Jr @ N
                dq = dq + N @ (JrN.T @ np.linalg.solve(JrN @ JrN.T + 1e-2 * np.eye(3), er - Jr @ dq))
            n = np.linalg.norm(dq)
            if n > max_step:
                dq *= max_step / n
            q = np.clip(q + dq, lo, hi)
            if np.linalg.norm(ep) < 1e-4 and (R is None or np.linalg.norm(er) < 1e-3):
                break
        dd.qpos[env.qadr[arm]] = q
        mujoco.mj_kinematics(m, dd)
        pe = float(np.linalg.norm(pos - dd.site_xpos[sid]))
        re = rot_err(dd.site_xmat[sid].reshape(3, 3), R) if R is not None else 0.0
        return q, pe, re

    def _solve(self, arm, pos, R, q_prev):
        if self.cfg["orientation"].get("mode") == "hierarchical":
            return self._solve_hier(arm, pos, R, q_prev)
        return self._solve_weighted(arm, pos, R, q_prev)

    def _pos_then_ori(self, arm, pos, R, q0, iters):
        """① 위치만 수렴 → ② 자세를 작은 걸음(널스페이스)으로 개선, 걸음마다 위치 재보정, 위치 오차가 tol/2 를 넘는 걸음은 버림.
        (널스페이스 자세 추종 + 관절 한계 클리핑이 위치를 깨뜨려 131 mm 오차가 났던 문제 해결 — 2026-10-28)"""
        tol = self.cfg["ik"]["pos_tol_m"]
        q, pe, _ = self._ik_hier(arm, pos, None, q0, iters=iters)
        if R is None or pe > tol:
            re = 0.0 if R is None else self._ori_err(arm, q, R)
            return q, pe, re
        best_re = self._ori_err(arm, q, R)
        for _ in range(12):
            qn, _, _ = self._ik_hier(arm, pos, R, q, iters=3, max_step=0.05)     # 자세 쪽 작은 걸음
            qn, pn, _ = self._ik_hier(arm, pos, None, qn, iters=20)              # 위치 재보정
            rn = self._ori_err(arm, qn, R)
            if pn <= tol / 2 and rn < best_re - 1e-4:
                q, pe, best_re = qn, pn, rn
            else:
                break
        return q, pe, best_re

    def _ori_err(self, arm, q, R):
        env = self.env; m = env.model
        dd = mujoco.MjData(m); dd.qpos[:] = env.data.qpos; dd.qpos[env.qadr[arm]] = q
        mujoco.mj_kinematics(m, dd)
        return rot_err(dd.site_xmat[env.tcp[arm]].reshape(3, 3), R)

    def _solve_hier(self, arm, pos, R, q_prev):
        c = self.cfg["ik"]
        Rt = R if self.cfg["orientation"]["track"] else None
        cands = [Rt]
        if Rt is not None:
            # 평행 그리퍼는 접근축 기준 180° 회전이 같은 파지(두 손가락 대칭) → 두 목표를 모두 풀고 관절 공간에서 직전 자세에 가까운 해.
            # (한쪽만 쓰면 손바닥 법선의 작은 변화·손목 회전 한계 ±180° 에서 손목이 반 바퀴 뒤집혀 14–15 rad/s 튐 — 2026-10-28)
            cands.append(Rt @ np.diag([-1.0, -1.0, 1.0]))
        sols = [self._pos_then_ori(arm, pos, Rc, q_prev, iters=c["iters"]) for Rc in cands]
        ok_sols = [s for s in sols if s[1] <= c["pos_tol_m"]]
        if ok_sols:
            q, pe, re = min(ok_sols, key=lambda s: np.linalg.norm(s[0] - q_prev))
            return q, pe, re, True
        q, pe, re = sols[0]
        rng = np.random.default_rng(0)
        lo, hi = self.env.jrange[arm][:, 0], self.env.jrange[arm][:, 1]
        best = None
        for k in range(c["restarts"]):
            q0 = HOME_Q.copy() if k == 0 else rng.uniform(lo, hi)
            qk, pk, rk = self._pos_then_ori(arm, pos, Rt, q0, iters=c["iters"] * 2)
            if pk <= c["pos_tol_m"]:
                score = np.linalg.norm(qk - q_prev)                      # 성공 해 중 직전 자세에 가장 가까운 것
                if best is None or score < best[0]:
                    best = (score, qk, pk, rk)
        if best is not None:
            return best[1], best[2], best[3], True
        return q, pe, re, False

    def _solve_weighted(self, arm, pos, R, q_prev):
        env, c, oc = self.env, self.cfg["ik"], self.cfg["orientation"]
        w = oc["rot_weight"] if oc["track"] else 0.0
        Rt = R if oc["track"] else None
        strict = oc.get("mode", "strict") == "strict"
        q, pe, re = env._ik_once(arm, pos, Rt, q_prev, iters=c["iters"], rot_w=max(w, 1e-6))
        ok = lambda pe, re: pe <= c["pos_tol_m"] and (Rt is None or not strict or re <= c["ori_tol_rad"])
        if ok(pe, re):
            return q, pe, re, True
        rng = np.random.default_rng(0)
        lo, hi = env.jrange[arm][:, 0], env.jrange[arm][:, 1]
        best = (np.inf, q, pe, re, False)
        for k in range(c["restarts"]):
            q0 = HOME_Q.copy() if k == 0 else rng.uniform(lo, hi)
            qk, pk, rk = env._ik_once(arm, pos, Rt, q0, iters=c["iters"] * 2, rot_w=max(w, 1e-6))
            if ok(pk, rk):
                dist = np.linalg.norm(qk - q_prev)                              # 성공 해 중 직전 자세에 가장 가까운 것
                if dist < best[0]:
                    best = (dist, qk, pk, rk, True)
        if best[4]:
            return best[1], best[2], best[3], True
        return q, pe, re, False

    def _targets(self, clip, fr, side):
        """손목 목표(로봇 월드) — 결측 프레임은 NaN, 유효 구간만 시간 평활화."""
        T = clip["n"]
        P = np.full((T, 3), np.nan); Rs = np.full((T, 3, 3), np.nan)
        for t in range(T):
            w7 = clip["wrist"][side][t]
            if not np.isnan(w7[0]):
                P[t] = fr.pos(w7[:3]); Rs[t] = hand_to_tcp_rot(fr.rot(quat_wxyz_to_mat(w7[3:])))
        sig = self.cfg.get("smoothing", {}).get("target_sigma_s", 0.0) * clip["fps"]
        valid = ~np.isnan(P[:, 0])
        if sig > 0 and valid.sum() > 2:
            from scipy.ndimage import gaussian_filter1d
            idx = np.where(valid)[0]                       # 결측을 건너뛴 유효 프레임 열에서 평활화 (결측은 결측 유지)
            P[idx] = gaussian_filter1d(P[idx], sig, axis=0, mode="nearest")
            Rf = gaussian_filter1d(Rs[idx].reshape(len(idx), 9), sig, axis=0, mode="nearest").reshape(-1, 3, 3)
            for k, i in enumerate(idx):                    # 평균 회전행렬을 SVD 로 다시 회전행렬화
                U, _, Vt = np.linalg.svd(Rf[k]); Rs[i] = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt
        return P, Rs

    def retarget(self, clip):
        cfg, env = self.cfg, self.env
        fr = build_frame(clip, cfg)
        T = clip["n"]
        out = {s: dict(q=np.full((T, 6), np.nan), ok=np.zeros(T, bool), valid_in=np.zeros(T, bool),
                       target_pos=np.full((T, 3), np.nan), target_R=np.full((T, 3, 3), np.nan),
                       pos_err=np.full(T, np.nan), ori_err=np.full(T, np.nan), grip=np.full(T, np.nan))
               for s in ("left", "right")}
        g = cfg["gripper"]
        for side in ("left", "right"):
            arm = self.side_arm[side]
            q_prev = HOME_Q.copy()
            P, Rs = self._targets(clip, fr, side)
            for t in range(T):
                if np.isnan(P[t, 0]):
                    out[side]["q"][t] = q_prev                               # 입력 결측: 직전 자세 유지, 무효 표시
                    continue
                out[side]["valid_in"][t] = True
                p, R = P[t], Rs[t]
                q, pe, re, ok = self._solve(arm, p, R, q_prev)
                out[side]["target_pos"][t], out[side]["target_R"][t] = p, R
                out[side]["pos_err"][t], out[side]["ori_err"][t], out[side]["ok"][t] = pe, re, ok
                if ok:
                    q_prev = q
                out[side]["q"][t] = q_prev                                   # 실패 프레임은 직전 성공 자세 유지 (강제 안 함)
                J = clip["joints"][side][t]
                ap = float(np.linalg.norm(J[4] - J[8])) if not np.isnan(J[4, 0]) else np.nan
                out[side]["grip"][t] = 0.035 * np.clip((ap - g["aperture_closed_m"]) / (g["aperture_open_m"] - g["aperture_closed_m"]), 0, 1)
        return fr, out

    # ---------------- 검사
    def kinematic_checks(self, out, fps):
        """관절 한계 접촉·속도 초과·충돌(팔-팔, 자기, 환경)을 운동학적으로 검사."""
        env = self.env; m, d = env.model, env.data
        T = len(out["left"]["q"])
        lim_hits = {s: 0 for s in out}
        vel_viol = {}
        for s, arm in self.side_arm.items():
            q = out[s]["q"]; lo, hi = env.jrange[arm][:, 0], env.jrange[arm][:, 1]
            lim_hits[s] = int(np.sum(np.any((q <= lo + 1e-3) | (q >= hi - 1e-3), axis=1)))
            dq = np.abs(np.diff(q, axis=0)) * fps
            vel_viol[s] = int(np.sum(np.any(dq > self.cfg["limits"]["joint_vel_rad_s"], axis=1)))
        coll = dict(arm_arm=0, self=0, env=0, finger_pads_only=0)
        for t in range(T):
            for s, arm in self.side_arm.items():
                d.qpos[env.qadr[arm]] = out[s]["q"][t]
            mujoco.mj_forward(m, d)
            kinds = set()
            for i in range(d.ncon):
                c = d.contact[i]
                b1, b2 = m.body(m.geom_bodyid[c.geom1]).name, m.body(m.geom_bodyid[c.geom2]).name
                a1, a2 = b1.split("/")[0] if "/" in b1 else None, b2.split("/")[0] if "/" in b2 else None
                if a1 and a2 and a1 == a2 and {b1.split("/")[1], b2.split("/")[1]} == {"link7", "link8"}:
                    kinds.add("finger_pads_only")                       # 닫힌 그리퍼 두 패드끼리 — 설계상 접촉, 충돌로 세지 않음
                    continue
                if a1 and a2:
                    kinds.add("arm_arm" if a1 != a2 else "self")
                elif a1 or a2:
                    kinds.add("env")
            for k in kinds:
                coll[k] += 1
        return dict(joint_limit_frames=lim_hits, joint_vel_violation_frames=vel_viol,
                    collision_frames=coll, n_frames=T)

    def dynamic_replay(self, out, fps, render=None):
        """서보(position + 적분) 로 실제 시뮬레이션 재생 → 명령 대비 TCP 추종 오차. render(t) 콜백으로 프레임 캡처."""
        env = self.env; m, d = env.model, env.data
        T = len(out["left"]["q"])
        for s, arm in self.side_arm.items():
            d.qpos[env.qadr[arm]] = out[s]["q"][0]
            d.qvel[env.dadr[arm]] = 0
        mujoco.mj_forward(m, d)
        steps = int(round(1.0 / fps / m.opt.timestep))
        track = {s: np.full(T, np.nan) for s in out}
        for t in range(T):
            for s, arm in self.side_arm.items():
                gr = out[s]["grip"][t]
                env.set_target(arm, out[s]["q"][t], grip=None if np.isnan(gr) else float(gr), integrate=True)
            env.step(steps)
            for s, arm in self.side_arm.items():
                if out[s]["ok"][t]:
                    track[s][t] = np.linalg.norm(env.tcp_pose(arm)[0] - out[s]["target_pos"][t])
            if render is not None:
                render(t)
        return track


def summarize(out, kin, track, fps):
    res = {}
    for s in ("left", "right"):
        o = out[s]; v = o["valid_in"]; k = o["ok"] & v
        q = o["q"]
        acc = np.diff(q, n=2, axis=0) * fps * fps
        res[s] = dict(input_valid_frames=int(v.sum()), ik_success=int(k.sum()), ik_success_rate=float(k.sum() / max(v.sum(), 1)),
                      pose_success_rate_ori_le_20deg=float(np.sum(k & (o["ori_err"] <= np.radians(20))) / max(v.sum(), 1)),
                      ori_err_median_deg=float(np.degrees(np.nanmedian(o["ori_err"][k]))) if k.any() else None,
                      pos_err_mean_m=float(np.nanmean(o["pos_err"][k])) if k.any() else None,
                      pos_err_max_m=float(np.nanmax(o["pos_err"][k])) if k.any() else None,
                      ori_err_mean_rad=float(np.nanmean(o["ori_err"][k])) if k.any() else None,
                      joint_acc_rms_rad_s2=float(np.sqrt(np.mean(acc ** 2))),
                      sim_tracking_err_mean_m=float(np.nanmean(track[s])) if np.isfinite(track[s]).any() else None,
                      sim_tracking_err_max_m=float(np.nanmax(track[s])) if np.isfinite(track[s]).any() else None)
    res["kinematic_checks"] = kin
    return res
