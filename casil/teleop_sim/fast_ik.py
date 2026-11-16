"""Piper 운동학 고속판 (numpy 배치) — mj_kin 의 FK/자코비안·원본 piper_kin.dls_ik 와 같은 수학, 여러 시작점을 한 번에 (2026-11-10).

이유: 실시간 실험에서 teleop IK(파이썬 DLS 60 회 + 재시작 8 회 + 원본 teleop 의 위치 우선 재시도·이분 탐색)가 실패 경로에서
한 프레임 ~100–180 ms → 제어 루프 8 Hz. 결과는 바꾸지 않고 속도만: (1) FK 를 MuJoCo 호출 대신 MJCF 링크 변환으로 직접 계산,
(2) DLS 를 배치로 (재시작 시작점들을 한 번에), (3) 원본 dls_ik 와 같은 규칙(가중·감쇠·rest 당김·한계 관절 제외 재풀이·스텝 제한·clip·수렴 판정).
동일성은 tests/test_teleop_sim.py::test_fast_ik_matches_reference 에서 기존 구현과 비교.
"""
from __future__ import annotations

import math

import numpy as np


def _quat_mat(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


class PiperChain:
    """link1..6 고정 변환(부모 기준 위치·회전) + 관절은 모두 국소 z 축 회전, 관절 위치 = body 원점 (piper.xml)."""

    def __init__(self, m):
        import mujoco
        names = [f"link{i}" for i in range(1, 7)]
        ids = [m.body(n).id for n in names]
        self.P = np.array([m.body_pos[b] for b in ids])
        self.R = np.array([_quat_mat(m.body_quat[b]) for b in ids])
        base = m.body("base_link").id
        self.base_R = _quat_mat(m.body_quat[base]); self.base_p = m.body_pos[base].copy()
        for i, n in enumerate(names):
            j = m.joint(f"joint{i + 1}").id
            assert np.allclose(m.jnt_axis[j], [0, 0, 1]) and np.allclose(m.jnt_pos[j], 0), n
            assert m.body_parentid[ids[i]] == (base if i == 0 else ids[i - 1])

    def frames(self, Q):
        """Q (B,6) → (Rs (B,6,3,3), ps (B,6,3)) 각 link 의 세계(=팔 base) 회전·위치."""
        B = Q.shape[0]
        Rc = np.empty((B, 3, 3)); Rc[:] = self.base_R
        pc = np.empty((B, 3)); pc[:] = self.base_p
        Rs = np.empty((B, 6, 3, 3)); ps = np.empty((B, 6, 3))
        c, s = np.cos(Q), np.sin(Q)
        for i in range(6):
            pc = pc + Rc @ self.P[i]
            A = Rc @ self.R[i]                       # (B,3,3); 국소 z 회전: 열 0,1 만 섞임
            ci, si = c[:, i, None], s[:, i, None]
            Rn = np.empty_like(A)
            Rn[:, :, 0] = A[:, :, 0] * ci + A[:, :, 1] * si
            Rn[:, :, 1] = -A[:, :, 0] * si + A[:, :, 1] * ci
            Rn[:, :, 2] = A[:, :, 2]
            Rc = Rn
            Rs[:, i] = Rc; ps[:, i] = pc
        return Rs, ps

    def fk_jac(self, Q, tcp):
        """→ (R_end (B,3,3), p_end (B,3), J (B,6,6)) — TCP = link6 원점 + z·tcp."""
        Rs, ps = self.frames(Q)
        Re = Rs[:, 5]
        pe = ps[:, 5] + Re[:, :, 2] * tcp
        Z = Rs[:, :, :, 2]                   # (B,6,3) 관절 축 (국소 z)
        D = pe[:, None, :] - ps              # (B,6,3)
        J = np.empty((Q.shape[0], 6, 6))
        J[:, 0, :] = Z[:, :, 1] * D[:, :, 2] - Z[:, :, 2] * D[:, :, 1]
        J[:, 1, :] = Z[:, :, 2] * D[:, :, 0] - Z[:, :, 0] * D[:, :, 2]
        J[:, 2, :] = Z[:, :, 0] * D[:, :, 1] - Z[:, :, 1] * D[:, :, 0]
        J[:, 3:, :] = Z.transpose(0, 2, 1)
        return Re, pe, J


def _rotvec1(R):
    """원본 rotvec_from_matrix 와 같은 식 (한 개)."""
    c = (R[0, 0] + R[1, 1] + R[2, 2] - 1.0) / 2.0
    ang = math.acos(min(1.0, max(-1.0, c)))
    if ang < 1e-6:
        return np.zeros(3)
    if math.pi - ang < 1e-4:
        axis = np.sqrt(np.maximum((np.diag(R) + 1.0) / 2.0, 0.0))
        axis[1] = math.copysign(axis[1], R[0, 1] + R[1, 0])
        axis[2] = math.copysign(axis[2], R[0, 2] + R[2, 0])
        return axis / np.linalg.norm(axis) * ang
    k = ang / (2.0 * math.sin(ang))
    return np.array([(R[2, 1] - R[1, 2]) * k, (R[0, 2] - R[2, 0]) * k, (R[1, 0] - R[0, 1]) * k])


def fk_jac1(chain, q, tcp):
    """시작점 하나 전용 FK·자코비안 (배치판과 같은 식, 배열 차원 오버헤드 없음)."""
    Rc, pc = chain.base_R, chain.base_p
    Zs, Ps = np.empty((6, 3)), np.empty((6, 3))
    for i in range(6):
        pc = pc + Rc @ chain.P[i]
        A = Rc @ chain.R[i]
        ci, si = math.cos(q[i]), math.sin(q[i])
        Rc = np.column_stack((A[:, 0] * ci + A[:, 1] * si, -A[:, 0] * si + A[:, 1] * ci, A[:, 2]))
        Zs[i] = Rc[:, 2]; Ps[i] = pc
    pe = pc + Rc[:, 2] * tcp
    D = pe - Ps
    J = np.empty((6, 6))
    J[0] = Zs[:, 1] * D[:, 2] - Zs[:, 2] * D[:, 1]
    J[1] = Zs[:, 2] * D[:, 0] - Zs[:, 0] * D[:, 2]
    J[2] = Zs[:, 0] * D[:, 1] - Zs[:, 1] * D[:, 0]
    J[3:] = Zs.T
    return Rc, pe, J


def dls_single(chain, T_target, q0, tcp, qmin, qmax, use_orientation=True, rot_weight=0.25, damping=0.02, iterations=20,
               max_step=np.deg2rad(10.0), rest=None, rest_weight=None, stall_tol=1e-8, fk_jac=None):
    """dls_batch 의 시작점 1 개 전용판 (같은 규칙). fk_jac(q) → (R_end, p_end, J) 를 주면 그것을 씀 (MuJoCo C FK 가 더 빠름)."""
    fkj = fk_jac or (lambda qq: fk_jac1(chain, qq, tcp))
    q = np.clip(np.array(q0, float), qmin, qmax)
    w = np.array([1.0, 1.0, 1.0] + [rot_weight if use_orientation else 0.0] * 3)
    pw2 = np.zeros(6) if rest_weight is None else np.asarray(rest_weight, float) ** 2
    rest = np.zeros(6) if rest is None else np.asarray(rest, float)
    Rt, pt = T_target[:3, :3], T_target[:3, 3]
    D2 = np.diag(damping ** 2 + pw2)
    for _ in range(iterations):
        Re, pe, J = fkj(q)
        e_pos = pt - pe
        e_rot = _rotvec1(Rt @ Re.T)
        if math.sqrt(e_pos @ e_pos) < 1e-4 and (not use_orientation or math.sqrt(e_rot @ e_rot) < 1e-3):
            break
        e = np.concatenate((e_pos, e_rot)) * w
        Jw = J * w[:, None]
        H = Jw.T @ Jw + D2
        g = Jw.T @ e + pw2 * (rest - q)
        dq = np.linalg.solve(H, g)
        blocked = ((q <= qmin + 1e-6) & (dq < 0)) | ((q >= qmax - 1e-6) & (dq > 0))
        if blocked.any():
            bj = np.flatnonzero(blocked)
            H = H.copy(); g = g.copy()
            H[bj, :] = 0.0; H[:, bj] = 0.0; H[bj, bj] = 1.0; g[bj] = 0.0
            dq = np.linalg.solve(H, g)
        step = np.max(np.abs(dq))
        if step > max_step:
            dq = dq * (max_step / step)
        qn = np.clip(q + dq, qmin, qmax)
        if stall_tol > 0 and np.max(np.abs(qn - q)) < stall_tol:
            q = qn
            break
        q = qn
    Re, pe, _ = fkj(q)
    e_pos = pt - pe
    return q, float(math.sqrt(e_pos @ e_pos)), float(np.linalg.norm(_rotvec1(Rt @ Re.T)))


def rotvec_batch(R):
    """원본 piper_kin.rotvec_from_matrix 의 배치판 (같은 분기: 0 근처·π 근처)."""
    tr = np.trace(R, axis1=1, axis2=2)
    ang = np.arccos(np.clip((tr - 1.0) / 2.0, -1.0, 1.0))
    out = np.zeros((R.shape[0], 3))
    gen = (ang >= 1e-6) & (np.pi - ang >= 1e-4)
    if np.any(gen):
        Rg = R[gen]
        ax = np.stack([Rg[:, 2, 1] - Rg[:, 1, 2], Rg[:, 0, 2] - Rg[:, 2, 0], Rg[:, 1, 0] - Rg[:, 0, 1]], 1) / (2.0 * np.sin(ang[gen]))[:, None]
        out[gen] = ax * ang[gen][:, None]
    near = (ang >= 1e-6) & (np.pi - ang < 1e-4)
    for b in np.flatnonzero(near):
        Rb = R[b]
        axis = np.sqrt(np.maximum((np.diag(Rb) + 1.0) / 2.0, 0.0))
        axis[1] = np.copysign(axis[1], Rb[0, 1] + Rb[1, 0])
        axis[2] = np.copysign(axis[2], Rb[0, 2] + Rb[2, 0])
        out[b] = axis / np.linalg.norm(axis) * ang[b]
    return out


def dls_batch(chain, T_target, Q0, tcp, qmin, qmax, use_orientation=True, rot_weight=0.25, damping=0.02, iterations=20,
              max_step=np.deg2rad(10.0), rest=None, rest_weight=None, stall_tol=1e-8):
    """원본 dls_ik 와 같은 규칙의 배치 DLS. Q0 (B,6) → (Q (B,6), pos_err (B,), rot_err (B,))."""
    Q = np.clip(np.array(Q0, float, ndmin=2), qmin, qmax)
    B = Q.shape[0]
    w = np.array([1.0, 1.0, 1.0] + [rot_weight if use_orientation else 0.0] * 3)
    pw2 = np.zeros(6) if rest_weight is None else np.asarray(rest_weight, float) ** 2
    rest = np.zeros(6) if rest is None else np.asarray(rest, float)
    Rt, pt = T_target[:3, :3], T_target[:3, 3]
    active = np.ones(B, bool)
    eye = np.eye(6)
    for _ in range(iterations):
        idx = np.flatnonzero(active)
        if idx.size == 0:
            break
        q = Q[idx]
        Re, pe, J = chain.fk_jac(q, tcp)
        e_pos = pt - pe
        e_rot = rotvec_batch(Rt @ Re.transpose(0, 2, 1))
        done = (np.linalg.norm(e_pos, axis=1) < 1e-4) & ((not use_orientation) | (np.linalg.norm(e_rot, axis=1) < 1e-3))
        if np.any(done):
            active[idx[done]] = False
            keep = ~done
            idx, q, J, e_pos, e_rot = idx[keep], q[keep], J[keep], e_pos[keep], e_rot[keep]
            if idx.size == 0:
                break
        e = np.concatenate([e_pos, e_rot], 1) * w
        Jw = J * w[None, :, None]
        H = np.einsum("bki,bkj->bij", Jw, Jw) + np.diag(damping ** 2 + pw2)
        g = np.einsum("bki,bk->bi", Jw, e) + pw2 * (rest - q)
        dq = np.linalg.solve(H, g[..., None])[..., 0]
        blocked = ((q <= qmin + 1e-6) & (dq < 0)) | ((q >= qmax - 1e-6) & (dq > 0))
        rb = np.flatnonzero(blocked.any(1))
        if rb.size:
            # 한계에 막힌 관절을 뺀 축소 문제 = 막힌 행·열을 지우고 대각 1, 우변 0 (원본 solve(Jw, e, ~blocked) 와 같은 해)
            Hb, gb, bm = H[rb].copy(), g[rb].copy(), blocked[rb]
            for r in range(rb.size):
                bj = np.flatnonzero(bm[r])
                Hb[r][bj, :] = 0.0; Hb[r][:, bj] = 0.0; Hb[r][bj, bj] = 1.0; gb[r][bj] = 0.0
            dq[rb] = np.linalg.solve(Hb, gb[..., None])[..., 0]
        step = np.max(np.abs(dq), 1)
        sc = np.where(step > max_step, max_step / np.maximum(step, 1e-300), 1.0)
        qn = np.clip(q + dq * sc[:, None], qmin, qmax)
        if stall_tol > 0:
            # 정체(이번 반복 관절 변화 < stall_tol rad) → 남은 반복도 거의 안 움직이므로 멈춤 (도달 불가 목표에서 60 회 전부 돌던 비용 절감).
            # 원본과의 차이 ≤ 남은 반복 × stall_tol (기본 60 × 1e-8 rad)
            stalled = np.max(np.abs(qn - q), 1) < stall_tol
            active[idx[stalled]] = False
        Q[idx] = qn
    Re, pe, _ = chain.fk_jac(Q, tcp)
    pos_err = np.linalg.norm(pt - pe, axis=1)
    rot_err = np.linalg.norm(rotvec_batch(Rt @ Re.transpose(0, 2, 1)), axis=1)
    return Q, pos_err, rot_err
