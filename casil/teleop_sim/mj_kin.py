"""MuJoCo Piper 모델 기준 운동학 — piper_teleop 의 기구학 모듈(piper_kin) 과 같은 인터페이스.

이유: 원본 piper_kin 은 piper_sdk DH 를 쓴다. casil 의 MuJoCo 모델(mujoco_menagerie agilex_piper)과 비교하면 방향은 같고
(202 자세 최대 0.003°) 위치가 평균 10 mm·최대 11 mm 다르며 상수 오프셋으로 보정되지 않음 (2026-11-10 scratch fk_check).
시뮬에서 원본 DH 로 IK 를 풀면 목표가 1 cm 어긋나므로, ArmTeleop 에 이 모듈을 넣어 시뮬 모델과 같은 운동학을 쓴다.
실기에서는 원본 piper_kin 을 그대로 써야 한다 (이 모듈은 시뮬 전용).

프레임: 팔 base 좌표 (X 앞, Y 왼쪽, Z 위, 원점 = base 바닥면 중심) — teleop 과 같음. flange = link6 좌표계 (z = 접근 방향).
"""
from __future__ import annotations

import os
import types
import zlib

import mujoco
import numpy as np

from casil.teleop_sim import fast_ik

PIPER_XML = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
                         "third_party", "agilex_piper", "piper.xml")
TCP_OFFSET = 0.105          # link6 원점 → 손가락 패드 중심 (casil/envs/bimanual_utter.py 와 같은 정의)


def make(upstream, fast=True):
    """원본 piper_kin 의 dls_ik·회전 함수를 쓰고 FK/자코비안만 MuJoCo 로 바꾼 모듈 객체.
    fast=True: IK 를 fast_ik(같은 수학의 numpy 배치판)로 — 재시작 시작점을 한 번에 풀어 실패 경로 시간을 줄임. False 는 기준 구현."""
    pk = upstream.piper_kin
    m = mujoco.MjModel.from_xml_path(PIPER_XML)
    d = mujoco.MjData(m)
    jid = [m.joint(f"joint{i}").id for i in range(1, 7)]
    qadr = np.array([m.jnt_qposadr[j] for j in jid])
    bodies = [m.body(f"link{i}").id for i in range(1, 7)]
    rng = m.jnt_range[jid]
    # 관절 한계 = 원본 소프트웨어 한계 ∩ MJCF 범위
    jmin = np.maximum(pk.JOINT_MIN, rng[:, 0])
    jmax = np.minimum(pk.JOINT_MAX, rng[:, 1])

    def _kin(q):
        d.qpos[:] = 0.0
        d.qpos[qadr] = q
        mujoco.mj_kinematics(m, d)

    def fk_frames(q):
        """각 관절 body 프레임 (frame[i] 원점은 joint(i+1) 축 위 — 원본 의미와 같음: [1]=J2(어깨), [4]=J5(손목 중심))."""
        _kin(np.asarray(q, float))
        out = []
        for b in bodies:
            T = np.eye(4)
            T[:3, :3] = d.xmat[b].reshape(3, 3)
            T[:3, 3] = d.xpos[b]
            out.append(T)
        return out

    def fk(q, tcp_offset=0.0):
        return fk_frames(q)[-1] @ pk.tool_transform(tcp_offset)

    def jacobian(q, tcp_offset=0.0):
        _kin(np.asarray(q, float))
        T = np.eye(4)
        T[:3, :3] = d.xmat[bodies[-1]].reshape(3, 3)
        T[:3, 3] = d.xpos[bodies[-1]]
        T = T @ pk.tool_transform(tcp_offset)
        p = T[:3, 3]
        Z = d.xaxis[jid]                       # (6,3) — 벡터화 (관절별 np.cross 호출이 IK 시간의 절반, 2026-11-10 프로파일)
        D = p - d.xanchor[jid]
        J = np.empty((6, 6))
        J[0] = Z[:, 1] * D[:, 2] - Z[:, 2] * D[:, 1]
        J[1] = Z[:, 2] * D[:, 0] - Z[:, 0] * D[:, 2]
        J[2] = Z[:, 0] * D[:, 1] - Z[:, 1] * D[:, 0]
        J[3:] = Z.T
        return J, T

    def ik(T_target, q_seed, tcp_offset=0.0, **kw):
        # 원본 기본 20 회 반복은 손목 특이점(J5≈0) 근처 조이기 회전에서 수렴 못 해 teleop 이 '도달 불가'로 목표를 버림
        # (2026-11-10 twist_diag) → 시뮬 모듈 기본 60 회 (호출자가 주면 그 값)
        kw.setdefault("iterations", 60)
        if ns.fast:
            def solve_many(Qs):
                Q, pe, re = fast_ik.dls_batch(chain, T_target, Qs, tcp_offset, jmin, jmax, **kw)
                return [(Q[i], float(pe[i]), float(re[i])) for i in range(len(Q))]
            def _fkj(qq):
                J, T = jacobian(qq, tcp_offset)
                return T[:3, :3], T[:3, 3], J
            solve = lambda qs: fast_ik.dls_single(chain, T_target, qs, tcp_offset, jmin, jmax, fk_jac=_fkj, **kw)
        else:
            solve = lambda qs: pk.dls_ik(T_target, qs, lambda q: jacobian(q, tcp_offset), lambda q: fk(q, tcp_offset), jmin, jmax, **kw)
            solve_many = lambda Qs: [solve(q) for q in Qs]
        best = solve(q_seed)
        if best[1] < 1e-3 and best[2] < 1e-2:
            return best
        # 수렴 실패 → 현재 해 근처 시작점 8 개 (결정적 난수) 에서 다시, 오차 → 시작 자세와의 거리 순 (2026-11-10 조이기 경로 IK 실패 대응)
        # 결정적 seed (파이썬 hash() 는 프로세스마다 달라 재현 불가였음 — 2026-11-10 수정)
        rng = np.random.default_rng(zlib.crc32(np.round(np.asarray(q_seed), 3).tobytes()))
        starts = [np.clip(np.asarray(q_seed) + rng.normal(0, 0.35, 6), jmin, jmax) for _ in range(ns.ik_restarts)]
        cands = [best] + (solve_many(np.array(starts)) if starts else [])
        # 시작 자세에서 관절 20° 넘게 떨어진 해(손목 분기 뒤집힘)는 받지 않음 — 쥔 다리를 휘돌려 teleop 관절 오차 해제 (블록 4, 2026-11-10)
        ok = [c for c in cands if c[1] < 1e-3 and c[2] < 1e-2 and np.max(np.abs(c[0] - np.asarray(q_seed))) <= np.deg2rad(20)]
        if ok:
            return min(ok, key=lambda c: np.max(np.abs(c[0] - np.asarray(q_seed))))
        near = [c for c in cands if np.max(np.abs(c[0] - np.asarray(q_seed))) <= np.deg2rad(20)] or [best]
        return min(near, key=lambda c: c[1] + 0.05 * c[2])

    q0 = np.zeros(6)
    wrist_to_flange = float(np.linalg.norm(fk(q0)[:3, 3] - fk_frames(q0)[4][:3, 3]))
    ns = types.SimpleNamespace(
        fk=fk, fk_frames=fk_frames, jacobian=jacobian, ik=ik,
        rotvec_from_matrix=pk.rotvec_from_matrix, matrix_from_rotvec=pk.matrix_from_rotvec,
        matrix_to_rpy_deg=pk.matrix_to_rpy_deg, tool_transform=pk.tool_transform,
        JOINT_MIN=jmin, JOINT_MAX=jmax, JOINT_MIN_DEG=np.rad2deg(jmin), JOINT_MAX_DEG=np.rad2deg(jmax),
        WRIST_FRAME=4, WRIST_TO_FLANGE=wrist_to_flange, __name__="casil.teleop_sim.mj_kin",
        ik_restarts=8,      # 수렴 실패 시 근처 재시작 수. 실시간 모드는 3 (한 프레임 최대 시간 줄임, 2026-11-10 프로파일 p95 177 ms)
        fast=fast,
    )
    chain = fast_ik.PiperChain(m)
    return ns
