"""공개 G1 IKEA 데이터 파생물(datasets_public/derived/g1_ikea_insert_twist_v1.npz) 읽기 + 손 자세 해석 (exp007).

ee_state(12) = [왼손 xyz, 왼손 회전 3, 오른손 xyz, 오른손 회전 3], G1 root(골반) 좌표 (데이터 README: root→손끝 FK, 허리 포함).
회전 3 값의 표기는 README 에 없음 → infer_rot_convention() 으로 데이터에서 판별 (조이기 중 손이 '한 축 둘레로만' 도는 정도).
"""
from __future__ import annotations

import json
import os

import numpy as np

_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DEFAULT_NPZ = os.path.join(os.path.dirname(_ROOT), "datasets_public", "derived", "g1_ikea_insert_twist_v1.npz")
HAND_OPEN = 4.5            # action.hand_cmd 최대 (열림), 0 = 닫힘
GRIP_CLOSED = 2.25


def _rx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _ry(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def _rotvec(v):
    th = np.linalg.norm(v)
    if th < 1e-12:
        return np.eye(3)
    k = v / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K


CONVENTIONS = {
    "rpy_zyx": lambda r: _rz(r[2]) @ _ry(r[1]) @ _rx(r[0]),     # R = Rz(yaw) Ry(pitch) Rx(roll) — ROS/pinocchio rpy
    "rpy_xyz": lambda r: _rx(r[0]) @ _ry(r[1]) @ _rz(r[2]),
    "rotvec": _rotvec,
}


def rot_from(conv, r):
    f = CONVENTIONS[conv]
    return np.stack([f(x) for x in np.asarray(r, float)])


def rotvec_of(R):
    c = np.clip((np.trace(R) - 1) / 2, -1, 1)
    th = np.arccos(c)
    if th < 1e-9:
        return np.zeros(3)
    if np.pi - th < 1e-4:
        w, V = np.linalg.eigh(R)
        return V[:, np.argmax(w)] * th
    return np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2 * np.sin(th)) * th


G1_XML = os.path.join(_ROOT, "third_party", "unitree_g1_menagerie", "g1.xml")


class G1FK:
    """menagerie unitree_g1 (BSD-3, 커밋 98a70c5) 운동학만 — 메시 없이 컴파일. 관절 순서 = 데이터 robot_q_current[7:36]
    (29 관절: 다리 12, 허리 3, 왼팔 7, 오른팔 7 — g1.xml 관절 순서와 같음, verify_ee_convention_fk.py 출력).
    손 자세 원본으로 ee_state 대신 이것을 씀: 조이기 1 회 잡기 회전이 FK 54.6° vs ee_state 32.3° (다리 3 회전/약 20 회 잡기 ≈ 50° 와 FK 가 일치),
    축-수직 5.6° vs 11.6° (results/exp007 분석, 2026-11-10)."""

    def __init__(self):
        import re
        import mujoco
        self.mj = mujoco
        x = open(G1_XML, encoding="utf-8").read()
        x = re.sub(r"<mesh [^>]*/>", "", x)
        x = re.sub(r"<geom [^>]*mesh=\"[^\"]*\"[^>]*/>", "", x)
        x = re.sub(r'meshdir="[^"]*"', "", x)
        self.m = mujoco.MjModel.from_xml_string(x)
        self.d = mujoco.MjData(self.m)
        hinge = [j for j in range(self.m.njnt) if self.m.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE]
        assert len(hinge) == 29
        self.qadr = np.array([self.m.jnt_qposadr[j] for j in hinge])
        self.pelvis = self.m.body("pelvis").id
        self.wrist = {"L": self.m.body("left_wrist_yaw_link").id, "R": self.m.body("right_wrist_yaw_link").id}

    def wrist_poses(self, q36):
        """q36 (T, 36) → {side: (p (T,3), R (T,3,3))} 골반 좌표."""
        q36 = np.asarray(q36, float)
        out = {s: (np.zeros((len(q36), 3)), np.zeros((len(q36), 3, 3))) for s in "LR"}
        m, d = self.m, self.d
        for t in range(len(q36)):
            d.qpos[:] = 0.0
            d.qpos[3] = 1.0
            d.qpos[self.qadr] = q36[t, 7:36]
            self.mj.mj_kinematics(m, d)
            Rp = d.xmat[self.pelvis].reshape(3, 3)
            pp = d.xpos[self.pelvis]
            for s in "LR":
                out[s][0][t] = Rp.T @ (d.xpos[self.wrist[s]] - pp)
                out[s][1][t] = Rp.T @ d.xmat[self.wrist[s]].reshape(3, 3)
        return out


class G1Blocks:
    def __init__(self, path=DEFAULT_NPZ):
        self.z = np.load(path)
        self.meta = json.loads(bytes(self.z["index_json"]).decode("utf-8"))
        self.index = self.meta["blocks"]

    def __len__(self):
        return len(self.index)

    def get(self, i):
        k = f"b{i:05d}/"
        out = {key: self.z[k + key] for key in ("t", "phase", "ee", "ee_act", "hand", "hand_cmd", "q")}
        out.update(self.index[i])
        return out


def hand_pose(block, side, conv, field="ee"):
    """(p (T,3), R (T,3,3)) — side 'L' or 'R'."""
    o = 0 if side == "L" else 6
    e = block[field].astype(np.float64)
    return e[:, o:o + 3], rot_from(conv, e[:, o + 3:o + 6])


def grip_closed_mask(block, side, phase=1, band=0.15):
    """조이기 중 Dex1 은 완전히 닫고/열지 않고 블록마다 다른 두 레벨(잡기 ≈1.9–2.8, 살짝 벌림 ≈3.0–4.5) 사이를 오감
    (2026-11-10 블록 시계열 확인) → 고정 기준(2.25) 대신 그 블록 phase 구간의 10%/90% 분위 중간값 ± band·폭 히스테리시스.
    폭이 0.4 미만이면(거의 안 움직임) 중간값 < 2.25 일 때만 전부 닫힘."""
    k = 0 if side == "L" else 1
    h = block["hand_cmd"][:, k].astype(float)
    sel = block["phase"] == phase if phase is not None else np.ones(len(h), bool)
    if not np.any(sel):
        return np.zeros(len(h), bool)
    lo, hi = np.percentile(h[sel], [10, 90])
    if hi - lo < 0.4:
        return sel & (np.median(h[sel]) < GRIP_CLOSED)
    mid, w = (lo + hi) / 2, band * (hi - lo)
    out = np.zeros(len(h), bool)
    state = h[0] < mid
    for i, v in enumerate(h):
        if state and v > mid + w:
            state = False
        elif not state and v < mid - w:
            state = True
        out[i] = state
    return out & sel


def closed_runs(block, side, min_len=15, phase=1):
    """그리퍼가 닫힌 채 이어지는 프레임 구간 [(s, e)] (phase 필터)."""
    c = grip_closed_mask(block, side, phase)
    runs, i, n = [], 0, len(c)
    while i < n:
        if not c[i]:
            i += 1
            continue
        j = i
        while j < n and c[j]:
            j += 1
        if j - i >= min_len:
            runs.append((i, j))
        i = j
    return runs


def fit_fixed_point(p, R):
    """손이 물체를 쥐고 돌 때 물체 위의 한 점은 고정: p_i + R_i o = c. 최소제곱 (o: 손 좌표, c: root 좌표).
    회전축 방향 성분은 불확정 → 최소노름 해. 반환 (o, c, rms 잔차 m)."""
    T = len(p)
    A = np.zeros((3 * T, 6))
    b = np.zeros(3 * T)
    for i in range(T):
        A[3 * i:3 * i + 3, :3] = R[i]
        A[3 * i:3 * i + 3, 3:] = -np.eye(3)
        b[3 * i:3 * i + 3] = -p[i]
    x, *_ = np.linalg.lstsq(A, b, rcond=None)
    res = A @ x - b
    return x[:3], x[3:], float(np.sqrt(np.mean(res.reshape(-1, 3) ** 2) * 3))


def rotation_axis(R):
    """구간 회전 R_i R_0ᵀ 들의 축 (root 좌표, 단위벡터) 과 총 회전각, 축 흩어짐(°)."""
    rv = np.array([rotvec_of(R[i] @ R[0].T) for i in range(len(R))])
    ang = np.linalg.norm(rv, axis=1)
    k = ang > np.deg2rad(8)
    if k.sum() < 3:
        return None, float(ang.max()), np.nan
    ax = rv[k] / ang[k, None]
    s = np.sign(ax @ ax[np.argmax(ang[k])])
    ax = ax * s[:, None]
    a = ax.mean(0)
    a /= np.linalg.norm(a)
    spread = float(np.degrees(np.mean(np.arccos(np.clip(ax @ a, -1, 1)))))
    return a, float(ang.max()), spread
