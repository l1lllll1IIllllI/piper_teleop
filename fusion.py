"""
명령 융합 (구조 문서 그림 1 의 ④, 식 4 ~ 7)

사람 명령과 구속을 둘 다 "손끝이 이번에 얼마나 움직여야 하는가" 에 대한 불확실한 추정으로 보고, 각자의 확실한 정도로 가중해 하나로 합친다.

    명령 u = [이동 3 (m) ; 회전벡터 3 (rad)]   로봇 base 좌표, 툴 원점 기준.  양팔이면 [왼팔 6 ; 오른팔 6]
    사람 명령      u_h, 확실한 정도 Λ_h = Σ_h^-1                         (hand_precision)
    구속           A u = b, 확실한 정도 W.  A 는 명령이 구속 오차를 얼마나 바꾸는지, b = -Kp e 는 오차를 줄이는 양   (axis_constraint, rigid_pair_constraint)
    보조 세기      β = 단계 판단의 믿음 x 부품이 보이는 비율  (0 ~ 1)

    합치는 방법 두 가지 (fuse 의 mode)
      "split" (기본)   구속이 보는 성분 y = A u 에서만 합치고, 나머지 (사람이 맡는 방향) 는 사람 명령 그대로 둔다
                         y* = (Λ_y + β W)^-1 (Λ_y A u_h + β W b),   Λ_y = (A Σ_h A^T)^-1   (사람 명령이 그 성분에서 확실한 정도)
                         u* = u_h + C (y* - A u_h),                  C 는 구속 오차를 고치는 움직임 (A C = I)
                       C 는 구속마다 정한다. 축 구속이면 "옆으로는 통째로 평행 이동, 기울기는 부품 끝을 중심으로 회전" 이다.
      "joint"          문서의 식 (5) 그대로:  u* = (Λ_h + β A^T W A)^-1 (Λ_h u_h + β A^T W b)
    둘의 차이 (손 위치 오차는 카메라가 보는 방향 (depth) 으로 약 3 배 크다. 그 방향이 구속 축과 비스듬할 때만 차이가 난다)
      joint 는 "옆으로 벗어난 것은 depth 오차 탓" 으로 보고 축 방향 (사람이 맡는 방향) 도 같이 고친다.
        - 벗어난 것이 정말 손 추정 오차라면 이득이다. 실제 손 오차를 넣은 계산 (open_eval/eval_fusion_budget.py, 카메라가 45 deg 비스듬할 때):
          축 방향 명령 오차 중앙값이 보조 없음 9.6 mm → joint 6.0 mm, split 9.4 mm
        - 벗어난 것이 사람의 의도이거나 축을 잘못 읽은 것이라면 손해다. 시험 예 (tests/test_fusion.py): 축 방향 요청 없이 옆으로만 30 mm 를
          요청하면 joint 는 축 방향으로 22.8 mm 를 민다
      split 은 평균 정확도를 조금 내주고, 구속이 사람이 맡는 방향을 건드리지 않는다는 것을 보장한다
      (virtual fixture 에서 명령을 허용 방향과 그 밖으로 나누는 것과 같은 생각: Bettini et al., T-RO 2004 — 기억으로 든 것, 원문 확인 필요).
      어느 쪽이 교시에 나은지는 실제 조작으로 비교해야 한다. 지금 기본값 split 은 "보조가 예측 가능해야 한다" 는 쪽을 택한 것이다.
    식 (7)   관절 공간에서 융합과 역기구학을 한 번에, 관절 · 속도 한계 안에서    (fuse_ik)

이 형태 자체는 새롭지 않다: 확실한 정도로 가중한 Gaussian 곱 (Zeestraten et al., RA-L 2018), 시각 불확실도로 구속 세기를 정하는 것 (Mühlbauer et al., RA-L 2024).

성질 (tests/test_fusion.py 에서 확인)
    - β = 0 이거나 구속이 없으면 u* = u_h
    - 구속을 건드리지 않는 사람 명령 (축 둘레 회전, 축 방향 이동) 은 구속이 만족된 상태에서 그대로 나간다
    - W 가 크거나 Λ_h 가 작으면 구속 오차가 b 만큼 줄어든다
    - split: 사람 명령이 무엇이든 u* - u_h 는 C 의 열공간 안에 있다 (사람이 맡는 방향으로 새지 않는다)

부품 이름 · 치수는 들어가지 않는다. 입력은 축 (점과 방향) 과 그 불확실도뿐이다. 이 파일은 로봇에 아무것도 보내지 않는다.
"""

from dataclasses import dataclass

import numpy as np
from scipy.optimize import lsq_linear

# 사람 명령의 불확실도: 추종을 시작한 시점 대비 손 자세의 오차 (WiLoR + depth, 시선 보정 뒤)
#   공개 데이터 HO-Cap subject_5 의 실제 오차 조각 24,457 개 (datasets/derived/hand_noise_bank.npz 학습용, open_eval/make_noise_bank.py) 에서
#   튀는 값에 덜 끌리는 σ (1.4826 x 중앙절대편차) 로 구했다. UTTER 에 맞춘 값이 아니다.
HAND_SIGMA_DEPTH = 0.0199            # m, 카메라가 보는 방향
HAND_SIGMA_LATERAL = 0.0071          # m, 그에 수직인 두 방향 (가로 7.5, 세로 6.7 mm 의 평균)
HAND_SIGMA_ROT_DEG = (10.5, 5.7, 5.2)   # 손 좌표축 [손가락 축 둘레 (비틀기), 손 옆 축 둘레 (꺾기), 손바닥 법선 둘레 (좌우)]


def unit(v):
    v = np.asarray(v, dtype=float)
    return v / np.linalg.norm(v)


def skew(r):
    x, y, z = r
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


def plane_basis(d):
    """단위벡터 d 에 수직인 두 단위벡터 (2, 3). d 가 조금 바뀌어도 급하게 바뀌지 않게 d 와 가장 덜 나란한 좌표축에서 만든다"""

    d = unit(d)
    a = np.eye(3)[int(np.argmin(np.abs(d)))]
    e1 = unit(a - (a @ d) * d)
    return np.stack([e1, np.cross(d, e1)])


def rotvec_between(a, b):
    """단위벡터 a 를 b 로 옮기는 가장 작은 회전의 회전벡터"""

    ax = np.cross(a, b)
    s, c = np.linalg.norm(ax), float(a @ b)
    if s < 1e-12:
        return np.zeros(3)
    return ax / s * np.arctan2(s, c)


def hand_precision(R_hand, view_dir, scale=1.0, sigma_depth=HAND_SIGMA_DEPTH, sigma_lateral=HAND_SIGMA_LATERAL, sigma_rot_deg=HAND_SIGMA_ROT_DEG, inflate=1.0):
    """
    사람 명령의 확실한 정도 Λ_h (6, 6)

    R_hand    손 좌표축 (base 좌표, 열 = [손가락 방향, 손 옆방향, 손바닥 법선])
    view_dir  조작자 카메라가 손을 보는 방향 (base 좌표). 이 방향의 위치 오차가 크다 (depth)
    scale     이동 배율 k (식 2). 손 위치 오차가 그만큼 커진다
    inflate   손이 가려졌거나 depth 가 비었을 때 σ 를 키우는 배수 (≥ 1)
    """

    d = unit(view_dir)
    Sp = (scale * inflate) ** 2 * (sigma_lateral ** 2 * (np.eye(3) - np.outer(d, d)) + sigma_depth ** 2 * np.outer(d, d))
    Sr = inflate ** 2 * R_hand @ np.diag(np.deg2rad(sigma_rot_deg) ** 2) @ R_hand.T
    L = np.zeros((6, 6))
    L[:3, :3], L[3:, 3:] = np.linalg.inv(Sp), np.linalg.inv(Sr)
    return L


@dataclass
class Constraint:
    A: np.ndarray        # (m, n)  명령 u 가 구속 오차를 바꾸는 양
    b: np.ndarray        # (m,)    이번에 줄일 오차 (-Kp e)
    W: np.ndarray        # (m, m)  확실한 정도
    C: np.ndarray        # (n, m)  구속 오차를 고치는 움직임. A C = I
    name: str = ""


def _place(A6, arm, n_arms):
    A = np.zeros((A6.shape[0], 6 * n_arms))
    A[:, 6 * arm:6 * arm + 6] = A6
    return A


def axis_constraint(p_tool, line_point, line_dir, axis_point, axis_dir, sigma_lateral, sigma_tilt, kp=1.0, sign_free=False, arm=0, n_arms=1, name="axis"):
    """
    툴에 붙어 움직이는 선 (점 line_point, 방향 line_dir) 을 고정된 축 (axis_point, axis_dir) 에 겹치게 하는 구속 4 개 — 표 3 의 pick / insert / screw

        옆으로 2:  선 위의 점을 축 위로            (축에 수직인 평면 안의 어긋남)
        기울기 2:  선의 방향을 축과 나란히
    남는 2 개 (축을 따라 이동, 축 둘레 회전) 는 사람이 맡는다.

    insert / screw   선 = 쥔 부품의 축 (line_point = 부품 끝),  축 = 받는 구멍의 축
    pick             선 = gripper 가 물체를 무는 선 (line_point = 무는 중심, line_dir = 두 손가락 사이를 지나는 축),  축 = 집을 부품의 축,  sign_free=True

    sigma_lateral (m), sigma_tilt (rad)   축을 읽은 값의 불확실도. 작을수록 구속이 세다
    sign_free   축의 방향 부호를 가리지 않는다 (원기둥은 어느 쪽 끝이 위인지 정해지지 않음)
    """

    p_tool, a, c = (np.asarray(x, dtype=float) for x in (p_tool, line_point, axis_point))
    d, z = unit(line_dir), unit(axis_dir)
    if sign_free and d @ z < 0:
        z = -z
    N = plane_basis(z)                       # 축에 수직인 평면
    M = plane_basis(d)                       # 선의 방향을 바꾸는 회전축들 (선에 수직)
    A_lat = np.hstack([N, -N @ skew(a - p_tool)])          # 점 a 의 이동 = v + ω x (a - p_tool)
    A_tilt = np.hstack([np.zeros((2, 3)), M])
    e_lat = N @ (a - c)
    b = np.concatenate([-kp * e_lat, kp * (M @ rotvec_between(d, z))])
    W = np.diag([1.0 / sigma_lateral ** 2] * 2 + [1.0 / sigma_tilt ** 2] * 2)
    # 고치는 움직임: 옆으로는 툴을 통째로 평행 이동, 기울기는 선 위의 점 a 를 중심으로 회전 (툴 원점은 skew(r) ω 만큼 따라 움직인다)
    C = np.vstack([np.hstack([N.T, skew(a - p_tool) @ M.T]), np.hstack([np.zeros((3, 2)), M.T])])
    return Constraint(_place(np.vstack([A_lat, A_tilt]), arm, n_arms), b, W, _place(C.T, arm, n_arms).T, name)


def rigid_pair_constraint(p_a, R_a, p_b, R_b, p_rel, R_rel, sigma_pos, sigma_rot, kp=1.0, name="pair"):
    """
    두 gripper 사이의 상대 자세를 잡은 순간의 값 (p_rel, R_rel: a 좌표에서 본 b) 으로 유지하는 구속 6 개 — 표 3 의 reposition / flip
    명령은 [a 팔 6 ; b 팔 6]. 두 손 묶음 전체의 움직임 6 개는 사람이 맡는다.
    """

    from piper_kin import rotvec_from_matrix

    r = np.asarray(p_b, dtype=float) - np.asarray(p_a, dtype=float)
    e_p = r - R_a @ p_rel
    e_r = rotvec_from_matrix(R_b @ (R_a @ R_rel).T)
    I, O = np.eye(3), np.zeros((3, 3))
    A = np.vstack([np.hstack([-I, skew(r), I, O]),          # v_b - (v_a + ω_a x r)
                   np.hstack([O, -I, O, I])])               # ω_b - ω_a
    W = np.diag([1.0 / sigma_pos ** 2] * 3 + [1.0 / sigma_rot ** 2] * 3)
    C = A.T @ np.linalg.inv(A @ A.T)                        # 어긋남은 두 팔이 나눠서 고친다
    return Constraint(A, -kp * np.concatenate([e_p, e_r]), W, C, name)


def stack(cons, n):
    """구속 여러 개 → (A, b, W, C). 없으면 빈 것"""

    cons = [c for c in cons if c is not None]
    if not cons:
        return np.zeros((0, n)), np.zeros(0), np.zeros((0, 0)), np.zeros((n, 0))
    m = sum(len(c.b) for c in cons)
    W, i = np.zeros((m, m)), 0
    for c in cons:
        k = len(c.b)
        W[i:i + k, i:i + k] = c.W
        i += k
    A, C = np.vstack([c.A for c in cons]), np.hstack([c.C for c in cons])
    AC = A @ C
    if not np.allclose(AC, np.eye(m), atol=1e-9):           # 같은 팔에 구속이 겹쳐 걸린 경우
        C = C @ np.linalg.inv(AC)
    return A, np.concatenate([c.b for c in cons]), W, C


def assist_gain(step_belief, visible=1.0):
    """보조 세기 β = 단계 판단의 믿음 x 부품이 보이는 비율 (식 6)"""

    return float(np.clip(step_belief, 0.0, 1.0) * np.clip(visible, 0.0, 1.0))


def _split_terms(u_h, L_h, A, C):
    """split 방식의 재료: 구속 성분에서 사람 명령이 확실한 정도 Λ_y, 그 성분의 사람 명령 y_h, 사람이 맡는 방향만 남기는 P_f = I - C A"""

    L_y = np.linalg.inv(A @ np.linalg.solve(L_h, A.T))
    return L_y, A @ u_h, np.eye(len(u_h)) - C @ A


def fuse(u_h, L_h, cons=(), beta=1.0, mode="split"):
    """
    사람 명령과 구속을 합친다.  u_h (n,), L_h (n, n) = Λ_h, cons: Constraint 목록, mode: "split" (기본) | "joint" (문서의 식 5 그대로)
    돌려주는 것: u* (n,), info (구속 오차가 줄어든 정도 등)
    """

    u_h = np.asarray(u_h, dtype=float)
    A, b, W, C = stack(cons, len(u_h))
    if beta <= 0.0 or len(b) == 0:
        return u_h.copy(), dict(beta=beta, moved=np.zeros_like(u_h), residual_before=A @ u_h - b, residual_after=A @ u_h - b)
    if mode == "joint":
        u = np.linalg.solve(L_h + beta * A.T @ W @ A, L_h @ u_h + beta * A.T @ W @ b)
    else:
        L_y, y_h, _ = _split_terms(u_h, L_h, A, C)
        y = np.linalg.solve(L_y + beta * W, L_y @ y_h + beta * W @ b)
        u = u_h + C @ (y - y_h)
    return u, dict(beta=beta, moved=u - u_h, residual_before=A @ u_h - b, residual_after=A @ u - b)


def _sqrt(M):
    """M = S^T S 인 S (M 은 대칭, 양의 준정부호)"""

    w, V = np.linalg.eigh((M + M.T) / 2)
    return (V * np.sqrt(np.maximum(w, 0.0))).T


def fuse_ik(J, q, u_h, L_h, cons=(), beta=1.0, q_min=None, q_max=None, dq_max=None, damping=1e-3, q_rest=None, w_rest=None, mode="split"):
    """
    식 (7): 융합과 역기구학을 관절 공간에서 한 번에 푼다 (상자 구속이 있는 선형 최소제곱)

        min  ||J dq - u_h||^2_Λh + β ||A J dq - b||^2_W + λ^2 ||dq||^2 + ||q + dq - q_r||^2_Wr
        조건  q_min ≤ q + dq ≤ q_max,   |dq| ≤ dq_max
    mode "split" 에서는 사람 항을 둘로 나눈다 (한계가 없으면 fuse 의 split 과 같은 답):
        ||A J dq - A u_h||^2_Λy  (구속 성분)  +  ||P_f (J dq - u_h)||^2_Λh  (사람이 맡는 방향, P_f = I - C A)

    J (n, m)   명령 n 개 (팔마다 6) 에 대한 Jacobian, base 좌표. 양팔이면 두 팔의 것을 대각으로 놓은 (12, 12)
    dq_max     이번 주기에 관절이 움직일 수 있는 양 (속도 한계 x 주기)
    돌려주는 것: dq (m,), info
        u_star     한계가 없을 때의 융합 명령 (식 5)
        u_out      실제로 나가는 명령 J dq
        shortfall  u_star - u_out: 한계 때문에 못 낸 양 (조작자 화면에 보여 줄 것)
        at_limit   한계에 닿은 관절
    """

    q, u_h = np.asarray(q, dtype=float), np.asarray(u_h, dtype=float)
    m = len(q)
    A, b, W, C = stack(cons, len(u_h))
    on = beta > 0.0 and len(b) > 0
    S_h = _sqrt(L_h)
    if on and mode != "joint":
        L_y, y_h, P_f = _split_terms(u_h, L_h, A, C)
        S_y = _sqrt(L_y)
        rows, rhs = [S_y @ A @ J, S_h @ P_f @ J, damping * np.eye(m)], [S_y @ y_h, S_h @ P_f @ u_h, np.zeros(m)]
    else:
        rows, rhs = [S_h @ J, damping * np.eye(m)], [S_h @ u_h, np.zeros(m)]
    if on:
        S = np.sqrt(beta) * _sqrt(W)
        rows.append(S @ A @ J); rhs.append(S @ b)
    if q_rest is not None:
        S = np.diag(np.sqrt(np.broadcast_to(np.asarray(w_rest, dtype=float), (m,))))
        rows.append(S); rhs.append(S @ (np.asarray(q_rest, dtype=float) - q))
    lo, hi = np.full(m, -np.inf), np.full(m, np.inf)
    if q_min is not None:
        lo, hi = np.maximum(lo, np.asarray(q_min) - q), np.minimum(hi, np.asarray(q_max) - q)
    if dq_max is not None:
        lo, hi = np.maximum(lo, -np.asarray(dq_max, dtype=float)), np.minimum(hi, np.asarray(dq_max, dtype=float))
    lo, hi = np.minimum(lo, 0.0), np.maximum(hi, 0.0)        # 이미 한계 밖이면 더 나가지 않고 제자리 (dq = 0) 는 항상 허용
    res = lsq_linear(np.vstack(rows), np.concatenate(rhs), bounds=(lo, hi), method="bvls")
    dq = res.x
    u_star, _ = fuse(u_h, L_h, cons, beta, mode)
    u_out = J @ dq
    return dq, dict(u_star=u_star, u_out=u_out, shortfall=u_star - u_out, at_limit=(res.active_mask != 0), beta=beta,
                    residual_after=A @ u_out - b if len(b) else np.zeros(0))
