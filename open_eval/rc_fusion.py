"""
Residual Copilot 환경 (Sha et al., arXiv 2603.17016, https://github.com/shuosha/Residual_Copilot) 에 우리 명령 융합을 copilot 으로 넣는 계산

그 환경의 구조
    조작자 (pilot)   손끝 목표 자세 base = [위치 3, quaternion wxyz 4, gripper 1]
    copilot          residual 7 = [위치 3, 회전벡터 3, gripper 1], 각각 문턱값 (3 cm, 0.5 rad, 0.1) 을 곱해 base 에 더한다 (위치는 더하고, 회전은 왼쪽에 곱함)
    copilot 이 보는 것  손끝 자세, 받는 부품의 끝 위치, 쥘 부품의 위치 (둘 다 2 mm 잡음), 조작자의 base. 부품의 방향은 보지 않는다

여기서 하는 일 (assist.py 와 같은 식, 팔 · 카메라에 묶인 부분만 뺀 것)
    구속 후보   쥔 부품이 있으면  쥔 부품의 축 ↔ 받는 부품의 축,   없으면  손끝 축 ↔ 쥘 부품의 축
    확률        p = π L1 / (π L1 + (1 - π) L0)   (assist.constraint_probability)
    융합        u = p · fuse(0, Λ_h, 구속)   — 조작자 목표 자세에서 구속 오차를 재고, 그 자세를 얼마나 고칠지를 낸다. 기억이 없다

그 환경에 맞춰 둔 가정 (그 논문의 copilot 과 같은 정보만 쓰도록)
    - 받는 부품의 축과 쥘 부품의 축은 수직이다 (환경이 부품을 세운 채 yaw 만 바꿔 놓는다. 그 논문의 보상도 손끝이 수직인 것을 전제로 벌점을 준다)
    - 쥔 부품의 축은 손끝 축 (손끝 좌표의 z) 과 나란하고, 관측한 부품 위치를 지난다
    - 단계 판단이 없다 → 사전 확률 π = 0.5
    - 조작자 명령의 불확실도는 그 조작자의 teleop 자료에서 구한다 (pilot_sigma). 카메라로 손을 보는 것이 아니므로 방향에 따른 차이는 두지 않는다
"""

import os
import sys
from dataclasses import dataclass, field

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import fusion                                   # noqa: E402
from assist import constraint_probability       # noqa: E402

DOWN = np.array([0.0, 0.0, -1.0])
TOOL_AXIS = np.array([0.0, 0.0, 1.0])           # 손끝 좌표에서 gripper 가 향하는 쪽 (그 환경의 기울기 벌점이 이 축을 아래와 비교한다)
POS_THRESHOLD, ROT_THRESHOLD = 0.03, 0.5        # residual 1 이 뜻하는 크기 (xarm_env_cfg.CtrlCfg)


def quat_to_matrix(q):
    """quaternion (w, x, y, z) → 회전행렬"""

    w, x, y, z = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


@dataclass
class Params:
    sigma_h_pos: float = 0.01                   # 조작자 명령의 위치 불확실도 (m). pilot_sigma 로 바꿔 넣는다
    sigma_h_rot: float = np.deg2rad(5.0)        # 방향 (rad)
    sigma_obs: float = 0.002                    # 부품 위치 관측의 잡음 (m): 환경 설정값 (DomainRandCfg.fixed_asset_pos / held_asset_pos)
    sigma_axis: float = np.deg2rad(1.0)         # 축 방향 (수직) 을 믿는 정도 (rad)
    prior: float = 0.5                          # 단계 믿음 (없음)
    sigma0: tuple = (0.14, 0.14, 0.755, 0.755)  # "겨누고 있지 않다" 의 분포: 옆 = 작업 공간 한 변 0.5 m 의 고른 분포, 방향 = 아무 쪽이나 (assist.SIGMA0_TILT)
    close_gripper: float = 0.5                  # gripper 명령이 이 이상이면 닫은 것 (과제마다 다름: cfg_task.close_gripper)
    reach: float = 0.03                         # 닫힌 gripper 의 손끝에서 부품까지가 이 안이면 쥐고 있다 (m)
    mode: str = "split"
    fb_tau: float = 1.0                         # [되먹임] 실제 오차를 명령에 더해 가는 시간 (s). 로봇이 명령을 따라오는 시간 (admittance + 환경의 residual 평활, 약 0.3 ~ 0.5 s) 보다 길게
    dt: float = 1.0 / 15.0                      # copilot 주기 (s): 환경의 물리 주기 1/120 s x decimation 8
    info: dict = field(default_factory=dict)


def residual(base_pos, base_quat, base_grip, tip_pos, tip_quat, held_pos, fixed_pos, P, integ=None):
    """
    한 환경의 한 step. 입력은 모두 그 환경의 좌표 (env 원점 기준, m / wxyz).
        base_*     조작자의 목표 (손끝 위치, 방향, gripper)
        tip_*      지금 손끝 자세 (측정)
        held_pos   쥘 / 쥔 부품의 위치 관측,  fixed_pos  받는 부품의 끝 위치 관측
        integ      [되먹임] 그 환경의 적분값 (7,) = [쌓인 움직임 6, 지금 쓰는 구속의 종류] — 넘기면 이 함수가 갱신한다. None 이면 되먹임 없음 (기억 없는 융합만)
    돌려주는 것: residual (7,) — 환경에 그대로 넣는 값 ([-1, 1] 로 자름), info (구속 이름, 확률, 고친 양)

    되먹임 (integ 를 넘겼을 때)
        위의 융합은 "조작자의 목표 자세" 를 고친다. 로봇이 그 자세에 정확히 가면 충분하지만, 이 환경의 로봇은 힘에 따라 물러나므로 (admittance)
        부품이 닿아 있는 동안 명령과 실제가 15 mm 안팎 벌어진다 → 명령을 축에 맞춰도 실제 부품은 축에서 벗어난 채 남는다 (2026-12-06 확인: 옆 10.6 mm).
        그래서 같은 구속을 "실제 자세" 에서 한 번 더 재고, 남아 있는 오차를 고치는 움직임을 조금씩 더해 간다 (적분, 시간 fb_tau).
        더해 가는 양은 copilot 이 낼 수 있는 범위 (3 cm, 0.5 rad) 를 넘지 않게 자른다 → 부품이 걸려 못 움직여도 명령이 끝없이 밀려나지 않는다.
        구속이 맞을 확률 p 가 낮으면 쌓인 것을 버리고, 구속의 종류가 바뀌면 (집기 ↔ 쥔 부품) 비우고 다시 쌓는다.
    """

    p_h, R_h = np.asarray(base_pos, dtype=float), quat_to_matrix(base_quat)
    tip_pos, held_pos, fixed_pos = (np.asarray(x, dtype=float) for x in (tip_pos, held_pos, fixed_pos))
    R_t = quat_to_matrix(tip_quat)
    L_h = np.diag([1.0 / P.sigma_h_pos ** 2] * 3 + [1.0 / P.sigma_h_rot ** 2] * 3)
    d = R_h @ TOOL_AXIS

    holding = base_grip >= P.close_gripper and np.linalg.norm(held_pos - tip_pos) < P.reach
    if holding:
        a = p_h + R_h @ (R_t.T @ (held_pos - tip_pos))          # 조작자 목표 자세에서의 쥔 부품 위치 (부품은 손끝에 붙어 움직인다고 봄)
        c = fusion.axis_constraint(p_h, a, d, fixed_pos, DOWN, np.hypot(P.sigma_obs, P.sigma_obs), P.sigma_axis)
        name = "held -> fixed"
    else:
        c = fusion.axis_constraint(p_h, p_h, d, held_pos, DOWN, P.sigma_obs, P.sigma_axis, sign_free=True)
        name = "tool -> held"

    p, dist = constraint_probability(P.prior, np.zeros(6), L_h, c, P.sigma0)
    u, _ = fusion.fuse(np.zeros(6), L_h, [c], 1.0, P.mode)
    u = p * u
    if integ is not None:
        d_t = R_t @ TOOL_AXIS
        if holding:
            c_act = fusion.axis_constraint(tip_pos, held_pos, d_t, fixed_pos, DOWN, np.hypot(P.sigma_obs, P.sigma_obs), P.sigma_axis)
        else:
            c_act = fusion.axis_constraint(tip_pos, tip_pos, d_t, held_pos, DOWN, P.sigma_obs, P.sigma_axis, sign_free=True)
        w = c_act.C @ c_act.b                                     # 실제 자세에 남은 구속 오차를 없애는 움직임 [이동 ; 회전]
        kind = 1.0 if holding else -1.0
        if integ[6] != kind:                                      # 다른 구속에서 쌓은 것은 쓰지 않는다
            integ[:6], integ[6] = 0.0, kind
        integ[:6] = p * (integ[:6] + (P.dt / P.fb_tau) * w)       # p 가 1 이면 쌓고, 낮으면 버린다
        integ[:3] = np.clip(integ[:3], -POS_THRESHOLD, POS_THRESHOLD)
        integ[3:6] = np.clip(integ[3:6], -ROT_THRESHOLD, ROT_THRESHOLD)
        u = u + integ[:6]
    out = np.zeros(7)
    out[:3] = np.clip(u[:3] / POS_THRESHOLD, -1.0, 1.0)
    out[3:6] = np.clip(u[3:] / ROT_THRESHOLD, -1.0, 1.0)
    return out, dict(name=name, p=p, dist=dist, moved_mm=float(np.linalg.norm(u[:3]) * 1e3), moved_deg=float(np.degrees(np.linalg.norm(u[3:]))))


def pilot_sigma(data, close_gripper, near=POS_THRESHOLD):
    """
    조작자 명령의 불확실도를 그 조작자의 teleop 자료에서 구한다 → (위치 m, 방향 rad), 성분 하나의 크기.
    gripper 를 닫고 받는 부품의 축 가까이 (near 안, 기본 = copilot 이 고칠 수 있는 3 cm) 에서 일하는 동안,
    조작자가 낸 손끝 목표가 축에서 옆으로 벗어나 있던 양과 수직에서 기울어 있던 양의 rms 이다.
    data: {episode: {"obs.fingertip_pos", "obs.fingertip_pos_rel_fixed", "obs.gripper", "action.fingertip_pos", "action.fingertip_quat"}}
          (residual_copilot_data 의 teleop/*_train_data.npy. 너트 조이기는 episode 10 개, 표본 1,512 개에서 9.5 mm, 2.2 deg 가 나온다)
    """

    lat, tilt = [], []
    for ep in data.values():
        rel = np.asarray(ep["obs.fingertip_pos_rel_fixed"], dtype=float)
        fixed = np.asarray(ep["obs.fingertip_pos"], dtype=float) - rel
        m = (np.asarray(ep["obs.gripper"])[:, 0] >= close_gripper) & (np.linalg.norm(rel[:, :2], axis=1) < near)
        lat.append((np.asarray(ep["action.fingertip_pos"], dtype=float) - fixed)[m, :2])
        z = np.array([quat_to_matrix(q) @ TOOL_AXIS for q in np.asarray(ep["action.fingertip_quat"])[m]]).reshape(-1, 3)
        tilt.append(np.arccos(np.clip(z @ DOWN, -1.0, 1.0)))
    lat, tilt = np.concatenate(lat), np.concatenate(tilt)
    if len(lat) < 50:
        raise ValueError(f"축 가까이에서 일한 표본이 너무 적다 ({len(lat)})")
    return float(np.sqrt((lat ** 2).sum(axis=1).mean() / 2.0)), float(np.sqrt((tilt ** 2).mean() / 2.0))
