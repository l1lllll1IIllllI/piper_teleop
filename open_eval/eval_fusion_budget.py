"""
명령 융합 (fusion.py) 의 득실 계산 — 공개 데이터에서 잰 실제 오차 두 가지를 식에 넣어 본다

무엇을 하나
    조이기처럼 "손끝의 선이 축 위에 있어야 하는" 순간을 생각한다. 참 명령은 구속을 지킨다 (구속 성분 = 0).
      사람 명령의 오차   HO-Cap subject_5 에서 WiLoR + depth 가 실제로 틀린 값 (datasets/derived/hand_noise_bank.npz 의 검증용 조각. 추종 시작 대비 오차)
      축 읽기의 오차     HO-Cap subject_4 에서 원기둥 맞춤이 실제로 틀린 값 (open_eval/results/hocap_subject4_part_axis.npz. 옆에서 본 경우, 반지름을 아는 경우)
    둘을 fusion.fuse 에 넣어, 보조 없음 / split / joint (문서 식 5 그대로) 의 명령 오차를 비교한다.
    축 읽기 오차를 0.5 배, 0.25 배, 0.1 배로 줄였을 때도 같이 계산한다 → 부품 읽기가 얼마나 정확해야 보조가 득이 되는지.

정직하게 적어 두는 것
    - 이것은 조립 성공률이 아니라, 잰 오차 분포에서 계산한 "한 순간의 명령 오차" 다. 접촉, 폐루프, 사람의 보정은 들어 있지 않다.
    - 손 오차와 축 오차는 서로 다른 영상에서 왔고 서로 무관하다고 보고 따로 뽑았다 (실제로는 손이 부품을 가리면 둘이 함께 나빠질 수 있다).
    - 구속의 σ (W) 는 뽑는 물체가 아닌 다른 두 물체의 오차에서 구했다 (물체 3 개를 돌아가며). 손의 σ 는 fusion.py 의 상수 (학습용 조각에서 구한 것).
    - 배치는 가정이다: 축은 수직, 조작자 카메라가 보는 방향은 수평 (--view-tilt 로 바꿈), 손의 비틀기 축은 조이는 축과 나란 (--hand-axis 로 바꿈), 구속점은 툴 원점.
    - 공개 G1 UTTER 시연을 재생해 보려 했으나 쓰지 못했다: 조이기 구간에서 손의 움직임을 고정 축 둘레의 회전으로 맞추면 3 ~ 6 mm 가 남는다
      (관절각 + G1 모델로 계산, 왼손 기준 상대 움직임으로 봐도 같음). 시험하려는 축 오차 (6 mm) 와 같은 크기라 기준으로 삼을 수 없다.

실행:  ~/teleop_env/bin/python -I open_eval/eval_fusion_budget.py
"""

import argparse
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, REPO)

import fusion as F          # noqa: E402
from piper_kin import matrix_from_rotvec   # noqa: E402

RAYLEIGH = np.sqrt(2 * np.log(2))          # 두 축이 같은 σ 인 2 차원 오차의 크기: 중앙값 = 1.1774 σ


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--noise", default=os.path.join(REPO, "datasets/derived/hand_noise_bank.npz"))
    ap.add_argument("--axis", default=os.path.join(HERE, "results/hocap_subject4_part_axis.npz"))
    ap.add_argument("--n", type=int, default=20000, help="조건마다 뽑는 수")
    ap.add_argument("--view-tilt", type=float, default=0.0, help="조작자 카메라가 보는 방향이 수평에서 축 쪽으로 기운 각 (deg). 0 이면 축과 수직")
    ap.add_argument("--hand-axis", default="twist", choices=["twist", "flex"], help="조이는 축과 나란한 손 축. twist = 손가락 축 (손목 비틀기로 돌림)")
    ap.add_argument("--beta", type=float, default=1.0)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)

    nb = np.load(a.noise)
    m = nb["is_val"] & (nb["valid"][:, -1] > 0)
    hp, hr = nb["pos"][m][:, -1].astype(float), nb["rot"][m][:, -1].astype(float)      # [깊이, 가로, 세로] m,  [비틀기, 꺾기, 좌우] rad
    ax = np.load(a.axis)
    side = (ax["along"] < 0.7) & np.isfinite(ax["ang_known"]) & np.isfinite(ax["lat_known"])
    groups = {"손이 닿지 않은 부품": side & (ax["hand"] < 0.02), "손이 쥔 부품": side & (ax["hand"] >= 0.10)}
    objs = np.unique(ax["obj"])

    z = np.array([0.0, 0.0, 1.0])
    t = np.radians(a.view_tilt)
    view = np.array([np.cos(t), 0.0, np.sin(t)])
    cam_x, cam_y = np.array([0.0, 1.0, 0.0]), np.cross(view, [0.0, 1.0, 0.0])           # 카메라의 가로, 세로를 base 로
    if a.hand_axis == "twist":
        R_hand = np.column_stack([z, [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])                 # 손가락 축이 조이는 축
    else:
        R_hand = np.column_stack([[1.0, 0.0, 0.0], z, [-0.0, -1.0, 0.0]])               # 손 옆 축이 조이는 축
    L_h = F.hand_precision(R_hand, view)
    N, M = F.plane_basis(z), F.plane_basis(z)

    print(f"손 오차 조각 {len(hp):,} 개 (검증용).  축 오차 표본: " + ", ".join(f"{k} {int(v.sum()):,} 개" for k, v in groups.items()))
    print(f"배치: 축은 수직, 카메라가 보는 방향은 수평에서 {a.view_tilt:.0f} deg, 조이는 축과 나란한 손 축 = {a.hand_axis}, β = {a.beta}")
    print("표의 값: 명령 오차의 중앙값 (90 % 값).  옆 = 축에서 옆으로 벗어난 거리 (mm), 기울기 = 축과 어긋난 각 (deg) — 보조가 맡는 방향")
    print("         축 방향 (mm), 축 둘레 (deg) — 사람이 맡는 방향. 참 축 기준으로 잰 값이라, 축의 기울기를 잘못 읽으면 옆 보정의 일부가 축 방향으로 들어간다")

    def stat(x):
        return f"{np.median(x):5.1f} ({np.percentile(x, 90):5.1f})"

    out = {}
    for gname, gmask in groups.items():
        print(f"\n== {gname}")
        for scale in (1.0, 0.5, 0.25, 0.1):
            E = {k: [] for k in ("none", "split", "joint")}
            sig = []
            for o in objs:
                tr, te = gmask & (ax["obj"] != o), np.flatnonzero(gmask & (ax["obj"] == o))
                if tr.sum() < 50 or len(te) < 50:
                    continue
                s_lat = scale * np.median(ax["lat_known"][tr]) / RAYLEIGH
                s_tilt = scale * np.radians(np.median(ax["ang_known"][tr])) / RAYLEIGH
                sig.append((s_lat * 1000, np.degrees(s_tilt)))
                for _ in range(a.n // len(objs)):
                    i, j = rng.integers(len(hp)), te[rng.integers(len(te))]
                    u_h = np.concatenate([hp[i, 0] * view + hp[i, 1] * cam_x + hp[i, 2] * cam_y, R_hand @ hr[i]])
                    p1, p2 = rng.uniform(0, 2 * np.pi, 2)
                    off = scale * ax["lat_known"][j] * (np.cos(p1) * N[0] + np.sin(p1) * N[1])
                    tilt = scale * np.radians(ax["ang_known"][j]) * (np.cos(p2) * N[0] + np.sin(p2) * N[1])
                    con = F.axis_constraint(np.zeros(3), np.zeros(3), z, off, matrix_from_rotvec(tilt) @ z, s_lat, s_tilt)
                    for k, u in (("none", u_h), ("split", F.fuse(u_h, L_h, [con], a.beta, "split")[0]), ("joint", F.fuse(u_h, L_h, [con], a.beta, "joint")[0])):
                        E[k].append((np.linalg.norm(N @ u[:3]) * 1000, np.degrees(np.linalg.norm(M @ u[3:])), abs(u[:3] @ z) * 1000, np.degrees(abs(u[3:] @ z))))
            E = {k: np.array(v) for k, v in E.items()}
            sig = np.mean(sig, axis=0)
            tag = "잰 그대로" if scale == 1.0 else f"{scale:g} 배로 줄이면"
            raw_lat, raw_ang = np.median(ax["lat_known"][gmask]) * 1000 * scale, np.median(ax["ang_known"][gmask]) * scale
            print(f"  축 읽기 오차 {tag}: 중앙값 옆 {raw_lat:.1f} mm, 방향 {raw_ang:.1f} deg  (구속의 σ: {sig[0]:.1f} mm, {sig[1]:.1f} deg)")
            print(f"    {'':22s}{'옆 mm':>16s}{'기울기 deg':>17s}{'축 방향 mm':>17s}{'축 둘레 deg':>17s}")
            for k, nm in (("none", "보조 없음"), ("split", "split (기본)"), ("joint", "joint (식 5 그대로)")):
                pad = 22 - sum(2 if ord(c) > 0x1100 else 1 for c in nm)
                print(f"    {nm}{' ' * pad}" + "".join(f"{stat(E[k][:, c]):>18s}" for c in range(4)))
            out[(gname, scale)] = {k: np.median(v, axis=0) for k, v in E.items()}
    return out


if __name__ == "__main__":
    main()
