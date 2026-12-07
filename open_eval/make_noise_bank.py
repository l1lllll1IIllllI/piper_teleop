"""
실제 손 추정 오차를 학습용 "잡음 조각" 으로 만든다 — eval_hand_axes.py 의 결과 (HO-Cap) 에서

왜: 비전 교시 모델을 학습할 때 사람 명령에 넣는 잡음을 Gaussian 으로 지어내지 않고, 손 추정 (WiLoR + depth) 이 실제로 틀린 값을 쓴다.
    시점에 따른 치우침, 가려질 때 튀는 것, 손을 못 찾는 프레임이 시간 순서 그대로 들어간다.

조각 하나 = 한 손 · 한 카메라의 연속 1 초 (10 Hz, 10 step)
    pos    (10, 3) m    손바닥 위치 오차. 축 순서는 [카메라 깊이, 가로, 세로] → 로봇의 [앞뒤, 좌우, 위아래] 에 더한다
    rot    (10, 3) rad  손 방향 오차 (시선 보정 뒤), 손 좌표축 성분 [비틀기, 꺾기, 좌우]
    valid  (10,)        그 프레임에서 손을 찾았는가
교시는 추종을 시작한 시점 대비 이동을 쓰므로, 같은 손 · 같은 카메라의 최대 5 초 전 한 시점의 오차를 빼서 "시작 뒤로 생긴 오차" 로 만든다.

실행:  ~/teleop_env/bin/python -I open_eval/make_noise_bank.py
"""

import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
SRC = os.path.join(HERE, "results/hocap_subject5_hand_axes.npz")
OUT = os.path.join(REPO, "datasets/derived/hand_noise_bank.npz")
HIST, STRIDE = 10, 3                 # 30 Hz 기록에서 3 프레임마다 → 10 Hz
ANCHOR_MAX = 150                     # 기준 시점은 최대 5 초 전
ANCHORS_PER_WINDOW = 2
VAL_SEQ = "20231027_113535"          # 이 sequence 의 조각은 검증에만 쓴다


def main():
    d = np.load(SRC)
    rng = np.random.default_rng(0)
    ok = (d["found"] == 1) & np.isfinite(d["dp"]).all(axis=1) & np.isfinite(d["ec"]).all(axis=1)
    pos_all = d["dp"][:, [2, 0, 1]].astype(np.float32)
    rot_all = np.radians(d["ec"]).astype(np.float32)

    P, R, V, IS_VAL = [], [], [], []
    for seq in np.unique(d["seq"]):
        for cam in np.unique(d["cam"]):
            for side in (0, 1):
                m = np.where((d["seq"] == seq) & (d["cam"] == cam) & (d["side"] == side))[0]
                if len(m) < HIST * STRIDE + 10:
                    continue
                row = {int(f): i for f, i in zip(d["frame"][m], m)}
                for f0 in sorted(row):
                    fr = [f0 + STRIDE * j for j in range(HIST)]
                    if any(f not in row for f in fr):
                        continue
                    idx = np.array([row[f] for f in fr])
                    if not ok[idx[-1]]:
                        continue                               # 지금 시점은 손을 찾은 조각만 (지난 시점의 빠짐은 그대로 둠)
                    cand = [row[f] for f in range(f0 - ANCHOR_MAX, f0 - STRIDE + 1) if f in row and ok[row[f]]]
                    if not cand:
                        continue
                    for a in rng.choice(cand, size=min(ANCHORS_PER_WINDOW, len(cand)), replace=False):
                        v = ok[idx]
                        P.append(np.where(v[:, None], pos_all[idx] - pos_all[a], 0.0))
                        R.append(np.where(v[:, None], rot_all[idx] - rot_all[a], 0.0))
                        V.append(v.astype(np.float32))
                        IS_VAL.append(seq == VAL_SEQ)

    P, R, V, IS_VAL = np.array(P, np.float32), np.array(R, np.float32), np.array(V, np.float32), np.array(IS_VAL)
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    np.savez(OUT, pos=P, rot=R, valid=V, is_val=IS_VAL)
    now_p, now_r = np.linalg.norm(P[:, -1], axis=1) * 1000, np.degrees(np.linalg.norm(R[:, -1], axis=1))
    print(f"조각 {len(P)} 개 (학습용 {int((~IS_VAL).sum())}, 검증용 {int(IS_VAL.sum())}) → {OUT}")
    print(f"지금 시점의 오차 크기: 위치 중앙값 {np.median(now_p):.1f} mm, 평균 {now_p.mean():.1f}, 90 % 값 {np.percentile(now_p, 90):.1f} | "
          f"방향 중앙값 {np.median(now_r):.1f} deg, 평균 {now_r.mean():.1f}, 90 % 값 {np.percentile(now_r, 90):.1f}")
    print(f"지난 1 초 안에서 손을 못 찾은 step 비율 {(1 - V.mean()) * 100:.1f} %")


if __name__ == "__main__":
    sys.exit(main())
