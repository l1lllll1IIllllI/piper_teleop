"""두 사람 궤적 묶음을 같은 기준으로 비교 (exp007, 2026-11-17): 멈춤 전 마지막 50 mm 의 평균·최고 속도, 멈춘 뒤 0.4 s 떨림.
ReplayOperator 가 실제로 쓰는 부분 (끝점에서 시작 거리 D 안, D ≈ 30–60 mm) 에 맞춘 지표.
    python compare_reach_sets.py results/exp007/human_reaches_teleop_v1.npz results/exp007/human_reaches_ikea_asm_v1.npz
"""
import json
import sys

import numpy as np

FPS, HOLD = 30.0, 12


def stats(path):
    z = np.load(path, allow_pickle=True)
    T, M = list(z["trajs"]), json.loads(str(z["meta"]))
    out = []
    for tr, m in zip(T, M):
        tr = np.asarray(tr, float); i = m["i_stop"]
        r = np.linalg.norm(tr[:i + 1], axis=1)
        idx = np.flatnonzero(r >= 0.05); i0 = int(idx[-1]) if len(idx) else 0
        v = np.linalg.norm(np.diff(tr[i0:i + 1], axis=0), axis=1) * FPS
        jit = np.sqrt(np.mean(np.sum(tr[i:i + HOLD] ** 2, 1)))
        if len(v):
            out.append((1000 * v.mean(), 1000 * v.max(), 1000 * jit))
    return np.array(out)


res = {}
for p in sys.argv[1:]:
    S = stats(p)
    q = lambda c: np.percentile(S[:, c], [10, 50, 90]).round(1).tolist()
    res[p.split("/")[-1]] = dict(n=len(S), last50_mean_mm_s=q(0), last50_peak_mm_s=q(1), jitter_hold_mm=q(2))
print(json.dumps(res, ensure_ascii=False, indent=1))
