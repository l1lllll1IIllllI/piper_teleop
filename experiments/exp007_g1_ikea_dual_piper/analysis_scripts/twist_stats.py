"""공개 G1 데이터 조이기 구간에서 시연 생성용 분포 추출: 잡기당 회전각, 잡은 시간, 놓은(되감기) 시간, 되감기 각.
그립 판정 = g1_data.grip_closed_mask + 되감기(+20°/s) 보정 (replay.Retarget 과 같음). 손목 회전 = 관절 FK 수직축 성분.
출력 results/exp007/g1_twist_stats_v1.json (분포 표본 + 요약). 블록 전체 사용 (분포 추정용, 정책 평가와 무관).
"""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..")))
from casil.teleop_sim.g1_data import G1Blocks, G1FK  # noqa: E402
from casil.teleop_sim.replay import FPS, Retarget  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--out", required=True)
ap.add_argument("--n_blocks", type=int, default=600)
a = ap.parse_args()
D, fk = G1Blocks(), G1FK()
rng = np.random.default_rng(0)
cycles = []
for i in rng.choice(len(D), min(a.n_blocks, len(D)), replace=False):
    b = D.get(int(i))
    rt = Retarget(b, fk)
    c = rt.closed["R"] & (b["phase"] == 1)
    y = rt.yaw["R"]
    k = np.flatnonzero(b["phase"] == 1)
    if len(k) < 30:
        continue
    s0, e0 = k[0], k[-1] + 1
    # 닫힘 구간 → 다음 닫힘 시작까지를 한 사이클
    starts = [t for t in range(s0 + 1, e0) if c[t] and not c[t - 1]]
    for j in range(len(starts) - 1):
        t0, t2 = starts[j], starts[j + 1]
        t1 = t0 + int(np.argmax(~c[t0:t2])) if np.any(~c[t0:t2]) else t2
        rot = np.degrees(y[t1 - 1] - y[t0])
        back = np.degrees(np.max(y[t1:t2]) - y[t1 - 1]) if t2 > t1 else 0.0
        cycles.append(dict(rot_deg=float(rot), back_deg=float(back), t_closed=(t1 - t0) / FPS, t_open=(t2 - t1) / FPS))
C = {k: np.array([c[k] for c in cycles]) for k in cycles[0]}
valid = (C["rot_deg"] < -10) & (C["t_closed"] > 0.2) & (C["t_open"] > 0.1) & (C["t_closed"] < 6) & (C["t_open"] < 6)
summ = {k: dict(p10=float(np.percentile(v[valid], 10)), median=float(np.median(v[valid])), p90=float(np.percentile(v[valid], 90))) for k, v in C.items()}
print("cycles", len(cycles), "valid", int(valid.sum()))
print(json.dumps(summ, ensure_ascii=False, indent=1))
os.makedirs(os.path.dirname(a.out), exist_ok=True)
json.dump(dict(summary=summ, n_cycles=int(valid.sum()), filter="rot<-10°, 0.2<t_closed<6 s, 0.1<t_open<6 s",
               samples={k: v[valid].round(3).tolist() for k, v in C.items()}, source=D.meta["source"], revision=D.meta["revision"]),
          open(a.out, "w", encoding="utf-8"), ensure_ascii=False)
