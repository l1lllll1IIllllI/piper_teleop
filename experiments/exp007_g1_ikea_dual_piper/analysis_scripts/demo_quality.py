"""B축 시범: 보조 조건별 데모 품질 (exp007, 2026-11-18).
- 수집 결과 (summary.jsonl): 성공률, 성공 데모의 입구 옆 오차·접촉력·명령 거칠기 중앙값
- 상태 조건부 행동 분산 (Belkhale et al. 2023 의 action divergence 를 단순화): 성공 데모 프레임을 다리 끝−구멍 (3) 상태로 묶어,
  같은 상태 근방 (다른 에피소드의 최근접 k=10 프레임) 에서 행동 Δq 의 표준편차 (deg) 평균. 조건마다 같은 수 (가장 적은 조건) 의 데모로 계산.
    ~/casil_env/bin/python demo_quality.py ~/casil/datasets/derived/insert_demos_v1
"""
import glob, json, os, sys
import numpy as np
from scipy.spatial import cKDTree

D = sys.argv[1]
conds = ["none", "cmd_cbf", "ours"]
S = {c: [json.loads(l) for l in open(os.path.join(D, c, "summary.jsonl"))] for c in conds}
eps = {}
for c in conds:
    E = []
    for f in sorted(glob.glob(os.path.join(D, c, "s*.npz"))):
        z = np.load(f)
        if bool(z["success"]):
            E.append((z["obs"], z["act"]))
    eps[c] = E
n_eq = min(len(v) for v in eps.values())
rng = np.random.default_rng(0)
out = {}
for c in conds:
    ok = [s for s in S[c] if s["success"]]
    med = lambda k: float(np.median([s[k] for s in ok if s.get(k) is not None]))
    sel = [eps[c][i] for i in sorted(rng.choice(len(eps[c]), n_eq, replace=False))]
    X = np.concatenate([o[:, 6:9] for o, a in sel]) * 1000.0           # 다리 끝 − 구멍 (mm)
    A = np.degrees(np.concatenate([a for o, a in sel]))
    ep = np.concatenate([np.full(len(o), i) for i, (o, a) in enumerate(sel)])
    near = X[:, 2] < 30.0                                                # 입구 위 30 mm 안 (보조가 개입하는 구간)
    tree = cKDTree(X)
    sd = []
    for i in np.flatnonzero(near)[::3]:
        _, idx = tree.query(X[i], k=40)
        idx = [j for j in idx if ep[j] != ep[i]][:10]
        if len(idx) >= 5:
            sd.append(A[idx].std(0).mean())
    out[c] = dict(success=f"{len(ok)}/{len(S[c])}", tip_lat_mm_at_mouth_med=med("tip_lat_mm_at_mouth"), f_contact_max_med=med("f_contact_max"),
                  cmd_jerk_deg_med=med("cmd_jerk_deg"), t_engage_med=med("t_engage"), n_eq=n_eq, action_sd_deg_near=float(np.mean(sd)), n_query=len(sd))
print(json.dumps(out, ensure_ascii=False, indent=1))
json.dump(out, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "results", "exp007", "insert_demo_quality_v1.json"), "w"), ensure_ascii=False, indent=1)
