"""numpy 정책 추론 지연 측정 (Xavier·PC 공용, Python 3.8, numpy 만). 단일 팔 = 추론 1 회/chunk.

  python3 deploy/tools/np_latency_bench.py --policy policy.npz --steps 50,30,20,10 --n 20 --out bench.json

측정: 같은 관측으로 n 회 (첫 1 회 예열 제외) 벽시계 시간 중앙·p95·최대. numpy BLAS 스레드 수는 환경 변수(OPENBLAS_NUM_THREADS 등)를 따름 — 기록함.
"""
import argparse, json, os, platform, sys, time
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from piper_runtime.np_policy import NpPolicy


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", required=True)
    ap.add_argument("--steps", default="50,30,20,10")
    ap.add_argument("--n", type=int, default=20)
    ap.add_argument("--out")
    a = ap.parse_args()
    res = dict(machine=platform.machine(), python=platform.python_version(), numpy=np.__version__, policy=a.policy,
               threads={k: os.environ.get(k) for k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS")}, runs={})
    for s in [int(x) for x in a.steps.split(",")]:
        pol = NpPolicy(a.policy, ddim_steps=s)
        x = np.zeros((1, len(pol.stats["x_mean"])))
        pol.forward_norm(x)
        ts = []
        for _ in range(a.n):
            t0 = time.perf_counter(); pol.forward_norm(x); ts.append(time.perf_counter() - t0)
        ts = np.array(ts) * 1000
        res["runs"]["ddim%d" % s if pol.arch == "diffusion" else "mlp"] = dict(median_ms=float(np.median(ts)), p95_ms=float(np.percentile(ts, 95)), max_ms=float(ts.max()))
        print(s, res["runs"])
        if pol.arch != "diffusion":
            break
    print(json.dumps(res, ensure_ascii=False, indent=1))
    if a.out:
        json.dump(res, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
