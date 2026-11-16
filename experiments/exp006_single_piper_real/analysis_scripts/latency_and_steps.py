"""exp006 D: PC 추론 지연 재측정 + DDIM 스텝 수에 따른 행동 변화 (같은 초기 잡음 기준).

  python latency_and_steps.py --out results/deploy_latency/<이름> [--n 30] [--obs 200]

1) 지연: exp005 Diffusion(diffusion_h10st10_c16_s0) 을 단일 팔 1 회 호출과 양팔 순차 2 회 호출로, torch CPU(스레드 1·4)·GPU(fp32)·numpy 에서
   DDIM 50/30/20/10 별 중앙·p95. 기존 짧은 사전 점검 기록(양팔 순차 DDIM50: CPU 442 ms, GPU 743 ms — 저장소 파일에 없음)과 비교.
   ⚠️ 단일 팔 실기 정책은 아직 학습되지 않음 → 같은 구조(관측 차원만 다름)의 대리 측정. 관측 차원이 지연에 주는 영향은 첫 Linear 뿐.
2) 행동 변화: val 관측 obs 개에서 같은 초기 잡음으로 DDIM n vs 50 — 관절 잔차(rad)·그리퍼 차이. 성공률 영향은 별도 val 평가(프로토콜 json).
"""
import argparse, json, os, platform, sys, time
import numpy as np
import torch
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "deploy"))
RUN = "experiments/exp005_t4_skill_bc/diffusion_h10st10_c16_s0/model.pt"


def load():
    from casil.policies.skill_arch import build_model
    from casil.policies.skill_bc import feat_keep_idx, ACT_DIM
    c = torch.load(os.path.join(ROOT, RUN), map_location="cpu", weights_only=False)
    cfg = dict(c["cfg"])
    m = build_model(cfg, len(feat_keep_idx(cfg.get("drop_feats", ()))), ACT_DIM, dropout=0.0); m.load_state_dict(c["model"]); m.eval()
    return m, cfg, c["stats"]


def ddim_given_noise(m, x, noise, n):
    with torch.no_grad():
        cc = m.cond(x); y = noise.clone()
        steps = torch.linspace(m.T - 1, 0, n, device=x.device).round().long()
        for i, t in enumerate(steps):
            ab = m.alphas_cum[t]; eps = m.net(y.transpose(1, 2), t.expand(y.shape[0]), cc).transpose(1, 2)
            x0 = ((y - (1 - ab).sqrt() * eps) / ab.sqrt()).clamp(-m.clip, m.clip)
            y = (m.alphas_cum[steps[i + 1]].sqrt() * x0 + (1 - m.alphas_cum[steps[i + 1]]).sqrt() * eps) if i + 1 < n else x0
        return y


def timeit(fn, n, sync=None):
    fn()
    if sync: sync()
    ts = []
    for _ in range(n):
        t0 = time.perf_counter(); fn()
        if sync: sync()
        ts.append(time.perf_counter() - t0)
    ts = np.array(ts) * 1000
    return dict(median_ms=round(float(np.median(ts)), 2), p95_ms=round(float(np.percentile(ts, 95)), 2), max_ms=round(float(ts.max()), 2))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--n", type=int, default=30)
    ap.add_argument("--obs", type=int, default=200)
    ap.add_argument("--steps", default="50,30,20,10")
    a = ap.parse_args()
    out = a.out if os.path.isabs(a.out) else os.path.join(ROOT, a.out)
    assert not os.path.exists(out), out
    os.makedirs(out)
    steps = [int(s) for s in a.steps.split(",")]
    m, cfg, stats = load()
    D = m.cond[0].in_features
    res = dict(model=RUN, host=dict(cpu=platform.processor(), python=platform.python_version(), torch=torch.__version__,
                                    gpu=torch.cuda.get_device_name(0) if torch.cuda.is_available() else None), latency={}, steps_effect={})
    x = torch.zeros(1, D)
    for dev in (["cpu"] + (["cuda"] if torch.cuda.is_available() else [])):
        mm = m.to(dev)
        for th in ((1, 4) if dev == "cpu" else (None,)):
            if th:
                torch.set_num_threads(th)
            for s in steps:
                mm.n_ddim = s
                xx = x.to(dev)
                g = torch.Generator(device=dev)
                one = lambda: mm(xx, generator=g.manual_seed(0))
                two = lambda: (mm(xx, generator=g.manual_seed(0)), mm(xx, generator=g.manual_seed(0)))
                sync = torch.cuda.synchronize if dev == "cuda" else None
                key = f"torch_{dev}" + (f"_t{th}" if th else "") + f"_ddim{s}"
                res["latency"][key] = dict(single_arm=timeit(one, a.n, sync), bimanual_sequential=timeit(two, max(5, a.n // 3), sync))
                print(key, res["latency"][key], flush=True)
    m.to("cpu")
    from tools.export_policy_npz import export
    from piper_runtime.np_policy import NpPolicy
    npz = os.path.join(out, "policy_diffusion_s0.npz")
    export(os.path.join(ROOT, RUN), npz)
    for s in steps:
        p = NpPolicy(npz, ddim_steps=s)
        xn = np.zeros((1, D))
        res["latency"][f"numpy_cpu_ddim{s}"] = dict(single_arm=timeit(lambda: p.forward_norm(xn), max(5, a.n // 2)),
                                                   blas_threads=os.environ.get("OPENBLAS_NUM_THREADS"))
        print(f"numpy ddim{s}", res["latency"][f"numpy_cpu_ddim{s}"], flush=True)
    # 행동 변화 (val 관측, 같은 초기 잡음)
    from casil.policies.skill_bc import SkillChunkDataset
    ds = SkillChunkDataset(os.path.join(ROOT, "datasets", "processed", "t4_skill_v1.h5"), "val", hist=cfg["hist"], stride=cfg["stride"],
                           chunk=cfg["chunk"], stats=stats, drop_feats=cfg.get("drop_feats", ()))
    rng = np.random.default_rng(0)
    idx = rng.choice(len(ds), size=min(a.obs, len(ds)), replace=False)
    X = ds.Xn[idx]
    noise = torch.from_numpy(rng.standard_normal((len(idx), cfg["chunk"], 7)).astype(np.float32))
    ys = np.asarray(stats["y_std"]); ym = np.asarray(stats["y_mean"])
    torch.set_num_threads(8)
    ref = ddim_given_noise(m, X, noise, 50).numpy() * ys + ym
    for s in steps:
        y = ddim_given_noise(m, X, noise, s).numpy() * ys + ym
        dq = np.abs(y[..., :6] - ref[..., :6]); dg = np.abs(y[..., 6] - ref[..., 6])
        res["steps_effect"][f"ddim{s}_vs_50"] = dict(joint_resid_absdiff_rad_median=float(np.median(dq)), joint_resid_absdiff_rad_p95=float(np.percentile(dq, 95)),
                                                     joint_resid_absdiff_rad_max=float(dq.max()), grip_absdiff_m_p95=float(np.percentile(dg, 95)),
                                                     ref_joint_resid_abs_median_rad=float(np.median(np.abs(ref[..., :6]))))
        print(s, res["steps_effect"][f"ddim{s}_vs_50"], flush=True)
    res["note"] = ("행동 차이는 같은 초기 잡음 기준 (샘플링 경로 차이). 성공률 영향은 val 평가로만 판단. "
                   "Xavier 지연은 이 PC 수치로 추정하지 않음 — deploy/tools/np_latency_bench.py 로 현장 측정")
    json.dump(res, open(os.path.join(out, "latency_and_steps.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)


if __name__ == "__main__":
    main()
