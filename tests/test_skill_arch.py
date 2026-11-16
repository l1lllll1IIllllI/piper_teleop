"""정책 구조 어블레이션: ACT형·Diffusion 모양·손실·결정적 실행, SkillRunner 가 cfg["arch"] 로 모델을 고름.
  python tests/test_skill_arch.py
"""
import os, sys, tempfile
import numpy as np, torch
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from casil.policies.skill_arch import ACTPolicy, DiffusionPolicy, build_model, predict_chunk
from casil.policies.skill_bc import OBS_DIM, ACT_DIM, SkillRunner

H, C = 10, 16


def test_act_shapes_and_loss():
    torch.manual_seed(0)
    m = ACTPolicy(OBS_DIM, H, C, ACT_DIM, d_model=32, nhead=4, enc_layers=1, dec_layers=1, z_dim=8)
    x, y = torch.randn(5, H * OBS_DIM), torch.randn(5, C, ACT_DIM)
    pred, mu, logvar = m(x, y)
    assert pred.shape == (5, C, ACT_DIM) and mu.shape == (5, 8)
    kl = ACTPolicy.kl(mu, logvar); assert kl.item() >= 0
    m.eval()
    with torch.no_grad():
        a1, a2 = m(x), m(x)
    assert a1.shape == (5, C, ACT_DIM) and torch.allclose(a1, a2)          # z=0 → 결정적
    loss = torch.nn.functional.l1_loss(pred, y) + 10 * kl; loss.backward()
    assert all(p.grad is not None for n, p in m.named_parameters() if p.requires_grad)


def test_diffusion_shapes_and_sampling():
    torch.manual_seed(0)
    m = DiffusionPolicy(H * OBS_DIM, C, ACT_DIM, dims=(16, 32, 64), n_train_steps=20, n_ddim=5)
    x, y = torch.randn(4, H * OBS_DIM), torch.randn(4, C, ACT_DIM)
    l = m.loss(x, y); assert l.ndim == 0 and l.item() > 0
    l.backward()
    m.eval()
    g1 = torch.Generator().manual_seed(3); g2 = torch.Generator().manual_seed(3)
    s1, s2 = m(x, generator=g1), m(x, generator=g2)
    assert s1.shape == (4, C, ACT_DIM) and torch.allclose(s1, s2) and torch.isfinite(s1).all()
    assert m.alphas_cum[0] > m.alphas_cum[-1] > 0


def _save_ckpt(path, arch):
    cfg = dict(arch=arch, hist=H, chunk=C, stride=10, width=64, depth=2, dropout=0.1, d_model=32, nhead=4, enc_layers=1, dec_layers=1, z_dim=8,
               unet_dims=(16, 32, 64), ddpm_steps=20, ddim_steps=4)
    m = build_model(cfg, OBS_DIM, ACT_DIM)
    stats = dict(x_mean=np.zeros(H * OBS_DIM, np.float32), x_std=np.ones(H * OBS_DIM, np.float32), y_mean=np.zeros(ACT_DIM, np.float32), y_std=np.ones(ACT_DIM, np.float32))
    torch.save(dict(model=m.state_dict(), stats=stats, cfg=cfg), path)


def test_runner_loads_each_arch():
    with tempfile.TemporaryDirectory() as d:
        for arch in ("mlp", "act", "diffusion"):
            p = os.path.join(d, f"{arch}.pt"); _save_ckpt(p, arch)
            r = SkillRunner(p, ens=0.0, execute=8, grip_modes=[0.0, 0.012, 0.035])
            frames = [np.random.randn(OBS_DIM).astype(np.float32) for _ in range(3)]
            y1, y2 = r.predict(frames), r.predict(frames)
            assert y1.shape == (C, ACT_DIM) and np.allclose(y1, y2), arch             # 실행 예측은 결정적
            assert r.cfg["arch"] == arch
    cfg = dict(arch="diffusion", hist=H, chunk=C, unet_dims=(16, 32, 64), ddpm_steps=20, ddim_steps=4)
    m = build_model(cfg, OBS_DIM, ACT_DIM).eval()
    out = predict_chunk(m, cfg, torch.zeros(1, H * OBS_DIM))
    assert out.shape == (C, ACT_DIM)


if __name__ == "__main__":
    for f in (test_act_shapes_and_loss, test_diffusion_shapes_and_sampling, test_runner_loads_each_arch):
        f(); print("ok", f.__name__)
