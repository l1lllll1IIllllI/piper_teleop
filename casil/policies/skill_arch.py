"""T4 기술 단위 BC 의 정책 구조 어블레이션 (2026-11-01): 같은 데이터(t4_skill h5)·같은 관측/행동/정규화·같은 실행기(SkillRunner)에서
구조만 바꾼다. 모두 (이력 관측 → 다음 chunk 행동) 매핑.

- "mlp": SkillChunkMLP (casil/policies/skill_bc.py, 기준선) — L1 회귀.
- "act": ACT 형 (Zhao et al. 2023 의 구조를 저차원 관측용으로 축소 구현, 수치 재현 아님):
    CVAE 인코더(관측 토큰 + 행동 chunk 토큰 → z) + transformer 인코더(z 토큰 + 이력 프레임 토큰) + 디코더(chunk 질의 토큰) → 행동.
    손실 L1 + kl_w·KL. 실행 시 z = 0.
- "diffusion": Diffusion Policy 저차원 (Chi et al. 2023 의 1D 조건부 UNet 아이디어를 축소 구현, 수치 재현 아님):
    행동 chunk (act_dim × chunk) 를 1D 신호로 보고 FiLM 조건(관측 이력 + 확산 스텝 임베딩) UNet 이 잡음을 예측. DDPM T=100
    (squaredcos 스케줄) 로 학습, 실행은 DDIM (eta 0) n_ddim 스텝.
정규화는 기준선과 같은 z-score (train 통계). 확산 샘플은 x0 추정을 [-clip, clip] 로 자른다 (z-score 꼬리 보호).
"""
from __future__ import annotations
import math
import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F


# ---------------- ACT 형
class ACTPolicy(nn.Module):
    def __init__(self, obs_dim, hist, chunk, act_dim, d_model=128, nhead=4, enc_layers=3, dec_layers=3, z_dim=32, dropout=0.1):
        super().__init__()
        self.obs_dim, self.hist, self.chunk, self.act_dim, self.z_dim = obs_dim, hist, chunk, act_dim, z_dim
        self.obs_proj = nn.Linear(obs_dim, d_model)
        self.act_proj = nn.Linear(act_dim, d_model)
        self.z_proj = nn.Linear(z_dim, d_model)
        self.obs_pos = nn.Parameter(torch.randn(1, hist + 1, d_model) * 0.02)          # [z, 프레임 t, t−s, …]
        self.query = nn.Parameter(torch.randn(1, chunk, d_model) * 0.02)
        self.cvae_cls = nn.Parameter(torch.randn(1, 1, d_model) * 0.02)
        self.cvae_pos = nn.Parameter(torch.randn(1, 1 + hist + chunk, d_model) * 0.02)
        mk_enc = lambda n: nn.TransformerEncoder(nn.TransformerEncoderLayer(d_model, nhead, 4 * d_model, dropout, batch_first=True, norm_first=True), n)
        self.cvae_enc = mk_enc(2)
        self.cvae_head = nn.Linear(d_model, 2 * z_dim)
        self.encoder = mk_enc(enc_layers)
        self.decoder = nn.TransformerDecoder(nn.TransformerDecoderLayer(d_model, nhead, 4 * d_model, dropout, batch_first=True, norm_first=True), dec_layers)
        self.head = nn.Linear(d_model, act_dim)

    def tokens(self, x):
        """x (B, hist·obs_dim) → (B, hist, obs_dim)."""
        return x.view(x.shape[0], self.hist, self.obs_dim)

    def encode_z(self, obs_tok, act):
        B = obs_tok.shape[0]
        s = torch.cat([self.cvae_cls.expand(B, -1, -1), self.obs_proj(obs_tok), self.act_proj(act)], 1) + self.cvae_pos
        h = self.cvae_enc(s)[:, 0]
        mu, logvar = self.cvae_head(h).chunk(2, -1)
        return mu, logvar

    def decode(self, obs_tok, z):
        B = obs_tok.shape[0]
        mem = torch.cat([self.z_proj(z)[:, None], self.obs_proj(obs_tok)], 1) + self.obs_pos
        mem = self.encoder(mem)
        out = self.decoder(self.query.expand(B, -1, -1), mem)
        return self.head(out)                                                          # (B, chunk, act_dim)

    def forward(self, x, act=None):
        obs_tok = self.tokens(x)
        if act is None:
            return self.decode(obs_tok, torch.zeros(x.shape[0], self.z_dim, device=x.device))
        mu, logvar = self.encode_z(obs_tok, act)
        z = mu + torch.randn_like(mu) * torch.exp(0.5 * logvar)
        return self.decode(obs_tok, z), mu, logvar

    @staticmethod
    def kl(mu, logvar):
        return (-0.5 * (1 + logvar - mu.pow(2) - logvar.exp())).sum(-1).mean()


# ---------------- Diffusion Policy (저차원, 1D 조건부 UNet)
class SinusoidalEmb(nn.Module):
    def __init__(self, dim):
        super().__init__(); self.dim = dim

    def forward(self, t):
        half = self.dim // 2
        f = torch.exp(-math.log(10000) * torch.arange(half, device=t.device) / (half - 1))
        a = t.float()[:, None] * f[None]
        return torch.cat([a.sin(), a.cos()], -1)


class ResBlock1D(nn.Module):
    def __init__(self, cin, cout, cond_dim, groups=8):
        super().__init__()
        self.c1 = nn.Sequential(nn.Conv1d(cin, cout, 3, padding=1), nn.GroupNorm(groups, cout), nn.Mish())
        self.c2 = nn.Sequential(nn.Conv1d(cout, cout, 3, padding=1), nn.GroupNorm(groups, cout), nn.Mish())
        self.film = nn.Linear(cond_dim, 2 * cout)
        self.skip = nn.Conv1d(cin, cout, 1) if cin != cout else nn.Identity()

    def forward(self, x, c):
        h = self.c1(x)
        scale, bias = self.film(c)[:, :, None].chunk(2, 1)
        h = h * (1 + scale) + bias
        return self.c2(h) + self.skip(x)


class ConditionalUnet1D(nn.Module):
    def __init__(self, act_dim, cond_dim, dims=(64, 128, 256), t_dim=64):
        super().__init__()
        self.t_emb = nn.Sequential(SinusoidalEmb(t_dim), nn.Linear(t_dim, 4 * t_dim), nn.Mish(), nn.Linear(4 * t_dim, t_dim))
        cd = t_dim + cond_dim
        self.inp = nn.Conv1d(act_dim, dims[0], 1)
        self.down = nn.ModuleList(); self.up = nn.ModuleList()
        chans = [dims[0]] + list(dims)
        for i in range(len(dims)):
            cin, cout = chans[i], chans[i + 1]
            last = i == len(dims) - 1
            self.down.append(nn.ModuleList([ResBlock1D(cin, cout, cd), ResBlock1D(cout, cout, cd),
                                            nn.Identity() if last else nn.Conv1d(cout, cout, 3, stride=2, padding=1)]))
        self.mid = nn.ModuleList([ResBlock1D(dims[-1], dims[-1], cd), ResBlock1D(dims[-1], dims[-1], cd)])
        for i in reversed(range(1, len(dims))):
            cin, cout = chans[i + 1], chans[i]
            self.up.append(nn.ModuleList([ResBlock1D(cin * 2, cout, cd), ResBlock1D(cout, cout, cd), nn.ConvTranspose1d(cout, cout, 4, stride=2, padding=1)]))
        self.out = nn.Sequential(nn.Conv1d(dims[0] * 2, dims[0], 3, padding=1), nn.GroupNorm(8, dims[0]), nn.Mish(), nn.Conv1d(dims[0], act_dim, 1))

    def forward(self, x, t, cond):
        """x (B, act_dim, L) 잡음 섞인 chunk, t (B,) 스텝, cond (B, cond_dim) → 잡음 예측 (B, act_dim, L). L 은 2^(len(dims)−1) 의 배수."""
        c = torch.cat([self.t_emb(t), cond], -1)
        h = self.inp(x)
        hs = [h]
        for r1, r2, ds in self.down:
            h = r2(r1(h, c), c); hs.append(h); h = ds(h)
        for m in self.mid:
            h = m(h, c)
        for r1, r2, us in self.up:
            h = torch.cat([h, hs.pop()], 1)
            h = us(r2(r1(h, c), c))
        return self.out(torch.cat([h, hs.pop()], 1))


class DiffusionPolicy(nn.Module):
    def __init__(self, obs_in, chunk, act_dim, dims=(64, 128, 256), n_train_steps=100, n_ddim=10, clip=8.0):
        super().__init__()
        self.chunk, self.act_dim, self.T, self.n_ddim, self.clip = chunk, act_dim, n_train_steps, n_ddim, clip
        self.cond = nn.Sequential(nn.Linear(obs_in, 256), nn.Mish(), nn.Linear(256, 256))
        self.net = ConditionalUnet1D(act_dim, 256, dims)
        s = torch.arange(n_train_steps + 1, dtype=torch.float64) / n_train_steps
        ab = torch.cos((s + 0.008) / 1.008 * math.pi / 2) ** 2; ab = ab / ab[0]             # squaredcos_cap_v2
        betas = torch.clamp(1 - ab[1:] / ab[:-1], max=0.999)
        self.register_buffer("alphas_cum", torch.cumprod(1 - betas, 0).float())

    def loss(self, x, y):
        """x (B, obs_in) 정규화 관측, y (B, chunk, act_dim) 정규화 행동 → 잡음 예측 MSE."""
        B = y.shape[0]
        t = torch.randint(0, self.T, (B,), device=y.device)
        eps = torch.randn_like(y)
        ab = self.alphas_cum[t][:, None, None]
        yt = ab.sqrt() * y + (1 - ab).sqrt() * eps
        pred = self.net(yt.transpose(1, 2), t, self.cond(x)).transpose(1, 2)
        return F.mse_loss(pred, eps)

    @torch.no_grad()
    def forward(self, x, generator=None):
        """DDIM (eta 0) n_ddim 스텝 → (B, chunk, act_dim)."""
        B, dev = x.shape[0], x.device
        c = self.cond(x)
        y = torch.randn(B, self.chunk, self.act_dim, device=dev, generator=generator)
        steps = torch.linspace(self.T - 1, 0, self.n_ddim, device=dev).round().long()
        for i, t in enumerate(steps):
            ab = self.alphas_cum[t]
            eps = self.net(y.transpose(1, 2), t.expand(B), c).transpose(1, 2)
            x0 = ((y - (1 - ab).sqrt() * eps) / ab.sqrt()).clamp(-self.clip, self.clip)
            if i + 1 < len(steps):
                ab_prev = self.alphas_cum[steps[i + 1]]
                y = ab_prev.sqrt() * x0 + (1 - ab_prev).sqrt() * eps
            else:
                y = x0
        return y


def build_model(cfg, obs_dim, act_dim, dropout=None):
    """학습·실행 공용 생성기. cfg: train_skill_bc.py 가 저장한 dict (arch, hist, chunk, width, depth, d_model, …)."""
    arch = cfg.get("arch", "mlp")
    hist, chunk = cfg["hist"], cfg["chunk"]
    dp = cfg.get("dropout", 0.1) if dropout is None else dropout
    if arch == "mlp":
        from casil.policies.skill_bc import SkillChunkMLP
        return SkillChunkMLP(obs_dim * hist, chunk, act_dim, cfg["width"], cfg["depth"], dp)
    if arch == "act":
        return ACTPolicy(obs_dim, hist, chunk, act_dim, cfg.get("d_model", 128), cfg.get("nhead", 4), cfg.get("enc_layers", 3),
                         cfg.get("dec_layers", 3), cfg.get("z_dim", 32), dp)
    if arch == "diffusion":
        return DiffusionPolicy(obs_dim * hist, chunk, act_dim, tuple(cfg.get("unet_dims", (64, 128, 256))), cfg.get("ddpm_steps", 100),
                               cfg.get("ddim_steps", 10), cfg.get("x0_clip", 8.0))
    raise ValueError(f"arch={arch!r}")


def predict_chunk(model, cfg, x):
    """실행: x (1, hist·obs_dim) 정규화 텐서 → (chunk, act_dim) numpy (정규화 공간)."""
    arch = cfg.get("arch", "mlp")
    if arch == "diffusion":
        g = torch.Generator(device=x.device); g.manual_seed(int(cfg.get("sample_seed", 0)))      # 결정적 샘플 (재현성)
        return model(x, generator=g)[0].cpu().numpy()
    return model(x)[0].cpu().numpy()
