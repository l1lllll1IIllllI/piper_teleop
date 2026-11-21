"""꽂기 정책용 Diffusion Policy (Chi et al. 2023) — CNN(1D 조건부 UNet) · 저차원 관측판 (exp007, 2026-11-18).

원본 (real-stanford/diffusion_policy, ConditionalUnet1D + obs_as_global_cond) 구조를 따르고 크기만 줄였다:
  · 행동 chunk (16 × 6) 를 길이 16, 채널 6 의 1D 신호로 보고, 잡음 예측 UNet 이 (확산 스텝 사인 임베딩 → MLP) 와
    펼친 관측 이력 (4 × 13 = 52) 을 이어 붙인 전역 조건으로 FiLM (원본 cond_predict_scale=True: out = scale·h + bias) 을 건다.
  · 잔차 블록 = [Conv1d(k=5) → GroupNorm(8) → Mish] × 2, 조건 인코더 = Mish → Linear. 내려가기 Conv1d(3, stride 2), 올라가기 ConvTranspose1d(4, 2).
  · 학습: DDPM 100 스텝 (squaredcos_cap_v2), 잡음(epsilon) 예측 MSE. 실행: DDIM 10 스텝 (eta 0, 'leading' 간격 90, 80, …, 0, 마지막 alpha=1).
  · 행동 범위: 원본은 [-1, 1] min-max 정규화 + clip_sample. 여기선 밖(학습 스크립트·Policy)은 z-score 그대로 두고, 모델 안에서
    train 행동의 차원별 최소·최대 (z-score 공간) 로 [-1, 1] 에 옮겨 확산하고 x0 를 [-1, 1] 로 자른 뒤 되돌린다 (minmax=True, 기본).
  · EMA 가중치 (원본 EMAModel: power 0.75, 최대 0.9999) 를 저장·실행에 쓴다.
원본 기본값 → 이 문제용 값: down_dims (256, 512, 1024) → (64, 128, 256) (약 3.5 M 파라미터), diffusion_step_embed_dim 256 → 128,
  kernel 5 · n_groups 8 그대로. AdamW lr 1e-4 · betas (0.95, 0.999) · wd 1e-6 · warmup 500 + cosine (원본과 같음), batch 256.
정규화: 학습 스크립트의 z-score (o_mu/o_sd, a_mu/a_sd) 를 그대로 받는다 — 이 모듈은 정규화된 텐서만 다룬다.
"""
from __future__ import annotations

import copy
import math

import torch
import torch.nn as nn
import torch.nn.functional as F

DEFAULTS = dict(down_dims=(64, 128, 256), kernel=5, n_groups=8, t_emb=128, ddpm_steps=100, ddim_steps=10, minmax=True)
TRAIN_DEFAULTS = dict(lr=1e-4, weight_decay=1e-6, betas=(0.95, 0.999), warmup=500, ema_power=0.75, ema_max=0.9999)


class SinusoidalPosEmb(nn.Module):
    def __init__(self, dim):
        super().__init__()
        self.dim = dim

    def forward(self, t):
        half = self.dim // 2
        f = torch.exp(torch.arange(half, device=t.device) * -(math.log(10000) / (half - 1)))
        a = t.float()[:, None] * f[None]
        return torch.cat([a.sin(), a.cos()], -1)


class Conv1dBlock(nn.Module):
    def __init__(self, cin, cout, k, n_groups=8):
        super().__init__()
        self.block = nn.Sequential(nn.Conv1d(cin, cout, k, padding=k // 2), nn.GroupNorm(n_groups, cout), nn.Mish())

    def forward(self, x):
        return self.block(x)


class CondResBlock1D(nn.Module):
    def __init__(self, cin, cout, cond_dim, k=5, n_groups=8):
        super().__init__()
        self.b0, self.b1 = Conv1dBlock(cin, cout, k, n_groups), Conv1dBlock(cout, cout, k, n_groups)
        self.cond = nn.Sequential(nn.Mish(), nn.Linear(cond_dim, 2 * cout))     # FiLM (scale, bias)
        self.res = nn.Conv1d(cin, cout, 1) if cin != cout else nn.Identity()

    def forward(self, x, c):
        h = self.b0(x)
        scale, bias = self.cond(c)[:, :, None].chunk(2, 1)
        h = scale * h + bias
        return self.b1(h) + self.res(x)


class ConditionalUnet1D(nn.Module):
    """원본 ConditionalUnet1D (global_cond 만, local_cond 없음). 입력·출력 (B, L, act_dim)."""

    def __init__(self, act_dim, global_cond_dim, down_dims=(64, 128, 256), kernel=5, n_groups=8, t_emb=128):
        super().__init__()
        self.t_enc = nn.Sequential(SinusoidalPosEmb(t_emb), nn.Linear(t_emb, 4 * t_emb), nn.Mish(), nn.Linear(4 * t_emb, t_emb))
        cd = t_emb + global_cond_dim
        dims = [act_dim] + list(down_dims)
        in_out = list(zip(dims[:-1], dims[1:]))
        R = lambda a, b: CondResBlock1D(a, b, cd, kernel, n_groups)
        self.down = nn.ModuleList()
        for i, (di, do) in enumerate(in_out):
            last = i >= len(in_out) - 1
            self.down.append(nn.ModuleList([R(di, do), R(do, do), nn.Identity() if last else nn.Conv1d(do, do, 3, 2, 1)]))
        self.mid = nn.ModuleList([R(dims[-1], dims[-1]), R(dims[-1], dims[-1])])
        self.up = nn.ModuleList()
        for i, (di, do) in enumerate(reversed(in_out[1:])):
            last = i >= len(in_out) - 1
            self.up.append(nn.ModuleList([R(2 * do, di), R(di, di), nn.Identity() if last else nn.ConvTranspose1d(di, di, 4, 2, 1)]))
        self.final = nn.Sequential(Conv1dBlock(down_dims[0], down_dims[0], kernel, n_groups), nn.Conv1d(down_dims[0], act_dim, 1))

    def forward(self, y, t, gcond):
        x = y.transpose(1, 2)
        c = torch.cat([self.t_enc(t), gcond], -1)
        hs = []
        for r0, r1, ds in self.down:
            x = r1(r0(x, c), c); hs.append(x); x = ds(x)
        for m in self.mid:
            x = m(x, c)
        for r0, r1, us in self.up:
            x = torch.cat([x, hs.pop()], 1)
            x = us(r1(r0(x, c), c))
        return self.final(x).transpose(1, 2)


class DPInsert(nn.Module):
    """x (B, hist·obs_dim) 정규화 관측 이력 → (B, chunk, act_dim) 정규화 행동 (DDIM 샘플)."""

    def __init__(self, obs_dim, hist, chunk, act_dim, down_dims=(64, 128, 256), kernel=5, n_groups=8, t_emb=128, ddpm_steps=100, ddim_steps=10,
                 x0_lo=None, x0_hi=None, minmax=True):
        """x0_lo/x0_hi: train 행동의 차원별 최소·최대 (z-score 공간). minmax=True (원본과 같음): 확산은 이 범위를 [-1, 1] 로 옮긴 공간에서
        하고 x0 를 [-1, 1] 로 자른다. False: z-score 공간에서 확산, x0 를 [lo, hi] 로 자름 (2026-11-18 첫 시도 — 20 epoch 에서 DDIM 스텝을
        늘릴수록 val L1 이 나빠져 (10: 0.47 → 100: 0.97) 원본 방식으로 바꿈)."""
        super().__init__()
        assert chunk % (2 ** (len(down_dims) - 1)) == 0, "chunk 는 2^(단계−1) 의 배수"
        self.chunk, self.act_dim, self.T, self.n_ddim = chunk, act_dim, ddpm_steps, ddim_steps
        self.net = ConditionalUnet1D(act_dim, obs_dim * hist, tuple(down_dims), kernel, n_groups, t_emb)
        s = torch.arange(ddpm_steps + 1, dtype=torch.float64) / ddpm_steps
        ab = torch.cos((s + 0.008) / 1.008 * math.pi / 2) ** 2                       # squaredcos_cap_v2 (diffusers betas_for_alpha_bar)
        betas = torch.clamp(1 - ab[1:] / ab[:-1], max=0.999)
        self.register_buffer("alphas_cum", torch.cumprod(1 - betas, 0).float())
        lo = torch.full((act_dim,), -float("inf")) if x0_lo is None else torch.as_tensor(x0_lo, dtype=torch.float32)
        hi = torch.full((act_dim,), float("inf")) if x0_hi is None else torch.as_tensor(x0_hi, dtype=torch.float32)
        self.minmax = bool(minmax) and x0_lo is not None and x0_hi is not None
        if self.minmax:         # 확산 공간 u = (y − mid) / half ∈ [-1, 1], 자르기도 [-1, 1]
            mid, half = (hi + lo) / 2, ((hi - lo) / 2).clamp_min(1e-6)
            lo, hi = -torch.ones(act_dim), torch.ones(act_dim)
        else:
            mid, half = torch.zeros(act_dim), torch.ones(act_dim)
        self.register_buffer("x0_lo", lo); self.register_buffer("x0_hi", hi)
        self.register_buffer("a_mid", mid); self.register_buffer("a_half", half)

    def loss(self, x, y):
        """DDPM 학습: 무작위 스텝 t 에서 잡음 예측 MSE. y 는 z-score 행동 (확산 공간으로 옮겨 씀). 반환 (손실, {})."""
        y = (y - self.a_mid) / self.a_half
        B = y.shape[0]
        t = torch.randint(0, self.T, (B,), device=y.device)
        eps = torch.randn_like(y)
        ab = self.alphas_cum[t][:, None, None]
        yt = ab.sqrt() * y + (1 - ab).sqrt() * eps
        return F.mse_loss(self.net(yt, t, x), eps), {}

    @torch.no_grad()
    def predict(self, x, generator=None):
        """DDIM (eta 0) n_ddim 스텝. diffusers DDIMScheduler(set_alpha_to_one=True, steps_offset=0, clip_sample) 와 같은 갱신 → z-score 행동."""
        B = x.shape[0]
        y = torch.randn(B, self.chunk, self.act_dim, device=x.device, generator=generator)
        ratio = self.T // self.n_ddim
        steps = [i * ratio for i in reversed(range(self.n_ddim))]
        for t in steps:
            ab = self.alphas_cum[t]
            ab_prev = self.alphas_cum[t - ratio] if t - ratio >= 0 else torch.ones((), device=x.device)
            eps = self.net(y, torch.full((B,), t, device=x.device, dtype=torch.long), x)
            x0 = torch.maximum(torch.minimum((y - (1 - ab).sqrt() * eps) / ab.sqrt(), self.x0_hi), self.x0_lo)
            y = ab_prev.sqrt() * x0 + (1 - ab_prev).sqrt() * eps
        return y * self.a_half + self.a_mid

    def forward(self, x, generator=None):
        return self.predict(x, generator)


class EMA:
    """원본 diffusion_policy EMAModel: decay = 1 − (1 + step)^−power (0 ≤ decay ≤ max), 매 최적화 걸음 뒤 갱신."""

    def __init__(self, model, power=0.75, max_decay=0.9999):
        self.model = copy.deepcopy(model).eval().requires_grad_(False)
        self.power, self.max_decay, self.n = power, max_decay, 0

    @torch.no_grad()
    def step(self, model):
        s = max(0, self.n - 1)
        d = 0.0 if s <= 0 else min(self.max_decay, max(0.0, 1 - (1 + s) ** -self.power))
        self.n += 1
        for pe, p in zip(self.model.parameters(), model.parameters()):
            pe.mul_(d).add_(p.detach(), alpha=1 - d)
        for be, b in zip(self.model.buffers(), model.buffers()):
            be.copy_(b)
