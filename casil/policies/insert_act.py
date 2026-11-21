"""꽂기 정책용 ACT (Action Chunking with Transformers, Zhao et al. 2023) — 저차원 관측판 (exp007, 2026-11-18).

원 논문/코드(tonyzhaozh/act, DETR 기반)의 구조를 따르되 영상 대신 관측 이력 토큰을 쓰고 크기만 줄였다:
  · CVAE 인코더 (학습 때만): [CLS, 현재 프레임 관측 토큰, 행동 chunk 토큰 16 개] + 고정 사인 위치 임베딩 → transformer 인코더
    → CLS 출력 → (mu, logvar) 32 차원. 원본도 CVAE 인코더에는 영상 없이 관절 상태 + 행동만 넣는다.
  · 본 인코더: [z 토큰, 관측 이력 토큰 hist 개] (학습되는 위치 임베딩) → DETR 식 transformer 인코더 (post-norm, ReLU, 위치를 매 층 q·k 에 더함).
  · 디코더: tgt = 0, 질의 위치 임베딩 chunk 개 (DETR object query 와 같음) → self-attn + cross-attn → LayerNorm → Linear → (chunk, act_dim).
  · 손실: L1(정규화 행동) + kl_w · KL(q(z|o,a) ‖ N(0, I)) — KL 은 잠재 차원 합, 배치 평균 (원본과 같음). 실행 때 z = 0.
원본 기본값 → 이 문제용 값 (저차원 13×4 관측, 6 차원 행동, 약 4.5 만 샘플):
  hidden 512 → 256, dim_feedforward 3200 → 1024, nheads 8, enc_layers 4, CVAE 인코더 4 층, z 32, dropout 0.1, kl_weight 10.
  dec_layers: 원본 설정은 7 이지만 원본 코드는 첫 디코더 층 출력만 쓴다 (LeRobot 문서의 지적) → 실제로 쓰이는 1 층으로 둠.
  chunk 100 → 16 (이 실험의 chunk). lr 1e-5·batch 8 → 1e-4·batch 256 (배치가 32 배라 키움), warmup 500 걸음 + cosine.
정규화: 학습 스크립트의 z-score (o_mu/o_sd, a_mu/a_sd) 를 그대로 받는다 — 이 모듈은 정규화된 텐서만 다룬다.
"""
from __future__ import annotations

import math

import torch
import torch.nn as nn
import torch.nn.functional as F

DEFAULTS = dict(d_model=256, nhead=8, dim_ff=1024, enc_layers=4, dec_layers=1, vae_layers=4, z_dim=32, dropout=0.1, kl_w=10.0)
TRAIN_DEFAULTS = dict(lr=1e-4, weight_decay=1e-4, betas=(0.9, 0.999), warmup=500)


def sine_table(n, d):
    """고정 1D 사인 위치 임베딩 (원본 get_sinusoid_encoding_table 과 같은 식) → (1, n, d)."""
    pos = torch.arange(n, dtype=torch.float64)[:, None]
    i = torch.arange(d, dtype=torch.float64)[None]
    ang = pos / torch.pow(10000.0, 2 * (i // 2) / d)
    tab = torch.where(i % 2 == 0, torch.sin(ang), torch.cos(ang))
    return tab.float()[None]


class _EncLayer(nn.Module):
    """DETR TransformerEncoderLayer (post-norm): 위치 임베딩은 q·k 에만 더함."""

    def __init__(self, d, nhead, ff, dropout):
        super().__init__()
        self.attn = nn.MultiheadAttention(d, nhead, dropout=dropout, batch_first=True)
        self.l1, self.l2 = nn.Linear(d, ff), nn.Linear(ff, d)
        self.n1, self.n2 = nn.LayerNorm(d), nn.LayerNorm(d)
        self.d0, self.d1, self.d2 = nn.Dropout(dropout), nn.Dropout(dropout), nn.Dropout(dropout)

    def forward(self, x, pos):
        q = x + pos
        x = self.n1(x + self.d1(self.attn(q, q, x, need_weights=False)[0]))
        return self.n2(x + self.d2(self.l2(self.d0(F.relu(self.l1(x))))))


class _DecLayer(nn.Module):
    """DETR TransformerDecoderLayer (post-norm): self-attn(q=k=tgt+query_pos) → cross-attn(q=tgt+query_pos, k=mem+pos, v=mem) → FFN."""

    def __init__(self, d, nhead, ff, dropout):
        super().__init__()
        self.sa = nn.MultiheadAttention(d, nhead, dropout=dropout, batch_first=True)
        self.ca = nn.MultiheadAttention(d, nhead, dropout=dropout, batch_first=True)
        self.l1, self.l2 = nn.Linear(d, ff), nn.Linear(ff, d)
        self.n1, self.n2, self.n3 = nn.LayerNorm(d), nn.LayerNorm(d), nn.LayerNorm(d)
        self.d0, self.d1, self.d2, self.d3 = (nn.Dropout(dropout) for _ in range(4))

    def forward(self, t, mem, qpos, mpos):
        q = t + qpos
        t = self.n1(t + self.d1(self.sa(q, q, t, need_weights=False)[0]))
        t = self.n2(t + self.d2(self.ca(t + qpos, mem + mpos, mem, need_weights=False)[0]))
        return self.n3(t + self.d3(self.l2(self.d0(F.relu(self.l1(t))))))


class ACTInsert(nn.Module):
    """x (B, hist·obs_dim) 정규화 관측 이력 (프레임 순서 = 현재, 현재−stride, …) → (B, chunk, act_dim) 정규화 행동."""

    def __init__(self, obs_dim, hist, chunk, act_dim, d_model=256, nhead=8, dim_ff=1024, enc_layers=4, dec_layers=1, vae_layers=4,
                 z_dim=32, dropout=0.1, kl_w=10.0):
        super().__init__()
        self.obs_dim, self.hist, self.chunk, self.act_dim, self.z_dim, self.kl_w = obs_dim, hist, chunk, act_dim, z_dim, kl_w
        # CVAE 인코더
        self.vae_cls = nn.Embedding(1, d_model)
        self.vae_obs = nn.Linear(obs_dim, d_model)
        self.vae_act = nn.Linear(act_dim, d_model)
        self.register_buffer("vae_pos", sine_table(2 + chunk, d_model), persistent=False)
        self.vae_enc = nn.ModuleList([_EncLayer(d_model, nhead, dim_ff, dropout) for _ in range(vae_layers)])
        self.latent_proj = nn.Linear(d_model, 2 * z_dim)
        # 본 인코더·디코더
        self.latent_out = nn.Linear(z_dim, d_model)
        self.obs_proj = nn.Linear(obs_dim, d_model)
        self.mem_pos = nn.Embedding(1 + hist, d_model)            # [z, 프레임 t, t−s, …] (원본 additional_pos_embed 에 해당)
        self.query = nn.Embedding(chunk, d_model)
        self.enc = nn.ModuleList([_EncLayer(d_model, nhead, dim_ff, dropout) for _ in range(enc_layers)])
        self.dec = nn.ModuleList([_DecLayer(d_model, nhead, dim_ff, dropout) for _ in range(dec_layers)])
        self.dec_norm = nn.LayerNorm(d_model)
        self.head = nn.Linear(d_model, act_dim)
        for m in list(self.vae_enc) + list(self.enc) + list(self.dec):     # DETR Transformer._reset_parameters 와 같음
            for p in m.parameters():
                if p.dim() > 1:
                    nn.init.xavier_uniform_(p)

    def encode_z(self, obs_tok, act):
        """CVAE 인코더: 현재 프레임 관측 (B, obs_dim) + 행동 (B, chunk, act_dim) → mu, logvar (B, z_dim)."""
        B = act.shape[0]
        s = torch.cat([self.vae_cls.weight[None].expand(B, -1, -1), self.vae_obs(obs_tok)[:, None], self.vae_act(act)], 1)
        pos = self.vae_pos.expand(B, -1, -1)
        for l_ in self.vae_enc:
            s = l_(s, pos)
        mu, logvar = self.latent_proj(s[:, 0]).chunk(2, -1)
        return mu, logvar

    def decode(self, obs, z):
        B = obs.shape[0]
        mem = torch.cat([self.latent_out(z)[:, None], self.obs_proj(obs)], 1)
        mpos = self.mem_pos.weight[None].expand(B, -1, -1)
        for l_ in self.enc:
            mem = l_(mem, mpos)
        qpos = self.query.weight[None].expand(B, -1, -1)
        t = torch.zeros_like(qpos)
        for l_ in self.dec:
            t = l_(t, mem, qpos, mpos)
        return self.head(self.dec_norm(t))

    def forward(self, x, act=None):
        """act 없으면 z = 0 으로 추론 → (B, chunk, act_dim). act 있으면 (예측, mu, logvar)."""
        obs = x.view(x.shape[0], self.hist, self.obs_dim)
        if act is None:
            return self.decode(obs, torch.zeros(x.shape[0], self.z_dim, device=x.device, dtype=x.dtype))
        mu, logvar = self.encode_z(obs[:, 0], act)
        z = mu + torch.randn_like(mu) * torch.exp(0.5 * logvar)
        return self.decode(obs, z), mu, logvar

    def loss(self, x, y):
        """학습 손실: L1 + kl_w·KL. 반환 (전체 손실, {"l1": …, "kl": …})."""
        pred, mu, logvar = self(x, y)
        l1 = F.l1_loss(pred, y)
        kl = (-0.5 * (1 + logvar - mu.pow(2) - logvar.exp())).sum(-1).mean()
        return l1 + self.kl_w * kl, dict(l1=l1.detach(), kl=kl.detach())

    @torch.no_grad()
    def predict(self, x, generator=None):
        """실행 (z = 0). generator 는 인터페이스 통일용 (쓰지 않음)."""
        return self(x)


def lr_lambda(warmup, total):
    """warmup 걸음 선형 증가 → cosine 감쇠 (diffusers get_scheduler('cosine') 와 같은 모양)."""
    def f(step):
        if step < warmup:
            return (step + 1) / max(1, warmup)
        p = (step - warmup) / max(1, total - warmup)
        return 0.5 * (1.0 + math.cos(math.pi * min(p, 1.0)))
    return f
