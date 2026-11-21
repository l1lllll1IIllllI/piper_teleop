"""꽂기 정책 구조 선택 (exp007 B축, 2026-11-18): train_insert_policy.py --arch {mlp, act, dp} 와 twist_policy.Policy 가 함께 쓴다.

- mlp: 기존 그대로 (casil/policies/skill_arch.build_model, cfg 에 'impl' 없음) — 이 모듈을 거치지 않는다.
- act: casil/policies/insert_act.ACTInsert (CVAE + transformer, L1 + 10·KL, 실행 z = 0).
- dp : casil/policies/insert_dp.DPInsert (1D 조건부 UNet, DDPM 100 학습 / DDIM 10 실행, EMA 가중치 저장).
best.pt 의 cfg 에 impl="insert_arch" 와 구조 하이퍼파라미터가 들어간다. skill_arch 의 'act'·'diffusion' (T4·조이기 체크포인트) 와
이름이 겹치지 않도록 impl 키로 구분한다 (impl 없는 체크포인트 = 예전 방식 그대로 로드).
모든 모델은 predict(x, generator) → (B, chunk, act_dim) 정규화 행동, loss(x, y) → (손실, 기록 dict) 를 가진다.
"""
from __future__ import annotations

from casil.policies import insert_act, insert_dp

ARCHS = ("act", "dp")
IMPL = "insert_arch"
TRAIN_LR = {"act": insert_act.TRAIN_DEFAULTS["lr"], "dp": insert_dp.TRAIN_DEFAULTS["lr"]}


def make_cfg(arch, hist, stride, chunk, obs_dim, act_dim, **extra):
    """구조 기본값 + 학습 기본값을 담은 cfg (best.pt 에 그대로 저장)."""
    mod = {"act": insert_act, "dp": insert_dp}[arch]
    cfg = dict(arch=arch, impl=IMPL, hist=hist, stride=stride, chunk=chunk, obs_dim=obs_dim, act_dim=act_dim, fps=30, action="joint")
    cfg.update({k: (list(v) if isinstance(v, tuple) else v) for k, v in mod.DEFAULTS.items()})
    cfg["train"] = {k: (list(v) if isinstance(v, tuple) else v) for k, v in mod.TRAIN_DEFAULTS.items()}
    cfg.update(extra)
    return cfg


def build_model(cfg):
    """cfg → 모델 (가중치 초기 상태)."""
    a, od, h, ch, ad = cfg["arch"], cfg["obs_dim"], cfg["hist"], cfg["chunk"], cfg["act_dim"]
    if a == "act":
        return insert_act.ACTInsert(od, h, ch, ad, **{k: cfg[k] for k in insert_act.DEFAULTS})
    if a == "dp":
        kw = {k: cfg[k] for k in insert_dp.DEFAULTS}
        kw["down_dims"] = tuple(kw["down_dims"])
        return insert_dp.DPInsert(od, h, ch, ad, x0_lo=cfg.get("x0_lo"), x0_hi=cfg.get("x0_hi"), **kw)
    raise ValueError(f"arch={a!r}")
