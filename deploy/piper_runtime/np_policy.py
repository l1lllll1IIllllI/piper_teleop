"""PyTorch 없이 numpy 만으로 정책 추론 (2026-11-03, exp006 D). Xavier(Python 3.8, aarch64, PyTorch 미설치) 오프라인 실행용.

지원: casil/policies/skill_arch.py 의 "diffusion" (1D 조건부 UNet + DDIM eta 0), casil/policies/skill_bc.py 의 "mlp".
     ACT 는 미지원 (transformer — 필요하면 추가).
입력: deploy/tools/export_policy_npz.py 가 torch 체크포인트에서 만든 .npz (가중치 + cfg + 정규화 통계).
동등성: tests/test_deploy_runtime.py 가 PC 에서 같은 초기 잡음으로 torch 출력과 비교 (최대 절대 차이 기록).
⚠️ 난수: numpy 생성기와 torch 생성기는 같은 시드라도 다른 잡음을 만든다 → 같은 시드 ≠ 같은 샘플. 샘플링 자체는 확률적이며
   '결정적 재현' 은 같은 런타임 안에서만 성립한다. 동등성 검사는 잡음을 바깥에서 넣어서 한다 (noise 인자).
Python 3.8 호환 문법만 사용 (PEP 604 | 표기·match 없음). 의존성: numpy 만.
"""
import json
import math
import numpy as np

_erf = np.vectorize(math.erf, otypes=[np.float64])


def mish(x):
    return x * np.tanh(np.logaddexp(0.0, x))                 # softplus = log(1 + e^x)


def gelu(x):
    return 0.5 * x * (1.0 + _erf(x / math.sqrt(2.0)))        # torch nn.GELU 기본(정확한 erf)


def linear(x, W, b):
    return x @ W.T + b


def conv1d(x, W, b, stride=1, pad=0):
    """x (B, Cin, L), W (Cout, Cin, K) → (B, Cout, Lout). torch Conv1d 와 같은 정의."""
    B, C, L = x.shape
    K = W.shape[2]
    if pad:
        x = np.pad(x, ((0, 0), (0, 0), (pad, pad)))
    Lout = (x.shape[2] - K) // stride + 1
    cols = np.stack([x[:, :, k:k + stride * (Lout - 1) + 1:stride] for k in range(K)], axis=2)   # (B, Cin, K, Lout)
    y = np.einsum("oik,bikl->bol", W, cols)
    return y + b[None, :, None]


def conv_transpose1d(x, W, b, stride=2, pad=1):
    """x (B, Cin, L), W (Cin, Cout, K) → torch ConvTranspose1d. 출력 길이 (L−1)·s − 2p + K."""
    B, Ci, L = x.shape
    Co, K = W.shape[1], W.shape[2]
    full = np.zeros((B, Co, (L - 1) * stride + K))
    for k in range(K):
        full[:, :, k:k + stride * (L - 1) + 1:stride] += np.einsum("bil,io->bol", x, W[:, :, k])
    y = full[:, :, pad:full.shape[2] - pad]
    return y + b[None, :, None]


def group_norm(x, groups, w, b, eps=1e-5):
    B, C, L = x.shape
    g = x.reshape(B, groups, C // groups, L)
    m = g.mean(axis=(2, 3), keepdims=True)
    v = g.var(axis=(2, 3), keepdims=True)
    g = (g - m) / np.sqrt(v + eps)
    return g.reshape(B, C, L) * w[None, :, None] + b[None, :, None]


def layer_norm(x, w, b, eps=1e-5):
    m = x.mean(-1, keepdims=True); v = x.var(-1, keepdims=True)
    return (x - m) / np.sqrt(v + eps) * w + b


class NpPolicy:
    """export_policy_npz.py 가 만든 npz 를 읽어 predict(frames) → (chunk, act_dim) 실제 단위 행동."""

    def __init__(self, path, ddim_steps=None):
        z = np.load(path, allow_pickle=False)
        self.cfg = json.loads(str(z["__cfg__"]))
        if ddim_steps is not None:
            self.cfg["ddim_steps"] = int(ddim_steps)
        self.stats = {k: z["__stats__" + k].astype(np.float64) for k in ("x_mean", "x_std", "y_mean", "y_std")}
        self.keep = z["__keep__"].astype(int)
        self.P = {k: z[k].astype(np.float64) for k in z.files if not k.startswith("__")}
        self.arch = self.cfg.get("arch", "mlp")
        if self.arch not in ("diffusion", "mlp"):
            raise ValueError("numpy 런타임 미지원 arch: %s" % self.arch)
        self.act_dim = int(self.cfg.get("act_dim", 7))
        self.chunk = int(self.cfg["chunk"])
        self.rng = np.random.default_rng(int(self.cfg.get("sample_seed", 0)))

    # ---------------- 공통
    def obs_vector(self, frames):
        F = np.asarray(frames, np.float64)
        h, s = self.cfg["hist"], self.cfg["stride"]
        idx = np.clip(len(F) - 1 - s * np.arange(h), 0, None)
        x = F[idx][:, self.keep].reshape(1, -1)
        return (x - self.stats["x_mean"]) / self.stats["x_std"]

    def predict(self, frames, noise=None):
        x = self.obs_vector(frames)
        y = self.forward_norm(x, noise)[0]
        return y * self.stats["y_std"] + self.stats["y_mean"]

    def forward_norm(self, x, noise=None):
        if self.arch == "mlp":
            return self._mlp(x)
        return self._ddim(x, noise)

    # ---------------- MLP (Linear → LayerNorm → GELU → [Dropout]) × depth → Linear
    def _mlp(self, x):
        P, h = self.P, x
        for i in range(int(self.cfg["depth"])):
            h = linear(h, P["net.%d.weight" % (4 * i)], P["net.%d.bias" % (4 * i)])
            h = layer_norm(h, P["net.%d.weight" % (4 * i + 1)], P["net.%d.bias" % (4 * i + 1)])
            h = gelu(h)
        k = 4 * int(self.cfg["depth"])
        h = linear(h, P["net.%d.weight" % k], P["net.%d.bias" % k])
        return h.reshape(-1, self.chunk, self.act_dim)

    # ---------------- Diffusion
    def _res(self, pre, x, c):
        P = self.P
        h = conv1d(x, P[pre + "c1.0.weight"], P[pre + "c1.0.bias"], pad=1)
        h = mish(group_norm(h, 8, P[pre + "c1.1.weight"], P[pre + "c1.1.bias"]))
        fb = linear(c, P[pre + "film.weight"], P[pre + "film.bias"])
        co = h.shape[1]
        h = h * (1.0 + fb[:, :co, None]) + fb[:, co:, None]
        h = conv1d(h, P[pre + "c2.0.weight"], P[pre + "c2.0.bias"], pad=1)
        h = mish(group_norm(h, 8, P[pre + "c2.1.weight"], P[pre + "c2.1.bias"]))
        if (pre + "skip.weight") in P:
            sk = conv1d(x, P[pre + "skip.weight"], P[pre + "skip.bias"])
        else:
            sk = x
        return h + sk

    def _t_emb(self, t, B):
        P = self.P
        dim = P["net.t_emb.1.weight"].shape[1]
        half = dim // 2
        f = np.exp(-math.log(10000) * np.arange(half) / (half - 1))
        a = np.full((B, 1), float(t)) * f[None]
        e = np.concatenate([np.sin(a), np.cos(a)], -1)
        e = mish(linear(e, P["net.t_emb.1.weight"], P["net.t_emb.1.bias"]))
        return linear(e, P["net.t_emb.3.weight"], P["net.t_emb.3.bias"])

    def _unet(self, x, t, cond):
        P = self.P
        n_lv = len(self.cfg.get("unet_dims", (64, 128, 256)))
        c = np.concatenate([self._t_emb(t, x.shape[0]), cond], -1)
        h = conv1d(x, P["net.inp.weight"], P["net.inp.bias"])
        hs = [h]
        for i in range(n_lv):
            h = self._res("net.down.%d.0." % i, h, c)
            h = self._res("net.down.%d.1." % i, h, c)
            hs.append(h)
            if i < n_lv - 1:
                h = conv1d(h, P["net.down.%d.2.weight" % i], P["net.down.%d.2.bias" % i], stride=2, pad=1)
        for j in range(2):
            h = self._res("net.mid.%d." % j, h, c)
        for i in range(n_lv - 1):
            h = np.concatenate([h, hs.pop()], 1)
            h = self._res("net.up.%d.0." % i, h, c)
            h = self._res("net.up.%d.1." % i, h, c)
            h = conv_transpose1d(h, P["net.up.%d.2.weight" % i], P["net.up.%d.2.bias" % i])
        h = np.concatenate([h, hs.pop()], 1)
        h = conv1d(h, P["net.out.0.weight"], P["net.out.0.bias"], pad=1)
        h = mish(group_norm(h, 8, P["net.out.1.weight"], P["net.out.1.bias"]))
        return conv1d(h, P["net.out.3.weight"], P["net.out.3.bias"])

    def _ddim(self, x, noise=None):
        P, cfg = self.P, self.cfg
        B = x.shape[0]
        cond = linear(mish(linear(x, P["cond.0.weight"], P["cond.0.bias"])), P["cond.2.weight"], P["cond.2.bias"])
        T = int(cfg.get("ddpm_steps", 100)); n = int(cfg.get("ddim_steps", 10)); clip = float(cfg.get("x0_clip", 8.0))
        ab_all = P["alphas_cum"]
        y = self.rng.standard_normal((B, self.chunk, self.act_dim)) if noise is None else np.asarray(noise, np.float64)
        steps = np.round(np.linspace(T - 1, 0, n)).astype(int)
        for i, t in enumerate(steps):
            ab = ab_all[t]
            eps = self._unet(y.transpose(0, 2, 1), t, cond).transpose(0, 2, 1)
            x0 = np.clip((y - np.sqrt(1 - ab) * eps) / np.sqrt(ab), -clip, clip)
            if i + 1 < len(steps):
                abp = ab_all[steps[i + 1]]
                y = np.sqrt(abp) * x0 + np.sqrt(1 - abp) * eps
            else:
                y = x0
        return y
