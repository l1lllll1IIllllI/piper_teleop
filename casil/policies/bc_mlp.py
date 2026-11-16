"""BC-MLP (결정적, MSE). 정책 구조 = MLP, 학습 알고리즘 = BC — 두 축을 config 에 별도로 기록한다."""
import time
import numpy as np
import torch
import torch.nn as nn

from ..envs.peg_insert import POLICY_OBS_KEYS

# policy_force_input → 데이터셋 키 / 환경 force_mode
FORCE_DATA_KEY = {"none": None, "measured_ft": ("data", "ft_measured"), "estimated_ft": ("data", "ft_estimated"),
                  "privileged_oracle": ("priv", "contact_force")}
FORCE_ENV_MODE = {"none": "none", "measured_ft": "measured", "estimated_ft": "estimated", "privileged_oracle": "oracle"}


class MLP(nn.Module):
    def __init__(self, in_dim, out_dim, hidden=(256, 256, 256), dropout=0.0):
        super().__init__()
        layers, d = [], in_dim
        for h in hidden:
            layers += [nn.Linear(d, h), nn.ReLU()] + ([nn.Dropout(dropout)] if dropout > 0 else [])
            d = h
        layers.append(nn.Linear(d, out_dim))
        self.net = nn.Sequential(*layers)
        self.register_buffer("obs_mean", torch.zeros(in_dim))
        self.register_buffer("obs_std", torch.ones(in_dim))

    def forward(self, x):
        return torch.tanh(self.net((x - self.obs_mean) / self.obs_std))


def base_obs_keys(exclude=()):
    return [k for k in POLICY_OBS_KEYS if k not in set(exclude or ())]


def build_obs(obs: dict, force_input: str, obs_keys=None) -> np.ndarray:
    """obs_keys: checkpoint 에 저장된 입력 키 목록 ('force' 포함 가능). None 이면 기본 키 전체."""
    keys = [k for k in (obs_keys or POLICY_OBS_KEYS) if k != "force"]
    parts = [obs[k] for k in keys]
    if force_input != "none":
        parts.append(obs["force"])
    return np.concatenate(parts).astype(np.float32)


class BCPolicyRunner:
    """평가용 래퍼: 환경 obs dict → 정책 입력 (force_input 에 따라 'force' 키만 사용; priv_* 는 읽지 않음)."""

    def __init__(self, model: MLP, force_input: str, device="cpu", obs_keys=None):
        self.model = model.to(device).eval()
        self.force_input = force_input
        self.device = device
        self.obs_keys = obs_keys

    def reset(self):
        pass

    @torch.no_grad()
    def act(self, obs):
        x = torch.as_tensor(build_obs(obs, self.force_input, self.obs_keys), device=self.device)[None]
        return self.model(x)[0].cpu().numpy().astype(np.float64)


def load_infer_checkpoint(path, device="cpu"):
    ck = torch.load(path, map_location=device, weights_only=False)
    m = MLP(ck["in_dim"], ck["out_dim"], tuple(ck["hidden"]))
    m.load_state_dict(ck["model"])
    return m, ck
