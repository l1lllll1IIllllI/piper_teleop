"""잔차 보조자 (Residual Copilot) 기준선 — 우리 다리 꽂기 시뮬에 옮긴 것 (exp007, 2026-11-18). 시뮬 전용.

원 논문: Sha, Wang, Huang, Loquercio, Li, "Residual Copilot" (arXiv 2603.17016, 2026). 공개 코드 (Isaac Sim, xArm 조립) 는 돌리지 않고
방법만 옮겼다 (코드 복사 아님). 원 방법 요약:
  - 사람 대신 '조종사' (KNN 으로 사람 기록에서 가까운 상태의 행동을 꺼내는 대리 사람, 학습 중엔 잡음·지연을 섞음) 가 기본 행동 (절대 손끝 자세) 을 내고,
    잔차 정책이 [-1, 1] 행동을 낸다. 행동은 EMA (0.2) 로 거른 뒤 위치 ±3 cm · 회전 ±0.5 rad 로 늘려 기본 행동에 더한다.
  - 관측: 손끝 위치·자세, 고정/잡은 물체 기준 손끝 위치 (물체 자세 = 인식값 + 잡음), 손끝 속도, 기본 행동, 직전 잔차.
    비평자 (critic) 는 참값 물체 자세·관절각까지 보는 비대칭 구조.
  - 보상: 성공 +30 (처음 한 번), 실패로 끝남 −50 (시간 초과 포함), xy 정렬 (5 mm 안이면 +0.05 씩), 툴 기울기 −1.0·rad,
    접촉력 −0.2·clip((F−10)/20, 0, 1), 잔차 크기 −0.3·|a|/√d, 잔차 변화 −0.1·|a − a_prev|.
  - PPO (rl_games): γ 0.995, λ 0.95, lr 1e-4 (KL 0.008 적응), clip 0.2, horizon 128, mini_epochs 4, MLP 512-128-64 + LSTM 1024 (2 층).

우리 과제로 옮긴 것:
  - 기본 행동 = 조작자 (ReplayOperator: 사람 손 궤적 재생, 열린 고리) 의 손 변위 dpalm (3 차원). 우리 teleop 은 손 변위를 TCP 에 1:1 로 옮기고
    손 방향은 고정이라 잔차도 위치 3 차원뿐 (회전·그리퍼 없음). 손 변위 = 기본 dpalm + 0.03 m · EMA(행동).
  - 관측 (27): 실제 다리 끝 − 구멍, TCP − 구멍, 다리 축 (단위 벡터), 다리 기울기, 실측 관절 (6), 기본 행동이 가리키는 다리 끝 목표 − 구멍
    (= 시작 다리 끝 + 기본 dpalm), 기본 행동 속도, 직전 잔차, 다리–상판 접촉력, 에피소드 진행률.
    ⚠️ 다리 끝·구멍은 시뮬 참값 (우리 학습 정책들이 받는 것과 같은 특권 정보 — 원 논문의 물체 자세 입력에 해당, 잡음 없음).
    비평자도 같은 관측을 본다 (이미 참값이라 비대칭이 필요 없음).
  - 보상 (CopilotReward): 원 형태를 따르되 틈이 좁아 xy 정렬 기준 2 mm, 기울기 = 실제 다리 기울기, 접촉력 = leg_top_force,
    성공 = 처음 나사 맞물림, 실패 = 손상 · 기울기 > 10° · 상판 이동 > 10 mm (rollout_insert 의 성공 기준과 같음) 또는 시간 초과.
  - 망: MLP 512-128-64 (ELU), 행위자·비평자 따로. LSTM 은 뺐다 — 표본이 원 논문의 1/3 정도 (CPU MuJoCo 로 수백만 걸음) 라
    1024 짜리 LSTM 을 BPTT 로 학습하기엔 적고, 조종사가 열린 고리 재생이라 숨은 상태 (지연·잡음 게이트) 추정이 덜 필요하며,
    필요한 시간 맥락은 직전 잔차·기본 행동 속도·진행률 입력으로 넣었다.

쓰는 법 (데모 수집 조건으로):
    pol = load_copilot("~/casil/runs/exp007_copilot_gap0/best.pt")
    sim = E._sim("manual52", None)
    rollout_insert(sim, seed, env, aim_xy=..., funnel=EH.filter_kw("none"), servo_comp=E.COMP_WRIST_P,
                   operator=copilot_factory(sim, pol, lambda s, aim3: ReplayOperator(traj, aim3, i_stop=i_stop)))
"""
from __future__ import annotations

import math
import os

import numpy as np

from casil.teleop_sim.replay import FPS

EMA = 0.2              # 원 논문 ctrl.ema_factor
POS_LIM = 0.03         # m, 원 논문 pos_action_threshold (행동 1 = 3 cm)
OBS_DIM, ACT_DIM = 27, 3
OBS_VERSION = 1

# 보상 크기 (원 논문 assembly_tasks_cfg 값) 과 우리 과제용 기준
REW = dict(success=30.0, termination=50.0, smoothing=0.1, xy_align=0.05, action_norm=0.3, tilt=1.0, force=0.2,
           xy_align_m=0.002,          # 원 0.005 → 틈이 좁아 2 mm
           force_free_n=10.0, force_span_n=20.0,
           max_tilt_deg=10.0, max_top_moved_mm=10.0, timeout_is_failure=True)


class EpisodeEnd(Exception):
    """학습 중 에피소드가 끝났음 (성공·실패) — rollout_insert 밖으로 빠져나가는 용도."""

    def __init__(self, info):
        super().__init__(str(info))
        self.info = info


def read_state(sim):
    """보조자가 보는 시뮬 상태 (참값). 위치는 구멍 입구 기준 (m)."""
    from casil.teleop_sim.insert_task import leg_top_force
    hole = sim.hole_world(sim.hole_R)
    tip, ax, _ = sim.leg_pose()
    th = sim.threads[0]
    return dict(hole=hole, tip_rel=tip - hole, tcp_rel=sim.tcp_world("R")[0] - hole, axis=np.asarray(ax, float),
                tilt=float(np.arccos(np.clip(ax[2], -1.0, 1.0))), q=np.asarray(sim.q("R"), float), force=leg_top_force(sim),
                engaged=bool(th.engaged), damaged=bool(th.damaged))


def build_obs(st, base_tgt, base_vel, res, phase):
    """관측 27 차원. 위치 cm, 속도 dm/s 정도로 미리 맞춤 (그 위에 망 안의 이동 평균 정규화)."""
    return np.concatenate([100 * st["tip_rel"], 100 * st["tcp_rel"], st["axis"], [st["tilt"]], st["q"],
                           100 * np.asarray(base_tgt), 10 * np.asarray(base_vel), np.asarray(res),
                           [st["force"] / 20.0], [phase]]).astype(np.float32)


class CopilotReward:
    """원 논문 보상 (_get_rewards) 을 다리 꽂기에 맞춘 것. 매 프레임 '직전 행동이 만든 상태' 로 계산.
    반환: (보상, 끝?, 정보). 성공 = 처음 나사 맞물림 (손상 없을 때), 실패 = 손상 · 기울기 · 상판 이동."""

    def __init__(self, hole0_fn, cfg=None):
        self.c = dict(REW, **(cfg or {}))
        self.hole0_fn = hole0_fn
        self.terms = {}

    def __call__(self, st, res, res_prev, timeout=False):
        c = self.c
        hole0 = self.hole0_fn()
        lat = float(np.hypot(*st["tip_rel"][:2]))
        top_moved_mm = float(1000 * np.linalg.norm(st["hole"][:2] - hole0[:2]))
        F = st["force"]
        t = dict(xy_align=c["xy_align"] * float(lat < c["xy_align_m"]),
                 tilt=-c["tilt"] * st["tilt"],
                 force=-c["force"] * min(max(F - c["force_free_n"], 0.0) / c["force_span_n"], 1.0),
                 action_norm=-c["action_norm"] * float(np.linalg.norm(res)) / math.sqrt(len(res)),
                 smoothing=-c["smoothing"] * float(np.linalg.norm(np.asarray(res) - np.asarray(res_prev))))
        fail = None
        if st["damaged"]:
            fail = "damaged"
        elif np.degrees(st["tilt"]) > c["max_tilt_deg"]:
            fail = "tilt"
        elif top_moved_mm > c["max_top_moved_mm"]:
            fail = "top_moved"
        success = st["engaged"] and fail is None
        done = success or fail is not None
        if success:
            t["terminal"] = c["success"]
        elif fail is not None or (timeout and c["timeout_is_failure"]):
            t["terminal"] = -c["termination"]
            fail = fail or "timeout"
        self.terms = t
        return float(sum(t.values())), done or timeout, dict(success=bool(success), fail=fail, lat_mm=1000 * lat, top_moved_mm=top_moved_mm,
                                                             tilt_deg=float(np.degrees(st["tilt"])), force=F)


class CopilotOperator:
    """기본 조작자 (ReplayOperator 등) 를 감싸 매 프레임 (30 Hz) 잔차를 더한다.
    policy: obs (27,) → 행동 (3,) [-1, 1]. on_frame: 학습용 갈고리 (op, 상태) — 직전 행동의 보상 계산·끝내기 (EpisodeEnd) 를 여기서."""

    def __init__(self, base, sim, policy, ema=EMA, pos_lim=POS_LIM, on_frame=None):
        self.base, self.sim, self.policy = base, sim, policy
        self.ema, self.pos_lim, self.on_frame = float(ema), float(pos_lim), on_frame
        self.n = base.n
        self.k = 0
        self.res = np.zeros(ACT_DIM)           # EMA 거친 잔차 ([-1, 1] 단위) — 지금 적용 중
        self.res_prev = np.zeros(ACT_DIM)      # 그 직전 프레임 값 (잔차 변화 벌점용)
        self.start, self.d_prev = None, None
        self.log = []                          # 프레임별 (기본 dpalm, 잔차 m) — 분석용

    def state(self):
        return read_state(self.sim)

    def step(self, tip_rel):
        d = np.asarray(self.base.step(tip_rel), float)
        st = self.state()
        if self.start is None:
            self.start, self.d_prev = st["tip_rel"].copy(), d.copy()
        if self.on_frame is not None:
            self.on_frame(self, st)
        vel = (d - self.d_prev) * FPS
        self.d_prev = d.copy()
        obs = build_obs(st, self.start + d, vel, self.res, self.k / max(self.n, 1))
        a = np.clip(np.asarray(self.policy(obs), float).reshape(ACT_DIM), -1.0, 1.0)
        self.res_prev = self.res.copy()
        self.res = self.ema * a + (1.0 - self.ema) * self.res
        r = self.pos_lim * self.res
        self.log.append((d, r))
        self.k += 1
        return d + r

    def summary(self):
        if not self.log:
            return {}
        r = 1000 * np.array([x[1] for x in self.log])
        n = np.linalg.norm(r, axis=1)
        return dict(res_mm_med=float(np.median(n)), res_mm_max=float(n.max()), res_mm_end=[float(v) for v in r[-1]])


def copilot_factory(sim, policy, base_factory, **kw):
    """rollout_insert(operator=...) 에 넘길 함수. base_factory(seed, aim3) → 기본 조작자."""
    return lambda s, aim3: CopilotOperator(base_factory(s, aim3), sim, policy, **kw)


# ----------------------------------------------------------------------------------------------------------------------
# 행위자–비평자 망 (torch)
# ----------------------------------------------------------------------------------------------------------------------

def _torch():
    import torch
    return torch


def make_net(obs_dim=OBS_DIM, act_dim=ACT_DIM, hidden=(512, 128, 64), log_std0=math.log(0.3)):
    """행위자·비평자 MLP (ELU) 와 관측/가치 정규화를 담은 nn.Module.
    log_std0: 처음 탐색 표준편차 (행동 단위). 원 설정은 0 (σ = 1) 이지만 EMA 뒤에도 잔차 잡음이 ~6 mm 라 틈 2 mm 과제를 처음부터 망쳐
    0.3 (EMA 뒤 ~2 mm) 으로 낮췄다."""
    torch = _torch()
    nn = torch.nn

    class RunningMeanStd(nn.Module):
        def __init__(self, n):
            super().__init__()
            self.register_buffer("mean", torch.zeros(n, dtype=torch.float64))
            self.register_buffer("var", torch.ones(n, dtype=torch.float64))
            self.register_buffer("count", torch.tensor(1e-4, dtype=torch.float64))

        @torch.no_grad()
        def update(self, x):
            x = x.reshape(-1, self.mean.numel()).double()
            bm, bv, bc = x.mean(0), x.var(0, unbiased=False), x.shape[0]
            d, tot = bm - self.mean, self.count + bc
            self.mean += d * bc / tot
            self.var = (self.var * self.count + bv * bc + d ** 2 * self.count * bc / tot) / tot
            self.count = tot

        def norm(self, x, clip=5.0):
            return ((x - self.mean.float()) / torch.sqrt(self.var.float() + 1e-5)).clamp(-clip, clip)

        def denorm(self, x):
            return x * torch.sqrt(self.var.float() + 1e-5) + self.mean.float()

    def mlp(i, o):
        layers, d = [], i
        for h in hidden:
            layers += [nn.Linear(d, h), nn.ELU()]
            d = h
        layers.append(nn.Linear(d, o))
        return nn.Sequential(*layers)

    class CopilotNet(nn.Module):
        def __init__(self):
            super().__init__()
            self.cfg = dict(obs_dim=obs_dim, act_dim=act_dim, hidden=list(hidden), log_std0=log_std0, ema=EMA, pos_lim=POS_LIM,
                            obs_version=OBS_VERSION)
            self.obs_rms, self.ret_rms = RunningMeanStd(obs_dim), RunningMeanStd(1)
            self.pi, self.v = mlp(obs_dim, act_dim), mlp(obs_dim, 1)
            with torch.no_grad():                      # 처음엔 잔차 ≈ 0 (기본 조작자 그대로) 에서 출발
                self.pi[-1].weight.mul_(0.01); self.pi[-1].bias.zero_()
            self.log_std = nn.Parameter(torch.full((act_dim,), float(log_std0)))

        def forward(self, obs):
            x = self.obs_rms.norm(obs)
            return self.pi(x), self.v(x).squeeze(-1)      # 가치는 정규화된 값

        def dist(self, obs):
            mu, v = self(obs)
            return torch.distributions.Normal(mu, self.log_std.exp().expand_as(mu)), mu, v

    return CopilotNet()


class CopilotPolicy:
    """망을 감싸 numpy 관측 → numpy 행동. deterministic=True 면 평균 (평가·데모 수집), False 면 표본."""

    def __init__(self, net, deterministic=True, seed=0):
        self.torch = _torch()
        self.net, self.det = net.eval(), bool(deterministic)
        self.gen = self.torch.Generator().manual_seed(int(seed))

    def __call__(self, obs):
        torch = self.torch
        with torch.no_grad():
            mu, _ = self.net(torch.as_tensor(obs, dtype=torch.float32)[None])
            if not self.det:
                mu = mu + self.net.log_std.exp() * torch.randn(mu.shape, generator=self.gen)
        return mu[0].clamp(-1, 1).numpy()


def load_copilot(path, deterministic=True, threads=1):
    """체크포인트 (train_residual_copilot.py 가 저장) → CopilotPolicy. path=None 이면 학습 안 한 망 (잔차 ≈ 0).
    threads: torch CPU 스레드 수 (작업자 여러 개를 띄울 때 1 — 넘치면 서로 느려짐)."""
    torch = _torch()
    torch.set_num_threads(int(threads))
    if path is None:
        return CopilotPolicy(make_net(), deterministic)
    ck = torch.load(os.path.expanduser(path), map_location="cpu", weights_only=False)
    c = ck["cfg"]
    assert c.get("obs_version") == OBS_VERSION, c
    net = make_net(c["obs_dim"], c["act_dim"], tuple(c["hidden"]), c["log_std0"])
    net.load_state_dict(ck["model"])
    return CopilotPolicy(net, deterministic)
