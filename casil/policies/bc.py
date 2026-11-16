"""Phase 5: T1 상태 기반 BC 정책 (MLP + action chunk) — 데이터 로더·모델·MuJoCo 실행기.

관측 특징 (프레임당 31, 모두 비특권 — 실로봇에서 얻을 수 있는 양):
  양팔 관절 12, 그리퍼 개폐 2, 양 TCP 위치 6, 손목 토크 추정 2(joint6 서보 힘), 과제가 주는 추정 구멍 위치 3,
  TCP − 추정 구멍 6 (mm 정밀도가 필요한 상대 위치를 따로 정규화하기 위함).
  이력: 현재 + hist_stride 간격 과거 프레임 hist-1 개 (에피소드 시작 전은 첫 프레임 반복).
행동 (스텝당 14): 실제 서보 명령 ctrl − 현재 관절 (양팔 12, 잔차), 그리퍼 목표 2. chunk 개를 한 번에 예측.
  실행: env.integ 를 0 으로 두고 integrate=False → 액추에이터 명령 = 예측 ctrl (기록된 명령과 같은 층).
특권 정보(object_pose, 나사 상태)는 쓰지 않는다. 데이터는 schema 1.1 (관측-행동 정렬 개정) 파일만 받는다.
"""
from __future__ import annotations
import numpy as np
import h5py
import torch
import torch.nn as nn

ALIGN = "obs_t -> action over [t, t+dt)"
OBS_DIM, ACT_DIM = 31, 14


def frame_features(o):
    """o: 키 → (T, …) 배열 (데이터셋 이름). 반환 (T, 31) float32."""
    hole = o["task_hole_est"]
    tl, tr = o["left_ee_pose"][:, :3], o["right_ee_pose"][:, :3]
    return np.concatenate([o["left_joint_position"], o["right_joint_position"], o["left_gripper_position"][:, None],
                           o["right_gripper_position"][:, None], tl, tr, o["left_wrist_torque"][:, None],
                           o["right_wrist_torque"][:, None], hole, tl - hole, tr - hole], 1).astype(np.float32)


MEM_COLS = (27, 30)     # (TCP − 추정 구멍) z, 좌·우


def add_memory(F):
    """기억 특징 2 개: 에피소드 시작부터 지금까지 (TCP − 추정 구멍) z 의 최솟값 (좌·우). 고유수용 정보만으로 계산.
    근거 (2026-10-29 진단): BC 실패 12/12 가 맞물림 전 그리퍼 완전 열기 → 조인 뒤 놓기와 '끼우는 중'을 현재 0.2 s 만으로 구별 못함.
    조임이 끝난 뒤에는 손이 ~18 mm 더 내려간 기록이 남음."""
    return np.concatenate([F, np.minimum.accumulate(F[:, MEM_COLS], 0)], 1).astype(np.float32)


def action_targets(o, a):
    """(T, 14): 서보 명령 − 현재 관절, 그리퍼 목표."""
    return np.concatenate([a["left_arm_ctrl"] - o["left_joint_position"], a["right_arm_ctrl"] - o["right_joint_position"],
                           a["left_gripper_action"][:, None], a["right_gripper_action"][:, None]], 1).astype(np.float32)


def stack_history(F, hist, stride):
    """F (T, D) → (T, hist·D): [t, t−stride, …], 시작 전은 0 번 프레임."""
    T = len(F)
    idx = np.arange(T)[:, None] - stride * np.arange(hist)[None, :]
    return F[np.clip(idx, 0, None)].reshape(T, -1)


class ChunkDataset(torch.utils.data.Dataset):
    """성공한 sim 전문가 에피소드에서 (이력 관측, 다음 chunk 행동) 샘플. 정규화 통계는 train 에서만."""
    STD_FLOOR = 1e-3

    def __init__(self, path, split, hist=3, stride=5, chunk=16, stats=None, only_success=True, memory=False, phase=False):
        X, Y, P = [], [], []
        self.phase = phase
        with h5py.File(path, "r") as f:
            for ep_id, g in f["episodes"].items():
                at = g.attrs
                if at["split"] != split or at["source_type"] != "sim_expert":
                    continue
                if only_success and str(at["success"]).lower() != "true":
                    continue
                if at.get("action_alignment") != ALIGN:
                    raise ValueError(f"{ep_id}: action_alignment 가 '{ALIGN}' 아님 (schema 1.0 파일은 행동이 한 칸 늦음)")
                o = {k: v[:] for k, v in g["observations"].items() if isinstance(v, h5py.Dataset)}
                a = {k: v[:] for k, v in g["actions"].items()}
                F, A = frame_features(o), action_targets(o, a)
                if memory:
                    F = add_memory(F)
                T = len(F)
                idx = np.minimum(np.arange(T)[:, None] + np.arange(chunk)[None, :], T - 1)   # 끝은 마지막 행동 반복
                X.append(stack_history(F, hist, stride)); Y.append(A[idx])
                if phase:
                    if "labels" not in g:
                        raise ValueError(f"{ep_id}: labels/expert_phase 없음 (데이터셋 v3 이상 필요)")
                    P.append(g["labels"]["expert_phase"][:].astype(np.int64))
        if not X:
            raise ValueError(f"split={split}: 에피소드 없음")
        self.n_episodes = len(X)
        self.X, self.Y = np.concatenate(X), np.concatenate(Y)
        if stats is None:
            X64, Y64 = self.X.astype(np.float64), self.Y.reshape(-1, ACT_DIM).astype(np.float64)
            stats = dict(x_mean=X64.mean(0), x_std=np.maximum(X64.std(0), self.STD_FLOOR),
                         y_mean=Y64.mean(0), y_std=np.maximum(Y64.std(0), self.STD_FLOOR))
            stats = {k: v.astype(np.float32) for k, v in stats.items()}
        self.stats = stats
        self.Xn = torch.from_numpy((self.X - stats["x_mean"]) / stats["x_std"])
        self.Yn = torch.from_numpy((self.Y - stats["y_mean"]) / stats["y_std"])
        self.P = torch.from_numpy(np.concatenate(P)) if phase else None

    def __len__(self):
        return len(self.Xn)

    def __getitem__(self, i):
        if self.P is not None:
            return self.Xn[i], self.Yn[i], self.P[i]
        return self.Xn[i], self.Yn[i]


N_PHASES = 4                                    # casil.tasks.t1_twist_leg.PHASES: insert, twist, regrasp, release
# 허용 단계 전이 (전문가 구조): 끼우기 → 조이기 ⇄ 재파지 → 놓기. 놓기는 조이기에서만.
ALLOWED = {0: (0, 1), 1: (1, 2, 3), 2: (2, 1), 3: (3,)}


class PhaseChunkMLP(nn.Module):
    """단계 조건부 정책: 분류기(관측 이력 → 단계 확률) + 행동 정책(관측 이력 ⊕ 단계 one-hot → 행동 chunk).
    학습: 행동 정책에는 전문가 단계(정답)를 넣고, 분류기는 교차 엔트로피로 따로 학습. 실행: 분류기 + 전이 규칙으로 단계 추정."""

    def __init__(self, in_dim, chunk, width=512, depth=4, dropout=0.1, cls_width=256):
        super().__init__()
        self.actor = ChunkMLP(in_dim + N_PHASES, chunk, width, depth, dropout)
        self.cls = nn.Sequential(nn.Linear(in_dim, cls_width), nn.LayerNorm(cls_width), nn.GELU(), nn.Dropout(dropout),
                                 nn.Linear(cls_width, cls_width), nn.LayerNorm(cls_width), nn.GELU(), nn.Linear(cls_width, N_PHASES))
        self.chunk = chunk

    def act(self, x, p):
        return self.actor(torch.cat([x, nn.functional.one_hot(p, N_PHASES).float()], 1))


class ChunkMLP(nn.Module):
    def __init__(self, in_dim, chunk, width=512, depth=4, dropout=0.1):
        super().__init__()
        layers, d = [], in_dim
        for _ in range(depth):
            layers += [nn.Linear(d, width), nn.LayerNorm(width), nn.GELU(), nn.Dropout(dropout)]
            d = width
        layers.append(nn.Linear(d, chunk * ACT_DIM))
        self.net, self.chunk = nn.Sequential(*layers), chunk

    def forward(self, x):
        return self.net(x).view(-1, self.chunk, ACT_DIM)


# ---------------- MuJoCo 실행
ARM_OF = {"left": "L", "right": "R"}


def live_frame(task):
    """env 현재 상태 → 데이터셋과 같은 키의 (1, …) 배열."""
    env = task.env; d = env.data
    o = {}
    for s, a in ARM_OF.items():
        p, _ = env.tcp_pose(a)
        o[f"{s}_joint_position"] = d.qpos[env.qadr[a]][None].copy()
        o[f"{s}_gripper_position"] = np.array([d.qpos[task.j7[a]]])
        o[f"{s}_ee_pose"] = np.r_[p, np.zeros(4)][None]
        o[f"{s}_wrist_torque"] = np.array([env.wrist_torque_est(a)])
    o["task_hole_est"] = task.info["hole_est"][None].copy()
    return o


def apply_action(env, a14, q_now):
    """a14: [ctrl−q 좌6, 우6, 그리퍼 좌, 우] → 액추에이터 명령 (적분 0·고정)."""
    for k, (s, a) in enumerate(ARM_OF.items()):
        env.integ[a][:] = 0.0
        env.set_target(a, q_now[s] + a14[6 * k:6 * k + 6], grip=float(a14[12 + k]), integrate=False)


class BCRunner:
    """학습된 ChunkMLP 로 T1 에피소드 실행. execute = chunk 중 앞 몇 스텝을 열린 고리로 실행 후 재추론.
    temporal_ens > 0 이면 매 스텝 추론 + 겹치는 chunk 예측을 exp(−k·age) 가중 평균 (ACT 방식)."""

    def __init__(self, ckpt, device="cpu", execute=4, temporal_ens=0.0, switch_k=3, switch_k_release=None):
        c = torch.load(ckpt, map_location=device, weights_only=False)
        self.cfg, self.stats = c["cfg"], c["stats"]
        self.memory = bool(self.cfg.get("memory", False))
        self.phased = bool(self.cfg.get("phase", False))
        in_dim = self.cfg.get("frame_dim", OBS_DIM) * self.cfg["hist"]
        if self.phased:
            self.model = PhaseChunkMLP(in_dim, self.cfg["chunk"], self.cfg["width"], self.cfg["depth"], 0.0).to(device)
        else:
            self.model = ChunkMLP(in_dim, self.cfg["chunk"], self.cfg["width"], self.cfg["depth"], 0.0).to(device)
        self.model.load_state_dict(c["model"]); self.model.eval()
        self.device, self.execute, self.ens = device, execute, temporal_ens
        self.switch_k = switch_k
        # 놓기(3) 전환만 따로: val 진단(2026-10-29)에서 단계 조건부 실패 대부분이 잠기기 전 놓기 → 더 오래 확인
        self.switch_k_release = switch_k if switch_k_release is None else switch_k_release
        self.phase_log = []

    @torch.no_grad()
    def predict(self, frames):
        F = np.concatenate(frames)                                    # (t+1, 31) 지금까지 프레임
        if self.memory:
            F = add_memory(F)
        h, s = self.cfg["hist"], self.cfg["stride"]
        idx = np.clip(len(F) - 1 - s * np.arange(h), 0, None)
        x = (F[idx].reshape(1, -1) - self.stats["x_mean"]) / self.stats["x_std"]
        xt = torch.from_numpy(x.astype(np.float32)).to(self.device)
        if self.phased:
            self._update_phase(torch.softmax(self.model.cls(xt), 1)[0].cpu().numpy())
            y = self.model.act(xt, torch.tensor([self.cur], device=self.device))[0].cpu().numpy()
        else:
            y = self.model(xt)[0].cpu().numpy()
        return y * self.stats["y_std"] + self.stats["y_mean"]          # (chunk, 14)

    def _update_phase(self, prob):
        """허용 전이 중 가장 확률 높은 단계가 현재와 다르고 switch_k 번 연속이면 전환 (오판 한 번으로 놓기 동작에 들어가지 않게)."""
        cand = max(ALLOWED[self.cur], key=lambda p: prob[p])
        if cand != self.cur:
            self._cnt = self._cnt + 1 if cand == self._cand else 1
            self._cand = cand
            if self._cnt >= (self.switch_k_release if cand == 3 else self.switch_k):
                self.cur, self._cnt, self._switched = cand, 0, True
        else:
            self._cnt = 0
        self.phase_log.append(self.cur)

    def run(self, task, seed, max_time=40.0, ctrl_dt=0.02):
        env = task.env
        task.reset(seed)
        steps = int(round(ctrl_dt / env.model.opt.timestep))
        frames, plan, k, preds = [], None, 0, []
        self.cur, self._cnt, self._cand, self._switched, self.phase_log = 0, 0, None, False, []
        n = int(round(max_time / ctrl_dt))
        for t in range(n):
            o = live_frame(task)
            frames.append(frame_features(o))
            if self.ens > 0:
                p_new = self.predict(frames)
                if self._switched:                                     # 단계가 바뀌면 이전 단계 예측은 버림
                    preds, self._switched = [], False
                preds.append((t, p_new))
                preds = [(t0, p) for t0, p in preds if t - t0 < len(p)]
                w = np.array([np.exp(-self.ens * (t - t0)) for t0, _ in preds])   # 오래된 예측일수록 가중 큼(ACT 원식)
                a = sum(wi * p[t - t0] for wi, (t0, p) in zip(w[::-1], preds)) / w.sum()
            else:
                if plan is None or k >= self.execute:
                    plan, k = self.predict(frames), 0
                a = plan[k]; k += 1
            apply_action(env, a, {s: o[f"{s}_joint_position"][0] for s in ARM_OF})
            env.step(steps)
            if task.thread.damaged:
                break
        return env.data.time - task.t0
