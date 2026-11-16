"""T4 기술 단위 BC (2026-10-31): 한 팔이 다리 하나를 '넣기 → 조이기 → 놓기' 하는 구간만 학습한 상태 기반 정책.

T4 (casil/tasks/t4_four_legs.py) 에서 스크립트 전문가 ScriptedTwister.run(job) 이 차지하던 자리를 그대로 대신한다
(집기·운반·실패 다리 치우기·평가는 T4 그대로). 다른 팔은 같은 시각에 자기 다리를 다루므로 정책은 자기 팔만 본다.

관측 (프레임당 23, 모두 비특권 — 실로봇에서 얻을 수 있는 양):
  자기 팔 관절 6, 그리퍼 손가락 위치 1, TCP 위치 3, 손목 토크 추정 1(joint6 서보 힘), 과제가 주는 추정 구멍 위치 3,
  TCP − 추정 구멍 3, 지그에서 잰 손 좌표계 다리 치우침 2(없으면 0), 지그에서 잰 쥔 길이 1, 팔 one-hot 2 (L, R), 가까운 구멍 플래그 1.
  이력: 현재 + stride 간격 과거 프레임 hist−1 개 (구간 시작 전은 첫 프레임 반복) — T1 BC(casil/policies/bc.py) 와 같은 방식.
행동 (스텝당 7): 실제 서보 명령 ctrl − 현재 관절 (자기 팔 6, 잔차) + 그리퍼 명령 1. chunk 개를 한 번에 예측.
  실행: env.integ[팔] 을 0 으로 두고 integrate=False → 액추에이터 명령 = 예측 ctrl (기록된 명령과 같은 층, T1 과 동일).
종료 (비특권): 그리퍼 명령이 열림(≥ done_open) 이고 TCP 가 구간 중 최저 높이보다 done_lift 이상 올라오면 '놓기 완료'.
  (전문가 놓기 = 0.035 로 열고 4 cm 들기. 재파지도 0.035 로 열지만 들지 않음.) 상한 시간(job.cfg.max_time) 넘으면 timeout.
  손상(thread.damaged) 중단은 전문가 _abort 와 같은 조건 (특권이지만 전문가와 동일 — 평가 조건 맞추기 위함).
특권 정보(실제 구멍·나사 상태·접촉)는 관측에 쓰지 않는다. 데이터셋은 casil/datasets/t4_skill.py (schema t4_skill 1.0).
입력 어블레이션 (2026-11-01): 학습 cfg["drop_feats"] (FEAT_NAMES 이름 목록) 의 열을 데이터셋·정규화 통계·실행기에서 함께 뺀다 (feat_keep_idx).
  데이터셋 파일은 그대로 23 열이고, 모델 입력 차원만 hist·(23 − 제거 수) 가 된다.
"""
from __future__ import annotations
import os
import numpy as np
import h5py
import torch
import torch.nn as nn

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
FEAT_NAMES = ([f"q{i + 1}" for i in range(6)] + ["grip_pos", "tcp_x", "tcp_y", "tcp_z", "wrist_tau",
              "hole_x", "hole_y", "hole_z", "rel_x", "rel_y", "rel_z", "tip_off_x", "tip_off_y", "grasp_off", "arm_L", "arm_R", "near"])
ACT_NAMES = [f"dq{i + 1}" for i in range(6)] + ["grip_cmd"]
OBS_DIM, ACT_DIM = len(FEAT_NAMES), len(ACT_NAMES)
ARM_IDX = {"L": 0, "R": 1}
ALIGN = "obs_t -> action over [t, t+dt)"
PHASES = ("insert", "twist", "regrasp", "release")       # ScriptedTwister.label 과 같은 순서


def skill_frame(env, arm, hole_est, tip_offset, grasp_off, near):
    """env 현재 상태 → (23,) float32. hole_est (3,), tip_offset (2,) 또는 None, grasp_off float, near bool."""
    d = env.data
    q = np.asarray(d.qpos[env.qadr[arm]], float)
    j7 = env.model.jnt_qposadr[env.model.joint(f"{arm}/joint7").id]
    p, _ = env.tcp_pose(arm)
    hole = np.asarray(hole_est, float)[:3]
    toff = np.zeros(2) if tip_offset is None else np.asarray(tip_offset, float)[:2]
    onehot = np.zeros(2); onehot[ARM_IDX[arm]] = 1.0
    return np.concatenate([q, [float(d.qpos[j7])], p, [env.wrist_torque_est(arm)], hole, p - hole, toff,
                           [float(grasp_off)], onehot, [1.0 if near else 0.0]]).astype(np.float32)


def feat_keep_idx(drop_feats=()):
    """입력 어블레이션 (2026-11-01): FEAT_NAMES 중 drop_feats 를 뺀 열 인덱스. 데이터셋(정규화 통계 포함)·실행기가 같은 함수를 쓴다.
    예 ("wrist_tau",) 손목 토크 제거, ("tip_off_x", "tip_off_y", "grasp_off") 지그 측정 제거. 모르는 이름은 오류."""
    drop = tuple(drop_feats or ())
    bad = set(drop) - set(FEAT_NAMES)
    if bad:
        raise ValueError(f"drop_feats 에 없는 관측 이름: {sorted(bad)} (가능: {FEAT_NAMES})")
    return np.array([i for i, n in enumerate(FEAT_NAMES) if n not in drop], int)


def stack_history(F, hist, stride):
    """F (T, D) → (T, hist·D): [t, t−stride, …], 시작 전은 0 번 프레임."""
    T = len(F)
    idx = np.arange(T)[:, None] - stride * np.arange(hist)[None, :]
    return F[np.clip(idx, 0, None)].reshape(T, -1)


def is_done(grip_cmd, z, z_min, done_open=0.03, done_lift=0.03):
    """놓기 완료 판정 (비특권): 그리퍼 명령 열림 & 구간 최저 높이보다 들림."""
    return bool(grip_cmd >= done_open and z >= z_min + done_lift)


class SkillChunkDataset(torch.utils.data.Dataset):
    """t4_skill h5 의 (split, 성공) 구간에서 (이력 관측, 다음 chunk 행동) 샘플. 정규화 통계는 train 에서만."""
    STD_FLOOR = 1e-3

    def __init__(self, path, split, hist=3, stride=5, chunk=16, stats=None, only_success=True, arms=("L", "R"), drop_feats=()):
        X, Y, self.n_segments = [], [], 0
        self.keep = feat_keep_idx(drop_feats)                  # 관측 열 선택 (입력 어블레이션; 기본 23 열 모두)
        with h5py.File(path, "r") as f:
            if f.attrs.get("action_alignment") != ALIGN:
                raise ValueError(f"action_alignment 가 '{ALIGN}' 아님")
            for sid, g in f["segments"].items():
                at = g.attrs
                if at["split"] != split or at["arm"] not in arms:
                    continue
                if only_success and not bool(at["success"]):
                    continue
                F, A = g["obs"][:].astype(np.float32), g["act"][:].astype(np.float32)
                if F.shape[1] != OBS_DIM or A.shape[1] != ACT_DIM:
                    raise ValueError(f"{sid}: obs/act 차원 {F.shape[1]}/{A.shape[1]} ≠ {OBS_DIM}/{ACT_DIM}")
                F = F[:, self.keep]
                T = len(F)
                idx = np.minimum(np.arange(T)[:, None] + np.arange(chunk)[None, :], T - 1)      # 끝은 마지막 행동 반복
                X.append(stack_history(F, hist, stride)); Y.append(A[idx])
                self.n_segments += 1
        if not X:
            raise ValueError(f"split={split}: 구간 없음")
        self.X, self.Y = np.concatenate(X), np.concatenate(Y)
        if stats is None:
            X64, Y64 = self.X.astype(np.float64), self.Y.reshape(-1, ACT_DIM).astype(np.float64)
            stats = dict(x_mean=X64.mean(0), x_std=np.maximum(X64.std(0), self.STD_FLOOR),
                         y_mean=Y64.mean(0), y_std=np.maximum(Y64.std(0), self.STD_FLOOR))
            stats = {k: v.astype(np.float32) for k, v in stats.items()}
        self.stats = stats
        self.Xn = torch.from_numpy((self.X - stats["x_mean"]) / stats["x_std"])
        self.Yn = torch.from_numpy((self.Y - stats["y_mean"]) / stats["y_std"])

    def __len__(self):
        return len(self.Xn)

    def __getitem__(self, i):
        return self.Xn[i], self.Yn[i]


class SkillChunkMLP(nn.Module):
    def __init__(self, in_dim, chunk, act_dim=ACT_DIM, width=512, depth=4, dropout=0.1):
        super().__init__()
        layers, d = [], in_dim
        for _ in range(depth):
            layers += [nn.Linear(d, width), nn.LayerNorm(width), nn.GELU(), nn.Dropout(dropout)]
            d = width
        layers.append(nn.Linear(d, chunk * act_dim))
        self.net, self.chunk, self.act_dim = nn.Sequential(*layers), chunk, act_dim

    def forward(self, x):
        return self.net(x).view(-1, self.chunk, self.act_dim)


class SkillRunner:
    """학습된 SkillChunkMLP 로 T4 의 다리 한 개 구간 실행 — ScriptedTwister.run(job) 과 같은 호출 규약 (job = LegJob).
    temporal_ens > 0: 매 스텝 추론 + 겹치는 chunk 예측을 exp(−k·age) 가중 평균 (ACT 방식, T1 BC 의 held-out 프로토콜).
    그 외: chunk 앞 execute 스텝을 열린 고리로 실행 후 재추론."""

    def __init__(self, ckpt, ens=0.1, execute=4, device="cpu", done_open=0.03, done_lift=0.03, torch_threads=1, grip_modes=None, infer_kw=None,
                 safety=None):
        # infer_kw: 체크포인트 cfg 중 추론에만 쓰이는 값 덮어쓰기 (예 diffusion 의 ddim_steps·x0_clip). 가중치·구조에는 영향 없음.
        # safety (2026-11-02): 안전층 사양 dict (casil/control/skill_safety.py make_safety, 예 {"kind": "hand_force_cbf", "f_cap": 20, "gamma": 1.0}).
        #  정책이 낸 관절 잔차 명령 act[:6] 을 서보에 주기 직전에 필터가 보정 (그리퍼 명령은 그대로). None = 없음 (이전 동작).
        #  구간 통계(스텝·개입 횟수·최대 추정 힘·최소 h·보정량)는 ev["safety_*"] 로 반환.
        # grip_modes: 예 [0.0, 0.012, 0.035] — 그리퍼 명령을 가장 가까운 값으로 양자화 (전문가는 세게/가볍게/열림 세 값만 씀).
        #  근거 (2026-10-31 val seed 500000 추적): 가까운 구멍에서 chunk·앙상블 평균이 열림(0.035)과 조임(0)의 중간값 0.005–0.011 을 내
        #  다리가 손 안에서 미끄러져 조이기가 진행되지 않음. None = 양자화 없음 (연속 명령 그대로).
        if torch_threads:
            torch.set_num_threads(int(torch_threads))
        path = ckpt if os.path.isabs(ckpt) else os.path.join(ROOT, ckpt)
        c = torch.load(path, map_location=device, weights_only=False)
        self.cfg, self.stats = dict(c["cfg"]), c["stats"]
        if infer_kw:
            bad = set(infer_kw) - {"ddim_steps", "x0_clip"}
            if bad:
                raise ValueError(f"infer_kw 는 추론 전용 키만 허용: {bad}")
            self.cfg.update(infer_kw)
        from casil.policies.skill_arch import build_model, predict_chunk         # 구조 어블레이션: cfg["arch"] (없으면 mlp)
        self.keep = feat_keep_idx(self.cfg.get("drop_feats", ()))               # 입력 어블레이션: 학습 때 뺀 열을 실행에서도 뺌
        self.model = build_model(self.cfg, len(self.keep), ACT_DIM, dropout=0.0).to(device)
        self.model.load_state_dict(c["model"]); self.model.eval()
        self._predict_chunk = predict_chunk
        self.device, self.ens, self.execute = device, float(ens), int(execute)
        self.done_open, self.done_lift = done_open, done_lift
        self.ckpt = path
        self.trace = False                      # True 면 ev["trace"] = dict(obs (T,23), act (T,7)) 기록 (진단용)
        self.grip_modes = None if grip_modes is None else np.asarray(grip_modes, float)
        self.safety_spec, self._safety = (dict(safety) if safety else None), None     # 필터는 env 가 필요해 첫 run 에서 생성

    @torch.no_grad()
    def predict(self, frames):
        F = np.stack(frames)
        h, s = self.cfg["hist"], self.cfg["stride"]
        idx = np.clip(len(F) - 1 - s * np.arange(h), 0, None)
        x = (F[idx][:, self.keep].reshape(1, -1) - self.stats["x_mean"]) / self.stats["x_std"]
        y = self._predict_chunk(self.model, self.cfg, torch.from_numpy(x.astype(np.float32)).to(self.device))
        return y * self.stats["y_std"] + self.stats["y_mean"]                 # (chunk, 7)

    def run(self, task):
        env, a, dt = task.env, task.cfg.arm, task.cfg.ctrl_dt
        steps = int(round(dt / env.model.opt.timestep))
        info = task.info if isinstance(task.info, dict) else {}
        hole, toff, off = info["hole_est"], info.get("tip_offset_hand"), task.grasp_offset()
        near = task.cfg.hole in (0, 1)
        ev = dict(phase="policy", expert_inserted=None, search_steps=None, regrasps=None, tight_detected=None, t_tight=None, policy_steps=0)
        frames, preds, plan, k, z_min, t = [], [], None, 0, np.inf, 0
        acts = []
        if self.safety_spec and self._safety is None:
            from casil.control.skill_safety import make_safety
            self._safety = make_safety(env, self.safety_spec)
        if self._safety is not None:
            self._safety.reset()
        while env.data.time - task.t0 <= task.cfg.max_time:
            frames.append(skill_frame(env, a, hole, toff, off, near))
            if self.ens > 0:
                preds.append((t, self.predict(frames)))
                preds = [(t0, p) for t0, p in preds if t - t0 < len(p)]
                w = np.array([np.exp(-self.ens * (t - t0)) for t0, _ in preds])
                act = sum(wi * p[t - t0] for wi, (t0, p) in zip(w[::-1], preds)) / w.sum()
            else:
                if plan is None or k >= self.execute:
                    plan, k = self.predict(frames), 0
                act = plan[k]; k += 1
            if self.grip_modes is not None:
                act = np.array(act, float); act[6] = self.grip_modes[np.argmin(np.abs(self.grip_modes - act[6]))]
            if self._safety is not None:                                        # 안전층: 관절 잔차 명령만 보정 (그리퍼 그대로)
                act = np.array(act, float); act[:6], _ = self._safety.filter(env, a, act[:6])
            q_now = np.asarray(env.data.qpos[env.qadr[a]], float).copy()
            if self.trace:
                acts.append(np.asarray(act, np.float32).copy())
            env.integ[a][:] = 0.0
            env.set_target(a, q_now + act[:6], grip=float(act[6]), integrate=False)
            env.step(steps)
            t += 1
            z = env.tcp_pose(a)[0][2]
            z_min = min(z_min, z)
            if task.thread.damaged:
                ev["phase"] = "damaged"
                break
            if is_done(float(act[6]), z, z_min, self.done_open, self.done_lift):
                ev["phase"] = "done"
                break
        else:
            ev["phase"] = "timeout"
        ev["policy_steps"] = t
        if self._safety is not None:
            ev.update(self._safety.stats())
        if self.trace:
            ev["trace"] = dict(obs=np.stack(frames) if frames else np.zeros((0, OBS_DIM), np.float32), act=np.stack(acts) if acts else np.zeros((0, ACT_DIM), np.float32))
        return ev
