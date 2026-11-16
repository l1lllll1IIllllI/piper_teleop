"""토크 검증용 공통 시간축 (2026-11-03, exp006 E).

열 (같은 이름을 시뮬·실기에 씀, 없는 값은 NaN):
  t            s (시뮬: 에피소드 시각, 실기: 로봇 단조 시계)
  arm, hole
  cmd6_orig    정책이 낸 손목(joint6) 명령 (시뮬: 잔차 Δq6 rad / 실기: 절대 목표 q6 rad)
  cmd6_applied 안전층·감독을 지난 뒤 명령 (같은 단위)
  corr6        |applied − orig|
  intervened   0/1
  tau_pred_orig     원래 명령이면 생길 손목 토크 예측 (시뮬 서보 모델 kp6·Δq6 − kv6·ω6; 실기: PC 가 보낸 pred_wrist_tau, 없으면 NaN)
  tau_pred_applied  적용 명령의 예측 (시뮬만)
  tau_wrist_obs     관측 손목 토크 (시뮬: joint6 서보 힘 N·m / 실기: SDK effort 원값, 단위 미확정)
  tau_thread_sim    나사 토크 — 시뮬 진단(특권) N·m. 실기에는 없음
  tau_thread_real   나사 토크 실측 — 외부 계측기 기록을 시각 맞춰 붙일 때만 (현재 없음)
  f_axial_sim, engaged, locked  시뮬 진단
"""
from __future__ import annotations
import json
import numpy as np

COLS = ["t", "arm", "hole", "cmd6_orig", "cmd6_applied", "corr6", "intervened", "tau_pred_orig", "tau_pred_applied", "tau_wrist_obs",
        "tau_thread_sim", "tau_thread_real", "f_axial_sim", "engaged", "locked"]
ARM_HOLES = {"L": (0, 2), "R": (1, 3)}          # T4 구멍 번호: 0 L 가까운, 1 R 가까운, 2 L 먼, 3 R 먼


class SimTimelineSafety:
    """casil.control.skill_safety 의 필터를 감싸 틱마다 기록 (동작은 원래 필터와 같음)."""

    def __init__(self, inner, env, rows):
        self.inner, self.env, self.rows = inner, env, rows
        self.locked_at_start = set()

    def reset(self):
        self.inner.reset()
        self.locked_at_start = {k for k, th in enumerate(self.env.threads) if getattr(th, "locked", False)}

    def stats(self):
        return self.inner.stats()

    def filter(self, env, a, dq_ref):
        dq, info = self.inner.filter(env, a, dq_ref)
        kp, kv = self.inner.kp[a], self.inner.kv[a]
        w = float(env.data.qvel[env.dadr[a][5]])
        best = None
        for k, th in enumerate(env.threads):
            if k // 4 in ARM_HOLES[a] and k not in self.locked_at_start and (th.engaged or getattr(th, "locked", False)):
                d = th.last.get("depth", -1.0) if th.last else -1.0
                if best is None or d > best[0]:
                    best = (d, k, th)
        th = best[2] if best else None
        last = th.last if th is not None else {}
        self.rows.append(dict(t=float(env.data.time), arm=a, hole=(best[1] // 4) if best else -1,
                              cmd6_orig=float(dq_ref[5]), cmd6_applied=float(dq[5]), corr6=float(info.get("corr", 0.0)),
                              intervened=int(bool(info.get("intervened"))), tau_pred_orig=kp * float(dq_ref[5]) - kv * w,
                              tau_pred_applied=kp * float(dq[5]) - kv * w, tau_wrist_obs=float(info.get("tau", np.nan)),
                              tau_thread_sim=float(last.get("tau", np.nan)) if last else np.nan, tau_thread_real=np.nan,
                              f_axial_sim=float(last.get("f_axial", np.nan)) if last else np.nan,
                              engaged=int(bool(th is not None and th.engaged)), locked=int(bool(th is not None and getattr(th, "locked", False)))))
        return dq, info


def from_run_jsonl(path, joint=5):
    """D 실행기 기록 → 같은 열 (실기·dry-run). 나사 토크 열은 비움."""
    rows = []
    for line in open(path, encoding="utf-8"):
        x = json.loads(line)
        orig = x.get("cmd_orig"); app = (x.get("cmd_applied") or {}).get("q")
        eff = x.get("effort_obs")
        rows.append(dict(t=x["t_mono"], arm="single", hole=-1, cmd6_orig=orig[joint] if orig else np.nan, cmd6_applied=app[joint] if app else np.nan,
                         corr6=abs(app[joint] - orig[joint]) if (orig and app) else np.nan,
                         intervened=int(x.get("decision") in ("hold", "stopped") or any(not a.get("accepted") for a in (x.get("actions") or []))),
                         tau_pred_orig=x.get("pred_wrist_tau") if x.get("pred_wrist_tau") is not None else np.nan, tau_pred_applied=np.nan,
                         tau_wrist_obs=eff[joint] if eff else np.nan, tau_thread_sim=np.nan, tau_thread_real=np.nan, f_axial_sim=np.nan,
                         engaged=-1, locked=-1))
    return rows


def save_csv(path, rows):
    with open(path, "w", encoding="utf-8") as f:
        f.write(",".join(COLS) + "\n")
        for r in rows:
            f.write(",".join("" if (isinstance(r[c], float) and np.isnan(r[c])) else str(r[c]) for c in COLS) + "\n")
