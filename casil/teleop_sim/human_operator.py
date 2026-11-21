"""사람 동작 조작자 (exp007, 2026-11-16) — 합성 조작자 VisualOperator 자리에 실제 사람 손 궤적을 넣는다.

궤적: 실제 사람이 뻗어서 멈춘 동작 하나 (끝점 기준 상대 위치, m, 30 Hz). 출처는 둘:
  - hw_measure 실제 조종 기록 (RealSense + MediaPipe → 원본 teleop 명령, analysis_scripts/extract_human_reaches.py)
  - (예정) IKEA-ASM 다리 맞추기 구간 (사람 손목 궤적)
사상: 크기는 바꾸지 않는다 (사람 속도·멈칫거림·떨림을 mm 그대로). 사람 궤적의 '끝에서 거리 D 인 곳' 부터만 쓴다
  (D = 에피소드 시작 다리 끝 → 조준점 거리). 그 구간의 시작→끝 방향을 시작→조준점 방향으로 최소 회전으로 돌려 끝점이 조준점에 오게 한다.
  사람 궤적이 D 보다 짧으면 전체를 쓰고 크기를 D 에 맞춘다 (scaled=True 로 표시).
열린 고리: 사람은 시뮬 다리 끝을 보지 않는다 (궤적 재생). 조준 오차 e 는 '사람이 멈춘 점의 구멍 축 옆 오차' 로 정해 넣는다.
궤적이 끝나면 마지막 손 위치에 머문다.
"""
from __future__ import annotations

import numpy as np

from casil.teleop_sim.replay import FPS


def _rot_between(u, w):
    """u 방향을 w 방향으로 보내는 최소 회전 (Rodrigues)."""
    u, w = u / np.linalg.norm(u), w / np.linalg.norm(w)
    v, c = np.cross(u, w), float(u @ w)
    if c < -1 + 1e-9:                                   # 반대 방향: u 에 수직인 축으로 180°
        a = np.cross(u, [1.0, 0, 0]) if abs(u[0]) < 0.9 else np.cross(u, [0, 1.0, 0])
        a /= np.linalg.norm(a)
        return 2 * np.outer(a, a) - np.eye(3)
    V = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + V + V @ V / (1 + c)


class ReplayOperator:
    HOLD = int(round(0.4 * FPS))     # extract_human_reaches.HOLD_S 와 같게

    def __init__(self, traj, aim, t_total=12.0, i_stop=None):
        """traj: (N, 3) 끝점 기준 사람 궤적. aim: 조준점 (구멍 입구 기준, m). i_stop: 사람이 멈춘 프레임 (없으면 끝점에 가장 먼저 닿은 곳)."""
        self.traj, self.aim = np.asarray(traj, float), np.asarray(aim, float)
        self.n = int(round(t_total * FPS))
        self.i_stop = len(self.traj) - 1 if i_stop is None else int(i_stop)
        # 멈춘 뒤 HOLD 만 남김: 그 뒤 꼬리에서 사람이 다시 움직인 기록이 있어 (끝점이 조준점에서 최대 수 cm 벗어남, 2026-11-16 확인) 자름.
        # 끝점 (0) = 이 HOLD 구간의 평균이라 여기서의 떨림은 그대로 남는다.
        self.traj = self.traj[: self.i_stop + self.HOLD]
        self.k, self.path = 0, None
        self.info = {}

    def _plan(self, start):
        w = self.aim - start
        D = float(np.linalg.norm(w))
        r = np.linalg.norm(self.traj[: self.i_stop + 1], axis=1)
        idx = np.flatnonzero(r >= D)
        i0 = int(idx[-1]) if len(idx) else 0            # 끝에서 거리 D 이상인 마지막 프레임 → 그 뒤가 '마지막 D'
        seg = self.traj[i0:]
        u = -seg[0]                                      # 구간 시작 → 끝점 (끝점 = 0)
        R = _rot_between(u, w)
        s = D / max(float(np.linalg.norm(u)), 1e-9)      # 사람 궤적이 D 이상이면 한 프레임 걸음 이내라 ≈ 1 (≤ 1), 짧으면 > 1
        self.path = s * (seg - seg[0]) @ R.T             # 끝점 = s·R·u = w (조준점)
        self.info = dict(i0=i0, D_mm=1000 * D, scale=s, scaled=bool(not len(idx)), frames=len(self.path))

    def step(self, tip_rel):
        """tip_rel: 지금의 실제 다리 끝 (구멍 입구 기준). 처음 부를 때만 써서 경로를 정한다. 반환: 손 변위."""
        if self.path is None:
            self._plan(np.asarray(tip_rel, float))
        d = self.path[min(self.k, len(self.path) - 1)]
        self.k += 1
        return d.copy()
