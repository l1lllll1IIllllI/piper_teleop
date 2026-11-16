"""스크립트 전문가 (시연 생성용).

정보 접근: 정책과 같은 실행 시 관측만 사용한다 — 노이즈 있는 구멍 추정 위치, 고유수용(위치/속도/setpoint lead),
측정 F/T (보정·필터 후). 정답 구멍 위치나 정답 접촉력은 사용하지 않는다.

모든 모드는 '목표 setpoint'(구멍 추정 상면 중심 기준)를 정하고, 행동 = clip(목표 setpoint - 현재 setpoint).
접촉 중 측방 lead 를 제한해 (|lead_xy| <= lat_force/kp) stick-slip 시 setpoint 가 누적되지 않게 한다.

FSM: APPROACH → DESCEND → SEARCH(나선 탐색, 일정 하향력) → INSERT(xy 순응, 하향력 유지)
"""
import numpy as np


class ScriptedInserter:
    APPROACH, DESCEND, SEARCH, INSERT = range(4)
    NAMES = ("approach", "descend", "search", "insert")

    def __init__(self, cfg, contact_thresh=2.5, push_force=4.0, lat_force=8.0,
                 spiral_pitch=0.0011, arc_per_step=0.0012, search_radius=0.0055):
        self.cfg = cfg
        self.contact_thresh = contact_thresh
        self.push_force = push_force
        self.lat_force = lat_force
        self.pitch = spiral_pitch
        self.arc = arc_per_step
        self.search_radius = search_radius
        self.reset()

    def reset(self):
        self.mode = self.APPROACH
        self.theta = 0.0
        self.contact_z = None

    def act(self, obs):
        c = self.cfg
        rel = obs["tip_rel_hole_est"]          # 펙 끝 - (추정 구멍 상면 중심)
        lead = obs["setpoint_lead"]
        f = obs["force"]
        sp = rel + lead                        # 현재 setpoint (펙 끝 기준, 추정 구멍 좌표)
        lat_lim = self.lat_force / c.kp
        tgt = sp.copy()
        if self.mode == self.APPROACH:
            tgt = np.array([0.0, 0.0, 0.010])
            if np.linalg.norm(rel - tgt) < 0.0015:
                self.mode = self.DESCEND
        elif self.mode == self.DESCEND:
            tgt = np.array([0.0, 0.0, sp[2] - 0.0015])
            if f[2] > self.contact_thresh:
                self.mode = self.SEARCH
                self.contact_z = rel[2]
                self.theta = 0.0
            elif rel[2] < -0.004:
                self.mode = self.INSERT
        if self.mode == self.SEARCH:
            r = self.pitch * self.theta / (2 * np.pi)
            self.theta += min(0.6, self.arc / max(r, 1e-4))
            r = self.pitch * self.theta / (2 * np.pi)
            if r > self.search_radius:            # 탐색 반경 초과 → 나선 재시작
                self.theta, r = 0.0, 0.0
            spiral = np.array([r * np.cos(self.theta), r * np.sin(self.theta)])
            tgt[:2] = rel[:2] + np.clip(spiral - rel[:2], -lat_lim, lat_lim)
            # 하향력: lead_z = -push/kp 를 기준으로 측정력 오차를 보정
            tgt[2] = rel[2] - self.push_force / c.kp + 0.5 * (f[2] - self.push_force) / c.kp
            if rel[2] < self.contact_z - 0.0025:
                self.mode = self.INSERT
        elif self.mode == self.INSERT:
            # xy 순응: setpoint 를 현재 위치 근처에 두고, 측방 접촉력 방향으로 약간 이동
            tgt[:2] = rel[:2] + np.clip(f[:2] / c.kp, -lat_lim, lat_lim) * 0.5
            tgt[2] = rel[2] - (self.push_force + 2.0) / c.kp
        delta = np.clip(tgt - sp, -c.max_delta, c.max_delta)
        return np.clip(delta / c.max_delta, -1.0, 1.0)

    @property
    def mode_name(self):
        return self.NAMES[self.mode]
