"""엔코더 기준 서보 정상 오차 보정 — 명령 단계의 바깥 적분 (2026-11-14). 실시간 100 Hz 스레드에는 rt_hooks 로 끼움 (2026-11-15, 시뮬·dry-run 만 시험 — 실기 미시험).

배경: 이 시뮬의 관절 서보 (scene.DualPiperSim.step) 는 위치 이득 + 적분 (servo_ki, joint1–5 만) 이고 joint6 에는 적분이 없다.
    joint6 은 위치 이득 10 N·m/rad · 마찰 0.3 N·m (menagerie 모델 값, 실기 미확인) → 서보 토크가 마찰보다 작은 구간이 ±1.7°.
    ⚠️ 이 구간에서 관절은 '멈춰 있는' 것이 아니라 아주 느리게 따라간다 (MuJoCo 의 마찰은 부드러운 구속 — 빈 손 계단 응답: 1° 계단의 오차가
    0.5 s 에 0.55°, 1 s 에 0.29°, 3 s 에 0.02°; 1 °/s 로 계속 돌리면 0.72° 뒤처짐 = 시정수 ≈ 0.7 s, 2026-11-14 측정). 앞선 기록의 '정지 오차 ±1.7°' 는
    이 느린 뒤처짐을 잘못 부른 것. 실제 감속기의 마찰은 정말로 멈춰 설 수 있어 (쿨롱 마찰) 시뮬과 다를 수 있다 — 실기 미확인.
    옆 잡기에서 joint6 은 다리를 수평축으로 기울이는 관절이라, 잡은 점에서 155 mm 아래의 다리 끝이 그만큼 (꽂기 중 중앙 1.3° → 3–4 mm) 어긋난다.
    깔때기 필터가 지키는 것은 '명령 상태' 의 다리 끝이므로 이 오차만큼 실제 다리 끝이 깔때기 밖에 있을 수 있다 (카메라로 깔때기 중심을 잡아도 그대로).

방법: 보내는 값 q_send = q_cmd + clip(kp·e + b, ±lim),   b ← clip(b + ki·dt·e, ±lim),   e = q_cmd − q_meas[지연]   (고른 관절만, 100 Hz 명령 주기마다)
    q_cmd 는 그대로 두고 (필터·teleop 이 보는 '의도한 자세') 서보로 가는 값만 바꾼다 → 실제 관절이 q_cmd 로 오게 한다.
    적분만 (kp 0, ki 10) 쓰면 느린 관절 위에 적분이 얹혀 흔들린다 (1° 계단에서 0.4° 반대쪽으로 지나침, 3 s 넘게 출렁임). 비례 항은 서보 이득을
    (1 + kp) 배로 올린 것과 같아 뒤처짐을 그만큼 줄이고 흔들림이 없다 (kp 4: 1 °/s 에서 0.72° → 0.15°). kp 4 + ki 5 는 뒤처짐 0, 지나침 0.05°.
    lim: 보정값 한도 — 다리가 구멍에 물려 관절이 못 따라갈 때 미는 토크를 묶는다 (joint6: 이득 10 N·m/rad × lim).
    시뮬 서보에 이미 적분이 있는 관절 (joint1–5) 에 적분 보정을 더하면 적분이 겹쳐 크게 흔들린다 (꽂기 12 seed: 0/12) — 그런 관절에는 kp 만 쓸 것.

실기와 다른 점 (가정): 엔코더가 관절 출력축의 실제 각을 준다고 봄 (모터 쪽 엔코더면 감속기 유격·비틀림은 못 봄). 실제 Piper 의 구동기 안쪽 제어기가
    이미 적분을 하고 있으면 이 보정은 필요 없거나 겹친다 — 실기의 정지 오차를 먼저 재야 함. delay·noise_deg 는 읽기 지연·잡음의 민감도용.
"""
from __future__ import annotations

import numpy as np


class EncoderCompensator:
    def __init__(self, joints=(5,), ki=10.0, lim_deg=4.0, dt=0.01, delay=0, noise_deg=0.0, seed=0, q_min=None, q_max=None, kp=0.0):
        """joints: 보정할 관절 번호 (0 부터 — 5 = joint6). ki (1/s): 적분 이득. lim_deg: 보정값 한도. dt: 명령 주기.
        delay: 엔코더 읽기가 늦는 주기 수, noise_deg: 읽기 잡음 (주기마다 독립, 표준편차). q_min·q_max: 보내는 값의 관절 한도.
        kp (무차원, 기본 0): 비례 항 — 보내는 값에 kp·오차를 더함 (서보 위치 이득을 (1 + kp) 배로 올린 것과 같은 효과). 적분만 쓰면 흔들려서 넣음 (모듈 설명)."""
        self.joints = np.asarray(sorted(joints), int)
        self.kp = float(kp)
        self.ki, self.lim, self.dt, self.delay = float(ki), np.deg2rad(lim_deg), float(dt), int(delay)
        self.noise = np.deg2rad(noise_deg)
        self.rng = np.random.default_rng(seed + 9_000_000)
        self.q_min, self.q_max = q_min, q_max
        self.b = np.zeros(6)
        self.last_sent = None
        self.buf = []
        self.n = self.n_sat = 0
        self.b_max = np.zeros(6)
        self.err_sq, self.err_max = np.zeros(6), np.zeros(6)

    def __call__(self, q_cmd, q_meas):
        """이번 주기의 명령 q_cmd 와 엔코더 값 q_meas → 서보로 보낼 값."""
        q_cmd = np.asarray(q_cmd, float)
        z = np.asarray(q_meas, float) + (self.noise * self.rng.standard_normal(6) if self.noise > 0 else 0.0)
        self.buf.append(z)
        if len(self.buf) > self.delay + 1:
            self.buf.pop(0)
        err = q_cmd - self.buf[0]                       # 지금의 명령 − (delay 주기 전에 읽은) 관절각
        j = self.joints
        b = self.b[j] + self.ki * self.dt * err[j]
        self.n_sat += int(np.any(np.abs(b) > self.lim))
        self.b[j] = np.clip(b, -self.lim, self.lim)
        self.n += 1
        off = self.b.copy()
        if self.kp > 0:
            off[j] = np.clip(off[j] + self.kp * err[j], -self.lim, self.lim)
        self.b_max = np.maximum(self.b_max, np.abs(off))
        self.err_sq += err ** 2
        self.err_max = np.maximum(self.err_max, np.abs(err))
        q = q_cmd + off
        if self.q_min is not None:
            q = np.clip(q, self.q_min, self.q_max)
        self.last_sent = q.copy()                       # 방금 서보로 보낸 값 — 다른 실행기가 이어받을 때 보내는 값이 튀지 않게 여기서 시작 (insert_twist)
        return q

    def summary(self):
        n = max(self.n, 1)
        return dict(joints=[int(i) for i in self.joints], kp=self.kp, ki=self.ki, lim_deg=float(np.degrees(self.lim)), delay=self.delay,
                    noise_deg=float(np.degrees(self.noise)), ticks=int(self.n), saturated=int(self.n_sat),
                    b_deg_max=[float(v) for v in np.degrees(self.b_max)], b_deg_end=[float(v) for v in np.degrees(self.b)],
                    err_deg_rms=[float(v) for v in np.degrees(np.sqrt(self.err_sq / n))], err_deg_max=[float(v) for v in np.degrees(self.err_max)])
