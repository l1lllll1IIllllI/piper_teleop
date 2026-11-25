"""
Baseline(main 브랜치) 코드의 오프라인 수치 점검. 카메라와 로봇 없이 실행한다.

  python benchmarks/baseline_offline_checks.py <baseline 소스 폴더>

점검 항목
  1. piper_kin.fk 와 piper_sdk 내장 FK 의 일치 여부
  2. DLS IK 성공률과 계산 시간 (초기값이 정답 근처일 때)
  3. 제어 스레드(arm_base.StreamingArm)의 관절 명령 파형: 비전 주기(20 Hz) 목표 → 100 Hz 명령
  4. One Euro 필터(baseline 설정)의 정지 Jitter 감소량과 지연
  5. 속도 적응 gain 의 경로 의존성 (손을 원위치로 되돌렸을 때 로봇 위치 오차)

합성 입력을 쓰므로 실제 센서 노이즈 수준은 가정값이다 (README 의 실측 7 mm @ 2 m 등과 별개).
"""

import json
import sys
import time

import numpy as np

src = sys.argv[1]
sys.path.insert(0, src)

import piper_kin as K            # noqa: E402
from arm_base import StreamingArm  # noqa: E402

rng = np.random.default_rng(0)
out = {}

# ---------------------------------------------------------------- 1. FK 대조
from piper_sdk import C_PiperForwardKinematics  # noqa: E402

sdk_fk = C_PiperForwardKinematics(0x01)
dp, dr = [], []
for _ in range(2000):
    q = rng.uniform(K.JOINT_MIN, K.JOINT_MAX)
    T = K.fk(q)
    x, y, z, rx, ry, rz = sdk_fk.CalFK(list(q))[-1]          # mm, deg
    dp.append(np.linalg.norm(T[:3, 3] * 1000 - [x, y, z]))
    d = np.abs(K.matrix_to_rpy_deg(T[:3, :3]) - [rx, ry, rz])
    dr.append(np.max(np.minimum(d, 360 - d)))
out["fk_vs_sdk"] = dict(n=2000, max_pos_mm=float(np.max(dp)), max_rpy_deg=float(np.percentile(dr, 99)),
                        note="rpy 는 pitch=±90° 근처 표현 특이점 때문에 99 백분위")

# ---------------------------------------------------------------- 2. IK
TCP = 0.13
ok, t_ms, pe_all, re_all = 0, [], [], []
N = 2000
for _ in range(N):
    q_true = rng.uniform(K.JOINT_MIN * 0.9, K.JOINT_MAX * 0.9)
    T = K.fk(q_true, TCP)
    seed = np.clip(q_true + rng.normal(0, np.deg2rad(5), 6), K.JOINT_MIN, K.JOINT_MAX)   # 직전 해 근처에서 출발
    t0 = time.perf_counter()
    q, pe, re = K.ik(T, seed, TCP)
    t_ms.append((time.perf_counter() - t0) * 1e3)
    pe_all.append(pe * 1e3)
    re_all.append(np.rad2deg(re))
    ok += pe < 1e-3 and re < np.deg2rad(0.5)
out["ik_near_seed"] = dict(n=N, success_pct=100.0 * ok / N, time_ms_median=float(np.median(t_ms)),
                           time_ms_p95=float(np.percentile(t_ms, 95)), pos_err_mm_p95=float(np.percentile(pe_all, 95)),
                           rot_err_deg_p95=float(np.percentile(re_all, 95)),
                           criterion="위치 1 mm, 자세 0.5 deg 이내, 초기값 = 정답 + 5 deg 노이즈")

# ---------------------------------------------------------------- 3. 제어 스레드 파형
class FakeArm(StreamingArm):
    def __init__(self):
        super().__init__(K.JOINT_MIN, K.JOINT_MAX, dry_run=True, max_joint_vel_deg=60.0, command_dt=0.01)


def simulate(target_vel_deg_s, vision_hz=20.0, dur=2.0):
    """관절 하나가 일정 속도로 움직이는 목표를 vision_hz 로 갱신할 때 100 Hz 명령 (스레드 없이 같은 식으로 계산)"""
    arm = FakeArm()
    dt = arm.command_dt
    q_cmd = np.zeros(6)
    q_tgt = np.zeros(6)
    log = []
    n = int(dur / dt)
    per = int(round(1.0 / vision_hz / dt))
    for k in range(n):
        if k % per == 0:
            q_tgt = np.array([np.deg2rad(target_vel_deg_s) * k * dt, 0, 0, 0, 0, 0])
        step = arm.default_max_vel * dt
        dq = q_tgt - q_cmd
        m = np.max(np.abs(dq))
        if m > step:
            dq = dq * step / m
        q_cmd = q_cmd + dq
        log.append(q_cmd[0])
    v = np.diff(np.rad2deg(log)) / dt
    v = v[per * 2:]
    return dict(target_vel_deg_s=target_vel_deg_s, cmd_vel_min=float(v.min()), cmd_vel_max=float(v.max()),
                zero_vel_ticks_pct=float(100.0 * np.mean(np.abs(v) < 1e-9)),
                lag_deg=float(target_vel_deg_s * n * dt - np.rad2deg(log[-1])))


out["control_thread_waveform"] = [simulate(v) for v in (2.0, 5.0, 10.0, 30.0, 59.0, 90.0)]

# ---------------------------------------------------------------- 4. One Euro 필터
from human_tracker_filter import OneEuro  # noqa: E402  (human_tracker.py 에서 필터 클래스만 추출한 사본)


def filt_run(x, t, cfg):
    f = OneEuro(*cfg)
    return np.array([f(xi, ti) for xi, ti in zip(x, t)])


fps = 20.0
t = np.arange(0, 20, 1 / fps)
res = {}
for sigma_mm in (1.0, 3.0):
    noise = rng.normal(0, sigma_mm * 1e-3, (len(t), 3))
    y = filt_run(noise, t, (1.5, 0.4))
    res[f"static_sigma_{sigma_mm:g}mm"] = dict(out_std_mm=float(np.std(y[40:], axis=0).mean() * 1e3))
# 느린 등속 이동(정밀 접근) 중 지연: 위치 오차 / 속도
for v in (0.01, 0.03, 0.10, 0.30):
    x = np.zeros((len(t), 3))
    x[:, 0] = v * t
    y = filt_run(x, t, (1.5, 0.4))
    res[f"ramp_{v:g}m_s"] = dict(lag_ms=float((x[-1, 0] - y[-1, 0]) / v * 1e3), lag_mm=float((x[-1, 0] - y[-1, 0]) * 1e3))
# 5 mm 계단 입력 90 % 도달 시간
x = np.zeros((len(t), 3))
x[100:, 0] = 0.005
y = filt_run(x, t, (1.5, 0.4))
k90 = np.argmax(y[100:, 0] >= 0.0045)
res["step_5mm_t90_ms"] = float(k90 / fps * 1e3)
out["one_euro_pos_(1.5,0.4)_20fps"] = res

# ---------------------------------------------------------------- 5. 속도 적응 gain 의 경로 의존성
V_SLOW, V_FAST, G_MIN = 0.03, 0.20, 0.4


def adaptive_return_error(v_out, v_back, dist=0.20, sigma=0.0):
    """손을 dist 만큼 v_out 으로 내밀었다가 v_back 으로 원위치. 로봇 TCP 가 원위치에서 벗어난 거리 (m)"""
    dt = 1 / fps
    path = np.concatenate([np.arange(0, dist, v_out * dt), np.arange(dist, 0, -v_back * dt), [0.0]])
    path = path + rng.normal(0, sigma, len(path))
    off, prev, hist = 0.0, path[0], [(0.0, path[0])]
    for k, h in enumerate(path[1:], 1):
        tk = k * dt
        hist.append((tk, h))
        old = next(((th, ph) for th, ph in hist if tk - th <= 0.15), hist[0])
        speed = abs(h - old[1]) / max(tk - old[0], 1e-3)
        g = np.interp(speed, [V_SLOW, V_FAST], [G_MIN, 1.0])
        off += g * (h - prev)
        prev = h
    return off


out["adaptive_gain_path_dependence"] = dict(
    fast_out_slow_back_mm=float(adaptive_return_error(0.25, 0.03) * 1e3),
    slow_out_fast_back_mm=float(adaptive_return_error(0.03, 0.25) * 1e3),
    same_speed_mm=float(adaptive_return_error(0.10, 0.10) * 1e3),
    note="손 20 cm 왕복 후 로봇 TCP 가 출발점에서 벗어난 거리",
)

print(json.dumps(out, indent=2, ensure_ascii=False))
