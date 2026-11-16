"""T4Config.near_q6_start — 가까운 구멍(h0·h1) 넣기 시작 손목각을 팔별로 지정. 기본 {} 은 이전 동작(joint6 하한 + 0.25).
  python tests/test_t4_near_q6.py   (오라클 공급으로 빠르게)
"""
import os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from casil.tasks.t4_four_legs import T4Task, T4Config, Lockstep, _ArmEnv


def _q6_after_supply(cfg, arm, hole):
    t = T4Task(cfg)
    t.reset(0)
    leg = t.legs_of[arm][t.plan[arm].index(hole)]
    lock = Lockstep(t.env)
    out = {}

    def script():
        t.current[arm] = leg
        t.supply(_ArmEnv(t.env, lock, arm), arm, leg, hole, ev={})
        out["q6"] = float(t.env.data.qpos[t.env.qadr[arm]][5])
    lock.run({arm: script})
    return out["q6"], t.env.jrange[arm][5, 0] + 0.25


def test_default_unchanged():
    for arm, hole in (("R", 1), ("L", 0), ("R", 3)):
        q6, lo = _q6_after_supply(T4Config(), arm, hole)
        assert abs(q6 - lo) < 0.05, (arm, hole, q6, lo)


def test_near_only_for_given_arm():
    cfg = T4Config(near_q6_start={"R": -0.25})
    q6, _ = _q6_after_supply(cfg, "R", 1)          # R 가까운: 지정값
    assert abs(q6 + 0.25) < 0.05, q6
    q6, lo = _q6_after_supply(cfg, "R", 3)         # R 먼: 그대로
    assert abs(q6 - lo) < 0.05, q6
    q6, lo = _q6_after_supply(cfg, "L", 0)         # L 가까운: 지정 없음 → 그대로
    assert abs(q6 - lo) < 0.05, q6


if __name__ == "__main__":
    for f in (test_default_unchanged, test_near_only_for_given_arm):
        f(); print("ok", f.__name__)
