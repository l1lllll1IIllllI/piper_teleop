"""가까운 구멍 탐색 사전 오프셋·끝 보정 상한 (T4Config.near_search_prior / near_tip_bias_max → LegJob.info → ScriptedTwister).
  python tests/test_t4_search_prior.py
"""
import os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from casil.tasks.t1_twist_leg import ScriptedTwister
from casil.tasks.t4_four_legs import LegJob, T4Config


def test_search_points_default_order_unchanged():
    ex = ScriptedTwister()
    pts = ex._search_points()
    # 이전 구현: 정사각 격자(원점 제외) 를 원점 거리순 정렬 — 같은 집합, 같은 순서
    old = []
    n = int(np.ceil(ex.search_r / ex.search_step))
    for ring in range(1, n + 1):
        for i in range(-ring, ring + 1):
            for j in range(-ring, ring + 1):
                if max(abs(i), abs(j)) == ring:
                    old.append(np.array([i, j]) * ex.search_step)
    old.sort(key=lambda p: np.linalg.norm(p))
    assert len(pts) == len(old) and all(np.allclose(a, b) for a, b in zip(pts, old))


def test_search_points_prior_centered():
    ex = ScriptedTwister()
    prior = np.array([0.0022, -0.0089])
    pts = ex._search_points(prior)
    assert np.allclose(pts[0], prior)                                  # 첫 탐색점 = 사전 오프셋 (둘째 누르기 자리)
    assert len(pts) == len(ex._search_points()) + 1                    # 기본 격자 + 중심점
    assert all(np.max(np.abs(p - prior)) <= ex.search_step * np.ceil(ex.search_r / ex.search_step) + 1e-9 for p in pts)   # 사전값 중심 격자
    d = [np.linalg.norm(p - prior) for p in pts]
    assert all(d[i] <= d[i + 1] + 1e-12 for i in range(len(d) - 1))    # 중심에서 가까운 순


class _Env:                                   # LegJob 이 쓰는 env.data.time 만 흉내
    class data:
        time = 0.0


def test_legjob_info_passthrough():
    job = LegJob(_Env, "R", 1, 3, np.zeros(3), np.zeros(3), 40.0, 0.02, search_prior=np.array([0.001, 0.002]), tip_bias_max=0.005)
    assert np.allclose(job.info["search_prior"], [0.001, 0.002]) and job.info["tip_bias_max"] == 0.005
    job0 = LegJob(_Env, "R", 1, 3, np.zeros(3), np.zeros(3), 40.0, 0.02)
    assert "search_prior" not in job0.info and "tip_bias_max" not in job0.info
    assert T4Config().near_search_prior == {} and T4Config().near_tip_bias_max == {}


if __name__ == "__main__":
    for f in (test_search_points_default_order_unchanged, test_search_points_prior_centered, test_legjob_info_passthrough):
        f(); print("ok", f.__name__)
