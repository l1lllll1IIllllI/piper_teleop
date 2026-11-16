"""깊이 카메라 구멍·다리 추정기 (casil/perception/depth_parts.py) — T4 pick 배치 한 장면에서 GT 대비 오차 상한.
  python tests/test_depth_parts.py
"""
import os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from casil.tasks.t4_four_legs import T4Task, T4Config
from casil.perception.depth_parts import DepthPartEstimator, DepthCamConfig


def test_estimates_close_to_truth():
    t = T4Task(T4Config(supply_mode="pick"))
    t.reset(3)
    est = DepthPartEstimator(t.env, DepthCamConfig(noise_1m=0.002), rng=np.random.default_rng(1))
    r = est.estimate(t.env.u)
    assert r["holes"] is not None, r["hole_info"]
    for i in range(4):
        e = np.linalg.norm(r["holes"][i][:2] - t.holes_true[i][:2])
        assert e < 0.003, (i, e)
        assert abs(r["holes"][i][2] - t.holes_true[i][2]) < 0.003
    assert len(r["legs"]) == 4, [x[2] for x in r["legs"]]
    d = t.env.data
    for i in range(4):
        b = t.leg_body[i]
        tip_t, ax_t = d.xpos[b][:2], d.xmat[b].reshape(3, 3)[:2, 2]
        tip, ax, _ = min(r["legs"], key=lambda x: np.linalg.norm(x[0][:2] - tip_t))
        dv = tip[:2] - tip_t
        lat = ax_t[0] * dv[1] - ax_t[1] * dv[0]
        assert abs(lat) < 0.003, (i, lat)                       # 가로 (집기 손 위치에 직접 영향)
        assert abs(dv @ ax_t) < 0.006, (i, dv @ ax_t)           # 축 방향 (쥐는 점이 다리 따라 밀릴 뿐)
        assert ax[:2] @ ax_t > np.cos(np.radians(1.0))


def test_camera_mode_in_t4_reset():
    t = T4Task(T4Config(supply_mode="pick", perception="camera"))
    t.reset(0)
    assert t.percep_fail is None, t.percep_fail
    assert max(t.percep_info["hole_err_mm"]) < 3.0
    assert set(t.leg_cam) == {0, 1, 2, 3}
    for a, i0 in (("L", 0), ("R", 1)):                           # 바깥 줄(|y| 큰) 다리가 먼저
        assert abs(t.leg_cam[i0][0][1]) > abs(t.leg_cam[i0 + 2][0][1])


def test_default_perception_untouched():
    t = T4Task(T4Config(supply_mode="pick"))
    assert t.percep is None
    t.reset(0)
    assert t.percep_fail is None and t.leg_est and len(t.holes_est) == 4


if __name__ == "__main__":
    for f in (test_estimates_close_to_truth, test_camera_mode_in_t4_reset, test_default_perception_untouched):
        f(); print("ok", f.__name__)
