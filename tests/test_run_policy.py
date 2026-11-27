"""정책 실행기의 안전 검사 (로봇·정책 없이)"""

import numpy as np

import collision
import run_policy as rp

READY = np.deg2rad([0.0, 60.0, -55.0, 0.0, 45.0, 0.0])
BASE_T = {"left": np.eye(4), "right": collision.base_transform(0.0, -0.35, 0.0, 0.0)}


def test_ready_pose_is_accepted():

    assert rp.check_target(["left", "right"], {"left": READY, "right": READY}, BASE_T) == ""
    assert rp.check_target(["left"], {"left": READY}, {"left": np.eye(4)}) == ""


def test_target_below_table_is_rejected():

    low = np.deg2rad([-15.0, 113.0, -63.0, 0.0, 45.0, 0.0])          # 2026-11-27 기록에서 가구에 닿았던 자세 근처, TCP z 약 2 cm
    msg = rp.check_target(["left"], {"left": low}, {"left": np.eye(4)})
    assert "작업 공간 밖" in msg


def test_arms_crossing_is_rejected():

    left = np.deg2rad([-45.0, 90.0, -80.0, 0.0, 40.0, 0.0])          # 왼팔이 오른쪽으로, 오른팔이 왼쪽으로 뻗음
    right = np.deg2rad([45.0, 90.0, -80.0, 0.0, 40.0, 0.0])
    msg = rp.check_target(["left", "right"], {"left": left, "right": right}, BASE_T)
    assert msg != ""
