"""모방학습용 시연 기록기: 폴더 구조, 벡터 모양, 짧은 episode 버림, 실패 표시"""

import json
import os

import numpy as np

import demo_recorder as dr


def _fill(rec, n, dt=0.04, cams=("main", "wrist_left")):
    for i in range(n):
        imgs = {c: np.full((48, 64, 3), i % 255, np.uint8) for c in cams}
        if i == 3:
            imgs["wrist_left"] = None                       # 손목 영상이 한 번 빠진 경우
        rec.add(i * dt, np.arange(14) + i, np.arange(14) - i, imgs, depth=np.full((48, 64), 1000 + i, np.uint16),
                human=np.zeros((2, 15), np.float32))


def test_episode_is_saved_with_expected_layout(tmp_path):

    rec = dr.DemoRecorder(str(tmp_path), "leg_to_socket", ["left", "right"], ["main", "wrist_left"])
    rec.start_episode()
    _fill(rec, 40)
    path = rec.end_episode()
    rec.close()

    assert path.endswith("episode_000000")
    z = np.load(os.path.join(path, "steps.npz"))
    assert z["state"].shape == (40, 14) and z["action"].shape == (40, 14) and z["human"].shape == (40, 2, 15)
    assert z["state"].dtype == np.float32 and np.allclose(z["t"][:3], [0.0, 0.04, 0.08])
    assert z["has_wrist_left"].sum() == 39 and not z["has_wrist_left"][3] and z["has_main"].all()
    assert len(os.listdir(os.path.join(path, "main"))) == 40
    assert len(os.listdir(os.path.join(path, "wrist_left"))) == 39
    assert len(os.listdir(os.path.join(path, "main_depth"))) == 40

    import cv2
    d = cv2.imread(os.path.join(path, "main_depth", "000007.png"), cv2.IMREAD_UNCHANGED)
    assert d.dtype == np.uint16 and d[0, 0] == 1007                 # depth 는 16 bit 그대로

    meta = json.load(open(os.path.join(path, "meta.json")))
    assert meta["success"] is True and meta["n_steps"] == 40 and meta["arms"] == ["left", "right"]
    assert meta["dropped_images"] == 0 and 24.0 < meta["mean_hz"] < 26.0


def test_short_episode_is_dropped_and_index_continues(tmp_path):

    rec = dr.DemoRecorder(str(tmp_path), "t", ["left"], ["main"], save_depth=False)
    rec.start_episode()
    _fill(rec, 5, cams=("main",))                               # 0.16 s
    assert rec.end_episode() is None and rec.n_saved() == 0

    for k in range(2):
        rec.start_episode()
        _fill(rec, 40, cams=("main",))
        assert rec.end_episode().endswith(f"episode_{k:06d}")
    assert rec.n_saved() == 2

    marked = rec.mark_last_failed()
    rec.close()
    assert json.load(open(os.path.join(marked, "meta.json")))["success"] is False
    assert json.load(open(os.path.join(str(tmp_path), "t", "episode_000000", "meta.json")))["success"] is True
