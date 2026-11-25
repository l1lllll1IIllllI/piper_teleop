"""RGB-D 기록/재생 (카메라 없이, 합성 프레임). 손 추정 정확도는 실제 녹화가 있어야 확인할 수 있어 여기서는 다루지 않는다."""

import json
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from rgbd_io import Frame, ReplaySource, RgbdRecorder   # noqa: E402

W, H = 160, 120
C0 = np.array([[0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
META = dict(width=W, height=H, depth_scale=0.001, C=C0.tolist(), tilt_source="manual",
            intrinsics=dict(width=W, height=H, fx=120.0, fy=120.0, ppx=80.0, ppy=60.0, model="none", coeffs=[0.0] * 5))


def synth(n, seed=0):
    rng = np.random.default_rng(seed)
    out = []
    for k in range(n):
        color = np.full((H, W, 3), 40, np.uint8)
        color[20:80, 30 + k:90 + k] = (60, 120, 200)                     # 움직이는 사각형 (JPEG 로도 잘 보존되는 무늬)
        depth = (800 + 5 * k + rng.integers(0, 3, (H, W))).astype(np.uint16)
        out.append(Frame(color=color, depth_raw=depth, t=100.0 + k / 30.0, t_wall=1.7e9 + k / 30.0,
                         t_cam_ms=1.7e12 + k * 33.3 - 12.0, ts_domain="global_time", frame_no=500 + k))
    return out


def record(tmp_path, frames, **kw):
    rec = RgbdRecorder(str(tmp_path / "rec"), META, **kw)
    for k, fr in enumerate(frames):
        rec.write(fr, C=C0 if k < 3 else np.eye(3))                     # 3 번째 프레임부터 C 가 바뀜 (어깨 선 보정 흉내)
    assert rec.close() == (len(frames), 0)
    return str(tmp_path / "rec")


def test_lossless_roundtrip_is_exact(tmp_path):
    frames = synth(6)
    src = ReplaySource(record(tmp_path, frames, lossless=True))
    assert len(src) == 6 and src.meta["n_frames"] == 6 and src.meta["n_dropped"] == 0
    for fr in frames:
        got = src.grab()
        assert np.array_equal(got.color, fr.color)
        assert np.array_equal(got.depth_raw, fr.depth_raw) and got.depth_raw.dtype == np.uint16
        assert got.t == pytest.approx(fr.t, abs=1e-6) and got.t_cam_ms == pytest.approx(fr.t_cam_ms, abs=1e-3)
        assert got.ts_domain == "global_time" and got.frame_no == fr.frame_no
    assert src.grab() is None


def test_jpeg_color_depth_still_lossless(tmp_path):
    frames = synth(3)
    src = ReplaySource(record(tmp_path, frames))
    for fr in frames:
        got = src.grab()
        assert np.array_equal(got.depth_raw, fr.depth_raw)              # depth 는 항상 무손실
        assert np.abs(got.color.astype(int) - fr.color.astype(int)).mean() < 2.0


def test_intrinsics_and_c_events_restored(tmp_path):
    src = ReplaySource(record(tmp_path, synth(5), lossless=True))
    assert (src.intr.fx, src.intr.ppx, src.intr.width) == (120.0, 80.0, W)
    assert np.allclose(src.C0, C0)
    assert [e["kind"] for e in src.events_at(0)] == ["C"]
    assert np.allclose(src.events_at(3)[0]["C"], np.eye(3))


def test_recorder_drops_instead_of_blocking(tmp_path):
    rec = RgbdRecorder(str(tmp_path / "rec"), META, queue_size=1)
    rec._q.put(None)                                                    # 쓰기 스레드를 멈춰 대기열이 차게 함
    rec._thread.join()
    fr = synth(1)[0]
    assert rec.write(fr) is True and rec.write(fr) is False
    assert rec.n_dropped == 1


def test_replay_pipeline_runs_without_camera(tmp_path):
    """합성 영상에는 사람이 없으므로 '손을 찾지 못함'이 정답. 재생 → 추정 → 요약 파일까지의 경로만 확인"""
    import replay_rgbd

    rec_dir = record(tmp_path, synth(5), lossless=True)
    summary, csv_path = replay_rgbd.run(rec_dir, tag="t")
    assert summary["n_frames"] == 5
    assert summary["left"]["valid_pct"] == 0.0 and summary["right"]["valid_pct"] == 0.0
    assert summary["cam_to_host_ms"]["median"] == pytest.approx(12.0, abs=0.6)   # 합성 값: 수신이 촬영보다 12 ms 늦음
    assert 25.0 < summary["fps_recorded"] < 35.0
    assert os.path.exists(csv_path) and len(open(csv_path).readlines()) == 1 + 5 * 2
    assert json.load(open(os.path.join(rec_dir, "replay_t.json")))["tag"] == "t"
