"""실물 측정 스크립트 시험 (2026-11-16). 실기·실제 카메라 없이: 합성 기록 (정답을 아는 값), MuJoCo 시뮬, dry-run, 합성 표식 영상."""
import os
import sys
import tempfile
import types

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
HM = os.path.join(ROOT, "experiments", "exp007_g1_ikea_dual_piper", "hw_measure")
sys.path.insert(0, ROOT)
sys.path.insert(0, HM)

import analyze_measure as A  # noqa: E402
import hw_common as H  # noqa: E402
import wrist_response as W  # noqa: E402

TMP = tempfile.mkdtemp(prefix="hwm_")


def _synthetic_wrist(path, j=4, h_deg=0.5, delay=5, dt=0.01):
    """plan() 의 구간을 원본과 같은 속도 제한으로 따라가는 명령 + 실제 = 명령을 delay 주기 늦춘 값 − h·sign(마지막 움직임 방향)."""
    q0 = np.deg2rad([0, 60, -55, 0, 45, 0])
    segs = W.plan(q0, [j], [4.0], [15.0], dwell=1.0, cycles=1)
    q, Q, S = q0.copy(), [], []
    for i, s in enumerate(segs):
        step = np.deg2rad(s["vel_deg"]) * dt
        n_dw = 0
        while n_dw < int(s["dwell"] / dt):
            dq = s["target"] - q
            m = np.max(np.abs(dq))
            if m > step:
                dq *= step / m
            q = q + dq
            n_dw += int(m <= 1e-12)
            Q.append(q.copy()); S.append(i)
    Q = np.array(Q)
    v = np.gradient(Q[:, j])
    last = np.zeros(len(Q))
    cur = 0.0
    for k in range(len(Q)):
        if abs(v[k]) > 1e-9:
            cur = np.sign(v[k])
        last[k] = cur
    M = np.vstack([np.repeat(Q[:1], delay, axis=0), Q[:-delay]]) if delay else Q.copy()
    M[:, j] += -np.deg2rad(h_deg) * np.concatenate([np.zeros(delay), last[:len(Q) - delay]])
    tab = dict(seg_kind=np.array([s["kind"] for s in segs]), seg_joint=np.array([s["joint"] for s in segs]), seg_tag=np.array([s["tag"] for s in segs]),
               seg_amp=np.array([s["amp_deg"] for s in segs]), seg_vel=np.array([s["vel_deg"] for s in segs]), seg_cycle=np.array([s["cycle"] for s in segs]),
               seg_target=np.array([s["target"] for s in segs]))
    H.save_record(path, dict(backend="synthetic"), t=np.arange(len(Q)) * dt, gap=np.full(len(Q), dt), q_cmd=Q, q_send=Q, q_meas=M, seg=np.array(S), **tab)


def test_wrist_analysis_recovers_synthetic_hysteresis_and_lag():
    p1, p2 = os.path.join(TMP, "syn_h.npz"), os.path.join(TMP, "syn_lag.npz")
    _synthetic_wrist(p1, h_deg=0.5, delay=5)
    _synthetic_wrist(p2, h_deg=0.0, delay=7)
    r1, r2 = A.analyze_wrist(p1), A.analyze_wrist(p2)
    st = r1["joints"]["J5"]["stair"]["4"]
    assert abs(st["hysteresis_deg"] - 1.0) < 1e-6, st                       # 0 에 + 쪽에서 오면 +h, − 쪽이면 −h → 이력 2h
    assert abs(st["steady_err_deg"]["0<+"]["mean_deg"] - 0.5) < 1e-6 and abs(st["steady_err_deg"]["+A"]["mean_deg"] + 0.5) < 1e-6
    assert abs(r2["joints"]["J5"]["ramp"]["15"]["lag_s"] - 0.07) < 1e-9, r2["joints"]["J5"]["ramp"]
    assert r2["joints"]["J5"]["stair"]["4"]["hysteresis_deg"] == 0.0
    assert r1["tip"]["J5"]["stair_3d_mm"]["max"] > 0.0                       # 다리 끝 환산이 0 아닌 값


def test_wrist_response_sim_dry_and_hw_refusal():
    """sim: 손목 마찰 0.3 N·m · J6 위치 이득 10 N·m/rad → 정상 오차는 불감대 ±1.72° 안. 손목 보정을 켜면 거의 0.
    dry: 실제 = 명령이라 오차 0. hw: 확인 입력이 'MOVE' 가 아니면 연결 전에 끝나고 파일도 안 만듦. 진폭 > 5° 는 거부."""
    ps, pc, pd, ph = (os.path.join(TMP, n) for n in ("sim.npz", "simc.npz", "dry.npz", "hw.npz"))
    base = ["--joints", "6", "--amps", "4", "--speeds", "15", "--cycles", "1", "--dwell", "0.8"]
    assert W.main(["--backend", "sim", "--out", ps] + base) == 0
    assert W.main(["--backend", "sim", "--comp", "wrist", "--out", pc] + base) == 0
    s0, s1 = A.analyze_wrist(ps)["joints"]["J6"]["stair"]["4"], A.analyze_wrist(pc)["joints"]["J6"]["stair"]["4"]
    e0 = [v["mean_deg"] for v in s0["steady_err_deg"].values()]
    e1 = [v["mean_deg"] for v in s1["steady_err_deg"].values()]
    assert max(abs(x) for x in e0) <= np.degrees(0.3 / 10.0) + 0.05, e0
    assert max(abs(x) for x in e0) > 0.2 and max(abs(x) for x in e1) < 0.05, (e0, e1)
    assert W.main(["--backend", "dry", "--out", pd] + base) == 0
    rd = A.analyze_wrist(pd)
    assert rd["joints"]["J6"]["stair"]["4"]["hysteresis_deg"] == 0.0 and rd["tip"]["whole_run_3d_mm"]["max"] == 0.0
    try:
        W.main(["--backend", "hw", "--out", ph] + base, input_fn=lambda s: "no")
        raise AssertionError("hw 가 확인 없이 진행됨")
    except SystemExit as e:
        assert "취소" in str(e)
    assert not os.path.exists(ph)
    try:
        W.main(["--backend", "dry", "--amps", "6", "--out", os.path.join(TMP, "x.npz")])
        raise AssertionError("진폭 6° 를 받아들임")
    except SystemExit as e:
        assert "진폭" in str(e)


def test_wrist_response_rest_pose_refused_then_goto_ready():
    """실기 첫 시험 (2026-11-16) 재현: 접힌 휴식 자세 (J2 −2.1°, 원본 한계 0° 밖) 에서는 측정 거부 + --goto ready 안내.
    --goto ready 면 원본 READY 로 옮긴 뒤 측정하고, 옮기는 동안의 기록은 음수 구간 번호라 분석에 안 들어감 (dry)."""
    rest = "0,-2.1,0,0,0,0"
    base = ["--backend", "dry", "--start-deg", rest, "--joints", "6", "--amps", "2", "--speeds", "10", "--cycles", "1", "--dwell", "0.3"]
    try:
        W.main(base + ["--out", os.path.join(TMP, "rest.npz")])
        raise AssertionError("휴식 자세에서 측정을 시작함")
    except SystemExit as e:
        assert "J2" in str(e) and "--goto ready" in str(e)
    p = os.path.join(TMP, "goto.npz")
    assert W.main(base + ["--goto", "ready", "--out", p]) == 0
    meta, R = H.load_record(p)
    assert np.allclose(meta["q0_deg"], [0, 60, -55, 0, 45, 0], atol=1e-6) and meta["goto"] == "ready"
    assert (R["seg"] < 0).sum() > 100 and np.degrees(R["q_cmd"][0, 1]) < 0     # 이동 기록이 남고, 첫 행은 휴식 자세
    r = A.analyze_wrist(p)
    assert list(r["joints"]) == ["J6"]


def _rot(ax, ang):
    ax = np.asarray(ax, float) / np.linalg.norm(ax)
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    return np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K


def test_hand_analysis_recovers_offset_latency_and_noise():
    """합성: 기준 (표식) 궤적 + 고정 오프셋 o + 2 프레임 지연 + 잡음 σ 2 mm → 오프셋 ±2 mm, 지연 ±10 ms, 시험 구간 오차 중앙값이 잡음 수준."""
    rng = np.random.default_rng(0)
    n, dt, lag = 1500, 1 / 30, 2
    t = np.arange(n) * dt
    p = np.stack([0.10 * np.sin(0.7 * t), 0.06 * np.sin(1.1 * t + 1), 0.55 + 0.08 * np.sin(0.5 * t + 2)], axis=1)
    p[300:420] = p[300]                                                     # 정지 4 s
    Rm = np.array([_rot([0.2, 1, 0.3], 0.4 * np.sin(0.3 * k * dt)) @ _rot([1, 0, 0], np.pi) for k in range(n)])
    o = np.array([0.01, -0.03, 0.05])
    palm = p + np.einsum("nij,j->ni", Rm, o)
    palm_d = np.vstack([np.repeat(palm[:1], lag, axis=0), palm[:-lag]]) + rng.normal(0, 0.002, (n, 3))
    R0 = _rot([0, 0, 1], 0.3)
    Rt = np.einsum("nij,jk->nik", Rm, R0)
    path = os.path.join(TMP, "hand.npz")
    H.save_record(path, dict(phase="synthetic", marker_mm=40.0), t=t, hand_valid=np.ones(n, bool), palm_cam=palm_d, palm_filt_cam=palm_d,
                  R_hand_cam=Rt, marker_ok=np.ones(n, bool), marker_t=p, marker_R=Rm, marker_depth_t=p + np.array([0, 0, 0.003]), reproj_px=np.zeros(n))
    r = A.analyze_hand(path)["palm_cam"]
    assert np.linalg.norm(np.array(r["offset_marker_mm"]) - 1000 * o) < 2.0, r["offset_marker_mm"]
    assert abs(r["latency_s"] - lag * dt) < 0.01, r["latency_s"]
    med = r["pos_err_test_mm"]["norm"]["p50"]
    assert 1.0 < med < 12.0, med                                             # 잡음 (σ 2 mm, 3 축) + 2 프레임 지연만큼
    assert r["rot_err_test_deg"]["max"] < 1e-3                               # 회전 오프셋 R0 를 정확히 되찾음 (arccos 반올림 수준)
    assert abs(r["marker_pnp_vs_depth_z_mm"]["mean"] - 3.0) < 1e-6
    assert r["static_jitter_mm"]["windows"] >= 1


def test_marker_detector_pose_on_synthetic_image():
    """알려진 자세로 표식을 그린 합성 영상에서 PnP 위치 오차 < 1.5 mm, 각도 < 3°.
    40 mm 표식이 0.4–0.5 m 에서 화면 약 50 px 라 각도는 2° 남짓 틀림 (첫 시험 2.3°) — 분석은 위치를 주로 쓰고 각도 오차는 참고로만 보고."""
    import cv2
    import hand_tracking as HT
    Kc = np.array([[615.0, 0, 320], [0, 615.0, 240], [0, 0, 1]])
    size = 0.04
    img_m = HT.make_marker_image(os.path.join(TMP, "m.png"), px=400, border_px=0)
    for R_true, t_true in ((_rot([1, 0.2, 0], np.pi + 0.3), np.array([0.03, -0.02, 0.50])), (_rot([0.3, 1, 0], np.pi - 0.4), np.array([-0.05, 0.04, 0.40]))):
        h = size / 2
        obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]])
        proj = (Kc @ (R_true @ obj.T + t_true[:, None])).T
        dst = (proj[:, :2] / proj[:, 2:]).astype(np.float32)
        src = np.array([[0, 0], [399, 0], [399, 399], [0, 399]], np.float32)
        Hm = cv2.getPerspectiveTransform(src, dst)
        canvas = cv2.warpPerspective(img_m, Hm, (640, 480), borderValue=255)
        canvas = cv2.cvtColor(canvas, cv2.COLOR_GRAY2BGR)
        det = HT.MarkerDetector(Kc, np.zeros(5), size)
        m = det(canvas)
        assert m["ok"]
        assert np.linalg.norm(m["t"] - t_true) < 1.5e-3, (m["t"], t_true)
        ang = np.degrees(np.arccos(np.clip((np.trace(m["R"].T @ R_true) - 1) / 2, -1, 1)))
        assert ang < 3.0, ang


def test_teleop_logged_wraps_make_arm_logs_and_restores():
    """원본 make_arm 을 감싸 PiPER 를 기록 자리 클래스로 (dry-run), 기록이 쌓이고, 되돌린 뒤 원본 함수 그대로. 원본 파일 지문 그대로."""
    from casil.teleop_sim.rt_hooks import HookedLoopMixin
    from casil.teleop_sim.upstream import fingerprint
    import teleop_logged as TL
    fp0 = fingerprint()
    up = H.load_upstream()
    T = up.teleop
    orig = T.make_arm
    store = []
    restore = TL.install_logging(T, store)
    args = types.SimpleNamespace(piper_can="can0", dry_run=True, speed=50, piper_ctrl="follow", max_vel=60.0)
    arm = T.make_arm("piper", args)
    assert isinstance(arm, HookedLoopMixin) and isinstance(arm, up.teleop.PiperArm) and store == [arm]
    arm.connect()
    q0 = np.deg2rad(T.ROBOTS["piper"].ready_deg)
    arm.start(initial_q=q0)
    arm.set_target(q0 + np.deg2rad([0, 0, 0, 0, 2, 0]))
    import time
    time.sleep(0.4)
    arm.stop()
    restore()
    assert T.make_arm is orig
    p = os.path.join(TMP, "tl.npz")
    TL.dump(store, p, dict(reason="test"))
    r = A.analyze_teleop(p)
    a = list(r["arms"].values())[0]
    assert a["seconds"] > 0.3 and a["tip_3d_mm_all"]["max"] == 0.0               # dry-run: 실제 = 명령
    assert TL.split_args(["--log-out", "x.npz", "--arms", "left", "--note", "n"]) == ({"log_out": "x.npz", "note": "n"}, ["--arms", "left"])
    assert TL.split_args(["--comp", "wrist", "--log-out", "y.npz", "--max-vel", "30"]) == ({"comp": "wrist", "log_out": "y.npz"}, ["--max-vel", "30"])
    # --comp wrist: 보내는 값에만 손목 세 관절 보정 (wrist_response 와 같은 값). 실제가 명령보다 0.5° 뒤처지면 J4–J6 만 kp·0.5° = 2° 더 보냄
    store2 = []
    restore2 = TL.install_logging(T, store2, comp="wrist")
    arm2 = T.make_arm("piper", args)
    restore2()
    c = arm2.send_comp
    assert c is not None and tuple(c.joints) == (3, 4, 5)
    q = q0.copy()
    qs = c(q, q - np.deg2rad(0.5))
    assert np.allclose(np.degrees(qs - q), [0, 0, 0, 2.0, 2.0, 2.0], atol=1e-9), np.degrees(qs - q)
    arm2.connect(); arm2.start(initial_q=q0); time.sleep(0.2); arm2.stop()
    p2 = os.path.join(TMP, "tl_comp.npz")
    TL.dump(store2, p2, dict(reason="test", comp="wrist"))
    meta2, _ = H.load_record(p2)
    assert meta2["comp"] == "wrist" and list(meta2["comp_summary"]) == meta2["arms"]
    assert T.make_arm is orig and fingerprint() == fp0


if __name__ == "__main__":
    # 모든 test_* 가 정의된 뒤에 실행되도록 파일 맨 끝에 둠 (예전에는 중간에 있어 그 아래 테스트가 빠졌음)
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from run_tests import run_namespace
    sys.exit(1 if run_namespace(globals()) else 0)
