"""deploy/piper_runtime 검증 (2026-11-03, exp006 D). 하드웨어 없음 — 가짜 팔(FakePiper)·같은 PC 루프백 TCP 만.
  python tests/test_deploy_runtime.py
"""
import ast, glob, os, sys, tempfile, threading, time
import numpy as np
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "deploy"))
from piper_runtime import protocol as P
from piper_runtime.supervisor import Supervisor, SupervisorCfg
from piper_runtime.backends import FakePiper, sdk_units
from piper_runtime.transport import Server, connect
from piper_runtime.executor import Runtime
from piper_runtime.pc_client import Client, ReplayPolicy, HoldPolicy

Q0 = [0.0, 1.57, -1.3485, 0.0, 0.0, 0.0]


def test_py38_syntax():
    files = glob.glob(os.path.join(ROOT, "deploy", "**", "*.py"), recursive=True)
    for f in files:
        src = open(f, encoding="utf-8").read()
        ast.parse(src, filename=f, feature_version=(3, 8))
        assert " | None" not in src and "match " not in src.split("\n")[0], f
    print("ok Python 3.8 문법 (ast feature_version) — 파일", len(files), "(실제 3.8 인터프리터 실행은 미검증)")


def test_protocol():
    m = P.make("action", seq=1, ref_state_seq=3, kind="closed_loop_policy", policy_id="x", dt=0.02, q_targets=[Q0, Q0], grip_targets=[0.0, 0.0])
    assert P.decode(P.encode(m))["seq"] == 1
    for bad in [dict(m, kind="teleport"), dict(m, q_targets=[[0, 1]]), dict(m, grip_targets=[0.0]), dict(m, ver="x"), dict(m, dt=5.0),
                dict(m, q_targets=[Q0[:5] + [float("nan")]])]:
        try:
            P.validate(bad); raise AssertionError("통과하면 안 됨: %s" % bad)
        except P.ProtocolError:
            pass
    print("ok 메시지 형식 검증")


def act(seq, ref, q, dt=0.02, g=None):
    q = np.asarray(q, float)
    return P.make("action", seq=seq, ref_state_seq=ref, kind="closed_loop_policy", policy_id="t", dt=dt, q_targets=q.tolist(),
                  grip_targets=(np.zeros(len(q)) if g is None else np.asarray(g)).tolist())


def test_supervisor_rules():
    s = Supervisor(SupervisorCfg(max_obs_age=0.25))
    traj = np.tile(Q0, (16, 1)); traj[:, 0] = np.linspace(0, 0.1, 16)           # 0.1 rad / 0.3 s
    s.note_state(1, 10.0); s.note_rx(10.0)
    assert s.offer(act(1, 1, traj), 10.05, Q0)["accepted"]
    assert not s.offer(act(1, 1, traj), 10.06, Q0)["accepted"]                  # 중복 seq
    r = s.offer(act(2, 1, traj), 10.40, Q0); assert not r["accepted"] and "obs_too_old" in r["reason"], r
    assert "ref_state_unknown" in s.offer(act(3, 99, traj), 10.0, Q0)["reason"]
    s.note_state(2, 10.0)
    r = s.offer(act(4, 2, traj), 10.1, Q0); assert r["accepted"] and r["k0"] == 5, r                # 지연 보정: 0.1 s / 0.02 = 5 스텝 건너뜀
    bad = traj.copy(); bad[:, 5] = 2.5
    s.note_state(3, 10.1); assert "joint_limit" in s.offer(act(5, 3, bad), 10.1, Q0)["reason"]
    far = traj.copy(); far[:, 1] += 0.3
    s.note_state(4, 10.1); assert "first_target_jump" in s.offer(act(6, 4, far), 10.1, Q0)["reason"]
    fast = traj.copy(); fast[:, 0] = np.linspace(0, 1.0, 16)
    s.note_state(5, 10.1); assert "velocity" in s.offer(act(7, 5, fast), 10.1, Q0)["reason"]
    s.note_state(6, 10.1); assert "grip_range" in s.offer(act(8, 6, traj, g=np.full(16, 0.2)), 10.1, Q0)["reason"]
    # 틱: chunk 실행 → 다 쓰면 hold, 통신 끊김 → hold → stopped(빗장)
    s2 = Supervisor(); s2.note_state(1, 0.0); s2.note_rx(0.0)
    assert s2.offer(act(1, 1, traj), 0.0, Q0)["accepted"]
    o = s2.tick(0.1); assert o["mode"] == "run" and o["step"] == 5
    o = s2.tick(0.5); assert o["mode"] == "hold" and "comm_timeout" in o["reason"], o
    o = s2.tick(1.2); assert o["mode"] == "stopped", o
    s2.note_state(2, 1.3); s2.note_rx(1.3)
    assert not s2.offer(act(2, 2, traj), 1.3, Q0)["accepted"] and s2.tick(1.31)["mode"] == "stopped"        # 빗장
    s2.reset_stop(); s2.note_rx(1.4); s2.note_state(3, 1.4)
    assert s2.offer(act(3, 3, traj), 1.4, Q0)["accepted"] and s2.tick(1.41)["mode"] == "run"
    s3 = Supervisor(); s3.note_state(1, 0.0); s3.note_rx(0.0); s3.offer(act(1, 1, traj), 0.0, Q0)
    assert s3.tick(0.25)["mode"] == "run"                                         # 16 스텝 × 0.02 = 0.32 s 짜리 chunk
    s3.note_rx(0.3)
    o = s3.tick(0.33); assert o["mode"] == "hold" and o["reason"] == "chunk_done", o
    assert sdk_units([0.0, np.pi / 2, 0, 0, 0, 0], 0.035) == dict(JointCtrl=[0, 90000, 0, 0, 0, 0], GripperCtrl_angle=35000)
    print("ok 감독 규칙 (중복·오래된 관측·지연 건너뛰기·한계·튐·속도·그리퍼·통신 끊김 빗장·SDK 단위)")


def _episode(tmp):
    """가짜 팔 시험용 관절 궤적 (exp006 C 의 에피소드가 있으면 그것, 없으면 합성)."""
    eps = sorted(glob.glob(os.path.join(ROOT, "results", "single_arm_demo", "kinexp_candidate_h0_v2_20261103", "ep_*.npz")))
    p = os.path.join(tmp, "traj.npz")
    if eps:
        z = np.load(eps[0], allow_pickle=False)
        q, g, t = z["q"], z["grip"], z["t"]
    else:
        t = np.arange(0, 6, 0.02); q = np.tile(Q0, (len(t), 1)); q[:, 0] = 0.2 * np.sin(t); g = np.zeros(len(t))
    np.savez(p, q=q[:400], grip=g[:400], t=t[:400])
    return p, q[:400], t[:400]


def run_loop(policy, seconds, delay=0.0, stop_client_at=None):
    srv = Server("127.0.0.1", 0)
    traj_q0 = policy.q[0] if isinstance(policy, ReplayPolicy) else Q0
    fake = FakePiper(q0=traj_q0, tau=0.04)
    rt = Runtime(fake, srv.accept, Supervisor(SupervisorCfg(max_obs_age=0.25)), hz=50, simulate=True)
    th = threading.Thread(target=rt.run, args=(seconds,), daemon=True); th.start()
    time.sleep(0.05)
    cl = Client(connect("127.0.0.1", srv.port), policy, execute=8, delay_s=delay)
    t0 = time.monotonic(); thb = 0
    track = []
    while time.monotonic() - t0 < seconds - 0.1:
        if stop_client_at is not None and time.monotonic() - t0 > stop_client_at:
            cl.conn.close(); break
        cl.step()
        if time.monotonic() - thb > 0.2:
            cl.heartbeat(); thb = time.monotonic()
        if isinstance(policy, ReplayPolicy) and policy.t0 is not None and cl.history:
            st = cl.history[-1]
            i = int(round((st["t_mono"] - policy.t0) / policy.dt))
            if 10 < i < len(policy.q):
                track.append(np.max(np.abs(np.asarray(st["q"]) - policy.q[min(i, len(policy.q) - 1)])))
        time.sleep(0.002)
    th.join(); srv.close()
    return rt, cl, track


def test_loopback():
    tmp = tempfile.mkdtemp()
    p, q, t = _episode(tmp)
    rt, cl, track = run_loop(ReplayPolicy(p, n=16), 3.0)
    c = rt.sup.counters
    assert c["accepted"] >= 10 and c["rejected"] == 0, (c, rt.sup.last_reject)
    assert len(track) > 50 and np.median(track) < 0.05, (len(track), np.median(track) if track else None)
    print("ok 루프백 재생(open_loop_replay, 가짜 팔): 수락 %d, 거부 0, 추종 오차 중앙 %.4f rad, 추론 %.2f ms, 왕복 %.2f ms (같은 PC)"
          % (c["accepted"], np.median(track), 1000 * np.median(cl.infer), 1000 * np.median(cl.rtt) if cl.rtt else -1))
    rt, cl, _ = run_loop(HoldPolicy(), 2.0, delay=0.35)
    assert rt.sup.counters["accepted"] == 0 and "obs_too_old" in (rt.sup.last_reject or ""), (rt.sup.counters, rt.sup.last_reject)
    print("ok 0.35 s 추론 지연 → 전부 거부 (obs_too_old), 로봇은 hold")
    rt, cl, _ = run_loop(HoldPolicy(), 2.5, stop_client_at=0.6)
    assert rt.sup.stopped
    print("ok PC 연결 끊김 → hold → 1 s 뒤 stopped(빗장)")


def test_np_policy_equivalence():
    try:
        import torch
    except ImportError:
        print("skip torch 없음"); return
    from casil.policies.skill_arch import build_model
    from casil.policies.skill_bc import feat_keep_idx, ACT_DIM
    sys.path.insert(0, os.path.join(ROOT, "deploy"))
    from tools.export_policy_npz import export
    from piper_runtime.np_policy import NpPolicy
    tmp = tempfile.mkdtemp()
    for run in ("diffusion_h10st10_c16_s0", "mlp_h6_c16_s0"):
        ck = os.path.join(ROOT, "experiments", "exp005_t4_skill_bc", run, "model.pt")
        p = export(ck, os.path.join(tmp, run + ".npz"))
        c = torch.load(ck, map_location="cpu", weights_only=False); cfg = dict(c["cfg"])
        m = build_model(cfg, len(feat_keep_idx(cfg.get("drop_feats", ()))), ACT_DIM, dropout=0.0); m.load_state_dict(c["model"]); m.eval()
        rng = np.random.default_rng(3)
        if cfg.get("arch") == "diffusion":
            for n in (50, 10):
                npp = NpPolicy(p, ddim_steps=n)
                x = rng.standard_normal((1, m.cond[0].in_features)); noise = rng.standard_normal((1, cfg["chunk"], ACT_DIM))
                with torch.no_grad():
                    cc = m.cond(torch.tensor(x, dtype=torch.float32)); y = torch.tensor(noise, dtype=torch.float32)
                    steps = torch.linspace(m.T - 1, 0, n).round().long()
                    for i, tt in enumerate(steps):
                        ab = m.alphas_cum[tt]; eps = m.net(y.transpose(1, 2), tt.expand(1), cc).transpose(1, 2)
                        x0 = ((y - (1 - ab).sqrt() * eps) / ab.sqrt()).clamp(-m.clip, m.clip)
                        y = (m.alphas_cum[steps[i + 1]].sqrt() * x0 + (1 - m.alphas_cum[steps[i + 1]]).sqrt() * eps) if i + 1 < n else x0
                d = float(np.abs(npp.forward_norm(x, noise) - y.numpy()).max())
                assert d < 1e-4, d
                print("ok numpy≡torch %s DDIM %d: 최대 차이 %.2e (정규화 공간)" % (run, n, d))
        else:
            npp = NpPolicy(p)
            x = rng.standard_normal((1, m.net[0].in_features))
            with torch.no_grad():
                d = float(np.abs(npp.forward_norm(x) - m(torch.tensor(x, dtype=torch.float32)).numpy()).max())
            assert d < 1e-4, d
            print("ok numpy≡torch %s: 최대 차이 %.2e" % (run, d))


if __name__ == "__main__":
    test_py38_syntax(); test_protocol(); test_supervisor_rules(); test_loopback(); test_np_policy_equivalence()
