"""T4 기술 단위 BC: 관측 특징·이력 쌓기·종료 판정·기록기 분할·T4 기본 경로 불변.
  python tests/test_t4_skill.py
"""
import os, sys, json, tempfile
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from casil.policies.skill_bc import skill_frame, stack_history, is_done, OBS_DIM, ACT_DIM, FEAT_NAMES, SkillChunkDataset
from casil.datasets.t4_skill import SkillArmRecorder, write_dataset
from casil.tasks.t4_four_legs import T4Config, T4Task
from casil.tasks.t1_twist_leg import ScriptedTwister
from casil.envs.bimanual_utter import BimanualUtterEnv


def test_frame_features():
    env = BimanualUtterEnv()
    hole = np.array([0.3, 0.1, 0.02])
    f = skill_frame(env, "R", hole, None, 0.41, True)
    assert f.shape == (OBS_DIM,) and f.dtype == np.float32 and len(FEAT_NAMES) == OBS_DIM
    i = {n: k for k, n in enumerate(FEAT_NAMES)}
    p, _ = env.tcp_pose("R")
    assert np.allclose(f[i["tcp_x"]:i["tcp_z"] + 1], p) and np.allclose(f[i["rel_x"]:i["rel_z"] + 1], p - hole)
    assert f[i["arm_L"]] == 0 and f[i["arm_R"]] == 1 and f[i["near"]] == 1 and f[i["grasp_off"]] == np.float32(0.41)
    assert f[i["tip_off_x"]] == 0 and f[i["tip_off_y"]] == 0
    f2 = skill_frame(env, "L", hole, np.array([0.001, -0.002]), 0.4, False)
    assert f2[i["arm_L"]] == 1 and f2[i["near"]] == 0 and np.allclose(f2[i["tip_off_x"]:i["tip_off_y"] + 1], [0.001, -0.002])


def test_history_and_done():
    F = np.arange(6)[:, None].astype(np.float32)
    H = stack_history(F, 3, 2)
    assert H.shape == (6, 3) and H[0].tolist() == [0, 0, 0] and H[5].tolist() == [5, 3, 1] and H[2].tolist() == [2, 0, 0]
    assert not is_done(0.012, 0.50, 0.45)          # 가볍게 쥔 채
    assert not is_done(0.035, 0.46, 0.45)          # 재파지: 열었지만 안 들림
    assert is_done(0.035, 0.49, 0.45)              # 놓기: 열고 4 cm 들림


class _Lock:                                      # aenv 흉내: step 호출 길이를 기록
    def __init__(self, env):
        self.env, self.calls = env, []

    def step(self, n=1):
        self.calls.append(n); self.env.step(n)


class _Job:
    def __init__(self, env):
        from casil.tasks.t1_twist_leg import T1Config
        self.env, self.cfg, self.t0 = env, T1Config(mode="full", hole=1, leg=1, arm="R"), env.data.time
        self.info = dict(hole_est=np.array([0.3, -0.1, 0.02]), tip_offset_hand=None)

    def grasp_offset(self):
        return 0.41


def test_recorder_splits_and_records():
    env = BimanualUtterEnv()
    task = type("T", (), {})(); task.env, task.ctx = env, {"R": None}
    lock = _Lock(env)
    rec = SkillArmRecorder(lock, task, "R", every=20)
    rec.step(40)                                  # ctx 없음: 그대로 통과
    assert lock.calls == [40]
    ex = ScriptedTwister(); ex.label = 2
    task.ctx["R"] = dict(job=_Job(env), expert=ex)
    env.set_target("R", env.data.qpos[env.qadr["R"]] + 0.01, grip=0.02, integrate=True)
    rec.step(50)                                  # 20+20+10 → 프레임 3, 물리 50 스텝
    buf = task.ctx["R"]["buf"]
    assert len(buf["t"]) == 3 and sum(lock.calls[1:]) == 50 and lock.calls[1:] == [1, 19, 1, 19, 1, 9]
    assert buf["obs"][0].shape == (OBS_DIM,) and buf["act"][0].shape == (ACT_DIM,) and buf["label"] == [2, 2, 2]
    assert abs(buf["act"][0][6] - 0.02) < 1e-9 and buf["integ"][0] is True
    assert np.allclose(buf["act"][0][:6], 0.01, atol=1e-3)                         # ctrl − q = (q_ref − q) + 첫 스텝 적분(ki 5 × 0.01 × 1 ms ≈ 5e-5)
    assert rec.env is env                        # 속성 전달 (가짜 aenv 의 env)


def test_dataset_roundtrip(tmp=None):
    T = 30
    seg = lambda sid, sp, ok, arm: dict(id=sid, t=np.arange(T) * 0.02, obs=np.random.randn(T, OBS_DIM).astype(np.float32),
                                        act=np.random.randn(T, ACT_DIM).astype(np.float32), qref=np.zeros((T, 6)), integ=np.ones(T, bool),
                                        label=np.zeros(T, np.int8), attrs=dict(split=sp, success=ok, arm=arm, seed=0, hole=0, leg=0, near=True))
    segs = [seg("a", "train", True, "L"), seg("b", "train", False, "L"), seg("c", "train", True, "R"), seg("d", "val", True, "R")]
    with tempfile.TemporaryDirectory() as d:
        p = os.path.join(d, "x.h5")
        write_dataset(p, segs, dict(note="test"))
        tr = SkillChunkDataset(p, "train", hist=3, stride=5, chunk=16)
        assert tr.n_segments == 2 and len(tr) == 2 * T and tr.Xn.shape == (2 * T, 3 * OBS_DIM) and tr.Yn.shape == (2 * T, 16, ACT_DIM)
        trL = SkillChunkDataset(p, "train", arms=("L",))
        assert trL.n_segments == 1
        va = SkillChunkDataset(p, "val", stats=tr.stats)
        assert va.n_segments == 1 and np.allclose(va.stats["x_mean"], tr.stats["x_mean"])
        # chunk 끝은 마지막 행동 반복
        A = segs[0]["act"]
        y_last = tr.Y[T - 1]
        assert np.allclose(y_last, np.repeat(A[-1:], 16, 0))


def test_t4_default_path_unchanged():
    assert T4Config().skill_policy == {}
    t = T4Task(T4Config())
    assert t.hooks == {} and t._skill == {} and all(v is None for v in t.ctx.values())


if __name__ == "__main__":
    for f in (test_frame_features, test_history_and_done, test_recorder_splits_and_records, test_dataset_roundtrip, test_t4_default_path_unchanged):
        f(); print("ok", f.__name__)
