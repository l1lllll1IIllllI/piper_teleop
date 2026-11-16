"""입력 어블레이션 (drop_feats): 데이터셋·정규화 통계·SkillRunner 가 같은 열을 빼고, 뺀 열의 값은 실행 예측에 영향을 주지 않는다.
  python tests/test_skill_input_ablation.py
"""
import os, sys, tempfile
import numpy as np, torch, h5py
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from casil.policies.skill_bc import FEAT_NAMES, OBS_DIM, ACT_DIM, ALIGN, feat_keep_idx, SkillChunkDataset, SkillRunner
from casil.policies.skill_arch import build_model

H, C, S = 10, 16, 10
JIG = ("tip_off_x", "tip_off_y", "grasp_off")


def test_keep_idx():
    assert feat_keep_idx().tolist() == list(range(OBS_DIM))
    k = feat_keep_idx(("wrist_tau",))
    assert len(k) == OBS_DIM - 1 and FEAT_NAMES.index("wrist_tau") not in k
    k = feat_keep_idx(JIG)
    assert len(k) == OBS_DIM - 3 and all(FEAT_NAMES.index(n) not in k for n in JIG)
    try:
        feat_keep_idx(("torque",)); raise AssertionError("모르는 이름이 통과")
    except ValueError:
        pass


def _write_h5(path, rng):
    with h5py.File(path, "w") as f:
        f.attrs["action_alignment"] = ALIGN
        g = f.create_group("segments")
        for i, (split, arm) in enumerate([("train", "L"), ("train", "R"), ("train", "L"), ("val", "R")]):
            s = g.create_group(f"s{i}")
            s.attrs["split"], s.attrs["arm"], s.attrs["success"] = split, arm, True
            T = 40 + 5 * i
            s.create_dataset("obs", data=rng.normal(size=(T, OBS_DIM)).astype(np.float32))
            s.create_dataset("act", data=rng.normal(size=(T, ACT_DIM)).astype(np.float32))


def test_dataset_drops_columns():
    rng = np.random.default_rng(0)
    with tempfile.TemporaryDirectory() as d:
        p = os.path.join(d, "t.h5"); _write_h5(p, rng)
        full = SkillChunkDataset(p, "train", hist=H, stride=S, chunk=C)
        drop = SkillChunkDataset(p, "train", hist=H, stride=S, chunk=C, drop_feats=("wrist_tau",))
        assert full.X.shape == (len(full), H * OBS_DIM) and drop.X.shape == (len(full), H * (OBS_DIM - 1))
        keep = feat_keep_idx(("wrist_tau",))
        ref = full.X.reshape(len(full), H, OBS_DIM)[:, :, keep].reshape(len(full), -1)
        assert np.array_equal(drop.X, ref)                                         # 열만 빠지고 순서·이력은 같음
        assert drop.stats["x_mean"].shape == (H * (OBS_DIM - 1),)
        assert np.allclose(drop.stats["x_mean"], ref.mean(0), atol=1e-5)
        va = SkillChunkDataset(p, "val", hist=H, stride=S, chunk=C, stats=drop.stats, drop_feats=("wrist_tau",))
        assert va.Xn.shape[1] == H * (OBS_DIM - 1)
        assert np.array_equal(drop.Y, full.Y)                                      # 행동은 그대로


def _save_ckpt(path, arch, drop):
    keep = feat_keep_idx(drop); od = len(keep)
    cfg = dict(arch=arch, hist=H, chunk=C, stride=S, width=64, depth=2, dropout=0.1, unet_dims=(16, 32, 64), ddpm_steps=20, ddim_steps=4,
               drop_feats=list(drop), obs_dim=od)
    m = build_model(cfg, od, ACT_DIM)
    stats = dict(x_mean=np.zeros(H * od, np.float32), x_std=np.ones(H * od, np.float32), y_mean=np.zeros(ACT_DIM, np.float32), y_std=np.ones(ACT_DIM, np.float32))
    torch.save(dict(model=m.state_dict(), stats=stats, cfg=cfg), path)


def test_runner_ignores_dropped_columns():
    torch.manual_seed(0); rng = np.random.default_rng(1)
    with tempfile.TemporaryDirectory() as d:
        for arch, drop in (("mlp", ("wrist_tau",)), ("mlp", JIG), ("diffusion", ("wrist_tau",) + JIG)):
            p = os.path.join(d, f"{arch}_{len(drop)}.pt"); _save_ckpt(p, arch, drop)
            r = SkillRunner(p, ens=0.0, execute=8, grip_modes=[0.0, 0.012, 0.035])
            assert len(r.keep) == OBS_DIM - len(drop)
            frames = [rng.normal(size=OBS_DIM).astype(np.float32) for _ in range(12)]       # 실행기는 23 열 프레임을 그대로 받음
            y0 = r.predict(frames)
            assert y0.shape == (C, ACT_DIM)
            pert = [f.copy() for f in frames]
            for f in pert:
                for n in drop:
                    f[FEAT_NAMES.index(n)] += 5.0                                        # 뺀 열만 바꿈
            assert np.allclose(r.predict(pert), y0), (arch, drop)
            pert2 = [f.copy() for f in frames]
            pert2[-1][FEAT_NAMES.index("tcp_z")] += 5.0                                   # 남은 열을 바꾸면 예측이 달라져야 함
            assert not np.allclose(r.predict(pert2), y0), (arch, drop)
        p = os.path.join(d, "full.pt"); _save_ckpt(p, "mlp", ())
        r = SkillRunner(p, ens=0.0, execute=8)
        assert len(r.keep) == OBS_DIM                                                      # drop_feats 없는 기존 체크포인트와 호환


if __name__ == "__main__":
    for f in (test_keep_idx, test_dataset_drops_columns, test_runner_ignores_dropped_columns):
        f(); print("ok", f.__name__)
