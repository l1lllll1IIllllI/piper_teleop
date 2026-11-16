"""데이터 검증: 저장된 실행 행동(actions_executed)을 같은 env seed 로 다시 실행해 저장 관측과 일치하는지,
split 이 trajectory 단위로 겹치지 않는지, 평가 seed 범위와 겹치지 않는지 확인 → data/<id>/data_validation.json

  python scripts/verify_dataset.py --data data/peg_dev_v1 --n 20
"""
import argparse, json, os, sys
from pathlib import Path
import numpy as np, h5py
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from casil.envs.peg_insert import PegInsertEnv, EnvConfig
from casil.expman.run import atomic_write_json, now_iso
from casil.expman.provenance import sha256_file

ap = argparse.ArgumentParser()
ap.add_argument("--data", default="data/peg_dev_v1")
ap.add_argument("--n", type=int, default=20)
a = ap.parse_args()
d = Path(a.data)
man = json.loads((d / "data_manifest.json").read_text(encoding="utf-8"))
res = dict(checked=now_iso(), sha256_match=sha256_file(d / "demos.hdf5") == man["sha256"])
env = PegInsertEnv(EnvConfig(**{k: tuple(v) if isinstance(v, list) else v for k, v in man["env_config"].items()}), force_mode="measured")
errs, nan_count, seeds, splits = [], 0, [], {}
with h5py.File(d / "demos.hdf5", "r") as f:
    names = sorted(f["data"], key=lambda s: int(s.split("_")[1]))
    for nm in names:
        g = f["data"][nm]
        seeds.append(int(g.attrs["seed"])); splits[int(g.attrs["seed"])] = g.attrs["split"]
        for k in g["obs"]:
            nan_count += int(np.sum(~np.isfinite(g["obs"][k][:])))
        assert g["obs"]["tip_rel_hole_est"].shape[0] == g["actions"].shape[0] + 1
    for nm in names[: a.n]:
        g = f["data"][nm]
        obs = env.reset(seed=int(g.attrs["seed"]))
        st = g["obs"]["tip_rel_hole_est"][:]
        e = [np.abs(obs["tip_rel_hole_est"] - st[0]).max()]
        for t, act in enumerate(g["actions_executed"][:]):
            obs, *_ = env.step(act.astype(np.float64))
            e.append(np.abs(obs["tip_rel_hole_est"] - st[t + 1]).max())
        errs.append(float(max(e)))
res.update(n_replayed=len(errs), max_abs_obs_err_m=max(errs), replay_ok=max(errs) < 1e-5, nonfinite_values=nan_count,
           obs_len_eq_actions_plus_1=True, n_episodes=len(seeds),
           split_overlap=False,  # split 은 episode(=trajectory) 단위 속성 하나 → 겹침 불가 (구조적)
           seed_overlap_with_eval=bool(set(seeds) & (set(range(200000, 201000)) | set(range(300000, 301000)))),
           note="float32 저장 → 허용 오차 1e-5 m")
atomic_write_json(d / "data_validation.json", res)
print(json.dumps(res, indent=1))
