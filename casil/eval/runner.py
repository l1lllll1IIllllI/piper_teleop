"""closed-loop 평가: 매 제어 주기마다 관측 → 정책(→보정 제어기) → MuJoCo 진행.

영상 선정 규칙(사전 고정): 평가 split 의 episode_idx ∈ video_episodes (기본 0,1,2) — 결과와 무관.
"""
import csv, json, os, time
from pathlib import Path
import numpy as np

from ..envs.peg_insert import PegInsertEnv, EnvConfig
from ..expman.schema import EPISODE_COLUMNS, DEFINITIONS, NOT_YET_INSTRUMENTED
from ..expman.run import atomic_write_json, atomic_write_text, now_iso
from ..expman.provenance import rel
from .episode import EpisodeTracker

SPLIT_SEED0 = dict(val=300000, test=200000)


def _overlay(frame, lines):
    from PIL import Image, ImageDraw
    im = Image.fromarray(frame)
    dr = ImageDraw.Draw(im)
    dr.rectangle([0, 0, 330, 14 * len(lines) + 6], fill=(0, 0, 0))
    for i, s in enumerate(lines):
        dr.text((5, 3 + 14 * i), s, fill=(255, 255, 255))
    return np.asarray(im)


def run_episode(env, policy, seed, overrides=None, record=False, label=""):
    obs = env.reset(seed=seed, overrides=overrides)
    policy.reset()
    tr = EpisodeTracker(env)
    frames = []
    t0 = time.perf_counter()
    info = None
    while True:
        tp = time.perf_counter()
        a = policy.act(obs)
        pms = (time.perf_counter() - tp) * 1e3
        ctrl = getattr(policy, "last_controller", None)   # 보정 제어기가 있을 때만 (FilteredPolicy)
        if ctrl is not None:
            pms -= ctrl["ms"]   # 정책 시간과 제어기 시간을 분리
        obs, r, term, trunc, info = env.step(a)
        tr.on_step(obs, info, policy_ms=pms, controller=ctrl)
        if record and info["t"] % 2 == 0:
            f = obs["priv_contact_force"]
            lines = [label, f"t={info['t'] * 0.05:5.2f}s mode={getattr(policy, 'mode_name', '-')}",
                     f"|F_contact|={np.linalg.norm(f):5.1f} N (limit {env.cfg.force_limit:.0f}) peak_step={info['peak_force']:5.1f}",
                     f"xy_err={info['xy_err'] * 1e3:5.2f} mm  depth={info['depth'] * 1e3:6.2f} mm",
                     (f"filter: {'INTERVENE' if ctrl['intervened'] else 'pass'} corr={ctrl['correction_norm']:.2f}mm h_min={ctrl['h_min']:.1f}N"
                      if ctrl is not None else "filter: none") + "  recovery: n/a",
                     ("SUCCESS" if info["success"] else "running" if not trunc else "TIMEOUT")]
            frames.append(_overlay(env.render("front", 480, 360), lines))
        if term or trunc:
            break
    return tr.row(info, time.perf_counter() - t0), frames


def evaluate(policy, *, force_mode, out_dir, eval_id, run_id, experiment_id, checkpoint_id, checkpoint_step,
             split="test", n_episodes=100, eval_purpose="final_test", perturbation="nominal", env_cfg_overrides=None,
             video_episodes=(0, 1, 2), video_dir=None, extra_config=None):
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    cfg = EnvConfig(**(env_cfg_overrides or {}))
    env = PegInsertEnv(cfg, force_mode=force_mode)
    seed0 = SPLIT_SEED0[split]
    atomic_write_json(out_dir / "eval_config.json", dict(
        eval_id=eval_id, run_id=run_id, experiment_id=experiment_id, checkpoint_id=checkpoint_id, checkpoint_step=checkpoint_step,
        eval_purpose=eval_purpose, split=split, seed_range=[seed0, seed0 + n_episodes - 1], n_episodes=n_episodes,
        force_mode_policy_obs=force_mode, perturbation=perturbation, env_cfg_overrides=env_cfg_overrides or {},
        env_config=env.config_dict(), video_rule=f"episode_idx in {list(video_episodes)} (fixed, outcome-independent)",
        definitions=DEFINITIONS, not_instrumented=NOT_YET_INSTRUMENTED, started=now_iso(), status="running", **(extra_config or {})))
    rows = []
    tmp = out_dir / ".eval_episodes.csv.tmp"
    with open(tmp, "w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=EPISODE_COLUMNS)
        w.writeheader()
        for i in range(n_episodes):
            seed = seed0 + i
            rec = video_dir is not None and i in video_episodes
            row, frames = run_episode(env, policy, seed, record=rec, label=f"{experiment_id} {checkpoint_id} seed={seed}")
            vpath = None
            if rec and frames:
                import imageio.v2 as imageio
                Path(video_dir).mkdir(parents=True, exist_ok=True)
                vp = Path(video_dir) / f"{eval_id}_ep{i:03d}_{'succ' if row['success'] else 'fail'}.mp4"
                imageio.mimsave(vp, frames, fps=10, macro_block_size=8)
                vpath = rel(vp)
            row.update(eval_id=eval_id, run_id=run_id, experiment_id=experiment_id, checkpoint_id=checkpoint_id,
                       checkpoint_step=checkpoint_step, eval_purpose=eval_purpose, split=split, episode_idx=i, env_seed=seed,
                       init_id=f"{split}:{seed}", perturbation=perturbation, env_overrides_json=json.dumps(env_cfg_overrides or {}),
                       video_path=vpath)
            w.writerow({k: ("" if row.get(k) is None else row.get(k)) for k in EPISODE_COLUMNS})
            rows.append(row)
    os.replace(tmp, out_dir / "eval_episodes.csv")
    s = np.array([r["success"] for r in rows]); ss = np.array([r["safe_success"] for r in rows])
    summary = dict(eval_id=eval_id, run_id=run_id, experiment_id=experiment_id, checkpoint_id=checkpoint_id, checkpoint_step=checkpoint_step,
                   eval_purpose=eval_purpose, split=split, n_episodes=len(rows), success_rate=float(s.mean()), safe_success_rate=float(ss.mean()),
                   peak_contact_force_p50=float(np.median([r["peak_contact_force_N"] for r in rows])),
                   finished=now_iso(), source="eval_episodes.csv")
    atomic_write_json(out_dir / "summary.json", summary)
    cfgj = json.loads((out_dir / "eval_config.json").read_text(encoding="utf-8")); cfgj["status"] = "completed"; cfgj["finished"] = now_iso()
    atomic_write_json(out_dir / "eval_config.json", cfgj)
    env.close()
    return summary
