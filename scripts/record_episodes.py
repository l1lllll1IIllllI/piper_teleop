"""사전 정의 규칙으로 고른 평가 에피소드를 closed-loop 로 다시 실행해 영상 저장 (궤적 재생 아님).

규칙: first_failures — eval_episodes.csv 에서 episode_idx 순서로 처음 k 개의 실패 에피소드.
같은 checkpoint·env seed 로 다시 실행하고, 결과(success, peak force)가 CSV 와 일치하는지 검사해 videos/index.json 에 기록한다.

  python scripts/record_episodes.py --run runs/EXP-001/<run_id> --k 1
"""
import argparse, csv, json, os, sys
from pathlib import Path
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import imageio.v2 as imageio
import yaml
from casil.envs.peg_insert import PegInsertEnv, EnvConfig
from casil.eval.runner import run_episode
from casil.expman.provenance import REPO_ROOT, rel
from casil.expman.run import atomic_write_json, now_iso


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    ap.add_argument("--k", type=int, default=1)
    a = ap.parse_args()
    rd = Path(a.run)
    man = json.loads((rd / "manifest.json").read_text(encoding="utf-8"))
    evs = sorted(d for d in (rd / "evals").glob("*__test__*") if (d / "eval_episodes.csv").exists())
    if not evs:
        sys.exit("final test 평가 없음")
    ev = evs[-1]
    cfg = json.loads((ev / "eval_config.json").read_text(encoding="utf-8"))
    rows = list(csv.DictReader(open(ev / "eval_episodes.csv", encoding="utf-8")))
    pick = [r for r in rows if r["success"] == "0"][: a.k]
    if man["kind"] == "reference_eval":
        sys.path.insert(0, str(REPO_ROOT / "scripts"))
        from evaluate import ExpertRunner
        pol, fmode = ExpertRunner(EnvConfig()), "measured"
    else:
        from casil.policies.bc_mlp import load_infer_checkpoint, BCPolicyRunner, FORCE_ENV_MODE
        ck_path = rd / "checkpoints" / cfg["checkpoint_id"]
        if man["kind"] == "filter_eval":
            ck_path = REPO_ROOT / yaml.safe_load((rd / "config_resolved.yaml").read_text(encoding="utf-8"))["parent"]["checkpoint"]
        model, ck = load_infer_checkpoint(ck_path)
        pol, fmode = BCPolicyRunner(model, ck["policy_force_input"], obs_keys=ck.get("obs_keys")), FORCE_ENV_MODE[ck["policy_force_input"]]
        if man["kind"] == "filter_eval":   # 부모 정책 + 같은 필터 설정으로 재실행
            from casil.control.filters import FilteredPolicy, LeadLimit, DiscreteCBF, ContactSpeedLimit, VelocityCBF
            p = cfg["controller"]
            flt = (LeadLimit(EnvConfig(), p["f_lim_axis_N"]) if p["type"] == "simple_limit" else
                   ContactSpeedLimit(EnvConfig(), p["dxy_max_m"], p["lead_xy_max_m"]) if p["type"] == "contact_speed_limit" else
                   VelocityCBF(EnvConfig(), p["v_max_mps"], p["gamma"]) if p["type"] == "velocity_cbf" else
                   DiscreteCBF(EnvConfig(), p["f_lim_axis_N"], p["gamma"], p["force_source"]))
            pol = FilteredPolicy(pol, flt)
    env = PegInsertEnv(EnvConfig(**cfg.get("env_cfg_overrides", {})), force_mode=fmode)
    idx_path = rd / "videos" / "index.json"
    index = json.loads(idx_path.read_text(encoding="utf-8")) if idx_path.exists() else []
    for r in pick:
        row, frames = run_episode(env, pol, int(r["env_seed"]), record=True, label=f"{man['experiment_id']} {cfg['checkpoint_id']} seed={r['env_seed']} [rule: first_failures]")
        vp = rd / "videos" / f"{cfg['eval_id']}_ep{int(r['episode_idx']):03d}_{'succ' if row['success'] else 'fail'}_rerun.mp4"
        imageio.mimsave(vp, frames, fps=10, macro_block_size=8)
        match = (str(row["success"]) == r["success"]) and abs(row["peak_contact_force_N"] - float(r["peak_contact_force_N"])) < 1e-3
        index.append(dict(video=rel(vp), eval_id=cfg["eval_id"], episode_idx=int(r["episode_idx"]), env_seed=int(r["env_seed"]), rule="first_failures",
                          k=a.k, closed_loop_rerun=True, matches_eval_csv=match, rerun_success=row["success"], csv_success=int(r["success"]),
                          failure_category=r["failure_category"], recorded=now_iso()))
        print(rel(vp), "match" if match else "MISMATCH")
    atomic_write_json(idx_path, index)


if __name__ == "__main__":
    main()
