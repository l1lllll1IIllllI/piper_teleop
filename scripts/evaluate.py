"""최종 평가 (test split). 선택 checkpoint 는 학습 중 validation 규칙으로 정해진 manifest.best_checkpoint 를 사용한다.

예)
  python scripts/evaluate.py --run runs/EXP-002/<run_id> --n 100
  python scripts/evaluate.py --expert --experiment EXP-000 --n 100      # 스크립트 전문가 참조 평가
"""
import argparse, json, os, sys
from pathlib import Path
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import yaml
from casil.expman.run import RunContext, atomic_write_json, now_iso
from casil.expman.provenance import REPO_ROOT
from casil.eval.runner import evaluate


class ExpertRunner:
    def __init__(self, cfg):
        from casil.experts.scripted import ScriptedInserter
        self.ex = ScriptedInserter(cfg)

    def reset(self):
        self.ex.reset()

    def act(self, obs):
        return self.ex.act(obs)

    @property
    def mode_name(self):
        return self.ex.mode_name


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", default=None)
    ap.add_argument("--expert", action="store_true")
    ap.add_argument("--experiment", default="EXP-000")
    ap.add_argument("--n", type=int, default=100)
    ap.add_argument("--split", default="test")
    ap.add_argument("--videos", default="0,1,2")
    ap.add_argument("--checkpoint", default=None, help="기본: manifest.best_checkpoint (validation 기준)")
    args = ap.parse_args()
    vids = tuple(int(v) for v in args.videos.split(",") if v != "")

    if args.expert:
        from casil.envs.peg_insert import EnvConfig
        cfg = dict(axes=dict(task="CASIL-PegInsert-Dev", simulator="mujoco", env_version="peg_insert_dev/1.0", dataset_id=None,
                             policy_arch="scripted_fsm", algorithm="scripted", policy_force_input="measured_ft",
                             controller_force_input="not_applicable", cbf="none", clf="none", recovery="none"),
                   note="데이터 생성에 쓴 스크립트 전문가(DART 노이즈 없이). 학습 정책 아님 — 참조용", checkpoint_selection_rule=None)
        with RunContext(args.experiment, cfg, seed=0, kind="reference_eval") as run:
            eid = f"{run.run_id}__{args.split}__expert"
            sm = evaluate(ExpertRunner(EnvConfig()), force_mode="measured", out_dir=run.dir / "evals" / eid, eval_id=eid, run_id=run.run_id,
                          experiment_id=args.experiment, checkpoint_id="scripted", checkpoint_step=None, split=args.split,
                          n_episodes=args.n, eval_purpose="final_test", video_episodes=vids, video_dir=run.dir / "videos")
        print(json.dumps(sm, ensure_ascii=False))
        return

    from casil.policies.bc_mlp import load_infer_checkpoint, BCPolicyRunner, FORCE_ENV_MODE
    rd = Path(args.run)
    man = json.loads((rd / "manifest.json").read_text(encoding="utf-8"))
    if man["status"] != "completed":
        raise SystemExit(f"run 상태가 completed 가 아님: {man['status']}")
    ck_rel = args.checkpoint or man["best_checkpoint"]["checkpoint"]
    model, ck = load_infer_checkpoint(REPO_ROOT / ck_rel)
    fi = ck["policy_force_input"]
    eid = f"{man['run_id']}__{args.split}__{ck['grad_step']:07d}"
    out = rd / "evals" / eid
    if (out / "summary.json").exists():
        raise SystemExit(f"이미 존재하는 평가: {out} (덮어쓰지 않음)")
    sm = evaluate(BCPolicyRunner(model, fi, obs_keys=ck.get("obs_keys")),force_mode=FORCE_ENV_MODE[fi], out_dir=out, eval_id=eid, run_id=man["run_id"],
                  experiment_id=man["experiment_id"], checkpoint_id=Path(ck_rel).name, checkpoint_step=ck["grad_step"],
                  split=args.split, n_episodes=args.n, eval_purpose="final_test", video_episodes=vids, video_dir=rd / "videos")
    sel = json.loads((out / "eval_config.json").read_text(encoding="utf-8"))
    sel["checkpoint_selection"] = dict(rule=man.get("checkpoint_selection_rule"), selected=man.get("best_checkpoint"), override=args.checkpoint)
    atomic_write_json(out / "eval_config.json", sel)
    print(json.dumps(sm, ensure_ascii=False))


if __name__ == "__main__":
    main()
