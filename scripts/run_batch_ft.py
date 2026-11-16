"""F/T 정보 조건별 BC-MLP 학습 + test 평가 (EXP-001..004 x seeds). Windows/Ubuntu 공통.

  python scripts/run_batch_ft.py --seeds 0 1 2 --parallel 4
각 학습은 별도 프로세스이며 manifest 에 독립적으로 기록된다. 실패한 run 은 failed 로 남고 배치는 계속된다.
"""
import argparse, json, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CONDS = {"EXP-001": "none", "EXP-002": "measured_ft", "EXP-003": "estimated_ft", "EXP-004": "privileged_oracle"}


def run(cmd, log):
    with open(log, "w", encoding="utf-8") as f:
        return subprocess.run(cmd, cwd=ROOT, stdout=f, stderr=subprocess.STDOUT).returncode


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2])
    ap.add_argument("--parallel", type=int, default=4)
    ap.add_argument("--n_test", type=int, default=100)
    ap.add_argument("--extra", nargs="*", default=[], help="train_bc.py --set 에 추가할 key=value")
    ap.add_argument("--conds", nargs="*", default=None, help="EXP-ID=force_input 목록 (기본: EXP-001..004)")
    args = ap.parse_args()
    conds = dict(c.split("=", 1) for c in args.conds) if args.conds else CONDS
    (ROOT / "logs").mkdir(exist_ok=True)
    jobs = [(e, f, s) for s in args.seeds for e, f in conds.items()]
    with ThreadPoolExecutor(args.parallel) as ex:
        rcs = list(ex.map(lambda j: run([sys.executable, "scripts/train_bc.py", "--experiment", j[0], "--seed", str(j[2]),
                                         "--set", f"axes.policy_force_input={j[1]}", *args.extra],
                                        ROOT / "logs" / f"train_{j[0]}_s{j[2]}.log"), jobs))
    print("train return codes:", dict(zip([f"{e}_s{s}" for e, _, s in jobs], rcs)))
    todo = []
    for e in conds:
        for rd in sorted((ROOT / "runs" / e).glob("*/")):
            man = json.loads((rd / "manifest.json").read_text(encoding="utf-8"))
            if man["status"] == "completed" and not list((rd / "evals").glob("*__test__*")):
                todo.append(rd)
    with ThreadPoolExecutor(args.parallel) as ex:
        rcs = list(ex.map(lambda rd: run([sys.executable, "scripts/evaluate.py", "--run", str(rd), "--n", str(args.n_test)],
                                         ROOT / "logs" / f"eval_{rd.name}.log"), todo))
    print("eval return codes:", dict(zip([rd.name for rd in todo], rcs)))


if __name__ == "__main__":
    main()
