"""실험 관리 체계 검증 (SYNTHETIC fixture — 실제 연구 결과 아님, 보고서 집계에서 제외).

실행:  python tests/test_expman.py
fixture 는 매번 tests/_tmp/ 아래 새로 만들고, 실제 runs/ · EXPERIMENTS.csv · reports/ 는 건드리지 않는다.
"""
import csv, json, shutil, sys, os
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from casil.expman.run import RunContext, atomic_write_json
from casil.expman.schema import EPISODE_COLUMNS
from casil.expman import aggregate as ag
from casil.expman.validate import validate_run
from casil.expman.report import build

TMP = ROOT / "tests" / "_tmp"
CFG = dict(axes=dict(task="SYNTH", simulator="none", env_version="synthetic/0", dataset_id="synthetic", policy_arch="mlp", algorithm="bc",
                     policy_force_input="none", controller_force_input="privileged_oracle", cbf="analytic_cbf", clf="none", recovery="none"),
           synthetic=True, checkpoint_selection_rule="synthetic")


def fake_eval(run, eid, n, k_success, write_summary_wrong=False):
    d = run.dir / "evals" / eid
    d.mkdir(parents=True)
    atomic_write_json(d / "eval_config.json", dict(eval_id=eid, eval_purpose="final_test", split="test", n_episodes=n, status="completed",
                                                   env_config={"max_steps": 10}, definitions={"version": "defs/1.0"}, perturbation="nominal", checkpoint_id="x", checkpoint_step=1))
    with open(d / "eval_episodes.csv", "w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=EPISODE_COLUMNS); w.writeheader()
        for i in range(n):
            s = int(i < k_success)
            w.writerow({k: "" for k in EPISODE_COLUMNS} | dict(eval_id=eid, run_id=run.run_id, experiment_id=run.experiment_id, episode_idx=i,
                       init_id=f"test:{i}", success=s, safe_success=s, failure_category="none" if s else "search_stall", peak_contact_force_N=10 + i,
                       force_limit_N=30, viol_steps=0, progress_frac=1.0 if s else 0.2))
    atomic_write_json(d / "summary.json", dict(success_rate=(k_success / n) + (0.5 if write_summary_wrong else 0), safe_success_rate=k_success / n))


def a_metrics(runs):
    return next(x for x in runs if x["manifest"]["experiment_id"] == "SYN-A")["metrics"]


def main():
    shutil.rmtree(TMP, ignore_errors=True)
    runs_dir = TMP / "runs"
    checks = {}
    # 1) 정상 run
    with RunContext("SYN-A", CFG, 0, runs_dir=runs_dir, metric_columns=["train_loss", "val_rollout_success"]) as r:
        for s in (100, 200):
            r.log_metrics(dict(grad_step=s, train_loss=1.0 / s, **({"val_rollout_success": 0.5} if s == 200 else {})))
        fake_eval(r, f"{r.run_id}__test", 20, 15)
    run_a = r
    # 2) 중단 후 resume: 중복 step 200 (seg1) / 200 (seg2) → seg2 만 집계
    r = RunContext("SYN-B", CFG, 1, runs_dir=runs_dir)
    for s in (100, 200):
        r.log_metrics(dict(grad_step=s, train_loss=9.0))
    r.finish("interrupted", "synthetic crash")
    with RunContext("SYN-B", CFG, 1, resume_dir=str(r.dir), runs_dir=runs_dir) as r2:
        for s in (200, 300):
            r2.log_metrics(dict(grad_step=s, train_loss=1.0))
        fake_eval(r2, f"{r2.run_id}__test", 20, 5, write_summary_wrong=True)
    # 3) 실패 run + NaN 지표 + 쓰다 만 마지막 줄
    try:
        with RunContext("SYN-C", CFG, 2, runs_dir=runs_dir) as r3:
            r3.log_metrics(dict(grad_step=100, train_loss=float("nan")))
            raise RuntimeError("synthetic failure")
    except RuntimeError:
        pass
    with open(r3.dir / "train_metrics.csv", "a", encoding="utf-8") as f:
        f.write("1,200,")   # 부분 기록
    # 4) heartbeat 가 오래된 running run → interrupted 추정
    r4 = RunContext("SYN-D", CFG, 3, runs_dir=runs_dir)
    atomic_write_json(r4.dir / "heartbeat.json", dict(pid=0, unix=0, time="1970"))

    before = {p: p.read_bytes() for p in runs_dir.rglob("*") if p.is_file()}
    out1, out2 = TMP / "EXP1.csv", TMP / "EXP2.csv"
    runs, _ = ag.collect(runs_dir, TMP / "nolegacy", include_synthetic=True)
    ag.write_experiments_csv(ag.experiments_rows(runs), out1)
    runs, _ = ag.collect(runs_dir, TMP / "nolegacy", include_synthetic=True)
    ag.write_experiments_csv(ag.experiments_rows(runs), out1)   # 재실행
    rows = list(csv.DictReader(open(out1, encoding="utf-8")))
    checks["재실행 시 중복 등록 없음 (run 4개 → 4행)"] = len(rows) == 4 and len({r["run_id"] for r in rows}) == 4
    st = {r["experiment_id"]: r for r in rows}
    checks["resume run 은 같은 run_id 1행, segments=2"] = st["SYN-B"]["resume_segments"] == "2"
    b = next(x for x in runs if x["manifest"]["experiment_id"] == "SYN-B")
    checks["resume 중복 step 은 최신 segment 값만 (200 → loss 1.0)"] = [(m["grad_step"], m["train_loss"]) for m in b["metrics"]] == [("100", "9.0"), ("200", "1.0"), ("300", "1.0")]
    checks["실패 run status=failed, error 기록"] = st["SYN-C"]["status"] == "failed" and "synthetic failure" in st["SYN-C"]["error"]
    checks["stale heartbeat → interrupted(추정)"] = st["SYN-D"]["status"] == "interrupted" and st["SYN-D"]["status_source"].startswith("inferred")
    c = next(x for x in runs if x["manifest"]["experiment_id"] == "SYN-C")
    vc = validate_run(c)
    checks["NaN 지표 검출"] = any("비유한" in m or "nonfinite" in m for _, m in vc)
    checks["부분 기록 줄 제외·경고"] = any("불완전 줄" in m for _, m in vc)
    vb = validate_run(b)
    checks["summary.json 불일치 검출 (재계산 우선)"] = any("불일치" in m for _, m in vb)
    a = next(x for x in runs if x["manifest"]["experiment_id"] == "SYN-A")
    checks["선언된 지표 열은 첫 행에 없어도 보존"] = [m["val_rollout_success"] for m in a_metrics(runs)] == ["", "0.5"]
    checks["집계 = 원본 에피소드 (15/20)"] = abs(a["evals"][0]["summary"]["success_rate"] - 0.75) < 1e-12
    checks["누락값은 빈 칸 (env_interactions 0 vs 미기록 구분)"] = st["SYN-A"]["env_interactions"] == "0" and st["SYN-A"]["git_commit"] == ""
    checks["정책 힘 none + 제어기 oracle → sensorless 아님"] = st["SYN-A"]["system_force_access"] == "privileged_oracle"
    checks["synthetic 은 기본 집계에서 제외"] = len(ag.collect(runs_dir, TMP / "nolegacy", include_synthetic=False)[0]) == 0
    after = {p: p.read_bytes() for p in before}
    checks["집계·검증이 원본 파일을 변경하지 않음"] = before == after
    d = build(TMP / "reports", runs_dir, TMP / "nolegacy", include_synthetic=True, experiments_csv=out2)
    checks["보고서 생성 (index.html, meeting_summary.md)"] = (TMP / "reports" / "index.html").exists() and (TMP / "reports" / "meeting_summary.md").exists()
    checks["보고서 수치 = 재계산 (SYN-A 0.75)"] = any(p["experiment_id"] == "SYN-A" and abs(p["success_rate"] - 0.75) < 1e-12 for p in d["per_run"])
    w = 0
    for k, v in checks.items():
        print(("PASS " if v else "FAIL ") + k)
        w += not v
    print(f"{len(checks) - w}/{len(checks)} 통과")
    sys.exit(1 if w else 0)


if __name__ == "__main__":
    main()
