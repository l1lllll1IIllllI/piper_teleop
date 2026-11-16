"""공통 CLI:  python -m casil.expman <command>

  scan              run 탐색 결과(상태·근거) 출력
  register-legacy   표준 형식이 아닌 기존 결과를 옮기지 않고 registry/legacy/*.json 으로 참조 등록
  validate          로그 검증 (reports/validation.json)
  aggregate         EXPERIMENTS.csv 재생성
  report            EXPERIMENTS.csv + reports/index.html + 그래프 + meeting_summary.md
옵션: --runs-dir, --legacy-dir, --out, --include-synthetic (테스트 fixture 용)
"""
import argparse, json, sys
from pathlib import Path

from .provenance import REPO_ROOT, rel
from .run import atomic_write_json, now_iso
from .schema import SCHEMA_VERSION


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m casil.expman")
    ap.add_argument("command", choices=["scan", "register-legacy", "validate", "aggregate", "report"])
    ap.add_argument("--runs-dir", default=None)
    ap.add_argument("--legacy-dir", default=None)
    ap.add_argument("--out", default=None, help="report 출력 폴더 (기본 reports/)")
    ap.add_argument("--experiments-csv", default=None)
    ap.add_argument("--include-synthetic", action="store_true")
    # register-legacy
    ap.add_argument("--path", default=None)
    ap.add_argument("--experiment", default=None)
    ap.add_argument("--kind", default="legacy")
    ap.add_argument("--note", default="")
    a = ap.parse_args(argv)

    from .aggregate import collect, experiments_rows, write_experiments_csv
    from .validate import validate_run
    if a.command == "register-legacy":
        p = Path(a.path).resolve()
        if not p.exists():
            sys.exit(f"경로 없음: {p}")
        legacy_dir = Path(a.legacy_dir or REPO_ROOT / "registry" / "legacy")
        run_id = f"{a.experiment}__legacy__{p.name}"
        out = legacy_dir / f"{run_id}.json"
        if out.exists():
            print(f"이미 등록됨 (변경 없음): {rel(out)}")
            return
        files = sorted(rel(x) for x in p.rglob("*") if x.is_file()) if p.is_dir() else [rel(p)]
        atomic_write_json(out, dict(schema_version=SCHEMA_VERSION, kind=a.kind, legacy=True, experiment_id=a.experiment, run_id=run_id,
                                    status="unknown", status_note="표준 종료 기록 없음 — 파일 존재만으로 completed 판정하지 않음",
                                    start_time=None, end_time=None, train_seed=None, axes={}, segments=[], registered=now_iso(),
                                    paths=dict(root=rel(p)), files=files, note=a.note))
        print(f"등록: {rel(out)}")
        return
    runs, reg = collect(a.runs_dir, a.legacy_dir, a.include_synthetic)
    if a.command == "scan":
        for r in runs:
            m = r["manifest"] or {}
            print(f"{m.get('experiment_id')}\t{m.get('run_id')}\t{r['status']}\t{r['status_source']}\t{rel(r['dir']) if r['dir'] else None}")
        print(f"총 {len(runs)} run")
    elif a.command == "validate":
        res = {(r["manifest"] or {}).get("run_id", str(r["dir"])): validate_run(r) for r in runs}
        out = Path(a.out or REPO_ROOT / "reports") / "validation.json"
        atomic_write_json(out, res)
        n_err = sum(1 for v in res.values() for lv, _ in v if lv == "error")
        for rid, iss in res.items():
            for lv, msg in iss:
                if lv != "info":
                    print(f"[{lv}] {rid}: {msg}")
        print(f"검증 완료: run {len(res)}개, error {n_err}개 → {rel(out)}")
    elif a.command == "aggregate":
        p = write_experiments_csv(experiments_rows(runs), a.experiments_csv)
        print(f"{rel(p)} 재생성: {len(runs)}행")
    elif a.command == "report":
        from .report import build
        d = build(a.out, a.runs_dir, a.legacy_dir, a.include_synthetic, a.experiments_csv)
        out = Path(a.out or REPO_ROOT / "reports")
        print(f"보고서: {rel(out / 'index.html')} · 요약: {rel(out / 'meeting_summary.md')} · 목록: {d['experiments_csv']} · run {d['n_runs']}개")


if __name__ == "__main__":
    main()
