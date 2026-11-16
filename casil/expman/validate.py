"""로그 검증: 원본은 읽기만 하고 문제 목록을 반환한다."""
from pathlib import Path
from .schema import SCHEMA_VERSION, AXES

REQUIRED_MANIFEST = ("schema_version", "experiment_id", "run_id", "status", "start_time", "axes", "segments")


def validate_run(r):
    issues = []   # (level, message)
    m = r["manifest"]
    if m is None:
        return [("error", "manifest.json 없음")]
    if "__error__" in m:
        return [("error", m["__error__"])]
    for k in REQUIRED_MANIFEST:
        if k not in m:
            issues.append(("error" if not r["legacy"] else "info", f"manifest 필드 누락: {k}"))
    if m.get("schema_version") not in (SCHEMA_VERSION, None):
        issues.append(("warn", f"schema_version 상이: {m.get('schema_version')}"))
    ax = m.get("axes") or {}
    missing_axes = [a for a in AXES if a not in ax]
    if missing_axes and not r["legacy"]:
        issues.append(("warn", f"axes 누락: {missing_axes}"))
    intended = (r.get("registry") or {}).get("intended_axes") or {}
    for k, v in intended.items():
        if k in ax and ax[k] != v:
            issues.append(("error", f"registry 의도 축과 실제 설정 불일치: {k} registry={v} actual={ax[k]}"))
    reg_ex = (r.get("registry") or {}).get("obs_exclude")
    act_ex = ((m.get("obs_spec") or {}).get("exclude")) if m.get("kind") == "train" else None
    if m.get("kind") == "train" and (reg_ex or act_ex) and sorted(reg_ex or []) != sorted(act_ex or []):
        issues.append(("error", f"registry obs_exclude={reg_ex} 와 실제 obs.exclude={act_ex} 불일치"))
    if (r.get("registry") or {}).get("caution"):
        issues.append(("warn", f"비교 주의: {r['registry']['caution']}"))
    if not r.get("registry"):
        issues.append(("warn", f"experiments/registry.yaml 에 {m.get('experiment_id')} 미등록"))
    st = r.get("status")
    if r["legacy"]:
        issues.append(("info", "기존 결과 참조 등록(legacy) — 표준 기록 형식 아님, 확인 불가 값은 null"))
        return issues
    d = Path(r["dir"])
    if not (d / "config_resolved.yaml").exists():
        issues.append(("error", "config_resolved.yaml 없음"))
    if st == "completed":
        if not m.get("end_time"):
            issues.append(("error", "completed 인데 end_time 없음"))
        if m.get("kind") == "train" and not list((d / "checkpoints").glob("infer_*.pt")):
            issues.append(("error", "completed 학습인데 추론용 checkpoint 없음"))
        if m.get("kind") == "train" and not m.get("best_checkpoint"):
            issues.append(("warn", "best_checkpoint (validation 기준 선택) 기록 없음"))
    if st in ("failed", "interrupted"):
        issues.append(("warn", f"상태 {st}: {m.get('error')}"))
    if r["status_source"].startswith("inferred"):
        issues.append(("warn", f"상태 추정: {r['status_source']}"))
    for tmp in d.rglob(".*.tmp"):
        issues.append(("warn", f"임시 파일 잔존(쓰기 중이거나 중단): {tmp.relative_to(d).as_posix()}"))
    mi = r.get("metrics_info") or {}
    if m.get("kind") == "train":
        if mi.get("missing"):
            issues.append(("error" if st == "completed" else "warn", "train_metrics.csv 없음"))
        else:
            if mi.get("nonfinite"):
                issues.append(("error", f"train_metrics 비유한값 {mi['nonfinite']}개"))
            if mi.get("dedup_dropped"):
                issues.append(("info", f"resume 로 중복된 grad_step {mi['dedup_dropped']}행 — 최신 segment 값만 집계"))
            if mi.get("partial_lines"):
                issues.append(("warn", f"불완전 줄 {mi['partial_lines']}개 제외"))
    if m.get("dropped_metric_keys"):
        issues.append(("warn", f"train_metrics.csv 헤더에 없어 기록되지 않은 지표: {m['dropped_metric_keys']} (val rollout 은 evals/ 원본에서 재구성)"))
    for a in m.get("anomalies", []) or []:
        issues.append(("error", f"학습 중 이상: {a}"))
    if (len(m.get("segments") or []) > 1):
        segs = m["segments"]
        issues.append(("info", "segments: " + ", ".join(f"#{s['segment']} {s['status']}" + (f" (resume from step {s['resumed_from']['grad_step']})" if s.get("resumed_from") else "") for s in segs)))
    for e in r.get("evals", []):
        for msg in e["issues"]:
            issues.append(("warn", f"[{e['eval_dir'].name}] {msg}"))
        if e.get("config") and e["config"].get("status") != "completed":
            issues.append(("warn", f"[{e['eval_dir'].name}] 평가 status={e['config'].get('status')} — 집계 제외"))
    if st == "completed" and m.get("kind") == "train" and not any(e.get("config", {}).get("eval_purpose") == "final_test" and e["complete"] for e in r.get("evals", [])):
        issues.append(("info", "final_test 평가 없음"))
    g = (m.get("segments") or [{}])[-1].get("git") or {}
    if not g.get("commit"):
        issues.append(("info", f"git commit 없음 ({g.get('note')}) — code_fingerprint 로만 코드 상태 식별, commit 재현 불가"))
    elif g.get("dirty"):
        issues.append(("warn", "미커밋 변경 상태에서 실행 — commit hash 만으로 재현 불가"))
    return issues
