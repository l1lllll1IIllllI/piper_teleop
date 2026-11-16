"""run 탐색·상태 추정·집계·EXPERIMENTS.csv 재생성. 원본 파일은 읽기만 한다.

- 기준 정보: runs/**/manifest.json  (+ registry/legacy/*.json: 기존 결과를 옮기지 않고 참조하는 외부 manifest)
- EXPERIMENTS.csv 는 lock 파일 + 원자적 교체로 집계기만 쓴다 (학습 프로세스는 쓰지 않는다)
- 평가 지표는 summary.json 이 아니라 eval_episodes.csv 에서 재계산하고, summary.json 과의 불일치를 경고로 남긴다
"""
from __future__ import annotations
import csv, json, math, os, time
from collections import defaultdict
from pathlib import Path

import numpy as np
import yaml

from .schema import EXPERIMENTS_COLUMNS, SCHEMA_VERSION
from .provenance import REPO_ROOT, rel
from .run import atomic_write_text, atomic_write_json, now_iso

STALE_HEARTBEAT_S = 15 * 60


# ------------------------------------------------------------------ 읽기 헬퍼 (부분 기록 파일에 안전)
def read_json(p):
    try:
        return json.loads(Path(p).read_text(encoding="utf-8"))
    except FileNotFoundError:
        return None
    except json.JSONDecodeError as e:
        return {"__error__": f"JSON decode error: {e}"}


def read_csv_rows(p):
    """마지막 줄이 쓰는 중이어서 열 수가 다르면 그 줄은 버리고 경고 수를 반환."""
    p = Path(p)
    if not p.exists():
        return None, 0
    with open(p, encoding="utf-8", newline="") as f:
        r = csv.reader(f)
        header = next(r, None)
        if header is None:
            return [], 0
        rows, bad = [], 0
        for line in r:
            if len(line) != len(header):
                bad += 1
                continue
            rows.append(dict(zip(header, line)))
    return rows, bad


def num(v):
    if v is None or v == "":
        return None
    try:
        x = float(v)
    except ValueError:
        return None
    return x


def _registry_doc(root=REPO_ROOT):
    p = Path(root) / "experiments" / "registry.yaml"
    return (yaml.safe_load(p.read_text(encoding="utf-8")) or {}) if p.exists() else {}


def load_registry(root=REPO_ROOT):
    return _registry_doc(root).get("experiments", {}) or {}


def load_groups(root=REPO_ROOT):
    return _registry_doc(root).get("groups", {}) or {}


def groups_of(reg_entry):
    g = (reg_entry or {}).get("comparison_group")
    return [] if g is None else ([g] if isinstance(g, str) else list(g))


# ------------------------------------------------------------------ 탐색
def discover(runs_dir: Path, legacy_dir: Path | None):
    out = []
    for mp in sorted(Path(runs_dir).glob("*/*/manifest.json")):
        m = read_json(mp)
        out.append(dict(dir=mp.parent, manifest=m, legacy=False))
    if legacy_dir and Path(legacy_dir).exists():
        for mp in sorted(Path(legacy_dir).glob("*.json")):
            m = read_json(mp)
            out.append(dict(dir=(REPO_ROOT / m["paths"]["root"]) if m and "paths" in m else None, manifest=m, legacy=True, manifest_path=mp))
    return out


def infer_status(r):
    m = r["manifest"]
    if m is None or "__error__" in m:
        return "unknown", "manifest_unreadable"
    st = m.get("status", "unknown")
    if st == "running" and not r["legacy"]:
        hb = read_json(r["dir"] / "heartbeat.json") or {}
        age = time.time() - float(hb.get("unix", 0))
        if age > STALE_HEARTBEAT_S:
            return "interrupted", f"inferred:stale_heartbeat({int(age)}s)"
        return "running", "manifest+heartbeat"
    return st, "manifest" if not r["legacy"] else "legacy_registration"


def train_metrics(run_dir: Path):
    rows, bad = read_csv_rows(run_dir / "train_metrics.csv")
    if rows is None:
        return None, dict(missing=True)
    by_step = {}
    dup = 0
    for row in rows:
        s = num(row.get("grad_step"))
        if s is None:
            continue
        seg = num(row.get("segment")) or 0
        if s in by_step:
            dup += 1
            if seg < by_step[s][0]:
                continue
        by_step[s] = (seg, row)
    clean = [v[1] for k, v in sorted(by_step.items())]
    nonfinite = sum(1 for row in clean for k, v in row.items() if v in ("nan", "inf", "-inf", "NaN"))
    return clean, dict(missing=False, rows=len(rows), dedup_dropped=dup, partial_lines=bad, nonfinite=nonfinite)


def recompute_eval(ev_dir: Path):
    cfg = read_json(ev_dir / "eval_config.json")
    rows, bad = read_csv_rows(ev_dir / "eval_episodes.csv")
    issues = []
    if cfg is None:
        issues.append("eval_config.json 없음")
    if rows is None:
        issues.append("eval_episodes.csv 없음" + (" (.tmp 존재: 진행 중이거나 중단)" if (ev_dir / ".eval_episodes.csv.tmp").exists() else ""))
        return dict(eval_dir=ev_dir, config=cfg, rows=[], issues=issues, complete=False)
    n_exp = (cfg or {}).get("n_episodes")
    complete = bool(cfg) and cfg.get("status") == "completed" and n_exp == len(rows)
    if n_exp is not None and n_exp != len(rows):
        issues.append(f"에피소드 수 불일치: config {n_exp} vs csv {len(rows)}")
    if bad:
        issues.append(f"열 수가 맞지 않는 줄 {bad}개 제외")
    sm = read_json(ev_dir / "summary.json")
    rec = summarize_episodes(rows)
    if sm and rows:
        for k in ("success_rate", "safe_success_rate"):
            if sm.get(k) is not None and abs(sm[k] - rec[k]) > 1e-9:
                issues.append(f"summary.json {k}={sm[k]} 와 재계산 {rec[k]} 불일치")
    for row in rows:
        vp = row.get("video_path")
        if vp and not (REPO_ROOT / vp).exists():
            issues.append(f"영상 없음: {vp}")
    return dict(eval_dir=ev_dir, config=cfg, rows=rows, summary=rec, issues=issues, complete=complete)


def summarize_episodes(rows):
    def arr(k):
        return np.array([x for x in (num(r.get(k)) for r in rows) if x is not None], dtype=float)
    n = len(rows)
    s, ss = arr("success"), arr("safe_success")
    out = dict(n_episodes=n,
               success_rate=float(s.mean()) if len(s) else None,
               safe_success_rate=float(ss.mean()) if len(ss) else None,
               success_k=int(s.sum()) if len(s) else None, safe_success_k=int(ss.sum()) if len(ss) else None)
    for k in ("peak_contact_force_N", "peak_wrist_force_N", "viol_steps", "progress_frac", "episode_sim_time_s",
              "stall_duration_s", "policy_time_ms_mean", "final_xy_err_m"):
        a = arr(k)
        out[f"{k}_mean"] = float(a.mean()) if len(a) else None
        out[f"{k}_p90"] = float(np.quantile(a, 0.9)) if len(a) else None
        out[f"{k}_n"] = int(len(a))
    succ_t = [num(r.get("steps_to_success")) for r in rows if r.get("success") == "1"]
    succ_t = [x for x in succ_t if x is not None]
    out["steps_to_success_mean"] = float(np.mean(succ_t)) if succ_t else None
    cats = defaultdict(int)
    for r in rows:
        cats[r.get("failure_category") or "unknown"] += 1
    out["failure_categories"] = dict(cats)
    flags = defaultdict(int)
    for r in rows:
        for f in (r.get("event_flags") or "").split(";"):
            if f:
                flags[f] += 1
    out["event_flags"] = dict(flags)
    hn = arr("cbf_h_norm_min")
    out["cbf_h_norm_min_p10"] = float(np.quantile(hn, 0.1)) if len(hn) else None
    out["cbf_h_negative_rate"] = float(np.mean(hn < 0)) if len(hn) else None
    out["any_violation_rate"] =float(np.mean([1.0 if (num(r.get("viol_steps")) or 0) > 0 else 0.0 for r in rows])) if rows else None
    for k in ("recovery_attempts", "intervention_rate", "opt_failures", "controller_time_ms_mean", "action_correction_mean",
              "cbf_active_rate", "ctrl_model_err_mean"):
        a = arr(k)
        out[f"{k}_mean"] = float(a.mean()) if len(a) else None   # None = 미계측/적용 불가
    return out


# ------------------------------------------------------------------ 통계
def wilson(k, n, z=1.96):
    if not n:
        return (None, None)
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (max(0.0, c - h), min(1.0, c + h))


def seed_aggregate(values):
    """학습 seed 별 값(각 seed 당 1개) → 평균, 표본표준편차, t 95% CI. n<2 이면 CI 없음."""
    v = np.array([x for x in values if x is not None], dtype=float)
    n = len(v)
    if n == 0:
        return dict(n_seeds=0, mean=None, sd=None, ci95=None, ci_method=None)
    if n == 1:
        return dict(n_seeds=1, mean=float(v[0]), sd=None, ci95=None, ci_method="n/a (학습 seed 1개 — 재현성 미확인)")
    from scipy import stats
    sd = float(v.std(ddof=1))
    h = float(stats.t.ppf(0.975, n - 1) * sd / math.sqrt(n))
    return dict(n_seeds=n, mean=float(v.mean()), sd=sd, ci95=[float(v.mean() - h), float(v.mean() + h)],
                ci_method=f"Student t, df={n - 1}, 학습 seed 단위")


def paired_diff(eps_a, eps_b, key="safe_success", n_boot=2000, seed=0, binarize=False):
    """같은 init_id 로 짝지은 비교. 각 init 에서 seed 평균 후 차이 (B - A). CI: init 단위 bootstrap (평가 조건 변동만 반영).
    binarize=True 이면 값>0 을 1 로 (예: viol_steps → 위반 발생 여부)."""
    def per_init(eps):
        d = defaultdict(list)
        for r in eps:
            v = num(r.get(key))
            if v is not None and binarize:
                v = float(v > 0)
            if v is not None:
                d[r["init_id"]].append(v)
        return {k: float(np.mean(v)) for k, v in d.items()}
    a, b = per_init(eps_a), per_init(eps_b)
    common = sorted(set(a) & set(b))
    if not common:
        return None
    diff = np.array([b[k] - a[k] for k in common])
    rng = np.random.default_rng(seed)
    boots = [diff[rng.integers(0, len(diff), len(diff))].mean() for _ in range(n_boot)]
    return dict(n_inits=len(common), mean_diff=float(diff.mean()), ci95=[float(np.quantile(boots, 0.025)), float(np.quantile(boots, 0.975))],
                ci_method="init_id 단위 bootstrap 2000회 (학습 seed 변동은 각 init 평균에 흡수 — seed 수 별도 표기)")


# ------------------------------------------------------------------ 집계 본체
def collect(runs_dir=None, legacy_dir=None, include_synthetic=False):
    runs_dir = Path(runs_dir or REPO_ROOT / "runs")
    legacy_dir = Path(legacy_dir) if legacy_dir else REPO_ROOT / "registry" / "legacy"
    reg = load_registry()
    runs = []
    for r in discover(runs_dir, legacy_dir):
        m = r["manifest"] or {}
        if m.get("synthetic") and not include_synthetic:
            continue
        st, src = infer_status(r)
        r.update(status=st, status_source=src, registry=reg.get(m.get("experiment_id"), {}))
        r["metrics"], r["metrics_info"] = (train_metrics(r["dir"]) if (r["dir"] and not r["legacy"]) else (None, dict(missing=True)))
        r["evals"] = []
        if r["dir"] and (Path(r["dir"]) / "evals").exists():
            for ev in sorted((Path(r["dir"]) / "evals").iterdir()):
                if ev.is_dir():
                    r["evals"].append(recompute_eval(ev))
        runs.append(r)
    return runs, reg


def experiments_rows(runs):
    rows = []
    for r in runs:
        m = r["manifest"] or {}
        ax = m.get("axes", {}) or {}
        segs = m.get("segments", []) or []
        g = (segs[-1].get("git") if segs else None) or {}
        pf, cf = ax.get("policy_force_input"), ax.get("controller_force_input")
        sys_access = system_force_access(pf, cf)
        rows.append(dict(
            experiment_id=m.get("experiment_id"), alias=r["registry"].get("alias"), run_id=m.get("run_id"),
            question=r["registry"].get("question"), comparison_group=";".join(groups_of(r["registry"])) or None,
            task=ax.get("task"), simulator=ax.get("simulator"), env_version=ax.get("env_version"), dataset_id=ax.get("dataset_id"),
            policy_arch=ax.get("policy_arch"), algorithm=ax.get("algorithm"), policy_force_input=pf, controller_force_input=cf,
            system_force_access=sys_access, cbf=ax.get("cbf"), clf=ax.get("clf"), recovery=ax.get("recovery"),
            train_seed=m.get("train_seed"), status=r["status"], status_source=r["status_source"],
            start_time=m.get("start_time"), end_time=m.get("end_time"), resume_segments=len(segs) if segs else None,
            grad_steps=(m.get("counters") or {}).get("grad_steps"), env_interactions=(m.get("counters") or {}).get("env_interactions"),
            train_wall_s=(m.get("counters") or {}).get("train_wall_s"),
            config_path=rel(Path(r["dir"]) / "config_resolved.yaml") if r["dir"] and (Path(r["dir"]) / "config_resolved.yaml").exists() else None,
            log_dir=rel(r["dir"]) if r["dir"] else None,
            checkpoint_dir=rel(Path(r["dir"]) / "checkpoints") if r["dir"] and (Path(r["dir"]) / "checkpoints").exists() else None,
            eval_ids=";".join(e["config"]["eval_id"] for e in r["evals"] if e.get("config")) or None,
            video_dir=rel(Path(r["dir"]) / "videos") if r["dir"] and any((Path(r["dir"]) / "videos").glob("*.mp4")) else None,
            git_commit=g.get("commit"), git_dirty=g.get("dirty"), code_fingerprint=segs[-1].get("code_fingerprint") if segs else None,
            reproducible_from_commit=m.get("reproducible_from_commit"), error=m.get("error"), kind=m.get("kind"),
            schema_version=m.get("schema_version"), synthetic=m.get("synthetic", False),
        ))
    return rows


def system_force_access(pf, cf):
    """시스템 전체 힘 정보 접근: 정책·제어기 중 가장 강한 접근을 표기 (정책이 none 이어도 제어기가 oracle 이면 sensorless 아님)."""
    order = ["none", "geometric_only", "proprio_impedance_model", "estimated_ft", "measured_ft", "privileged_oracle"]
    vals = [v for v in (pf, cf) if v in order]
    if not vals:
        return None
    top = max(vals, key=order.index)
    return "sensorless" if top in ("none", "geometric_only", "proprio_impedance_model") else top


def _csv_text(rows, cols):
    import io
    buf = io.StringIO()
    w = csv.DictWriter(buf, fieldnames=cols, lineterminator="\n")
    w.writeheader()
    for r in rows:
        w.writerow({k: ("" if r.get(k) is None else r.get(k)) for k in cols})
    return buf.getvalue()


class FileLock:
    def __init__(self, path, timeout=60):
        self.path, self.timeout = Path(path), timeout

    def __enter__(self):
        t0 = time.time()
        while True:
            try:
                self.fd = os.open(self.path, os.O_CREAT | os.O_EXCL | os.O_WRONLY)
                os.write(self.fd, f"{os.getpid()} {now_iso()}".encode())
                return self
            except FileExistsError:
                if time.time() - os.path.getmtime(self.path) > 600:   # 10분 넘은 lock 은 고아로 간주
                    os.unlink(self.path)
                    continue
                if time.time() - t0 > self.timeout:
                    raise TimeoutError(f"lock 대기 시간 초과: {self.path}")
                time.sleep(0.5)

    def __exit__(self, *a):
        os.close(self.fd)
        os.unlink(self.path)


def write_experiments_csv(rows, out_path=None):
    out_path = Path(out_path or REPO_ROOT / "EXPERIMENTS.csv")
    rows = sorted(rows, key=lambda r: (str(r["experiment_id"]), str(r["run_id"])))
    with FileLock(out_path.with_suffix(".csv.lock")):
        atomic_write_text(out_path, _csv_text(rows, EXPERIMENTS_COLUMNS))
    return out_path
