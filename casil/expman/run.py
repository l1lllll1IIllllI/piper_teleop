"""실행(run) 기록기. 학습/평가 스크립트가 사용한다.

runs/<experiment_id>/<run_id>/
  config_resolved.yaml   기본값+override 반영된 실제 설정
  manifest.json          기준 정보 (상태, 시간, seed, 경로, 코드·데이터 버전, segment 이력)
  heartbeat.json         주기적 갱신 (집계기가 실행 중/중단 추정에 사용)
  train_metrics.csv      segment 열 포함 (resume 시 중복 step 은 집계기가 최신 segment 로 정리)
  tb/                    TensorBoard
  checkpoints/           infer_*.pt (추론용) / resume_*.pt (재개용), 원자적 저장
  evals/<eval_id>/       eval_config.json, eval_episodes.csv, summary.json
  videos/
  notes.md               사람이 작성 (자동 생성은 파일이 없을 때 템플릿만)

모든 파일 쓰기는 임시파일 → os.replace 로 원자적으로 수행한다. 이 모듈은 EXPERIMENTS.csv 를 쓰지 않는다.
"""
from __future__ import annotations
import csv, json, math, os, time, traceback, uuid
from datetime import datetime, timezone
from pathlib import Path

import yaml

from .schema import SCHEMA_VERSION, TRAIN_METRIC_BASE, DEFINITIONS
from .provenance import REPO_ROOT, code_fingerprint, git_info, env_info, rel

RUNS_DIR = REPO_ROOT / "runs"


def now_iso():
    return datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds")


def atomic_write_text(path: Path, text: str):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    with open(tmp, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


def atomic_write_json(path, obj):
    atomic_write_text(path, json.dumps(obj, indent=2, ensure_ascii=False, default=_json_default))


def _json_default(o):
    try:
        import numpy as np
        if isinstance(o, np.generic):
            return o.item()
        if isinstance(o, np.ndarray):
            return o.tolist()
    except Exception:
        pass
    if isinstance(o, Path):
        return o.as_posix()
    return str(o)


def notes_template(experiment_id, run_id=None):
    head = f"# notes — {experiment_id}" + (f" / {run_id}" if run_id else "")
    return f"""{head}

> 사람이 작성하는 연구 해석. 자동 갱신 도구는 이 파일이 이미 있으면 덮어쓰지 않는다.
> 원인 해석은 **가설**로 표시한다.

## 질문
(무엇을 검증하려 했는가?)

## 변경
(비교 대상과 무엇이 다른가?)

## 관측
(어떤 로그와 영상에서 무엇이 확인됐는가? 경로를 적는다.)

## 해석과 한계
(가설: ... / 아직 확인하지 못한 것: ...)

## 다음 실험
(어떤 비교가 필요하며, 왜 필요한가?)
"""


class RunContext:
    def __init__(self, experiment_id: str, cfg: dict, seed: int, kind: str = "train",
                 resume_dir: str | None = None, runs_dir: Path = RUNS_DIR, heartbeat_every_s: float = 30.0,
                 metric_columns: list | None = None):
        """metric_columns: train_metrics.csv 열을 미리 선언 (첫 행에 없는 지표가 버려지지 않게)."""
        self.experiment_id = experiment_id
        self._declared_cols = list(TRAIN_METRIC_BASE) + [c for c in (metric_columns or []) if c not in TRAIN_METRIC_BASE]
        self.kind = kind
        self.seed = seed
        self.heartbeat_every_s = heartbeat_every_s
        self._last_hb = 0.0
        self._t0 = time.time()
        if resume_dir:
            self.dir = Path(resume_dir)
            self.manifest = json.loads((self.dir / "manifest.json").read_text(encoding="utf-8"))
            self.run_id = self.manifest["run_id"]
            self.segment = len(self.manifest.get("segments", [])) + 1
            old_cfg = yaml.safe_load((self.dir / "config_resolved.yaml").read_text(encoding="utf-8"))
            diff = {k: (old_cfg.get(k), cfg.get(k)) for k in set(old_cfg) | set(cfg) if old_cfg.get(k) != cfg.get(k)}
            self.manifest["resume_config_diffs"] = self.manifest.get("resume_config_diffs", []) + [dict(segment=self.segment, diff=diff)]
            self.manifest["counters"]["train_wall_s_base"] = self.manifest["counters"].get("train_wall_s", 0.0)
        else:
            ts = datetime.now().strftime("%Y%m%d-%H%M%S")
            self.run_id = f"{experiment_id}_s{seed}_{ts}_{uuid.uuid4().hex[:4]}"
            self.dir = Path(runs_dir) / experiment_id / self.run_id
            self.dir.mkdir(parents=True, exist_ok=False)
            self.segment = 1
            atomic_write_text(self.dir / "config_resolved.yaml", yaml.safe_dump(cfg, sort_keys=False, allow_unicode=True))
            self.manifest = dict(
                schema_version=SCHEMA_VERSION, kind=kind, experiment_id=experiment_id, run_id=self.run_id,
                train_seed=seed, axes=cfg.get("axes", {}), obs_spec=cfg.get("obs"), status="running", created=now_iso(),
                start_time=now_iso(), end_time=None, error=None, segments=[],
                paths=dict(config="config_resolved.yaml", train_metrics="train_metrics.csv", tb="tb",
                           checkpoints="checkpoints", evals="evals", videos="videos"),
                data=cfg.get("data_manifest"), definitions_version=DEFINITIONS["version"],
                counters=dict(grad_steps=0, env_interactions=0, train_wall_s=0.0),
                best_checkpoint=None, checkpoint_selection_rule=cfg.get("checkpoint_selection_rule"),
                synthetic=bool(cfg.get("synthetic", False)),
            )
        for sub in ("checkpoints", "evals", "videos", "tb"):
            (self.dir / sub).mkdir(exist_ok=True)
        g = git_info()
        self.manifest["segments"].append(dict(
            segment=self.segment, start=now_iso(), end=None, pid=os.getpid(), status="running",
            resumed_from=None, git=g, code_fingerprint=code_fingerprint(), env=env_info(),
        ))
        self.manifest["status"] = "running"
        self.manifest["reproducible_from_commit"] = bool(g.get("commit")) and g.get("dirty") is False
        self._metrics_path = self.dir / "train_metrics.csv"
        self._metric_cols = None
        if not (self.dir / "notes.md").exists():
            atomic_write_text(self.dir / "notes.md", notes_template(experiment_id, self.run_id))
        self.save_manifest()
        self.heartbeat(force=True)

    # ---------------------------------------------------------------- manifest/heartbeat
    def save_manifest(self):
        atomic_write_json(self.dir / "manifest.json", self.manifest)

    def heartbeat(self, step=None, force=False):
        t = time.time()
        if force or t - self._last_hb >= self.heartbeat_every_s:
            atomic_write_json(self.dir / "heartbeat.json", dict(pid=os.getpid(), time=now_iso(), unix=t, step=step, segment=self.segment))
            self._last_hb = t

    def set_resumed_from(self, ckpt_rel: str, step: int):
        self.manifest["segments"][-1]["resumed_from"] = dict(checkpoint=ckpt_rel, grad_step=step)
        self.save_manifest()

    def update_counters(self, **kw):
        self.manifest["counters"].update(kw)

    # ---------------------------------------------------------------- 학습 지표
    def log_metrics(self, row: dict):
        row = {**{k: None for k in TRAIN_METRIC_BASE}, **row, "segment": self.segment,
               "wall_s": round(self.manifest["counters"].get("train_wall_s_base", 0.0) + time.time() - self._t0, 3)}
        for k, v in row.items():
            if isinstance(v, float) and not math.isfinite(v):
                self.manifest.setdefault("anomalies", []).append(dict(time=now_iso(), type="nonfinite_metric", key=k, step=row.get("grad_step")))
        new_file = not self._metrics_path.exists()
        if self._metric_cols is None:
            if not new_file:
                with open(self._metrics_path, encoding="utf-8") as f:
                    self._metric_cols = next(csv.reader(f), None)
            if not self._metric_cols:
                self._metric_cols = self._declared_cols + [k for k in row if k not in self._declared_cols]
                new_file = True
        extra = [k for k in row if k not in self._metric_cols]
        if extra:  # 새 열은 별도 기록 (기존 CSV 헤더를 재작성하지 않음)
            self.manifest["dropped_metric_keys"] = sorted(set(self.manifest.get("dropped_metric_keys", [])) | set(extra))
        with open(self._metrics_path, "a", encoding="utf-8", newline="") as f:
            w = csv.DictWriter(f, fieldnames=self._metric_cols, extrasaction="ignore")
            if new_file:
                w.writeheader()
            w.writerow({k: ("" if row.get(k) is None else row.get(k)) for k in self._metric_cols})

    def anomaly(self, type_, **kw):
        self.manifest.setdefault("anomalies", []).append(dict(time=now_iso(), type=type_, **kw))
        self.save_manifest()

    # ---------------------------------------------------------------- 종료
    def finish(self, status="completed", error=None):
        seg = self.manifest["segments"][-1]
        seg["end"], seg["status"] = now_iso(), status
        self.manifest["status"] = status
        self.manifest["end_time"] = now_iso()
        self.manifest["error"] = error
        self.save_manifest()
        self.heartbeat(force=True)

    def __enter__(self):
        return self

    def __exit__(self, et, ev, tb):
        if et is None:
            if self.manifest["status"] == "running":
                self.finish("completed")
        elif et is KeyboardInterrupt:
            self.finish("interrupted", error="KeyboardInterrupt")
        else:
            self.finish("failed", error="".join(traceback.format_exception_only(et, ev)).strip()[:2000])
        return False

    def relpath(self, p):
        return rel(p)
