"""정적 HTML 보고서·그래프(PNG+SVG)·미팅 요약 생성. 학습 코드와 독립 — 원본 로그만 읽는다."""
from __future__ import annotations
import hashlib, html, json
from collections import defaultdict
from pathlib import Path

import numpy as np

from .aggregate import collect, experiments_rows, write_experiments_csv, seed_aggregate, wilson, paired_diff, num, summarize_episodes, load_groups, groups_of
from .validate import validate_run
from .schema import DEFINITIONS, NOT_YET_INSTRUMENTED, SCHEMA_VERSION
from .provenance import REPO_ROOT, rel
from .run import atomic_write_text, atomic_write_json, now_iso, notes_template

PALETTE = ["#1f77b4", "#d62728", "#2ca02c", "#9467bd", "#ff7f0e", "#8c564b", "#e377c2", "#17becf", "#7f7f7f", "#bcbd22",
           "#393b79", "#ad494a", "#637939", "#8c6d31", "#7b4173", "#3182bd", "#e6550d", "#31a354", "#756bb1", "#636363"]


def color_map(exp_ids):
    return {e: PALETTE[i % len(PALETTE)] for i, e in enumerate(sorted(exp_ids))}


def _final_eval(r):
    """run 당 final_test 평가 1개 (완료된 것 중 최신). test 결과로 checkpoint 를 고르지 않는다 — manifest.best_checkpoint 로 이미 정해짐."""
    evs = [e for e in r["evals"] if e.get("config") and e["config"].get("eval_purpose") == "final_test" and e["complete"]]
    return evs[-1] if evs else None


def _comparability_key(ev, r):
    c = ev["config"]
    env_hash = hashlib.sha256(json.dumps(c.get("env_config"), sort_keys=True).encode()).hexdigest()[:8]
    ax = (r["manifest"] or {}).get("axes", {})
    return dict(task=ax.get("task"), env_version=ax.get("env_version"), split=c.get("split"), n_episodes=c.get("n_episodes"),
                perturbation=c.get("perturbation"), env_config=env_hash, definitions=(c.get("definitions") or {}).get("version"),
                time_budget_steps=(c.get("env_config") or {}).get("max_steps"), dataset_id=ax.get("dataset_id"))


def build(out_dir=None, runs_dir=None, legacy_dir=None, include_synthetic=False, experiments_csv=None):
    out_dir = Path(out_dir or REPO_ROOT / "reports")
    figs = out_dir / "figs"
    figs.mkdir(parents=True, exist_ok=True)
    runs, reg = collect(runs_dir, legacy_dir, include_synthetic)
    exp_rows = experiments_rows(runs)
    csv_path = write_experiments_csv(exp_rows, experiments_csv)
    validation = {r["manifest"].get("run_id") if r["manifest"] else str(r["dir"]): validate_run(r) for r in runs}

    # ---------------- 결과 집계 (exclude_from_results 제외)
    result_runs = [r for r in runs if not (r["registry"] or {}).get("exclude_from_results") and not r["legacy"]]
    per_run = []
    for r in result_runs:
        ev = _final_eval(r)
        if ev is None:
            continue
        s = ev["summary"]
        m = r["manifest"]
        per_run.append(dict(experiment_id=m["experiment_id"], run_id=m["run_id"], seed=m.get("train_seed"), eval_id=ev["config"]["eval_id"],
                            checkpoint=ev["config"].get("checkpoint_id"), checkpoint_step=ev["config"].get("checkpoint_step"),
                            selection=(m.get("best_checkpoint") or {}).get("selected_by"), n=s["n_episodes"], **{k: s[k] for k in s},
                            wilson_succ=wilson(s["success_k"], s["n_episodes"]), wilson_safe=wilson(s["safe_success_k"], s["n_episodes"]),
                            groups=groups_of(r["registry"]), key=_comparability_key(ev, r), rows=ev["rows"],
                            controller=(ev["config"] or {}).get("controller"), parent_run=(ev["config"] or {}).get("parent_run"),
                            grad_steps=(m.get("counters") or {}).get("grad_steps"), env_interactions=(m.get("counters") or {}).get("env_interactions"),
                            policy_force_input=m["axes"].get("policy_force_input"), controller_force_input=m["axes"].get("controller_force_input"),
                            kind=m.get("kind")))
    by_exp = defaultdict(list)
    for pr in per_run:
        by_exp[pr["experiment_id"]].append(pr)
    exp_ids = sorted(set(list(by_exp) + [r["manifest"]["experiment_id"] for r in result_runs if r["manifest"]]))
    cmap = color_map(exp_ids)
    exp_table = []
    for e in sorted(by_exp):
        prs = by_exp[e]
        is_ref = all(p["kind"] == "reference_eval" for p in prs)
        row = dict(experiment_id=e, alias=reg.get(e, {}).get("alias"), group=";".join(groups_of(reg.get(e))),
                   n_seeds=len(prs), n_eps_per_seed=sorted({p["n"] for p in prs}), reference=is_ref,
                   policy_force_input=prs[0]["policy_force_input"], controller_force_input=prs[0]["controller_force_input"],
                   controller=prs[0]["controller"], caution=reg.get(e, {}).get("caution"))
        for k in ("success_rate", "safe_success_rate", "peak_contact_force_N_mean", "peak_contact_force_N_p90", "any_violation_rate",
                  "progress_frac_mean", "steps_to_success_mean", "stall_duration_s_mean", "policy_time_ms_mean_mean", "final_xy_err_m_mean",
                  "intervention_rate_mean", "action_correction_mean_mean", "opt_failures_mean", "controller_time_ms_mean_mean"):
            row[k] = seed_aggregate([p.get(k) for p in prs])
        exp_table.append(row)

    # ---------------- 비교 그룹: 조건 차이 · paired
    groups = defaultdict(list)
    for pr in per_run:
        for g in pr["groups"]:
            groups[g].append(pr)
    gcfg = load_groups()
    group_info = {}
    for gname, prs in groups.items():
        diffs = {}
        for k in prs[0]["key"]:
            vals = sorted({str(p["key"][k]) for p in prs})
            if len(vals) > 1:
                diffs[k] = vals
        budgets = sorted({(p["experiment_id"], p["grad_steps"], p["env_interactions"]) for p in prs}, key=str)
        exps = sorted({p["experiment_id"] for p in prs})
        gc = gcfg.get(gname, {}) or {}
        if gc.get("pairs"):
            pairs = [tuple(p) for p in gc["pairs"] if p[0] in exps and p[1] in exps]
            base = None
        else:
            base = gc.get("baseline") if gc.get("baseline") in exps else next((e for e in exps if not all(p["kind"] == "reference_eval" for p in by_exp[e])), None)
            pairs = [(base, e) for e in exps if base and e != base]
        paired = {}
        for a_, b_ in pairs:
            eps_a = [row for p in by_exp[a_] for row in p["rows"]]
            eps_b = [row for p in by_exp[b_] for row in p["rows"]]
            paired[f"{b_} − {a_}"] = dict(vs=a_, exp=b_, safe_success=paired_diff(eps_a, eps_b, "safe_success"), success=paired_diff(eps_a, eps_b, "success"),
                                          any_violation=paired_diff(eps_a, eps_b, "viol_steps", binarize=True),
                                          n_seeds=(len(by_exp[a_]), len(by_exp[b_])))
        group_info[gname] = dict(experiments=exps, condition_differences=diffs, budgets=budgets, paired=paired, baseline=base)

    # ---------------- 그래프
    fig_paths = _figures(runs, result_runs, by_exp, per_run, cmap, figs, group_info)

    # ---------------- 노트 템플릿 (기존 파일은 건드리지 않음)
    notes_dir = REPO_ROOT / "experiments" / "notes"
    for g in group_info:
        p = notes_dir / f"{g}.md"
        if g and not p.exists():
            atomic_write_text(p, notes_template(g))

    data = dict(generated=now_iso(), schema=SCHEMA_VERSION, n_runs=len(runs), exp_rows=exp_rows, exp_table=exp_table, per_run=[{k: v for k, v in p.items() if k != "rows"} for p in per_run],
                groups=group_info, validation={k: v for k, v in validation.items()}, definitions=DEFINITIONS, not_instrumented=NOT_YET_INSTRUMENTED,
                figures=fig_paths, experiments_csv=rel(csv_path))
    atomic_write_json(out_dir / "report_data.json", data)
    atomic_write_text(out_dir / "index.html", _html(data, runs, cmap, out_dir))
    atomic_write_text(out_dir / "meeting_summary.md", _meeting(data, reg))
    return data


# ====================================================================== 그래프
def _figures(runs, result_runs, by_exp, per_run, cmap, figs, group_info=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 9, "axes.grid": True, "grid.alpha": 0.3})
    out = {}

    def save(fig, name):
        for ext in ("png", "svg"):
            fig.savefig(figs / f"{name}.{ext}", dpi=150, bbox_inches="tight")
        plt.close(fig)
        out[name] = f"figs/{name}.png"

    # 학습 곡선: gradient step 축 / wall-clock 축 분리
    tr = [r for r in result_runs if r.get("metrics")]
    if tr:
        for xkey, xlabel, name in (("grad_step", "gradient step", "train_loss_vs_gradstep"), ("wall_s", "wall-clock time [s] (process elapsed, incl. eval)", "train_loss_vs_wallclock")):
            fig, ax = plt.subplots(1, 2, figsize=(10, 3.4))
            for r in tr:
                e = r["manifest"]["experiment_id"]
                x = [num(m[xkey]) for m in r["metrics"]]
                for j, key in enumerate(("train_loss", "val_loss")):
                    pts = [(xi, num(m.get(key))) for xi, m in zip(x, r["metrics"]) if num(m.get(key)) is not None and xi is not None]
                    if pts:
                        ax[j].plot(*zip(*pts), color=cmap[e], alpha=0.6, lw=1, label=e)
            for j, t in enumerate(("train loss (MSE, normalized action)", "validation loss (val trajectories)")):
                ax[j].set_title(t); ax[j].set_xlabel(xlabel); ax[j].set_ylabel("MSE [-]"); ax[j].set_yscale("log")
                h, l = ax[j].get_legend_handles_labels(); d = dict(zip(l, h)); ax[j].legend(d.values(), d.keys(), fontsize=7)
            fig.suptitle("Training monitor — loss decrease is NOT task performance", fontsize=9)
            save(fig, name)
        fig, ax = plt.subplots(figsize=(5.5, 3.4))
        for r in tr:
            e = r["manifest"]["experiment_id"]
            # 원본: evals/*(eval_purpose=train_time_val)/eval_episodes.csv 에서 재계산 (train_metrics 열 누락과 무관)
            pts = sorted((num(ev["config"].get("checkpoint_step")), ev["summary"]["safe_success_rate"]) for ev in r["evals"]
                         if ev.get("config") and ev["config"].get("eval_purpose") == "train_time_val" and ev["complete"])
            if pts:
                ax.plot(*zip(*pts), "o-", color=cmap[e], alpha=0.7, ms=3, lw=1, label=e)
        ax.set_xlabel("gradient step"); ax.set_ylabel("safe success rate [-]"); ax.set_ylim(-0.03, 1.03)
        ax.set_title("Train-time validation rollouts (val split, 30 ep/point; one line per seed)")
        h, l = ax.get_legend_handles_labels(); d = dict(zip(l, h)); ax.legend(d.values(), d.keys(), fontsize=7)
        save(fig, "val_rollout_vs_gradstep")
    if per_run:
        exps = sorted(by_exp)
        # 성공 vs 안전 성공
        fig, ax = plt.subplots(figsize=(4.8, 4.2))
        for p in per_run:
            ax.scatter(p["success_rate"], p["safe_success_rate"], color=cmap[p["experiment_id"]], s=25, alpha=0.8)
        for e in exps:
            ax.scatter([], [], color=cmap[e], label=f"{e} (n_seeds={len(by_exp[e])})")
        ax.plot([0, 1], [0, 1], "k--", lw=0.6)
        ax.set_xlabel("success rate (test) [-]"); ax.set_ylabel("safe success rate (test) [-]"); ax.set_xlim(-0.02, 1.02); ax.set_ylim(-0.02, 1.02)
        ax.set_title("Per-seed final test: success vs safe success"); ax.legend(fontsize=7)
        save(fig, "success_vs_safe")
        # 힘 분포
        fig, ax = plt.subplots(figsize=(6, 3.4))
        data = [[num(r["peak_contact_force_N"]) for p in by_exp[e] for r in p["rows"]] for e in exps]
        bp = ax.boxplot(data, tick_labels=exps, showfliers=True, patch_artist=True)
        for patch, e in zip(bp["boxes"], exps):
            patch.set_facecolor(cmap[e]); patch.set_alpha(0.5)
        lim = num(per_run[0]["rows"][0]["force_limit_N"])
        ax.axhline(lim, color="k", ls="--", lw=0.8, label=f"force limit {lim:.0f} N")
        ax.set_ylabel("peak contact force per episode [N] (privileged)"); ax.set_title("Peak contact force distribution (all seeds pooled, test)")
        ax.legend(fontsize=7)
        save(fig, "peak_force_box")
        # 실패 유형
        cats = ["none", "search_stall", "insertion_jam", "never_contact"]
        fig, ax = plt.subplots(figsize=(6, 3.4))
        bottom = np.zeros(len(exps))
        for ci, c in enumerate(cats):
            vals = np.array([np.mean([r["failure_category"] == c for p in by_exp[e] for r in p["rows"]]) for e in exps])
            ax.bar(exps, vals, bottom=bottom, label="success" if c == "none" else c, color=["#9ecae1", "#fd8d3c", "#e6550d", "#756bb1"][ci])
            bottom += vals
        ax.set_ylabel("fraction of test episodes [-]"); ax.set_title("Outcome / failure category (pooled over seeds)"); ax.legend(fontsize=7)
        save(fig, "failure_categories")
        # 비용 (정책 / 보정 제어기 분리)
        fig, ax = plt.subplots(figsize=(max(5, 0.6 * len(exps)), 3))
        import warnings
        warnings.filterwarnings("ignore", message="Mean of empty slice")
        pv =[np.nanmean([p.get("policy_time_ms_mean_mean") if p.get("policy_time_ms_mean_mean") is not None else np.nan for p in by_exp[e]]) for e in exps]
        cv = [np.nanmean([p.get("controller_time_ms_mean_mean") if p.get("controller_time_ms_mean_mean") is not None else np.nan for p in by_exp[e]]) for e in exps]
        ax.bar(exps, pv, color=[cmap[e] for e in exps], label="policy")
        ax.bar(exps, np.nan_to_num(cv), bottom=pv, color="#555", label="controller (if any)")
        ax.set_ylabel("compute per control step [ms] (CPU)"); ax.set_title("Inference + controller cost"); ax.legend(fontsize=7)
        ax.tick_params(axis="x", rotation=45)
        save(fig, "inference_cost")
        # 그룹별 위반-성공 trade-off (seed 평균 ± sd)
        for g, gi in (group_info or {}).items():
            ge = [e for e in gi["experiments"] if e in by_exp]
            if len(ge) < 2:
                continue
            fig, axs = plt.subplots(1, 2, figsize=(10, 4))
            for e in ge:
                prs = by_exp[e]
                xv = np.array([p["any_violation_rate"] for p in prs])
                for ax, yk, yl in ((axs[0], "success_rate", "success rate"), (axs[1], "safe_success_rate", "safe success rate")):
                    yv = np.array([p[yk] for p in prs])
                    ax.errorbar(xv.mean(), yv.mean(), xerr=xv.std(ddof=1) if len(prs) > 1 else None, yerr=yv.std(ddof=1) if len(prs) > 1 else None,
                                fmt="o", color=cmap[e], capsize=3, label=f"{e} (n_seeds={len(prs)})")
                    ax.scatter(xv, yv, color=cmap[e], s=8, alpha=0.4)
                    ax.annotate(e, (xv.mean(), yv.mean()), fontsize=7, xytext=(4, 4), textcoords="offset points")
                    ax.set_xlabel("violation episode rate [-]"); ax.set_ylabel(f"{yl} (test) [-]")
            axs[0].legend(fontsize=6)
            fig.suptitle(f"{g}: violation vs task success (dot = seed, marker = mean ± sd over seeds)\n"
                         "violation = ≥1 policy step with privileged contact-force peak > 30 N (1 kHz)", fontsize=9)
            save(fig, f"tradeoff_{g}")
    return out


# ====================================================================== HTML
def _fmt(x, nd=3):
    if x is None:
        return '<span class="na">null</span>'
    if isinstance(x, float):
        return f"{x:.{nd}f}"
    return html.escape(str(x))


def _agg(a, nd=3):
    if a is None or a["mean"] is None:
        return '<span class="na">null</span>'
    s = f"{a['mean']:.{nd}f}"
    if a["sd"] is not None:
        s += f" ± {a['sd']:.{nd}f}"
    if a["ci95"]:
        s += f"<br><small>CI95 [{a['ci95'][0]:.{nd}f}, {a['ci95'][1]:.{nd}f}]</small>"
    elif a["n_seeds"] == 1:
        s += "<br><small>단일 seed</small>"
    return s


def _html(d, runs, cmap, out_dir):
    E = html.escape
    st_counts = defaultdict(int)
    for r in d["exp_rows"]:
        st_counts[r["status"]] += 1
    rows_html = "".join(
        f"<tr data-status='{E(str(r['status']))}' data-group='{E(str(r['comparison_group']))}'>" + "".join(
            f"<td>{_fmt(r.get(k))}</td>" for k in ("experiment_id", "alias", "run_id", "comparison_group", "policy_arch", "algorithm", "policy_force_input",
                                                  "controller_force_input", "system_force_access", "cbf", "clf", "recovery", "train_seed", "status", "status_source",
                                                  "grad_steps", "train_wall_s", "resume_segments", "git_commit", "code_fingerprint", "error")) + "</tr>"
        for r in d["exp_rows"])
    res_rows = "".join(
        f"<tr><td style='border-left:6px solid {cmap.get(t['experiment_id'], '#ccc')}'>{E(t['experiment_id'])}{' <small>(참조)</small>' if t['reference'] else ''}</td>"
        f"<td>{_fmt(t['alias'])}</td><td>{_fmt(t['policy_force_input'])}</td><td>{_fmt(t['controller_force_input'])}</td><td>{t['n_seeds']}</td><td>{_fmt(t['n_eps_per_seed'])}</td>"
        + "".join(f"<td>{_agg(t[k])}</td>" for k in ("success_rate", "safe_success_rate", "any_violation_rate", "peak_contact_force_N_p90", "progress_frac_mean", "steps_to_success_mean",
                                                      "intervention_rate_mean", "action_correction_mean_mean", "opt_failures_mean", "policy_time_ms_mean_mean", "controller_time_ms_mean_mean"))
        + f"<td><small>{E(json.dumps(t['controller'], ensure_ascii=False)) if t['controller'] else '없음'}</small></td></tr>" for t in d["exp_table"])
    per_run_rows = "".join(
        f"<tr><td>{E(p['experiment_id'])}</td><td>{E(p['run_id'])}</td><td>{p['seed']}</td><td>{E(str(p['checkpoint']))} @ {p['checkpoint_step']}</td><td>{_fmt(p['selection'])}</td><td>{p['n']}</td>"
        f"<td>{p['success_rate']:.3f} <small>[{p['wilson_succ'][0]:.2f}, {p['wilson_succ'][1]:.2f}]</small></td>"
        f"<td>{p['safe_success_rate']:.3f} <small>[{p['wilson_safe'][0]:.2f}, {p['wilson_safe'][1]:.2f}]</small></td>"
        f"<td>{_fmt(p['peak_contact_force_N_p90'], 1)}</td><td>{_fmt(p['any_violation_rate'])}</td><td>{E(json.dumps(p['failure_categories']))}</td></tr>"
        for p in d["per_run"])
    grp_html = ""
    for g, gi in d["groups"].items():
        diffs = "".join(f"<li><b>{E(k)}</b>: {E(', '.join(v))}</li>" for k, v in gi["condition_differences"].items()) or "<li>평가 조건(작업·환경 설정·split·에피소드 수·외란·시간예산·정의 버전) 동일</li>"
        pr = ""
        for e, p in gi["paired"].items():
            for key in ("success", "safe_success", "any_violation"):
                x = p.get(key)
                if x:
                    pr += f"<tr><td>{E(e)}</td><td>{key}</td><td>{x['mean_diff']:+.3f}</td><td>[{x['ci95'][0]:+.3f}, {x['ci95'][1]:+.3f}]</td><td>{x['n_inits']}</td><td>{p['n_seeds'][1]} vs {p['n_seeds'][0]}</td></tr>"
        grp_html += (f"<h3>그룹 {E(str(g))}</h3><p>실험: {E(', '.join(gi['experiments']))}</p><p>조건 차이(평가):</p><ul>{diffs}</ul>"
                     f"<p>학습 예산 (experiment, grad_steps, env_interactions): {E(str(gi['budgets']))}</p>"
                     f"<table><tr><th>paired 비교 (같은 init_id)</th><th>지표</th><th>평균 차이</th><th>95% CI</th><th>init 수</th><th>학습 seed 수</th></tr>{pr}</table>"
                     "<p class='note'>CI: init_id 단위 bootstrap — 평가 초기조건 변동만 반영. 학습 seed 간 변동은 위 결과표의 seed 단위 CI 를 볼 것. 반복 평가·checkpoint 는 독립 seed 로 세지 않음.</p>")
    figs = "".join(f"<figure><a href='{E(v)}'><img src='{E(v)}'></a><figcaption>{E(k)} (<a href='{E(v[:-4])}.svg'>SVG</a>)</figcaption></figure>" for k, v in d["figures"].items())
    vids = ""
    to_href = lambda vp: (Path("..") / vp).as_posix() if out_dir.resolve() == (REPO_ROOT / "reports").resolve() else (REPO_ROOT / vp).as_uri()
    for r in runs:
        if r["legacy"] or not r["dir"] or (r["registry"] or {}).get("exclude_from_results"):
            continue
        idx = Path(r["dir"]) / "videos" / "index.json"
        for v in (json.loads(idx.read_text(encoding="utf-8")) if idx.exists() else []):
            if (REPO_ROOT / v["video"]).exists():
                vids += (f"<tr><td>{E(r['manifest']['experiment_id'])}</td><td>{E(r['manifest']['run_id'])}</td><td>{v['episode_idx']}</td><td>{v['env_seed']}</td>"
                         f"<td>{'성공' if v['rerun_success'] else '실패'} / {E(v['failure_category'])} <small>(규칙 {E(v['rule'])}, closed-loop 재실행, CSV 일치={v['matches_eval_csv']})</small></td>"
                         f"<td></td><td><a href='{E(to_href(v['video']))}'>mp4</a></td></tr>")
        for ev in r["evals"]:
            if not ev.get("config") or ev["config"].get("eval_purpose") != "final_test":
                continue
            for row in ev["rows"]:
                if row.get("video_path"):
                    vids += (f"<tr><td>{E(row['experiment_id'])}</td><td>{E(row['run_id'])}</td><td>{row['episode_idx']}</td><td>{row['env_seed']}</td>"
                             f"<td>{'성공' if row['success'] == '1' else '실패'} / {E(row['failure_category'])} <small>(규칙 episode_idx 0–2)</small></td><td>{E(row['peak_contact_force_N'])}</td>"
                             f"<td><a href='{E(to_href(row['video_path']))}'>mp4</a></td></tr>")
    val_html = ""
    for rid, iss in d["validation"].items():
        if not iss:
            continue
        val_html += f"<details><summary>{E(str(rid))} — " + ", ".join(f"{lv}:{sum(1 for l, _ in iss if l == lv)}" for lv in ("error", "warn", "info") if any(l == lv for l, _ in iss)) + "</summary><ul>"
        val_html += "".join(f"<li class='{lv}'>[{lv}] {E(msg)}</li>" for lv, msg in iss) + "</ul></details>"
    defs = "".join(f"<li><b>{E(k)}</b>: {E(v)}</li>" for k, v in d["definitions"].items())
    noti = "".join(f"<li>{E(x)}</li>" for x in d["not_instrumented"])
    status_cards = "".join(f"<div class='card'><b>{st_counts.get(s, 0)}</b><br>{s}</div>" for s in ("completed", "running", "failed", "interrupted", "planned", "unknown"))
    monitor = ""
    for r in runs:
        if r["legacy"] or not r.get("metrics"):
            continue
        last = r["metrics"][-1]
        hb = (REPO_ROOT / rel(r["dir"]) / "heartbeat.json")
        hbj = json.loads(hb.read_text(encoding="utf-8")) if hb.exists() else {}
        monitor += (f"<tr><td>{E(r['manifest']['run_id'])}</td><td>{E(r['status'])}</td><td>{_fmt(num(last.get('grad_step')), 0)}</td><td>{_fmt(num(last.get('train_loss')), 5)}</td>"
                    f"<td>{_fmt(num(last.get('val_loss')), 5)}</td><td>{_fmt(num(last.get('val_rollout_safe_success')))}</td><td>{_fmt(num(last.get('steps_per_s')), 0)}</td>"
                    f"<td>{_fmt(num(last.get('gpu_mem_mb')), 0)}</td><td>{_fmt(num(last.get('wall_s')), 0)}</td><td>{E(str(hbj.get('time')))}</td>"
                    f"<td>{len(r['manifest'].get('anomalies', []) or [])}</td></tr>")
    return f"""<!doctype html><html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>CASIL 실험 보고서</title><style>
body{{font-family:system-ui,-apple-system,'Segoe UI','Malgun Gothic',sans-serif;margin:16px;max-width:1400px;color:#222;background:#fff}}
table{{border-collapse:collapse;font-size:12px;margin:8px 0;display:block;overflow-x:auto}}th,td{{border:1px solid #ccc;padding:3px 6px;vertical-align:top}}th{{background:#f0f0f0}}
.na{{color:#aaa;font-style:italic}}.card{{display:inline-block;border:1px solid #ccc;border-radius:6px;padding:8px 14px;margin:4px;text-align:center}}
figure{{display:inline-block;margin:6px;max-width:48%}}figure img{{max-width:100%;border:1px solid #ddd}}.note{{color:#555;font-size:12px}}
li.error{{color:#b00}}li.warn{{color:#a60}}li.info{{color:#555}}h2{{border-bottom:2px solid #333;margin-top:28px}}
@media (max-width:800px){{figure{{max-width:100%}}}}</style></head><body>
<h1>CASIL 실험 보고서</h1><p class="note">생성: {E(d['generated'])} · 스키마 {E(d['schema'])} · 원본: runs/**/manifest.json, train_metrics.csv, evals/*/eval_episodes.csv · 목록: <a href="../{E(d['experiments_csv'])}">{E(d['experiments_csv'])}</a> · 이 보고서의 모든 수치는 위 원본에서 <code>python -m casil.expman report</code> 로 재생성된다.</p>
<h2>1. 진행 현황</h2>{status_cards}
<h3>학습 모니터 (run 별 최신 로그)</h3><table><tr><th>run</th><th>상태</th><th>grad step</th><th>train loss</th><th>val loss</th><th>val rollout safe succ</th><th>step/s</th><th>GPU mem MB</th><th>경과 s</th><th>heartbeat</th><th>이상</th></tr>{monitor}</table>
<h2>2. 실험 목록</h2><p>필터: <input id="q" placeholder="텍스트" oninput="flt()"> 상태 <select id="s" onchange="flt()"><option value="">전체</option>{''.join(f'<option>{s}</option>' for s in ('completed','running','failed','interrupted','unknown'))}</select></p>
<table id="exp"><tr><th>experiment</th><th>alias</th><th>run_id</th><th>group</th><th>정책 구조</th><th>학습 알고리즘</th><th>정책 힘 입력</th><th>제어기 힘 입력</th><th>시스템 힘 접근</th><th>CBF</th><th>CLF/NLF</th><th>recovery</th><th>seed</th><th>상태</th><th>상태 근거</th><th>grad steps</th><th>학습 s</th><th>segments</th><th>git</th><th>code fp</th><th>오류</th></tr>{rows_html}</table>
<h2>3. 방법별 핵심 결과 (final test)</h2><p class="note">값 = 학습 seed 별 test 결과의 평균 ± 표본표준편차, CI95 = Student t (학습 seed 단위). seed 가 1개면 CI 없음. 안전 성공 = 성공 & 접촉력 한계 위반 0회 & 시간 내. 참조 행은 학습 정책이 아님.</p>
<table><tr><th>experiment</th><th>alias</th><th>정책 힘</th><th>제어기 힘</th><th>학습 seed 수</th><th>seed 당 에피소드</th><th>성공률</th><th>안전 성공률</th><th>위반 에피소드 비율</th><th>peak 접촉력 p90 [N]</th><th>진행도</th><th>성공까지 step</th><th>개입률</th><th>보정량 mm</th><th>만족불가 step/ep</th><th>정책 ms</th><th>제어기 ms</th><th>제어기 설정</th></tr>{res_rows}</table>
<h3>seed 별 결과 (Wilson 95% CI 는 평가 에피소드 불확실성만 반영)</h3><table><tr><th>experiment</th><th>run</th><th>seed</th><th>checkpoint</th><th>선택 기준</th><th>n</th><th>성공</th><th>안전 성공</th><th>peak F p90</th><th>위반 비율</th><th>결과 범주</th></tr>{per_run_rows}</table>
<h3>비교 그룹과 paired 비교</h3>{grp_html}
<h2>4–8. 그래프</h2><p class="note">시간축 구분: gradient step / wall-clock(프로세스 경과) — 환경 상호작용 step 은 offline BC 에서 0 (온라인 RL 도입 시 별도 축).</p>{figs}
<h3>7. 복구 성능</h3><p class="na">미계측 — 복구 계층이 구현된 run 없음 (recovery=none). recovery_attempts 열은 null.</p>
<h3>8. 계산 비용</h3><p class="note">정책 추론 시간 policy_time_ms_mean 과 보정 제어기 시간 controller_time_ms_mean 을 분리 기록 (CPU, 배치 1). 제어기가 없는 run 은 null. 현재 필터는 축별 box 제약이라 QP 가 닫힌형 clip 으로 풀린다(수치 솔버 없음).</p>
<h2>9. 대표 영상</h2><p class="note">선정 규칙(사전 고정): (a) 각 final test 평가의 episode_idx 0,1,2 — 결과와 무관, (b) first_failures: episode_idx 순 첫 실패 1개를 같은 checkpoint·seed 로 closed-loop 재실행 (scripts/record_episodes.py). 영상 구성은 성능 비율을 대표하지 않으며 전체 성능은 3절 표를 볼 것.</p>
<table><tr><th>experiment</th><th>run</th><th>ep</th><th>env seed</th><th>결과</th><th>peak F [N]</th><th>영상</th></tr>{vids}</table>
<h2>10. 누락 로그·검증 결과·비교상 주의점</h2>{val_html}
<h3>지표 정의 ({E(d['definitions']['version'])})</h3><ul>{defs}</ul><h3>추가 계측이 필요한 지표</h3><ul>{noti}</ul>
<script>function flt(){{var q=document.getElementById('q').value.toLowerCase(),s=document.getElementById('s').value;
document.querySelectorAll('#exp tr[data-status]').forEach(function(tr){{var ok=(!s||tr.dataset.status==s)&&(!q||tr.textContent.toLowerCase().indexOf(q)>=0);tr.style.display=ok?'':'none';}});}}</script>
</body></html>"""


# ====================================================================== 미팅 요약
def _meeting(d, reg):
    L = ["# 미팅 요약 (자동 생성)", "", f"> 생성 {d['generated']} · 원본 로그에서 재생성 (`python -m casil.expman report`). 원인 해석은 가설로만 표기. 사람이 쓴 해석은 `experiments/notes/*.md` 참고.", ""]
    L += ["## 1. 이번에 검증한 질문·비교군·통제 조건", ""]
    for g, gi in d["groups"].items():
        L.append(f"**그룹 {g}**")
        for e in gi["experiments"]:
            L.append(f"- {e} ({reg.get(e, {}).get('alias')}): {reg.get(e, {}).get('question')}")
        for e in gi["experiments"]:
            if reg.get(e, {}).get("caution"):
                L.append(f"- ⚠ {e}: {reg[e]['caution']}")
        L.append(f"- 평가 조건 차이: {gi['condition_differences'] or '없음 (동일 test 초기조건·환경 설정·시간 예산·정의 버전)'}")
        L.append(f"- 학습 예산 (experiment, grad_steps, env_interactions): {gi['budgets']}")
        L.append("")
    L += ["## 2. 실제 결과표·핵심 그래프·대표 영상", "",
          "| experiment | 정책 힘 입력 | 제어기 (힘 출처) | 학습 seed | 성공률 (mean ± sd) | 안전 성공률 (mean ± sd) | 위반 에피소드 비율 | peak F p90 [N] | 개입률 |", "|---|---|---|---|---|---|---|---|---|"]
    def f(a):
        if a is None or a["mean"] is None:
            return "미확인"
        return f"{a['mean']:.3f}" + (f" ± {a['sd']:.3f}" if a["sd"] is not None else " (단일 seed)")
    for t in d["exp_table"]:
        c = t["controller"]
        cdesc = "없음" if not c else f"{c['type']} ({t['controller_force_input']}; " + ", ".join(f"{k}={v}" for k, v in c.items() if k not in ("type", "force_source", "model")) + ")"
        L.append(f"| {t['experiment_id']}{' (참조)' if t['reference'] else ''} | {t['policy_force_input']} | {cdesc} | {t['n_seeds']} | {f(t['success_rate'])} | {f(t['safe_success_rate'])} | {f(t['any_violation_rate'])} | {f(t['peak_contact_force_N_p90'])} | {f(t['intervention_rate_mean'])} |")
    if not d["exp_table"]:
        L.append("| (final test 결과 없음 — 미확인) | | | | | | | | |")
    L += ["", "핵심 그래프: " + ", ".join(f"`reports/{v}`" for v in d["figures"].values()), "", "대표 영상: `reports/index.html` 9절 (사전 고정 규칙: episode_idx 0,1,2)", ""]
    L += ["## 3. 확인된 사실·남은 불확실성·다음 실험", "", "**확인된 사실 (로그 근거, 자동 판정)**"]
    names = dict(success="성공률", safe_success="안전 성공률", any_violation="위반 에피소드 비율")
    for g, gi in d["groups"].items():
        for e, p in gi["paired"].items():
            for key in ("safe_success", "success", "any_violation"):
                x = p.get(key)
                if not x:
                    continue
                sig = x["ci95"][0] > 0 or x["ci95"][1] < 0
                L.append(f"- [{g}] {e} {names[key]} paired 차이 {x['mean_diff']:+.3f} (init bootstrap CI95 [{x['ci95'][0]:+.3f}, {x['ci95'][1]:+.3f}], init {x['n_inits']}개, 학습 seed {p['n_seeds'][1]} vs {p['n_seeds'][0]})"
                         + (" — 0 제외 (단, 학습 seed 변동은 별도: seed 단위 표 참고)" if sig else " → 0 포함: **차이 미확인**"))
    L += ["", "**남은 불확실성**", "- 학습 seed 수가 적어(seed 단위 CI 참고) 방법 간 차이의 재현성은 제한적으로만 확인됨.",
          "- 개발용 자체 환경(3축 갠트리, 회전 없음) 결과이며 매니퓰레이터·다른 벤치마크로의 일반화는 미확인.",
          "- 원인 해석(예: 힘 입력이 탐색 단계 판단에 쓰였는지)은 가설이며 ablation 으로 확인되지 않음.", ""]
    L += ["**다음 실험 (제안 — 사람이 확정)**", "- 보정 제어기(단순 제한 → 해석적 CBF) 를 같은 BC-MLP 에 붙여 위반·성공 trade-off 확인",
          "- 센서 노이즈·마찰·틈새 변화 외란 평가 (perturbation 축)", "- 강한 IL 기준(Diffusion Policy) 및 IQL(실패 궤적 포함) 비교", ""]
    return "\n".join(L)
