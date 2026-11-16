"""CBF 필터 그림 (exp007, 2026-11-12). 입력은 render_cbf_compare_video.py 의 기록(npz)과 eval_twist_policy.py 의 val 결과(json) — 읽기만 함.

    plot_cbf_figures.py --cache <npz 폴더> --seed 810004 --tags base cbf --names "필터 없음" "CBF 필터" \
        --val_base <기준.json> --val_variant <필터.json> --outdir results/exp007/figures --suffix r3z3
그림 1: 잡은 점(손끝이 쥔 다리 중심선 위 점)의 자취를 위에서 본 것 — 명령 경로/실제 팔 × 두 구성
그림 2: 한 구간의 시간 추이 (축 이탈 명령·실제, 높이 오차)
그림 3: val seed 별 짝 비교 (기준 가로축, 필터 세로축 — 대각선 아래 = 필터에서 줄어듦)
"""
import argparse
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, ROOT)
from casil.teleop_sim.cbf_filter import CbfCommandFilter  # noqa: E402

C = {c: i for i, c in enumerate(CbfCommandFilter.COLS)}
COL = ["#d9722a", "#2f6fd0"]            # 주황(기준)/파랑(필터) — 밝은 바탕
INK, MUTED, GRID = "#1f2328", "#6b7280", "#e5e7eb"
plt.rcParams.update({"font.family": "Malgun Gothic", "axes.unicode_minus": False, "font.size": 10, "axes.edgecolor": "#c7cbd1",
                     "axes.labelcolor": MUTED, "xtick.color": MUTED, "ytick.color": MUTED, "axes.titlesize": 11, "axes.titleweight": "bold",
                     "axes.titlecolor": INK, "axes.spines.top": False, "axes.spines.right": False, "figure.dpi": 150})


def fig_topview(runs, names, seed, t_rng, out):
    L = 5 * np.ceil(1000 * max(np.abs(r["tr"][:, [C["x_cmd"], C["y_cmd"], C["x_meas"], C["y_meas"]]]).max() for r in runs) / 5)
    fig, ax = plt.subplots(2, 2, figsize=(8.2, 8.4), sharex=True, sharey=True)
    for j, r in enumerate(runs):
        tr = r["tr"]
        m = (tr[:, 0] >= t_rng[0]) & (tr[:, 0] <= t_rng[1])
        r_mm = 1000 * float(np.median(tr[:, C["r_eff"]]))
        for i, kind in enumerate(("cmd", "meas")):
            a = ax[i, j]
            a.plot(-1000 * tr[m, C[f"y_{kind}"]], 1000 * tr[m, C[f"x_{kind}"]], color=COL[j], lw=0.6, alpha=0.85)
            a.add_patch(plt.Circle((0, 0), r_mm, fill=False, ec=INK, lw=1.0, ls=(0, (4, 3))))
            a.plot([0], [0], marker="+", color=INK, ms=8, mew=1.0)
            a.set_xlim(-L, L); a.set_ylim(-L, L); a.set_aspect("equal"); a.grid(color=GRID, lw=0.6)
            d = 1000 * tr[m, C[f"d_{kind}"]]
            a.set_title(f"{names[j]} — {'명령 경로' if kind == 'cmd' else '실제 팔'}", loc="left")
            a.text(0.03, 0.03, f"최대 {d.max():.1f} mm · 95 % {np.percentile(d, 95):.1f} mm", transform=a.transAxes, color=INK, fontsize=9.5,
                   bbox=dict(fc="white", ec="none", alpha=0.85, pad=2))
    for a in ax[1]:
        a.set_xlabel("로봇 오른쪽 ←  가로 (mm)  → 왼쪽")
    for a in ax[:, 0]:
        a.set_ylabel("앞뒤 (mm, 위 = 로봇 앞)")
    ax[0, 0].annotate(f"점선 = 관 반경 {r_mm:.0f} mm\n+ = 구멍 축", xy=(0.97, 0.97), xycoords="axes fraction", ha="right", va="top", color=MUTED, fontsize=9)
    fig.suptitle(f"잡은 점의 자취를 위에서 본 것 — val seed {seed}, {t_rng[0]:.0f}–{t_rng[1]:.0f} s (시뮬)", x=0.02, ha="left", fontsize=12.5, fontweight="bold", color=INK)
    fig.tight_layout(rect=(0, 0, 1, 0.965))
    fig.savefig(out); plt.close(fig)


def fig_timeseries(runs, names, seed, t_rng, out):
    rows = [("d_cmd", "명령 경로의 축 이탈 (mm)", 1000, False), ("d_meas", "실제 팔의 축 이탈 (mm)", 1000, False),
            ("dz_cmd", "명령 높이와 목표 높이의 차 (mm, + = 위)", 1000, True), ("dz_meas", "실제 높이와 목표 높이의 차 (mm, + = 위)", 1000, True),
            ("err", "관절 추종 오차 최댓값 (°)", np.degrees(1), False)]
    fig, ax = plt.subplots(len(rows), 1, figsize=(9.2, 10.2), sharex=True)
    r_mm = 1000 * float(np.median(runs[-1]["tr"][:, C["r_eff"]]))
    for a, (col, title, k, signed) in zip(ax, rows):
        for j, r in enumerate(runs):
            tr = r["tr"]
            m = (tr[:, 0] >= t_rng[0]) & (tr[:, 0] <= t_rng[1])
            a.plot(tr[m, 0], k * tr[m, C[col]], color=COL[j], lw=1.2, label=names[j])
        a.set_title(title, loc="left"); a.grid(color=GRID, lw=0.6)
        if col == "d_cmd":
            a.axhline(r_mm, color=INK, lw=0.9, ls=(0, (4, 3)))
            a.annotate(f"관 {r_mm:.0f} mm", xy=(t_rng[0], r_mm), xytext=(2, 3), textcoords="offset points", va="bottom", ha="left", color=MUTED, fontsize=9)
        if signed:
            a.axhline(0, color="#c7cbd1", lw=0.8)
    tr0 = runs[0]["tr"]                                                    # 잡은 구간 (기준 구성) 을 맨 아래에 띠로
    m = (tr0[:, 0] >= t_rng[0]) & (tr0[:, 0] <= t_rng[1])
    y0, y1 = ax[-1].get_ylim()
    for j, r in enumerate(runs):                                           # 손을 쥔 구간을 맨 아래에 구성별 띠로
        tr = r["tr"]
        m = (tr[:, 0] >= t_rng[0]) & (tr[:, 0] <= t_rng[1])
        b = y0 - (0.10 + 0.07 * j) * (y1 - y0)
        ax[-1].fill_between(tr[m, 0], b, b + 0.05 * (y1 - y0), where=tr[m, 1] > 0.5, color=COL[j], alpha=0.55, lw=0)
    ax[-1].set_ylim(y0 - 0.20 * (y1 - y0), y1)
    ax[-1].set_xlabel("시뮬 시간 (s) — 아래 띠 = 손을 쥔 구간 (구성별 색)")
    ax[0].legend(loc="upper right", frameon=False, ncol=2)
    fig.suptitle(f"한 구간의 시간 추이 — val seed {seed}", x=0.02, ha="left", fontsize=12.5, fontweight="bold", color=INK)
    fig.tight_layout(rect=(0, 0, 0.97, 0.97))
    fig.savefig(out); plt.close(fig)


def fig_val(base, var, names, out):
    B = {e["seed"]: e for e in json.load(open(base, encoding="utf-8"))["episodes"]}
    V = {e["seed"]: e for e in json.load(open(var, encoding="utf-8"))["episodes"]}
    seeds = sorted(s for s in set(B) & set(V) if "cbf" in B[s] and "cbf" in V[s])
    panels = [("쥔 동안 — 실제 팔 축 이탈 95 % (mm)", lambda e: e["cbf"]["closed"]["axis_meas_mm"]["p95"]),
              ("놓은 동안 — 실제 팔 축 이탈 95 % (mm)", lambda e: e["cbf"]["open"]["axis_meas_mm"]["p95"]),
              ("놓은 동안 — 실제 높이 오차 95 % (mm)", lambda e: e["cbf"]["open"]["z_meas_mm"]["p95"]),
              ("관절 추종 오차 최댓값 (°)", lambda e: e["cbf"]["all"]["err_deg"]["max"]),
              ("상판 이동 (mm)", lambda e: e["top_moved_mm"]),
              ("체결 시간 (s, 둘 다 체결된 seed)", lambda e: e.get("t_tight"))]
    fig, ax = plt.subplots(2, 3, figsize=(11.4, 7.6))
    for a, (title, f) in zip(ax.ravel(), panels):
        pts = [(f(B[s]), f(V[s]), B[s].get("success"), V[s].get("success")) for s in seeds]
        pts = [p for p in pts if p[0] is not None and p[1] is not None]
        x, y = np.array([p[0] for p in pts], float), np.array([p[1] for p in pts], float)
        hi = 1.08 * max(x.max(), y.max()); lo = min(0.0, 0.95 * min(x.min(), y.min())) if "체결" not in title else 0.9 * min(x.min(), y.min())
        a.plot([lo, hi], [lo, hi], color="#9aa1ab", lw=0.9, ls=(0, (4, 3)))
        a.scatter(x, y, s=34, color=COL[1], edgecolor="white", linewidth=0.8, zorder=3)
        a.set_xlim(lo, hi); a.set_ylim(lo, hi); a.set_aspect("equal"); a.grid(color=GRID, lw=0.6)
        a.set_title(title, loc="left", fontsize=10)
        a.text(0.97, 0.04, f"줄어듦 {int(np.sum(y < x))} · 늘어남 {int(np.sum(y > x))} / {len(x)}", transform=a.transAxes, ha="right", color=INK, fontsize=9)
        a.set_xlabel(names[0]); a.set_ylabel(names[1])
    sb = json.load(open(base, encoding="utf-8"))["summary"]; sv = json.load(open(var, encoding="utf-8"))["summary"]
    fig.suptitle(f"val seed 별 짝 비교 (점 1 개 = seed 1 개, 대각선 아래 = {names[1]}에서 줄어듦) — 성공 {sb['success']}/{sb['n']} → {sv['success']}/{sv['n']}",
                 x=0.02, ha="left", fontsize=12, fontweight="bold", color=INK)
    fig.tight_layout(rect=(0, 0, 1, 0.955))
    fig.savefig(out); plt.close(fig)


def fig_diag(summary, out, pairs=(("base", "cbf", "기본 그리퍼 (kp 1000 · 20 N)"), ("base_grip", "cbf_grip", "그리퍼 힘 올림 (kp 1250 · 25 N, 진단 조건)")),
             names=("필터 없음", "CBF 필터")):
    """diag_cbf_tighten.py 의 summary.json: 조건별 (기준, 필터) 짝의 seat·체결 시간, seat 뒤 손가락 전달 토크."""
    rows = json.load(open(summary, encoding="utf-8"))["rows"]
    by = lambda c: {r["seed"]: r for r in rows if r["cond"] == c and r.get("reason") is None}
    PC = ["#2f6fd0", "#1f9e89"]                                            # 조건 색 (파랑 = 기본, 청록 = 그리퍼 힘 올림)
    MK = ["o", "s"]
    fig, ax = plt.subplots(1, 3, figsize=(14.6, 6.0))
    for a, (key, title) in zip(ax[:2], (("t_seat", "바닥에 닿기까지 (s)"), ("t_tight", "체결까지 (s, 둘 다 체결된 seed)"))):
        allv = []
        for i, (cb, cv, lab) in enumerate(pairs):
            B, V = by(cb), by(cv)
            P = [(B[s][key], V[s][key]) for s in sorted(set(B) & set(V)) if B[s].get(key) is not None and V[s].get(key) is not None]
            if not P:
                continue
            x, y = np.array(P, float).T
            allv += [x, y]
            a.scatter(x, y, s=32, color=PC[i], marker=MK[i], edgecolor="white", linewidth=0.8, zorder=3,
                      label=f"{lab}\n중앙 {np.median(x):.0f} → {np.median(y):.0f} s · 필터가 빠른 seed {int(np.sum(y < x))}/{len(x)}")
        v = np.concatenate(allv)
        lo, hi = 0.93 * v.min(), 1.05 * v.max()
        a.plot([lo, hi], [lo, hi], color="#9aa1ab", lw=0.9, ls=(0, (4, 3)))
        a.set_xlim(lo, hi); a.set_ylim(lo, hi); a.set_aspect("equal"); a.grid(color=GRID, lw=0.6)
        a.set_title(title, loc="left"); a.set_xlabel(names[0]); a.set_ylabel(names[1])
        a.legend(loc="upper center", bbox_to_anchor=(0.5, -0.16), frameon=False, fontsize=9, handletextpad=0.3, ncol=1)
    a = ax[2]
    labels, k = [], 0
    rng = np.random.default_rng(0)
    for i, (cb, cv, lab) in enumerate(pairs):
        for j, c in enumerate((cb, cv)):
            v = np.array([r["tau_fing_post_max"] for r in by(c).values() if r.get("tau_fing_post_max") is not None and np.isfinite(r["tau_fing_post_max"])])
            a.scatter(k + rng.uniform(-0.16, 0.16, len(v)), v, s=26, color=PC[i], marker=MK[i], alpha=0.85 if j else 0.4, edgecolor="white", linewidth=0.6, zorder=3)
            labels.append(f"{names[j]}\n{'기본' if i == 0 else '힘 올림'} (n={len(v)})")
            k += 1
    a.axhline(0.40, color=INK, lw=0.9, ls=(0, (4, 3)))
    a.annotate("조임 기준 0.40", xy=(-0.45, 0.40), xytext=(0, 3), textcoords="offset points", color=MUTED, fontsize=9, va="bottom")
    a.set_xticks(range(k)); a.set_xticklabels(labels, fontsize=8.6); a.set_xlim(-0.5, k - 0.5); a.grid(axis="y", color=GRID, lw=0.6)
    a.set_title("닿은 뒤 손가락 전달 토크 최댓값 (N·m)", loc="left")
    a.set_xlabel("닿은 뒤 다시 쥔 에피소드만\n(닿자마자 체결되면 값 없음)")
    fig.suptitle("CBF 필터가 조이기 시간에 준 영향 — val seed 짝 비교 (대각선 아래 = 필터가 빠름)", x=0.02, ha="left", fontsize=12.5, fontweight="bold", color=INK)
    fig.tight_layout(rect=(0, 0, 1, 0.94), w_pad=2.5)
    fig.savefig(out, bbox_inches="tight", pad_inches=0.25); plt.close(fig)       # 범례가 축 아래에 있어 여백을 내용에 맞춤


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--cache"); ap.add_argument("--seed", type=int, default=810004)
    ap.add_argument("--tags", nargs=2, default=["base", "cbf"]); ap.add_argument("--names", nargs=2, default=["필터 없음", "CBF 필터"])
    ap.add_argument("--t_top", type=float, nargs=2, default=[0.0, 60.0]); ap.add_argument("--t_ts", type=float, nargs=2, default=[8.0, 20.0])
    ap.add_argument("--val_base"); ap.add_argument("--val_variant")
    ap.add_argument("--diag", help="diag_cbf_tighten.py 의 summary.json")
    ap.add_argument("--outdir", required=True); ap.add_argument("--suffix", default="")
    a = ap.parse_args()
    os.makedirs(a.outdir, exist_ok=True)
    sfx = f"_{a.suffix}" if a.suffix else ""
    if a.diag:
        p = os.path.join(a.outdir, f"cbf_tighten_time{sfx}.png")
        fig_diag(a.diag, p, names=a.names); print("saved", p)
    if a.cache:
        runs = [dict(tr=np.load(os.path.join(a.cache, f"{t}_{a.seed}.npz"))["trace"]) for t in a.tags]
        for name, f, rng in (("topview", fig_topview, a.t_top), ("timeseries", fig_timeseries, a.t_ts)):
            p = os.path.join(a.outdir, f"cbf_{name}_val{a.seed}{sfx}.png")
            f(runs, a.names, a.seed, rng, p); print("saved", p)
    if a.val_base and a.val_variant:
        p = os.path.join(a.outdir, f"cbf_val_paired{sfx}.png")
        fig_val(a.val_base, a.val_variant, a.names, p); print("saved", p)
