"""IKEA-ASM 사람 궤적 결과 그림 (2026-11-17).
    ~/casil_env/bin/python make_ikea_figures.py
fig_reach_sets: 두 사람 데이터 (우리 teleop 31개 vs IKEA-ASM 맨손 조립) 의 마지막 50 mm 속도·멈춘 뒤 떨림 분포.
fig_ikea_gap : 같은 필터의 꽂기 성공률 — 합성 조작자 / 우리 teleop 궤적 / IKEA-ASM 궤적 (손목 보정, 조준 2·4·6 mm 합산).
"""
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
J = os.path.expanduser("~/casil/results/exp007")
sys.path.insert(0, os.path.expanduser("~/casil/experiments/exp007_g1_ikea_dual_piper/analysis_scripts"))
BLUE, ORANGE, AQUA = "#2a78d6", "#eb6834", "#1baf7a"
INK, INK2, GRID = "#1b1b1a", "#52514e", "#e4e3df"
plt.rcParams.update({"font.family": "Liberation Sans", "font.size": 9, "axes.edgecolor": INK2, "axes.linewidth": 0.8, "xtick.color": INK2,
                     "ytick.color": INK2, "xtick.labelsize": 8.5, "ytick.labelsize": 8.5, "legend.fontsize": 8, "legend.frameon": False,
                     "savefig.dpi": 300, "pdf.fonttype": 42})


def save(fig, name):
    for ext in ("png", "pdf"):
        fig.savefig(os.path.join(HERE, f"{name}.{ext}"), bbox_inches="tight", facecolor="white")
    plt.close(fig)


def stats(path):
    z = np.load(path, allow_pickle=True)
    out = []
    for tr, m in zip(list(z["trajs"]), json.loads(str(z["meta"]))):
        tr = np.asarray(tr, float); i = m["i_stop"]
        r = np.linalg.norm(tr[:i + 1], axis=1)
        idx = np.flatnonzero(r >= 0.05); i0 = int(idx[-1]) if len(idx) else 0
        v = np.linalg.norm(np.diff(tr[i0:i + 1], axis=0), axis=1) * 30
        if len(v):
            out.append((1000 * v.mean(), 1000 * v.max(), 1000 * np.sqrt(np.mean(np.sum(tr[i:i + 12] ** 2, 1)))))
    return np.array(out)


def clean(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.grid(axis="y", color=GRID, lw=0.6); ax.set_axisbelow(True)


A = stats(os.path.join(J, "human_reaches_teleop_v1.npz"))
B = stats(os.path.join(J, "human_reaches_ikea_asm_v1.npz"))
fig, axs = plt.subplots(1, 3, figsize=(7.0, 2.1), gridspec_kw=dict(wspace=0.35))
for ax, c, lab, bins in zip(axs, (0, 1, 2), ("mean speed, last 50 mm (mm/s)", "peak speed, last 50 mm (mm/s)", "hand jitter after stop (mm)"),
                            (np.arange(0, 640, 30), np.arange(0, 1000, 50), np.arange(0, 42, 2))):
    ax.hist(np.clip(B[:, c], 0, bins[-1] - 1e-6), bins=bins, density=True, color=ORANGE, alpha=0.8, edgecolor="white", lw=1.0,
            label=f"IKEA-ASM bare-hand (n={len(B)})")
    ax.hist(np.clip(A[:, c], 0, bins[-1] - 1e-6), bins=bins, density=True, color=BLUE, alpha=0.75, edgecolor="white", lw=1.0,
            label=f"our camera teleop (n={len(A)})")
    if c < 2:
        ax.axvline(20, color=INK, lw=1, ls="--")
    ax.set_xlabel(lab); ax.set_yticks([]); clean(ax)
    ax.text(0.97, 0.95, f"median {np.median(A[:, c]):.0f} vs {np.median(B[:, c]):.0f}", transform=ax.transAxes, ha="right", va="top", fontsize=7.5, color=INK)
axs[0].set_ylabel("density")
h, l = axs[0].get_legend_handles_labels()
from matplotlib.lines import Line2D  # noqa: E402
h.append(Line2D([], [], color=INK, ls="--", lw=1)); l.append("synthetic operator cap 20 mm/s")
fig.legend(h, l, loc="lower center", bbox_to_anchor=(0.5, 1.0), ncol=3)
save(fig, "fig_reach_sets")

# ---------------------------------------------------------------- 성공률 비교 (결과 파일이 있으면)
fi = os.path.join(J, "insert_ikea_asm_val_v1.json")
if os.path.exists(fi):
    def rows(fn):
        return json.load(open(os.path.join(J, fn)))["rows"]

    def pick(R, filt, comp=True, es=(2.0, 4.0, 6.0)):
        k = n = 0; seen = set()
        for r in R:
            if r["filter"] == filt and (("comp" in r) == comp) and r["e_mm"] in es and r["e_mm"] not in seen:
                seen.add(r["e_mm"]); k += r["success"]; n += r["n"]
        return k, n

    def wilson(k, n, z=1.96):
        p = k / n; d = 1 + z * z / n; c = (p + z * z / (2 * n)) / d; h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
        return p, max(0, p - (c - h)), max(0, (c + h) - p)

    HUM = rows("insert_human_val_v1.json") + rows("insert_human_gov_val_v1.json") + rows("insert_human_bloommeas_val_v1.json")
    SYN = rows("insert_synth_gov_val_v1.json") + rows("insert_synth_bloommeas_val_v1.json")
    IK = rows("insert_ikea_asm_val_v1.json")
    M = [("No guide", "none", (9, 90)), ("Command guide, funnel v1 (ours)", "ours", None), ("Command guide [Bloom'26]", "bloom_funnel_g20", None),
         ("Actual-tip guide, no slow-down", "bloom_funnel_g20_meas", None), ("Command guide v1 + slow-down", "ours+gov15", None),
         ("Command guide [Bloom] + slow-down", "bloom_funnel_g20+gov15", None), ("Actual-tip guide + slow-down (ours)", "bloom_funnel_g20_meas+gov15", None)]
    fig, ax = plt.subplots(figsize=(7.0, 2.9))
    y = np.arange(len(M))[::-1]
    for yi, (lab, key, sf) in zip(y, M):
        sets = [(sf if sf else pick(SYN, key), BLUE, "o", "white", 0.22), (pick(HUM, key), ORANGE, "o", ORANGE, 0.0), (pick(IK, key), AQUA, "D", AQUA, -0.22)]
        for (k, n), col, mk, mf, dy in sets:
            if n == 0:
                continue
            p, lo, hi = wilson(k, n)
            ax.errorbar(p, yi + dy, xerr=[[lo], [hi]], fmt=mk, ms=5.5, mfc=mf, mec=col, mew=1.6, ecolor=col, elinewidth=1.1, capsize=0)
            if p + hi > 0.9:
                ax.text(p - lo - 0.012, yi + dy, f"{k}/{n}", va="center", ha="right", fontsize=6.8, color=INK2)
            else:
                ax.text(p + hi + 0.012, yi + dy, f"{k}/{n}", va="center", fontsize=6.8, color=INK2)
    ax.set_yticks(y); ax.set_yticklabels([m[0] for m in M]); ax.set_xlim(-0.02, 1.04)
    ax.set_xticks([0, .25, .5, .75, 1]); ax.set_xticklabels(["0", "25", "50", "75", "100"])
    ax.set_xlabel("Insertion success (%), aim error 2–6 mm, wrist servo comp.")
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.grid(axis="x", color=GRID, lw=0.6); ax.set_axisbelow(True)
    ax.plot([], [], "o", mfc="white", mec=BLUE, mew=1.6, label="synthetic operator")
    ax.plot([], [], "o", mfc=ORANGE, mec=ORANGE, label="our camera-teleop reaches (31)")
    ax.plot([], [], "D", mfc=AQUA, mec=AQUA, label="IKEA-ASM bare-hand reaches (475)")
    ax.legend(loc="lower center", bbox_to_anchor=(0.45, 1.0), ncol=3)
    save(fig, "fig_ikea_gap")
print("done", len(A), len(B))

# ---------------------------------------------------------------- B축 시범: 데모 출처 × 실행 중 도움 (insert_policy_val_v1.json)
fp = os.path.join(J, "insert_policy_val_v1.json")
if os.path.exists(fp):
    rows = {(r["policy"], r["deploy"]): r for r in json.load(open(fp))["rows"]}

    def wil(k, n, z=1.96):
        p = k / n; d = 1 + z * z / n; c = (p + z * z / (2 * n)) / d; h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
        return p, max(0, p - (c - h)), max(0, (c + h) - p)

    src = [("none", "no guide"), ("cmd_cbf", "command guide\n(prior)"), ("ours", "actual-tip guide\n(ours)")]
    fig, axs = plt.subplots(1, 2, figsize=(7.0, 2.5), sharey=True, gridspec_kw=dict(wspace=0.08))
    for ax, var, title in zip(axs, ("eq", "all"), ("same number of demos (69 each)", "same collection time (600 attempts)")):
        x = np.arange(3)
        for k, (dep, col, lab) in enumerate((("off", BLUE, "robot alone"), ("on", ORANGE, "robot + actual-tip guide"))):
            for xi, (c, _) in zip(x, src):
                r = rows[(f"{c}_{var}", dep)]
                p, lo, hi = wil(r["success"], r["n"])
                xx = xi + (k - 0.5) * 0.36
                ax.bar(xx, p, width=0.34, color=col, edgecolor="white", linewidth=1.2, label=lab if xi == 0 else None)
                ax.errorbar(xx, p, yerr=[[lo], [hi]], color=INK, elinewidth=0.9, capsize=0)
                ax.text(xx, min(p + hi + 0.02, 1.03), f"{r['success']}", ha="center", fontsize=7, color=INK2)
        ax.set_xticks(x); ax.set_xticklabels([s[1] for s in src], fontsize=7.8)
        ax.set_title(title, fontsize=8.5)
        ax.set_ylim(0, 1.1); ax.set_yticks([0, .25, .5, .75, 1]); ax.set_yticklabels(["0", "25", "50", "75", "100"])
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
        ax.grid(axis="y", color=GRID, lw=0.6); ax.set_axisbelow(True)
    axs[0].set_ylabel("Policy insertion success (%)\n(60 unseen start poses)")
    axs[0].legend(loc="lower center", bbox_to_anchor=(1.04, 1.1), ncol=2, fontsize=8)
    fig.text(0.5, -0.07, "Guide used while collecting the demos", ha="center", fontsize=8.5)
    save(fig, "fig_policy_2x2")
    print("policy figure")
