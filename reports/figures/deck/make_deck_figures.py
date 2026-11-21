"""발표·논문용 결과 그림 (2026-11-17). 수치는 ~/casil/results/exp007/*.json 과 exp007 README 실측값에서 읽는다.

    ~/casil_env/bin/python make_deck_figures.py

출력 (이 폴더): fig_gap.png/.pdf (합성 조작자 vs 사람 궤적 성공률 + 접촉력), fig_speed.png/.pdf (사람 접근 속도 분포),
               fig_eps.png/.pdf (실기 PiPER 명령→실제 다리 끝 오차 vs 속도).
색: dataviz 기준 팔레트 1–3번 (blue #2a78d6, orange #eb6834, aqua #1baf7a) — 3개까지 all-pairs 검증된 슬롯.
"""
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
J = os.path.expanduser("~/casil/results/exp007")
BLUE, ORANGE, AQUA = "#2a78d6", "#eb6834", "#1baf7a"
INK, INK2, GRID = "#1b1b1a", "#52514e", "#e4e3df"
plt.rcParams.update({
    "font.family": "Liberation Sans", "font.size": 9, "axes.titlesize": 9.5, "axes.labelsize": 9,
    "axes.edgecolor": INK2, "axes.linewidth": 0.8, "xtick.color": INK2, "ytick.color": INK2,
    "xtick.labelsize": 8.5, "ytick.labelsize": 8.5, "axes.labelcolor": INK, "text.color": INK,
    "legend.fontsize": 8.5, "legend.frameon": False, "savefig.dpi": 300, "pdf.fonttype": 42,
})


def wilson(k, n, z=1.96):
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return p, c - h, c + h


def rows(fn):
    return json.load(open(os.path.join(J, fn)))["rows"]


def pick(R, filt, comp=True, es=(2.0, 4.0, 6.0)):
    k = n = 0
    F, seen = [], set()
    for r in R:          # 같은 조건이 여러 파일에 다시 돌려져 있으면 처음 것만 (같은 seed·궤적 재실행 — 결과 동일 확인됨)
        if r["filter"] == filt and (("comp" in r) == comp) and r["e_mm"] in es and r["e_mm"] not in seen:
            seen.add(r["e_mm"])
            k += r["success"]; n += r["n"]
            if r.get("f_contact_max_med") is not None:
                F.append(r["f_contact_max_med"])
    return k, n, (float(np.mean(F)) if F else None)


def save(fig, name):
    for ext in ("png", "pdf"):
        fig.savefig(os.path.join(HERE, f"{name}.{ext}"), bbox_inches="tight", facecolor="white")
    plt.close(fig)


# ---------------------------------------------------------------- 1. 합성 vs 사람 (손목 보정, 조준 2·4·6 mm 합침)
HUM = rows("insert_human_val_v1.json") + rows("insert_human_gov_val_v1.json") + rows("insert_human_bloommeas_val_v1.json")
SYN = rows("insert_synth_gov_val_v1.json") + rows("insert_synth_bloommeas_val_v1.json")
# 합성 '필터 없음 (trust)' 손목 보정 e2·4·6 = 7·2·0 /30 (insert_bloom_val_v1, exp007 README:681) — json 형식이 달라 직접 적음
METHODS = [
    ("No guide", "none", (9, 90)),
    ("Command guide, funnel v1 (ours)", "ours", None),
    ("Command guide [Bloom'26]", "bloom_funnel_g20", None),
    ("Actual-tip guide, no slow-down", "bloom_funnel_g20_meas", None),
    ("Command guide v1 + slow-down", "ours+gov15", None),
    ("Actual-tip guide + slow-down (ours)", "bloom_funnel_g20_meas+gov15", None),
]
data = []
for lab, key, syn_fixed in METHODS:
    hk, hn, hf = pick(HUM, key)
    sk, sn = syn_fixed if syn_fixed else pick(SYN, key)[:2]
    data.append((lab, (sk, sn), (hk, hn), hf))
    print(f"{lab:36s} synth {sk}/{sn}  human {hk}/{hn}  F {hf}")

fig, (ax, axf) = plt.subplots(1, 2, figsize=(7.0, 2.65), gridspec_kw=dict(width_ratios=[3.1, 1.25], wspace=0.06), sharey=True)
y = np.arange(len(data))[::-1]
for yi, (lab, (sk, sn), (hk, hn), hf) in zip(y, data):
    ps, ls, us = wilson(sk, sn); ph, lh, uh = wilson(hk, hn)
    ax.plot([ps, ph], [yi, yi], color=GRID, lw=3.2, solid_capstyle="round", zorder=1)
    ax.errorbar(ps, yi + 0.13, xerr=[[max(0, ps - ls)], [max(0, us - ps)]], fmt="o", ms=6.5, mfc="white", mec=BLUE, mew=1.8, ecolor=BLUE, elinewidth=1.2, capsize=0, zorder=3)
    ax.errorbar(ph, yi - 0.13, xerr=[[max(0, ph - lh)], [max(0, uh - ph)]], fmt="o", ms=6.5, mfc=ORANGE, mec="white", mew=1.0, ecolor=ORANGE, elinewidth=1.2, capsize=0, zorder=3)
    ax.text(lh - 0.015, yi - 0.13, f"{hk}/{hn}", ha="right", va="center", fontsize=7.5, color=INK2)
    if hf is not None:
        axf.barh(yi, hf, height=0.5, color="#b9b8b1", edgecolor="white")
        axf.text(hf + 0.4, yi, f"{hf:.1f}", va="center", fontsize=7.5, color=INK2)
ax.set_yticks(y); ax.set_yticklabels([d[0] for d in data])
ax.set_xlim(-0.02, 1.04); ax.set_xticks([0, .25, .5, .75, 1]); ax.set_xticklabels(["0", "25", "50", "75", "100"])
ax.set_xlabel("Insertion success (%), aim error 2–6 mm, wrist servo comp.")
ax.grid(axis="x", color=GRID, lw=0.6); ax.set_axisbelow(True)
for s in ("top", "right"):
    ax.spines[s].set_visible(False); axf.spines[s].set_visible(False)
ax.plot([], [], "o", mfc="white", mec=BLUE, mew=1.8, ms=6.5, label="Synthetic operator (n = 90)")
ax.plot([], [], "o", mfc=ORANGE, mec="white", ms=6.5, label="Replayed human reaches (n = 180)")
ax.legend(loc="lower right", bbox_to_anchor=(1.0, 1.0), ncol=2, handletextpad=0.3, columnspacing=1.2)
axf.set_xlabel("Contact force, median (N)"); axf.set_xlim(0, 19)
axf.tick_params(axis="y", length=0); axf.grid(axis="x", color=GRID, lw=0.6); axf.set_axisbelow(True)
save(fig, "fig_gap")

# ---------------------------------------------------------------- 2. 사람 접근 속도 분포
z = np.load(os.path.join(J, "human_reaches_teleop_v1.npz"), allow_pickle=True)
M = json.loads(str(z["meta"]))
vm = np.array([m["v_mean_mm_s"] for m in M]); vp = np.array([m["v_peak_mm_s"] for m in M])
fig, ax = plt.subplots(figsize=(3.4, 2.3))
bins = np.arange(0, 300, 15)
ax.hist(vm, bins=bins, color=BLUE, alpha=0.85, edgecolor="white", linewidth=1.5, label=f"mean speed (median {np.median(vm):.0f} mm/s)")
ax.hist(vp, bins=bins, color=ORANGE, alpha=0.75, edgecolor="white", linewidth=1.5, label=f"peak speed (median {np.median(vp):.0f} mm/s)")
ax.axvline(20, color=INK, lw=1.1, ls="--", label="synthetic operator cap (20 mm/s)")
ax.set_ylim(0, 11)
ax.set_xlabel("Hand-driven tip speed during reach (mm/s)"); ax.set_ylabel("Reaches (of 31)")
ax.legend(loc="upper right")
for s in ("top", "right"):
    ax.spines[s].set_visible(False)
ax.grid(axis="y", color=GRID, lw=0.6); ax.set_axisbelow(True)
save(fig, "fig_speed")
print("speed medians", np.median(vm), np.median(vp), vp.min(), vp.max())

# ---------------------------------------------------------------- 3. 실기 PiPER ε vs 속도 (exp007 README:731-734, hw_runs/20261116)
# 범주형 속도 구간 (같은 축에서 비교 가능한 단위: mm, 편향 뺀 수평 p95)
cats = ["static", "10–30 mm/s", "30–60 mm/s", "> 60 mm/s"]
series = [
    ("Teleop, no comp. (all joints)", ORANGE, [5.2, 10.1, None, 19.4]),
    ("Wrist test, no comp.", BLUE, [5.4, 7.25, None, None], [(5.1, 5.7), (6.8, 7.7), None, None]),
    ("Wrist test, encoder servo comp.", AQUA, [1.2, 1.6, 2.4, None]),
]
fig, ax = plt.subplots(figsize=(3.4, 2.3))
x = np.arange(len(cats))
for i, s in enumerate(series):
    lab, col, vals = s[:3]
    rng = s[3] if len(s) > 3 else [None] * 4
    xs = [xi + (i - 1) * 0.22 for xi, v in zip(x, vals) if v is not None]
    vs = [v for v in vals if v is not None]
    ax.bar(xs, vs, width=0.2, color=col, edgecolor="white", linewidth=1.2, label=lab)
    for xi, v, r in zip(x, vals, rng):
        if v is None:
            continue
        xx = xi + (i - 1) * 0.22
        if r:
            ax.plot([xx, xx], r, color=INK, lw=1.0)
        ax.text(xx, v + 0.5, f"{v:.1f}", ha="center", fontsize=7, color=INK2)
ax.axhline(2.0, color=INK, lw=1.0, ls="--", label="acceptance width 2 mm (assumed)")
ax.set_xticks(x); ax.set_xticklabels(cats)
ax.set_ylabel("Leg-tip error, cmd → actual\nhorizontal p95 (mm)")
ax.set_ylim(0, 22)
ax.legend(loc="upper left", fontsize=7.5)
for s_ in ("top", "right"):
    ax.spines[s_].set_visible(False)
ax.grid(axis="y", color=GRID, lw=0.6); ax.set_axisbelow(True)
save(fig, "fig_eps")
print("done")

# ---------------------------------------------------------------- 4. 오차 예산 예측 vs 관측 (insert_budget_pred_v1.json, exp007 README:609-638)
P_ = json.load(open(os.path.join(J, "insert_budget_pred_v1.json")))
rows_b = P_["rows"]
comps = []
for r in rows_b:
    if str(r["comp"]) not in comps:
        comps.append(str(r["comp"]))
CL = {comps[0]: ("no comp.", INK2), comps[1]: ("joint-6 P+I", ORANGE), comps[2]: ("wrist 3-joint P", BLUE)}
fig, axs = plt.subplots(1, 4, figsize=(7.0, 2.3), gridspec_kw=dict(width_ratios=[1, 1, 1, 1.05], wspace=0.45))
for ax, w in zip(axs[:3], (0.75, 2.0, 4.0)):
    for c in comps:
        R_ = sorted([r for r in rows_b if r["w_mm"] == w and str(r["comp"]) == c], key=lambda r: r["delta_mm"])
        d_ = [r["delta_mm"] for r in R_]
        lab, col = CL[c]
        ps = [wilson(r["success"], r["n"]) for r in R_]
        ax.errorbar(d_, [p[0] for p in ps], yerr=[[p[0] - p[1] for p in ps], [p[2] - p[0] for p in ps]], color=col, lw=1.6, marker="o", ms=3.5,
                    elinewidth=0.8, capsize=0, label=f"observed, {lab}")
        ax.plot(d_, [r["p_pred"] for r in R_], color=col, lw=1.0, ls="--")
    ax.set_title(f"w = {w:g} mm", fontsize=8.5)
    ax.set_ylim(-0.04, 1.06); ax.set_xticks([0, 1, 2, 3, 4]); ax.set_xlabel("hole offset δ (mm)")
    ax.set_yticks([0, .5, 1]); ax.set_yticklabels(["0", "50", "100"] if w == 0.75 else ["", "", ""])
    for s_ in ("top", "right"):
        ax.spines[s_].set_visible(False)
    ax.grid(color=GRID, lw=0.5); ax.set_axisbelow(True)
axs[0].set_ylabel("Success (%)")
ax = axs[3]
for r in rows_b:
    lab, col = CL[str(r["comp"])]
    ax.plot(r["p_pred"], r["success"] / r["n"], "o", ms=3.6, color=col, mec="white", mew=0.5, alpha=0.95)
    if r.get("guaranteed"):
        ax.plot(r["p_pred"], r["success"] / r["n"], "o", ms=7, mfc="none", mec=INK, mew=0.8)
ax.plot([0, 1], [0, 1], color=INK2, lw=0.8)
ax.set_xlim(-0.03, 1.03); ax.set_ylim(-0.03, 1.06)
ax.set_xticks([0, .5, 1]); ax.set_xticklabels(["0", "50", "100"]); ax.set_yticks([0, .5, 1]); ax.set_yticklabels(["0", "50", "100"])
ax.set_xlabel("predicted (%)"); ax.set_ylabel("observed (%)")
s_ = P_["summary"]
ax.set_title(f"45 cond., MAE {100 * s_['mae']:.0f} pp", fontsize=8.5)
ax.text(0.97, 0.05, f"ringed (δ + p95 ≤ w):\n{s_['guaranteed_success']}/{s_['guaranteed_trials']} seated", transform=ax.transAxes, fontsize=7, va="bottom", ha="right", color=INK)
for sp in ("top", "right"):
    ax.spines[sp].set_visible(False)
ax.grid(color=GRID, lw=0.5); ax.set_axisbelow(True)
h, l = axs[1].get_legend_handles_labels()
from matplotlib.lines import Line2D  # noqa: E402
h.append(Line2D([], [], color=INK2, ls="--", lw=1.0)); l.append("predicted from calibration seeds")
fig.legend(h, l, loc="lower center", bbox_to_anchor=(0.5, 1.0), ncol=4, fontsize=7.5)
save(fig, "fig_budget")
print("budget", s_)
