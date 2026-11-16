"""exp004 결과 그림 → experiments/exp004_bc_t1/figures/results.png (실제 summary/episodes 파일에서만 읽음)."""
import csv, json, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
E = os.path.join(ROOT, "experiments", "exp004_bc_t1")
INK, INK2, GRID, SURF = "#0b0b0b", "#52514e", "#e4e3df", "#fcfcfb"
EXPERT, BC = "#eb6834", "#2a78d6"
plt.rcParams.update({"font.family": "Malgun Gothic", "axes.unicode_minus": False, "font.size": 10})


def summ(p):
    return json.load(open(p, encoding="utf-8"))


def wilson(k, n, z=1.96):
    p = k / n; d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d; h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return c - h, c + h


ex = summ(os.path.join(ROOT, "results", "t1", "full_grip20N_n50_20261028-210139", "summary.json"))
h0 = summ(os.path.join(E, "mlp_h3_c16", "eval_heldout_ens", "summary.json"))
h1 = summ(os.path.join(E, "mlp_h3_c16_s1", "eval_heldout_ens", "summary.json"))
val = [(f"{t}", summ(os.path.join(E, r, f"eval_{t}", "summary.json"))) for r, t in
       [("mlp_h3_c16", "val_e1"), ("mlp_h3_c16", "val_e4"), ("mlp_h3_c16", "val_e8"), ("mlp_h3_c16", "val_ens"), ("mlp_h3_c16_s1", "val_ens")]]
val_lbl = ["1스텝 실행", "4스텝", "8스텝", "ensembling\n(학습 seed 0)", "ensembling\n(학습 seed 1)"]

fig, axs = plt.subplots(1, 3, figsize=(15, 4.6), gridspec_kw=dict(width_ratios=[1.1, 1.4, 1.1]), facecolor=SURF)
for ax in axs:
    ax.set_facecolor(SURF)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(GRID)
    ax.tick_params(colors=INK2)
    ax.yaxis.grid(True, color=GRID, lw=0.8); ax.set_axisbelow(True)

# (a) held-out 성공률 + Wilson 95 %
ax = axs[0]
items = [("스크립트 전문가", ex["success"], ex["n"], EXPERT), ("BC 학습 seed 0", h0["success"], h0["n"], BC), ("BC 학습 seed 1", h1["success"], h1["n"], BC)]
for i, (lb, k, n, col) in enumerate(items):
    lo, hi = wilson(k, n)
    ax.bar(i, k / n, 0.55, color=col)
    ax.errorbar(i, k / n, yerr=[[k / n - lo], [hi - k / n]], color=INK2, capsize=5, lw=1.2)
    ax.text(i, hi + 0.03, f"{k}/{n}", ha="center", color=INK, fontweight="bold")
ax.set_xticks(range(3), [x[0] for x in items]); ax.set_ylim(0, 1.1); ax.set_ylabel("성공률 (나사 잠김 & 무손상)", color=INK2)
ax.set_title("held-out 50 seed (100000–100049)\n오차 막대 = Wilson 95 %", color=INK, loc="left", fontsize=11)

# (b) val 실행 방식 비교
ax = axs[1]
for i, ((t, s), lb) in enumerate(zip(val, val_lbl)):
    ax.bar(i, s["success_rate"], 0.55, color=BC if "ens" in t else "#86b6ef")
    ax.text(i, s["success_rate"] + 0.03, f"{s['success']}/{s['n']}", ha="center", color=INK, fontweight="bold")
ax.set_xticks(range(len(val)), val_lbl); ax.set_ylim(0, 1.1)
ax.set_title("설정 선택: val 20 seed, 실행 방식별 (held-out 전에 고정)", color=INK, loc="left", fontsize=11)

# (c) 실패 단계 (held-out)
ax = axs[2]
def fails(path):
    rows = list(csv.DictReader(open(path, encoding="utf-8")))
    ins = sum(r["success"] != "True" and r["engaged"] != "True" for r in rows)
    tw = sum(r["success"] != "True" and r["engaged"] == "True" for r in rows)
    return ins, tw
exr = list(csv.DictReader(open(os.path.join(ROOT, "results", "t1", "full_grip20N_n50_20261028-210139", "episodes.csv"), encoding="utf-8")))
fx = (sum(r["success"] != "True" and r["engaged"] != "True" for r in exr), sum(r["success"] != "True" and r["engaged"] == "True" for r in exr))
f0 = fails(os.path.join(E, "mlp_h3_c16", "eval_heldout_ens", "episodes.csv"))
f1 = fails(os.path.join(E, "mlp_h3_c16_s1", "eval_heldout_ens", "episodes.csv"))
lbs = ["전문가", "BC seed 0", "BC seed 1"]
ins = [fx[0], f0[0], f1[0]]; tw = [fx[1], f0[1], f1[1]]
ax.bar(range(3), ins, 0.55, color="#d03b3b", label="삽입 실패 (나사 미맞물림)", edgecolor=SURF, lw=2)
ax.bar(range(3), tw, 0.55, bottom=ins, color="#fab219", label="맞물렸으나 잠김 실패", edgecolor=SURF, lw=2)
for i in range(3):
    ax.text(i, ins[i] + tw[i] + 0.4, f"{ins[i] + tw[i]}", ha="center", color=INK, fontweight="bold")
ax.set_xticks(range(3), lbs); ax.set_ylabel("실패 에피소드 수 (/50)", color=INK2); ax.set_ylim(0, 18)
ax.legend(frameon=False, loc="upper left", fontsize=9, labelcolor=INK2)
ax.set_title("held-out 실패 단계", color=INK, loc="left", fontsize=11)

fig.tight_layout()
os.makedirs(os.path.join(E, "figures"), exist_ok=True)
out = os.path.join(E, "figures", "results.png")
fig.savefig(out, dpi=130, facecolor=SURF)
print(out)
