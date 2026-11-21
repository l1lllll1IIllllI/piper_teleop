"""공개 G1 IKEA 챌린지 데이터: 오른팔 '명령 vs 실제' 손끝 어긋남 (2026-11-18).
입력: ~/casil/results/exp007/g1_tracking_gap_v1.json (g1_tracking_gap.py). 허리는 실제값으로 두고 오른팔 관절만 명령값으로 바꾼 FK 차이.
    ~/casil_env/bin/python make_g1_gap.py  → fig_g1_gap_ko.png
"""
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import font_manager  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
d = json.load(open(os.path.expanduser("~/casil/results/exp007/g1_tracking_gap_v1.json")))
font_manager.fontManager.addfont("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
plt.rcParams.update({"font.family": "Noto Sans CJK JP", "font.size": 9, "savefig.dpi": 300, "axes.edgecolor": "#52514e",
                     "xtick.color": "#52514e", "ytick.color": "#52514e"})
BLUE, ORANGE, INK, GRID = "#2a78d6", "#eb6834", "#1b1b1a", "#e4e3df"

fig, (a1, a2) = plt.subplots(1, 2, figsize=(7.4, 2.9), gridspec_kw=dict(width_ratios=[1, 1.25], wspace=0.32))
rows = [("집기\n(빈 손)", d["by_task"]["pick"]), ("꽂기\n(다리 쥠)", d["insert_grip_closed"]), ("조이기\n(다리 쥠)", d["tighten_grip_closed"])]
x = range(len(rows))
a1.bar([i - 0.19 for i in x], [r["arm_err_mm_med"] for _, r in rows], 0.36, color=BLUE, label="중앙값")
a1.bar([i + 0.19 for i in x], [r["arm_err_mm_p90"] for _, r in rows], 0.36, color=ORANGE, label="상위 10 % 경계")
for i, (_, r) in enumerate(rows):
    a1.text(i - 0.19, r["arm_err_mm_med"] + 1, f"{r['arm_err_mm_med']:.0f}", ha="center", fontsize=8, color=INK)
    a1.text(i + 0.19, r["arm_err_mm_p90"] + 1, f"{r['arm_err_mm_p90']:.0f}", ha="center", fontsize=8, color=INK)
a1.set_xticks(list(x)); a1.set_xticklabels([n for n, _ in rows])
a1.set_ylabel("명령과 실제 손끝 거리 (mm)"); a1.set_title("동작별", fontsize=10, color=INK)
a1.axhline(2, color=INK, lw=0.8, ls="--")
a1.annotate("나사가 물리는\n허용 폭 2 mm\n(시뮬 임시값)", xy=(0.5, 2), xytext=(0.5, 27), ha="center", fontsize=7, color=INK,
            arrowprops=dict(arrowstyle="->", color=INK, lw=0.7))
a1.legend(frameon=False, fontsize=7.5, loc="upper left")

S = d["by_speed_insert_tighten"][:-1]             # 400 mm/s 이상은 표본 144 개라 뺌
v = [r["v_mm_s_med"] for r in S]
a2.plot(v, [r["arm_err_mm_med"] for r in S], color=BLUE, marker="o", ms=4, lw=1.6, label="중앙값")
a2.plot(v, [r["arm_err_mm_p90"] for r in S], color=ORANGE, marker="o", ms=4, lw=1.6, label="상위 10 % 경계")
a2.set_xscale("log"); a2.set_xlabel("명령한 손끝 속도 (mm/s, 꽂기·조이기 구간)")
a2.set_title("손이 빠를수록 더 어긋남", fontsize=10, color=INK)
a2.legend(frameon=False, fontsize=7.5, loc="upper left")
for ax in (a1, a2):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.grid(axis="y", color=GRID, lw=0.5); ax.set_axisbelow(True); ax.set_ylim(0, 62)
fig.suptitle(f"공개 G1 IKEA 조립 원격조작 {d['n_episodes']}회: 오른팔 명령 손끝 vs 실제 손끝", fontsize=10.5, y=1.02)
fig.savefig(os.path.join(HERE, "fig_g1_gap_ko.png"), bbox_inches="tight", facecolor="white")
print("done")
