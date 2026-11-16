"""eval_insert_funnel.py 결과 그림 (exp007, 2026-11-14). 입력: results/exp007/insert_funnel_val_{main,geom}_v*.json (읽기만).
    python plot_insert_funnel.py --main results/exp007/insert_funnel_val_main_v2.json --geom results/exp007/insert_funnel_val_geom_v2.json --out_dir results/exp007/figures
v1 = 필터가 QP 만 쓰던 때 (곧게 내려오는 명령이 윗벽에서 서는 결함), v2 = 작업공간 사영을 넣은 뒤. 그림은 입력 JSON 과 같은 이름으로 저장.
"""
import argparse
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

BLUE, INK, MUTED, GRID, ORANGE, GRAY = "#2f6fd0", "#1f2328", "#6b7280", "#e5e7eb", "#d9722a", "#6b7280"
plt.rcParams.update({"font.family": "Malgun Gothic", "axes.unicode_minus": False, "font.size": 10, "axes.edgecolor": "#c7cbd1", "axes.labelcolor": MUTED,
                     "xtick.color": MUTED, "ytick.color": MUTED, "axes.titlesize": 10.5, "axes.titleweight": "bold", "axes.titlecolor": INK,
                     "axes.spines.top": False, "axes.spines.right": False, "figure.dpi": 150})
# 색만으로 구분하지 않게 표식 모양·선 모양도 다르게
STYLE = {"none_careful": dict(color=GRAY, marker="o", ls=(0, (4, 2)), label="필터 없음 · 맞추고 내려감"),
         "funnel_careful": dict(color=BLUE, marker="s", ls="-", label="깔때기 필터 · 맞추고 내려감"),
         "funnel_trust": dict(color=ORANGE, marker="^", ls="-", label="깔때기 필터 · 곧게 내려감")}
SRC = "시뮬 val 30 seed (810000–810029) · 합성 조작자 (사람 데이터 아님) · 치수·서보 값은 가정 (실측 아님)"


def pick(S, **kw):
    R = [s for s in S if all(s[k] == v for k, v in kw.items())]
    return sorted(R, key=lambda s: s["e_mm"])


def wrist_name(w):
    return "손목 마찰 0.3 N·m (모델 값)" if w is None else f"손목 마찰 {w:g} N·m"


def lead_in(geoms, g):
    u = dict(clearance=0.0005, hole_chamfer=0.0015); u.update({k: v for k, v in geoms[g].items() if k in u})
    return 1000 * (u["clearance"] + u["hole_chamfer"])


def fig_main(J, out):
    S = J["conditions"]
    cols = [(w, g) for g in (0.155, 0.075) for w in (None, 0.03)]
    fig, ax = plt.subplots(2, 4, figsize=(16.5, 7.6), sharex=True)
    li = lead_in(J["geoms"], "stud16")
    for c, (w, g) in enumerate(cols):
        a0, a1 = ax[0, c], ax[1, c]
        for m, st in STYLE.items():
            R = pick(S, geom="stud16", wrist=w, grasp=g, method=m, eps_mm=0)
            if not R:
                continue
            x = [r["e_mm"] for r in R]
            kw = dict(color=st["color"], marker=st["marker"], ls=st["ls"], lw=2, ms=7, mec="white", mew=1.2)
            a0.plot(x, [100 * r["success"] / r["n"] for r in R], label=st["label"], **kw)
            a1.plot(x, [np.nan if r["tip_lat_at_mouth_med"] is None else r["tip_lat_at_mouth_med"] for r in R], **kw)
        a0.set_ylim(-4, 104); a0.set_yticks([0, 25, 50, 75, 100]); a0.grid(color=GRID, lw=0.6)
        a0.set_title(f"잡는 높이 {1000 * g:.0f} mm · {wrist_name(w)}", loc="left")
        a1.axhline(li, color=INK, lw=0.9, ls=(0, (4, 3)))
        a1.plot([0, 12], [0, 12], color="#c7cbd1", lw=0.9)
        a1.set_ylim(0, 13); a1.grid(color=GRID, lw=0.6); a1.set_xlabel("조작자의 조준 오차 (mm)"); a1.set_xticks([0, 2, 4, 6, 8, 12])
        if c == 0:
            a0.set_ylabel("꽂기 성공 (%, 30 회 중)"); a1.set_ylabel("입구에 올 때 실제 다리 끝의 옆 어긋남, 중앙 (mm)")
            a1.annotate(f"구멍 틈 + 모따기 {li:.0f} mm", xy=(12, li), xytext=(-2, 4), textcoords="offset points", ha="right", color=MUTED, fontsize=8.5)
            a1.annotate("조준 오차 그대로", xy=(9.5, 9.5), xytext=(-6, 6), textcoords="offset points", ha="right", color=MUTED, fontsize=8.5)
    hd, lb = ax[0, 0].get_legend_handles_labels()
    fig.legend(hd, lb, loc="upper right", bbox_to_anchor=(0.995, 0.995), ncol=3, frameon=False, fontsize=9.5)
    fig.suptitle("다리 꽂기: 조준 오차별 성공률과 입구에서의 어긋남 — 깔때기 필터 유무 (시뮬 기존 치수: 스터드 지름 16 mm)", x=0.012, ha="left", fontsize=12.5, fontweight="bold", color=INK)
    fig.text(0.012, 0.008, SRC + f" · 필터 작업공간 사영 {'켬 (v2)' if J.get('funnel', {}).get('cart_slide') else '없음 (v1)'}", fontsize=8, color=MUTED)
    fig.tight_layout(rect=(0, 0.025, 1, 0.955), w_pad=1.6, h_pad=1.6)
    fig.savefig(out); plt.close(fig)
    print("saved", out)


def fig_geom(J, out):
    S = J["conditions"]
    names = {"plug40_tight": "빡빡함", "plug40": "기존 틈·모따기", "plug40_loose": "헐거움"}
    fig, ax = plt.subplots(2, 3, figsize=(13.2, 7.4), sharex=True, sharey=True)
    for r_, w in enumerate((None, 0.03)):
        for c, g in enumerate(("plug40_tight", "plug40", "plug40_loose")):
            a = ax[r_, c]
            for m in ("none_careful", "funnel_trust"):
                st = STYLE[m]
                R = pick(S, geom=g, wrist=w, method=m, eps_mm=0)
                a.plot([r["e_mm"] for r in R], [100 * r["success"] / r["n"] for r in R], color=st["color"], marker=st["marker"], ls=st["ls"], lw=2, ms=7,
                       mec="white", mew=1.2, label=st["label"])
            a.set_ylim(-4, 104); a.set_yticks([0, 25, 50, 75, 100]); a.set_xticks([0, 2, 4, 8]); a.grid(color=GRID, lw=0.6)
            a.set_title(f"{names[g]} (틈 + 모따기 {lead_in(J['geoms'], g):.2g} mm)\n{wrist_name(w)}", loc="left", fontsize=9.5)
            if r_ == 1:
                a.set_xlabel("조작자의 조준 오차 (mm)")
            if c == 0:
                a.set_ylabel("꽂기 성공 (%, 30 회 중)")
    hd, lb = ax[0, 0].get_legend_handles_labels()
    fig.legend(hd, lb, loc="upper right", bbox_to_anchor=(0.995, 0.955), ncol=2, frameon=False, fontsize=9.5)
    fig.suptitle("다리 꽂기: 나사부 지름 40 mm 가정에서 틈·모따기를 바꿨을 때 (40 mm 는 공개 영상에서 거칠게 잰 값, 잡는 높이 155 mm)", x=0.012, ha="left", fontsize=12.5, fontweight="bold", color=INK)
    fig.text(0.012, 0.008, SRC + f" · 필터 작업공간 사영 {'켬 (v2)' if J.get('funnel', {}).get('cart_slide') else '없음 (v1)'}", fontsize=8, color=MUTED)
    fig.tight_layout(rect=(0, 0.025, 1, 0.92), w_pad=1.6, h_pad=1.6)
    fig.savefig(out); plt.close(fig)
    print("saved", out)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--main")
    ap.add_argument("--geom")
    ap.add_argument("--out_dir", required=True)
    a = ap.parse_args()
    os.makedirs(a.out_dir, exist_ok=True)
    png = lambda p: os.path.join(a.out_dir, os.path.splitext(os.path.basename(p))[0] + ".png")      # 그림 이름 = 입력 JSON 이름 (v1·v2 구분)
    if a.main:
        fig_main(json.load(open(a.main, encoding="utf-8")), png(a.main))
    if a.geom:
        fig_geom(json.load(open(a.geom, encoding="utf-8")), png(a.geom))
