"""설명서 기반 치수 꽂기 평가 그림 (exp007, 2026-11-14). 입력 (읽기만): results/exp007/insert_funnel_val_manual_v1.json
    python plot_insert_manual.py --json results/exp007/insert_funnel_val_manual_v1.json --out results/exp007/figures/insert_funnel_val_manual_v1.png
행 = 손목 마찰, 열 = 설명서에 없는 값 (구멍이 받아 주는 폭) 의 세 수준. 선 = 손목 보정 없음 / joint6 비례+적분 / 손목 세 관절 비례.
"""
import argparse
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

BLUE, INK, MUTED, GRID, ORANGE, GRAY = "#2f6fd0", "#1f2328", "#6b7280", "#e5e7eb", "#d9722a", "#6b7280"
plt.rcParams.update({"font.family": "Malgun Gothic", "axes.unicode_minus": False, "font.size": 10, "axes.edgecolor": "#c7cbd1", "axes.labelcolor": MUTED,
                     "xtick.color": MUTED, "ytick.color": MUTED, "axes.titlesize": 10.5, "axes.titleweight": "bold", "axes.titlecolor": INK,
                     "axes.spines.top": False, "axes.spines.right": False, "figure.dpi": 150})
FITS = [("manual52_loose", "받는 폭 4 mm (헐거움)"), ("manual52", "받는 폭 2 mm"), ("manual52_tight", "받는 폭 0.75 mm (빡빡함)")]
SERIES = [(None, GRAY, "o", "손목 보정 없음"), ([5], ORANGE, "^", "joint6 비례+적분"), ([3, 4, 5], BLUE, "s", "손목 세 관절 비례")]
E = [0, 4, 8]


def find(S, geom, wrist, joints, e):
    for s in S:
        if s["geom"] == geom and s["wrist"] == wrist and s["e_mm"] == e and (s.get("comp") or {}).get("joints") == joints:
            return s
    raise KeyError((geom, wrist, joints, e))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--json", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    S = json.load(open(a.json, encoding="utf-8"))["conditions"]
    fig, ax = plt.subplots(2, 3, figsize=(14.5, 8.2), sharey=True)
    for r, (w, wname) in enumerate(((None, "손목 마찰 0.3 N·m (모델 값)"), (0.03, "손목 마찰 0.03 N·m"))):
        for c, (geom, gname) in enumerate(FITS):
            p = ax[r, c]
            # 선으로 그리면 세 계열이 100 % 에서 겹쳐 숫자가 안 읽힘 → 조준 오차마다 막대 3 개 (막대 위 숫자 = 30 회 중 횟수)
            for k, (joints, col, mk, nm) in enumerate(SERIES):
                n_ok = [find(S, geom, w, joints, e)["success"] for e in E]
                xs = [i + (k - 1) * 0.27 for i in range(len(E))]
                p.bar(xs, [100.0 * v / 30 for v in n_ok], width=0.25, color=col, edgecolor="white", linewidth=1.2, label=nm)
                for x_, v in zip(xs, n_ok):
                    p.text(x_, 100.0 * v / 30 + 2, str(v), ha="center", va="bottom", fontsize=8.5, color=INK)
            p.set_xticks(range(len(E))); p.set_xticklabels([str(e) for e in E]); p.set_xlim(-0.6, len(E) - 0.4); p.set_ylim(0, 116); p.set_yticks([0, 25, 50, 75, 100])
            p.grid(axis="y", color=GRID, lw=0.6); p.set_axisbelow(True)
            p.set_title((f"{wname}\n" if c == 0 else "\n") + gname, loc="left")
            if r == 1:
                p.set_xlabel("조작자의 조준 오차 (mm)")
            if c == 0:
                p.set_ylabel("꽂기 성공 (%, 막대 위 숫자 = 30 회 중 횟수)")
    h, l = ax[0, 0].get_legend_handles_labels()
    fig.legend(h, l, loc="upper right", bbox_to_anchor=(0.995, 0.955), ncol=3, frameon=False, fontsize=9.5)
    fig.suptitle("설명서만 보고 잡은 치수로 꽂기 — 설명서에 없는 '구멍이 받아 주는 폭' 에 따라 어떻게 갈리는가", x=0.012, ha="left", fontsize=13.5, fontweight="bold", color=INK)
    fig.text(0.012, 0.008, "시뮬 val 30 seed (810000–810029) · 치수 = 조립 설명서 그림 + 제품 페이지에서 추정 (나사부 지름 52 mm · 다리 지름 38 mm · 구멍 중심 모서리에서 32 mm · 상판 1.0 kg · 다리 0.14 kg) · "
             "깔때기 필터 + 곧게 내려감 · 합성 조작자 — 실물 결과가 아님", fontsize=8.5, color=MUTED)
    fig.tight_layout(rect=(0, 0.025, 1, 0.925), w_pad=1.5, h_pad=1.5)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    fig.savefig(a.out); plt.close(fig)
    print("saved", a.out)
