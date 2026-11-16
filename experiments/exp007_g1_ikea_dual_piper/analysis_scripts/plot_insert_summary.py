"""다리 꽂기 결과 한 장 요약 (exp007, 2026-11-14). 입력 (읽기만): results/exp007/insert_funnel_val_{main_v1,main_v2,eps_v2,geom_v3,rb_v1}.json
    python plot_insert_summary.py --dir results/exp007 --out results/exp007/figures/insert_funnel_summary_v1.png
전부 시뮬 val 30 seed · 합성 조작자 · 가정 치수 (실물 결과 아님). rb_v1 이 없으면 그 칸은 비워 둔다.
"""
import argparse
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

INK, MUTED, GRID, ORANGE, GRAY = "#1f2328", "#6b7280", "#e5e7eb", "#d9722a", "#6b7280"
plt.rcParams.update({"font.family": "Malgun Gothic", "axes.unicode_minus": False, "font.size": 10, "axes.edgecolor": "#c7cbd1", "axes.labelcolor": MUTED,
                     "xtick.color": MUTED, "ytick.color": MUTED, "axes.titlesize": 10.5, "axes.titleweight": "bold", "axes.titlecolor": INK,
                     "axes.spines.top": False, "axes.spines.right": False, "figure.dpi": 150})
NONE = dict(color=GRAY, marker="o", ls=(0, (4, 2)), lw=2, ms=7, mec="white", mew=1.2)
FUN = dict(color=ORANGE, marker="^", ls="-", lw=2.2, ms=8, mec="white", mew=1.2)
FUN_OLD = dict(color=ORANGE, marker="^", ls=(0, (1, 2)), lw=1.6, ms=6, mec="white", mew=1.0, alpha=0.75)


def load(d, name):
    p = os.path.join(d, name)
    return json.load(open(p, encoding="utf-8")) if os.path.exists(p) else None


def rate(S, **kw):
    """조건에 맞는 요약들의 성공 합 / 에피소드 합 (%)."""
    R = [s for s in S if all(s.get(k) == v for k, v in kw.items())]
    n = sum(r["n"] for r in R)
    return (100.0 * sum(r["success"] for r in R) / n, n) if n else (np.nan, 0)


def style(a, xlabel, ylabel=False):
    a.set_ylim(-4, 104); a.set_yticks([0, 25, 50, 75, 100]); a.grid(color=GRID, lw=0.6); a.set_xlabel(xlabel)
    if ylabel:
        a.set_ylabel("꽂기 성공 (%)")


def lab(a, x, y, s, col, dy=8, ha="left"):
    a.annotate(s, xy=(x, y), xytext=(6 if ha == "left" else -6, dy), textcoords="offset points", color=col, fontsize=9, ha=ha, fontweight="bold")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    M1, M2, EP, GE, RB = (load(a.dir, f"insert_funnel_val_{n}.json") for n in ("main_v1", "main_v2", "eps_v2", "geom_v3", "rb_v1"))
    fig, ax = plt.subplots(2, 3, figsize=(15.5, 8.6))

    # (1) 조준 오차 — 네 조건 (잡는 높이 × 손목 마찰) 합, 120 회씩
    p = ax[0, 0]
    es = [0, 1, 2, 3, 4, 6, 8, 12]
    y_n = [rate(M2["conditions"], method="none_careful", e_mm=e)[0] for e in es]
    y_f = [rate(M2["conditions"], method="funnel_trust", e_mm=e)[0] for e in es]
    y_o = [rate(M1["conditions"], method="funnel_trust", e_mm=e)[0] for e in es]
    p.plot(es, y_n, **NONE); p.plot(es, y_o, **FUN_OLD); p.plot(es, y_f, **FUN)
    lab(p, 4, y_n[4], "필터 없음", GRAY, dy=6); lab(p, 8, y_f[6], "깔때기 필터 (수정 뒤)", ORANGE, dy=9); lab(p, 8, y_o[6], "수정 전 (벽에서 섬)", ORANGE, dy=-18, ha="right")
    p.set_xticks(es); style(p, "조작자의 조준 오차 (mm)", True)
    p.set_title("① 조준이 틀려도 꽂히는가\n스터드 16 mm · 네 조건 합 (점마다 120 회)", loc="left")

    # (2) 잡는 높이·손목 마찰별 (깔때기, 수정 뒤)
    p = ax[0, 1]
    conds = [(0.075, None, "75 mm · 마찰 0.3", "-", "s"), (0.075, 0.03, "75 mm · 마찰 0.03", "-", "D"), (0.155, 0.03, "155 mm · 마찰 0.03", "-", "v"), (0.155, None, "155 mm · 마찰 0.3", (0, (4, 2)), "o")]
    for g, w, name, ls, mk in conds:
        y = [rate(M2["conditions"], method="funnel_trust", e_mm=e, grasp=g, wrist=w)[0] for e in es]
        worst = (g, w) == (0.155, None)
        p.plot(es, y, color=ORANGE if not worst else "#8a4a1c", marker=mk, ls=ls, lw=1.8, ms=6, mec="white", mew=1.0, label=name)
    p.set_xticks(es); style(p, "조작자의 조준 오차 (mm)")
    p.legend(title="잡는 높이 · 손목 마찰 (N·m)", loc="lower left", frameon=False, fontsize=9, title_fontsize=9)
    p.set_title("② 어떤 조건에서 나빠지는가 (깔때기 필터)\n다리를 멀리 잡고 손목 마찰이 크면 다리 끝이 ± 4–5 mm 어긋남", loc="left")

    # (3) 깔때기 중심 (구멍 축 추정) 오차
    p = ax[0, 2]
    xs = [0, 1, 2, 3]
    y = [rate(M2["conditions"], method="funnel_trust", e_mm=4)[0]] + [rate(EP["conditions"], eps_mm=k)[0] for k in (1, 2, 3)]
    for g, w, name, ls, mk in conds:
        yc = [rate(M2["conditions"], method="funnel_trust", e_mm=4, grasp=g, wrist=w)[0]] + [rate(EP["conditions"], eps_mm=k, grasp=g, wrist=w)[0] for k in (1, 2, 3)]
        p.plot(xs, yc, color="#c7cbd1", lw=1.0, marker="o", ms=3.5)
    p.plot(xs, y, **FUN)
    for x_, y_ in zip(xs, y):
        p.annotate(f"{y_:.0f}", xy=(x_, y_), xytext=(0, 9), textcoords="offset points", ha="center", color=INK, fontsize=9)
    p.set_xticks(xs); style(p, "깔때기 중심이 실제 구멍 축에서 틀린 거리 (mm)")
    p.set_title("③ 구멍 위치를 얼마나 정확히 알아야 하는가\n조준 오차 4 mm · 굵은 선 = 네 조건 합, 가는 선 = 조건별", loc="left")

    # (4)(5) 입구가 받아 주는 폭 (나사부 40 mm 가정)
    li = {"plug40_tight": 0.75, "plug40": 2.0, "plug40_loose": 4.0}
    for p, e, ttl in ((ax[1, 0], 0, "④ 구멍이 빡빡할 때 · 조준 오차 0 (점마다 60 회)\n깔때기가 오히려 불리 — 관 반경 1 mm 가 구멍 여유보다 큼"),
                      (ax[1, 1], 4, "⑤ 구멍이 빡빡할 때 · 조준 오차 4 mm (점마다 60 회)\n구멍 여유가 2 mm 이상이면 깔때기가 유리")):
        xs = [li[g] for g in ("plug40_tight", "plug40", "plug40_loose")]
        y_n = [rate(GE["conditions"], geom=g, method="none_careful", e_mm=e)[0] for g in ("plug40_tight", "plug40", "plug40_loose")]
        y_f = [rate(GE["conditions"], geom=g, method="funnel_trust", e_mm=e)[0] for g in ("plug40_tight", "plug40", "plug40_loose")]
        p.plot(xs, y_n, **NONE); p.plot(xs, y_f, **FUN)
        if e == 0:
            lab(p, xs[0], y_n[0], "필터 없음", GRAY, dy=-18); lab(p, xs[0], y_f[0], "깔때기 필터", ORANGE, dy=-18)
        else:
            lab(p, xs[2], y_n[2], "필터 없음", GRAY, dy=8, ha="right"); lab(p, xs[2], y_f[2], "깔때기 필터", ORANGE, dy=-18, ha="right")
        p.set_xticks(xs); p.set_xticklabels(["0.75", "2", "4"]); p.set_xlim(0.4, 4.4)
        style(p, "구멍 여유 = 틈 + 모따기 (mm)", p is ax[1, 0])
        p.set_title(ttl, loc="left")

    # (6) 관 반경
    p = ax[1, 2]
    if RB is not None:
        rbs = [0.3, 0.5, 1.0]
        for e, st, name in ((0, dict(FUN), "조준 오차 0"), (4, dict(FUN, ls=(0, (4, 2)), marker="s"), "조준 오차 4 mm")):
            y = [rate(RB["conditions"], geom="plug40_tight", rb_mm=r, e_mm=e)[0] for r in (0.3, 0.5)] + [rate(GE["conditions"], geom="plug40_tight", method="funnel_trust", e_mm=e)[0]]
            p.plot(rbs, y, label=name, **st)
        yn = rate(GE["conditions"], geom="plug40_tight", method="none_careful", e_mm=0)[0]
        p.axhline(yn, color=GRAY, lw=1.2, ls=(0, (4, 2)))
        p.annotate(f"필터 없음 · 조준 오차 0: {yn:.0f} %", xy=(1.0, yn), xytext=(0, 5), textcoords="offset points", ha="right", color=GRAY, fontsize=9)
        p.set_xticks(rbs); p.legend(loc="center right", frameon=False, fontsize=9)
        style(p, "깔때기 관 반경 r_b (mm)")
        p.set_title("⑥ 관을 좁히면 빡빡한 구멍에서 나아지는가\n나사부 40 mm · 구멍 여유 0.75 mm (점마다 60 회)", loc="left")
    else:
        p.axis("off")

    fig.suptitle("다리 꽂기 시뮬 결과 요약 — 깔때기 필터 (가상 가이드) 를 켰을 때와 껐을 때", x=0.012, ha="left", fontsize=13.5, fontweight="bold", color=INK)
    fig.text(0.012, 0.008, "시뮬 val 30 seed (810000–810029) · 합성 조작자 (사람 데이터 아님) · 치수·서보 값은 가정 (실측 아님) — 실물 결과가 아님. "
             "필터 없음 = 맞추고 내려감, 깔때기 필터 = 곧게 내려감.", fontsize=8.5, color=MUTED)
    fig.tight_layout(rect=(0, 0.025, 1, 0.955), w_pad=2.0, h_pad=2.2)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    fig.savefig(a.out); plt.close(fig)
    print("saved", a.out, "rb:", RB is not None)
