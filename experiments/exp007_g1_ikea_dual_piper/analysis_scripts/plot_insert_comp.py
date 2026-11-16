"""엔코더 기준 서보 보정 평가 그림 (exp007, 2026-11-14). 입력 (읽기만): results/exp007/insert_funnel_val_comp_v1.json
    python plot_insert_comp.py --json results/exp007/insert_funnel_val_comp_v1.json --out results/exp007/figures/insert_funnel_val_comp_v1.png
행 = 손목 마찰. 열 = 조준 오차별 성공 (보정 없음 / joint6 비례+적분 / 손목 세 관절 비례) · 다른 조건에서 보정 유무 · 보정 값의 민감도.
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
J6 = dict(joints=[5], kp=4.0, ki=5.0, lim_deg=4.0)
WR = dict(joints=[3, 4, 5], kp=4.0, ki=0.0, lim_deg=4.0)
CAM = dict(axes="both", bias_mm=0.0)


def find(S, wrist, comp=None, e=4, eps=0, geom="stud16", grasp=0.155, method="funnel_trust", cam=None):
    """comp·cam: None = 없음, dict = 그 값과 같은 조건 (comp 는 전체 일치, cam 은 axes·bias_mm 만)."""
    for s in S:
        if (s["wrist"], s["e_mm"], s["eps_mm"], s["geom"], s["method"]) != (wrist, e, eps, geom, method) or abs(s["grasp"] - grasp) > 1e-9:
            continue
        if (comp is None) != ("comp" not in s) or (cam is None) != ("cam" not in s):
            continue
        if comp is not None and {k: s["comp"].get(k, 0.0 if k in ("kp", "noise_deg") else 0 if k == "delay" else None) for k in ("joints", "kp", "ki", "lim_deg", "delay", "noise_deg")} != \
                dict(dict(delay=0, noise_deg=0.0), **comp):
            continue
        if cam is not None and any(s["cam"][k] != v for k, v in cam.items()):
            continue
        return s
    raise KeyError((wrist, comp, e, eps, geom, grasp, method, cam))


def pct(s):
    return 100.0 * s["success"] / s["n"]


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--json", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    S = json.load(open(a.json, encoding="utf-8"))["conditions"]
    fig, ax = plt.subplots(2, 3, figsize=(17.5, 8.8), gridspec_kw=dict(width_ratios=[1, 1.9, 1.5]))
    E = [0, 2, 4, 6, 8, 12]
    PAIRS = [("필터 없이\n맞추고 내려감\n조준 2 mm", dict(method="none_careful", e=2)), ("낮게 잡음\n(75 mm)", dict(grasp=0.075)),
             ("구멍 위치\n3 mm 틀림", dict(eps=3)), ("3 mm 틀림\n+ 카메라\n2 대", dict(eps=3, cam=CAM)),
             ("+ 카메라 2 대\n(치우침\n1 mm)", dict(eps=3, cam=dict(CAM, bias_mm=1.0))), ("+ 카메라\n1 대", dict(eps=3, cam=dict(axes="tangential", bias_mm=0.0))),
             ("나사부 40\n받는 폭\n2 mm", dict(geom="plug40")), ("나사부 40\n받는 폭\n0.75 mm", dict(geom="plug40_tight")),
             ("받는 폭\n0.75 mm\n조준 0", dict(geom="plug40_tight", e=0))]
    SENS = [("기본\n비례 4\n적분 5", dict()), ("적분만\n(10)", dict(kp=0.0, ki=10.0)), ("비례만\n(4)", dict(ki=0.0)), ("센 값\n비례 8\n적분 10", dict(kp=8.0, ki=10.0)),
            ("읽기\n20 ms\n늦음", dict(delay=2)), ("읽기\n50 ms\n늦음", dict(delay=5)), ("읽기 잡음\n0.05°", dict(noise_deg=0.05)), ("한도\n2°", dict(lim_deg=2.0))]
    for r, (w, wname) in enumerate(((None, "손목 마찰 0.3 N·m (모델 값)"), (0.03, "손목 마찰 0.03 N·m"))):
        p = ax[r, 0]
        for comp, col, mk, nm in ((None, GRAY, "o", "보정 없음"), (J6, ORANGE, "^", "joint6 비례+적분"), (WR, BLUE, "s", "손목 세 관절 비례")):
            y = [pct(find(S, w, comp=comp, e=e)) for e in E]
            p.plot(E, y, color=col, marker=mk, lw=2.2, ms=7.5, mec="white", mew=1.2, label=nm, zorder=3 if comp else 2)
        p.set_xticks(E); p.set_xlim(-0.6, 12.6)
        p.set_xlabel("조작자의 조준 오차 (mm)"); p.set_ylabel("꽂기 성공 (%, 30 회 중)")
        p.set_title(f"{wname}\n깔때기 필터 + 곧게 내려감", loc="left")
        p = ax[r, 1]
        x = np.arange(len(PAIRS))
        v0 = [pct(find(S, w, comp=None, **kw)) for _, kw in PAIRS]
        v1 = [pct(find(S, w, comp=J6, **kw)) for _, kw in PAIRS]
        p.bar(x - 0.2, v0, width=0.36, color=GRAY, edgecolor="white", linewidth=1.5)
        p.bar(x + 0.2, v1, width=0.36, color=ORANGE, edgecolor="white", linewidth=1.5)
        for i in range(len(PAIRS)):
            p.text(i - 0.2, v0[i] + 2, f"{v0[i]:.0f}", ha="center", va="bottom", fontsize=8.5, color=MUTED)
            p.text(i + 0.2, v1[i] + 2, f"{v1[i]:.0f}", ha="center", va="bottom", fontsize=9, color=INK, fontweight="bold")
        p.set_xticks(x); p.set_xticklabels([b[0] for b in PAIRS], fontsize=8, color=INK)
        p.set_xlim(-0.6, len(PAIRS) - 0.4)
        p.set_title("\n다른 조건에서 — 회색 = 보정 없음, 주황 = joint6 비례+적분 (따로 적지 않으면 조준 4 mm)", loc="left")
        p = ax[r, 2]
        v = [pct(find(S, w, comp=dict(J6, **kw))) for _, kw in SENS]
        p.bar(range(len(SENS)), v, width=0.62, color=ORANGE, edgecolor="white", linewidth=1.5)
        for i, y in enumerate(v):
            p.text(i, y + 2, f"{y:.0f}", ha="center", va="bottom", fontsize=9, color=INK, fontweight="bold")
        lo = pct(find(S, w, comp=None))
        p.axhline(lo, color=GRAY, lw=1.2, ls=(0, (4, 2)))
        p.set_xticks(range(len(SENS))); p.set_xticklabels([b[0] for b in SENS], fontsize=8, color=INK)
        p.set_xlim(-0.6, len(SENS) - 0.4)
        p.set_title(f"\n보정 값을 바꿨을 때 (joint6, 조준 4 mm) · 점선 = 보정 없음 {lo:.0f}", loc="left")
        for p in ax[r]:
            p.set_ylim(-4, 114); p.set_yticks([0, 25, 50, 75, 100]); p.grid(axis="y", color=GRID, lw=0.6); p.set_axisbelow(True)
    h, l = ax[0, 0].get_legend_handles_labels()
    fig.legend(h, l, loc="upper right", bbox_to_anchor=(0.995, 0.965), ncol=3, frameon=False, fontsize=9.5)
    fig.suptitle("엔코더 값으로 손목 명령을 보정했을 때 — 손목이 명령을 느리게 따라오는 문제를 없애면 꽂기가 얼마나 되는가", x=0.01, ha="left", fontsize=13.5, fontweight="bold", color=INK)
    fig.text(0.01, 0.008, "시뮬 val 30 seed (810000–810029) · 스터드 16 mm 가정 (따로 적은 것 제외) · 잡는 높이 약 155 mm · 깔때기 필터 + 곧게 내려감 · 보정 = 보내는 관절 명령에 '명령과 엔코더 값의 차이' 의 비례·적분을 더함 · "
             "합성 조작자 · 서보·마찰은 모델 값 — 실물 결과가 아님", fontsize=8.5, color=MUTED)
    fig.tight_layout(rect=(0, 0.025, 1, 0.925), w_pad=2.0, h_pad=2.0)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    fig.savefig(a.out); plt.close(fig)
    print("saved", a.out)
