"""손목 카메라 + 깔때기 CBF 평가 그림 (exp007, 2026-11-14). 입력 (읽기만): results/exp007/insert_funnel_val_cam_v1.json
    python plot_insert_camera.py --json results/exp007/insert_funnel_val_cam_v1.json --out results/exp007/figures/insert_funnel_val_cam_v1.png
행 = 손목 마찰, 열 = 카메라 치우침 / 프레임 잡음 / 카메라 구성. 기준선 2 개: 카메라 없이 구멍 위치가 3 mm 틀린 경우, 구멍 위치를 정확히 아는 경우.
"""
import argparse
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

INK, MUTED, GRID, ORANGE, GRAY = "#1f2328", "#6b7280", "#e5e7eb", "#d9722a", "#6b7280"
plt.rcParams.update({"font.family": "Malgun Gothic", "axes.unicode_minus": False, "font.size": 10, "axes.edgecolor": "#c7cbd1", "axes.labelcolor": MUTED,
                     "xtick.color": MUTED, "ytick.color": MUTED, "axes.titlesize": 10.5, "axes.titleweight": "bold", "axes.titlecolor": INK,
                     "axes.spines.top": False, "axes.spines.right": False, "figure.dpi": 150})
DEF = dict(sigma_mm=0.5, bias_mm=0.0, delay=2, occl_mm=5.0, axes="both")


def find(S, wrist, e=4, eps=3, cam=None):
    """cam=None: 카메라 없는 조건. dict: 기본값 (DEF) 에서 바꾼 것만."""
    for s in S:
        if s["wrist"] != wrist or s["e_mm"] != e or s["eps_mm"] != eps:
            continue
        if cam is None:
            if "cam" not in s:
                return s
        elif "cam" in s and all(s["cam"].get(k) == v for k, v in dict(DEF, **cam).items()):
            return s
    raise KeyError((wrist, e, eps, cam))


def pct(s):
    return 100.0 * s["success"] / s["n"]


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--json", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    S = json.load(open(a.json, encoding="utf-8"))["conditions"]
    fig, ax = plt.subplots(2, 3, figsize=(15.5, 8.4), gridspec_kw=dict(width_ratios=[1, 1, 1.5]))
    for r, (w, wname) in enumerate(((None, "손목 마찰 0.3 N·m (모델 값)"), (0.03, "손목 마찰 0.03 N·m"))):
        lo, hi = pct(find(S, w, eps=3)), pct(find(S, w, eps=0))

        def refs(p, label):
            p.axhline(hi, color=INK, lw=1.0, ls=(0, (1, 2)))
            p.axhline(lo, color=GRAY, lw=1.2, ls=(0, (4, 2)))
            if label:                                   # 값만 축 왼쪽 끝에 (이름은 그림 위 범례)
                x0 = p.get_xlim()[0]
                p.annotate(f"{hi:.0f}", xy=(x0, hi), xytext=(3, 3), textcoords="offset points", ha="left", color=INK, fontsize=8.5)
                p.annotate(f"{lo:.0f}", xy=(x0, lo), xytext=(3, -11), textcoords="offset points", ha="left", color=GRAY, fontsize=8.5)

        kw = dict(color=ORANGE, marker="^", lw=2.2, ms=8, mec="white", mew=1.2)
        p = ax[r, 0]
        xs = [0.0, 0.5, 1.0, 2.0]
        p.plot(xs, [pct(find(S, w, cam=dict(bias_mm=b))) for b in xs], **kw)
        p.set_xticks(xs); p.set_xlim(-0.15, 2.15); refs(p, True)
        p.set_xlabel("카메라 측정의 고정 치우침 (mm) — 눈금·보정 오차"); p.set_ylabel("꽂기 성공 (%, 30 회 중)")
        p.set_title(f"{wname}\n카메라 2 대 · 잡음 0.5 mm", loc="left")
        p = ax[r, 1]
        xs = [0.0, 0.5, 1.0, 2.0]
        p.plot(xs, [pct(find(S, w, cam=dict(sigma_mm=s_))) for s_ in xs], **kw)
        p.set_xticks(xs); p.set_xlim(-0.15, 2.15); refs(p, False)
        p.set_xlabel("프레임마다의 측정 잡음 (mm, 표준편차)")
        p.set_title("\n카메라 2 대 · 치우침 0", loc="left")
        p = ax[r, 2]
        bars = [("카메라 2 대\n(기본)", dict()), ("오른 손목\n1 대 (한 축)", dict(axes="tangential")), ("1 대 ·\n치우침 1 mm", dict(axes="tangential", bias_mm=1.0)),
                ("2 대 ·\n가림 없음", dict(occl_mm=-100.0)), ("2 대 · 15 mm\n부터 가림", dict(occl_mm=15.0)), ("이상적 (오차·\n지연·가림 0)", dict(sigma_mm=0.0, delay=0, occl_mm=-100.0))]
        v = [pct(find(S, w, cam=c)) for _, c in bars]
        p.bar(range(len(bars)), v, width=0.62, color=ORANGE, edgecolor="white", linewidth=1.5)
        for i, y in enumerate(v):
            p.text(i, y + 2, f"{y:.0f}", ha="center", va="bottom", fontsize=9.5, color=INK, fontweight="bold")
        p.set_xticks(range(len(bars))); p.set_xticklabels([b[0] for b in bars], fontsize=8.5, color=INK)
        p.set_xlim(-0.6, len(bars) - 0.4); refs(p, False)
        p.set_title("\n카메라 구성을 바꿨을 때", loc="left")
        for p in ax[r]:
            p.set_ylim(-4, 112); p.set_yticks([0, 25, 50, 75, 100]); p.grid(axis="y", color=GRID, lw=0.6); p.set_axisbelow(True)
    from matplotlib.lines import Line2D
    fig.legend([Line2D([], [], color=ORANGE, marker="^", lw=2.2, ms=8, mec="white"), Line2D([], [], color=INK, lw=1.0, ls=(0, (1, 2))), Line2D([], [], color=GRAY, lw=1.2, ls=(0, (4, 2)))],
               ["카메라로 깔때기 중심 보정", "카메라 없음 · 구멍 위치를 정확히 앎", "카메라 없음 · 구멍 위치 3 mm 틀림"],
               loc="upper right", bbox_to_anchor=(0.995, 0.96), ncol=3, frameon=False, fontsize=9.5)
    fig.suptitle("손목 카메라로 깔때기 중심을 잡았을 때 — 카메라가 얼마나 정확해야 하고 몇 대가 필요한가", x=0.012, ha="left", fontsize=13.5, fontweight="bold", color=INK)
    fig.text(0.012, 0.008, "시뮬 val 30 seed (810000–810029) · 스터드 16 mm 가정 · 잡는 높이 약 155 mm · 깔때기 필터 + 곧게 내려감 · 조준 오차 4 mm · 처음 아는 구멍 위치 오차 3 mm · "
             "카메라는 다리 끝과 구멍의 상대 위치에 오차를 입힌 흉내 (영상 처리 없음) · 합성 조작자 — 실물 결과가 아님", fontsize=8.5, color=MUTED)
    fig.tight_layout(rect=(0, 0.025, 1, 0.925), w_pad=2.0, h_pad=2.0)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    fig.savefig(a.out); plt.close(fig)
    print("saved", a.out)
