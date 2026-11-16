"""가상 카메라 손 추적으로 꽂기 평가 그림 (exp007, 2026-11-14). 입력 (읽기만): results/exp007/insert_funnel_val_vcam_v1.json
    python plot_insert_vcam.py --json results/exp007/insert_funnel_val_vcam_v1.json --out results/exp007/figures/insert_funnel_val_vcam_v1.png
왼쪽·가운데 = 손목 마찰별 꽂기 성공 (손 변위를 그대로 넘긴 기준 / 가상 카메라 추적값), 오른쪽 = 추적 품질 (유효 프레임 비율 · 가장 길게 끊긴 프레임 수).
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
# (줄 이름, 조준 오차, 보정?, vcam: None=기준 | 'default' | 'clean' | 'far')
ROWS = [("손 변위 그대로 (기준)\n보정 없음 · 조준 4", 4, False, None), ("가상 카메라 추적\n보정 없음 · 조준 4", 4, False, "default"),
        ("손 변위 그대로 (기준)\njoint6 보정 · 조준 4", 4, True, None), ("가상 카메라 추적\njoint6 보정 · 조준 4", 4, True, "default"),
        ("추적 · 깊이 잡음 없음\njoint6 보정 · 조준 4", 4, True, "clean"), ("추적 · 거리 1.0 m\njoint6 보정 · 조준 4", 4, True, "far"),
        ("추적 · 좌우 판정으로 짝지음\njoint6 보정 · 조준 4", 4, True, "label"),
        ("가상 카메라 추적\njoint6 보정 · 조준 0", 0, True, "default"), ("가상 카메라 추적\njoint6 보정 · 조준 8", 8, True, "default")]


def kind(s):
    v = s.get("vcam")
    if v is None:
        return None
    if "pose_wrist" in v and v["pose_wrist"] is None:
        return "label"
    if v["dist"] != 0.75:
        return "far"
    return "default" if v["cam"] else "clean"


def find(S, w, e, comp, vk):
    for s in S:
        if s["wrist"] == w and s["e_mm"] == e and ("comp" in s) == comp and kind(s) == vk:
            return s
    raise KeyError((w, e, comp, vk))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--json", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    S = json.load(open(a.json, encoding="utf-8"))["conditions"]
    fig, ax = plt.subplots(1, 3, figsize=(16.5, 6.6), gridspec_kw=dict(width_ratios=[1, 1, 1.05]))
    ys = list(range(len(ROWS)))[::-1]
    for p, w, name in ((ax[0], None, "꽂기 성공 — 손목 마찰 0.3 N·m (모델 값)"), (ax[1], 0.03, "꽂기 성공 — 손목 마찰 0.03 N·m")):
        for y, (label, e, comp, vk) in zip(ys, ROWS):
            s = find(S, w, e, comp, vk)
            p.barh(y, s["success"], height=0.62, color=GRAY if vk is None else ORANGE, edgecolor="white", linewidth=1.5)
            p.text(s["success"] + 0.4, y, str(s["success"]), va="center", fontsize=9.5, fontweight="bold", color=INK)
        p.set_xlim(0, 33); p.set_xticks([0, 10, 20, 30]); p.grid(axis="x", color=GRID, lw=0.6); p.set_axisbelow(True)
        p.set_yticks(ys); p.set_yticklabels([r[0] for r in ROWS] if w is None else [""] * len(ROWS), fontsize=8.5, color=INK)
        p.tick_params(axis="y", length=0); p.spines["left"].set_visible(False)
        p.set_xlabel("성공 횟수 (30 회 중)"); p.set_title(name, loc="left")
    p = ax[2]
    for y, (label, e, comp, vk) in zip(ys, ROWS):
        if vk is None:
            continue
        for k, (w, col) in enumerate(((None, BLUE), (0.03, "#8fb3ea"))):
            t = find(S, w, e, comp, vk).get("tracker")
            if t is None:               # 한 에피소드도 시작하지 못한 조건
                p.text(1, y + (0.17 if k == 0 else -0.17), "시작 못 함 (추적 없음)", va="center", fontsize=8, color=INK)
                continue
            yy = y + (0.17 if k == 0 else -0.17)
            p.barh(yy, 100 * t["valid_frac_med"], height=0.3, color=col, edgecolor="white", linewidth=1.2, label=("손목 마찰 0.3" if k == 0 else "손목 마찰 0.03") if y == ys[1] else None)
            p.text(100 * t["valid_frac_med"] + 1, yy, f"{100 * t['valid_frac_med']:.0f} % · 끊김 최대 {t['lost_run_max']} 프레임 · 오차 {max(t['disp_err_mm_rms_med']):.1f} mm", va="center", fontsize=8, color=INK)
    p.set_xlim(0, 190); p.set_xticks([0, 50, 100]); p.grid(axis="x", color=GRID, lw=0.6); p.set_axisbelow(True)
    p.set_ylim(ax[0].get_ylim()); p.set_yticks(ys); p.set_yticklabels([""] * len(ROWS)); p.tick_params(axis="y", length=0); p.spines["left"].set_visible(False)
    p.set_xlabel("유효 프레임 (%, 에피소드 중앙값)"); p.set_title("추적 품질 — 유효 프레임 · 가장 긴 끊김 · 변위 오차 (rms, 가장 큰 축)", loc="left")
    p.legend(loc="upper left", frameon=False, fontsize=8.5, ncol=2)          # 맨 윗줄 (기준) 은 추적이 없어 비어 있음
    fig.suptitle("가상 카메라로 원본 손 추적기를 돌려 꽂기까지 이었을 때", x=0.012, ha="left", fontsize=13.5, fontweight="bold", color=INK)
    fig.text(0.012, 0.012, "시뮬 val 30 seed (810000–810029) · 스터드 16 mm 가정 · 깔때기 필터 + 곧게 내려감 · 손 = 캡슐 모형 (손바닥이 카메라 쪽, 기본 거리 0.75 m) · 깊이 = 렌더러 값 + 가정한 잡음 · "
             "손 방향·그립은 고정 — 실제 손·실제 RealSense 결과가 아님", fontsize=8.5, color=MUTED)
    fig.tight_layout(rect=(0, 0.035, 1, 0.94), w_pad=1.2)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    fig.savefig(a.out); plt.close(fig)
    print("saved", a.out)
