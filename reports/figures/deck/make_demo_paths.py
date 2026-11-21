"""데모 경로 겹쳐 그리기 (2026-11-18): 세 가이드로 모은 성공 데모 69개씩이 구멍 앞 40 mm 에서 다리 끝을 어떻게 움직였는지.
가로 = 구멍 중심에서 다리 끝까지 옆 거리 (mm), 세로 = 구멍 입구 위 높이 (mm). 점선 = 가이드 깔때기 벽 (반경 1 mm 관, 입구 위 25 mm 까지 기울기 0.5, 그 위 3).
    ~/casil_env/bin/python make_demo_paths.py   → fig_demo_paths_ko.png (한글), fig_demo_paths.png/.pdf (영어)
"""
import glob
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import font_manager  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
D = os.path.expanduser("~/casil/datasets/derived/insert_demos_v1")
COL = {"none": "#8a909c", "cmd_cbf": "#2a78d6", "ours": "#eb6834"}
INK, INK2, GRID = "#1b1b1a", "#52514e", "#e4e3df"
font_manager.fontManager.addfont("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
N = 69


def demos(c):
    E = []
    for f in sorted(glob.glob(os.path.join(D, c, "s*.npz"))):
        z = np.load(f)
        if bool(z["success"]):
            E.append(z["obs"][:, 6:9] * 1000.0)
    rng = np.random.default_rng(0)
    return [E[i] for i in sorted(rng.choice(len(E), min(N, len(E)), replace=False))]


def wall(a):
    a = np.asarray(a, float)
    return np.where(a <= 25, 1 + 0.5 * a, 1 + 0.5 * 25 + 3 * (a - 25))


def draw(lang, out):
    if lang == "ko":
        plt.rcParams["font.family"] = "Noto Sans CJK JP"
        T = dict(none="가이드 없음", cmd_cbf="명령 가이드 (기존)", ours="실제 위치 가이드 (우리)", x="구멍 중심에서 옆 거리 (mm)",
                 y="구멍 입구 위 높이 (mm)", wall="(참고) 가이드 깔때기 벽", sub="입구 옆 오차 중앙 {m:.1f} mm\n상판 면을 긁은 데모 {g:.0f} %", sup="성공 데모 {n}개씩, 구멍 앞 40 mm에서 다리 끝이 지나간 길")
    else:
        plt.rcParams["font.family"] = "Liberation Sans"
        T = dict(none="No guide", cmd_cbf="Command guide (prior)", ours="Actual-tip guide (ours)", x="lateral distance from hole axis (mm)",
                 y="height above hole mouth (mm)", wall="guide funnel wall (reference)", sub="median lateral at mouth {m:.1f} mm\nscraped the tabletop: {g:.0f} %", sup="Leg-tip paths of {n} successful demos per guide (last 40 mm)")
    plt.rcParams.update({"font.size": 9, "axes.edgecolor": INK2, "xtick.color": INK2, "ytick.color": INK2, "savefig.dpi": 300, "pdf.fonttype": 42})
    fig, axs = plt.subplots(1, 3, figsize=(7.2, 2.7), sharey=True, gridspec_kw=dict(wspace=0.08))
    for ax, c in zip(axs, ("none", "cmd_cbf", "ours")):
        E = demos(c)
        mouth, scrape = [], []
        for P in E:
            lat, h = np.hypot(P[:, 0], P[:, 1]), P[:, 2]
            m = h <= 40
            ax.plot(lat[m], h[m], color=COL[c], lw=0.8, alpha=0.35)
            i = np.flatnonzero(h < 2.0)
            if len(i):
                mouth.append(lat[i[0]])
            scrape.append(bool(np.any((h < 1.0) & (h > -0.5) & (lat > 3.0))))
        a = np.linspace(0, 40, 200)
        ax.plot(wall(a), a, color=INK, lw=1.0, ls="--", label=T["wall"])
        ax.fill_betweenx(a, 0, wall(a), color=COL["ours"], alpha=0.05)
        ax.axhline(0, color=INK2, lw=0.8)
        ax.fill_between([0, 20], -6, 0, color="#e7d3b5", alpha=0.8, lw=0)
        ax.set_xlim(0, 20); ax.set_ylim(-6, 40)
        ax.set_title(T[c], fontsize=10, color=COL[c] if c != "none" else INK, fontweight="bold")
        ax.text(0.5, -0.36, T["sub"].format(m=np.median(mouth), g=100 * np.mean(scrape)), transform=ax.transAxes, ha="center", fontsize=8, color=INK)
        ax.set_xlabel(T["x"], fontsize=8.5)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
        ax.grid(color=GRID, lw=0.5); ax.set_axisbelow(True)
    axs[0].set_ylabel(T["y"])
    fig.suptitle(T["sup"].format(n=N), fontsize=10.5, y=1.04)
    axs[0].legend(loc="upper right", fontsize=7.5, frameon=False)
    for ext in (("png",) if lang == "ko" else ("png", "pdf")):
        fig.savefig(os.path.join(HERE, f"{out}.{ext}"), bbox_inches="tight", facecolor="white")
    plt.close(fig)


draw("ko", "fig_demo_paths_ko")
draw("en", "fig_demo_paths")
print("done")
