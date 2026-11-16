"""analyze_insert_approach.py 결과 그림 (exp007, 2026-11-13). 입력: datasets_public/derived/g1_insert_approach_v1.npz + results/exp007/g1_insert_approach_v1.json (읽기만).
    python -I plot_insert_approach.py --out results/exp007/figures/g1_insert_approach_v1.png
"""
import argparse
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
BLUE, INK, MUTED, GRID, ORANGE = "#2f6fd0", "#1f2328", "#6b7280", "#e5e7eb", "#d9722a"
plt.rcParams.update({"font.family": "Malgun Gothic", "axes.unicode_minus": False, "font.size": 10, "axes.edgecolor": "#c7cbd1", "axes.labelcolor": MUTED,
                     "xtick.color": MUTED, "ytick.color": MUTED, "axes.titlesize": 10.5, "axes.titleweight": "bold", "axes.titlecolor": INK,
                     "axes.spines.top": False, "axes.spines.right": False, "figure.dpi": 150})


def band(a, x, Y, label_end=True, unit=""):
    """블록 × 격자 배열 Y 의 분위수 띠 (10–90 옅게, 25–75 진하게, 중앙 선)."""
    with np.errstate(all="ignore"):
        qs = np.nanpercentile(Y, [10, 25, 50, 75, 90], axis=0)
    n = np.sum(np.isfinite(Y), axis=0)
    ok = n >= 30
    a.fill_between(x[ok], qs[0][ok], qs[4][ok], color=BLUE, alpha=0.14, lw=0)
    a.fill_between(x[ok], qs[1][ok], qs[3][ok], color=BLUE, alpha=0.28, lw=0)
    a.plot(x[ok], qs[2][ok], color=BLUE, lw=2)
    a.grid(color=GRID, lw=0.6)
    return qs, ok


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--curves", default=os.path.join(os.path.dirname(ROOT), "datasets_public", "derived", "g1_insert_approach_v1.npz"))
    ap.add_argument("--summary", default=os.path.join(ROOT, "results", "exp007", "g1_insert_approach_v1.json"))
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    Z = np.load(a.curves)
    S = json.load(open(a.summary, encoding="utf-8"))
    tau, mode = Z["tau"], Z["mode"]
    sel = mode > 0
    rms = S["fit"]["rms_mm"]["p50"]
    fig, ax = plt.subplots(2, 3, figsize=(13.6, 8.6))

    a0 = ax[0, 0]
    band(a0, tau, Z["delta"][sel])
    a0.axhline(rms, color=INK, lw=0.9, ls=(0, (4, 3)))
    a0.annotate(f"기준 축 맞춤 잔차 중앙 {rms:.0f} mm (이보다 작은 차이는 구분 못 함)", xy=(tau[0], rms), xytext=(2, 3), textcoords="offset points", color=MUTED, fontsize=8.5)
    a0.set_title("다리 중심선과 구멍 축의 옆 어긋남 (mm)", loc="left"); a0.set_xlabel("꽂기 잡기 끝까지 남은 시간 (s)"); a0.set_ylim(0, None)

    a1 = ax[0, 1]
    band(a1, tau, Z["theta"][sel])
    a1.set_title("다리 기울기 — 구멍 축과의 각 (°)", loc="left"); a1.set_xlabel("꽂기 잡기 끝까지 남은 시간 (s)"); a1.set_ylim(0, None)

    a2 = ax[0, 2]
    band(a2, tau, Z["h"][sel])
    a2.axhline(0, color="#9aa1ab", lw=0.8)
    a2.set_title("잡은 점 높이 — 끝 높이 기준 (mm, + = 위)", loc="left"); a2.set_xlabel("꽂기 잡기 끝까지 남은 시간 (s)")

    # 높이별 깔때기: 높이 구간마다 옆 어긋남 분위수
    a3 = ax[1, 0]
    F = [r for r in S["both"]["funnel_by_height"] if r["n_blocks"] >= 100 and r["h_mm"][0] >= 0]
    y = np.arange(len(F))
    for k, r in enumerate(F):
        d = r["delta_mm"]
        a3.plot([d["p50"], d["p90"]], [k, k], color=BLUE, lw=5, alpha=0.25, solid_capstyle="round")
        a3.plot([d["p50"], d["p75"]], [k, k], color=BLUE, lw=5, alpha=0.55, solid_capstyle="round")
        a3.plot([d["p50"]], [k], "o", color=BLUE, ms=8, mec="white", mew=1.5)
        a3.text(d["p90"] + 1.5, k, f"중앙 {d['p50']:.0f} · 90 % {d['p90']:.0f}", va="center", color=INK, fontsize=9)
    a3.axvline(rms, color=INK, lw=0.9, ls=(0, (4, 3)))
    a3.set_yticks(y); a3.set_yticklabels([f"{r['h_mm'][0]}–{r['h_mm'][1]} mm" for r in F]); a3.set_xlim(0, max(r["delta_mm"]["p90"] for r in F) * 1.45)
    a3.grid(axis="x", color=GRID, lw=0.6)
    a3.set_title("끝 높이 위 구간별 옆 어긋남 (mm) — 깔때기 모양인가", loc="left"); a3.set_xlabel("옆 어긋남 (점 = 중앙, 굵은 띠 75 %, 옅은 띠 90 %, 점선 = 맞춤 잔차)"); a3.set_ylabel("끝 높이 위")

    # 손목 접근 경로 (골반 좌표, 꽂기 라벨 끝 기준) — 위에서 본 것
    a4 = ax[1, 1]
    rng = np.random.default_rng(0)
    idx = rng.choice(len(Z["wr_dp"]), size=min(250, len(Z["wr_dp"])), replace=False)
    k3 = int(np.argmin(np.abs(tau + 3)))
    for i in idx:
        P = 1000 * Z["wr_dp"][i, k3:]
        a4.plot(-P[:, 1], P[:, 0], color=BLUE, lw=0.5, alpha=0.25)
    a4.plot([0], [0], "+", color=INK, ms=10, mew=1.2)
    L = 120
    a4.set_xlim(-L, L); a4.set_ylim(-L, L); a4.set_aspect("equal"); a4.grid(color=GRID, lw=0.6)
    r1 = S["wrist_direction"]["-1"]["mean_resultant_length"]
    a4.set_title("손목 경로, 마지막 3 s — 위에서 본 것 (mm)", loc="left"); a4.set_xlabel("로봇 오른쪽 ←  → 왼쪽 (골반 좌표)"); a4.set_ylabel("앞뒤 (위 = 앞)")
    a4.text(0.03, 0.03, f"무작위 250 블록 · + = 꽂기 라벨 끝\n마지막 1 s 이동 방향의 모임 정도 {r1:.2f} (1 = 모두 같은 방향, 0 = 제각각)", transform=a4.transAxes, fontsize=8.5, color=INK,
            bbox=dict(fc="white", ec="none", alpha=0.85, pad=2))

    # 후보 Lyapunov 함수 V = δ² + h² 의 단조성
    a5 = ax[1, 2]
    V = np.sqrt(Z["delta"][sel] ** 2 + Z["h"][sel] ** 2)
    band(a5, tau, V)
    fr = S["both"]["monotonic"]["frac_steps_decreasing_last3s"]
    a5.set_title("후보 함수 √(옆 어긋남² + 높이²) (mm)", loc="left"); a5.set_xlabel("꽂기 잡기 끝까지 남은 시간 (s)"); a5.set_ylim(0, None)
    a5.text(0.03, 0.05, f"마지막 3 s 동안 0.1 s 걸음 중 줄어든 비율 {100 * fr:.0f} %\n(시연마다 단조 감소하면 100 %, 무작위면 50 %)", transform=a5.transAxes, fontsize=8.5, color=INK,
            bbox=dict(fc="white", ec="none", alpha=0.85, pad=2))

    c = S["counts"]
    fig.suptitle(f"공개 G1 데이터의 다리 꽂기 접근 — 블록 간 일관성 (기준 축을 얻은 {int(sel.sum()):,} / {c['blocks']:,} 블록, 선 = 중앙값 · 진한 띠 25–75 % · 옅은 띠 10–90 %)",
                 x=0.015, ha="left", fontsize=12, fontweight="bold", color=INK)
    fig.text(0.015, 0.008, "자료: BitRobot/G1_WBT_Dex1_Building-Children-Table (CC-BY-4.0) — BitRobot, Unitree, Lightwheel AI, Singapore Institute of Technology. 물체 자세가 없어 구멍 축은 조이기 회전에서 추정, 다리는 손에 고정된 것으로 가정.",
             fontsize=8, color=MUTED)
    fig.tight_layout(rect=(0, 0.025, 1, 0.955), w_pad=2.0, h_pad=2.0)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    fig.savefig(a.out); plt.close(fig)
    print("saved", a.out)
