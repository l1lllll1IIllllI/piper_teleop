"""오차 예산 평가 — '미리 계산한 성공 경계' 와 '관측 성공률' 을 겹쳐 그림 (exp007, 2026-11-15). 입력 (읽기만):
    보정 분포: results/exp007/insert_budget_calib_v1.json  (seed 810030–810059, 구멍 오차 0, 받는 폭 4 mm — 평가 seed 와 겹치지 않음)
    평가:     results/exp007/insert_budget_val_v1.json    (val seed 810000–810029)
    python plot_insert_budget.py --calib ... --json ... --out results/exp007/figures/insert_budget_val_v1.png --pred results/exp007/insert_budget_pred_v1.json

예측 (평가 결과를 보지 않고 보정 분포만으로 계산):
    v = 보정 에피소드에서 다리 끝이 입구 면에 닿는 순간 (mouth0) 의 실제 다리 끝 옆 어긋남 벡터 (구멍 오차 0 일 때 = 명령 끝점 + 서보·미끄러짐 오차).
    구멍 위치 오차 δ (방향 무작위) 를 넣으면 실제 어긋남 ≈ δ·u + v.
    (1) 확률 예측  P(성공) = 평균_{v, u} 1[‖δ·u + v‖ ≤ w],  w = 틈 + 모따기 (받는 폭, 장면 치수에서 바로 계산 — 맞춘 값 아님)
    (2) 보장 경계  δ + p95‖v‖ ≤ w  (오차가 모두 같은 쪽으로 겹쳐도 들어가는 쪽 — 충분 조건)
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
FITS = [("manual52_tight", "받는 폭 0.75 mm"), ("manual52", "받는 폭 2 mm"), ("manual52_loose", "받는 폭 4 mm")]
SERIES = [(None, GRAY, "o", "손목 보정 없음"), ([5], ORANGE, "^", "joint6 비례+적분"), ([3, 4, 5], BLUE, "s", "손목 세 관절 비례")]
KEY = "mouth0_mm"
ANG = np.linspace(-np.pi, np.pi, 720, endpoint=False)


def jkey(c):
    return None if "comp" not in c else list(c["comp"]["joints"])


def accept_width(geoms, geom):
    g = geoms[geom]
    return 1000.0 * (g.get("clearance", 0.0005) + g.get("hole_chamfer", 0.0015))     # UtterSpec 기본값: 틈 0.5 mm · 모따기 1.5 mm


def wilson(k, n, z=1.96):
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return c - h, c + h


def p_success(V, delta, w):
    """V: (n, 2) 보정 벡터 (mm). 구멍 오차 δ 를 무작위 방향으로 더했을 때 ‖·‖ ≤ w 일 확률."""
    U = delta * np.column_stack([np.cos(ANG), np.sin(ANG)])
    D = np.linalg.norm(V[:, None, :] + U[None, :, :], axis=2)
    return float(np.mean(D <= w))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--calib", required=True)
    ap.add_argument("--json", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--pred", required=True, help="예측·관측 표를 저장할 JSON (이미 있으면 멈춤)")
    a = ap.parse_args()
    if os.path.exists(a.pred):
        raise SystemExit(f"이미 있음: {a.pred}")
    Cal = json.load(open(a.calib, encoding="utf-8"))
    Ev = json.load(open(a.json, encoding="utf-8"))
    geoms = Ev["geoms"]
    V = {}
    for blk in Cal["episodes"]:
        E = [r for r in blk["episodes"] if r.get("ok") and KEY in r]
        V[str(jkey(blk))] = np.array([r[KEY]["tip"] for r in E])
    rows = []
    for s in Ev["conditions"]:
        w = accept_width(geoms, s["geom"])
        v = V[str(jkey(s))]
        rows.append(dict(geom=s["geom"], w_mm=w, comp=jkey(s), delta_mm=s["eps_mm"], n=s["n"], success=s["success"],
                         p_pred=p_success(v, s["eps_mm"], w), v_p95_mm=float(np.percentile(np.linalg.norm(v, axis=1), 95)),
                         guaranteed=bool(s["eps_mm"] + np.percentile(np.linalg.norm(v, axis=1), 95) <= w),
                         engaged=s["engaged"], tip_lat_at_mouth_med=s["tip_lat_at_mouth_med"], fail_reasons=s["fail_reasons"]))
    obs = np.array([r["success"] / r["n"] for r in rows]); pr = np.array([r["p_pred"] for r in rows])
    mae = float(np.mean(np.abs(obs - pr)))
    G = [r for r in rows if r["guaranteed"]]
    summ = dict(mae=mae, n_conditions=len(rows), guaranteed_conditions=len(G),
                guaranteed_success=int(sum(r["success"] for r in G)), guaranteed_trials=int(sum(r["n"] for r in G)),
                calib_v_p95_mm={k: float(np.percentile(np.linalg.norm(x, axis=1), 95)) for k, x in V.items()},
                calib_v_med_mm={k: float(np.median(np.linalg.norm(x, axis=1))) for k, x in V.items()})
    os.makedirs(os.path.dirname(os.path.abspath(a.pred)), exist_ok=True)
    json.dump(dict(note="예측은 보정 seed (810030–) 의 mouth0 분포만으로 계산 — 평가 결과로 맞춘 값 없음. 합성 조작자 · 시뮬레이션", summary=summ, rows=rows),
              open(a.pred, "w", encoding="utf-8"), ensure_ascii=False, indent=1)

    fig, ax = plt.subplots(1, 4, figsize=(17.5, 5.0), gridspec_kw=dict(width_ratios=[1, 1, 1, 1.05]))
    dgrid = np.linspace(0, 4.5, 91)
    for c, (geom, gname) in enumerate(FITS):
        p = ax[c]
        w = accept_width(geoms, geom)
        for k, (joints, col, mk, nm) in enumerate(SERIES):
            v = V[str(joints)]
            R = sorted([r for r in rows if r["geom"] == geom and r["comp"] == joints], key=lambda r: r["delta_mm"])
            x = np.array([r["delta_mm"] for r in R]) + (k - 1) * 0.07
            y = np.array([100.0 * r["success"] / r["n"] for r in R])
            lo, hi = zip(*[wilson(r["success"], r["n"]) for r in R])
            p.errorbar(x, y, yerr=[y - 100 * np.array(lo), 100 * np.array(hi) - y], fmt=mk + "-", color=col, ms=6, lw=1.8, capsize=2.5,
                       elinewidth=0.9, label=f"관측 · {nm}", zorder=3)
            p.plot(dgrid, [100.0 * p_success(v, d, w) for d in dgrid], "--", color=col, lw=1.3, alpha=0.9, label=f"예측 · {nm}", zorder=2)
            b = w - np.percentile(np.linalg.norm(v, axis=1), 95)
            if b >= 0:
                p.axvline(b, color=col, lw=0.9, ls=":", alpha=0.8, zorder=1)
        p.set_xlim(-0.25, 4.5); p.set_ylim(-4, 108); p.set_yticks([0, 25, 50, 75, 100]); p.set_xticks([0, 1, 2, 3, 4])
        p.grid(color=GRID, lw=0.6); p.set_axisbelow(True)
        p.set_title(f"{gname}  (틈 + 모따기)", loc="left")
        p.set_xlabel("일부러 넣은 구멍 위치 오차 δ (mm)")
        if c == 0:
            p.set_ylabel("꽂기 성공 (%, 막대 = 95 % 신뢰구간)")
    q = ax[3]
    for joints, col, mk, nm in SERIES:
        R = [r for r in rows if r["comp"] == joints]
        q.scatter([100 * r["p_pred"] for r in R], [100 * r["success"] / r["n"] for r in R], color=col, marker=mk, s=34, edgecolor="white", lw=0.8, label=nm, zorder=3)
    q.plot([0, 100], [0, 100], color=MUTED, lw=0.9, zorder=1)
    q.set_xlim(-4, 104); q.set_ylim(-4, 104); q.set_xticks([0, 25, 50, 75, 100]); q.set_yticks([0, 25, 50, 75, 100])
    q.grid(color=GRID, lw=0.6); q.set_axisbelow(True)
    q.set_xlabel("미리 계산한 성공 확률 (%)"); q.set_ylabel("관측 성공률 (%)")
    q.set_title(f"전체 {len(rows)} 조건 · 평균 절대 차이 {100 * mae:.0f} %p", loc="left")
    h, l = ax[1].get_legend_handles_labels()
    fig.legend(h, l, loc="upper right", bbox_to_anchor=(0.995, 0.965), ncol=3, frameon=False, fontsize=8.8)
    fig.suptitle("오차 예산으로 꽂기 성공을 미리 맞힐 수 있는가 — 점선 = 보정 seed 로만 계산한 예측, 실선 = 관측", x=0.008, ha="left", fontsize=13.5, fontweight="bold", color=INK)
    fig.text(0.008, 0.01, "시뮬 · 평가 val 30 seed (810000–810029), 예측용 보정 30 seed (810030–810059, 구멍 오차 0 · 받는 폭 4 mm) · 설명서 기반 치수 · 손목 마찰 모델 값 · 조준 오차 4 mm · "
             "깔때기 필터 (관 반경 1 mm) + 곧게 내려감 · 세로 점선 = 오차가 모두 겹쳐도 들어가는 경계 (δ + p95 어긋남 = 받는 폭) · 합성 조작자 — 실물 결과가 아님",
             fontsize=8.2, color=MUTED)
    fig.tight_layout(rect=(0, 0.035, 1, 0.86), w_pad=1.6)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    fig.savefig(a.out); plt.close(fig)
    print(json.dumps(summ, ensure_ascii=False, indent=1))
    print("saved", a.out)
