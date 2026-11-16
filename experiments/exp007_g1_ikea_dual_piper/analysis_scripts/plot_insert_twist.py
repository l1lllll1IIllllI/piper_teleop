"""꽂기 → 조이기 연결 평가 그림 (exp007, 2026-11-14). 입력 (읽기만): results/exp007/insert_twist_val_v1.json
    python plot_insert_twist.py --json results/exp007/insert_twist_val_v1.json --out results/exp007/figures/insert_twist_val_v1.png
조건마다 30 회가 어느 단계에서 끝났는지 (끝까지 성공 / 조이기에서 실패 / 꽂기에서 실패 / 시작 자세 IK 실패) 를 가로 막대로.
"""
import argparse
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

INK, MUTED, GRID = "#1f2328", "#6b7280", "#e5e7eb"
plt.rcParams.update({"font.family": "Malgun Gothic", "axes.unicode_minus": False, "font.size": 10, "axes.edgecolor": "#c7cbd1", "axes.labelcolor": MUTED,
                     "xtick.color": MUTED, "ytick.color": INK, "axes.titlesize": 10.5, "axes.titleweight": "bold", "axes.titlecolor": INK,
                     "axes.spines.top": False, "axes.spines.right": False, "axes.spines.left": False, "figure.dpi": 150})
# 단계: (키들, 이름, 색, 빗금) — 색만으로 구분하지 않게 빗금도 다르게
PARTS = [(("done",), "끝까지 성공 (완전 체결)", "#2f6fd0", None), (("twist",), "조이기에서 실패", "#d9722a", "///"),
         (("insert",), "꽂기에서 실패", "#c7cbd1", None), (("insert_start", "twist_start", "exception", "worker_lost"), "시작 자세를 못 잡음 (IK)", "#6b7280", "xx")]
ROWS = [("twist_only", None, 0, "조이기만 (맞물린 상태에서 시작 — 기존 평가)"),
        ("chain", "funnel_trust", 0, "꽂기 → 다시 잡기 → 조이기 · 깔때기 · 조준 오차 0"),
        ("chain", "funnel_trust", 4, "〃 · 깔때기 · 조준 오차 4 mm"),
        ("chain", "funnel_trust", 8, "〃 · 깔때기 · 조준 오차 8 mm"),
        ("chain", "none_careful", 0, "〃 · 필터 없음 · 조준 오차 0"),
        ("chain", "none_careful", 4, "〃 · 필터 없음 · 조준 오차 4 mm"),
        ("direct", "funnel_trust", 0, "쥔 채 이어감 (다시 잡지 않음) · 깔때기 · 조준 오차 0")]


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--json", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    J = json.load(open(a.json, encoding="utf-8"))
    S = J["conditions"]
    fig, ax = plt.subplots(1, 2, figsize=(15.5, 5.2), sharey=True)
    for p, w, name in ((ax[0], None, "손목 마찰 0.3 N·m (모델 값)"), (ax[1], 0.03, "손목 마찰 0.03 N·m")):
        for i, (mode, method, e, label) in enumerate(ROWS):
            s = next(c for c in S if c["wrist"] == w and c["mode"] == mode and c["method"] == method and c["e_mm"] == e)
            y, left = len(ROWS) - 1 - i, 0
            for keys, pname, col, hatch in PARTS:
                v = sum(s["stages"].get(k, 0) for k in keys)
                if v:
                    p.barh(y, v, left=left, height=0.62, color=col, edgecolor="white", linewidth=1.5, hatch=hatch, label=pname if i == 0 else None)
                    if v >= 2:
                        p.text(left + v / 2, y, str(v), ha="center", va="center", fontsize=9.5, fontweight="bold",
                               color="white" if col in ("#2f6fd0", "#6b7280") else INK, bbox=dict(boxstyle="round,pad=0.12", fc=col, ec="none") if hatch else None)
                    left += v
        p.set_xlim(0, 30); p.set_xticks([0, 10, 20, 30]); p.grid(axis="x", color=GRID, lw=0.6); p.set_axisbelow(True)
        p.set_yticks(range(len(ROWS))); p.set_yticklabels([r[3] for r in ROWS][::-1])
        p.tick_params(axis="y", length=0)
        p.set_xlabel("에피소드 수 (30 회 중)"); p.set_title(name, loc="left")
    hd, lb = [], []
    for keys, pname, col, hatch in PARTS:
        hd.append(plt.Rectangle((0, 0), 1, 1, fc=col, ec="white", hatch=hatch)); lb.append(pname)
    fig.legend(hd, lb, loc="upper right", bbox_to_anchor=(0.995, 0.945), ncol=4, frameon=False, fontsize=9.5)
    fig.suptitle("꽂기 → 조이기를 이어 돌렸을 때 30 회가 어디서 끝나는가", x=0.012, ha="left", fontsize=13.5, fontweight="bold", color=INK)
    fig.text(0.012, 0.012, "시뮬 val 30 seed (810000–810029) · 스터드 16 mm 가정 · 잡는 높이 약 155 mm · 조이기 = 규약 v3 구성 · 합성 조작자 (사람 데이터 아님) · 치수·서보 값은 가정 — 실물 결과가 아님",
             fontsize=8.5, color=MUTED)
    fig.tight_layout(rect=(0, 0.035, 1, 0.9), w_pad=2.0)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    fig.savefig(a.out); plt.close(fig)
    print("saved", a.out)
