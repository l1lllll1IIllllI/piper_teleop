"""손목 보정을 넣은 꽂기 → 조이기 연결 평가 그림 (exp007, 2026-11-14). 입력 (읽기만): insert_twist_val_v1.json (보정 없음) + insert_twist_val_comp_v1.json
    python plot_insert_twist_comp.py --base results/exp007/insert_twist_val_v1.json --json results/exp007/insert_twist_val_comp_v1.json --out results/exp007/figures/insert_twist_val_comp_v1.png
조건마다 30 회가 어느 단계에서 끝났는지 가로 막대로 (plot_insert_twist.py 와 같은 색·빗금).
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
PARTS = [(("done",), "끝까지 성공 (완전 체결)", "#2f6fd0", None), (("twist",), "조이기에서 실패", "#d9722a", "///"),
         (("insert",), "꽂기에서 실패", "#c7cbd1", None), (("insert_start", "twist_start", "exception", "worker_lost"), "시작 자세를 못 잡음 (IK)", "#6b7280", "xx")]
# (묶음 이름, [(mode, e, comp, comp_cfg, 줄 이름)])
GROUPS = [("조이기만 (맞물린 상태에서 시작)", [("twist_only", 0, None, None, "보정 없음"), ("twist_only", 0, "both", "j6", "joint6 보정")]),
          ("꽂기 → 조이기 · 조준 오차 0", [("chain", 0, None, None, "보정 없음"), ("chain", 0, "insert", "j6", "joint6 보정 · 꽂기 동안만"), ("chain", 0, "both", "j6", "joint6 보정 · 조이기까지")]),
          ("꽂기 → 조이기 · 조준 오차 4 mm", [("chain", 4, None, None, "보정 없음"), ("chain", 4, "insert", "j6", "joint6 보정 · 꽂기 동안만"), ("chain", 4, "both", "j6", "joint6 보정 · 조이기까지"),
                                    ("chain", 4, "insert", "wristp", "손목 세 관절 비례 · 꽂기 동안만")]),
          ("꽂기 → 조이기 · 조준 오차 8 mm", [("chain", 8, None, None, "보정 없음"), ("chain", 8, "insert", "j6", "joint6 보정 · 꽂기 동안만"), ("chain", 8, "both", "j6", "joint6 보정 · 조이기까지"),
                                    ("chain", 8, "insert", "wristp", "손목 세 관절 비례 · 꽂기 동안만")])]


def find(S, w, mode, e, comp, cfg):
    for c in S:
        if c["wrist"] == w and c["mode"] == mode and c["e_mm"] == e and c.get("comp") == comp and c.get("comp_cfg") == cfg and c["method"] in (None, "funnel_trust"):
            return c
    raise KeyError((w, mode, e, comp, cfg))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--base", required=True)
    ap.add_argument("--json", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    S0 = json.load(open(a.base, encoding="utf-8"))["conditions"]
    S1 = json.load(open(a.json, encoding="utf-8"))["conditions"]
    rows = []           # (y, 묶음 머리글 또는 None, 조건 또는 None, 이름)
    y = 0.0
    for gname, items in GROUPS:
        rows.append((y, gname, None)); y -= 0.8
        for it in items:
            rows.append((y, None, it)); y -= 1.0
        y -= 0.35
    fig, ax = plt.subplots(1, 2, figsize=(15.5, 8.6), sharey=True)
    for p, w, name in ((ax[0], None, "손목 마찰 0.3 N·m (모델 값)"), (ax[1], 0.03, "손목 마찰 0.03 N·m")):
        for yy, head, it in rows:
            if it is None:
                continue
            mode, e, comp, cfg, label = it
            s = find(S0 if comp is None else S1, w, mode, e, comp, cfg)
            left = 0
            for keys, pname, col, hatch in PARTS:
                v = sum(s["stages"].get(k, 0) for k in keys)
                if v:
                    p.barh(yy, v, left=left, height=0.66, color=col, edgecolor="white", linewidth=1.5, hatch=hatch)
                    if v >= 2:
                        p.text(left + v / 2, yy, str(v), ha="center", va="center", fontsize=9.5, fontweight="bold",
                               color="white" if col in ("#2f6fd0", "#6b7280") else INK, bbox=dict(boxstyle="round,pad=0.12", fc=col, ec="none") if hatch else None)
                    left += v
        p.set_xlim(0, 30); p.set_xticks([0, 10, 20, 30]); p.grid(axis="x", color=GRID, lw=0.6); p.set_axisbelow(True)
        p.set_yticks([r[0] for r in rows if r[2] is not None]); p.set_yticklabels([r[2][4] for r in rows if r[2] is not None])
        p.tick_params(axis="y", length=0)
        p.set_ylim(rows[-1][0] - 0.7, 0.5)
        p.set_xlabel("에피소드 수 (30 회 중)"); p.set_title(name, loc="left")
    for yy, head, it in rows:           # 묶음 머리글은 왼쪽 그림의 y 축 바깥에
        if head is not None:
            ax[0].annotate(head, xy=(0, yy), xycoords=("axes fraction", "data"), xytext=(-6, 0), textcoords="offset points", ha="right", va="center",
                           fontsize=9.5, fontweight="bold", color=INK, annotation_clip=False)
    hd = [plt.Rectangle((0, 0), 1, 1, fc=col, ec="white", hatch=hatch) for _, _, col, hatch in PARTS]
    fig.legend(hd, [q[1] for q in PARTS], loc="upper right", bbox_to_anchor=(0.995, 0.955), ncol=4, frameon=False, fontsize=9.5)
    fig.suptitle("손목 보정을 넣고 꽂기 → 조이기를 이어 돌렸을 때 30 회가 어디서 끝나는가", x=0.012, ha="left", fontsize=13.5, fontweight="bold", color=INK)
    fig.text(0.012, 0.01, "시뮬 val 30 seed (810000–810029) · 스터드 16 mm 가정 · 잡는 높이 약 155 mm · 깔때기 필터 + 곧게 내려감 · 조이기 = 규약 v3 구성 · '보정 없음' 은 앞선 연결 평가 (v1) · "
             "합성 조작자 · 서보·마찰은 모델 값 — 실물 결과가 아님", fontsize=8.5, color=MUTED)
    fig.tight_layout(rect=(0, 0.03, 1, 0.925), w_pad=2.0)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    fig.savefig(a.out); plt.close(fig)
    print("saved", a.out)
