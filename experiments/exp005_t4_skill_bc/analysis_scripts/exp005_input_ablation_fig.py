"""입력 어블레이션 롤아웃 요약 그림: val 24 / dev 48 / held-out 48 의 4 개 성공률 — 전문가, 기준 Diffusion(23 열), 손목 토크 제거(22), 지그 측정 제거(20),
둘 다 제거(19). 학습 seed 0·1 각각 표시, 손상 에피소드가 있으면 빨간 글자로 표기 (성공 수에는 이미 제외돼 있음).
  python exp005_input_ablation_fig.py <out.png>
"""
import glob, json, os, sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager

R = r"C:\Users\PC\Desktop\Claude\casil\results\t4"
for f in ("Malgun Gothic", "NanumGothic", "Gulim"):
    if any(x.name == f for x in font_manager.fontManager.ttflist):
        plt.rcParams["font.family"] = f; break
plt.rcParams["axes.unicode_minus"] = False


def summ(pat):
    ds = sorted(glob.glob(os.path.join(R, pat)))
    assert len(ds) == 1, (pat, ds)
    s = json.load(open(os.path.join(ds[0], "summary.json"), encoding="utf-8"))
    return s["success"], s["n"], s["damaged"]


SETS = ["val 24", "dev 48", "held-out 48"]
EXPERT = {"dev 48": "*n48_seed0_pick_cam_nearq6R_priorRL_2026*", "held-out 48": "*n48_seed100000_heldout_pick_cam_nearq6R_priorRL_*"}
ARMS = {  # 이름 → (태그 조각, 색)
    "기준 Diffusion (23 열)": ("diffs{s}", "#DD8452"),
    "손목 토크 제거 (22)": ("notaus{s}", "#4C72B0"),
    "지그 측정 제거 (20)": ("nojigs{s}", "#55A868"),
    "둘 다 제거 (19)": ("notaujigs{s}", "#8172B2"),
}
PREFIX = {"val 24": "*n24_seed500000_val_skill_", "dev 48": "*n48_seed0_dev_skill_", "held-out 48": "*n48_seed100000_heldout_skill_"}


def main():
    out = Path(sys.argv[1]); assert not out.exists(), out
    fig, ax = plt.subplots(figsize=(12, 5.4))
    names = ["전문가"] + list(ARMS)
    w = 0.16; x = np.arange(len(SETS))
    for k, name in enumerate(names):
        off = (k - 2) * w
        if name == "전문가":
            vals = [(22, 24, 0)] + [summ(EXPERT[s]) for s in SETS[1:]]      # val 참조 = 데이터셋 val 24 에피소드의 전문가 성공 22
            b = ax.bar(x + off, [a / n for a, n, _ in vals], w * 0.9, color="#6E6E6E", label=name)
            for r, (a, n, _) in zip(b, vals):
                ax.text(r.get_x() + r.get_width() / 2, a / n + 0.012, f"{a}/{n}", ha="center", fontsize=8)
            continue
        tag, col = ARMS[name]
        per_seed = [[summ(PREFIX[s] + tag.format(s=sd) + "_ddim50_*") for sd in (0, 1)] for s in SETS]
        ys = [np.mean([a / n for a, n, _ in v]) for v in per_seed]
        b = ax.bar(x + off, ys, w * 0.9, color=col, label=name + " (seed 0·1 평균)")
        for r, v in zip(b, per_seed):
            cx = r.get_x() + r.get_width() / 2
            for (a, n, _), mk in zip(v, ("o", "s")):
                ax.plot(cx, a / n, mk, color="black", ms=4, mfc="white")
            ax.text(cx, max(a / n for a, n, _ in v) + 0.012, f"{v[0][0]}·{v[1][0]}", ha="center", fontsize=8)
            dmg = [d for _, _, d in v]
            if any(dmg):
                ax.text(cx, min(a / n for a, n, _ in v) - 0.035, "손상 " + "·".join(str(d) for d in dmg), ha="center", fontsize=7.5, color="#C44E52")
    ax.set_xticks(x); ax.set_xticklabels(SETS); ax.set_ylim(0.6, 1.08)
    ax.set_ylabel("4 다리 모두 잠김 (손상 0)")
    ax.set_title("T4 Diffusion Policy 입력 어블레이션 — 같은 데이터·구조·학습·실행 규약, 관측 열만 제거 (○ seed 0, □ seed 1)", fontsize=11)
    ax.legend(frameon=False, fontsize=9, loc="upper center", bbox_to_anchor=(0.5, -0.08), ncol=5); ax.grid(axis="y", alpha=0.25)
    fig.text(0.01, 0.01, "held-out = seed 100000–100047, input_ablation_protocol.json 고정 후 조건·seed 당 1 회 (val 로 아무것도 고르지 않음). "
             "'손상 a·b' = seed 0·1 의 나사산 손상 에피소드 수 (성공에서 제외됨). 지그 열은 train 표준편차 0.1–0.4 mm 로 거의 상수 — 이 시뮬 분포 안의 결과.", fontsize=8, color="#555")
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    fig.savefig(out, dpi=130); print("저장", out)


if __name__ == "__main__":
    main()
