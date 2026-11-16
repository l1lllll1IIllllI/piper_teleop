"""정책 구조 어블레이션 요약 그림: val 24 / dev 48 / held-out 48 의 4 개 성공률 — 전문가, ChunkMLP, ACT, Diffusion (학습 seed 0·1 각각 표시).
  python exp005_ablation_fig.py <out.png>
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


def succ(pat):
    ds = sorted(glob.glob(os.path.join(R, pat)))
    assert len(ds) == 1, (pat, ds)
    s = json.load(open(os.path.join(ds[0], "summary.json"), encoding="utf-8"))
    return s["success"], s["n"]


EXPERT = {"val 24": "*n24_seed500000_pick_cam_nearq6R_priorRL_*", "dev 48": "*n48_seed0_pick_cam_nearq6R_priorRL_2026*", "held-out 48": "*n48_seed100000_heldout_pick_cam_nearq6R_priorRL_*"}
ARMS = {
    "ChunkMLP (L1 회귀)": {"val 24": ["*val_skill_h10st10s{s}_exec8_snap_lift15_*"], "dev 48": ["*dev_skill_h10st10s{s}_*"], "held-out 48": ["*heldout_skill_h10st10s{s}_*"]},
    "ACT형 (CVAE transformer)": {"val 24": ["*val_skill_acts{s}_exec8_snap_lift15_*"], "dev 48": ["*dev_skill_acts{s}_exec8_*"], "held-out 48": ["*heldout_skill_acts{s}_exec8_*"]},
    "Diffusion Policy (DDIM 50)": {"val 24": ["*val_skill_diffs{s}_ddim50_*"], "dev 48": ["*dev_skill_diffs{s}_ddim50_*"], "held-out 48": ["*heldout_skill_diffs{s}_ddim50_*"]},
}
COL = {"전문가": "#6E6E6E", "ChunkMLP (L1 회귀)": "#4C72B0", "ACT형 (CVAE transformer)": "#55A868", "Diffusion Policy (DDIM 50)": "#DD8452"}


def main():
    out = Path(sys.argv[1]); assert not out.exists(), out
    sets = ["val 24", "dev 48", "held-out 48"]
    fig, ax = plt.subplots(figsize=(11, 5.2))
    names = ["전문가"] + list(ARMS)
    w = 0.2; x = np.arange(len(sets))
    for k, name in enumerate(names):
        off = (k - 1.5) * w
        if name == "전문가":
            vals = [(22, 24)] + [succ(EXPERT[s]) for s in sets[1:]]       # val 참조 = 데이터셋 val 24 에피소드의 전문가 성공 22
            ys = [a / n for a, n in vals]
            b = ax.bar(x + off, ys, w * 0.9, color=COL[name], label=name)
            for r, (a, n) in zip(b, vals):
                ax.text(r.get_x() + r.get_width() / 2, a / n + 0.012, f"{a}/{n}", ha="center", fontsize=8)
            continue
        per_seed = []
        for s in sets:
            per_seed.append([succ(ARMS[name][s][0].format(s=sd)) for sd in (0, 1)])
        ys = [np.mean([a / n for a, n in v]) for v in per_seed]
        b = ax.bar(x + off, ys, w * 0.9, color=COL[name], label=name + " (seed 0·1 평균)")
        for r, v in zip(b, per_seed):
            for (a, n), mk in zip(v, ("o", "s")):
                ax.plot(r.get_x() + r.get_width() / 2, a / n, mk, color="black", ms=4, mfc="white")
            ax.text(r.get_x() + r.get_width() / 2, max(a / n for a, n in v) + 0.012, f"{v[0][0]}·{v[1][0]}", ha="center", fontsize=8)
    ax.set_xticks(x); ax.set_xticklabels([f"{s}" for s in sets]); ax.set_ylim(0.5, 1.06)
    ax.set_ylabel("4 다리 모두 잠김 (손상 0)")
    ax.set_title("T4 기술 단위 BC 정책 구조 어블레이션 — 같은 데이터·같은 실행 규약 (○ seed 0, □ seed 1)", fontsize=11)
    ax.legend(frameon=False, fontsize=9, loc="upper center", bbox_to_anchor=(0.5, -0.08), ncol=4); ax.grid(axis="y", alpha=0.25)
    fig.text(0.01, 0.01, "held-out = seed 100000–100047, 규약 고정 후 구조·seed 당 1 회. ACT 는 열린 고리 8 스텝 (앙상블 0.1 은 val 11/24 로 탈락), Diffusion 은 DDIM 50 스텝 (10 스텝은 val 4·14/24).", fontsize=8, color="#555")
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    fig.savefig(out, dpi=130); print("저장", out)


if __name__ == "__main__":
    main()
