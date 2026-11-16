"""입력 어블레이션 학습 단계 그림: (a) val L1 곡선 — 기준 Diffusion(23 열) vs 토크 제거(22) vs 지그 제거(20) vs 둘 다 제거(19), seed 0·1,
(b) 제거 대상 관측 열의 train 분포 표준편차 (지그 측정값이 거의 상수라는 주의점).
  python exp005_input_ablation_train_fig.py <out.png>
"""
import json, sys
from pathlib import Path
import numpy as np
import h5py
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager

ROOT = Path(r"C:\Users\PC\Desktop\Claude\casil")
EXP = ROOT / "experiments" / "exp005_t4_skill_bc"
sys.path.insert(0, str(ROOT))
from casil.policies.skill_bc import FEAT_NAMES
for f in ("Malgun Gothic", "NanumGothic", "Gulim"):
    if any(x.name == f for x in font_manager.fontManager.ttflist):
        plt.rcParams["font.family"] = f; break
plt.rcParams["axes.unicode_minus"] = False
ARMS = [("기준 Diffusion (23 열)", "diffusion_h10st10_c16", "#DD8452"), ("손목 토크 제거 (22)", "diffusion_noTau_h10st10_c16", "#4C72B0"),
        ("지그 측정 제거 (20)", "diffusion_noJig_h10st10_c16", "#55A868"), ("둘 다 제거 (19)", "diffusion_noTauJig_h10st10_c16", "#8172B2")]


def log(run):
    L = json.loads((EXP / run / "train_log.json").read_text(encoding="utf-8"))
    return [r["epoch"] for r in L], [r["val_l1"] for r in L]


def main():
    out = Path(sys.argv[1]); assert not out.exists(), out
    fig, axs = plt.subplots(1, 2, figsize=(14, 5.4), gridspec_kw=dict(width_ratios=[1.45, 1]))
    ax = axs[0]
    for name, run, col in ARMS:
        for sd, ls in ((0, "-"), (1, "--")):
            ep, va = log(f"{run}_s{sd}")
            ax.plot(ep, va, ls, color=col, lw=2, label=f"{name} s{sd}: {va[-1]:.3f}")        # 끝값은 범례에 (선 끝 주석은 겹침)
    ax.set_yscale("log"); ax.set_yticks([0.05, 0.07, 0.1, 0.3, 1.0, 2.0]); ax.set_yticklabels(["0.05", "0.07", "0.1", "0.3", "1", "2"]); ax.minorticks_off()
    ax.set_xlabel("epoch"); ax.set_ylabel("val L1 (정규화 행동, DDIM 10 샘플, 앞 8192 샘플)")
    ax.set_title("(a) 학습 곡선 — 같은 데이터·구조·설정, 관측 열만 제거 (— seed 0, - - seed 1)", fontsize=11)
    ax.grid(alpha=0.25); ax.legend(frameon=False, fontsize=8, ncol=2, loc="upper right")

    ax = axs[1]
    with h5py.File(ROOT / "datasets/processed/t4_skill_v1.h5", "r") as f:
        X = np.concatenate([g["obs"][:] for g in f["segments"].values() if g.attrs["split"] == "train" and bool(g.attrs["success"])])
    feats = [("wrist_tau", "손목 토크 추정", 1.0, "N·m"), ("tip_off_x", "지그 다리 치우침 x", 1000.0, "mm"), ("tip_off_y", "지그 다리 치우침 y", 1000.0, "mm"),
             ("grasp_off", "지그 쥔 길이", 1000.0, "mm"), ("rel_x", "(참고) TCP-구멍 x", 1000.0, "mm"), ("rel_y", "(참고) TCP-구멍 y", 1000.0, "mm")]
    sds = [X[:, FEAT_NAMES.index(n)].std() * k for n, _, k, _ in feats]
    cols = ["#4C72B0", "#55A868", "#55A868", "#55A868", "#BBBBBB", "#BBBBBB"]
    y = np.arange(len(feats))
    ax.barh(y, sds, color=cols)
    for yi, s, (_, _, _, u) in zip(y, sds, feats):
        ax.text(s * 1.08, yi, f"{s:.2f} {u}", va="center", fontsize=9)
    ax.set_yticks(y); ax.set_yticklabels([lab for _, lab, _, _ in feats]); ax.invert_yaxis(); ax.set_xscale("log"); ax.set_xlim(0.03, 20)
    ax.set_xticks([0.03, 0.1, 0.3, 1, 3, 10]); ax.set_xticklabels(["0.03", "0.1", "0.3", "1", "3", "10"]); ax.minorticks_off()
    ax.set_xlabel("train 분포 표준편차 (토크 N·m, 나머지 mm)")
    ax.set_title("(b) 제거한 열의 변동 — 지그 측정값은 0.1–0.4 mm 로 거의 상수", fontsize=11)
    ax.grid(axis="x", alpha=0.25)
    fig.text(0.01, 0.01, "학습 6 개 완료 (60 epoch, 각 약 69 분). 손실은 롤아웃 성공과 어긋날 수 있어 (구조 어블레이션의 Diffusion 사례) 판단은 val 24 → dev 48 → held-out 48 롤아웃으로. "
             "(b) 의 지그 열은 시뮬 집기가 일정해 거의 상수 — 이 축의 '지그 제거' 결과는 이 분포 안에서의 기여임.", fontsize=8, color="#555")
    fig.suptitle("exp005 입력 어블레이션 (2026-11-01) — 학습 단계", fontsize=12.5)
    fig.tight_layout(rect=(0, 0.06, 1, 0.95))
    fig.savefig(out, dpi=130); print("저장", out)


if __name__ == "__main__":
    main()
