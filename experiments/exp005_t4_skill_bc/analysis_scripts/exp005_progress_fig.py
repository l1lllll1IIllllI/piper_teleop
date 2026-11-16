"""exp005 진행 그림: (a) 학습 곡선 (MLP s0/s1, Diffusion s0, ACT s0 진행 중), (b) 4 개 성공률 val/dev/held-out, (c) held-out 다리별 성공.
  python exp005_progress_fig.py <out.png> [act_stdout_log]
"""
import json, re, sys
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager

ROOT = Path(r"C:\Users\PC\Desktop\Claude\casil")
EXP = ROOT / "experiments" / "exp005_t4_skill_bc"
for f in ("Malgun Gothic", "NanumGothic", "Gulim"):
    if any(x.name == f for x in font_manager.fontManager.ttflist):
        plt.rcParams["font.family"] = f; break
plt.rcParams["axes.unicode_minus"] = False
C = dict(mlp="#4C72B0", mlp1="#8FB3E0", diff="#DD8452", act="#55A868", expert="#6E6E6E")


def load_log(run):
    p = EXP / run / "train_log.json"
    if not p.exists():
        return None
    L = json.loads(p.read_text(encoding="utf-8"))
    return [r["epoch"] for r in L], [r["train_loss"] for r in L], [r["val_l1"] for r in L]


def parse_stdout(path, arch_line):
    """진행 중 학습의 stdout 에서 (epoch, train, val) — 해당 arch 의 첫 실행(seed 0)만."""
    if not path or not Path(path).exists():
        return None
    txt = Path(path).read_text(encoding="utf-8", errors="ignore")
    blocks = re.split(r"arch " + arch_line, txt)
    if len(blocks) < 2:
        return None
    ep, tr, va = [], [], []
    for m in re.finditer(r"epoch (\d+): train ([\d.]+)\s+val L1 ([\d.]+)", blocks[1]):
        ep.append(int(m.group(1))); tr.append(float(m.group(2))); va.append(float(m.group(3)))
    return (ep, tr, va) if ep else None


def main():
    out = Path(sys.argv[1]); act_log = sys.argv[2] if len(sys.argv) > 2 else None
    assert not out.exists(), f"이미 존재: {out}"
    fig, axs = plt.subplots(1, 3, figsize=(17, 5.6), gridspec_kw=dict(width_ratios=[1.25, 1, 1]))

    # (a) val L1 곡선 (실행과 같은 결정적 예측, 정규화 단위)
    ax = axs[0]
    curves = [("ChunkMLP s0", load_log("mlp_h10st10_c16_s0"), C["mlp"], "-"), ("ChunkMLP s1", load_log("mlp_h10st10_c16_s1"), C["mlp1"], "-"),
              ("Diffusion s0", load_log("diffusion_h10st10_c16_s0"), C["diff"], "-"),
              ("ACT s0 (진행 중)", load_log("act_h10st10_c16_s0") or parse_stdout(act_log, "act"), C["act"], "--")]
    for name, cur, col, ls in curves:
        if cur is None:
            continue
        ep, tr, va = cur
        ax.plot(ep, va, ls, color=col, lw=2, label=name)
        ax.annotate(f"{va[-1]:.3f}", (ep[-1], va[-1]), textcoords="offset points", xytext=(4, 0), fontsize=9, color=col, va="center")
    ax.set_yscale("log"); ax.set_xlabel("epoch"); ax.set_ylabel("val L1 (정규화 행동, 결정적 예측)")
    ax.set_yticks([0.03, 0.05, 0.1, 0.3, 1.0, 2.0]); ax.set_yticklabels(["0.03", "0.05", "0.1", "0.3", "1", "2"]); ax.minorticks_off()
    ax.set_title("(a) 학습 곡선 — 같은 데이터(1.8 s 이력, chunk 16)", fontsize=11)
    ax.grid(alpha=0.25); ax.legend(frameon=False, fontsize=9, loc="upper right")
    fig.text(0.01, 0.01, "(a) Diffusion 은 val 앞 8192 샘플·DDIM 10 스텝 샘플이라 수치 직접 비교 불가. 모델 선택은 이 손실이 아니라 val 24 롤아웃 성공률로 함.",
             fontsize=8, color="#555")

    # (b) 4 개 성공률
    ax = axs[1]
    groups = ["val 24", "dev 48", "held-out 48"]
    exp = [22 / 24, 45 / 48, 45 / 48]
    s0 = [16 / 24, 34 / 48, 29 / 48]; s1 = [19 / 24, 34 / 48, 32 / 48]
    import numpy as np
    x = np.arange(3); w = 0.26
    for off, vals, col, lab in ((-w, exp, C["expert"], "스크립트 전문가"), (0, s0, C["mlp"], "ChunkMLP s0"), (w, s1, C["mlp1"], "ChunkMLP s1")):
        b = ax.bar(x + off, vals, w * 0.92, color=col, label=lab)
        for r, v, n in zip(b, vals, (24, 48, 48)):
            ax.text(r.get_x() + r.get_width() / 2, v + 0.015, f"{round(v * n)}/{n}", ha="center", fontsize=7.5)
    ax.set_xticks(x); ax.set_xticklabels(groups); ax.set_ylim(0, 1.08); ax.set_ylabel("4 다리 모두 잠김 (손상 0)")
    ax.set_title("(b) 기준선 ChunkMLP vs 전문가 (ACT·Diffusion 은 학습 후)", fontsize=11)
    ax.legend(frameon=False, fontsize=9, loc="upper center", bbox_to_anchor=(0.5, -0.1), ncol=3); ax.grid(axis="y", alpha=0.25)

    # (c) held-out 다리별
    ax = axs[2]
    holes = ["L 먼", "L 가까운", "R 먼", "R 가까운"]
    E = [48, 47, 48, 46]; S0 = [47, 40, 41, 44]; S1 = [45, 41, 41, 44]
    x = np.arange(4)
    for off, vals, col, lab in ((-w, E, C["expert"], "전문가"), (0, S0, C["mlp"], "MLP s0"), (w, S1, C["mlp1"], "MLP s1")):
        b = ax.bar(x + off, [v / 48 for v in vals], w * 0.92, color=col, label=lab)
        for r, v in zip(b, vals):
            ax.text(r.get_x() + r.get_width() / 2, v / 48 + 0.012, str(v), ha="center", fontsize=8.5)
    ax.set_xticks(x); ax.set_xticklabels(holes); ax.set_ylim(0.6, 1.05); ax.set_ylabel("다리별 잠김 / 48")
    ax.set_title("(c) held-out 다리별 — L 가까운·R 먼에서 손실", fontsize=11)
    ax.legend(frameon=False, fontsize=9, loc="upper center", bbox_to_anchor=(0.5, -0.1), ncol=3); ax.grid(axis="y", alpha=0.25)
    fig.suptitle("exp005 T4 기술 단위 BC: 기준선 결과와 정책 구조 어블레이션 학습 진행 (2026-11-01)", fontsize=12.5)
    fig.tight_layout(rect=(0, 0.04, 1, 0.95))
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=130)
    print("저장", out)


if __name__ == "__main__":
    main()
