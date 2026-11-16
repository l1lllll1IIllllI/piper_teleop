"""안전층(손목 토크 CBF 1.2 N·m) 요약 그림: (a) 필터 없음 vs 필터의 4 개 성공률 (val 24 선택 모델, dev 48·held-out 48 × 3 모델), 손상 표기,
(b) 구간별 나사 최대 토크(특권) 분포 — 필터 없음(val 기준 재실행) vs 필터 (val·dev·held-out), 손상 기준 4.0 N·m 과 상한 1.2 표시.
  python exp005_safety_fig.py <out.png>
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


def one(pat):
    ds = sorted(glob.glob(os.path.join(R, pat)))
    assert len(ds) == 1, (pat, ds)
    return ds[0]


def summ(pat):
    s = json.load(open(os.path.join(one(pat), "summary.json"), encoding="utf-8"))
    return s["success"], s["n"], s["damaged"]


def peaks(pat):
    out = []
    for l in open(os.path.join(one(pat), "episodes.jsonl"), encoding="utf-8"):
        e = json.loads(l)
        for a in ("L", "R"):
            for x in e["log"].get(a, []):
                if "peak_tau" in x:
                    out.append(x["peak_tau"])
    return np.array(out)


MODELS = [("Diffusion s0", "diffs0"), ("Diffusion s1", "diffs1"), ("지그 제거 s1 (손상)", "nojigs1")]
SPLITS = [("val 24", "*n24_seed500000_val_skill_{m}_ddim50_exec8_snap_lift15{suf}_2026*"), ("dev 48", "*n48_seed0_dev_skill_{m}_ddim50_exec8_snap_lift15{suf}_2026*"),
          ("held-out 48", "*n48_seed100000_heldout_skill_{m}_ddim50_exec8_snap_lift15{suf}_2026*")]


def main():
    out = Path(sys.argv[1]); assert not out.exists(), out
    fig, axs = plt.subplots(1, 2, figsize=(14.5, 5.6), gridspec_kw=dict(width_ratios=[1.5, 1]))
    ax = axs[0]
    labels, xs = [], []
    k = 0
    for sname, pat in SPLITS:
        for mname, m in MODELS:
            if sname == "val 24" and m != "nojigs1":
                continue
            base = summ(pat.format(m=m, suf="")) if not (sname == "val 24") else summ(pat.format(m=m, suf="_rerun"))
            filt = summ(pat.format(m=m, suf="_tcbf12"))
            for j, ((a, n, dmg), col, lab) in enumerate(((base, "#BBBBBB", "필터 없음"), (filt, "#4C72B0", "손목 토크 CBF 1.2 N·m"))):
                x = k + (j - 0.5) * 0.38
                ax.bar(x, a / n, 0.36, color=col, label=lab if k == 0 else None)
                ax.text(x, a / n + 0.012, f"{a}/{n}", ha="center", fontsize=8)
                if dmg:
                    ax.text(x, a / n - 0.06, f"손상 {dmg}", ha="center", fontsize=7.5, color="#C44E52")
            labels.append(f"{sname}\n{mname}"); xs.append(k); k += 1
    ax.set_xticks(xs); ax.set_xticklabels(labels, fontsize=7.5); ax.set_ylim(0.6, 1.13); ax.grid(axis="y", alpha=0.25)
    ax.set_ylabel("4 다리 모두 잠김 (손상 0)")
    ax.set_title("(a) 같은 정책·같은 시드, 안전층만 추가 — 성공률과 손상", fontsize=11)
    ax.legend(frameon=False, fontsize=9, loc="upper left", ncol=2)

    ax = axs[1]
    rows = [("필터 없음 · val (지그 제거 s1 재실행)", "*n24_seed500000_val_skill_nojigs1_ddim50_exec8_snap_lift15_rerun_2026*", "#BBBBBB")]
    for sname, pat in SPLITS:
        for mname, m in MODELS:
            if sname == "val 24" and m != "nojigs1":
                continue
            rows.append((f"CBF 1.2 · {sname} {mname}", pat.format(m=m, suf="_tcbf12"), "#4C72B0"))
    for i, (lab, pat, col) in enumerate(rows):
        p = peaks(pat)
        if len(p) == 0:
            continue
        ax.scatter(p, np.full(len(p), i) + np.random.default_rng(0).uniform(-0.18, 0.18, len(p)), s=6, color=col, alpha=0.5)
        ax.plot([np.percentile(p, 95)], [i], "k|", ms=14)
        ax.text(min(p.max() * 1.08, 6.5), i, f"max {p.max():.2f}  p95 {np.percentile(p, 95):.2f}", va="center", fontsize=7.5)
    ax.axvline(4.0, color="#C44E52", ls="--", lw=1); ax.text(4.02, len(rows) - 0.6, "손상 4.0", color="#C44E52", fontsize=8)
    ax.axvline(1.2, color="#4C72B0", ls=":", lw=1); ax.text(1.22, len(rows) - 0.6, "상한 1.2", color="#4C72B0", fontsize=8)
    ax.set_yticks(range(len(rows))); ax.set_yticklabels([r[0] for r in rows], fontsize=7.5); ax.invert_yaxis()
    ax.set_xscale("log"); ax.set_xlim(0.2, 8); ax.set_xticks([0.2, 0.5, 1, 2, 4, 8]); ax.set_xticklabels(["0.2", "0.5", "1", "2", "4", "8"]); ax.minorticks_off()
    ax.set_xlabel("구간별 나사 최대 토크 (N·m, 특권 진단, | = p95)"); ax.grid(axis="x", alpha=0.25)
    ax.set_title("(b) 잠긴 다리에 걸린 토크 — 손상 여유", fontsize=11)
    fig.text(0.01, 0.01, "안전층 = joint6 액추에이터 힘(손목 토크 추정, 비특권) 에 대한 이산 CBF: 속도 유지 서보 모델 τ(다음) = kp·Δq6 - kv·ω6 로 잠겨 멈춘 손목을 계속 미는 명령을 clip. "
             "힘 상한(손 외력 추정 CBF 15–25 N) 은 val 0/24 로 제외 (safety_protocol.json). held-out 은 규약 고정 후 모델당 1 회.", fontsize=8, color="#555")
    fig.suptitle("exp005 안전층 (2026-11-02) — 손목 토크 CBF", fontsize=12.5)
    fig.tight_layout(rect=(0, 0.05, 1, 0.95))
    fig.savefig(out, dpi=130); print("저장", out)


if __name__ == "__main__":
    main()
