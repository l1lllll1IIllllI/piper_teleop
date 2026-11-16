"""reach_sweep.py 결과 그림: 다리 길이별 × 결합축 기울기별, (구멍 수평 거리, 높이) 칸마다 '가능한 방위각 수(0–3)'.
  python reach_fig.py <sweep 폴더> <out.png>
"""
import json, os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.colors import ListedColormap, BoundaryNorm

for f in ("Malgun Gothic", "NanumGothic", "Gulim"):
    if any(x.name == f for x in font_manager.fontManager.ttflist):
        plt.rcParams["font.family"] = f; break
plt.rcParams["axes.unicode_minus"] = False


def main():
    src, out = sys.argv[1], sys.argv[2]
    assert not os.path.exists(out), out
    rows = [json.loads(l) for l in open(os.path.join(src, "points.jsonl"), encoding="utf-8")]
    Ls = sorted({r["pt"]["L_out"] for r in rows})
    els = [0, 15, 30, 45, 60, 75]
    rs = sorted({r["pt"]["r"] for r in rows if r["pt"]["el"] < 90})
    zs = sorted({r["pt"]["hole"][2] for r in rows if r["pt"]["el"] < 90})
    cmap = ListedColormap(["#E8E8E8", "#C6DBEF", "#6BAED6", "#08519C"])
    norm = BoundaryNorm([-0.5, 0.5, 1.5, 2.5, 3.5], 4)
    fig, axes = plt.subplots(len(Ls), len(els), figsize=(2.55 * len(els), 2.6 * len(Ls) + 0.9), sharex=True, sharey=True)
    for i, L in enumerate(Ls):
        for j, el in enumerate(els):
            ax = axes[i, j]
            G = np.zeros((len(zs), len(rs)))
            arcs = []
            for r in rows:
                p = r["pt"]
                if p["L_out"] == L and p["el"] == el and r["feasible"]:
                    G[zs.index(p["hole"][2]), rs.index(p["r"])] += 1
                    arcs.append(r["res"]["twist_arc_min_deg"])
            ax.imshow(G, origin="lower", cmap=cmap, norm=norm, aspect="auto",
                      extent=(rs[0] - 0.025, rs[-1] + 0.025, -0.5, len(zs) - 0.5))
            ax.set_yticks(range(len(zs))); ax.set_yticklabels([f"{z:.2f}" for z in zs], fontsize=7.5)
            ax.tick_params(labelsize=7.5)
            n = int((G > 0).sum())
            ax.set_title(f"축 기울기 {el}°\n가능 칸 {n}" + (f", 1회 회전 중앙 {np.median(arcs):.0f}°" if arcs else ""), fontsize=8.5)
            if j == 0:
                ax.set_ylabel(f"L_out {L:.2f} m · 구멍 높이 z (m)", fontsize=8.5)
            if i == len(Ls) - 1:
                ax.set_xlabel("베이스 축 → 구멍 수평 거리 (m)", fontsize=8)
    cfg = json.load(open(os.path.join(src, "config.json"), encoding="utf-8"))["args"]
    handles = [plt.Rectangle((0, 0), 1, 1, color=cmap(k)) for k in range(4)]
    fig.legend(handles, ["불가", "방위각 1 개 가능", "2 개", "3 개 (0·30·60°) 모두"], loc="lower center", ncol=4, fontsize=8.5, frameon=False)
    fig.suptitle(f"단일 Piper · 베이스 = 작업면 높이 · 동축 파지 도달성 (관절 한계 {cfg['limits']}, 손목 카메라 {cfg['cam']})  "
                 f"— 축 90°(상판 뒤집어 바닥) 는 모든 위치 불가, 그림 생략. 모든 치수 가정값", fontsize=10)
    fig.tight_layout(rect=(0, 0.05, 1, 0.94))
    fig.savefig(out, dpi=130)
    print("저장", out)


if __name__ == "__main__":
    main()
