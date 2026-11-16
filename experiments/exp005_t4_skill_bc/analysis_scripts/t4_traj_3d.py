"""t4_traj_record.py 기록으로 팔 궤적 3D 비교 그림.
  python t4_traj_3d.py full  <out.png> <seed> 라벨=폴더 [라벨=폴더 ...]   # 설정마다 3D 패널: 두 팔 TCP 궤적(단계별 선), 다리 최종 자세, 다른 다리 접촉 지점
  python t4_traj_3d.py skill <out.png> <seed> 라벨=폴더 [라벨=폴더 ...]   # 구멍마다 3D 패널: 기술 구간(넣기·조이기·놓기) TCP 궤적을 구멍 기준(mm)으로 설정끼리 겹침
"""
import json, os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager

for f in ("Malgun Gothic", "NanumGothic", "Gulim"):
    if any(x.name == f for x in font_manager.fontManager.ttflist):
        plt.rcParams["font.family"] = f; break
plt.rcParams["axes.unicode_minus"] = False

ARM_COL = {"L": "#4C72B0", "R": "#DD8452"}
CFG_COL = ["#444444", "#4C72B0", "#DD8452", "#55A868", "#C44E52"]
HOLE_NAME = {0: "L 가까운", 1: "R 가까운", 2: "L 먼", 3: "R 먼"}


def load(folder, seed):
    z = np.load(os.path.join(folder, f"seed{seed}.npz"))
    j = json.load(open(os.path.join(folder, f"seed{seed}.json"), encoding="utf-8"))
    return {k: z[k] for k in z.files}, j


def outcome(j):
    r = j["result"]
    return f"{'성공' if r['success'] else '실패'} 잠김 {r['n_locked']}/4, 다른 다리 접촉 {r['arm_other_leg_steps']} 스텝 (최대 {r['arm_other_leg_maxN']:.1f} N)"


def full(out, seed, items):
    n = len(items)
    fig = plt.figure(figsize=(6.2 * n, 6.4))
    for k, (lab, folder) in enumerate(items):
        z, j = load(folder, seed)
        ax = fig.add_subplot(1, n, k + 1, projection="3d")
        for a in ("L", "R"):
            p, ph = z[f"tcp_{a}"], z[f"phase_{a}"]
            ax.plot(*p.T, color=ARM_COL[a], lw=0.6, alpha=0.35)                       # 전체 (집기·운반·대기 포함)
            sk = np.where(ph == 2, 1.0, np.nan)                                           # 기술 구간만 굵게
            ax.plot(*(p * sk[:, None]).T, color=ARM_COL[a], lw=1.8, label=f"{a} 팔 (굵게 = 기술 구간)")
        meta = j["meta"]
        lp, la = z["leg_pos"][-1], z["leg_ax"][-1]
        for i in range(4):
            s0 = lp[i] + la[i] * meta["stud_len"]; s1 = s0 + la[i] * meta["leg_len"]
            ax.plot(*np.stack([s0, s1]).T, color="#999999", lw=3, alpha=0.6)
        hs = np.array(meta["holes_true"])
        ax.scatter(*hs.T, color="k", marker="o", s=14)
        t = z["t"]
        cons = j["contacts"]
        if cons:
            pts = np.array([z[f"tcp_{c[1]}"][min(np.searchsorted(t, c[0]), len(t) - 1)] for c in cons])
            fn = np.array([c[4] for c in cons])
            ax.scatter(*pts.T, color="#C44E52", marker="x", s=20 + 6 * fn, label="다른 다리 접촉 (그 팔 TCP 위치, 크기 = 힘)")
        ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)"); ax.set_zlabel("z (m)")
        ax.set_xlim(-0.05, 0.75); ax.set_ylim(-0.45, 0.45); ax.set_zlim(0.0, 0.6)
        ax.view_init(elev=28, azim=-60)
        ax.set_title(f"{lab}\n{outcome(j)}", fontsize=9.5)
        if k == 0:
            ax.legend(fontsize=7.5, loc="upper left", frameon=False)
    fig.suptitle(f"T4 dev seed {seed} — 두 팔 TCP 궤적 (회색 막대 = 끝 시점 다리, 검은 점 = 구멍)", fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig.savefig(out, dpi=130)


def skill(out, seed, items):
    data = [(lab, *load(folder, seed)) for lab, folder in items]
    fig = plt.figure(figsize=(17.5, 4.8))
    for col, hole in enumerate((2, 3, 0, 1)):                          # 순서 = 실행 순서 (먼 구멍 먼저)
        ax = fig.add_subplot(1, 4, col + 1, projection="3d")
        for k, (lab, z, j) in enumerate(data):
            meta = j["meta"]
            a = "L" if hole in (0, 2) else "R"
            leg = meta["legs_of"][a][meta["plan"][a].index(hole)]
            m = (z[f"phase_{a}"] == 2) & (z[f"cur_{a}"] == leg)
            if not m.any():
                continue
            h = np.array(meta["holes_true"][hole])
            p = (z[f"tcp_{a}"][m] - h) * 1e3
            ax.plot(*p.T, color=CFG_COL[k], lw=1.2, alpha=0.9, label=lab)
            ax.scatter(*p[0], color=CFG_COL[k], marker="o", s=14)
            ax.scatter(*p[-1], color=CFG_COL[k], marker="s", s=14)
            r = j["result"]
            pl = next((x for x in r["per_leg"] if x["hole"] == hole), None)
            if pl is not None and not pl["locked"]:
                ax.text(*p[-1], " 안 잠김", color=CFG_COL[k], fontsize=7)
        ax.set_xlabel("x (mm)", fontsize=8); ax.set_ylabel("y (mm)", fontsize=8); ax.set_zlabel("z (mm)", fontsize=8, labelpad=2)
        ax.tick_params(labelsize=7)
        ax.set_box_aspect(None, zoom=0.85)
        ax.view_init(elev=22, azim=-55)
        ax.set_title(f"{HOLE_NAME[hole]} 구멍 (h{hole})", fontsize=10)
        if col == 0:
            ax.legend(fontsize=7.5, loc="upper left", frameon=False)
    fig.suptitle(f"T4 dev seed {seed} — 기술 구간(넣기·조이기·놓기) TCP 궤적, 구멍 중심 기준 (o 시작, ■ 끝)", fontsize=11.5)
    fig.tight_layout(rect=(0, 0, 1, 0.92))
    fig.savefig(out, dpi=130)


def main():
    mode, out, seed = sys.argv[1], sys.argv[2], int(sys.argv[3])
    assert not os.path.exists(out), out
    items = [tuple(x.split("=", 1)) for x in sys.argv[4:]]
    {"full": full, "skill": skill}[mode](out, seed, items)
    print("저장", out)


if __name__ == "__main__":
    main()
