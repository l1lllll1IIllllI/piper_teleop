"""도달 범위 연구 (2026-10-29): 다음 양팔 과제 선택 근거 — 각 팔이 상판 구멍 4 개·바닥 다리 위치에 닿는가.

현재 배치 SceneSpec 기본값(팔 간격 0.70 m, 베이스 높이 0.35 m, 둘 다 +x). 왼팔(L, +y)만 계산하고 오른팔은 y 대칭으로 얻음.
판정 (layout_search.py 와 같은 근사: 위에서 잡기 자세 yaw 12 개(30° 간격) 독립 IK, 위치 < 2 mm & 자세 < 3°, 경로·자기충돌 미검사):
  - 구멍 작업 = TCP 높이 0.42 m(끼우기 시작)와 0.39 m(완전 체결) 둘 다에서 성공하는 yaw 수
  - 바닥 다리 집기 = 눕힌 다리 위 TCP 높이 0.04 m 에서 성공하는 yaw 수
상판 놓는 방식 두 가지: 긴 변 y (현재 장면), 긴 변 x (90° 돌림). 상판 중심 SceneSpec.top_center (0.38, 0).

(기존 scripts/reach_study.py = 2026-10-27 배치 선정 전 분석, 별개)
  python scripts/reach_holes.py  → results/reach/<시각>/ (reach_L.npz, summary.json, reach.png)
"""
import json, os, sys, time
from datetime import datetime
from multiprocessing import Pool
import numpy as np
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

XS = np.round(np.arange(-0.10, 0.76, 0.03), 3)
YS = np.round(np.arange(-0.45, 0.85, 0.03), 3)
YAWS = np.radians(np.arange(0, 360, 30))
Z_HOLE = (0.42, 0.39)
Z_FLOOR = 0.04


def row(x):
    from casil.envs.bimanual_utter import BimanualUtterEnv, down_rot
    env = BimanualUtterEnv()
    out = np.zeros((len(YS), 2), int)            # [구멍 작업 yaw 수, 바닥 집기 yaw 수]
    for j, y in enumerate(YS):
        if np.hypot(x, y - 0.35) > 0.75:         # 베이스에서 0.75 m 밖은 계산 생략 (Piper 도달 ≈ 0.63 m)
            continue
        for k, zs in enumerate((Z_HOLE, (Z_FLOOR,))):
            n = 0
            for yaw in YAWS:
                good = True
                for z in zs:
                    _, pe, re = env.ik("L", [x, y, z], down_rot(yaw), restarts=4)
                    if pe > 2e-3 or re > np.radians(3):
                        good = False; break
                n += good
            out[j, k] = n
    return out


def lookup(G, x, y):
    i, j = np.abs(XS - x).argmin(), np.abs(YS - y).argmin()
    return int(G[i, j])


def main():
    from casil.envs.bimanual_utter import UtterSpec, SceneSpec
    out = os.path.join(ROOT, "results", "reach", f"{datetime.now():%Y%m%d-%H%M%S}")
    os.makedirs(out, exist_ok=False)
    w0 = time.time()
    with Pool(12) as p:
        G = np.stack(p.map(row, list(XS)))       # (nx, ny, 2) 왼팔
    np.savez(os.path.join(out, "reach_L.npz"), xs=XS, ys=YS, grid=G, yaws_deg=np.degrees(YAWS))
    u, sc = UtterSpec(), SceneSpec()
    cx, cy = sc.top_center
    hx, hy = u.top_x / 2 - u.hole_inset, u.top_y / 2 - u.hole_inset

    def arms(x, y, k):                           # 오른팔 = 왼팔 결과의 y 대칭
        return dict(L=lookup(G[:, :, k], x, y), R=lookup(G[:, :, k], x, -y))
    layouts = {"long_y(현재)": (hx, hy), "long_x(90°)": (hy, hx)}
    summ = dict(note="yaw 12 개 중 성공 수 (12 = 한 번 잡고 한 바퀴, 0 = 불가). 근사: 독립 IK, 경로·충돌 미검사, 3 cm 격자 최근접",
                top_center=[cx, cy], holes={}, sweet_T1=arms(0.18, 0.0, 0))
    for name, (ax, ay) in layouts.items():
        summ["holes"][name] = {f"({cx + sx * ax:.3f},{cy + sy * ay:.3f})": arms(cx + sx * ax, cy + sy * ay, 0)
                               for sx in (-1, 1) for sy in (-1, 1)}
    # 바닥 다리 집기: 각 팔이 닿는 바닥 영역 넓이 (yaw ≥ 1)와 두 팔 공통 영역
    fl = G[:, :, 1] > 0
    flR = fl[:, ::-1] if np.allclose(YS, -YS[::-1]) else None
    cell = 0.03 ** 2
    summ["floor_pick_area_m2_L"] = float(fl.sum() * cell)
    summ["wall_s"] = time.time() - w0
    json.dump(summ, open(os.path.join(out, "summary.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print(json.dumps(summ, ensure_ascii=False, indent=1))

    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams["font.family"] = "Malgun Gothic"
    fig, axs = plt.subplots(1, 2, figsize=(12, 6))
    for ax_, k, title in ((axs[0], 0, "구멍 작업 (TCP 0.42·0.39 m) 성공 yaw 수 — 왼팔"), (axs[1], 1, "바닥 다리 집기 (TCP 0.04 m) 성공 yaw 수 — 왼팔")):
        im = ax_.imshow(G[:, :, k].T, origin="lower", extent=[XS[0] - .015, XS[-1] + .015, YS[0] - .015, YS[-1] + .015],
                        cmap="Blues", vmin=0, vmax=12)
        for name, (ax2, ay2), ls in (("긴 변 y", (hx, hy), "-"), ("긴 변 x", (hy, hx), "--")):
            ax_.add_patch(plt.Rectangle((cx - u.top_x / 2 if ls == "-" else cx - u.top_y / 2, cy - u.top_y / 2 if ls == "-" else cy - u.top_x / 2),
                                        u.top_x if ls == "-" else u.top_y, u.top_y if ls == "-" else u.top_x, fill=False, ls=ls, ec="k"))
            ax_.plot([cx + s1 * ax2 for s1 in (-1, 1) for _ in (0, 1)], [cy + s2 * ay2 for _ in (0, 1) for s2 in (-1, 1)], "o" if ls == "-" else "x", c="k")
        ax_.plot([0, 0], [0.35, -0.35], "s", c="tab:red", ms=10)
        ax_.set_title(title, fontsize=10); ax_.set_xlabel("x (m)"); ax_.set_ylabel("y (m)"); ax_.set_aspect("equal")
        fig.colorbar(im, ax=ax_, shrink=0.7)
    fig.suptitle("팔 베이스(빨강) L=(0, +0.35), R=(0, −0.35). 상판: 실선 = 긴 변 y(현재), 점선 = 긴 변 x. 오른팔 = y 대칭")
    fig.tight_layout(); fig.savefig(os.path.join(out, "reach.png"), dpi=110)
    print("저장:", out)


if __name__ == "__main__":
    main()
