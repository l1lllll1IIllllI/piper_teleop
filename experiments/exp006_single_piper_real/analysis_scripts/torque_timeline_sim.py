"""exp006 E: 시뮬 T4 에피소드 1 개를 다시 돌려 토크 검증 공통 시간축(casil/single_arm/torque_timeline.py COLS)을 기록하고 그림.

  python torque_timeline_sim.py --out results/torque_timeline/<이름> --seed 12 --run diffusion_h10st10_c16_s0 --tau_cap 1.2

동작은 원 실행과 같다 (필터를 감싸 기록만). 결과: timeline.csv, episode.json (run_episode 결과), timeline.png.
나사 토크 열은 시뮬 진단(특권)이며 실측이 아니다.
"""
import argparse, json, os, sys
import numpy as np
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "scripts"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--seed", type=int, default=12)
    ap.add_argument("--run", default="diffusion_h10st10_c16_s0")
    ap.add_argument("--tau_cap", type=float, default=1.2)
    ap.add_argument("--ddim", type=int, default=50)
    a = ap.parse_args()
    out = a.out if os.path.isabs(a.out) else os.path.join(ROOT, a.out)
    assert not os.path.exists(out), out
    os.makedirs(out)
    os.chdir(ROOT)
    import casil.control.skill_safety as SS
    from casil.single_arm.torque_timeline import SimTimelineSafety, save_csv
    from build_t4_skill_dataset import DEFAULT_EXPERT_KW, DEFAULT_T4_KW
    from casil.tasks.t4_four_legs import T4Task, T4Config, run_episode
    rows = []
    orig_make = SS.make_safety
    SS.make_safety = lambda env, spec: SimTimelineSafety(orig_make(env, spec), env, rows)      # SkillRunner.run 이 함수 안에서 import → 이 속성을 씀
    kw = dict(DEFAULT_T4_KW)
    kw["skill_policy"] = dict(ckpt=f"experiments/exp005_t4_skill_bc/{a.run}/model.pt", ens=0.0, execute=8, grip_modes=[0.0, 0.012, 0.035],
                              done_lift=0.015, infer_kw={"ddim_steps": a.ddim}, safety={"kind": "wrist_torque_cbf", "tau_cap": a.tau_cap, "gamma": 1.0})
    task = T4Task(T4Config(expert_kw=DEFAULT_EXPERT_KW, **kw))
    res = run_episode(a.seed, task=task)
    for r in rows:
        r["t"] = r["t"] - task.t0
    save_csv(os.path.join(out, "timeline.csv"), rows)
    json.dump(dict(seed=a.seed, run=a.run, tau_cap=a.tau_cap, ddim=a.ddim, result=res, n_rows=len(rows)),
              open(os.path.join(out, "episode.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=str)
    plot(rows, a, os.path.join(out, "timeline.png"))
    print("저장", out, "행", len(rows), "성공", res.get("success"), "잠김", res.get("n_locked"))


def plot(rows, a, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    for f in ("Malgun Gothic", "NanumGothic"):
        if any(x.name == f for x in font_manager.fontManager.ttflist):
            plt.rcParams["font.family"] = f; break
    plt.rcParams["axes.unicode_minus"] = False
    segs = sorted({(r["arm"], r["hole"]) for r in rows if r["hole"] >= 0}, key=lambda x: (x[1] not in (2, 3), x))
    names = {0: "L 가까운", 1: "R 가까운", 2: "L 먼", 3: "R 먼"}
    fig, ax = plt.subplots(3, len(segs), figsize=(4.2 * len(segs), 8.2), sharex="col", squeeze=False)
    for j, (arm, hole) in enumerate(segs):
        R = [r for r in rows if r["arm"] == arm and r["hole"] == hole]
        t = np.array([r["t"] for r in R])
        g = lambda k: np.array([r[k] for r in R], float)
        a0 = ax[0, j]
        a0.plot(t, g("tau_wrist_obs"), color="#222222", lw=1.0, label="관측 손목 토크 (서보 힘)")
        a0.plot(t, g("tau_pred_orig"), color="#C44E52", lw=0.8, alpha=0.8, label="예측: 원래 명령")
        a0.plot(t, g("tau_pred_applied"), color="#4C72B0", lw=0.8, alpha=0.8, label="예측: 적용 명령")
        for s in (1, -1):
            a0.axhline(s * a.tau_cap, color="#888888", ls="--", lw=0.8)
        iv = g("intervened") > 0
        a0.scatter(t[iv], np.full(iv.sum(), a.tau_cap * 1.15), marker="|", color="#C44E52", s=30, label="개입")
        a0.set_ylim(-2.2, 2.2); a0.set_title(f"{arm} 팔 · {names.get(hole, hole)} 구멍", fontsize=10)
        a1 = ax[1, j]
        a1.plot(t, g("cmd6_orig"), color="#C44E52", lw=0.8, label="원래 Δq6")
        a1.plot(t, g("cmd6_applied"), color="#4C72B0", lw=0.8, label="적용 Δq6")
        a2 = ax[2, j]
        a2.plot(t, -g("tau_thread_sim"), color="#55A868", lw=1.0, label="나사 토크 (시뮬 진단, 조이는 방향 +)")
        lk = g("locked") > 0
        if lk.any():
            a2.axvline(t[np.argmax(lk)], color="#55A868", ls=":", lw=1.0, label="잠김")
        a2.axhline(4.0, color="#888888", ls="--", lw=0.8)
        a2.set_xlabel("시뮬 시각 (s)")
        if j == 0:
            a0.set_ylabel("손목 토크 (N·m)"); a1.set_ylabel("joint6 명령 잔차 (rad)"); a2.set_ylabel("나사 토크 (N·m)")
            for x in (a0, a1, a2):
                x.legend(fontsize=7, loc="upper left", frameon=False)
    fig.suptitle(f"토크 검증 공통 시간축 — T4 dev seed {a.seed}, {a.run}, 손목 토크 CBF τ_cap {a.tau_cap} "
                 f"(점선: 상한 ±{a.tau_cap}, 나사 손상 기준 4.0 — 시뮬 가정값)", fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(path, dpi=120)


if __name__ == "__main__":
    main()
