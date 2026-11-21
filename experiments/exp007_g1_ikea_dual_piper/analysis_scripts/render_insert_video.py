"""다리 꽂기 에피소드 영상 만들기 (exp007, 2026-11-17, 발표 자료용). 시뮬 전용 — 로봇에 연결하지 않음.

같은 seed · 같은 실제 사람 궤적 (human_reaches_teleop_v1) · 같은 조준 오차에서 필터만 바꿔 돌리고, 구멍 근처 확대 화면을 나란히 붙인 webm (VP9) 을 만든다.
조건 이름은 eval_insert_human.filter_kw 형식 ('none', 'bloom_funnel_g20', 'bloom_funnel_g20_meas+gov15' …). 손목 서보 보정 (COMP_WRIST_P) 은 --comp 로.

    python render_insert_video.py --seed 810005 --traj_i 5 --e 4 --comp \
        --conds none,bloom_funnel_g20,bloom_funnel_g20_meas+gov15 --out results/exp007/videos/insert_human_s810005_t5_e4
"""
import argparse
import json
import os
import sys

import cv2
import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, ROOT); sys.path.insert(0, HERE)

import eval_insert_funnel as E          # noqa: E402
import eval_insert_human as EH          # noqa: E402
from casil.teleop_sim import insert_task  # noqa: E402
from casil.teleop_sim.human_operator import ReplayOperator  # noqa: E402

W_, H_ = 640, 480


def run(cond, seed, ti, e_mm, comp, traj_path):
    E._init_worker()
    env, aim_dir, _ = E.insert_env(seed, 0.155, "manual52")
    sim = E._sim("manual52", None)
    T, M = EH._trajs(traj_path)
    e = e_mm / 1000.0
    frames_c, frames_o, tips = [], [], []
    rend = mujoco.Renderer(sim.model, H_, W_)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    orig = insert_task.InsertExecutor.step

    def step(self, dpalm):
        out = orig(self, dpalm)
        hole = sim.hole_world(sim.hole_R)
        cam.lookat[:] = hole + np.array([0.0, 0.0, 0.012])
        cam.distance, cam.azimuth, cam.elevation = 0.17, 150.0, -6.0
        with sim.lock:
            rend.update_scene(sim.data, camera=cam)
            frames_c.append(rend.render().copy())
            rend.update_scene(sim.data, camera="overview")
            frames_o.append(rend.render().copy())
            tip, _, _ = sim.leg_pose()
            tips.append(1000 * (tip - hole))
        return out

    insert_task.InsertExecutor.step = step
    try:
        r, _ = insert_task.rollout_insert(sim, seed, env, aim_xy=(e * np.cos(aim_dir), e * np.sin(aim_dir)),
                                          funnel=EH.filter_kw(cond), servo_comp=E.COMP_WRIST_P if comp else None,
                                          operator=lambda s, aim3: ReplayOperator(T[ti], aim3, i_stop=M[ti]["i_stop"]))
    finally:
        insert_task.InsertExecutor.step = orig
    return r, frames_c, frames_o, np.array(tips)


LABEL = {"none": "No assistance", "ours": "Command-tip funnel (ours v1)", "bloom_funnel_g20": "Command-level CBF",
         "bloom_funnel_g20_meas": "Measured-state funnel CBF", "bloom_funnel_g20_meas+gov15": "Measured-state funnel + speed governor"}


def caption(img, title, sub, ok, tip=None):
    img = img.copy()
    cv2.rectangle(img, (0, 0), (W_, 58), (24, 24, 27), -1)
    cv2.putText(img, title, (14, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.68, (245, 245, 245), 2, cv2.LINE_AA)
    cv2.putText(img, sub, (14, 49), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (200, 200, 200), 1, cv2.LINE_AA)
    if tip is not None:
        lat, hgt = float(np.hypot(tip[0], tip[1])), float(tip[2])
        cv2.rectangle(img, (0, H_ - 40), (W_, H_), (24, 24, 27), -1)
        cv2.putText(img, f"tip lateral error {lat:5.1f} mm   height above mouth {hgt:6.1f} mm", (14, H_ - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (235, 235, 235), 1, cv2.LINE_AA)
    if ok is not None:
        col = (80, 200, 120) if ok else (225, 70, 70)
        cv2.rectangle(img, (W_ - 128, 10), (W_ - 12, 48), col, -1)
        cv2.putText(img, "SEATED" if ok else "FAILED", (W_ - 120, 37), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (20, 20, 20), 2, cv2.LINE_AA)
    return img


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, required=True)
    ap.add_argument("--traj_i", type=int, required=True)
    ap.add_argument("--e", type=float, default=4.0)
    ap.add_argument("--comp", action="store_true")
    ap.add_argument("--conds", default="none,bloom_funnel_g20,bloom_funnel_g20_meas+gov15")
    ap.add_argument("--traj", default=os.path.join(ROOT, "results/exp007/human_reaches_teleop_v1.npz"))
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    runs, meta = [], []
    for c in a.conds.split(","):
        r, fc, fo, tips = run(c, a.seed, a.traj_i, a.e, a.comp, a.traj)
        runs.append((c, r, fc, fo, tips))
        meta.append(dict(cond=c, success=bool(r.get("success")), engaged=bool(r.get("engaged")), tip_lat_mm_at_mouth=r.get("tip_lat_mm_at_mouth"),
                         f_contact_max=r.get("f_contact_max"), tilt_deg=r.get("tilt_deg"), n_frames=len(fc), tips_mm=tips.round(2).tolist()))
        print(c, "success", r.get("success"), "frames", len(fc), flush=True)
    n = min(len(x[2]) for x in runs)
    ow = cv2.VideoWriter(a.out + "_overview.webm", cv2.VideoWriter_fourcc(*"VP90"), 30, (W_, H_))
    for k in range(n):
        ow.write(cv2.cvtColor(runs[-1][3][k], cv2.COLOR_RGB2BGR))
    ow.release()
    sub = f"seed {a.seed} · human traj {a.traj_i} · aim error {a.e:.0f} mm · {'wrist servo comp' if a.comp else 'no comp'}"
    vw = cv2.VideoWriter(a.out + "_side.webm", cv2.VideoWriter_fourcc(*"VP90"), 30, (W_ * len(runs), H_))
    for k in range(n):
        last = k >= n - 45
        tiles = [caption(fc[k], LABEL.get(c, c), sub if i == 0 else "", bool(r.get("success")) if last else None, tp[k]) for i, (c, r, fc, fo, tp) in enumerate(runs)]
        vw.write(cv2.cvtColor(np.concatenate(tiles, axis=1), cv2.COLOR_RGB2BGR))
    vw.release()
    for c, r, fc, fo, tp in runs:     # 정지 화면: 입구 도달 순간 + 마지막
        cv2.imwrite(f"{a.out}_{c.replace('+', '_')}_last.png", cv2.cvtColor(fc[n - 1], cv2.COLOR_RGB2BGR))
        cv2.imwrite(f"{a.out}_{c.replace('+', '_')}_overview.png", cv2.cvtColor(fo[n // 2], cv2.COLOR_RGB2BGR))
    still = np.concatenate([caption(fc[n - 1], LABEL.get(c, c), "", bool(r.get("success")), tp[n - 1]) for c, r, fc, fo, tp in runs], axis=1)
    cv2.imwrite(a.out + "_side_still.png", cv2.cvtColor(still, cv2.COLOR_RGB2BGR))
    with open(a.out + ".json", "w") as f:
        json.dump(dict(seed=a.seed, traj_i=a.traj_i, e_mm=a.e, comp=a.comp, runs=meta), f)
    print("saved", a.out)


if __name__ == "__main__":
    main()
