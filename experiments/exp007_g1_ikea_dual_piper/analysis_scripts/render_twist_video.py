"""조이기 시연 영상 (exp007, 2026-11-17, 발표 자료용). 시뮬 전용.

gen_statgen_demos 와 같은 방식 (StatTwist = 공개 G1 IKEA 조이기 통계 → 원본 piper_teleop ArmTeleop → MuJoCo 양팔 Piper) 으로
한 seed 의 조이기 시연을 돌리며 화면을 찍는다. 정책 영상이 아니라 '학습 데이터가 되는 시연' 영상이다.
시뮬 시간 기준 --speed 배속 (기본 4) 으로 30 fps webm (VP9) + 정지 화면.

    python render_twist_video.py --seed 800003 --out results/exp007/videos/twist_demo_s800003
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

from gen_statgen_demos import env_params  # noqa: E402
from casil.teleop_sim.replay import StatTwist, replay_twist  # noqa: E402
from casil.teleop_sim.scene import DualPiperSim  # noqa: E402

W_, H_ = 640, 480


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=800003)
    ap.add_argument("--speed", type=float, default=4.0)
    ap.add_argument("--max_sec", type=float, default=120.0)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    sim = DualPiperSim()
    rend = mujoco.Renderer(sim.model, H_, W_)
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    frames_c, frames_o = [], []
    nxt = [None]
    dt_frame = a.speed / 30.0
    orig = DualPiperSim.step

    def step(self, n=1):
        out = orig(self, n)
        if nxt[0] is None:
            nxt[0] = self.time
        if self.time >= nxt[0]:
            nxt[0] += dt_frame
            hole = self.hole_world(self.hole_R)
            cam.lookat[:] = hole + np.array([0.0, 0.0, 0.06])
            cam.distance, cam.azimuth, cam.elevation = 0.42, 200.0, -28.0
            rend.update_scene(self.data, camera=cam); frames_c.append(rend.render().copy())
            rend.update_scene(self.data, camera="overview"); frames_o.append(rend.render().copy())
        return out

    DualPiperSim.step = step
    try:
        s, rec = replay_twist(None, None, sim, rt=StatTwist(a.seed, cycles=45), record=True,
                              stop_when_tight=True, seed=a.seed, max_sec=a.max_sec, **env_params(a.seed))
    finally:
        DualPiperSim.step = orig
    print("frames", len(frames_c), "summary keys", list(s)[:12] if isinstance(s, dict) else type(s), flush=True)
    ok = bool(s.get("tight")) if isinstance(s, dict) else None
    vw = cv2.VideoWriter(a.out + ".webm", cv2.VideoWriter_fourcc(*"VP90"), 30, (W_ * 2, H_))
    for fc, fo in zip(frames_c, frames_o):
        tile = np.concatenate([fo, fc], axis=1)
        vw.write(cv2.cvtColor(tile, cv2.COLOR_RGB2BGR))
    vw.release()
    if frames_c:
        cv2.imwrite(a.out + "_still.png", cv2.cvtColor(np.concatenate([frames_o[len(frames_o) // 2], frames_c[len(frames_c) // 2]], axis=1), cv2.COLOR_RGB2BGR))
    with open(a.out + ".json", "w") as f:
        json.dump(dict(seed=a.seed, speed=a.speed, tight=ok, n_frames=len(frames_c),
                       summary={k: (float(v) if isinstance(v, (int, float, np.floating)) else str(v)) for k, v in (s.items() if isinstance(s, dict) else [])}), f)
    print("saved", a.out, "tight", ok)


if __name__ == "__main__":
    main()
