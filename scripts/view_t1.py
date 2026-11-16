"""T1(다리 하나 넣고 조이기) 에피소드를 영상으로 저장하거나 실시간 3D 뷰어로 본다. Windows/Ubuntu 공통.

  영상 저장:   .venv\\Scripts\\python.exe scripts\\view_t1.py --seed 0 --record          → videos\\t1_seed0.mp4
  실시간 보기: .venv\\Scripts\\python.exe scripts\\view_t1.py --seed 0 --live            (MuJoCo 뷰어 창, 마우스로 시점 조작)
  장면만 보기: .venv\\Scripts\\python.exe scripts\\view_t1.py --scene                    (시뮬레이션 정지 상태로 뷰어)
뷰어 조작: 왼쪽 드래그 = 회전, 오른쪽 드래그 = 이동, 휠 = 확대, 더블클릭 = 물체 선택, Space = 일시정지, 창 닫기 = 종료.
"""
import argparse, os, sys, json, time
import numpy as np
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import mujoco
import mujoco.viewer
from casil.tasks.t1_twist_leg import T1Task, T1Config, ScriptedTwister
from casil.envs.bimanual_utter import BimanualUtterEnv, SceneSpec


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--record", action="store_true")
    ap.add_argument("--live", action="store_true")
    ap.add_argument("--scene", action="store_true")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--mode", default="full", help="insert | twist | full")
    ap.add_argument("--grip", type=float, default=20.0, help="그리퍼 조임력 상한 N")
    ap.add_argument("--camera", default="closeup", help="realsense | closeup | free")
    a = ap.parse_args()
    task = T1Task(T1Config(mode=a.mode, max_time=40.0 if a.mode == "full" else 25.0),
                  env=BimanualUtterEnv(scene=SceneSpec(gripper_force=a.grip)))
    env = task.env
    m, d = env.model, env.data
    task.reset(a.seed)
    if a.scene:
        mujoco.viewer.launch(m, d)
        return
    orig_step = env.step
    frames, viewer = [], None
    period = 1.0 / a.fps
    state = dict(next_t=d.time)
    if a.record:
        rend = mujoco.Renderer(m, 480, 640)
        cam = mujoco.MjvCamera()
        cam.lookat[:] = task.info["hole_true"] + [0, 0, 0.15]
        cam.distance, cam.azimuth, cam.elevation = 0.75, 200, -25
    if a.live:
        viewer = mujoco.viewer.launch_passive(m, d)
        viewer.cam.lookat[:] = task.info["hole_true"] + [0, 0, 0.15]
        viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 0.9, 200, -25

    def step_and_show(n=1):          # 물리 진행 중 일정 간격으로 프레임 캡처 / 뷰어 동기화
        for _ in range(n):
            orig_step(1)
            if d.time >= state["next_t"]:
                state["next_t"] += period
                if a.record:
                    if a.camera == "realsense":
                        rend.update_scene(d, camera="realsense")
                    else:
                        rend.update_scene(d, camera=cam)
                    frames.append(rend.render().copy())
                if viewer is not None:
                    if not viewer.is_running():
                        raise SystemExit
                    viewer.sync()
                    time.sleep(period * 0.5)
    env.step = step_and_show
    r = ScriptedTwister().run(task)
    print(json.dumps({**r, **task.metrics()}, ensure_ascii=False, default=str))
    if a.record:
        import imageio
        os.makedirs(os.path.join(ROOT, "videos"), exist_ok=True)
        out = os.path.join(ROOT, "videos", f"t1_{a.mode}_seed{a.seed}.mp4")
        imageio.mimsave(out, frames, fps=a.fps)
        print("저장:", out, f"({len(frames)} 프레임)")
    if viewer is not None:
        print("에피소드 종료 — 뷰어 창을 닫으면 끝납니다")
        while viewer.is_running():
            viewer.sync(); time.sleep(0.05)


if __name__ == "__main__":
    main()
