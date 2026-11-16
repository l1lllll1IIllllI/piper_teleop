"""T4(실제 구멍 4 개, 두 팔 동시) 에피소드를 영상으로 저장하거나 실시간 3D 뷰어로 본다. view_t1.py 와 같은 방식.

  영상 저장:   .venv\\Scripts\\python.exe scripts\\view_t4.py --seed 1 --record                     → videos\\t4_oracle_seed1.mp4
               .venv\\Scripts\\python.exe scripts\\view_t4.py --seed 1 --record --supply pick --expert_kw "{\\"tip_bias_k\\":1.5,\\"tip_bias_after\\":6,\\"insert_time\\":25}"
  실시간 보기: .venv\\Scripts\\python.exe scripts\\view_t4.py --seed 1 --live                       (MuJoCo 뷰어 창)
  장면만 보기: .venv\\Scripts\\python.exe scripts\\view_t4.py --scene --supply pick                 (정지 상태: 다리 줄·지그 배치 확인)
카메라(--camera): overview = 상판 전체·두 팔 (기본), realsense = 장면의 RealSense 위치, L / R = 해당 팔 쪽 구멍 근접.
프레임은 저장하며 바로 파일에 씀 (100 s 에피소드 × 30 fps 를 메모리에 들고 있지 않게).
"""
import argparse, os, sys, json, time
import numpy as np
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import mujoco
import mujoco.viewer
from casil.tasks.t4_four_legs import T4Task, T4Config


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--record", action="store_true")
    ap.add_argument("--live", action="store_true")
    ap.add_argument("--scene", action="store_true")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--size", default="1280x720", help="영상 크기 WxH (최대 1280x960)")
    ap.add_argument("--supply", default="oracle", choices=["oracle", "pick"], help="다리 공급: 오라클 순간 배치 | 바닥 집기+지그")
    ap.add_argument("--expert_kw", default="{}", help='ScriptedTwister 추가 인자 JSON (eval_t4.py 와 같음)')
    ap.add_argument("--sequential", action="store_true", help="두 팔을 차례로 (기본: 동시)")
    ap.add_argument("--camera", default="overview", help="overview | realsense | L | R")
    ap.add_argument("--out", default="", help="저장 파일 경로 (기본 videos/t4_<supply>_seed<seed>.mp4)")
    ap.add_argument("--perception", default="oracle_noise", choices=["oracle_noise", "camera"], help="구멍·다리 추정 (eval_t4.py 와 같음)")
    ap.add_argument("--t4_kw", default="{}", help='T4Config 추가 인자 JSON (eval_t4.py 와 같음, 예: near_q6_start·skill_policy)')
    a = ap.parse_args()
    task = T4Task(T4Config(supply_mode=a.supply, expert_kw=json.loads(a.expert_kw), simultaneous=not a.sequential, perception=a.perception,
                           **json.loads(a.t4_kw)))
    env = task.env
    m, d = env.model, env.data
    task.reset(a.seed)
    if a.scene:
        mujoco.viewer.launch(m, d)
        return
    cx, cy = task.cfg.top_center
    cam = mujoco.MjvCamera()
    if a.camera in ("L", "R"):
        h = task.plan[a.camera][0]
        cam.lookat[:] = task.holes_true[h] + [0, 0, 0.15]
        cam.distance, cam.azimuth, cam.elevation = 0.9, 180 + (30 if a.camera == "L" else -30), -25
    else:
        cam.lookat[:] = [cx, cy, 0.2]
        cam.distance, cam.azimuth, cam.elevation = 1.7, 180, -28
    orig_step = env.step
    writer, viewer, rend = None, None, None
    period = 1.0 / a.fps
    state = dict(next_t=d.time, n=0)
    if a.record:
        import imageio
        w, h = (int(x) for x in a.size.lower().split("x"))
        rend = mujoco.Renderer(m, h, w)
        os.makedirs(os.path.join(ROOT, "videos"), exist_ok=True)
        out = a.out or os.path.join(ROOT, "videos", f"t4_{a.supply}_seed{a.seed}.mp4")
        writer = imageio.get_writer(out, fps=a.fps)
    if a.live:
        viewer = mujoco.viewer.launch_passive(m, d)
        viewer.cam.lookat[:] = cam.lookat; viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = cam.distance, cam.azimuth, cam.elevation

    def step_and_show(n=1):          # 물리 진행 중 일정 간격으로 프레임 캡처 / 뷰어 동기화 (Lockstep 은 주 스레드에서 env.step 호출)
        for _ in range(n):
            orig_step(1)
            if d.time >= state["next_t"]:
                state["next_t"] += period
                if writer is not None:
                    if a.camera == "realsense":
                        rend.update_scene(d, camera="realsense")
                    else:
                        rend.update_scene(d, camera=cam)
                    writer.append_data(rend.render())
                    state["n"] += 1
                if viewer is not None:
                    if not viewer.is_running():
                        raise SystemExit
                    viewer.sync()
                    time.sleep(period * 0.5)
    env.step = step_and_show
    w0 = time.perf_counter()
    err = None
    try:
        task.run()
    except RuntimeError as e:
        err = repr(e)
    mt = task.metrics()
    mt.pop("per_leg", None)
    print(json.dumps(dict(seed=a.seed, supply=a.supply, error=err, **mt, log=task.log), ensure_ascii=False, default=str))
    if writer is not None:
        writer.close()
        print("저장:", out, f"({state['n']} 프레임, {time.perf_counter() - w0:.0f} s)")
    if viewer is not None:
        print("에피소드 종료 — 뷰어 창을 닫으면 끝납니다")
        while viewer.is_running():
            viewer.sync(); time.sleep(0.05)


if __name__ == "__main__":
    main()
