"""T1 스크립트 전문가 vs BC 정책을 같은 seed 에서 나란히 녹화 → experiments/exp004_bc_t1/videos/compare_seed<seed>.mp4

  python scripts/record_bc_t1.py --run mlp_h3_c16_s1 --seed 100001
화면 표시: 경과 시간, 나사 상태(engaged/locked — 시뮬레이터 특권 정보, 표시용일 뿐 정책 입력 아님). 재생 속도 = speed 배.
"""
import argparse, os, sys
import numpy as np
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import mujoco, cv2, imageio
from casil.tasks.t1_twist_leg import T1Task, T1Config, ScriptedTwister, success_of
from casil.envs.bimanual_utter import BimanualUtterEnv, SceneSpec
from casil.policies.bc import BCRunner


def capture(seed, who, ckpt, fps_sim, max_time, H=480, W=640):
    task = T1Task(T1Config(mode="full", max_time=max_time), env=BimanualUtterEnv(scene=SceneSpec(gripper_force=20.0)))
    env = task.env; m, d = env.model, env.data
    rend = mujoco.Renderer(m, H, W)
    rend_in = mujoco.Renderer(m, H // 3, W // 3)                  # 구멍 확대 화면 (오른쪽 아래)
    cam, cam_in = mujoco.MjvCamera(), mujoco.MjvCamera()
    frames, st = [], dict(on=False, next=0.0)
    orig_step, orig_reset = env.step, task.reset

    def step(n=1):
        for _ in range(n):
            orig_step(1)
            if st["on"] and d.time >= st["next"]:
                st["next"] += 1.0 / fps_sim
                rend.update_scene(d, camera=cam)
                img = np.ascontiguousarray(rend.render())
                rend_in.update_scene(d, camera=cam_in)
                ins = rend_in.render()
                h, w = ins.shape[:2]
                img[H - h - 8:H - 8, W - w - 8:W - 8] = ins
                cv2.rectangle(img, (W - w - 9, H - h - 9), (W - 8, H - 8), (255, 255, 255), 2)
                cv2.putText(img, "hole close-up", (W - w - 4, H - h - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
                th = task.thread
                state = "LOCKED" if th.locked else ("thread engaged" if th.engaged else "inserting")
                cv2.rectangle(img, (0, 0), (W, 64), (255, 255, 255), -1)
                cv2.putText(img, who, (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (20, 20, 20), 2, cv2.LINE_AA)
                cv2.putText(img, f"t = {d.time - task.t0:5.1f} s   {state}", (12, 54), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                            (0, 130, 0) if th.locked else (60, 60, 60), 2, cv2.LINE_AA)
                frames.append(img)

    def reset(seed):
        o = orig_reset(seed)
        cam.lookat[:] = task.info["hole_true"] + [0, 0, 0.25]
        cam.distance, cam.azimuth, cam.elevation = 1.3, 160, -20
        cam_in.lookat[:] = task.info["hole_true"] + [0, 0, 0.02]
        cam_in.distance, cam_in.azimuth, cam_in.elevation = 0.22, 160, -20
        st["on"], st["next"] = True, d.time
        return o
    env.step, task.reset = step, reset
    if ckpt is None:
        task.reset(seed); ScriptedTwister().run(task)
    else:
        BCRunner(ckpt, temporal_ens=0.1).run(task, seed, max_time=max_time)
    ok = success_of("full", {}, task.metrics())
    rend.close(); rend_in.close()
    return frames, ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", default="mlp_h3_c16_s1")
    ap.add_argument("--seed", type=int, required=True)
    ap.add_argument("--speed", type=float, default=2.0)
    ap.add_argument("--max_time", type=float, default=40.0)
    a = ap.parse_args()
    fps_out, fps_sim = 30, 30 / a.speed
    ckpt = os.path.join(ROOT, "experiments", "exp004_bc_t1", a.run, "model.pt")
    fe, oke = capture(a.seed, "Scripted expert", None, fps_sim, a.max_time)
    fb, okb = capture(a.seed, f"BC policy ({a.run}, temporal ens.)", ckpt, fps_sim, a.max_time)
    n = max(len(fe), len(fb))
    pad = lambda f: f + [f[-1]] * (n - len(f))
    fe, fb = pad(fe), pad(fb)
    out_dir = os.path.join(ROOT, "experiments", "exp004_bc_t1", "videos")
    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, f"compare_seed{a.seed}.mp4")
    imageio.mimsave(out, [np.concatenate([x, np.full((x.shape[0], 6, 3), 255, np.uint8), y], 1) for x, y in zip(fe, fb)],
                    fps=fps_out, macro_block_size=1)
    print(f"seed {a.seed}: 전문가 success={oke}, BC success={okb} → {out} ({n} 프레임, {a.speed}배속)")


if __name__ == "__main__":
    main()
