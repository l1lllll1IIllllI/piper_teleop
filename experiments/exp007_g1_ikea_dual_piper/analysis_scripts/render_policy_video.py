"""B축 시범 영상: 학습한 꽂기 정책 여러 개가 같은 시작 위치에서 혼자 꽂는 모습을 나란히 (exp007, 2026-11-18). 시뮬 전용.
위 줄 = 전체 장면, 아래 줄 = 구멍 확대 (+ 다리 끝 옆 오차·높이 실시간 표시). 한글 라벨은 PIL + Noto Sans CJK.

    ~/casil_env/bin/python render_policy_video.py --seed 810004 --policies none_eq,cmd_cbf_eq,ours_eq --deploy off \
        --out ~/casil/results/exp007/videos/policy_compare_s810004
"""
import argparse
import json
import os
import sys

import cv2
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import eval_insert_funnel as E  # noqa: E402
import eval_insert_policy as EP  # noqa: E402
import eval_insert_human as EH  # noqa: E402

W_, H_ = 640, 480
FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
FONT_R = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
LABEL = {"none": "가이드 없이 모은 데모로 배운 로봇", "cmd_cbf": "명령 가이드 데모로 배운 로봇", "ours": "실제 위치 가이드 데모로 배운 로봇"}
COLOR = {"none": (138, 144, 156), "cmd_cbf": (42, 120, 214), "ours": (235, 104, 52)}


def run(pname, dep, seed):
    from casil.teleop_sim.insert_task import InsertExecutor
    sim = E._sim("manual52", None)
    env, _, _ = E.insert_env(seed, 0.155, "manual52")
    fk = EH.filter_kw(EP.DEPLOY[dep]) if EP.DEPLOY[dep] else None
    ex = InsertExecutor(sim, seed, env, funnel=fk, servo_comp=E.COMP_WRIST_P)
    pol = EP.policy(pname); pol.reset()
    K, arm, spec, th = ex.K, ex.arms["R"], ex.tele["R"].spec, sim.threads[0]
    rend = mujoco.Renderer(sim.model, H_, W_)
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    frames, info = [], []
    chunk, j, q_base, last_ok, t_eng = None, 0, None, arm.q_target.copy(), None
    for k in range(int(EP.T_TOTAL * EP.FPS)):
        o = EP.obs(sim); pol.push(o)
        if chunk is None or j >= pol.execute:
            chunk, j, q_base = pol.predict(), 0, o[:6].astype(np.float64)
        q = np.clip(q_base + chunk[j], K.JOINT_MIN, K.JOINT_MAX); j += 1
        if ex.T.pose_problem(spec, q):
            q = last_ok
        last_ok = q
        arm.set_target(q); ex.k += 1; ex.advance()
        hole = sim.hole_world(sim.hole_R); tip = sim.leg_pose()[0]; rel = 1000 * (tip - hole)
        cam.lookat[:] = hole + np.array([0, 0, 0.012]); cam.distance, cam.azimuth, cam.elevation = 0.17, 150.0, -6.0
        rend.update_scene(sim.data, camera=cam); close = rend.render().copy()
        rend.update_scene(sim.data, camera="overview"); over = rend.render().copy()
        frames.append((over, close)); info.append((float(np.hypot(rel[0], rel[1])), float(rel[2])))
        if t_eng is None and th.engaged:
            t_eng = k / EP.FPS
        if (t_eng is not None and k / EP.FPS - t_eng > 1.0) or th.damaged:
            break
    _, ax, _ = sim.leg_pose()
    tilt = float(np.degrees(np.arccos(np.clip(ax[2], -1, 1))))
    moved = float(1000 * np.linalg.norm(sim.hole_world(sim.hole_R)[:2] - ex.hole[:2]))
    ok = bool(th.engaged and not th.damaged and tilt < 10 and moved < 10)
    return frames, info, ok, t_eng


def draw(tile_over, tile_close, cond, lat_h, done, ok, t_sec, f_big, f_mid, f_small):
    col = COLOR[cond]
    img = Image.new("RGB", (W_, 2 * H_ + 60), (22, 24, 30))
    img.paste(Image.fromarray(tile_over), (0, 60)); img.paste(Image.fromarray(tile_close), (0, 60 + H_))
    d = ImageDraw.Draw(img)
    d.rectangle([0, 0, W_, 58], fill=(30, 33, 41)); d.rectangle([0, 54, W_, 58], fill=col)
    d.text((16, 12), LABEL[cond], font=f_big, fill=(245, 245, 245))
    lat, h = lat_h
    d.rectangle([0, 60 + 2 * H_ - 44, W_, 60 + 2 * H_], fill=(22, 24, 30))
    d.text((16, 60 + 2 * H_ - 38), f"다리 끝 옆 오차 {lat:4.1f} mm   ·   구멍 위 높이 {h:5.1f} mm   ·   {t_sec:4.1f} s", font=f_small, fill=(225, 225, 225))
    if done:
        txt, bg = ("성공: 나사 맞물림", (60, 170, 100)) if ok else ("실패", (205, 60, 60))
        d.rounded_rectangle([W_ - 230, 76, W_ - 16, 124], radius=10, fill=bg)
        d.text((W_ - 214, 82), txt, font=f_mid, fill=(255, 255, 255))
    return np.array(img)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=810004)
    ap.add_argument("--policies", default="none_eq,cmd_cbf_eq,ours_eq")
    ap.add_argument("--deploy", default="off")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    E._init_worker()
    import torch
    torch.set_num_threads(4)
    runs = []
    for p in a.policies.split(","):
        fr, info, ok, t_eng = run(p, a.deploy, a.seed)
        runs.append((p, fr, info, ok)); print(p, "success", ok, "frames", len(fr), "engage", t_eng, flush=True)
    f_big, f_mid, f_small = ImageFont.truetype(FONT, 26), ImageFont.truetype(FONT, 24), ImageFont.truetype(FONT_R, 18)
    f_title = ImageFont.truetype(FONT, 30)
    n = max(len(r[1]) for r in runs) + 45
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    Wt, Ht = W_ * len(runs), 2 * H_ + 60 + 64
    vw = cv2.VideoWriter(a.out + ".webm", cv2.VideoWriter_fourcc(*"VP90"), 30, (Wt, Ht))
    still = None
    for k in range(n):
        tiles = []
        for p, fr, info, ok in runs:
            kk = min(k, len(fr) - 1)
            tiles.append(draw(fr[kk][0], fr[kk][1], p.split("_")[0] if not p.startswith("cmd") else "cmd_cbf", info[kk], k >= len(fr) - 1, ok, kk / 30.0, f_big, f_mid, f_small))
        body = np.concatenate(tiles, axis=1)
        top = Image.new("RGB", (Wt, 64), (14, 16, 20)); dt = ImageDraw.Draw(top)
        dt.text((20, 14), f"사람 없이 로봇 혼자 꽂기 · 처음 보는 시작 위치 (seed {a.seed}) · 세 로봇 모두 데모 69개로 학습 · 실행 중 가이드 {'끔' if a.deploy == 'off' else '켬'}",
                font=f_title, fill=(240, 240, 240))
        frame = np.concatenate([np.array(top), body], axis=0)
        vw.write(cv2.cvtColor(frame, cv2.COLOR_RGB2BGR))
        if k == n - 1:
            still = frame
    vw.release()
    cv2.imwrite(a.out + "_still.png", cv2.cvtColor(still, cv2.COLOR_RGB2BGR))
    json.dump(dict(seed=a.seed, deploy=a.deploy, runs=[dict(policy=p, success=ok, frames=len(fr)) for p, fr, _, ok in runs]), open(a.out + ".json", "w"))
    print("saved", a.out)


if __name__ == "__main__":
    main()
