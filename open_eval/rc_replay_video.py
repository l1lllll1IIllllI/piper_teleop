"""
Residual Copilot 환경 (Isaac Lab) 에서 적어 둔 형상과 자세를 MuJoCo 로 다시 그려 영상으로 만든다

왜: 이 PC (RTX 5090, driver 595) 에서는 Isaac Sim 5.1 의 renderer 가 시작하다 죽는다. 물리 계산은 되므로, open_eval/rc_play_fusion.py --replay 가
    로봇 · 부품의 형상 (USD 에서 꺼낸 것) 과 step 마다의 자세를 적어 두고, 여기서 그 자세 그대로 형상을 놓아 그린다.
    물리를 다시 계산하지 않는다 (MuJoCo 는 그림만 그린다). 빛 · 재질은 Isaac Sim 과 다르다.

    MUJOCO_GL=egl ~/teleop_env/bin/python open_eval/rc_replay_video.py --inputs a.npz b.npz c.npz --labels "조작자만" "우리 융합" "그 논문의 copilot" --env 0 --out out.mp4

여러 기록을 주면 옆으로 나란히 놓는다. 같은 과제 · 같은 환경 번호 (--no_rand 로 돌린 것) 여야 처음 상태가 같다.
"""

import argparse
import os

import cv2
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
COLOR = dict(robot=(0.82, 0.82, 0.84, 1.0), held=(0.96, 0.55, 0.10, 1.0), fixed=(0.25, 0.42, 0.80, 1.0),
             small_gear=(0.55, 0.60, 0.68, 1.0), large_gear=(0.55, 0.60, 0.68, 1.0))
FINGER = (0.30, 0.30, 0.33, 1.0)


def build(d, width, height):
    """형상마다 mocap body 하나. 돌려주는 것: model, data, {형상 이름: (자산, body 번호, mocap 번호)}"""

    spec = mujoco.MjSpec()
    spec.visual.global_.offwidth, spec.visual.global_.offheight = width, height
    spec.visual.headlight.ambient = [0.45, 0.45, 0.45]
    spec.visual.headlight.diffuse = [0.55, 0.55, 0.55]
    wb = spec.worldbody
    wb.add_light(pos=[0.4, 0.0, 1.5], dir=[0, 0, -1])
    wb.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.9, 0.9, 0.01], pos=[0.4, 0.0, -0.011], rgba=[0.72, 0.70, 0.66, 1])
    index = {}
    for i, key in enumerate(str(k) for k in d["names"]):
        an, bn = key.split("/", 1)
        m = spec.add_mesh()
        m.name = f"m{i}"
        m.uservert = d[f"V/{key}"].astype(np.float64).reshape(-1)
        m.userface = d[f"F/{key}"].astype(np.int32).reshape(-1)
        m.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL
        b = wb.add_body(name=f"b{i}", mocap=True)
        rgba = FINGER if an == "robot" and ("finger" in bn or "knuckle" in bn) else COLOR.get(an, (0.6, 0.6, 0.6, 1.0))
        b.add_geom(type=mujoco.mjtGeom.mjGEOM_MESH, meshname=f"m{i}", rgba=rgba, contype=0, conaffinity=0)
        index[key] = (an, list(str(x) for x in d[f"bodies/{an}"]).index(bn), i)
    model = spec.compile()
    return model, mujoco.MjData(model), index


def camera(lookat, distance, azimuth, elevation):
    c = mujoco.MjvCamera()
    c.lookat[:] = lookat
    c.distance, c.azimuth, c.elevation = distance, azimuth, elevation
    return c


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--inputs", nargs="+", required=True)
    ap.add_argument("--labels", nargs="+", default=None)
    ap.add_argument("--env", type=int, default=0, help="기록 안의 환경 번호")
    ap.add_argument("--out", required=True)
    ap.add_argument("--size", type=int, default=480, help="한 칸의 가로 (픽셀)")
    ap.add_argument("--speed", type=float, default=1.0, help="재생 빠르기 (1 = 실제 시간)")
    ap.add_argument("--note", default="Isaac Lab 에서 계산한 움직임을 MuJoCo 로 다시 그린 것 (Residual Copilot 환경, Sha et al. 2026)")
    a = ap.parse_args()
    D = [np.load(p) for p in a.inputs]
    labels = a.labels or [str(d["copilot"]) for d in D]
    S, Hc, Hw, Ht = a.size, a.size, int(a.size * 0.62), 96
    W, H = S * len(D), Hc + Hw + Ht
    font = {k: ImageFont.truetype(FONT, k, index=1) for k in (18, 22, 26)}

    scenes = []
    for d in D:
        model, data, index = build(d, S, Hc)
        e = a.env
        # 그 환경의 episode 가 끝나기 직전까지. 자세는 step 을 밟기 전에 적으므로 steps 번째 기록은 이미 다음 episode 의 처음 상태다
        T = int(min(int(d["steps"][e]), d["grip"].shape[0]))
        fixed0 = d["pose/fixed"][0, e, 0, :3]
        scenes.append(dict(d=d, model=model, data=data, index=index, T=T, ren=mujoco.Renderer(model, Hc, S), ren_w=mujoco.Renderer(model, Hw, S),
                           close=camera(fixed0 + [0.0, 0.0, 0.04], 0.27, 140.0, -16.0), wide=camera([0.33, 0.0, 0.16], 1.25, 150.0, -22.0)))
    dt = float(D[0]["dt"])
    n = max(s["T"] for s in scenes) + int(1.5 / dt)                             # 끝난 뒤 1.5 s 더 보여 줌
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    out = cv2.VideoWriter(a.out, cv2.VideoWriter_fourcc(*"mp4v"), a.speed / dt, (W, H))

    for k in range(n):
        canvas = np.full((H, W, 3), 22, np.uint8)
        for j, s in enumerate(scenes):
            d, e = s["d"], a.env
            t = min(k, s["T"] - 1)
            for key, (an, bi, mi) in s["index"].items():
                pose = d[f"pose/{an}"][t, e, bi]
                s["data"].mocap_pos[mi], s["data"].mocap_quat[mi] = pose[:3], pose[3:7]
            mujoco.mj_forward(s["model"], s["data"])
            s["ren"].update_scene(s["data"], camera=s["close"])
            canvas[:Hc, j * S:(j + 1) * S] = s["ren"].render()
            s["ren_w"].update_scene(s["data"], camera=s["wide"])
            canvas[Hc:Hc + Hw, j * S:(j + 1) * S] = s["ren_w"].render()
        im = Image.fromarray(canvas)
        dr = ImageDraw.Draw(im)
        for j, s in enumerate(scenes):
            d, e = s["d"], a.env
            x0 = j * S
            dr.rectangle((x0 + 8, 8, x0 + 16 + dr.textlength(labels[j], font=font[26]), 44), fill=(22, 22, 22))
            dr.text((x0 + 12, 8), labels[j], font=font[26], fill=(240, 240, 240))
            ended = k >= s["T"] - 1
            ok = bool(d["success"][e])
            if not ended:
                msg, col = f"{k * dt:4.1f} s", (230, 230, 230)
            elif ok:
                msg, col = f"성공 ({(s['T'] - 1) * dt:.1f} s)", (110, 230, 130)
            else:
                msg, col = f"실패 ({(s['T'] - 1) * dt:.1f} s 에 끝남)", (255, 120, 110)
            dr.text((x0 + 12, Hc + Hw + 10), msg, font=font[26], fill=col)
            if j:
                dr.line((x0, 0, x0, Hc + Hw), fill=(22, 22, 22), width=2)
        dr.text((12, H - 34), a.note, font=font[18], fill=(150, 150, 150))
        out.write(cv2.cvtColor(np.asarray(im), cv2.COLOR_RGB2BGR))
    out.release()
    print(f"{a.out}: {n} 장, {n * dt / a.speed:.1f} s")


if __name__ == "__main__":
    main()
