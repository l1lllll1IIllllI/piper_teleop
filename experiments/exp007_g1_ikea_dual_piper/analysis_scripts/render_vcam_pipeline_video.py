"""전 과정 영상 (exp007, 2026-11-14): 가상 카메라 앞의 손 → 원본 손 추적기 → 원본 teleop → 깔때기 필터 (+ 손목 보정) → 로봇 꽂기.

두 단계 (프로세스를 나눔 — 한 프로세스에서 렌더러를 여럿 만들면 가상 카메라의 깊이 영상이 깨지는 일이 있었음):
  1) --stage run     : eval_insert_funnel.py 의 vcam 조건과 같은 호출로 한 에피소드를 돌리며 프레임마다 가상 카메라 영상·추적 결과·로봇 qpos 를 기록 (npz)
  2) --stage compose : 기록으로 로봇 장면을 그리고 (렌더러 1 개) 가상 카메라 영상과 나란히 붙임. 아래 띠 = 손 변위 (참값·추적값), 다리 끝의 옆 어긋남.
영상은 보여주기용 — 수치는 results/exp007/insert_funnel_val_vcam_*.json 이 기준. val seed 만. 손은 캡슐 모형 · 합성 조작자 · 가정 치수 (실물 결과 아님).

    python render_vcam_pipeline_video.py --stage run --seed 810002 --cache <임시 폴더>
    python render_vcam_pipeline_video.py --stage compose --seed 810002 --cache <임시 폴더> --out results/exp007/videos/vcam_pipeline_val810002.mp4
"""
import argparse
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, ROOT); sys.path.insert(0, HERE)

ORANGE, BLUE, WHITE = (240, 138, 60), (96, 156, 240), (240, 242, 246)


def run(a):
    import eval_insert_funnel as E
    import casil.teleop_sim.insert_task as IT
    from casil.teleop_sim.virtual_realsense import VirtualHandInput
    env, aim_dir, _ = E.insert_env(a.seed, 0.155, "stud16")
    e = a.e_mm / 1000.0
    sim = E._sim("stud16", a.wrist)
    vh = VirtualHandInput()
    vh.configure(dist=E.VCAM["dist"], palm_method=E.VCAM["palm_method"], cam_kw=E.VCAM["cam"], pose_wrist="truth")
    log = dict(img=[], palm_px=[], valid=[], palm=[], truth=[], truth_px=[], qpos=[])
    orig_track, orig_step = vh.vt.track, IT.InsertExecutor.step

    def track(wrist, R, **kw):
        states, truth, color = orig_track(wrist, R, **kw)
        st = states["right"]
        log["img"].append(np.ascontiguousarray(color[:, :, ::-1]))        # BGR → RGB
        log["valid"].append(bool(st.hand_valid)); log["palm_px"].append(st.palm_px if st.palm_px is not None else (-1, -1))
        log["palm"].append(st.palm if st.hand_valid else np.full(3, np.nan)); log["truth"].append(truth["palm"] - vh.vt.cam.cam_pos); log["truth_px"].append(truth["palm_px"])
        return states, truth, color

    def step(self, dpalm):
        orig_step(self, dpalm)
        log["qpos"].append(self.sim.data.qpos.copy())

    vh.vt.track, IT.InsertExecutor.step = track, step
    try:
        r, R = IT.rollout_insert(sim, a.seed, env, aim_xy=(e * np.cos(aim_dir), e * np.sin(aim_dir)), op_kw=dict(approach=0.0), funnel=dict(active=True, **E.FUNNEL),
                                 servo_comp=E.COMP if a.comp else None, tracker=vh, record=True)
    finally:
        IT.InsertExecutor.step = orig_step
    assert r.get("ok"), r
    n = len(R["t"])                                   # 조작 구간 프레임 수 (정착·예열 프레임은 앞쪽)
    trk = r.pop("tracker"); fun = r.pop("funnel"); r.pop("servo_comp", None)
    np.savez_compressed(os.path.join(a.cache, f"vcam_{a.seed}.npz"), img=np.array(log["img"][-n:]), palm_px=np.array(log["palm_px"][-n:], float), valid=np.array(log["valid"][-n:]),
                        palm=np.array(log["palm"][-n:]), truth=np.array(log["truth"][-n:]), truth_px=np.array(log["truth_px"][-n:]), qpos=np.array(log["qpos"][-n:]),
                        t=R["t"] - R["t"][0], tip=R["tip"], hole=R["hole"], tip_cmd=R["tip_cmd"], f_contact=R["f_contact"],
                        result=json.dumps(r, default=float), tracker=json.dumps(trk, default=float), funnel=json.dumps(fun, default=float))
    print(json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items() if not isinstance(v, (list, dict))}, ensure_ascii=False))
    print("tracker", json.dumps(trk, ensure_ascii=False, default=float))


def compose(a):
    import imageio.v2 as imageio
    import mujoco
    from PIL import Image, ImageDraw, ImageFont
    import eval_insert_funnel as E
    from render_cbf_compare_video import BG, FONT, FONT_B, GRID, INK, MUTED, Chart

    z = np.load(os.path.join(a.cache, f"vcam_{a.seed}.npz"))
    res, trk = json.loads(str(z["result"])), json.loads(str(z["tracker"]))
    t, img, tip, hole, tipc = z["t"], z["img"], z["tip"], z["hole"], z["tip_cmd"]
    sim = E._sim("stud16", a.wrist)
    PW, PH, SH = 640, 480, 240
    for g in range(sim.model.ngeom):
        if sim.model.geom_bodyid[g] == sim.leg:
            sim.model.geom_rgba[g, 3] = 0.55
    sim.model.vis.headlight.ambient[:] = 0.55; sim.model.vis.headlight.diffuse[:] = 0.75      # 렌더 전용: 장면이 어두워 밝힘 (물리와 무관)
    rend = mujoco.Renderer(sim.model, PH, PW)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = hole[0] + np.array([0.0, 0.0, 0.06])
    cam.distance, cam.azimuth, cam.elevation = a.dist, a.az, a.el
    az, el = np.deg2rad(a.az), np.deg2rad(a.el)
    fwd = np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
    c_pos = np.array(cam.lookat) - a.dist * fwd
    c_right = np.cross(fwd, [0, 0, 1.0]); c_right /= np.linalg.norm(c_right)
    c_up = np.cross(c_right, fwd)
    focal = (PH / 2) / np.tan(np.deg2rad(float(sim.model.vis.global_.fovy)) / 2)

    def project(P):
        D = np.atleast_2d(P) - c_pos
        zc = np.maximum(D @ fwd, 1e-6)
        return np.stack([PW / 2 + focal * (D @ c_right) / zc, PH / 2 - focal * (D @ c_up) / zc], 1)

    F = E.FUNNEL
    rb, kf, Hf = F["rb_mm"] / 1000, F["slope"], F["height_mm"] / 1000
    th = np.linspace(0, 2 * np.pi, 49)
    f_t, f_m, f_s = ImageFont.truetype(FONT_B, 21), ImageFont.truetype(FONT, 17), ImageFont.truetype(FONT, 14)
    # 손 변위 (예열 뒤 첫 프레임 기준): 참값·추적값의 옆 (Y)·아래 (−Z) 성분, mm
    ref_p = z["palm"][np.flatnonzero(z["valid"])[0]]
    d_true = 1000 * (z["truth"] - z["truth"][0])
    d_trk = 1000 * (z["palm"] - ref_p)
    lat = 1000 * np.hypot(tip[:, 0], tip[:, 1])
    lat_c = 1000 * np.hypot(tipc[:, 0], tipc[:, 1])
    h_hi = 10 * np.ceil(max(np.nanmax(np.abs(d_true[:, 1:])), 10) / 10)
    l_hi = 10 * np.ceil(max(lat.max(), 10) / 10)
    ch_h = Chart((0, PH, PW, PH + SH), "손이 움직인 거리 (mm)", h_hi, list(np.arange(0, h_hi + 1, 10)), a.win)
    ch_l = Chart((PW, PH, 2 * PW, PH + SH), "다리 끝이 구멍 축에서 벗어난 거리 (mm)", l_hi, list(np.arange(0, l_hi + 1, 10)), a.win, ref=(2.0, "받는 폭 2"))

    def frame(k):
        im = Image.new("RGB", (2 * PW, PH + SH), BG)
        d = ImageDraw.Draw(im)
        # 왼쪽: 가상 카메라 영상 + 추적된 손바닥 점 (주황) · 참값 (흰 고리)
        im.paste(Image.fromarray(img[k]), (0, 0))
        u, v = z["truth_px"][k]
        d.ellipse([u - 9, v - 9, u + 9, v + 9], outline=WHITE, width=2)
        if z["valid"][k]:
            u, v = z["palm_px"][k]
            d.ellipse([u - 5, v - 5, u + 5, v + 5], fill=ORANGE, outline=BG, width=1)
        d.rectangle([0, 0, PW, 44], fill=BG)
        d.text((14, 22), "① 가상 카메라 (사람 쪽) → 원본 손 추적기", font=f_t, fill=INK, anchor="lm")
        d.rectangle([0, PH - 40, PW, PH], fill=BG)
        d.text((14, PH - 20), "주황 점 = 추적된 손바닥 · 흰 고리 = 참값" + ("" if z["valid"][k] else "   [추적 끊김]"), font=f_m, fill=INK, anchor="lm")
        # 오른쪽: 로봇 장면 + 깔때기 윤곽 + 명령 (주황)·실제 (흰색) 다리 끝 자취
        sim.data.qpos[:] = z["qpos"][k]
        mujoco.mj_forward(sim.model, sim.data)
        rend.update_scene(sim.data, camera=cam)
        im.paste(Image.fromarray(rend.render()), (PW, 0))
        h0 = hole[k]
        for a_h in (0.0, Hf / 2, Hf):
            rr = rb + kf * a_h
            uv = project(np.stack([h0[0] + rr * np.cos(th), h0[1] + rr * np.sin(th), np.full_like(th, h0[2] + a_h)], 1)); uv[:, 0] += PW
            d.line([tuple(p) for p in uv.tolist()], fill=ORANGE, width=1)
        lo = max(k - int(a.trail * 30), 0)
        for P, col, wd in ((hole[lo:k + 1] + tipc[lo:k + 1], ORANGE, 3), (hole[lo:k + 1] + tip[lo:k + 1], WHITE, 2)):
            if len(P) >= 2:
                uv = project(P); uv[:, 0] += PW
                d.line([tuple(p) for p in uv.tolist()], fill=col, width=wd, joint="curve")
                d.ellipse([uv[-1, 0] - 4, uv[-1, 1] - 4, uv[-1, 0] + 4, uv[-1, 1] + 4], fill=col, outline=BG, width=1)
        d.rectangle([PW, 0, 2 * PW, 44], fill=BG)
        d.text((PW + 14, 22), "② 원본 teleop → 깔때기 필터 → 로봇 (시뮬)", font=f_t, fill=INK, anchor="lm")
        d.text((2 * PW - 14, 22), f"{t[k]:5.1f} s", font=f_m, fill=MUTED, anchor="rm")
        d.rectangle([PW, PH - 40, 2 * PW, PH], fill=BG)
        d.text((PW + 14, PH - 20), f"다리 끝: 입구 위 {1000 * tip[k, 2]:5.1f} mm · 옆 {lat[k]:4.1f} mm   주황 = 명령 · 흰색 = 실제", font=f_m, fill=INK, anchor="lm")
        te = res["t_engage"]
        if te is not None and t[k] >= te:
            msg = f"나사 맞물림 {te:.1f} s"
            w = d.textlength(msg, font=f_t) + 28
            d.rectangle([PW + 14, 56, PW + 14 + w, 96], fill=BG, outline=ORANGE, width=2)
            d.text((PW + 14 + w / 2, 76), msg, font=f_t, fill=INK, anchor="mm")
        d.line([(PW, 0), (PW, PH)], fill=BG, width=2)
        ch_h.draw(d, f_m, f_s, [(BLUE, t, np.abs(d_true[:, 1])), (ORANGE, t, np.abs(d_true[:, 2])), (BLUE, t, np.abs(d_trk[:, 1])), (ORANGE, t, np.abs(d_trk[:, 2]))], float(t[k]))
        d.text((PW - 12, PH + 10), "파랑 = 옆 · 주황 = 아래 (추적값과 참값을 겹쳐 그림)", font=f_s, fill=MUTED, anchor="ra")
        ch_l.draw(d, f_m, f_s, [(ORANGE, t, lat_c), (WHITE, t, lat)], float(t[k]))
        d.text((2 * PW - 12, PH + 10), f"val seed {a.seed} · 조준 오차 {a.e_mm:g} mm · {a.speed:g}배속", font=f_s, fill=MUTED, anchor="ra")
        return np.asarray(im)

    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    if a.stills is not None:
        for ts in a.stills:
            k = int(np.clip(np.searchsorted(t, ts), 0, len(t) - 1))
            p = os.path.join(a.cache, f"vcam_still_{a.seed}_{int(10 * ts):03d}.png")
            imageio.imwrite(p, frame(k)); print("still", p)
        return
    out_fps = 30
    ks = np.clip(np.round(np.arange(0.0, len(t), a.speed)).astype(int), 0, len(t) - 1)
    with imageio.get_writer(a.out, fps=out_fps, codec="libx264", quality=7, macro_block_size=8) as w:
        for k in ks:
            w.append_data(frame(int(k)))
        last = frame(len(t) - 1)
        for _ in range(int(2.0 * out_fps)):
            w.append_data(last)
    print(json.dumps(dict(out=a.out, frames=int(len(ks)), sim_sec=float(t[-1]), speed=a.speed, success=res["success"], t_engage=res["t_engage"],
                          tracker_valid=trk["valid"] / max(trk["frames"], 1)), ensure_ascii=False))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--stage", required=True, choices=["run", "compose"])
    ap.add_argument("--seed", type=int, default=810002)
    ap.add_argument("--e_mm", type=float, default=4.0)
    ap.add_argument("--wrist", type=float, default=None)
    ap.add_argument("--comp", type=int, default=1)
    ap.add_argument("--cache", required=True)
    ap.add_argument("--out", default=os.path.join(ROOT, "results", "exp007", "videos", "vcam_pipeline.mp4"))
    ap.add_argument("--speed", type=float, default=0.5)
    ap.add_argument("--trail", type=float, default=3.0)
    ap.add_argument("--win", type=float, default=12.0)
    ap.add_argument("--az", type=float, default=120.0)
    ap.add_argument("--el", type=float, default=-16.0)
    ap.add_argument("--dist", type=float, default=0.42)
    ap.add_argument("--stills", type=float, nargs="*")
    a = ap.parse_args()
    assert 810000 <= a.seed < 820000, "val seed 만"
    os.makedirs(a.cache, exist_ok=True)
    (run if a.stage == "run" else compose)(a)
