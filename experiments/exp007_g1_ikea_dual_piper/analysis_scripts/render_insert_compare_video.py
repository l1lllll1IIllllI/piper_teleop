"""다리 꽂기 비교 영상 (exp007, 2026-11-14): 같은 val seed · 같은 조준 오차에서 '필터 없음 · 맞추고 내려감' 과 '깔때기 필터 · 곧게 내려감' 을 나란히.

1) eval_insert_funnel.py 와 같은 초기조건·같은 호출 (rollout_insert) 로 두 에피소드를 다시 돌려 30 Hz qpos 를 기록 → <cache>/<tag>_<seed>.npz
   (qpos 기록은 InsertExecutor.step 을 이 스크립트 안에서만 감싸서 얻음 — 물리·명령은 그대로)
2) 기록한 qpos 로 렌더 + 다리 끝 자취 (명령 = 색, 실제 = 흰색) · 깔때기 윤곽 · 위에서 본 작은 그림, 아래에 옆 어긋남·접촉력 추이.
영상은 보여주기용 — 수치는 results/exp007/insert_funnel_val_*.json 이 기준. val seed 만. 합성 조작자 · 가정 치수 (실물 결과 아님).

    python render_insert_compare_video.py --seed 810002 --e_mm 6 --cache <임시 폴더> --out results/exp007/videos/insert_compare_val810002.mp4
"""
import argparse
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, ROOT); sys.path.insert(0, HERE)

from render_cbf_compare_video import BG, FONT, FONT_B, GRID, INK, MUTED, Chart  # noqa: E402

COLORS = [(168, 174, 186), (240, 138, 60)]              # 회색 (필터 없음) / 주황 (깔때기) — 결과 그림과 같은 짝
TRUE = (240, 242, 246)                                   # 실제 다리 끝 자취
RUNS = [("none", "필터 없음 · 맞추고 내려감", "none_careful"), ("funnel", "깔때기 필터 · 곧게 내려감", "funnel_trust")]
# --pair 로 고를 수 있는 조합 (2026-11-15 추가, 기본 --pair 없음 = 위 RUNS 그대로): 태그 → (화면 이름, 방법, 필터 인자 추가분, 깔때기 윤곽 그림?)
PRESETS = {
    "none": ("필터 없음 · 맞추고 내려감", "none_careful", {}, False),
    "none_trust": ("필터 없음 · 곧게 내려감", "none_trust", {}, False),
    "funnel": ("깔때기 필터 (우리) · 곧게 내려감", "funnel_trust", {"qp": "exact"}, True),
    "bloom_plane": ("Bloom형 평면 벽 · 곧게 내려감", "funnel_trust", dict(kind="bloom", mode="plane", gamma_c=20.0), False),
    "bloom_funnel": ("Bloom형 깔때기 · 곧게 내려감", "funnel_trust", dict(kind="bloom", mode="funnel", gamma_c=20.0), True),
}
EXTRA = {}          # tag → 필터 인자 추가분 (--pair 를 쓸 때만 채움)
OUTLINE = {"funnel"}


def _cache_name(tag, a):
    base = f"{tag}_{a.seed}_e{a.e_mm:g}"
    if a.pair is None and a.comp is None and a.geom == "stud16":
        return base + ".npz"                                                 # 기존 이름 (예전 캐시와 같음)
    return f"{base}_{a.geom}_{a.comp or 'nocomp'}.npz"


def run_episode(tag, method, a):
    import eval_insert_funnel as E
    import casil.teleop_sim.insert_task as IT
    env, aim_dir, _ = E.insert_env(a.seed, a.grasp, a.geom)
    active, approach = E.METHODS[method]
    e = a.e_mm / 1000.0
    aim = (e * np.cos(aim_dir), e * np.sin(aim_dir))
    sim = E._sim(a.geom, a.wrist)
    Q, orig = [], IT.InsertExecutor.step

    def step(self, dpalm):
        orig(self, dpalm)
        Q.append(self.sim.data.qpos.copy())

    IT.InsertExecutor.step = step
    try:
        r, R = IT.rollout_insert(sim, a.seed, env, aim_xy=aim, op_kw=dict(approach=approach), funnel=dict(dict(E.FUNNEL, **EXTRA.get(tag, {})), active=active),
                                 servo_comp=E.COMP_WRIST_P if a.comp == "wrist" else None, record=True)
    finally:
        IT.InsertExecutor.step = orig
    assert r.get("ok"), r
    n = len(R["t"])
    fun = r.pop("funnel")
    np.savez_compressed(os.path.join(a.cache, _cache_name(tag, a)), qpos=np.array(Q[-n:]), t=R["t"] - R["t"][0], tip=R["tip"], hole=R["hole"], tilt=R["tilt"],
                        f_contact=R["f_contact"], engaged=R["engaged"], trace=R["trace"], base=np.asarray(sim.base["R"]), aim=np.asarray(aim),
                        result=json.dumps(r, default=float), funnel=json.dumps(fun, default=float))
    return r


def compose(a):
    import imageio.v2 as imageio
    import mujoco
    from PIL import Image, ImageDraw, ImageFont
    import eval_insert_funnel as E
    from casil.teleop_sim.cbf_filter import CbfCommandFilter

    C = {c: i for i, c in enumerate(CbfCommandFilter.COLS)}
    runs = []
    for tag, name, _ in RUNS:
        z = np.load(os.path.join(a.cache, _cache_name(tag, a)))
        tr = z["trace"]
        tr = tr[len(tr) - int(round(len(z["t"]) * 100 / 30)):]              # 정착 구간 (1.5 s) 을 뺀 뒤쪽 = 조작 구간
        runs.append(dict(tag=tag, name=name, qpos=z["qpos"], t=z["t"], tip=z["tip"], hole=z["hole"], fc=z["f_contact"], eng=z["engaged"], tr=tr, tt=tr[:, 0] - tr[0, 0],
                         base=z["base"], aim=z["aim"], res=json.loads(str(z["result"])), fun=json.loads(str(z["funnel"]))))
    sim = E._sim(a.geom, a.wrist)
    PW, PH, SH = 640, 480, 240
    for g in range(sim.model.ngeom):                                        # 다리 끝(스터드)이 보이도록 다리 몸통을 반투명하게 (렌더 전용)
        if sim.model.geom_bodyid[g] == sim.leg:
            sim.model.geom_rgba[g, 3] = a.leg_alpha
    rend = mujoco.Renderer(sim.model, PH, PW)
    hole0 = runs[0]["hole"][0]
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = hole0 + np.array([0.0, 0.0, a.look_z])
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

    def view(r, k):
        sim.data.qpos[:] = r["qpos"][k]
        mujoco.mj_forward(sim.model, sim.data)
        rend.update_scene(sim.data, camera=cam)
        return rend.render()

    F = E.FUNNEL
    rb, kf, Hf = F["rb_mm"] / 1000, F["slope"], F["height_mm"] / 1000
    th = np.linspace(0, 2 * np.pi, 49)

    def funnel_outline(d, x0, hole, col):
        """깔때기 아랫부분 (입구 ~ 위 25 mm) 윤곽: 높이별 원 3 개 + 벽 선."""
        for a_h in (0.0, Hf / 2, Hf):
            rr = rb + kf * a_h
            uv = project(np.stack([hole[0] + rr * np.cos(th), hole[1] + rr * np.sin(th), np.full_like(th, hole[2] + a_h)], 1)); uv[:, 0] += x0
            d.line([tuple(p) for p in uv.tolist()], fill=col, width=1)
        for ang in np.linspace(0, 2 * np.pi, 8, endpoint=False):
            P = np.array([[hole[0] + rb * np.cos(ang), hole[1] + rb * np.sin(ang), hole[2]],
                          [hole[0] + (rb + kf * Hf) * np.cos(ang), hole[1] + (rb + kf * Hf) * np.sin(ang), hole[2] + Hf]])
            uv = project(P); uv[:, 0] += x0
            d.line([tuple(uv[0]), tuple(uv[1])], fill=col, width=1)

    def trail(d, x0, r, t_now, col):
        lo, hi = np.searchsorted(r["tt"], t_now - a.trail), np.searchsorted(r["tt"], t_now, side="right")
        if hi - lo >= 2:
            tr = r["tr"]
            P = np.stack([hole0[0] + tr[lo:hi, C["x_cmd"]], hole0[1] + tr[lo:hi, C["y_cmd"]], r["base"][2] + tr[lo:hi, C["z_cmd"]]], 1)
            uv = project(P); uv[:, 0] += x0
            d.line([tuple(p) for p in uv.tolist()], fill=col, width=3, joint="curve")
            d.ellipse([uv[-1, 0] - 4, uv[-1, 1] - 4, uv[-1, 0] + 4, uv[-1, 1] + 4], fill=col, outline=BG, width=1)
        lo, hi = np.searchsorted(r["t"], t_now - a.trail), np.searchsorted(r["t"], t_now, side="right")
        if hi - lo >= 2:
            uv = project(r["hole"][lo:hi] + r["tip"][lo:hi]); uv[:, 0] += x0
            d.line([tuple(p) for p in uv.tolist()], fill=TRUE, width=2, joint="curve")
            d.ellipse([uv[-1, 0] - 4, uv[-1, 1] - 4, uv[-1, 0] + 4, uv[-1, 1] + 4], fill=TRUE, outline=BG, width=1)

    f_t, f_m, f_s, f_big = (ImageFont.truetype(FONT_B, 22), ImageFont.truetype(FONT, 18), ImageFont.truetype(FONT, 14), ImageFont.truetype(FONT_B, 30))
    lat = [1000 * np.hypot(r["tip"][:, 0], r["tip"][:, 1]) for r in runs]
    t_max = max(r["t"][-1] for r in runs)
    U = E.GEOMS[a.geom]
    lead = 1000 * (U.get("clearance", 0.0005) + U.get("hole_chamfer", 0.0015))
    d_hi = 10 * np.ceil(max(v.max() for v in lat) / 10)
    f_hi = 5 * np.ceil(max(max(r["fc"].max() for r in runs), 5.0) / 5)
    ch_d = Chart((0, PH, PW, PH + SH), "실제 다리 끝이 구멍 축에서 벗어난 거리 (mm)", d_hi, list(np.arange(0, d_hi + 1, 10)), a.win, ref=(lead, f"틈+모따기 {lead:g}"))
    ch_f = Chart((PW, PH, 2 * PW, PH + SH), "다리가 상판을 누르는 힘 (N)", f_hi, list(np.arange(0, f_hi + 1, 5)), a.win)
    IN, SPAN = 150, a.inset_mm

    def inset(d, x0, y0, r, t_now, col, show_tube):
        d.rectangle([x0, y0, x0 + IN, y0 + IN], fill=BG, outline=GRID, width=1)
        cx, cy, s = x0 + IN / 2, y0 + IN / 2, IN / 2 / SPAN
        d.ellipse([cx - lead * s, cy - lead * s, cx + lead * s, cy + lead * s], outline=MUTED, width=1)             # 다리 끝 중심이 이 원 안이면 들어감
        if show_tube:
            d.ellipse([cx - 1000 * rb * s, cy - 1000 * rb * s, cx + 1000 * rb * s, cy + 1000 * rb * s], outline=col, width=1)
        ax_, ay_ = 1000 * r["aim"][0], 1000 * r["aim"][1]                                                           # 조작자의 조준점 (화면 위 = +x, 왼쪽 = +y)
        px, py = cx - ay_ * s, cy - ax_ * s
        d.line([(px - 5, py - 5), (px + 5, py + 5)], fill=INK, width=2); d.line([(px - 5, py + 5), (px + 5, py - 5)], fill=INK, width=2)
        lo, hi = np.searchsorted(r["tt"], t_now - a.trail), np.searchsorted(r["tt"], t_now, side="right")
        X = np.clip(1000 * r["tr"][lo:hi, C["x_cmd"]], -SPAN, SPAN); Y = np.clip(1000 * r["tr"][lo:hi, C["y_cmd"]], -SPAN, SPAN)
        if len(X) > 1:
            d.line(list(zip((cx - Y * s).tolist(), (cy - X * s).tolist())), fill=col, width=2)
        lo, hi = np.searchsorted(r["t"], t_now - a.trail), np.searchsorted(r["t"], t_now, side="right")
        X = np.clip(1000 * r["tip"][lo:hi, 0], -SPAN, SPAN); Y = np.clip(1000 * r["tip"][lo:hi, 1], -SPAN, SPAN)
        if len(X) > 1:
            d.line(list(zip((cx - Y * s).tolist(), (cy - X * s).tolist())), fill=TRUE, width=1)
            d.ellipse([cx - Y[-1] * s - 3, cy - X[-1] * s - 3, cx - Y[-1] * s + 3, cy - X[-1] * s + 3], fill=TRUE)
        d.text((x0 + 6, y0 + 4), f"위에서 봄 ±{SPAN:g} mm", font=f_s, fill=MUTED)
        d.text((x0 + 6, y0 + IN - 20), "명령", font=f_s, fill=col); d.text((x0 + 44, y0 + IN - 20), "실제", font=f_s, fill=TRUE); d.text((x0 + 82, y0 + IN - 20), "× 조준", font=f_s, fill=INK)

    def frame(t_now, end_card=None):
        im = Image.new("RGB", (2 * PW, PH + SH), BG)
        d = ImageDraw.Draw(im)
        for i, r in enumerate(runs):
            k = max(min(int(np.searchsorted(r["t"], t_now, side="right")) - 1, len(r["t"]) - 1), 0)
            tt = min(t_now, r["t"][-1])
            im.paste(Image.fromarray(view(r, k)), (i * PW, 0))
            x0 = i * PW
            if r["tag"] in OUTLINE:
                funnel_outline(d, x0, hole0, COLORS[i])
            trail(d, x0, r, tt, COLORS[i])
            d.rectangle([x0, 0, x0 + PW, 44], fill=BG)
            d.rectangle([x0 + 14, 14, x0 + 30, 30], fill=COLORS[i])
            d.text((x0 + 40, 22), r["name"], font=f_t, fill=INK, anchor="lm")
            d.text((x0 + PW - 14, 22), f"{tt:5.1f} s", font=f_m, fill=MUTED, anchor="rm")
            d.rectangle([x0, PH - 40, x0 + PW, PH], fill=BG)
            d.text((x0 + 14, PH - 20), f"다리 끝: 입구 위 {1000 * r['tip'][k, 2]:5.1f} mm · 옆 {lat[i][k]:4.1f} mm", font=f_m, fill=INK, anchor="lm")
            inset(d, x0 + PW - IN - 10, 54, r, tt, COLORS[i], r["tag"] in OUTLINE)
            te = r["res"]["t_engage"]
            if te is not None and t_now >= te:
                msg = f"나사 맞물림 {te:.1f} s"
            elif t_now >= r["t"][-1]:
                msg = "실패 — 맞물리지 않음" if not r["res"]["engaged"] else "실패"
            else:
                msg = None
            if msg:
                w = d.textlength(msg, font=f_t) + 28
                d.rectangle([x0 + 14, 56, x0 + 14 + w, 96], fill=BG, outline=COLORS[i], width=2)
                d.text((x0 + 14 + w / 2, 76), msg, font=f_t, fill=INK, anchor="mm")
        d.line([(PW, 0), (PW, PH)], fill=BG, width=2)
        ch_d.draw(d, f_m, f_s, [(COLORS[i], r["t"], lat[i]) for i, r in enumerate(runs)], t_now)
        ch_f.draw(d, f_m, f_s, [(COLORS[i], r["t"], r["fc"]) for i, r in enumerate(runs)], t_now)
        cap = f"val seed {a.seed} · 조준 오차 {a.e_mm:g} mm · {'손목 보정 · ' if a.comp == 'wrist' else ''}{a.speed:g}배속 · 시뮬 시간"
        if a.pair is None and a.comp is None:
            d.text((2 * PW - 12, PH + 10), cap, font=f_s, fill=MUTED, anchor="ra")      # 기존 자리 (기존 영상과 같게)
        else:                                                                           # 짧게 — 오른쪽 그래프 제목과 안 겹치게
            d.text((2 * PW - 12, PH + 10), f"seed {a.seed} · 조준 {a.e_mm:g} mm · {'손목 보정 · ' if a.comp == 'wrist' else ''}{a.speed:g}배속", font=f_s, fill=MUTED, anchor="ra")
        if end_card:
            im = Image.blend(im, Image.new("RGB", im.size, BG), 0.84)
            d = ImageDraw.Draw(im)
            y = 130
            for txt, font, col in end_card:
                d.text((PW, y), txt, font=font, fill=col, anchor="mm")
                y += 56 if font is f_big else 40
        return np.asarray(im)

    card = None
    if a.card:
        lines = json.load(open(a.card, encoding="utf-8"))
        card = [(s, {"big": f_big, "m": f_m}[k], {"ink": INK, "muted": MUTED}[c]) for k, c, s in lines]
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    if a.stills is not None:
        for t in a.stills:
            p = os.path.join(a.cache, f"insert_still_{a.seed}_{int(abs(10 * t)):03d}{'_card' if t < 0 else ''}.png")
            imageio.imwrite(p, frame(t) if t >= 0 else frame(t_max, card))
            print("still", p)
        return
    out_fps = 30
    ts = np.arange(0.0, t_max, a.speed / out_fps)
    with imageio.get_writer(a.out, fps=out_fps, codec="libx264", quality=7, macro_block_size=8) as w:
        for t in ts:
            w.append_data(frame(float(t)))
        last = frame(t_max)
        for _ in range(int(1.5 * out_fps)):
            w.append_data(last)
        if card:
            endf = frame(t_max, card)
            for _ in range(int(6 * out_fps)):
                w.append_data(endf)
    print(json.dumps(dict(out=a.out, frames=len(ts), sim_sec=float(t_max), speed=a.speed,
                          results={r["tag"]: {x: r["res"][x] for x in ("success", "engaged", "t_engage", "tip_lat_mm_end", "tip_h_mm_end", "f_contact_max")} for r in runs}), ensure_ascii=False))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=810002)
    ap.add_argument("--e_mm", type=float, default=6.0)
    ap.add_argument("--geom", default="stud16")
    ap.add_argument("--grasp", type=float, default=0.075)
    ap.add_argument("--wrist", type=float, default=None)
    ap.add_argument("--cache", required=True, help="에피소드 기록(npz)·정지 화면을 둘 폴더")
    ap.add_argument("--out", default=os.path.join(ROOT, "results", "exp007", "videos", "insert_compare.mp4"))
    ap.add_argument("--only_run", action="store_true")
    ap.add_argument("--speed", type=float, default=0.5)
    ap.add_argument("--trail", type=float, default=3.0)
    ap.add_argument("--win", type=float, default=12.0)
    ap.add_argument("--inset_mm", type=float, default=15.0)
    ap.add_argument("--leg_alpha", type=float, default=0.5)
    ap.add_argument("--az", type=float, default=120.0)
    ap.add_argument("--el", type=float, default=-14.0)
    ap.add_argument("--dist", type=float, default=0.30)
    ap.add_argument("--look_z", type=float, default=0.03)
    ap.add_argument("--stills", type=float, nargs="*", help="영상 대신 이 시각들의 정지 화면만 (음수 = 끝 화면)")
    ap.add_argument("--card", default=None, help="끝 화면 문구 JSON: [[\"big\"|\"m\", \"ink\"|\"muted\", 문장], ...]")
    ap.add_argument("--pair", default=None, help="왼쪽,오른쪽 조합 (PRESETS 이름) — 없으면 기존 '필터 없음 맞추고 · 깔때기'")
    ap.add_argument("--comp", default=None, choices=[None, "wrist"], help="손목 세 관절 서보 보정 (eval 의 COMP_WRIST_P)")
    a = ap.parse_args()
    assert 810000 <= a.seed < 820000, "val seed 만"
    if a.pair is not None:
        tags = a.pair.split(",")
        assert len(tags) == 2 and all(t in PRESETS for t in tags), tags
        RUNS[:] = [(t, PRESETS[t][0], PRESETS[t][1]) for t in tags]
        EXTRA.update({t: PRESETS[t][2] for t in tags})
        OUTLINE.clear(); OUTLINE.update({t for t in tags if PRESETS[t][3]})
    os.makedirs(a.cache, exist_ok=True)
    for tag, _, method in RUNS:
        if not os.path.exists(os.path.join(a.cache, _cache_name(tag, a))):
            r = run_episode(tag, method, a)
            print(tag, json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items()}, ensure_ascii=False), flush=True)
    if not a.only_run:
        compose(a)
