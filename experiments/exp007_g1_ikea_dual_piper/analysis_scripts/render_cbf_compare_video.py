"""CBF 명령 필터 비교 영상·기록 (exp007, 2026-11-12): 같은 val seed · 같은 정책 · 같은 실행기(abs_height)에서 필터 끔(관찰)과 켬을 나란히.

1) 각 구성을 시뮬 시간으로 실행 (rollout_hand 시뮬 시간 루프와 같은 호출 순서) → <cache>/<tag>_<seed>.npz
   qpos (30 Hz), meas (30 Hz: t, 회전수, 잡음, seat, tight), trace (100 Hz: cbf_filter.CbfCommandFilter.COLS), 결과.
2) 저장한 qpos 로 렌더 + 잡은 점(다리 중심선 위 점)의 명령/실제 자취, 아래에 축 이탈 추이.
영상은 보여주기용 — 수치는 평가 결과 파일이 기준. val seed 만 사용.
"""
import argparse
import json
import multiprocessing as mp
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, ROOT); sys.path.insert(0, HERE)

COLORS = [(240, 138, 60), (78, 156, 255)]               # 어두운 바탕 위 주황(필터 없음)/파랑(필터)
BG, INK, MUTED, GRID, MEAS = (18, 20, 24), (236, 238, 242), (150, 156, 166), (52, 56, 64), (214, 218, 226)
def _first_font(*paths):
    """Windows 맑은 고딕이 없으면 (Linux 로봇 PC) Noto Sans CJK 로 대신함."""
    for p in paths:
        if os.path.exists(p):
            return p
    return paths[0]


FONT = _first_font(r"C:\Windows\Fonts\malgun.ttf", "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
FONT_B = _first_font(r"C:\Windows\Fonts\malgunbd.ttf", "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc")


def parse_config(s):
    """'tag:이름:key=val,key=val' — key 는 CbfCommandFilter 인자 (active 는 on/off). 예: base:필터 없음:active=off"""
    tag, name, kv = s.split(":", 2)
    cbf = {}
    for item in filter(None, kv.split(",")):
        k, v = item.split("=")
        cbf[k] = (v == "on") if k == "active" else v if k == "when" else float(v)
    return tag, name, cbf


def run_episode(args):
    tag, cbf, seed, ckpt, max_sec, cache = args
    from gen_statgen_demos import env_params
    from casil.teleop_sim.replay import HandExecutor
    from casil.teleop_sim.scene import DualPiperSim
    from casil.teleop_sim.twist_policy import Policy, _HandHist, _obs, _result
    sim = DualPiperSim()
    ex_kw = dict(abs_height=True, cbf=cbf)
    ex = HandExecutor(sim, seed, env_params(seed), realtime=False, **ex_kw)
    if not ex.ok:
        raise RuntimeError(f"seed {seed}: 시작 실패 ({getattr(ex, 'reason', 'engage fail')}) — 다른 seed 를 고를 것")
    pol = Policy(ckpt); pol.reset()
    H = _HandHist()
    obs = lambda: np.concatenate([_obs(sim), H.extra()])
    th = sim.threads[0]
    Q, M = [], []

    def log():
        st = th.last or {}
        Q.append(sim.data.qpos.copy())
        M.append([sim.time, st.get("turns", 0.0), float(ex.gate.closed), float(th.seated), float(th.tight)])

    t_tight = None
    ex.step(0.0, True); log()
    chunk, j, base = None, 0, 0.0
    while sim.time < max_sec:
        pol.push(obs())
        if chunk is None or j >= pol.execute:
            chunk = pol.predict(); j, base = 0, H.yaw[-1]
        y, c = base + chunk[j, 0], chunk[j, 1] > 0.5
        ex.step(y, c); H.add(y, c); j += 1
        log()
        if t_tight is None and th.tight:
            t_tight = sim.time
        if (t_tight is not None and sim.time - t_tight > 0.5) or sim.thread_best()["damaged"]:
            break
    res = _result(sim, ex.hole, t_tight, sim.time, dict(mode="hand-simtime", executor=ex_kw, seed=seed, cbf=ex.cbf.summary()))
    np.savez_compressed(os.path.join(cache, f"{tag}_{seed}.npz"), qpos=np.array(Q), meas=np.array(M), trace=ex.cbf.trace(),
                        hole=np.asarray(ex.hole), base=np.asarray(sim.base["R"]), result=json.dumps(res, default=float))
    return tag, res


class Chart:
    """아래 띠의 선 그래프 (최근 win 초만 보이는 흐르는 창)."""

    def __init__(self, box, title, y_hi, ticks, win, ref=None):
        self.x0, self.y0, self.x1, self.y1 = box
        self.title, self.y_hi, self.ticks, self.win, self.ref = title, y_hi, ticks, win, ref
        self.px0, self.px1, self.py0, self.py1 = self.x0 + 52, self.x1 - 70, self.y0 + 38, self.y1 - 28

    def xy(self, t, v, t_now):
        t_lo = max(t_now - self.win, 0.0)
        x = self.px0 + (self.px1 - self.px0) * (np.asarray(t) - t_lo) / self.win
        y = self.py1 - (self.py1 - self.py0) * np.clip(v, 0, self.y_hi) / self.y_hi
        return x, y

    def draw(self, d, f, fs, series, t_now):
        d.text((self.x0 + 12, self.y0 + 8), self.title, font=f, fill=INK)
        for v in self.ticks:
            _, y = self.xy(0, v, 0)
            d.line([(self.px0, y), (self.px1, y)], fill=GRID, width=1)
            d.text((self.px0 - 8, y), f"{v:g}", font=fs, fill=MUTED, anchor="rm")
        t_lo = max(t_now - self.win, 0.0)
        for tt in range(int(np.ceil(t_lo / 2) * 2), int(t_lo + self.win) + 1, 2):
            x, _ = self.xy(tt, 0, t_now)
            d.text((x, self.py1 + 6), f"{tt}s", font=fs, fill=MUTED, anchor="ma")
        if self.ref is not None:
            _, y = self.xy(0, self.ref[0], 0)
            for x in range(int(self.px0), int(self.px1), 10):
                d.line([(x, y), (x + 5, y)], fill=MUTED, width=1)
            d.text((self.px1 + 6, y), self.ref[1], font=fs, fill=MUTED, anchor="lm")
        ends = []
        for col, t, v in series:
            a, b = np.searchsorted(t, t_lo), np.searchsorted(t, t_now, side="right")
            if b - a < 2:
                continue
            x, y = self.xy(t[a:b], v[a:b], t_now)
            d.line(list(zip(x.tolist(), y.tolist())), fill=col, width=2)
            d.ellipse([x[-1] - 4, y[-1] - 4, x[-1] + 4, y[-1] + 4], fill=col, outline=BG, width=2)
            ends.append([x[-1], y[-1], f"{v[b - 1]:.1f}"])
        if len(ends) == 2 and abs(ends[0][1] - ends[1][1]) < 16:
            lo, hi = sorted(ends, key=lambda e: e[1])
            mid = (lo[1] + hi[1]) / 2
            lo[1], hi[1] = mid - 8, mid + 8
        for x, y, s in ends:
            d.text((x + 9, y), s, font=fs, fill=INK, anchor="lm")


def compose(a, configs):
    import imageio.v2 as imageio
    import mujoco
    from PIL import Image, ImageDraw, ImageFont
    from gen_statgen_demos import env_params
    from casil.teleop_sim.cbf_filter import CbfCommandFilter
    from casil.teleop_sim.replay import HandExecutor
    from casil.teleop_sim.scene import DualPiperSim

    C = {c: i for i, c in enumerate(CbfCommandFilter.COLS)}
    runs = []
    for tag, name, cbf in configs:
        z = np.load(os.path.join(a.cache, f"{tag}_{a.seed}.npz"))
        runs.append(dict(tag=tag, name=name, qpos=z["qpos"], m=z["meas"], tr=z["trace"], hole=z["hole"], base=z["base"], res=json.loads(str(z["result"]))))
    sim = DualPiperSim()
    ex = HandExecutor(sim, a.seed, env_params(a.seed), realtime=False)       # 렌더용 모델을 같은 초기화로 (물리는 더 돌리지 않음)
    assert ex.ok
    PW, PH, SH = 640, 480, 240
    for g in range(sim.model.ngeom):                                        # 잡은 점은 다리 중심선 위(다리 안)라 자취가 보이도록 다리를 반투명하게 (렌더 전용)
        if sim.model.geom_bodyid[g] == sim.leg:
            sim.model.geom_rgba[g, 3] = a.leg_alpha
    rend = mujoco.Renderer(sim.model, PH, PW)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = sim.hole_world(sim.hole_R) + np.array([0.0, 0.0, a.look_z])
    cam.distance, cam.azimuth, cam.elevation = a.dist, a.az, a.el
    # 자유 카메라의 투영 (자취를 화면 위에 겹쳐 그리기 위함 — 잡은 점은 다리·그리퍼 안쪽이라 3D 로 넣으면 가려짐)
    az, el = np.deg2rad(a.az), np.deg2rad(a.el)
    fwd = np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
    c_pos = np.array(cam.lookat) - a.dist * fwd
    c_right = np.cross(fwd, [0, 0, 1.0]); c_right /= np.linalg.norm(c_right)
    c_up = np.cross(c_right, fwd)
    focal = (PH / 2) / np.tan(np.deg2rad(float(sim.model.vis.global_.fovy)) / 2)

    def project(P):
        D = np.asarray(P) - c_pos
        zc = np.maximum(D @ fwd, 1e-6)
        return np.stack([PW / 2 + focal * (D @ c_right) / zc, PH / 2 - focal * (D @ c_up) / zc], 1)

    def view(r, k):
        sim.data.qpos[:] = r["qpos"][k]
        mujoco.mj_forward(sim.model, sim.data)
        rend.update_scene(sim.data, camera=cam)
        return rend.render()

    def trail(d, x0, r, t_now, col):
        tr = r["tr"]
        lo, hi = np.searchsorted(tr[:, 0], t_now - a.trail), np.searchsorted(tr[:, 0], t_now, side="right")
        if hi - lo < 2:
            return
        for kind, c, w in (("meas", MEAS, 2), ("cmd", col, 3)):
            P = np.stack([r["hole"][0] + tr[lo:hi, C[f"x_{kind}"]], r["hole"][1] + tr[lo:hi, C[f"y_{kind}"]], r["base"][2] + tr[lo:hi, C[f"z_{kind}"]]], 1)
            uv = project(P); uv[:, 0] += x0
            d.line([tuple(p) for p in uv.tolist()], fill=c, width=w, joint="curve")
            d.ellipse([uv[-1, 0] - 4, uv[-1, 1] - 4, uv[-1, 0] + 4, uv[-1, 1] + 4], fill=c, outline=BG, width=1)
        ax0 = np.array([[r["hole"][0], r["hole"][1], r["base"][2] + tr[hi - 1, C["z_t"]] + dz] for dz in (-0.06, 0.06)])       # 구멍 축 (목표 높이 ±60 mm)
        u = project(ax0); u[:, 0] += x0
        d.line([tuple(u[0]), tuple(u[1])], fill=MUTED, width=1)

    f_t, f_m, f_s, f_big = (ImageFont.truetype(FONT_B, 22), ImageFont.truetype(FONT, 18), ImageFont.truetype(FONT, 14), ImageFont.truetype(FONT_B, 30))
    t_max = max(r["m"][-1, 0] for r in runs)
    d_hi = 10 * np.ceil(1000 * max(r["tr"][:, C["d_cmd"]].max() for r in runs) / 10)
    m_hi = 10 * np.ceil(1000 * max(r["tr"][:, C["d_meas"]].max() for r in runs) / 10)
    r_mm = 1000 * float(np.median(runs[-1]["tr"][:, C["r_eff"]]))
    ticks = lambda hi: list(np.arange(0, hi + 1, 10 if hi <= 40 else 20))
    ch_c = Chart((0, PH, PW, PH + SH), "명령 경로가 다리 축에서 벗어난 거리 (mm)", d_hi, ticks(d_hi), a.win, ref=(r_mm, f"관 {r_mm:.0f}"))
    ch_m = Chart((PW, PH, 2 * PW, PH + SH), "실제 팔이 다리 축에서 벗어난 거리 (mm)", m_hi, ticks(m_hi), a.win)
    IN, SPAN = 150, a.inset_mm                                              # 위에서 본 작은 그림 (한 변 px, 반폭 mm)

    def inset(d, x0, y0, r, t_now, col):
        d.rectangle([x0, y0, x0 + IN, y0 + IN], fill=BG, outline=GRID, width=1)
        cx, cy, s = x0 + IN / 2, y0 + IN / 2, IN / 2 / SPAN
        d.ellipse([cx - r_mm * s, cy - r_mm * s, cx + r_mm * s, cy + r_mm * s], outline=MUTED, width=1)
        d.line([(cx - 4, cy), (cx + 4, cy)], fill=MUTED); d.line([(cx, cy - 4), (cx, cy + 4)], fill=MUTED)
        tr = r["tr"]
        lo, hi = np.searchsorted(tr[:, 0], t_now - a.trail), np.searchsorted(tr[:, 0], t_now, side="right")
        for kind, c, w in (("meas", MEAS, 1), ("cmd", col, 2)):
            X = np.clip(1000 * tr[lo:hi, C[f"x_{kind}"]], -SPAN, SPAN); Y = np.clip(1000 * tr[lo:hi, C[f"y_{kind}"]], -SPAN, SPAN)
            if len(X) > 1:
                d.line(list(zip((cx - Y * s).tolist(), (cy - X * s).tolist())), fill=c, width=w)      # 화면 위 = 로봇 앞(+x), 화면 왼쪽 = +y
        d.text((x0 + 6, y0 + 4), f"위에서 봄 ±{SPAN:g} mm", font=f_s, fill=MUTED)
        d.text((x0 + 6, y0 + IN - 20), "명령", font=f_s, fill=col); d.text((x0 + 46, y0 + IN - 20), "실제", font=f_s, fill=MEAS)

    def frame(t_now, end_card=None, speed=None):
        im = Image.new("RGB", (2 * PW, PH + SH), BG)
        d = ImageDraw.Draw(im)
        for i, r in enumerate(runs):
            m = r["m"]
            k = max(min(int(np.searchsorted(m[:, 0], t_now, side="right")) - 1, len(m) - 1), 0)
            tt = min(t_now, m[-1, 0])
            im.paste(Image.fromarray(view(r, k)), (i * PW, 0))
            x0 = i * PW
            trail(d, x0, r, tt, COLORS[i])
            d.rectangle([x0, 0, x0 + PW, 44], fill=BG)
            d.rectangle([x0 + 14, 14, x0 + 30, 30], fill=COLORS[i])
            d.text((x0 + 40, 22), r["name"], font=f_t, fill=INK, anchor="lm")
            d.text((x0 + PW - 14, 22), f"{tt:5.1f} s", font=f_m, fill=MUTED, anchor="rm")
            d.rectangle([x0, PH - 40, x0 + PW, PH], fill=BG)
            d.text((x0 + 14, PH - 20), f"회전 {m[k, 1]:.2f}   손 {'잡음' if m[k, 2] > 0.5 else '놓음'}", font=f_m, fill=INK, anchor="lm")
            inset(d, x0 + PW - IN - 10, 54, r, tt, COLORS[i])
            if t_now >= m[-1, 0]:
                ok = r["res"]["success"]
                msg = f"체결 완료 {r['res']['t_tight']:.0f} s" if ok else f"실패 — {r['res']['turns']:.2f} 회전"
                w = d.textlength(msg, font=f_t) + 28
                d.rectangle([x0 + 14, 56, x0 + 14 + w, 96], fill=BG, outline=COLORS[i], width=2)
                d.text((x0 + 14 + w / 2, 76), msg, font=f_t, fill=INK, anchor="mm")
        d.line([(PW, 0), (PW, PH)], fill=BG, width=2)
        ser = lambda col: [(COLORS[i], r["tr"][:, 0], 1000 * r["tr"][:, C[col]]) for i, r in enumerate(runs)]
        ch_c.draw(d, f_m, f_s, ser("d_cmd"), t_now)
        ch_m.draw(d, f_m, f_s, ser("d_meas"), t_now)
        d.text((2 * PW - 12, PH + 10), f"val seed {a.seed} · {speed or a.speed:g}배속 · 시뮬 시간", font=f_s, fill=MUTED, anchor="ra")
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
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    if a.stills is not None:
        for t in a.stills:
            p = os.path.join(a.cache, f"cbf_still_{a.seed}_{int(abs(t)):03d}{'_card' if t < 0 else ''}.png")
            imageio.imwrite(p, frame(t) if t >= 0 else frame(t_max, card))
            print("still", p)
        return
    out_fps = 30
    t_end = t_max if a.t_end is None else min(a.t_end, t_max)
    ts, t = [], a.t_start
    while t < t_end:
        sp = a.speed if t < a.t_slow else a.speed_late
        ts.append((t, sp)); t += sp / out_fps
    with imageio.get_writer(a.out, fps=out_fps, codec="libx264", quality=7, macro_block_size=8) as w:
        for t, sp in ts:
            w.append_data(frame(t, speed=sp))
        last = frame(t_end, speed=ts[-1][1])
        for _ in range(int(1.5 * out_fps)):
            w.append_data(last)
        if card:
            endf = frame(t_end, card)
            for _ in range(int(6 * out_fps)):
                w.append_data(endf)
    print(json.dumps(dict(out=a.out, frames=len(ts), sim_sec=[a.t_start, float(t_end)], speed=[a.speed, a.speed_late],
                          results={r["tag"]: {x: r["res"][x] for x in ("success", "turns", "t_tight", "sec")} for r in runs}), ensure_ascii=False))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=810004)
    ap.add_argument("--ckpt", default=os.path.join(ROOT, "runs", "exp007v2h_hand_mlp_s0", "best.pt"))
    ap.add_argument("--max_sec", type=float, default=230.0)
    ap.add_argument("--cache", required=True, help="에피소드 기록(npz)·정지 화면을 둘 폴더")
    ap.add_argument("--configs", nargs=2, default=["base:필터 없음 (규약 v2):active=off", "cbf:CBF 필터:active=on"],
                    help="'tag:이름:key=val,...' 두 개 (왼쪽·오른쪽)")
    ap.add_argument("--out", default=os.path.join(ROOT, "results", "exp007", "videos", "cbf_compare.mp4"))
    ap.add_argument("--only_run", action="store_true", help="기록(npz)만 만들고 영상은 만들지 않음")
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--speed_late", type=float, default=4.0)
    ap.add_argument("--t_start", type=float, default=0.0)
    ap.add_argument("--t_slow", type=float, default=20.0, help="이 시각까지 --speed, 그 뒤 --speed_late")
    ap.add_argument("--t_end", type=float, default=None)
    ap.add_argument("--trail", type=float, default=2.5, help="자취 길이 (s)")
    ap.add_argument("--win", type=float, default=12.0, help="아래 그래프 창 길이 (s)")
    ap.add_argument("--inset_mm", type=float, default=40.0)
    ap.add_argument("--leg_alpha", type=float, default=0.45)
    ap.add_argument("--az", type=float, default=120.0)
    ap.add_argument("--el", type=float, default=-18.0)
    ap.add_argument("--dist", type=float, default=0.62)
    ap.add_argument("--look_z", type=float, default=0.17)
    ap.add_argument("--stills", type=float, nargs="*", help="영상 대신 이 시각들의 정지 화면만 (음수 = 끝 화면)")
    ap.add_argument("--card", default=None, help="끝 화면 문구 JSON: [[\"big\"|\"m\", \"ink\"|\"muted\", 문장], ...]")
    a = ap.parse_args()
    assert 810000 <= a.seed < 820000, "val seed 만 (test seed 는 규약상 구성마다 1 회)"
    os.makedirs(a.cache, exist_ok=True)
    configs = [parse_config(s) for s in a.configs]
    todo = [(tag, cbf, a.seed, a.ckpt, a.max_sec, a.cache) for tag, _, cbf in configs if not os.path.exists(os.path.join(a.cache, f"{tag}_{a.seed}.npz"))]
    if todo:
        with mp.Pool(len(todo)) as pool:
            for tag, res in pool.map(run_episode, todo):
                res = dict(res); res.pop("cbf", None)
                print(tag, json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in res.items()}, ensure_ascii=False), flush=True)
    if not a.only_run:
        compose(a, configs)
