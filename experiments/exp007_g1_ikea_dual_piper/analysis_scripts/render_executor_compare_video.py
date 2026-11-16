"""실행기 비교 영상 (exp007, 2026-11-11): 같은 val seed · 같은 정책으로 기존 실행기와 abs_height 실행기를 나란히.

1) 각 구성을 시뮬 시간으로 실행 (rollout_hand 의 시뮬 시간 루프와 같은 순서) 하면서 30 Hz 프레임마다 qpos·계측값을 저장 → <cache>/<tag>_<seed>.npz
2) 저장한 qpos 를 같은 초기화의 모델에 넣어 렌더 (물리는 다시 돌리지 않음), 아래에 잡는 높이·회전수 추이.
영상은 보여주기용 — 수치는 평가 결과 파일이 기준. val seed 만 사용 (test seed 로 돌리지 않음).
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

CONFIGS = [("legacy", "기존 실행기", {}), ("absheight", "높이 수정 (규약 v2)", {"abs_height": True})]
COLORS = {"legacy": (240, 138, 60), "absheight": (78, 156, 255)}      # 어두운 바탕 위 주황/파랑
BG, INK, MUTED, GRID = (18, 20, 24), (236, 238, 242), (150, 156, 166), (52, 56, 64)
FONT = r"C:\Windows\Fonts\malgun.ttf"
FONT_B = r"C:\Windows\Fonts\malgunbd.ttf"


def run_episode(args):
    """시뮬 시간 1 에피소드 + 프레임별 기록. twist_policy.rollout_hand (realtime=False) 와 같은 호출 순서."""
    tag, ex_kw, seed, ckpt, max_sec, cache = args
    from gen_statgen_demos import env_params
    from casil.teleop_sim.replay import HandExecutor
    from casil.teleop_sim.scene import DualPiperSim
    from casil.teleop_sim.twist_policy import Policy, _HandHist, _obs, _result
    sim = DualPiperSim()
    ex = HandExecutor(sim, seed, env_params(seed), realtime=False, **ex_kw)
    if not ex.ok:
        raise RuntimeError(f"seed {seed}: 시작 실패 ({getattr(ex, 'reason', 'engage fail')}) — 다른 seed 를 고를 것")
    pol = Policy(ckpt); pol.reset()
    H = _HandHist()
    obs = lambda: np.concatenate([_obs(sim), H.extra()])
    th = sim.threads[0]
    Q, M = [], []

    def log():
        tip, lax, _ = sim.leg_pose()
        p, _ = sim.tcp_world("R")
        st = th.last or {}
        Q.append(sim.data.qpos.copy())
        M.append([sim.time, st.get("turns", 0.0), 1000 * float((p - tip) @ lax), float(ex.gate.closed), float(th.seated), float(th.tight)])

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
    res = _result(sim, ex.hole, t_tight, sim.time, dict(mode="hand-simtime", executor=ex_kw, seed=seed))
    np.savez_compressed(os.path.join(cache, f"{tag}_{seed}.npz"), qpos=np.array(Q), meas=np.array(M), result=json.dumps(res, default=float))
    return tag, res


class Chart:
    """아래 띠의 선 그래프 1 개 (두 구성, 현재 시각까지만 그림)."""

    def __init__(self, box, title, unit, t_max, y_lo, y_hi, ticks, ref=None, ref_inside=False):
        self.x0, self.y0, self.x1, self.y1 = box
        self.title, self.unit, self.t_max, self.y_lo, self.y_hi, self.ticks, self.ref, self.ref_inside = title, unit, t_max, y_lo, y_hi, ticks, ref, ref_inside
        self.px0, self.px1, self.py0, self.py1 = self.x0 + 58, self.x1 - 96, self.y0 + 34, self.y1 - 28

    def xy(self, t, v):
        x = self.px0 + (self.px1 - self.px0) * np.asarray(t) / self.t_max
        y = self.py1 - (self.py1 - self.py0) * (np.clip(v, self.y_lo, self.y_hi) - self.y_lo) / (self.y_hi - self.y_lo)
        return x, y

    def draw(self, d, f, fs, series, t_now):
        d.text((self.x0 + 12, self.y0 + 6), self.title, font=f, fill=INK)
        for v in self.ticks:
            _, y = self.xy(0, v)
            d.line([(self.px0, y), (self.px1, y)], fill=GRID, width=1)
            d.text((self.px0 - 8, y), f"{v:g}", font=fs, fill=MUTED, anchor="rm")
        for tt in range(0, int(self.t_max) + 1, 60):
            x, _ = self.xy(tt, self.y_lo)
            d.text((x, self.py1 + 6), f"{tt}s", font=fs, fill=MUTED, anchor="ma")
        if self.ref is not None:
            _, y = self.xy(0, self.ref[0])
            for x in range(int(self.px0), int(self.px1), 10):
                d.line([(x, y), (x + 5, y)], fill=MUTED, width=1)
            if self.ref_inside:
                d.text((self.px0 + 8, y + 5), self.ref[1], font=fs, fill=MUTED, anchor="la")
            else:
                d.text((self.px1 + 6, y), self.ref[1], font=fs, fill=MUTED, anchor="lm")
        ends = []
        for tag, t, v in series:
            n = int(np.searchsorted(t, t_now, side="right"))
            if n < 2:
                continue
            x, y = self.xy(t[:n], v[:n])
            d.line(list(zip(x.tolist(), y.tolist())), fill=COLORS[tag], width=2)
            d.ellipse([x[-1] - 4, y[-1] - 4, x[-1] + 4, y[-1] + 4], fill=COLORS[tag], outline=BG, width=2)
            ends.append([x[-1], y[-1], f"{v[n - 1]:.{0 if self.unit == 'mm' else 2}f}"])
        if len(ends) == 2 and abs(ends[0][1] - ends[1][1]) < 16:       # 끝 라벨이 겹치면 위아래로 벌림
            lo, hi = sorted(ends, key=lambda e: e[1])
            mid = (lo[1] + hi[1]) / 2
            lo[1], hi[1] = mid - 8, mid + 8
        for x, y, s in ends:
            d.text((x + 9, y), s, font=fs, fill=INK, anchor="lm")


def compose(a):
    import imageio.v2 as imageio
    import mujoco
    from PIL import Image, ImageDraw, ImageFont
    from gen_statgen_demos import env_params
    from casil.teleop_sim.replay import FPS, HandExecutor
    from casil.teleop_sim.scene import DualPiperSim

    runs = {}
    for tag, _, _ in CONFIGS:
        z = np.load(os.path.join(a.cache, f"{tag}_{a.seed}.npz"))
        runs[tag] = dict(qpos=z["qpos"], m=z["meas"], res=json.loads(str(z["result"])))
    sim = DualPiperSim()
    ex = HandExecutor(sim, a.seed, env_params(a.seed), realtime=False)      # 렌더용 모델을 같은 초기화로 (물리는 더 돌리지 않음)
    assert ex.ok
    PW, PH, SH = 640, 480, 240
    rend = mujoco.Renderer(sim.model, PH, PW)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = sim.hole_world(sim.hole_R) + np.array([0.0, 0.0, a.look_z])
    cam.distance, cam.azimuth, cam.elevation = a.dist, a.az, a.el

    def view(q):
        sim.data.qpos[:] = q
        mujoco.mj_forward(sim.model, sim.data)
        rend.update_scene(sim.data, camera=cam)
        return rend.render()

    f_t, f_m, f_s, f_big = (ImageFont.truetype(FONT_B, 22), ImageFont.truetype(FONT, 18), ImageFont.truetype(FONT, 14), ImageFont.truetype(FONT_B, 30))
    t_max = max(r["m"][-1, 0] for r in runs.values())
    h_all = np.concatenate([r["m"][:, 2] for r in runs.values()])
    h_lo, h_hi = 100 * np.floor(h_all.min() / 100), 100 * np.ceil(h_all.max() / 100)
    turns_seat = max(r["m"][r["m"][:, 4] > 0.5, 1].min() if (r["m"][:, 4] > 0.5).any() else 0 for r in runs.values())
    ch_h = Chart((0, PH, PW, PH + SH), "잡는 높이 — 다리 아래 끝 기준 (mm)", "mm", t_max, h_lo, h_hi,
                 list(np.arange(h_lo, h_hi + 1, 100)), ref=(runs["legacy"]["m"][0, 2], "시작"))
    ch_t = Chart((PW, PH, 2 * PW, PH + SH), "다리 회전수", "회", t_max, 0.0, 2.0, [0, 0.5, 1.0, 1.5, 2.0], ref=(turns_seat, "바닥 닿음"), ref_inside=True)

    def frame(t_now, end_card=None, speed=None):
        im = Image.new("RGB", (2 * PW, PH + SH), BG)
        d = ImageDraw.Draw(im)
        for i, (tag, name, _) in enumerate(CONFIGS):
            r = runs[tag]; m = r["m"]
            k = min(int(np.searchsorted(m[:, 0], t_now, side="right")) - 1, len(m) - 1)
            k = max(k, 0)
            done = t_now >= m[-1, 0]
            im.paste(Image.fromarray(view(r["qpos"][k])), (i * PW, 0))
            x0 = i * PW
            d.rectangle([x0, 0, x0 + PW, 44], fill=BG)
            d.rectangle([x0 + 14, 14, x0 + 30, 30], fill=COLORS[tag])
            d.text((x0 + 40, 22), name, font=f_t, fill=INK, anchor="lm")
            d.text((x0 + PW - 14, 22), f"{min(t_now, m[-1, 0]):5.1f} s", font=f_m, fill=MUTED, anchor="rm")
            d.rectangle([x0, PH - 40, x0 + PW, PH], fill=BG)
            grip = "잡음" if m[k, 3] > 0.5 else "놓음"
            d.text((x0 + 14, PH - 20), f"회전 {m[k, 1]:.2f}   잡는 높이 {m[k, 2]:.0f} mm   손 {grip}", font=f_m, fill=INK, anchor="lm")
            if done:
                ok = r["res"]["success"]
                msg = f"체결 완료 {r['res']['t_tight']:.0f} s" if ok else f"실패 — {r['res']['turns']:.2f} 회전에서 시간 초과"
                w = d.textlength(msg, font=f_t) + 28
                d.rectangle([x0 + PW - w - 14, 56, x0 + PW - 14, 96], fill=BG, outline=COLORS[tag], width=2)
                d.text((x0 + PW - 14 - w / 2, 76), msg, font=f_t, fill=INK, anchor="mm")
        d.line([(PW, 0), (PW, PH)], fill=BG, width=2)
        ser = lambda col: [(tag, runs[tag]["m"][:, 0], runs[tag]["m"][:, col]) for tag, _, _ in CONFIGS]
        ch_h.draw(d, f_m, f_s, ser(2), t_now)
        ch_t.draw(d, f_m, f_s, ser(1), t_now)
        d.text((2 * PW - 12, PH + 10), f"val seed {a.seed} · {speed or a.speed:g}배속 · 시뮬 시간", font=f_s, fill=MUTED, anchor="ra")
        if end_card:
            ov = Image.new("RGB", im.size, BG)
            im = Image.blend(im, ov, 0.82)
            d = ImageDraw.Draw(im)
            y = 150
            for txt, font, col in end_card:
                d.text((PW, y), txt, font=font, fill=col, anchor="mm")
                y += 56 if font is f_big else 40
        return np.asarray(im)

    card = None
    if a.test_fix and a.test_legacy and os.path.exists(a.test_fix) and os.path.exists(a.test_legacy):
        sf, sl = (json.load(open(p, encoding="utf-8"))["summary"] for p in (a.test_fix, a.test_legacy))
        card = [("test 50 seed (규약 v2, 시뮬 시간 230 s, 1 회)", f_m, MUTED),
                (f"기존 실행기 {sl['success']}/{sl['n']}  →  높이 수정 {sf['success']}/{sf['n']}", f_big, INK),
                (f"높이 수정 95 % 구간 {100 * sf['wilson95'][0]:.0f}–{100 * sf['wilson95'][1]:.0f} % · 손상 {sf['damaged']}", f_m, INK),
                ("정책·시뮬 매개변수는 그대로, 실행기의 연 동안 목표 높이만 시작 높이 기준으로 바꿈", f_m, MUTED),
                (f"위 영상은 val seed {a.seed} 한 개의 예시 — 실시간 모드와 실제 로봇은 해당 없음", f_m, MUTED)]
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    if a.stills:
        for t in a.stills:
            p = os.path.join(a.cache, f"still_{a.seed}_{int(t):03d}.png")
            imageio.imwrite(p, frame(t, card if t < 0 else None) if t >= 0 else frame(t_max, card))
            print("still", p)
        return
    out_fps = 30
    t_fast = min(r["m"][-1, 0] for r in runs.values()) + 3.0          # 먼저 끝난 쪽이 끝난 뒤에는 빠르게
    ts, t = [], 0.0
    while t < t_max:
        sp = a.speed if t < t_fast else a.speed_late
        ts.append((t, sp)); t += sp / out_fps
    ts.append((t_max, a.speed_late))
    n = len(ts)
    with imageio.get_writer(a.out, fps=out_fps, codec="libx264", quality=7, macro_block_size=8) as w:
        for t, sp in ts:
            w.append_data(frame(t, speed=sp))
        last = frame(t_max)
        for _ in range(int(1.5 * out_fps)):
            w.append_data(last)
        if card:
            endf = frame(t_max, card)
            for _ in range(int(5 * out_fps)):
                w.append_data(endf)
    print(json.dumps(dict(out=a.out, frames=n, sim_sec=float(t_max), speed=[a.speed, a.speed_late],
                          results={k: {x: v["res"][x] for x in ("success", "turns", "t_tight", "sec")} for k, v in runs.items()}), ensure_ascii=False))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=810001)
    ap.add_argument("--ckpt", default=os.path.join(ROOT, "runs", "exp007v2h_hand_mlp_s0", "best.pt"))
    ap.add_argument("--max_sec", type=float, default=230.0)
    ap.add_argument("--cache", required=True, help="에피소드 기록(npz)·시험 정지 화면을 둘 폴더")
    ap.add_argument("--out", default=os.path.join(ROOT, "results", "exp007", "videos", "executor_compare.mp4"))
    ap.add_argument("--speed", type=float, default=4.0)
    ap.add_argument("--speed_late", type=float, default=12.0, help="한쪽이 끝난 뒤 배속")
    ap.add_argument("--az", type=float, default=120.0)
    ap.add_argument("--el", type=float, default=-12.0)
    ap.add_argument("--dist", type=float, default=1.05)
    ap.add_argument("--look_z", type=float, default=0.25)
    ap.add_argument("--stills", type=float, nargs="*", help="영상 대신 이 시각들의 정지 화면만 저장 (음수 = 끝 화면)")
    ap.add_argument("--test_fix", default=os.path.join(ROOT, "results", "exp007", "policies", "TEST_v2_absheight_hand_mlp_s0_simtime.json"))
    ap.add_argument("--test_legacy", default=os.path.join(ROOT, "results", "exp007", "policies", "TEST_fastik_hand_mlp_s0_simtime.json"))
    a = ap.parse_args()
    assert 810000 <= a.seed < 820000, "val seed 만 (test seed 는 규약상 구성마다 1 회)"
    os.makedirs(a.cache, exist_ok=True)
    todo = [(tag, kw, a.seed, a.ckpt, a.max_sec, a.cache) for tag, _, kw in CONFIGS if not os.path.exists(os.path.join(a.cache, f"{tag}_{a.seed}.npz"))]
    if todo:
        with mp.Pool(len(todo)) as pool:
            for tag, res in pool.map(run_episode, todo):
                print(tag, json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in res.items()}, ensure_ascii=False), flush=True)
    compose(a)
