"""'실제 로봇은 명령대로 안 간다' 영상 (exp007, 2026-11-18). 시뮬 전용 — 로봇에 연결하지 않음.

장면 ① 공개 G1 IKEA 데이터: 꽂는 동안 명령 손끝 vs 실제 손끝 (한 구간) + 전체 통계 그림
     ② 그 어긋남을 시뮬 PiPER 에 넣는 방법 (track_disturb)
     ③ 같은 시작 위치 · 같은 손 궤적 · 실제 위치 가이드: 어긋남 없음 / G1 옆 위치만 / G1 옆 위치 + 회전
     ④ 40번씩 시범 결과 (pilot_g1gap.py → results/exp007/g1gap_pilot_{scale,rot}_v1.json)
     ⑤ 정리

    CASIL_PIPER_TELEOP=~/piper_teleop MUJOCO_GL=egl ~/casil_env/bin/python render_g1gap_story.py --out ~/piper_teleop/reports/deck_media/g1gap_story.webm
"""
import argparse
import glob
import json
import os
import sys

import cv2
import mujoco
import numpy as np
from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, ROOT); sys.path.insert(0, HERE)

import render_learning_story as LS  # noqa: E402  (글꼴·틀·Writer 재사용)
from render_learning_story import BG, BLUE, CAP, FPS, GRAY, GREEN, H, HDR, INK, INK2, ORANGE, PANEL, RED, W, F  # noqa: E402

LS.STAGES = ["① 실제 로봇 데이터", "② 시뮬에 넣기", "③ 시뮬에서 보기", "④ 40번씩 시범", "⑤ 정리"]
TRACE_K = 1312                    # g1_gap_traces_v1 의 구간 번호 (에피소드 331, 3 차원 어긋남 중앙 11.7 mm · 최대 42 mm — 전체 중앙 12 mm 와 비슷한 구간)
SEED = 800010                     # 장면 ③ 시작 위치 (시범에서: 어긋남 없음 성공 · 옆만 성공 · 옆+회전 실패, 가이드 멈춤 190 주기)
PILOT_S = os.path.join(ROOT, "results/exp007/g1gap_pilot_scale_v1.json")
PILOT_R = os.path.join(ROOT, "results/exp007/g1gap_pilot_rot_v1.json")
FIG = os.path.expanduser("~/piper_teleop/reports/figures/deck/fig_g1_gap_ko.png")
COND = {"none": ("가이드 없음", GRAY), "cmd_cbf": ("명령 가이드", BLUE), "ours": ("실제 위치 가이드", ORANGE)}


# ---------- 제목 ----------
def scene_title(w):
    for k in range(int(4.5 * FPS)):
        img = Image.new("RGB", (W, H), BG); d = ImageDraw.Draw(img)
        a = min(1.0, k / 15)
        c = tuple(int(BG[i] + a * (INK[i] - BG[i])) for i in range(3)); c2 = tuple(int(x * a) for x in INK2)
        d.text((W // 2, 340), "실제 로봇은 명령대로 가지 않는다", font=F(80), fill=c, anchor="mm")
        d.text((W // 2, 450), "실제 로봇 조립 기록에서 어긋남을 재고  →  시뮬 로봇에 넣어 보니", font=F(40, False), fill=c, anchor="mm")
        d.text((W // 2, 580), "어긋남 = 로봇에 '여기로 가라' 고 보낸 손끝 위치와, 관절 센서로 잰 실제 손끝 위치의 차이", font=F(30, False), fill=c2, anchor="mm")
        d.text((W // 2, 630), "데이터: 2026 Humanoid IKEA Assembly Challenge (BitRobot · Unitree · Lightwheel AI · SIT, CC-BY-4.0)", font=F(26, False), fill=c2, anchor="mm")
        w.put(img, "0_title" if k == int(4.5 * FPS) - 1 else None)


# ---------- ① G1 데이터 ----------
def g1_segment():
    import pyarrow.parquet as pq
    import g1_tracking_gap as G
    z = np.load(os.path.join(ROOT, "results/exp007/g1_gap_traces_v1.npz"))
    seg = json.loads(str(z["meta"]))["segments"][TRACE_K]
    for f in sorted(glob.glob(os.path.join(G.DATA, "data/*/*.parquet"))):
        if seg["ep"] in set(pq.read_table(f, columns=["episode_index"]).column(0).to_pylist()):
            D = G.load(f); break
    s = np.flatnonzero((D["ep"] == seg["ep"]))
    s = s[np.argsort(D["fr"][s])]
    s = s[(D["fr"][s] >= seg["f0"]) & (D["fr"][s] < seg["f0"] + seg["n"])]
    fk = G.FKArm()
    q, qd = D["q"][s, 7:], D["qd"][s, 7:]
    qa = q.copy(); qa[:, 22:29] = qd[:, 22:29]
    off = z["offset"]
    Pc, Rc = fk.tool(q, off); Pa, Ra = fk.tool(qa, off)
    ang = np.degrees(np.arccos(np.clip((np.einsum("tij,tij->t", Rc, Ra) - 1) / 2, -1, 1)))
    return 1000 * Pa, 1000 * Pc, ang, seg


def scene_g1(w):
    Pa, Pc, ang, seg = g1_segment()
    gap = np.linalg.norm(Pc - Pa, axis=1)
    n = len(Pa)
    # 왼쪽: 옆에서 본 손끝 길 (앞뒤 x · 높이 z, mm, 첫 명령점 기준)
    o = Pa[0]
    A, C = Pa - o, Pc - o
    allp = np.concatenate([A, C])
    lo, hi = allp[:, [0, 2]].min(0) - 15, allp[:, [0, 2]].max(0) + 15
    span = max(hi - lo)
    PX0, PY0, PS = 60, HDR + 90, 700
    to_px = lambda p: (PX0 + (p[0] - lo[0]) / span * PS, PY0 + PS - (p[2] - lo[1]) / span * PS)
    # 오른쪽: 어긋남 크기 시간 그래프
    GX0, GY0, GW, GH = 900, HDR + 120, 960, 300
    gmax = 60.0
    cap1 = "① 실제 로봇(G1)이 가구 다리를 쥐고 꽂는 동안: 흰 점선 = 보낸 명령, 주황 = 실제로 간 곳"
    cap2 = f"이 구간의 어긋남 중간값 {np.median(gap):.0f} mm, 가장 클 때 {gap.max():.0f} mm. 나사가 물리는 허용 폭(시뮬 임시값 2 mm)보다 훨씬 크다."
    for k in range(n + int(2.5 * FPS)):
        kk = min(k, n - 1)
        img = LS.frame_base(0, cap1, cap2); d = ImageDraw.Draw(img)
        d.rectangle([PX0 - 20, PY0 - 70, PX0 + PS + 20, PY0 + PS + 20], fill=PANEL)
        d.text((PX0, PY0 - 58), "손끝 길 (옆에서 본 모습)", font=F(30), fill=INK)
        sb = 20 / span * PS
        d.line([PX0 + PS - sb - 10, PY0 + PS - 14, PX0 + PS - 10, PY0 + PS - 14], fill=INK2, width=3)
        d.text((PX0 + PS - sb - 10, PY0 + PS - 48), "20 mm", font=F(22, False), fill=INK2)
        pc = [to_px(p) for p in C[:kk + 1]]; pa = [to_px(p) for p in A[:kk + 1]]
        for i in range(0, len(pc) - 1, 2):
            d.line([pc[i], pc[i + 1]], fill=(235, 235, 235), width=3)
        if len(pa) > 1:
            d.line(pa, fill=ORANGE, width=4)
        d.line([pc[-1], pa[-1]], fill=RED, width=3)
        for p, col in ((pc[-1], (255, 255, 255)), (pa[-1], ORANGE)):
            d.ellipse([p[0] - 9, p[1] - 9, p[0] + 9, p[1] + 9], fill=col)
        d.text((PX0, PY0 + PS + 30), "빨간 선 = 지금 이 순간의 어긋남", font=F(24, False), fill=INK2)
        # 그래프
        d.rectangle([GX0 - 30, GY0 - 100, GX0 + GW + 30, GY0 + GH + 70], fill=PANEL)
        d.text((GX0, GY0 - 88), f"어긋남 크기: 지금 {gap[kk]:4.0f} mm  ·  손 방향 {ang[kk]:4.1f}°", font=F(32), fill=INK)
        d.line([GX0, GY0 + GH, GX0 + GW, GY0 + GH], fill=GRAY, width=2); d.line([GX0, GY0, GX0, GY0 + GH], fill=GRAY, width=2)
        for v in (0, 20, 40, 60):
            y = GY0 + GH - v / gmax * GH
            d.text((GX0 - 12, y), f"{v}", font=F(20, False), fill=INK2, anchor="rm")
        y2 = GY0 + GH - 2 / gmax * GH
        d.line([GX0, y2, GX0 + GW, y2], fill=GREEN, width=2)
        d.text((GX0 + GW - 8, y2 - 6), "허용 폭 2 mm", font=F(22, False), fill=GREEN, anchor="rb")
        pts = [(GX0 + i / (n - 1) * GW, GY0 + GH - min(gap[i], gmax) / gmax * GH) for i in range(kk + 1)]
        if len(pts) > 1:
            d.line(pts, fill=ORANGE, width=3)
        d.text((GX0, GY0 + GH + 14), f"0 s", font=F(20, False), fill=INK2)
        d.text((GX0 + GW, GY0 + GH + 14), f"{(n - 1) / 30:.1f} s", font=F(20, False), fill=INK2, anchor="ra")
        d.text((GX0 + GW // 2, GY0 + GH + 14), "mm (세로) · 시간 (가로)", font=F(20, False), fill=INK2, anchor="ma")
        # 아래: 다른 533번 조립까지 합친 숫자
        d.rectangle([GX0 - 30, GY0 + GH + 110, GX0 + GW + 30, GY0 + GH + 420], fill=PANEL)
        rows = [("533번 조립 전체에서", F(28), INK), ("빈 손으로 집을 때  중간값 7 mm", F(30, False), INK2),
                ("다리를 쥐고 꽂을 때  중간값 12 mm · 10번 중 1번은 56 mm 넘음", F(30), ORANGE),
                ("손 방향도 10번 중 1번은 17° 넘게 틀어짐", F(30), ORANGE), ("손이 빠를수록 커지고, 단순한 늦음(0.07 s)이 아님", F(30, False), INK2)]
        y = GY0 + GH + 125
        for s_, f_, c_ in rows:
            d.text((GX0, y), s_, font=f_, fill=c_); y += 56
        w.put(img, "1_g1" if k == n + int(2.5 * FPS) - 1 else None)


# ---------- ② 시뮬에 넣는 방법 ----------
def scene_how(w):
    cap1 = "② 이 어긋남 기록(1,806개)을 시뮬 PiPER 로봇에 그대로 재생한다"
    cap2 = "관절 센서에는 보이고, 로봇에 보낸 명령에는 안 보이는 어긋남 — G1 에서 본 것과 같은 상황. 위아래 성분은 뺐다(누르는 반작용은 시뮬이 이미 만듦)."
    boxes = [("사람 손 움직임", "녹화된 실제 손 궤적", GRAY), ("가이드", "명령을 깔때기 안으로 고침", ORANGE),
             ("로봇에 보낸 명령", "가이드가 보는 값", BLUE), ("관절 서보", "+ G1 어긋남 기록을 몰래 더함", RED), ("실제 다리 끝", "관절 센서로 보임", GREEN)]
    BW, BHt, gap_ = 300, 150, 60
    x0 = (W - (len(boxes) * BW + (len(boxes) - 1) * gap_)) // 2
    y0 = HDR + 220
    for k in range(int(7.0 * FPS)):
        img = LS.frame_base(1, cap1, cap2); d = ImageDraw.Draw(img)
        nshow = min(len(boxes), 1 + k // 12)
        for i in range(nshow):
            t, s_, c_ = boxes[i]
            x = x0 + i * (BW + gap_)
            d.rounded_rectangle([x, y0, x + BW, y0 + BHt], radius=18, fill=PANEL, outline=c_, width=4)
            d.text((x + BW // 2, y0 + 50), t, font=F(32), fill=INK, anchor="mm")
            d.text((x + BW // 2, y0 + 102), s_, font=F(22, False), fill=INK2, anchor="mm")
            if i:
                d.text((x - gap_ // 2, y0 + BHt // 2), "→", font=F(44), fill=INK2, anchor="mm")
        if k > 70:
            xs, xe = x0 + 4 * (BW + gap_) + BW // 2, x0 + 1 * (BW + gap_) + BW // 2
            yb = y0 + BHt + 90
            d.line([xs, y0 + BHt, xs, yb, xe, yb, xe, y0 + BHt + 12], fill=ORANGE, width=4)
            d.polygon([(xe - 12, y0 + BHt + 22), (xe + 12, y0 + BHt + 22), (xe, y0 + BHt + 4)], fill=ORANGE)
            d.text(((xs + xe) // 2, yb + 34), "실제 위치 가이드(우리)는 센서로 잰 실제 위치를 보고 고친다", font=F(30), fill=ORANGE, anchor="mm")
            d.text(((xs + xe) // 2, yb + 84), "명령 가이드(기존)는 명령만 본다 → 몰래 더한 어긋남을 모른다", font=F(28, False), fill=INK2, anchor="mm")
        if k > 130:
            d.text((W // 2, y0 + BHt + 300), "크기를 그대로(1배) 넣으면 시뮬의 명령–실제 차이 중간값이 12 mm — G1 과 같다 (넣지 않으면 1–4 mm)",
                   font=F(30), fill=INK, anchor="mm")
        w.put(img, "2_how" if k == int(7.0 * FPS) - 1 else None)


# ---------- ③ 시뮬 시도 ----------
def run_case(disturb):
    import collect_insert_demos as C
    import eval_insert_funnel as E
    import eval_insert_human as EH
    from casil.teleop_sim import insert_task
    from casil.teleop_sim.human_operator import ReplayOperator
    E._init_worker()
    P = C.pool()
    rng = np.random.default_rng(SEED + 7_000_000)
    _, _, traj, i_stop = P[int(rng.integers(len(P)))]
    e = float(rng.choice([0.0, 2.0, 4.0, 6.0])) / 1000.0
    env, aim_dir, _ = E.insert_env(SEED, 0.155, "manual52")
    sim = E._sim("manual52", None)
    rend = mujoco.Renderer(sim.model, 450, 600)
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    frames, info = [], []
    orig = insert_task.InsertExecutor.step

    def step(self, dpalm):
        out = orig(self, dpalm)
        hole = sim.hole_world(sim.hole_R)
        cam.lookat[:] = hole + np.array([0.0, 0.0, 0.03])
        cam.distance, cam.azimuth, cam.elevation = 0.30, 150.0, -8.0
        with sim.lock:
            rend.update_scene(sim.data, camera=cam); frames.append(rend.render().copy())
            tip, ax, _ = sim.leg_pose()
        f = self.funnel
        inner = getattr(f, "inner", f)
        info.append(dict(lat=1000 * np.hypot(*(tip - hole)[:2]), h=1000 * (tip - hole)[2], tilt=float(np.degrees(np.arccos(np.clip(ax[2], -1, 1)))),
                         hold=int(getattr(inner, "n_infeasible", 0))))
        return out

    insert_task.InsertExecutor.step = step
    try:
        r, _ = insert_task.rollout_insert(sim, SEED, env, aim_xy=(e * np.cos(aim_dir), e * np.sin(aim_dir)),
                                          funnel=EH.filter_kw(C.CONDS["ours"]), servo_comp=E.COMP_WRIST_P,
                                          operator=lambda s, aim3: ReplayOperator(traj, aim3, i_stop=i_stop), disturb=disturb)
    finally:
        insert_task.InsertExecutor.step = orig
    return r, frames, info


def scene_sim(w):
    cases = [("어긋남 없음", "지금까지의 시뮬", None), ("G1 어긋남: 옆 위치만", "크기 1배", dict(scale=1.0, rot=False)),
             ("G1 어긋남: 옆 위치 + 손 방향", "크기 1배", dict(scale=1.0, rot=True))]
    runs = []
    for name, sub, dist in cases:
        r, fr, inf = run_case(dist)
        runs.append((name, sub, bool(r.get("success")), fr, inf)); print("sim", name, r.get("success"), len(fr), r.get("tilt_deg"), flush=True)
    n = max(len(x[3]) for x in runs)
    cap1 = "③ 같은 시작 위치 · 같은 손 움직임 · 셋 다 실제 위치 가이드. 넣은 어긋남만 다르다."
    cap2 = "손 방향 어긋남이 들어가면 다리가 크게 기운다. 기울기 한도(6°)를 지킬 방법이 없어지면 가이드는 그 자리에 멈추고, 그동안 다리는 더 기운다."
    TW, TH = 600, 450
    for k in range(n + int(2.5 * FPS)):
        img = LS.frame_base(2, cap1, cap2); d = ImageDraw.Draw(img)
        for j, (name, sub, ok, fr, inf) in enumerate(runs):
            kk = min(k, len(fr) - 1)
            x = 30 + j * (TW + 30); y = HDR + 120
            col = (GREEN, ORANGE, RED)[j]
            d.rectangle([x, y - 96, x + TW, y], fill=PANEL); d.rectangle([x, y - 6, x + TW, y], fill=col)
            d.text((x + 16, y - 90), name, font=F(30), fill=INK); d.text((x + 16, y - 46), sub, font=F(22, False), fill=INK2)
            img.paste(Image.fromarray(fr[kk]), (x, y))
            s = inf[kk]
            held = kk > 0 and s["hold"] > inf[kk - 1]["hold"]
            d.rectangle([x, y + TH, x + TW, y + TH + 150], fill=(0, 0, 0))
            d.text((x + 16, y + TH + 10), f"다리 끝 옆 오차 {s['lat']:5.1f} mm", font=F(28, False), fill=INK)
            d.text((x + 16, y + TH + 52), f"다리 기울기 {s['tilt']:5.1f}°", font=F(28, False), fill=RED if s["tilt"] > 10 else INK)
            d.text((x + 16, y + TH + 94), f"가이드 멈춤 누적 {s['hold']}번", font=F(28, False), fill=RED if s["hold"] else INK2)
            if held:
                d.rounded_rectangle([x + TW - 250, y + 14, x + TW - 14, y + 66], radius=10, fill=RED)
                d.text((x + TW - 132, y + 40), "가이드 멈춤", font=F(28), fill=(255, 255, 255), anchor="mm")
            d.rounded_rectangle([x + TW - 100, y + TH - 44, x + TW - 8, y + TH - 8], radius=8, fill=(0, 0, 0))
            d.text((x + TW - 16, y + TH - 40), f"{kk / FPS:4.1f} s", font=F(24, False), fill=INK, anchor="ra")
            if k >= len(fr) - 1:
                LS.badge(d, x + 16, y + 16, ok, size=26)
        w.put(img, "3_sim" if k == n + int(2.5 * FPS) - 1 else None)


# ---------- ④ 40번씩 시범 ----------
def pilot_table():
    A, B = json.load(open(PILOT_S)), json.load(open(PILOT_R))
    cnt = lambda L, c, s, f=lambda r: True: sum(bool(r["success"]) for r in L if r["cond"] == c and r["scale"] == s and f(r))
    rot = {s: {c: cnt(A, c, s) for c in COND} for s in (0.0, 0.25, 0.5, 1.0)}
    lat = {0.0: rot[0.0], **{s: {c: cnt(B, c, s, lambda r: not r["rot"]) for c in COND} for s in (0.5, 1.0)}}
    return rot, lat


def scene_pilot(w):
    rot, lat = pilot_table()
    groups = [("옆 위치 + 손 방향 어긋남", rot, [(0.0, "없음"), (0.25, "¼배"), (0.5, "½배"), (1.0, "1배")]),
              ("옆 위치 어긋남만", lat, [(0.0, "없음"), (0.5, "½배"), (1.0, "1배")])]
    cap1 = "④ 어긋남 크기를 바꿔 가며 가이드마다 40번씩 시도: 성공 횟수"
    cap2 = "어긋남이 없으면 실제 위치 가이드가 크게 앞선다. 손 방향 어긋남이 커지면 그 차이가 사라지고, 1배에서는 오히려 가장 낮다."
    PX = [(60, 1050), (1170, 1860)]
    y_base, y_top = H - CAP - 110, HDR + 200
    for k in range(int(9.0 * FPS)):
        a = min(1.0, k / 45)
        img = LS.frame_base(3, cap1, cap2); d = ImageDraw.Draw(img)
        lx = 60
        for c, (nm, col) in COND.items():
            d.rectangle([lx, HDR + 40, lx + 30, HDR + 70], fill=col); d.text((lx + 42, HDR + 36), nm, font=F(28, False), fill=INK); lx += 330
        for (title, tab, cols), (gx0, gx1) in zip(groups, PX):
            d.text((gx0, HDR + 110), title, font=F(32), fill=INK)
            d.line([gx0, y_base, gx1, y_base], fill=GRAY, width=2)
            for v in (0, 20, 40):
                y = y_base - v / 40 * (y_base - y_top)
                d.line([gx0, y, gx1, y], fill=(40, 43, 52), width=1)
                d.text((gx0 - 8, y), f"{v}", font=F(20, False), fill=INK2, anchor="rm")
            gw = (gx1 - gx0) / len(cols)
            for i, (s, lab) in enumerate(cols):
                cx = gx0 + gw * (i + 0.5)
                bw = min(60, gw / 4.2)
                for j, c in enumerate(COND):
                    v = tab[s][c] * a
                    bx = cx + (j - 1) * (bw + 8) - bw / 2
                    yt = y_base - v / 40 * (y_base - y_top)
                    d.rounded_rectangle([bx, yt, bx + bw, y_base], radius=4, fill=COND[c][1])
                    if a >= 1:
                        d.text((bx + bw / 2, yt - 6), f"{tab[s][c]}", font=F(24), fill=INK, anchor="mb")
                d.text((cx, y_base + 14), lab, font=F(28, False), fill=INK2, anchor="ma")
            d.text(((gx0 + gx1) / 2, y_base + 56), "어긋남 크기 (G1 에서 잰 것 대비)", font=F(22, False), fill=(120, 124, 134), anchor="ma")
        w.put(img, "4_pilot" if k == int(9.0 * FPS) - 1 else None)


# ---------- ⑤ 정리 ----------
def scene_summary(w):
    lines = [("정리", F(52), INK), ("", F(16), INK),
             ("1. 실제 로봇은 다리를 쥐고 꽂을 때 명령에서 중간값 12 mm 벗어난다 (G1 조립 533번).", F(36, False), INK),
             ("2. 그만큼 시뮬 로봇에 넣으면, 손 방향 어긋남 때문에 지금의 실제 위치 가이드가 멈추고 다리가 기운다.", F(36, False), INK),
             ("3. 옆 위치 어긋남만이면 여전히 가장 낫지만, 차이는 작다 (40번 중 17 vs 14 vs 8).", F(36, False), INK),
             ("", F(16), INK),
             ("다음: 지킬 방법이 없을 때 멈추지 않고 한도 안으로 되돌아가게 가이드를 고친 뒤 다시 시범 → 본 실험 (데모 → 학습 → 평가)", F(34), ORANGE),
             ("", F(16), INK),
             ("조심: G1 은 인간형 로봇이라 PiPER 와 다르다 (PiPER 손목이 더 단단하면 회전 어긋남은 더 작을 수 있음). 시범은 칸마다 40번.", F(26, False), INK2),
             ("모두 시뮬레이션 · 시험한 가이드는 아직 고치기 전 상태.", F(26, False), (120, 124, 134))]
    img = Image.new("RGB", (W, H), BG); d = ImageDraw.Draw(img)
    y = 200
    for s, f, c in lines:
        d.text((110, y), s, font=f, fill=c); y += f.size + 30
    w.hold(img, 8.0, "5_summary")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--scenes", default="title,g1,how,sim,pilot,summary")
    a = ap.parse_args()
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    w = LS.Writer(a.out)
    for s in a.scenes.split(","):
        globals()[f"scene_{s}"](w); print("scene", s, "frames", w.n, flush=True)
    w.vw.release()
    base = os.path.splitext(a.out)[0]
    for k, v in w.stills.items():
        cv2.imwrite(f"{base}_{k}.png", cv2.cvtColor(v, cv2.COLOR_RGB2BGR))
    print("saved", a.out, f"{w.n / FPS:.1f} s")


if __name__ == "__main__":
    main()
