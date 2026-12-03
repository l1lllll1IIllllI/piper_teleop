"""교시 보조 한 번 (집기 → 옮기기 → 맞추기 · 조이기 → 놓기) 을 영상으로 남긴다.
   화면:  왼쪽 = 장면 (주황 공 = 조작자가 가리키는 곳),  오른쪽 위 = RGB-D 카메라 (초록 = 다리로 맞춘 점, 노란 원 = 로봇이 잡을 자리, 하늘색 십자 = 믿는 소켓),  오른쪽 아래 = 단계와 누가 움직이는지
   실행: record_teach.py --seed n --off x y --out 파일.mp4 [--speed 배속]"""
import os, sys, argparse, json, numpy as np, mujoco, cv2
from PIL import Image, ImageDraw, ImageFont
import piper_scene as P, piper_engage as E, piper_bimanual as B, leg_vision, teach_assist as TA
ap = argparse.ArgumentParser(); ap.add_argument("--seed", type=int, default=1); ap.add_argument("--off", type=float, nargs=2, default=[6, 0]); ap.add_argument("--yaw", type=float, default=0.0); ap.add_argument("--out", required=True); ap.add_argument("--support", action="store_true"); ap.add_argument("--speed", type=float, default=3.0); a = ap.parse_args()
FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"; F = {k: ImageFont.truetype(FONT, k, index=1) for k in (15, 18, 22)}
INK, MUTE, BLUE, ORANGE, GREEN, GRID, BG = (11, 11, 11), (82, 81, 78), (42, 120, 214), (235, 104, 52), (0, 131, 0), (225, 224, 220), (252, 252, 251)
STEPS = [("reach", "다리 쪽으로 손 뻗기", "조작자"), ("pick", "집기: 카메라로 잰 자리로 보정해 쥠", "로봇"), ("carry", "소켓 쪽으로 옮기기", "조작자"), ("approach", "소켓 위로 옮겨 멈춤", "로봇"), ("insert", "맞추기 · 세우기 · 조이기", "로봇"), ("release", "놓고 물러나기", "로봇")]
RUN_KO = dict(support="왼손이 상판 ↔ 다리 윗부분을 오가며 받침", prep="준비", align="소켓 위에서 맞추기", land="내려놓기", sink="옆 힘을 따라 가라앉히기", settle="세우기", screw="조이기", seek="거꾸로 돌려 나사 시작점 찾기", search="입구 찾기 (나선)", unjam="걸림 풀기", regrasp="감싼 채 손 되돌리기", done="완료", fail="실패")
B.set_left("collar"); rng = np.random.default_rng(a.seed); leg = (float(rng.uniform(0.24, 0.28)), float(rng.uniform(-0.54, -0.47))); sc = TA.PickScene(offset=(a.off[0] / 1000, a.off[1] / 1000), leg_xy=leg, leg_yaw=a.yaw); r = sc.r; m, d = r.m, r.d; eye = leg_vision.LegEye(r)
ren = mujoco.Renderer(m, 720, 960); cam = mujoco.MjvCamera(); cam.lookat[:] = [0.23, -0.43, 0.13]; cam.distance, cam.azimuth, cam.elevation = 0.92, 150.0, -20.0
t_start = d.time; cur = dict(step="reach", sub="", t=0.0, op=None, grasp=None, e=None); frames = [0]; keys = []; spans = []
def text(img, items):
    im = Image.fromarray(img); dr = ImageDraw.Draw(im)
    for (x, y), s_, size, col in items: dr.text((x, y), s_, font=F[size], fill=col)
    return np.asarray(im).copy()
def panel(final=None):
    W_, H_ = 480, 360; im = np.full((H_, W_, 3), BG, np.uint8); it = [((12, 8), "단계  (주황 = 조작자가 움직임, 파랑 = 로봇이 넘겨받음)", 15, INK)]; idx = [s[0] for s in STEPS].index(cur["step"]) if cur["step"] in [s[0] for s in STEPS] else len(STEPS)
    for i, (key, name, who) in enumerate(STEPS):
        y = 40 + 44 * i; col = ORANGE if who == "조작자" else BLUE; now = i == idx and final is None; done = i < idx or final == "done"
        cv2.rectangle(im, (12, y + 2), (20, y + 30), col if (now or done) else GRID, -1)
        it.append(((30, y + 2), "%s  %s" % ("✓" if done else "▶" if now else " ", name), 18, INK if (now or done) else MUTE)); it.append(((400, y + 4), who, 15, col if (now or done) else MUTE))
        if now and key == "insert" and cur["sub"]: it.append(((54, y + 24), "· " + RUN_KO.get(cur["sub"], cur["sub"]), 15, BLUE))
    if final: it.append(((12, 318), "끝: " + ("나사 1줄 물림, 다리 서 있음" if final == "done" else "실패"), 18, GREEN if final == "done" else ORANGE))
    return text(im, it)
def frame(final=None):
    e = cur["e"]; ren.update_scene(d, camera=cam); scn = ren.scene
    if cur["op"] is not None and cur["step"] in ("reach", "carry") and scn.ngeom < scn.maxgeom:
        mujoco.mjv_initGeom(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE, np.array([0.009, 0, 0]), np.asarray(cur["op"], float), np.eye(3).flatten(), np.array([0.92, 0.41, 0.2, 0.9], np.float32)); scn.ngeom += 1
    main = ren.render().copy(); ov = eye.overlay() if eye.last is not None else cv2.cvtColor(eye.frame()[0], cv2.COLOR_RGB2BGR); _, _, cp, cR = eye.frame()
    if cur["grasp"] is not None and cur["step"] in ("reach", "pick"): u, v = eye.project(cur["grasp"], cp, cR)[0]; cv2.circle(ov, (int(u), int(v)), 13, (0, 220, 255), 2, cv2.LINE_AA)
    if cur["step"] in ("carry", "approach"): u, v = eye.project(sc.S_bel0[:3, 3], cp, cR)[0]; cv2.drawMarker(ov, (int(u), int(v)), (255, 200, 0), cv2.MARKER_CROSS, 26, 2, cv2.LINE_AA)
    side = cv2.cvtColor(cv2.resize(ov, (480, 360), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2RGB); cv2.rectangle(main, (0, 0), (960, 74), BG, -1); cv2.rectangle(side, (0, 0), (480, 30), BG, -1)
    step = next((s for s in STEPS if s[0] == cur["step"]), None); who = step[2] if step else "로봇"; depth = (B.SEAT_H - e["h"]) / P.LEAD if e else 0.0
    main = text(main, [((16, 6), "교시 보조: 조작자는 큰 움직임만, 집기 · 맞추기 · 조이기는 로봇이 넘겨받음", 22, INK), ((16, 40), "%5.1f s   %s" % (cur["t"], (step[1] if step else "완료") if final is None else ("완료" if final == "done" else "실패")), 22, GREEN if final == "done" else (ORANGE if who == "조작자" else BLUE)),
                       ((640, 44), "깊이 %.2f 줄   기울기 %.1f°" % (max(depth, 0.0) if cur["step"] in ("insert", "release", "done") and e["tilt"] < 30 else 0.0, e["tilt"] if e else 0.0), 18, MUTE), ((800, 8), "%g배속 · 시뮬레이션" % a.speed, 15, MUTE)])
    side = text(side, [((10, 4), "RGB-D 카메라  (노란 원 = 잡을 자리,  십자 = 믿는 소켓)", 15, INK)])
    return np.hstack([main, np.vstack([side, panel(final)])])
vw = cv2.VideoWriter(a.out, cv2.VideoWriter_fourcc(*"mp4v"), 20.0 * a.speed, (1440, 720))
def hook(r_, sk, e):
    if e is None: return
    if e.get("teach"): cur.update(step=e["state"], sub="", op=e["op"], grasp=e["grasp"])
    else: cur.update(step="insert", sub=e["state"], op=None, grasp=None)
    cur["e"] = e; cur["t"] = d.time - t_start
    if int(round(d.time * 100)) % 5: return
    f = frame(); vw.write(cv2.cvtColor(f, cv2.COLOR_RGB2BGR)); frames[0] += 1
    if frames[0] % 60 == 1: keys.append((cur["t"], cur["step"], f))
res, rec, log = TA.teach(sc, eye, rng, on_cycle=hook, support=a.support); cur["step"] = res["state"]; cur["e"]["h"] = sc.truth()["h"]; cur["e"]["tilt"] = sc.truth()["tilt"]; f = frame(final=res["state"])
for i in range(int(2.5 * 20 * a.speed)): vw.write(cv2.cvtColor(f, cv2.COLOR_RGB2BGR))
vw.release(); cv2.imwrite(a.out.replace(".mp4", "_last.jpg"), cv2.cvtColor(f, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 92]); eye.close()
seen = {}
for t_, st, fr in keys: seen.setdefault(st, (t_, fr))
for st, (t_, fr) in seen.items(): cv2.imwrite(a.out.replace(".mp4", "_%s.jpg" % st), cv2.cvtColor(fr, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 90])
res["frames"] = frames[0]; json.dump(res, open(a.out.replace(".mp4", ".json"), "w"), indent=1, default=float); print("RESULT", {k: (round(v, 2) if isinstance(v, float) else v) for k, v in res.items()})
