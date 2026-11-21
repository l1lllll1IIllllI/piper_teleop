"""'로봇 팔은 이렇게 배운다' 영상 (exp007 B축 시범, 2026-11-18). 시뮬 전용 — 로봇에 연결하지 않음.

장면 ① IKEA-ASM 실제 영상에서 사람 손목 움직임 뽑기 → ② 그 손 궤적으로 로봇을 조종해 데모 만들기 (가이드 없음 vs 실제 위치 가이드)
→ ③ 600번 시도로 데모 모으기 → ④ 신경망 학습 (손실 곡선 + 단계별 혼자 성공 횟수) → ⑤ 학습 단계별로 로봇 혼자 꽂기 → 요약.

    CASIL_PIPER_TELEOP=~/piper_teleop MUJOCO_GL=egl ~/casil_env/bin/python render_learning_story.py \
        --out ~/piper_teleop/reports/deck_media/learning_story.webm
필요: runs/exp007_insert_ours_all_video_{st0,st20,st70,st110,ep150} (train_insert_policy.py --save_steps/--save_epochs --tag _video),
      results/exp007/insert_policy_learning_curve_v1.json (eval_insert_policy.py 로 단계별 평가).
"""
import argparse
import glob
import json
import os
import sys

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, ROOT); sys.path.insert(0, HERE)

W, H, FPS = 1920, 1080, 30
HDR, CAP = 96, 132                       # 위 진행 막대, 아래 설명 띠
BODY = H - HDR - CAP
BG, PANEL, INK, INK2 = (17, 19, 25), (28, 31, 39), (240, 240, 240), (170, 174, 184)
ORANGE, GRAY, GREEN, RED, BLUE = (235, 104, 52), (138, 144, 156), (60, 170, 100), (205, 60, 60), (42, 120, 214)
FB = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
FR = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
_F = {}


def F(size, bold=True):
    k = (size, bold)
    if k not in _F:
        _F[k] = ImageFont.truetype(FB if bold else FR, size)
    return _F[k]


STAGES = ["① 사람 손 영상", "② 가이드로 로봇 데모", "③ 데모 모으기", "④ 신경망 학습", "⑤ 로봇 혼자 꽂기"]

# 데이터 위치
IKEA_VID = os.path.expanduser("~/casil/datasets/public/ikea_asm/ANU_ikea_dataset_video/Lack_Side_Table/0041_white_floor_09_04_2019_08_28_12_48/dev3/images/scan_video.avi")
IKEA_KP = os.path.expanduser("~/casil/datasets/public/ikea_asm/pose_annotations/Lack_Side_Table/0041_white_floor_09_04_2019_08_28_12_48/dev3/predictions/pose2d/keypoint_rcnn/scan_video_{:012d}_keypoints.json")
TRAJ = os.path.join(ROOT, "results/exp007/human_reaches_ikea_asm_v1.npz")
DEMOS = os.path.expanduser("~/casil/datasets/derived/insert_demos_v1/ours")
CURVE = os.path.join(ROOT, "results/exp007/insert_policy_learning_curve_v1.json")
TLOG = os.path.join(ROOT, "runs/exp007_insert_ours_all_video/train_log.json")
TI, DEMO_SEED, AIM_MM = 295, 800301, 4.0          # IKEA 궤적 번호 · 데모 장면 시작 위치 · 조준 오차
F0_TRAJ = 552                                      # 궤적 0번 샘플 = 영상 552번 프레임 (pick up 끝 559 − 0.3 s)
VAL_SEED = 810004                                  # 장면 ⑤ 시작 위치 (학습에 안 쓴 위치)
CKPTS = [("st0", "학습 전", 0), ("st20", "20단계", 20), ("st70", "70단계", 70), ("st110", "110단계", 110), ("ep150", "다 배운 뒤", 26700)]


# ---------- 공통 틀 ----------
def frame_base(stage, cap1, cap2=""):
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img)
    d.rectangle([0, 0, W, HDR], fill=(12, 13, 17))
    x = 36
    for i, s in enumerate(STAGES):
        on = i == stage
        tw = d.textlength(s, font=F(26))
        d.rounded_rectangle([x, 26, x + tw + 36, 72], radius=23, fill=ORANGE if on else (34, 37, 46))
        d.text((x + 18, 31), s, font=F(26), fill=(255, 255, 255) if on else (120, 124, 134))
        x += tw + 36 + 14
        if i < len(STAGES) - 1:
            d.text((x - 4, 30), "→", font=F(26), fill=(90, 94, 104)); x += 30
    d.rectangle([0, H - CAP, W, H], fill=(12, 13, 17))
    d.text((40, H - CAP + 20), cap1, font=F(34), fill=INK)
    if cap2:
        d.text((40, H - CAP + 72), cap2, font=F(26, False), fill=INK2)
    return img


def badge(d, x, y, ok, size=30):
    txt, bg = ("성공: 나사 맞물림", GREEN) if ok else ("실패", RED)
    tw = d.textlength(txt, font=F(size))
    d.rounded_rectangle([x, y, x + tw + 32, y + size + 22], radius=12, fill=bg)
    d.text((x + 16, y + 6), txt, font=F(size), fill=(255, 255, 255))


class Writer:
    def __init__(self, path):
        self.vw = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"VP90"), FPS, (W, H)); self.n = 0; self.stills = {}

    def put(self, img, still=None):
        a = np.asarray(img)
        self.vw.write(cv2.cvtColor(a, cv2.COLOR_RGB2BGR)); self.n += 1
        if still:
            self.stills[still] = a

    def hold(self, img, sec, still=None):
        for _ in range(int(sec * FPS)):
            self.put(img)
        if still:
            self.stills[still] = np.asarray(img)


# ---------- 제목 ----------
def scene_title(w):
    for k in range(int(4.0 * FPS)):
        img = Image.new("RGB", (W, H), BG); d = ImageDraw.Draw(img)
        a = min(1.0, k / 15)
        c = tuple(int(BG[i] + a * (INK[i] - BG[i])) for i in range(3))
        d.text((W // 2, 360), "로봇 팔은 이렇게 배운다", font=F(84), fill=c, anchor="mm")
        d.text((W // 2, 470), "사람 손 영상  →  가이드로 로봇 데모  →  데모 모으기  →  학습  →  혼자 꽂기", font=F(38, False), fill=c, anchor="mm")
        d.text((W // 2, 600), "가구 다리를 상판 구멍에 꽂는 일 · MuJoCo 시뮬레이션 · 로봇 2대 중 오른팔만 사용", font=F(30, False), fill=tuple(int(x * a) for x in INK2), anchor="mm")
        d.text((W // 2, 650), "가이드 = 구멍 위에 보이지 않는 깔때기를 세워, 다리 끝이 그 밖으로 못 나가게 붙잡는 장치", font=F(30, False), fill=tuple(int(x * a) for x in INK2), anchor="mm")
        w.put(img, "0_title" if k == int(4.0 * FPS) - 1 else None)


# ---------- ① 사람 손 영상 ----------
def wrist_px():
    out = {}
    for f in range(530, 660):
        p = IKEA_KP.format(f)
        if not os.path.exists(p):
            continue
        pp = json.load(open(p)).get("people") or []
        if pp:
            k = np.array(pp[0]["pose_keypoints_2d"], float).reshape(-1, 3)[10]   # COCO 10 = 오른 손목
            if k[2] >= 2.0:
                out[f] = k[:2]
    fs = np.array(sorted(out)); P = np.array([out[f] for f in fs])
    allf = np.arange(530, 660)
    xy = np.stack([np.interp(allf, fs, P[:, j]) for j in range(2)], 1)
    from scipy.signal import medfilt, savgol_filter
    xy = np.stack([savgol_filter(medfilt(xy[:, j], 5), 9, 2) for j in range(2)], 1)
    return {int(f): xy[i] for i, f in enumerate(allf)}


def scene_human(w):
    z = np.load(TRAJ, allow_pickle=True)
    T = z["trajs"][TI] * 1000.0; M = json.loads(str(z["meta"]))[TI]
    wr = wrist_px()
    cap = cv2.VideoCapture(IKEA_VID)
    fa, fb = 540, 652
    cap.set(cv2.CAP_PROP_POS_FRAMES, fa)
    src = {}
    for f in range(fa, fb):
        ok, fr = cap.read()
        if not ok:
            break
        src[f] = cv2.cvtColor(fr, cv2.COLOR_BGR2RGB)
    cap.release()
    # 사람 주변 4:3 영역 자르기
    P = np.array([wr[f] for f in range(fa, fb) if f in wr])
    cx, cy = P[:, 0].mean(), P[:, 1].mean()
    cw, ch = 760, 570
    x0 = int(np.clip(cx - cw / 2, 0, 1920 - cw)); y0 = int(np.clip(cy - ch / 2 - 40, 0, 1080 - ch))
    VW, VH = 1080, 810
    sc = VW / cw
    # 오른쪽: 뽑은 궤적 (옆 x, 높이 z), 끝점 = 구멍에 맞춘 곳
    PX0, PY0, PW, PH = 1180, HDR + 70, 700, 600
    lo, hi = T[:, [0, 2]].min(0) - 40, T[:, [0, 2]].max(0) + 40
    span = max(hi - lo); mid = (hi + lo) / 2; lo, hi = mid - span / 2, mid + span / 2

    def to_px(p):
        return (PX0 + 60 + (p[0] - lo[0]) / (hi[0] - lo[0]) * (PW - 90), PY0 + PH - 50 - (p[1] - lo[1]) / (hi[1] - lo[1]) * (PH - 90))

    speed = 0.6
    n_out = int((fb - fa) / 25.0 / speed * FPS)
    cap1 = "사람이 가구 다리를 집어 상판 구멍에 맞추는 영상에서, 손목이 움직인 길을 뽑는다."
    cap2 = "IKEA-ASM 공개 데이터셋 (카메라 영상 + 프레임마다 사람 관절 위치). 이런 손 궤적 475개를 뽑았다. 0.6배 느리게 재생."
    for k in range(n_out + int(1.5 * FPS)):
        kk = min(k, n_out - 1)
        t = fa / 25.0 + kk / FPS * speed
        f = min(int(t * 25), fb - 1)
        img = frame_base(0, cap1, cap2); d = ImageDraw.Draw(img)
        crop = src[f][y0:y0 + ch, x0:x0 + cw]
        im = Image.fromarray(cv2.resize(crop, (VW, VH), interpolation=cv2.INTER_AREA))
        dd = ImageDraw.Draw(im)
        trail = [((wr[g][0] - x0) * sc, (wr[g][1] - y0) * sc) for g in range(max(fa, f - 40), f + 1) if g in wr]
        for i in range(1, len(trail)):
            dd.line([trail[i - 1], trail[i]], fill=ORANGE, width=6)
        if f in wr:
            px, py = (wr[f][0] - x0) * sc, (wr[f][1] - y0) * sc
            dd.ellipse([px - 14, py - 14, px + 14, py + 14], outline=(255, 255, 255), width=4)
        img.paste(im, (40, HDR + 20))
        lab = f"IKEA-ASM 영상 · {f / 25.0:5.2f} s"
        d.rounded_rectangle([56, HDR + 36, 56 + d.textlength(lab, font=F(26)) + 32, HDR + 84], radius=10, fill=(0, 0, 0))
        d.text((72, HDR + 41), lab, font=F(26), fill=INK)
        lab = "주황 선 = 오른 손목이 지나간 길 (관절 인식 결과)"
        d.rounded_rectangle([56, HDR + 20 + VH - 62, 56 + d.textlength(lab, font=F(24)) + 32, HDR + 20 + VH - 16], radius=10, fill=(0, 0, 0))
        d.text((72, HDR + 20 + VH - 58), lab, font=F(24), fill=(255, 255, 255))
        # 오른쪽 그래프
        d.rounded_rectangle([PX0, PY0 - 50, PX0 + PW, PY0 + PH], radius=14, fill=PANEL)
        d.text((PX0 + 24, PY0 - 38), "뽑은 손 궤적 (mm)", font=F(30), fill=INK)
        d.line([PX0 + 60, PY0 + PH - 50, PX0 + PW - 30, PY0 + PH - 50], fill=(80, 84, 94), width=2)
        d.line([PX0 + 60, PY0 + 20, PX0 + 60, PY0 + PH - 50], fill=(80, 84, 94), width=2)
        d.text((PX0 + PW - 30, PY0 + PH - 40), "옆 →", font=F(22, False), fill=INK2, anchor="ra")
        d.text((PX0 + 70, PY0 + 22), "↑ 위", font=F(22, False), fill=INK2)
        ex, ey = to_px((0, 0))
        d.ellipse([ex - 12, ey - 12, ex + 12, ey + 12], outline=(255, 255, 255), width=3)
        d.text((ex + 18, ey + 4), "구멍에 맞춘 곳", font=F(22, False), fill=INK2)
        i_now = int(np.clip((t - F0_TRAJ / 25.0) * 30, -1, len(T) - 1))
        if i_now >= 1:
            pts = [to_px((T[i, 0], T[i, 2])) for i in range(i_now + 1)]
            d.line(pts, fill=ORANGE, width=5, joint="curve")
            d.ellipse([pts[-1][0] - 9, pts[-1][1] - 9, pts[-1][0] + 9, pts[-1][1] + 9], fill=(255, 255, 255))
        d.text((PX0 + 24, PY0 + PH + 20), f"움직인 거리 {M['disp_mm']:.0f} mm · {M['dur_s']:.1f} 초", font=F(26, False), fill=INK2)
        d.text((PX0 + 24, PY0 + PH + 58), "화면 평면 안 움직임만 (카메라 쪽 방향은 없음)", font=F(22, False), fill=(120, 124, 134))
        w.put(img, "1_human" if k == n_out + int(1.5 * FPS) - 1 else None)


# ---------- ② 그 손 궤적으로 로봇 데모 ----------
def scene_demo(w):
    import render_insert_video as RV
    runs = []
    for cond, name, col in (("none", "가이드 없음", GRAY), ("bloom_funnel_g20_meas+gov15", "실제 위치 가이드 (우리)", ORANGE)):
        r, fc, fo, tips = RV.run(cond, DEMO_SEED, TI, AIM_MM, True, TRAJ)
        runs.append((name, col, bool(r.get("success")), fc, fo, tips)); print("demo", cond, r.get("success"), len(fc), flush=True)
    n = max(len(x[3]) for x in runs)
    cap1 = "② 방금 뽑은 손 궤적으로 로봇 팔을 조종한다. 똑같은 손 움직임, 가이드만 다르다."
    cap2 = "가이드가 없으면 다리가 구멍을 빗나간다. 실제 위치 가이드는 다리 끝을 깔때기 안에 붙잡아 구멍으로 이끈다. 성공한 시도가 학습용 데모가 된다."
    TW, TH = 900, 675
    for k in range(n + int(2.0 * FPS)):
        img = frame_base(1, cap1, cap2); d = ImageDraw.Draw(img)
        for j, (name, col, ok, fc, fo, tips) in enumerate(runs):
            kk = min(k, len(fc) - 1)
            x = 40 + j * (TW + 40); y = HDR + 70
            d.rectangle([x, y - 58, x + TW, y], fill=PANEL); d.rectangle([x, y - 6, x + TW, y], fill=col)
            d.text((x + 18, y - 52), name, font=F(32), fill=INK)
            img.paste(Image.fromarray(cv2.resize(fc[kk], (TW, TH), interpolation=cv2.INTER_LINEAR)), (x, y))
            ov = cv2.resize(fo[kk], (288, 216), interpolation=cv2.INTER_AREA)
            img.paste(Image.fromarray(ov), (x + TW - 288 - 12, y + 12)); d.rectangle([x + TW - 300, y + 12, x + TW - 12, y + 228], outline=(255, 255, 255), width=2)
            tp = tips[kk]
            d.rectangle([x, y + TH - 46, x + TW, y + TH], fill=(0, 0, 0))
            d.text((x + 16, y + TH - 42), f"다리 끝 옆 오차 {np.hypot(tp[0], tp[1]):5.1f} mm  ·  구멍 위 높이 {tp[2]:6.1f} mm  ·  {kk / FPS:4.1f} s",
                   font=F(26, False), fill=INK)
            if k >= len(fc) - 1:
                badge(d, x + 16, y + 16, ok)
        w.put(img, "2_demo" if k == n + int(2.0 * FPS) - 1 else None)


# ---------- ③ 데모 모으기 ----------
def scene_collect(w):
    files = sorted(glob.glob(os.path.join(DEMOS, "s*.npz")))
    eps = []
    for f in files:
        z = np.load(f)
        P = z["obs"][:, 6:9] * 1000.0
        eps.append((int(os.path.basename(f)[1:-4]), bool(z["success"]), np.hypot(P[:, 0], P[:, 1]), P[:, 2]))
    PX, PY, PW, PH = 80, HDR + 90, 1100, 760
    xmax, ymin, ymax = 20.0, -6.0, 40.0
    to = lambda lat, h: (PX + 70 + np.clip(lat, 0, xmax + 1) / xmax * (PW - 100), PY + PH - 60 - (np.clip(h, ymin, ymax) - ymin) / (ymax - ymin) * (PH - 100))
    acc = np.zeros((H, W, 3), np.float32); cov = np.zeros((H, W), np.float32)
    per = 4
    n_ok = n_tr = 0
    cap1 = "③ 이렇게 600번 시도해서, 성공한 시도만 학습 데이터로 모은다."
    cap2 = "주황 선 = 성공한 데모에서 다리 끝이 구멍 앞 40 mm를 지나간 길. 깔때기 벽을 타고 한 줄로 모인다. 그래서 따라 배우기 쉽다."
    steps = int(np.ceil(len(eps) / per))
    for k in range(steps + int(2.5 * FPS)):
        for s, ok, lat, h in eps[k * per:(k + 1) * per]:
            if not ok:
                continue
            n_ok += 1; n_tr += s < 800540
            m = h <= 40
            if m.sum() < 2:
                continue
            L = Image.new("L", (W, H), 0); dl = ImageDraw.Draw(L)
            dl.line([to(a, b) for a, b in zip(lat[m], h[m])], fill=255, width=2)
            mk = np.asarray(L, np.float32) / 255.0 * 0.18
            mk[:, int(to(xmax, 0)[0]) + 1:] = 0
            acc = acc * (1 - mk[..., None]) + np.array(ORANGE, np.float32) * mk[..., None]; cov = cov + mk - cov * mk
        n_try = min((k + 1) * per, len(eps))
        img = frame_base(2, cap1, cap2); d = ImageDraw.Draw(img)
        d.rounded_rectangle([PX, PY - 60, PX + PW, PY + PH], radius=14, fill=PANEL)
        d.text((PX + 24, PY - 48), "성공한 데모의 다리 끝 경로 (구멍 앞 40 mm)", font=F(30), fill=INK)
        # 상판 · 깔때기 벽
        x0, y0 = to(0, 0); x1, _ = to(xmax, 0); _, yb = to(0, ymin)
        d.rectangle([x0, y0, x1, yb], fill=(110, 92, 70))
        a = np.linspace(0, 40, 120); wl = np.where(a <= 25, 1 + 0.5 * a, 13.5 + 3 * (a - 25))
        d.line([to(p, q) for p, q in zip(wl, a) if p <= xmax], fill=(220, 220, 220), width=3)
        tx, ty = to(14, 33); d.text((tx, ty), "가이드 깔때기 벽", font=F(22, False), fill=(220, 220, 220))
        d.line([to(0, ymin), to(0, ymax)], fill=(90, 94, 104), width=2)
        for v in (0, 10, 20):
            px, py = to(v, ymin); d.text((px, py + 8), f"{v}", font=F(20, False), fill=INK2, anchor="ma")
        for v in (0, 20, 40):
            px, py = to(0, v); d.text((px - 12, py), f"{v}", font=F(20, False), fill=INK2, anchor="rm")
        px, py = to(xmax / 2, ymin); d.text((px, py + 34), "구멍 중심에서 옆 거리 (mm)", font=F(22, False), fill=INK2, anchor="ma")
        px, py = to(0, ymax); d.text((px + 10, py - 4), "구멍 위 높이 (mm)", font=F(22, False), fill=INK2)
        tx, ty = to(10, -3); d.text((tx, ty), "상판", font=F(22), fill=(240, 225, 205), anchor="mm")
        base = np.asarray(img, np.float32)
        out = base * (1 - cov[..., None]) + acc
        img = Image.fromarray(np.clip(out, 0, 255).astype(np.uint8)); d = ImageDraw.Draw(img)
        # 오른쪽 숫자
        RX = PX + PW + 70
        d.text((RX, HDR + 90), "시도", font=F(30, False), fill=INK2)
        d.text((RX, HDR + 130), f"{n_try} / 600", font=F(72), fill=INK)
        d.text((RX, HDR + 260), "성공 = 데모", font=F(30, False), fill=INK2)
        d.text((RX, HDR + 300), f"{n_ok}", font=F(72), fill=ORANGE)
        bw = 560
        d.rounded_rectangle([RX, HDR + 410, RX + bw, HDR + 440], radius=15, fill=(40, 43, 52))
        if n_try:
            d.rounded_rectangle([RX, HDR + 410, RX + max(30, bw * n_ok / 600), HDR + 440], radius=15, fill=ORANGE)
        if k >= steps:
            d.text((RX, HDR + 480), f"성공률 {100 * n_ok / 600:.0f} %", font=F(34), fill=INK)
            d.text((RX, HDR + 540), f"학습에 {n_tr}개", font=F(30, False), fill=INK)
            d.text((RX, HDR + 584), f"학습 확인용으로 {n_ok - n_tr}개", font=F(30, False), fill=INK)
            d.text((RX, HDR + 650), "같은 600번을 가이드 없이 하면", font=F(26, False), fill=INK2)
            d.text((RX, HDR + 690), "성공 78개 (13 %)", font=F(26, False), fill=INK2)
        w.put(img, "3_collect" if k == steps + int(2.5 * FPS) - 1 else None)


# ---------- ④ 학습 ----------
def scene_train(w):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    font_manager.fontManager.addfont(FR); font_manager.fontManager.addfont(FB)
    plt.rcParams["font.family"] = "Noto Sans CJK JP"
    L = json.load(open(TLOG)); sl = np.array(L["step_loss"]); nb = L["batches_per_epoch"]
    C = json.load(open(CURVE)); succ = {r["policy"].replace("ours_all_video_", ""): r["success"] for r in C["rows"]}
    xs_c = [("st0", 0), ("st10", 10), ("st20", 20), ("st40", 40), ("st70", 70), ("st110", 110), ("ep1", nb), ("ep3", 3 * nb), ("ep10", 10 * nb), ("ep30", 30 * nb), ("ep150", 150 * nb)]
    sm = np.convolve(sl, np.ones(9) / 9, mode="valid"); xs = np.arange(len(sm)) + 5
    dpi = 100
    fig = plt.figure(figsize=(W / dpi, BODY / dpi), dpi=dpi, facecolor=np.array(BG) / 255)
    tc = np.array(INK) / 255; tc2 = np.array(INK2) / 255
    ax1 = fig.add_axes([0.07, 0.60, 0.62, 0.32]); ax2 = fig.add_axes([0.07, 0.13, 0.62, 0.36], sharex=ax1)
    for ax in (ax1, ax2):
        ax.set_facecolor(np.array(PANEL) / 255); ax.set_xscale("symlog", linthresh=10)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
        for s in ("left", "bottom"):
            ax.spines[s].set_color(tc2)
        ax.tick_params(colors=tc2, labelsize=15); ax.grid(color=(1, 1, 1, 0.08))
    ax1.tick_params(labelbottom=False)
    ax1.plot(xs, sm, color=np.array(ORANGE) / 255, lw=2)
    ax1.set_ylabel("틀린 정도 (손실)", color=tc, fontsize=18); ax1.set_ylim(0, max(sm[:30].max() * 1.05, 0.5))
    ax1.set_title("데모와 비교해 로봇 행동이 얼마나 틀렸나 (낮을수록 데모를 잘 따라함)", color=tc, fontsize=19, loc="left")
    cx = [x for _, x in xs_c]; cy = [succ[n] for n, _ in xs_c]
    ax2.plot(cx, cy, color=np.array(ORANGE) / 255, lw=2.5, marker="o", ms=10, mec=np.array(BG) / 255, mew=2)
    for x_, y_ in zip(cx, cy):
        ax2.annotate(f"{y_}", (x_, y_), xytext=(0, 12), textcoords="offset points", ha="center", color=tc, fontsize=15, fontweight="bold")
    ax2.set_ylim(0, 70); ax2.set_ylabel("혼자 성공 (60곳 중)", color=tc, fontsize=18)
    ax2.set_title("중간에 멈추고 시험: 처음 보는 시작 위치 60곳에서 로봇 혼자 꽂기 (가이드 끔)", color=tc, fontsize=19, loc="left")
    ax2.set_xlabel("학습 단계 (1단계 = 데모 조각 256개를 보고 신경망을 한 번 고침)", color=tc, fontsize=17)
    ax2.set_xticks([0, 10, 100, nb, 1000, 10 * nb, 150 * nb]); ax2.set_xticklabels(["0", "10", "100", f"{nb}\n(데모 한 바퀴)", "1000", f"{10 * nb}\n(10바퀴)", f"{150 * nb}\n(150바퀴)"])
    ax2.set_xlim(0, 150 * nb * 1.05)
    for ax in (ax1, ax2):
        ax.axvline(nb, color=(1, 1, 1, 0.25), ls="--", lw=1)
    fig.text(0.73, 0.88, "학습이란?", color=tc, fontsize=26, fontweight="bold")
    note = ["로봇이 보는 것 (최근 4장면):", "  관절 각도, 다리 끝↔구멍 거리, 기울기", "",
            "로봇이 낼 것:", "  앞으로 16장면 동안의 관절 움직임", "",
            "신경망(작은 MLP)이 데모 속 사람의 행동을", "흉내 내도록, 틀린 만큼 조금씩 고친다.", "",
            f"데모 {L['n_demo_train']}개 → 조각 {L['n_train']:,}개", f"데모 한 바퀴 = {nb}단계, 모두 150바퀴", "GPU 1장으로 약 50초"]
    for i, s in enumerate(note):
        fig.text(0.73, 0.80 - i * 0.052, s, color=tc if not s.startswith("  ") else tc2, fontsize=18)
    fig.canvas.draw()
    full = np.asarray(fig.canvas.buffer_rgba())[..., :3].copy()
    # 커서가 지나간 부분만 보이게
    x_left = ax1.get_window_extent().x0; x_right = ax1.get_window_extent().x1
    hgt = full.shape[0]
    axes_px = [(int(ax.get_window_extent().x0), int(hgt - ax.get_window_extent().y1), int(ax.get_window_extent().x1) + 40, int(hgt - ax.get_window_extent().y0)) for ax in (ax1, ax2)]
    plt.close(fig)
    panel = np.array(PANEL, np.uint8)
    cap1 = "④ 모은 데모로 신경망을 학습한다. 처음엔 엉뚱하게 움직이다가, 데모를 볼수록 사람처럼 꽂는다."
    cap2 = "위: 데모와 비교한 틀린 정도. 아래: 중간중간 멈춰서 로봇 혼자 시켜 본 성공 횟수. 학습 전 3곳 → 70단계 32곳 → 110단계 55곳 → 다 배운 뒤 60곳."
    n = int(7.0 * FPS)
    for k in range(n + int(2.5 * FPS)):
        u = min(1.0, k / n)
        # 화면 x 를 선형으로 쓸어감 (가로축이 로그 눈금이라 앞쪽 단계가 넓게 보임)
        px = x_left + u * (x_right - x_left)
        fr = full.copy()
        for (a0, b0, a1, b1) in axes_px:
            c0 = int(px) + 1
            if c0 < a1:
                fr[b0 + 1:b1 - 1, max(c0, a0 + 1):min(a1 - 40, W)] = panel
        img = frame_base(3, cap1, cap2)
        img.paste(Image.fromarray(fr), (0, HDR))
        d = ImageDraw.Draw(img)
        if u < 1:
            d.line([px, HDR + 20, px, HDR + BODY - 40], fill=(255, 255, 255), width=2)
        w.put(img, "4_train" if k == n + int(2.5 * FPS) - 1 else None)


# ---------- ⑤ 단계별로 혼자 꽂기 ----------
def scene_rollouts(w):
    import eval_insert_funnel as E
    import render_policy_video as RP
    import torch
    torch.set_num_threads(4)
    E._init_worker()
    C = json.load(open(CURVE)); succ = {r["policy"].replace("ours_all_video_", ""): r["success"] for r in C["rows"]}
    runs = []
    for tag, name, step in CKPTS:
        fr, info, ok, t_eng = RP.run(f"ours_all_video_{tag}", "off", VAL_SEED)
        runs.append((tag, name, step, fr, info, ok)); print("rollout", tag, ok, len(fr), t_eng, flush=True)
    n = max(len(r[3]) for r in runs)
    TW = (W - 40 * 2 - 16 * 4) // 5; TH = int(TW * 0.75)
    cap1 = "⑤ 학습 중간중간의 로봇에게 처음 보는 시작 위치를 주고, 사람·가이드 없이 혼자 꽂게 했다."
    cap2 = f"같은 시작 위치 (seed {VAL_SEED}). 학습 전엔 구멍에서 28 mm 떨어진 곳을 찌르고, 20·70단계는 입구 근처에서 걸려 실패, 110단계부터 맞물린다. 꽂히면 1초 뒤 멈춤."
    for k in range(n + int(3.0 * FPS)):
        img = frame_base(4, cap1, cap2); d = ImageDraw.Draw(img)
        for j, (tag, name, step, fr, info, ok) in enumerate(runs):
            kk = min(k, len(fr) - 1)
            x = 40 + j * (TW + 16); y = HDR + 96
            done = k >= len(fr) - 1
            col = (GREEN if ok else RED) if done else (70, 74, 86)
            d.rectangle([x, y - 76, x + TW, y], fill=PANEL); d.rectangle([x, y - 6, x + TW, y], fill=col)
            d.text((x + 14, y - 72), name, font=F(30), fill=INK)
            d.text((x + 14, y - 34), f"60곳 중 {succ[tag]}곳 성공", font=F(22, False), fill=INK2)
            img.paste(Image.fromarray(cv2.resize(fr[kk][1], (TW, TH), interpolation=cv2.INTER_AREA)), (x, y))
            img.paste(Image.fromarray(cv2.resize(fr[kk][0], (TW, TH), interpolation=cv2.INTER_AREA)), (x, y + TH + 8))
            lat, h = info[kk]
            d.rectangle([x, y + 2 * TH + 8, x + TW, y + 2 * TH + 8 + 76], fill=(0, 0, 0))
            d.text((x + 12, y + 2 * TH + 14), f"옆 오차 {lat:5.1f} mm", font=F(24, False), fill=INK)
            d.text((x + 12, y + 2 * TH + 46), f"구멍 위 {h:5.1f} mm · {kk / FPS:4.1f} s", font=F(22, False), fill=INK2)
            if done:
                txt = "성공" if ok else "실패"
                tw = d.textlength(txt, font=F(28))
                d.rounded_rectangle([x + 12, y + 12, x + 12 + tw + 28, y + 60], radius=10, fill=GREEN if ok else RED)
                d.text((x + 26, y + 16), txt, font=F(28), fill=(255, 255, 255))
        d.text((40, HDR + 96 + 2 * TH + 8 + 90), "위: 구멍 확대 · 아래: 전체 장면", font=F(22, False), fill=(120, 124, 134))
        w.put(img, "5_rollouts" if k == n + int(3.0 * FPS) - 1 else None)


# ---------- 요약 ----------
def scene_summary(w):
    C = json.load(open(CURVE)); succ = {r["policy"].replace("ours_all_video_", ""): r["success"] for r in C["rows"]}
    lines = [("한눈에", F(52), INK),
             ("", F(20), INK),
             ("① 사람 손 영상에서 손목 길을 뽑고,", F(40, False), INK),
             ("② 그 손으로 로봇을 조종하되 실제 위치 가이드가 다리 끝을 붙잡아 주고,", F(40, False), INK),
             ("③ 600번 중 성공한 440번을 데모로 모아,", F(40, False), INK),
             ("④ 신경망이 데모를 흉내 내게 학습하면,", F(40, False), INK),
             (f"⑤ 로봇이 혼자서 처음 보는 위치 60곳 중 {succ['ep150']}곳에 꽂는다 (학습 전 {succ['st0']}곳).", F(40), ORANGE),
             ("", F(20), INK),
             ("데모 개수를 69개로 똑같이 맞춰 비교하면: 실제 위치 가이드 데모로 배운 로봇 51곳, 가이드 없이 모은 데모로 배운 로봇 24곳.", F(30, False), INK2),
             ("모두 시뮬레이션 · 학습 1회 · 다리와 구멍 위치는 시뮬 정답값을 썼다. 실제 로봇에서는 카메라로 알아내야 한다.", F(26, False), (120, 124, 134))]
    img = Image.new("RGB", (W, H), BG); d = ImageDraw.Draw(img)
    y = 210
    for s, f, c in lines:
        d.text((140, y), s, font=f, fill=c); y += f.size + 30
    w.hold(img, 6.0, "6_summary")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--scenes", default="title,human,demo,collect,train,rollouts,summary")
    a = ap.parse_args()
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    w = Writer(a.out)
    for s in a.scenes.split(","):
        globals()[f"scene_{s}"](w); print("scene", s, "frames", w.n, flush=True)
    w.vw.release()
    base = os.path.splitext(a.out)[0]
    for k, v in w.stills.items():
        cv2.imwrite(f"{base}_{k}.png", cv2.cvtColor(v, cv2.COLOR_RGB2BGR))
    print("saved", a.out, f"{w.n / FPS:.1f} s")


if __name__ == "__main__":
    main()
