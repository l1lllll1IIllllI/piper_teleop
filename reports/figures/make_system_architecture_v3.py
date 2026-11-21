"""논문용 전체 아키텍처 그림 v3 (2026-11-17) — 신호 흐름 블록도 + 블록 안 동작 그림 + 연구 주장 강조.

    python make_system_architecture_v3.py      # system_architecture_v3.svg / .png / .pdf

읽는 법: 패널 제목 = 주장. 화살표 위 = 신호 기호, 아래 = 차원·주기. ★ = 이 연구가 새로 넣은 블록. 점선 = 계획 (미구현).
흐름: (a) 왼→오 → 명령 버스 → (b) 오→왼 → 로봇 → (c) 왼→오 → 정책 출력이 오른쪽 가장자리로 올라가 같은 명령 버스로.
수치 출처: piper_teleop/teleop.py·human_tracker.py, casil/casil/teleop_sim/{funnel_filter,cbf_filter,speed_governor,servo_comp,twist_dataset,twist_policy}.py,
          train_twist_policy.py (hist 4 · stride 3 · chunk 16 · MLP 4×512 · DDIM 10), exp007 README (execute 8 of 16).
"""
import math
import os
import re
import subprocess
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
W, H = 1460, 1000
SANS = "Liberation Sans, Arial, Helvetica, sans-serif"
SERIF = "Liberation Serif, Times New Roman, DejaVu Serif, serif"
TXT, SEC, LINE, MUTE = "#111827", "#4B5563", "#6B7280", "#9CA3AF"
C = dict(teal=("#0F766E", "#E1F2EF"), indigo=("#4338CA", "#E8E9FB"), orange=("#C2410C", "#FDE9DA"),
         slate=("#334155", "#E5E9EF"), purple=("#7E22CE", "#F0E4FB"), blue=("#1D4ED8", "#E2EBFD"))
OK_G, BAD_R = "#15803D", "#B91C1C"
DASH = "6 4"
out, _cid = [], [0]


# ------------------------------------------------------------------ 글자 (수식: $..$, _{..} ^{..} _x ^x)
def esc(s):
    return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


LETTER = re.compile("[A-Za-zĉÂ̇]")


def math_runs(s):
    runs, i = [], 0

    def push(txt, lvl):
        j = 0
        while j < len(txt):
            ch = txt[j]
            if LETTER.match(ch):
                k = j
                while k < len(txt) and LETTER.match(txt[k]):
                    k += 1
                word = txt[j:k]
                runs.append((word, lvl, len(word.replace("̇", "")) == 1))
                j = k
            else:
                runs.append((ch, lvl, "α" <= ch <= "ω"))
                j += 1

    buf = ""
    while i < len(s):
        ch = s[i]
        if ch in "_^" and i + 1 < len(s):
            push(buf, 0); buf = ""
            lvl = 1 if ch == "_" else 2
            if s[i + 1] == "{":
                k = s.index("}", i + 2)
                push(s[i + 2:k], lvl); i = k + 1
            else:
                push(s[i + 1], lvl); i += 2
            continue
        buf += ch; i += 1
    push(buf, 0)
    merged = []
    for t, l, it in runs:
        if merged and merged[-1][1] == l and merged[-1][2] == it:
            merged[-1] = (merged[-1][0] + t, l, it)
        else:
            merged.append((t, l, it))
    return merged


def rich(s, size):
    parts, cur = [], 0.0
    for k, seg in enumerate(s.split("$")):
        if not seg:
            continue
        if k % 2 == 0:
            parts.append(f'<tspan font-family="{SANS}" dy="{-cur:.2f}">{esc(seg)}</tspan>'); cur = 0.0
            continue
        for t, lvl, it in math_runs(seg):
            off = {0: 0.0, 1: 0.30 * size, 2: -0.40 * size}[lvl]
            fs = size * 1.07 if lvl == 0 else size * 0.74
            st = ' font-style="italic"' if it else ""
            parts.append(f'<tspan font-family="{SERIF}" font-size="{fs:.1f}"{st} dy="{off - cur:.2f}">{esc(t)}</tspan>')
            cur = off
    return "".join(parts)


def T(x, y, s, size=14, w=400, fill=TXT, anchor="start", italic=False, extra=""):
    st = ' font-style="italic"' if italic else ""
    out.append(f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" font-weight="{w}" fill="{fill}" text-anchor="{anchor}"{st} '
               f'style="white-space:pre" {extra}>{rich(s, size)}</text>')


def TB(x, y, s, size=14, w=400, fill=TXT, anchor="middle", bg="#FFFFFF", padx=4, est=None):
    """배경 상자 있는 글자 (선 위에 올릴 때). est: 추정 폭(px)."""
    wpx = est if est else 0.56 * size * len(re.sub(r"[$_^{}]", "", s))
    x0 = x - wpx / 2 if anchor == "middle" else (x - wpx if anchor == "end" else x)
    R(x0 - padx, y - size + 1, wpx + 2 * padx, size + 5, fill=bg, r=3, sw=0)
    T(x, y, s, size, w, fill, anchor)


def R(x, y, w, h, stroke="none", fill="none", r=8, sw=1.4, dashed=False, extra=""):
    d = f' stroke-dasharray="{DASH}"' if dashed else ""
    out.append(f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" rx="{r}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"{d} {extra}/>')


def P(d, stroke=LINE, sw=2.0, fill="none", dashed=False, arrow=None, extra=""):
    da = f' stroke-dasharray="{DASH}"' if dashed else ""
    mk = f' marker-end="url(#ah-{arrow})"' if arrow else ""
    out.append(f'<path d="{d}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"{da}{mk} stroke-linecap="round" stroke-linejoin="round" {extra}/>')


def O(x, y, r, fill, stroke="none", sw=1.2):
    out.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{r}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"/>')


def poly(pts, fill, stroke="none", sw=1.0, extra=""):
    out.append('<path d="M' + " L".join(f"{a:.1f} {b:.1f}" for a, b in pts) + f' z" fill="{fill}" stroke="{stroke}" stroke-width="{sw}" {extra}/>')


# ------------------------------------------------------------------ 블록·화살표
HEAD, LH = 30, 18


def card(x, y, w, h, col, title, lines=(), planned=False, star=False):
    """블록 = 제목 띠 + 그림 영역 + 아래 설명 줄. 반환: 그림 영역 (ix, iy, iw, ih)."""
    s, tint = C[col]
    _cid[0] += 1
    cid = f"c{_cid[0]}"
    out.append(f'<clipPath id="{cid}"><rect x="{x}" y="{y}" width="{w}" height="{h}" rx="9"/></clipPath>')
    R(x, y, w, h, fill="#FFFFFF", r=9, sw=0)
    out.append(f'<g clip-path="url(#{cid})">')
    R(x, y, w, HEAD, fill=tint, r=0, sw=0)
    out.append("</g>")
    R(x, y, w, h, stroke=s, fill="none", r=9, sw=1.7 if not planned else 1.5, dashed=planned)
    T(x + 10, y + 21, title, 15.5, 700, s, italic=planned)
    if star:
        R(x + w - 52, y + 7, 44, 17, fill=C["orange"][0], r=8.5, sw=0)
        T(x + w - 30, y + 20, "★ new", 11.5, 700, "#FFFFFF", "middle")
    for i, ln in enumerate(lines):
        T(x + 10, y + h - 10 - (len(lines) - 1 - i) * LH, ln, 13.5, 400, "#374151")
    ih = h - HEAD - 12 - len(lines) * LH - 6
    return x + 8, y + HEAD + 6, w - 16, ih


def flow(x1, y, x2, sym, dim=None, col=LINE, arrow="dark", dashed=False):
    """수평 화살표 + 위 신호 기호 + 아래 차원."""
    P(f"M{x1} {y} H{x2 + (2 if x2 < x1 else -2)}", stroke=col, sw=2.2, arrow=arrow, dashed=dashed)
    xm = (x1 + x2) / 2
    T(xm, y - 9, sym, 14.5, 400, TXT, "middle")
    if dim:
        T(xm, y + 21, dim, 12.5, 400, SEC, "middle")


def badge(x, y, text, col):
    s, _ = C[col]
    w = 14 + 7.3 * len(text)
    R(x, y - 16, w, 23, fill=s, r=11.5, sw=0)
    T(x + w / 2, y, text, 12.5, 700, "#FFFFFF", "middle")
    return x + w


def panel(y, h, label, title, claim, x=10, w=1420, tx=0):
    R(x, y, w, h, stroke="#E2E5EA", fill="#F8F9FB", r=13, sw=1.2)
    T(x + 16 + tx, y + 25, f"({label})  {title}", 17, 700, TXT)
    tw = 9.3 * len(f"({label})  {title}")
    T(x + 22 + tx + tw, y + 25, claim, 14.5, 400, SEC, italic=True)
    return x + 30 + tx + tw + 7.0 * len(claim)


def triad(x, y, L=20, ang=(-20, 200, 90), labels=("x", "y", "z")):
    cols = ("#DC2626", "#16A34A", "#2563EB")
    for a, c_, lb in zip(ang, cols, labels):
        ex, ey = x + L * math.cos(math.radians(a)), y - L * math.sin(math.radians(a))
        P(f"M{x} {y} L{ex:.1f} {ey:.1f}", stroke=c_, sw=1.8)
        if lb:
            T(ex + 4 * math.cos(math.radians(a)), ey - 4 * math.sin(math.radians(a)) + 4, lb, 10.5, 700, c_, "middle")


# ------------------------------------------------------------------ 머리
out.append(f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" font-family="{SANS}">')
out.append("<defs>")
for k, v in dict(dark=LINE, teal=C["teal"][0], orange=C["orange"][0], slate=C["slate"][0], purple=C["purple"][0],
                 blue=C["blue"][0], indigo=C["indigo"][0], ok=OK_G, bad=BAD_R, mute=MUTE).items():
    out.append(f'<marker id="ah-{k}" viewBox="0 0 10 10" refX="8.6" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse">'
               f'<path d="M0,0.6 L9.6,5 L0,9.4 z" fill="{v}"/></marker>')
out.append('<linearGradient id="fun" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#FDBA8C" stop-opacity="0.12"/>'
           '<stop offset="1" stop-color="#F97316" stop-opacity="0.38"/></linearGradient>')
out.append('<linearGradient id="dep" x1="0" y1="0" x2="1" y2="1"><stop offset="0" stop-color="#F3F4F6"/><stop offset="1" stop-color="#9CA3AF"/></linearGradient>')
out.append('<pattern id="hatch" width="4" height="4" patternUnits="userSpaceOnUse" patternTransform="rotate(45)">'
           '<line x1="0" y1="0" x2="0" y2="4" stroke="#9CA3AF" stroke-width="1.5"/></pattern>')
out.append("</defs>")
R(0, 0, W, H, fill="#FFFFFF", r=0, sw=0)
s_te, s_in, s_or, s_sl, s_pu, s_bl = (C[k][0] for k in ("teal", "indigo", "orange", "slate", "purple", "blue"))

# ================================================================== (a)
panel(8, 290, "a", "Markerless bimanual teleoperation", "one RGB-D camera · no markers · no leader arm")
lx = 1062
P(f"M{lx} 28 h22", stroke=LINE, sw=2); T(lx + 28, 33, "implemented (sim)", 12.5, 400, SEC)
P(f"M{lx + 150} 28 h22", stroke=LINE, sw=2, dashed=True); T(lx + 178, 33, "planned", 12.5, 400, SEC)
R(lx + 238, 20, 44, 17, fill=s_or, r=8.5, sw=0); T(lx + 260, 33, "★ new", 11.5, 700, "#FFFFFF", "middle")
T(lx + 288, 33, "our module", 12.5, 400, SEC)

ya, ha, wa = 96, 182, 168
xa = [26, 270, 514, 758, 1002, 1246]
ar = 172

# 위로 돌아가는 측면 입력 (a_t → A4, D_t → A3, u^p → A4)
P(f"M{xa[1] + 150} {ya} V82 H800 V{ya - 2}", stroke=s_te, sw=1.6, arrow="teal")
TB(640, 87, "$u^p∈ℝ^{6×2}$ arm keypoints", 12.5, est=150, bg="#F8F9FB")
P(f"M{xa[0] + 150} {ya} V66 H560 V{ya - 2}", stroke="#F8F9FB", sw=6)
P(f"M{xa[0] + 150} {ya} V66 H560 V{ya - 2}", stroke=s_te, sw=1.6, arrow="teal")
TB(370, 71, "$D_t$: 848×480 depth (m)", 12.5, est=146, bg="#F8F9FB")
P(f"M{xa[0] + 108} {ya} V50 H900 V{ya - 2}", stroke=s_te, sw=1.6, arrow="teal")
TB(700, 55, "$a_t∈ℝ^3$ IMU gravity", 12.5, est=130, bg="#F8F9FB")

# A1 RGB-D
ix, iy, iw, ih = card(xa[0], ya, wa, ha, "teal", "RGB-D sensing", ["RealSense D435i · 30 Hz"])
R(ix + 2, iy + 2, 56, 16, stroke="#111827", fill="#374151", r=4, sw=1)
for cx_, rr in [(ix + 11, 3.6), (ix + 24, 4.6), (ix + 38, 3.6), (ix + 50, 2.8)]:
    O(cx_, iy + 10, rr, "#111827", "#6B7280", 0.9)
O(ix + 24, iy + 10, 1.8, "#60A5FA")


def hand_sil(x, y, s, fill, stroke):
    out.append(f'<ellipse cx="{x}" cy="{y}" rx="{8 * s}" ry="{9 * s}" fill="{fill}" stroke="{stroke}" stroke-width="0.8"/>')
    for dx, ln in [(-5.5, 9), (-2, 12), (1.8, 12.5), (5.4, 10)]:
        R(x + dx * s - 1.5 * s, y - 8 * s - ln * s, 3 * s, ln * s + 2, fill=fill, r=1.4 * s, sw=0.8, stroke=stroke)
    out.append(f'<path d="M{x - 7 * s} {y - 1 * s} l{-6 * s} {-7 * s}" stroke="{stroke}" stroke-width="{3.2 * s}" stroke-linecap="round"/>')


R(ix + 2, iy + 28, 62, 46, stroke="#9CA3AF", fill="#E5E7EB", r=3, sw=1)
hand_sil(ix + 33, iy + 60, 1.0, "#F2C9A8", "#C08A64")
R(ix + 72, iy + 28, 62, 46, stroke="#9CA3AF", fill="#1F2937", r=3, sw=1)
hand_sil(ix + 103, iy + 60, 1.0, "url(#dep)", "#6B7280")
T(ix + 33, iy + 88, "RGB", 11.5, 700, SEC, "middle"); T(ix + 103, iy + 88, "depth", 11.5, 700, SEC, "middle")
R(ix + 70, iy + 2, 30, 16, stroke=s_te, fill="#CCFBF1", r=3, sw=1); T(ix + 85, iy + 14, "IMU", 10.5, 700, s_te, "middle")
P(f"M{ix + 112} {iy + 4} v14", stroke=s_te, sw=1.6, arrow="teal"); T(ix + 122, iy + 16, "$g$", 13, 400, s_te)

# A2 keypoints
ix, iy, iw, ih = card(xa[1], ya, wa, ha, "teal", "2D keypoints", ["MediaPipe Hands + Pose", "(swappable, e.g. GEM-X)"])
HAND = [(0, 0), (-.35, -.15), (-.6, -.35), (-.75, -.55), (-.85, -.72), (-.25, -.65), (-.3, -.9), (-.33, -1.05), (-.35, -1.18),
        (0, -.7), (0, -.98), (0, -1.15), (0, -1.3), (.22, -.65), (.25, -.9), (.27, -1.05), (.28, -1.17), (.4, -.55), (.47, -.75), (.5, -.88), (.52, -.98)]
EDGES = [(0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8), (5, 9), (9, 10), (10, 11), (11, 12), (9, 13), (13, 14), (14, 15), (15, 16),
         (13, 17), (17, 18), (18, 19), (19, 20), (0, 17)]
hx, hy, hs = ix + 100, iy + ih - 6, 46
pts = [(hx + a * hs, hy + b * hs) for a, b in HAND]
sh, el = (ix + 14, iy + 10), (ix + 30, iy + ih - 18)
P(f"M{sh[0]} {sh[1]} L{el[0]} {el[1]} L{hx} {hy}", stroke=s_in, sw=2.4)
for p_ in (sh, el):
    O(*p_, 3.6, "#FFFFFF", s_in, 1.8)
for a, b in EDGES:
    P(f"M{pts[a][0]:.1f} {pts[a][1]:.1f} L{pts[b][0]:.1f} {pts[b][1]:.1f}", stroke="#5EEAD4", sw=1.6)
for i, p_ in enumerate(pts):
    O(*p_, 2.3 if i else 3.2, s_te)
T(ix + iw - 2, iy + 12, "21 pts", 11.5, 700, s_te, "end")
T(sh[0] + 8, sh[1] + 4, "shoulder", 10.5, 400, s_in)
T(el[0] - 2, el[1] + 15, "elbow", 10.5, 400, s_in, "middle")

# A3 3D hand state
ix, iy, iw, ih = card(xa[2], ya, wa, ha, "teal", "3D hand state", ["plane fit ∩ keypoint ray", "rot.: landmarks ⊕ normal"])
cam = (ix + 8, iy + 50)
R(cam[0] - 6, cam[1] - 7, 13, 14, stroke="#111827", fill="#374151", r=2, sw=1)
pl = [(ix + 64, iy + 18), (ix + 140, iy + 6), (ix + 146, iy + 70), (ix + 70, iy + 86)]
poly(pl, "#99F6E4", s_te, 1.2, extra='fill-opacity="0.45"')
for k_ in range(18):
    u, v = (k_ * 0.37) % 1, (k_ * 0.61) % 1
    px_ = pl[0][0] + u * (pl[1][0] - pl[0][0]) + v * (pl[3][0] - pl[0][0])
    py_ = pl[0][1] + u * (pl[1][1] - pl[0][1]) + v * (pl[3][1] - pl[0][1])
    O(px_ + 4, py_ + 3, 1.1, "#0F766E")
pp = (ix + 104, iy + 48)
P(f"M{cam[0] + 7} {cam[1]} L{pp[0]} {pp[1]}", stroke=SEC, sw=1.2, dashed=True)
P(f"M{pp[0]} {pp[1]} L{pp[0] - 22} {pp[1] - 30}", stroke=s_or, sw=2, arrow="orange")
T(pp[0] - 26, pp[1] - 30, "$n$", 13, 400, s_or, "end")
O(*pp, 3.6, TXT)
T(pp[0] + 6, pp[1] + 15, "$p$", 13, 400, TXT)
triad(ix + 128, iy + 62, 16, (10, 150, 80), ("", "", ""))
T(ix + 140, iy + 82, "$R$", 13, 400, TXT)
T(cam[0] + 14, cam[1] - 12, "ray", 10.5, 400, SEC)

# A4 body frame & filter
ix, iy, iw, ih = card(xa[3], ya, wa, ha, "teal", "Body frame & filter", ["camera → body frame", "outlier reject · One-Euro"])
o_ = (ix + 34, iy + 60)
P(f"M{ix + 8} {iy + 12} H{ix + 60}", stroke=s_in, sw=1.4, dashed=True)
O(ix + 8, iy + 12, 3.2, "#FFFFFF", s_in, 1.6); O(ix + 60, iy + 12, 3.2, "#FFFFFF", s_in, 1.6)
T(ix + 34, iy + 26, "shoulders", 10.5, 400, s_in, "middle")
triad(*o_, 22, (-25, 210, 90), ("X", "Y", "Z"))
P(f"M{ix + 62} {iy + 40} v26", stroke=s_te, sw=1.6, arrow="teal"); T(ix + 68, iy + 58, "$g$", 13, 400, s_te)
gx0, gy0, gw, gh = ix + 84, iy + 8, 66, 66
R(gx0, gy0, gw, gh, stroke="#E5E7EB", fill="#FFFFFF", r=3, sw=1)
noisy = [(gx0 + 3 + k * 3, gy0 + 40 - 18 * math.sin(k / 4.0) + (6 if k % 3 == 0 else -5 if k % 3 == 1 else 2)) for k in range(21)]
P("M" + " L".join(f"{a:.1f} {b:.1f}" for a, b in noisy), stroke=MUTE, sw=1.1)
smooth = [(gx0 + 3 + k * 1.5, gy0 + 40 - 18 * math.sin(k / 8.0 - 0.25)) for k in range(41)]
P("M" + " L".join(f"{a:.1f} {b:.1f}" for a, b in smooth), stroke=s_te, sw=2)
T(gx0 + gw / 2, gy0 + gh + 14, "raw → filtered", 10.5, 400, SEC, "middle")

# A5 retargeting
ix, iy, iw, ih = card(xa[4], ya, wa, ha, "indigo", "Retargeting", ["$Δp_{tool}=g(v)Δp_{hand}$", "grip: hysteresis on $γ$"])
px0, py0, pw, ph = ix + 18, iy + 8, 58, 56
P(f"M{px0} {py0 + ph} H{px0 + pw + 4}", stroke=SEC, sw=1, arrow="mute"); P(f"M{px0} {py0 + ph} V{py0 - 4}", stroke=SEC, sw=1, arrow="mute")
gxp = lambda v: px0 + v / 0.25 * pw
gyp = lambda g: py0 + ph - g * ph
poly([(px0, py0 + ph), (px0, gyp(0.4)), (gxp(0.03), gyp(0.4)), (gxp(0.2), gyp(1)), (px0 + pw, gyp(1)), (px0 + pw, py0 + ph)], s_in, extra='fill-opacity="0.10"')
P(f"M{px0} {gyp(0.4):.1f} L{gxp(0.03):.1f} {gyp(0.4):.1f} L{gxp(0.2):.1f} {gyp(1):.1f} L{px0 + pw} {gyp(1):.1f}", stroke=s_in, sw=2.2)
T(px0 - 3, gyp(1) + 4, "1", 10.5, 400, SEC, "end"); T(px0 - 3, gyp(0.4) + 4, ".4", 10.5, 400, SEC, "end")
T(px0 + pw / 2, py0 + ph + 14, "hand speed $v$", 10.5, 400, SEC, "middle"); T(px0 + 4, py0 + 4, "$g$", 12, 400, s_in)
hx0, hy0, hw, hh = ix + 98, iy + 14, 50, 44
P(f"M{hx0} {hy0 + hh} H{hx0 + hw + 4}", stroke=SEC, sw=1, arrow="mute")
xa45, xa70 = hx0 + 0.45 * hw, hx0 + 0.70 * hw
P(f"M{hx0} {hy0} H{xa70} V{hy0 + hh - 2} H{hx0 + hw}", stroke=s_in, sw=1.8)
P(f"M{hx0 + hw} {hy0 + hh - 2} H{xa45} V{hy0} ", stroke=s_in, sw=1.8, dashed=True)
T(hx0 - 2, hy0 + 4, "close", 10, 400, SEC, "end"); T(hx0 - 2, hy0 + hh + 1, "open", 10, 400, SEC, "end")
T(hx0 + hw / 2, hy0 + hh + 14, "grip ratio $γ$", 10.5, 400, SEC, "middle")

# A6 IK & streaming
ix, iy, iw, ih = card(xa[5], ya, wa, ha, "indigo", "IK & streaming", ["DLS IK + pose safety", "100 Hz · |$q̇$| ≤ 60°/s"])
base = (ix + 14, iy + ih - 2)
j1, j2, j3 = (ix + 16, iy + 40), (ix + 54, iy + 18), (ix + 82, iy + 46)
R(base[0] - 9, base[1] - 10, 18, 10, fill="#475569", r=2, sw=0)
for (a1, b1), (a2, b2) in [(base, j1), (j1, j2), (j2, j3)]:
    P(f"M{a1} {b1} L{a2} {b2}", stroke=s_sl, sw=6); P(f"M{a1} {b1} L{a2} {b2}", stroke="#94A3B8", sw=3.4)
for p_ in (j1, j2):
    O(*p_, 3.8, "#FFFFFF", s_sl, 1.6)
out.append(f'<circle cx="{j3[0] + 6}" cy="{j3[1] + 8}" r="13" fill="none" stroke="{s_in}" stroke-width="1.2" stroke-dasharray="3 2"/>')
triad(j3[0] + 6, j3[1] + 8, 12, (0, 225, 90), ("", "", ""))
qx0, qy0, qw, qh = ix + 104, iy + 10, 46, 56
P(f"M{qx0} {qy0 + qh} H{qx0 + qw + 4}", stroke=SEC, sw=1, arrow="mute")
P(f"M{qx0} {qy0 + qh - 6} H{qx0 + 10} V{qy0 + 6} H{qx0 + qw}", stroke=MUTE, sw=1.4, dashed=True)
P(f"M{qx0} {qy0 + qh - 6} H{qx0 + 10} L{qx0 + 34} {qy0 + 6} H{qx0 + qw}", stroke=s_in, sw=2)
T(qx0 + qw / 2, qy0 + qh + 14, "$q(t)$", 11, 400, SEC, "middle")
T(j3[0] - 30, j3[1] + 32, "target $T^*_{tool}$", 11, 400, s_in)

flow(xa[0] + wa, ar, xa[1], "$I_t$", "848×480×3")
flow(xa[1] + wa, ar, xa[2], "$u^h, P^h$", "21×2, 21×3")
flow(xa[2] + wa, ar, xa[3], "$p^c, R^c, γ$", "3, 3×3, 1")
flow(xa[3] + wa, ar, xa[4], "$h_t$", "$(p,R,γ)$ ×2")
flow(xa[4] + wa, ar, xa[5], "$T^*_{tool}, g_{cmd}$", "SE(3), {0,1}")

# 명령 버스 (A6 → B1), 정책 → 버스
bus_x, bus_y = 1330, 318

# ================================================================== (b)
panel(306, 432, "b", "Actual-tip-certified insertion funnel", "the guarantee holds on the real leg tip, not on the command")
badge(830, 331, "Contribution A", "orange")
P(f"M{bus_x} {ya + ha} V{346 - 2}", stroke=s_in, sw=2.4, arrow="indigo")
T(bus_x - 10, 338, "command bus  $q_{nom}, Δq_{nom}∈ℝ^6$ · 100 Hz", 13.5, 700, s_in, "end")
yb, hb = 346, 186
rb = yb + 80
xb = dict(R=(26, 270), B4=(363, 200), B3=(630, 200), B2=(897, 260), B1=(1224, 190))

# B1 speed governor
x_, w_ = xb["B1"]
ix, iy, iw, ih = card(x_, yb, w_, hb, "orange", "Speed governor", ["$κ$ = min(1, $v(r)dt/‖J_sΔq_{nom}‖$)", "direction preserved"], star=True)
ox, oy, pw, ph = ix + 34, iy + ih - 16, iw - 44, ih - 30
P(f"M{ox} {oy} H{ox + pw + 4}", stroke=SEC, sw=1, arrow="mute"); P(f"M{ox} {oy} V{oy - ph - 4}", stroke=SEC, sw=1, arrow="mute")
vx = lambda r: ox + r / 80 * pw
vy = lambda v: oy - v / 320 * ph
poly([(ox, oy), (ox, vy(15)), (vx(20), vy(15)), (vx(60), vy(300)), (vx(60), oy)], s_or, extra='fill-opacity="0.10"')
P(f"M{ox} {vy(15):.1f} L{vx(20):.1f} {vy(15):.1f} L{vx(60):.1f} {vy(300):.1f}", stroke=s_or, sw=2.4)
P(f"M{vx(60):.1f} {vy(300):.1f} H{ox + pw}", stroke=s_or, sw=1.4, dashed=True)
T(ox + pw, vy(300) - 5, "no limit", 10.5, 400, s_or, "end")
for r_ in (20, 60):
    P(f"M{vx(r_):.1f} {oy} v4", stroke=SEC, sw=1); T(vx(r_), oy + 14, str(r_), 10.5, 400, SEC, "middle")
T(ox - 3, vy(15) + 3, "15", 10.5, 400, SEC, "end"); T(ox - 3, vy(300) + 4, "300", 10.5, 400, SEC, "end")
T(ox + pw, oy + 14, "$r$ mm", 10.5, 400, SEC, "end"); T(ox + 4, oy - ph + 2, "$v$ mm/s", 10.5, 400, SEC)

# B2 CBF-QP
x_, w_ = xb["B2"]
ix, iy, iw, ih = card(x_, yb, w_, hb, "orange", "Funnel CBF-QP", ["min $‖W(Δq−Δq_{gov})‖^2$", "s.t. $∇h_i(q_{meas})Δq ≥ −γh_i(q_{meas})$"], star=True)
L1, L2 = (ix + 22, iy + ih), (ix + 132, iy + 2)
dx_, dy_ = L2[0] - L1[0], L2[1] - L1[1]
nl = math.hypot(dx_, dy_)
nx, ny = -dy_ / nl, dx_ / nl
poly([L2, (ix + 150, iy + 2), (ix + 150, iy + ih), L1], s_or, extra='fill-opacity="0.13"')
P(f"M{L1[0]} {L1[1]} L{L2[0]} {L2[1]}", stroke=s_or, sw=2)
G = (ix + 46, iy + 44)
dist = (G[0] - L1[0]) * nx + (G[1] - L1[1]) * ny
Ps = (G[0] - dist * nx, G[1] - dist * ny)
out.append(f'<circle cx="{G[0]}" cy="{G[1]}" r="{abs(dist):.1f}" fill="none" stroke="{SEC}" stroke-width="1" stroke-dasharray="3 3"/>')
R(ix + 54, iy + 30, 86, ih - 34, stroke=SEC, fill="none", r=2, sw=1, dashed=True)
P(f"M{G[0]} {G[1]} L{Ps[0]:.1f} {Ps[1]:.1f}", stroke=TXT, sw=1.4, arrow="dark")
O(*G, 4, "#FFFFFF", TXT, 1.6); O(*Ps, 4.2, s_or)
lgx = ix + 150
T(lgx, iy + 14, "○ $Δq_{gov}$ nominal", 12, 400, TXT)
T(lgx, iy + 32, "● $Δq^*$ certified", 12, 400, s_or)
R(lgx, iy + 40, 11, 9, fill=s_or, r=1, sw=0, extra='fill-opacity="0.25"'); T(lgx + 16, iy + 49, "safe set", 12, 400, TXT)
R(lgx, iy + 56, 11, 9, stroke=SEC, fill="none", r=1, sw=1, dashed=True); T(lgx + 16, iy + 65, "servo box", 12, 400, TXT)
T(lgx, iy + 84, "barriers at $q_{meas}$", 12, 700, s_or)

# B3 slide & FK check
x_, w_ = xb["B3"]
ix, iy, iw, ih = card(x_, yb, w_, hb, "orange", "Slide & FK check", ["slide along the funnel wall", "exact FK, every 10 ms step"])
dcx, dcy = ix + 54, iy + 26
poly([(dcx, dcy - 20), (dcx + 50, dcy), (dcx, dcy + 20), (dcx - 50, dcy)], "#FFFFFF", s_or, 1.6)
T(dcx, dcy + 5, "$h_i(q+Δq^*)≥0$ ?", 11.5, 400, TXT, "middle")
R(ix + 122, dcy - 13, 60, 26, stroke=OK_G, fill="#DCFCE7", r=5, sw=1.3); T(ix + 152, dcy + 5, "accept", 12, 700, OK_G, "middle")
P(f"M{dcx + 50} {dcy} H{ix + 120}", stroke=OK_G, sw=1.6, arrow="ok"); T(dcx + 60, dcy - 9, "yes", 10.5, 700, OK_G, "middle")
R(ix + 4, iy + ih - 24, 176, 24, stroke=s_or, fill="#FFF7ED", r=5, sw=1.3)
T(ix + 92, iy + ih - 7, "re-solve ×3 → shrink → stop", 11.5, 700, s_or, "middle")
P(f"M{dcx} {dcy + 20} V{iy + ih - 26}", stroke=s_or, sw=1.6, arrow="orange"); T(dcx + 6, dcy + 36, "no", 10.5, 700, s_or)
P(f"M{ix + 152} {iy + ih - 24} V{dcy + 15}", stroke=OK_G, sw=1.2, dashed=True, arrow="ok")

# B4 servo compensation
x_, w_ = xb["B4"]
ix, iy, iw, ih = card(x_, yb, w_, hb, "orange", "Servo comp.", ["$e=q_{cmd}−q_{meas}$", "$q_{send}=q_{cmd}+$clip$(k_pe+b)$"], star=True)
yl = iy + 40
s1, s2 = (ix + 38, yl), (ix + 150, yl)
P(f"M{ix + 2} {yl} H{s1[0] - 9}", stroke=TXT, sw=1.4, arrow="dark"); T(ix + 2, yl - 8, "$q_{cmd}$", 12, 400, TXT)
P(f"M{ix + 16} {yl} V{iy + 6} H{s2[0]} V{s2[1] - 9}", stroke=TXT, sw=1.2, arrow="dark")
O(*s1, 8, "#FFFFFF", TXT, 1.4); T(s1[0], s1[1] + 4, "Σ", 11, 700, TXT, "middle")
O(*s2, 8, "#FFFFFF", TXT, 1.4); T(s2[0], s2[1] + 4, "Σ", 11, 700, TXT, "middle")
R(ix + 64, yl - 15, 62, 30, stroke=s_or, fill="#FFF7ED", r=4, sw=1.3)
T(ix + 95, yl - 2, "$k_p+k_i/s$", 12, 400, TXT, "middle"); T(ix + 95, yl + 11, "clip", 10, 400, SEC, "middle")
P(f"M{s1[0] + 8} {yl} H{ix + 62}", stroke=TXT, sw=1.4, arrow="dark"); T(s1[0] + 16, yl - 5, "$e$", 12, 400, TXT, "middle")
P(f"M{ix + 126} {yl} H{s2[0] - 9}", stroke=TXT, sw=1.4, arrow="dark")
P(f"M{s2[0] + 8} {yl} H{ix + iw}", stroke=s_or, sw=1.8, arrow="orange")
P(f"M{s1[0]} {iy + ih} V{s1[1] + 9}", stroke=s_sl, sw=1.4, arrow="slate")
T(s1[0] + 6, iy + ih - 4, "$q_{meas}$", 12, 400, s_sl); T(s1[0] - 14, yl + 18, "−", 13, 700, TXT)

# 로봇
x_, w_ = xb["R"]
ix, iy, iw, ih = card(x_, yb, w_, hb, "slate", "Bimanual robot · IKEA UTTER", ["left: press tabletop · right: insert → screw", "2 × AgileX PiPER · MuJoCo / real"])
out.append(f'<g transform="translate({ix + 26} {iy - 4}) scale(0.66)">')
P("M0 150 H306", stroke="#CBD5E1", sw=1.4)
R(92, 118, 132, 18, stroke="#A8875A", fill="#E7D3B5", r=3, sw=1.2)
R(98, 136, 10, 14, stroke="#A8875A", fill="#E7D3B5", r=1, sw=1); R(208, 136, 10, 14, stroke="#A8875A", fill="#E7D3B5", r=1, sw=1)
out.append('<ellipse cx="208" cy="118" rx="7" ry="2.6" fill="#4B5563"/>')


def arm(pts_, grip):
    for (a, b), (c, d) in zip(pts_[:-1], pts_[1:]):
        P(f"M{a} {b} L{c} {d}", stroke=s_sl, sw=8); P(f"M{a} {b} L{c} {d}", stroke="#94A3B8", sw=4.8)
    for p_ in pts_[1:-1]:
        O(*p_, 5.4, "#FFFFFF", s_sl, 2)
    gx, gy = grip
    P(f"M{gx - 7} {gy} v12 M{gx + 7} {gy} v12", stroke="#1F2937", sw=3)


R(18, 128, 30, 22, stroke=s_sl, fill="#475569", r=3, sw=1)
arm([(33, 128), (33, 70), (80, 40), (126, 88), (126, 104)], (126, 104))
R(268, 128, 30, 22, stroke=s_sl, fill="#475569", r=3, sw=1)
arm([(283, 128), (283, 52), (240, 16), (208, 36), (208, 48)], (208, 48))
R(202, 54, 12, 54, stroke="#8B6B3F", fill="#D9B98A", r=3, sw=1.1)
P("M208 110 v5", stroke=s_or, sw=1.6, arrow="orange")
R(218, 24, 16, 10, stroke=s_te, fill="#CCFBF1", r=2, sw=1.1, dashed=True)
out.append("</g>")

flow(xb["B1"][0], rb, xb["B2"][0] + xb["B2"][1], "$Δq_{gov}$", "ℝ^6".replace("^6", "⁶"), col=s_or, arrow="orange")
flow(xb["B2"][0], rb, xb["B3"][0] + xb["B3"][1], "$Δq^*$", "ℝ⁶", col=s_or, arrow="orange")
flow(xb["B3"][0], rb, xb["B4"][0] + xb["B4"][1], "$q_{cmd}$", "ℝ⁶", col=s_or, arrow="orange")
flow(xb["B4"][0], rb, xb["R"][0] + xb["R"][1], "$q_{send}$", "ℝ⁶ ×2 arms", col=s_or, arrow="orange")

# 아래 줄: 센서 · 손목 카메라 · 핵심 아이디어
yl2, hl2 = 572, 154
sx, sw_ = 26, 270
ix, iy, iw, ih = card(sx, yl2, sw_, hl2, "slate", "Robot sensors")
rows = [("$q_{meas}∈ℝ^6$", "joint encoders", False), ("$g_{meas}∈ℝ$", "gripper opening", False),
        ("$τ_w∈ℝ$", "wrist joint torque", False), ("wrist RGB", "camera on right arm", True)]
for i, (a, b, pl_) in enumerate(rows):
    yy = iy + 18 + i * 25
    if pl_:
        R(ix, yy - 15, iw, 22, stroke=s_te, fill="none", r=4, sw=1.1, dashed=True)
    T(ix + 6, yy, a, 14, 700 if not pl_ else 400, TXT if not pl_ else s_te, italic=pl_)
    T(ix + 118, yy, b, 13, 400, SEC if not pl_ else s_te, italic=pl_)
P(f"M{xb['R'][0] + 135} {yb + hb} V{yl2 - 2}", stroke=s_sl, sw=2, arrow="slate")

# 실측 되먹임 버스
yq = 552
P(f"M{sx + sw_} {yl2 + 30} H{sx + sw_ + 22} V{yq} H{xb['B2'][0] + 100}", stroke=s_sl, sw=2)
for xx in (xb["B4"][0] + 46, xb["B3"][0] + 100, xb["B2"][0] + 100):
    P(f"M{xx} {yq} V{yb + hb + 3}", stroke=s_sl, sw=2, arrow="slate"); O(xx, yq, 3.2, s_sl)
TB(560, yq + 5, "$q_{meas}∈ℝ^6$  encoder feedback (100 Hz)", 13, 700, s_sl, est=250, bg="#F8F9FB")

# 손목 카메라 (계획)
wx, ww = 363, 257
ix, iy, iw, ih = card(wx, yl2, ww, hl2, "teal", "Wrist-cam relative pose", ["sees what encoders cannot:", "in-hand tilt/slip · DH · hole pose"], planned=True, star=True)
R(ix + 2, iy, 112, ih, stroke="#334155", fill="#1E293B", r=6, sw=1)
out.append(f'<ellipse cx="{ix + 66}" cy="{iy + ih / 2 + 4}" rx="22" ry="13" fill="#0F172A" stroke="#A8875A" stroke-width="3"/>')
P(f"M{ix + 66} {iy + ih / 2 - 6} v20 M{ix + 56} {iy + ih / 2 + 4} h20", stroke="#94A3B8", sw=1)
O(ix + 36, iy + ih / 2 - 10, 8, "#D9B98A", "#8B6B3F", 1.2)
P(f"M{ix + 42} {iy + ih / 2 - 6} L{ix + 62} {iy + ih / 2 + 2}", stroke="#5EEAD4", sw=2, arrow="teal")
T(ix + 48, iy + ih / 2 + 16, "$δ$", 13, 400, "#5EEAD4", "middle")
T(ix + 104, iy + 14, "$ĉ$", 13, 400, "#E2E8F0", "end")
T(ix + 122, iy + 18, "$δ∈ℝ^3$: tip offset", 13, 400, s_te)
T(ix + 122, iy + 38, "$ĉ∈ℝ^3$: hole axis", 13, 400, s_te)
T(ix + 122, iy + 58, "feeds $s(q)$ in (b)", 12, 400, SEC)
P(f"M{sx + sw_} {yl2 + 128} H{wx - 2}", stroke=s_te, sw=1.8, dashed=True, arrow="teal")
TB(sx + sw_ + 34, yl2 + 122, "RGB", 11.5, 700, s_te, est=26, bg="#F8F9FB")
P(f"M{wx + ww} {yl2 + 60} H{wx + ww + 16} V{yq + 10} H{xb['B2'][0] + 200} V{yb + hb + 3}", stroke=s_te, sw=1.8, dashed=True, arrow="teal")
TB(xb["B2"][0] + 214, yq + 4, "$δ, ĉ$", 13.5, 400, s_te, est=28, bg="#F8F9FB")

# 핵심 아이디어: 명령 끝 보장 vs 실제 끝 보장
kx, kw = 652, 762
R(kx, yl2, kw, hl2, stroke=s_or, fill="#FFFFFF", r=9, sw=1.8)
R(kx, yl2, 92, 26, fill=s_or, r=9, sw=0); R(kx + 40, yl2, 52, 26, fill=s_or, r=0, sw=0)
T(kx + 46, yl2 + 18, "Key idea", 13.5, 700, "#FFFFFF", "middle")
T(kx + 104, yl2 + 19, "certify the actual leg tip — command-level barriers miss the servo / in-hand error ε", 13.5, 700, s_or)


def mini_funnel(cx, top, mouth, bot, ok):
    out.append(f'<path d="M{cx - 80} {mouth} H{cx - 14} L{cx - 8} {mouth + 6} V{bot} H{cx - 80} z" fill="#E7D3B5" stroke="#A8875A" stroke-width="1"/>')
    out.append(f'<path d="M{cx + 80} {mouth} H{cx + 14} L{cx + 8} {mouth + 6} V{bot} H{cx + 80} z" fill="#E7D3B5" stroke="#A8875A" stroke-width="1"/>')
    fp = [(cx - 66, top), (cx - 4, mouth), (cx - 4, bot), (cx + 4, bot), (cx + 4, mouth), (cx + 66, top)]
    poly(fp, "url(#fun)")
    P(f"M{cx - 66} {top} L{cx - 4} {mouth} M{cx + 66} {top} L{cx + 4} {mouth}", stroke=s_or, sw=1.6)
    P(f"M{cx - 4} {mouth} V{bot} M{cx + 4} {mouth} V{bot}", stroke=s_or, sw=1.1, dashed=True)
    if ok:   # 실제 끝이 관 안
        R(cx - 4, top + 8, 9, mouth - top - 4, stroke="#8B6B3F", fill="#D9B98A", r=2, sw=1)
        O(cx + 0.5, mouth + 4, 3, "#1F2937")
    else:    # 명령 끝은 관 안, 실제 끝은 모따기 모서리
        R(cx - 4, top + 2, 9, mouth - top - 4, stroke=s_or, fill="none", r=2, sw=1.1, dashed=True)
        O(cx + 0.5, mouth - 2, 3, "#FFFFFF", s_or, 1.4)
        R(cx + 10, top + 6, 9, mouth - top - 10, stroke="#8B6B3F", fill="#D9B98A", r=2, sw=1, extra=f'transform="rotate(-6 {cx + 14} {mouth})"')
        O(cx + 14, mouth - 3, 3, "#1F2937")
        P(f"M{cx + 3} {mouth - 2} L{cx + 11} {mouth - 3}", stroke=TXT, sw=1)
        T(cx + 24, mouth - 12, "$ε$", 14, 400, TXT)


fy_top, fy_m, fy_b = yl2 + 54, yl2 + 108, yl2 + 140
mini_funnel(kx + 96, fy_top, fy_m, fy_b, ok=False)
T(kx + 96, yl2 + 46, "command-level CBF (prior)", 12.5, 700, SEC, "middle")
T(kx + 160, fy_b - 4, "✗", 18, 700, BAD_R, "middle")
mini_funnel(kx + 280, fy_top, fy_m, fy_b, ok=True)
T(kx + 280, yl2 + 46, "ours: actual tip", 12.5, 700, s_or, "middle")
T(kx + 344, fy_b - 4, "✓", 18, 700, OK_G, "middle")
ex = kx + 390
P(f"M{ex - 12} {yl2 + 36} V{yl2 + hl2 - 10}", stroke="#F1C9AB", sw=1.2)
T(ex, yl2 + 52, "prior: $h(s(q_{cmd}))≥0$  ⇏  $h(s_{actual})≥0$", 13.5, 400, SEC)
T(ex, yl2 + 76, "ours: $s=p(q_{meas})+R(q_{meas})o_{tip}+δ$", 13.5, 700, TXT)
T(ex, yl2 + 99, "funnel  $h_f=(ρ(a)^2−‖s_{xy}−ĉ_{xy}‖^2)/r_b$,  $ρ=r_b+ka$", 13.5, 400, TXT)
T(ex, yl2 + 122, "+ tilt $h_θ$ (≤ 6°) · depth $h_d$ · speed from $ε(v)$", 13.5, 400, TXT)
T(ex, yl2 + 143, "$o_{tip}$: leg tip in tool frame, measured at grasp", 12, 400, SEC)

# ================================================================== (c)
pend = panel(746, 246, "c", "Learning from assisted demonstrations", "better demonstrations → better policies", tx=36)
badge(1170, 771, "Contribution B", "purple")
yc, hc = 786, 192
rc = yc + 82
xc = dict(C1=(26, 210), C2=(283, 220), C3=(550, 270), C4=(867, 250), C5=(1164, 250))

# C1 logger
x_, w_ = xc["C1"]
ix, iy, iw, ih = card(x_, yc, w_, hc, "purple", "Demo logger", ["$m_t$: assist trace ($h_{min}$, ‖$Δq^*−Δq_{nom}$‖)", "30 Hz · same seeds"])
for i, (lab, col) in enumerate([("$o_t$", s_te), ("$a_t$", s_bl), ("$m_t$", s_or)]):
    yy = iy + 14 + i * 27
    T(ix + 2, yy + 5, lab, 14, 400, col)
    P(f"M{ix + 28} {yy} H{ix + iw}", stroke="#E5E7EB", sw=1.2)
    if i < 2:
        for k in range(20):
            P(f"M{ix + 32 + k * 8.2:.1f} {yy - 6} v12", stroke=col, sw=1.5)
R(ix + 140, iy + 2, iw - 140, ih - 6, fill=s_or, r=3, sw=0, extra='fill-opacity="0.08"')
P(f"M{ix + 30} {iy + 68} H{ix + 140} C{ix + 148} {iy + 68} {ix + 150} {iy + 56} {ix + 156} {iy + 56} "
  f"C{ix + 162} {iy + 56} {ix + 164} {iy + 68} {ix + 170} {iy + 68} C{ix + 176} {iy + 68} {ix + 178} {iy + 60} {ix + 184} {iy + 60} L{ix + iw} {iy + 68}", stroke=s_or, sw=1.8)

# C2 dataset
x_, w_ = xc["C2"]
ix, iy, iw, ih = card(x_, yc, w_, hc, "purple", "Datasets per condition", ["quality $Q(τ)$: success · tip error ·", "contact force · jerk · time"])
for i, (lab, col, bold) in enumerate([("none", MUTE, False), ("cmd-CBF", "#C08457", False), ("ours", s_pu, True)]):
    cx_ = ix + 34 + i * 70
    for k in range(4):
        R(cx_ - 24 + k * 4, iy + 6 + k * 9, 48, 40, stroke=col, fill="#FFFFFF", r=3, sw=1.4 if bold else 1.1)
    for k in range(3):
        P(f"M{cx_ - 2} {iy + 49 + k * 7} h30", stroke=col, sw=1, extra='stroke-opacity="0.6"')
    T(cx_ + 4, iy + ih - 4, f"$D_{{{lab}}}$", 14.5, 700 if bold else 400, col, "middle")

# C3 observation
x_, w_ = xc["C3"]
ix, iy, iw, ih = card(x_, yc, w_, hc, "blue", "Observation history", ["TCP frame · z-normalized", "4 frames, stride 3 (0.3 s)"])
SEG = [("q", 6, s_te), ("g", 1, "#64748B"), ("τ", 1, "#334155"), ("leg", 3, "#D97706"), ("hole", 3, "#92400E"), ("axis", 3, "#F59E0B"), ("grasp", 3, s_pu)]
cw, x0c = 10.6, ix + 36
xx = x0c
for name, n, col in SEG:
    T(xx + n * cw / 2, iy + 10, name, 10.5, 700, col, "middle")
    xx += n * cw
for r_, lab in enumerate(["$t−9$", "$t−6$", "$t−3$", "$t$"]):
    yy = iy + 16 + r_ * 16
    T(ix + 30, yy + 11, lab, 11.5, 400, SEC, "end")
    xx = x0c
    for name, n, col in SEG:
        for k in range(n):
            R(xx + k * cw + 0.6, yy, cw - 1.2, 12, fill=col, r=1.5, sw=0, extra=f'fill-opacity="{0.45 + 0.18 * r_:.2f}"')
        xx += n * cw
T(ix + iw, iy + ih + 4, "20 dims × 4", 10.5, 700, s_bl, "end")

# C4 policy
x_, w_ = xc["C4"]
ix, iy, iw, ih = card(x_, yc, w_, hc, "blue", "Policy $π_θ$", ["MLP 4×512 (default)", "alt.: 1D U-Net diffusion, DDIM 10"])
cy_ = iy + ih / 2 - 4
layers = [("80", 12, 26), ("512", 14, 66), ("512", 14, 66), ("512", 14, 66), ("512", 14, 66), ("32", 12, 18)]
lxs = [ix + 4 + i * 30 for i in range(len(layers))]
for i in range(len(layers) - 1):
    (_, w1, h1), (_, w2, h2) = layers[i], layers[i + 1]
    poly([(lxs[i] + w1, cy_ - h1 / 2), (lxs[i + 1], cy_ - h2 / 2), (lxs[i + 1], cy_ + h2 / 2), (lxs[i] + w1, cy_ + h1 / 2)], "#BFDBFE", extra='fill-opacity="0.55"')
for i, (lab, w1, h1) in enumerate(layers):
    R(lxs[i], cy_ - h1 / 2, w1, h1, fill=s_bl if 0 < i < 5 else "#93C5FD", r=2, sw=0)
    T(lxs[i] + w1 / 2, cy_ + 33 + (8 if h1 < 60 else 8), lab, 10, 700, SEC, "middle")
cx0 = lxs[-1] + 26
P(f"M{lxs[-1] + 14} {cy_} H{cx0 - 2}", stroke=s_bl, sw=1.4, arrow="blue")
hs = [20, 23, 25, 26, 25, 22, 18, 15, 12, 10, 9, 8, 8, 9, 10, 11]
for i, h_ in enumerate(hs):
    R(cx0 + i * 4.6, cy_ + 13 - h_, 3.4, h_, fill=s_bl if i < 8 else "#BFDBFE", r=0.8, sw=0)
T(cx0 + 37, cy_ + 28, "16 × 2", 10.5, 700, s_bl, "middle")

# C5 executor
x_, w_ = xc["C5"]
ix, iy, iw, ih = card(x_, yc, w_, hc, "blue", "Async executor", ["run first 8 of 16 actions, skip stale", "hand-level → (a) retargeting + IK"])
for i, (lab, col) in enumerate([("obs", s_te), ("infer", s_bl), ("exec", s_pu)]):
    T(ix + 2, iy + 14 + i * 22, lab, 11.5, 700, col)
tx0 = ix + 42
for k in range(16):
    P(f"M{tx0 + k * 10:.1f} {iy + 4} v12", stroke=s_te, sw=1.4)
for j in range(2):
    xs_ = tx0 + j * 8 * 10
    R(xs_, iy + 26, 14, 12, stroke=s_bl, fill="#DBEAFE", r=2, sw=1.1)
    R(xs_ + 14, iy + 48, 8 * 10 - 2, 13, stroke=s_pu, fill="#F3E8FF" if j == 0 else "#E9D5FF", r=2, sw=1.1)
    R(xs_ + 14, iy + 48, 9, 13, fill="url(#hatch)", r=1, sw=0)
    P(f"M{xs_ + 7} {iy + 38} L{xs_ + 16} {iy + 47}", stroke=s_bl, sw=1, dashed=True)
P(f"M{tx0} {iy + ih - 2} H{ix + iw}", stroke=SEC, sw=1, arrow="mute")
T(tx0 + 2, iy + ih - 6, "stale skipped", 10, 400, SEC, italic=True)
T(ix + iw - 4, iy + ih - 6, "$t$", 12, 400, SEC, "end")

flow(xc["C1"][0] + xc["C1"][1], rc, xc["C2"][0], "$τ_i$", "N eps", col=s_pu, arrow="purple")
flow(xc["C2"][0] + xc["C2"][1], rc, xc["C3"][0], "$D_k$", "k = 1..3", col=s_pu, arrow="purple")
flow(xc["C3"][0] + xc["C3"][1], rc, xc["C4"][0], "$O_t$", "4×20", col=s_bl, arrow="blue")
flow(xc["C4"][0] + xc["C4"][1], rc, xc["C5"][0], "$Â_t$", "16×2", col=s_bl, arrow="blue")
# 센서 → 기록기
P(f"M{sx + 22} {yl2 + hl2} V{yc - 2}", stroke=s_sl, sw=2, arrow="slate")
# 정책 → 명령 버스
P(f"M{xc['C5'][0] + xc['C5'][1]} {rc} H1442 V{bus_y} H{bus_x + 6}", stroke=s_bl, sw=2.4, arrow="blue")
O(bus_x, bus_y, 4.6, s_in)
T(1452, 600, "policy  $q_{nom}$ (replaces the operator)", 13, 700, s_bl, "middle", extra='transform="rotate(-90 1452 600)"')

out.append("</svg>")
svg = "\n".join(out)
base_ = os.path.join(HERE, "system_architecture_v3")
with open(base_ + ".svg", "w", encoding="utf-8") as f:
    f.write(svg)
html = (f"<!doctype html><html><head><meta charset='utf-8'><style>@page{{size:{W}px {H}px;margin:0}}"
        f"html,body{{margin:0;padding:0;background:#fff}}svg{{display:block}}</style></head><body>{svg}</body></html>")
with tempfile.TemporaryDirectory() as td:
    hp = os.path.join(td, "fig.html")
    with open(hp, "w", encoding="utf-8") as f:
        f.write(html)
    cmd = ["google-chrome", "--headless=new", "--disable-gpu", "--no-sandbox", "--hide-scrollbars", f"--user-data-dir={td}/prof"]
    subprocess.run(cmd + ["--force-device-scale-factor=2", f"--window-size={W},{H}", f"--screenshot={base_}.png", hp], check=True, capture_output=True)
    subprocess.run(cmd + ["--no-pdf-header-footer", f"--print-to-pdf={base_}.pdf", hp], check=True, capture_output=True)
print("saved", base_ + ".svg/.png/.pdf")
