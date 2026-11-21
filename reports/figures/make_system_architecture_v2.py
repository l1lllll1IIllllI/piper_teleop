"""논문용 전체 아키텍처 그림 v2 (2026-11-17) — 신호 흐름 블록도. SVG → Chrome headless 로 PNG·PDF.

    python make_system_architecture_v2.py      # system_architecture_v2.svg / .png / .pdf

양식: 패널 (a)(b)(c), 블록 = [제목 | 기능 1–3 줄 | 회색 띠 = 출력 벡터·차원], 수식은 serif (본문 Times 와 맞춤),
점선 = 아직 구현 안 한 부분. 흐름: (a) 왼→오, (b) 오→왼, (c) 왼→오, (c) 의 정책 출력은 오른쪽 가장자리로 올라가 (b) 입구의 명령 버스로.
수치 출처: piper_teleop/teleop.py·human_tracker.py, casil/casil/teleop_sim/*.py, train_twist_policy.py (hist 4, stride 3, MLP 4×512, chunk 16).
"""
import os
import re
import subprocess
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
W, H = 1360, 1000
SANS = "Liberation Sans, Arial, Helvetica, sans-serif"
SERIF = "Liberation Serif, Times New Roman, DejaVu Serif, serif"
TXT, SEC, LINE, BAND = "#111827", "#4B5563", "#6B7280", "#F1F3F6"
C = dict(teal=("#0F766E", "#E3F3F0"), indigo=("#4338CA", "#E9EAFB"), orange=("#C2410C", "#FDEBDD"),
         slate=("#334155", "#E7EBF0"), purple=("#7E22CE", "#F1E6FC"), blue=("#1D4ED8", "#E3ECFD"))
DASH = "6 4"
out, _cid = [], [0]


# ------------------------------------------------------------------ 글자 (수식: $..$, _{..} ^{..} _x ^x)
def esc(s):
    return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


LETTER = re.compile("[A-Za-zĉÂ\u0307]")


def math_runs(s):
    """수식 문자열 → [(글자, 층(0 본/1 아래/2 위), 기울임)]. 라틴 한 글자·그리스 소문자 = 기울임, 두 글자 이상 단어 = 바로."""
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
                runs.append((word, lvl, len(word.replace("\u0307", "")) == 1))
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
            d = -cur; cur = 0.0
            parts.append(f'<tspan font-family="{SANS}" dy="{d:.2f}">{esc(seg)}</tspan>')
            continue
        for t, lvl, it in math_runs(seg):
            off = {0: 0.0, 1: 0.30 * size, 2: -0.40 * size}[lvl]
            fs = size * 1.06 if lvl == 0 else size * 0.74
            st = ' font-style="italic"' if it else ""
            parts.append(f'<tspan font-family="{SERIF}" font-size="{fs:.1f}"{st} dy="{off - cur:.2f}">{esc(t)}</tspan>')
            cur = off
    return "".join(parts)


def T(x, y, s, size=14, w=400, fill=TXT, anchor="start", italic=False, extra=""):
    st = ' font-style="italic"' if italic else ""
    out.append(f'<text x="{x}" y="{y}" font-size="{size}" font-weight="{w}" fill="{fill}" text-anchor="{anchor}"{st} '
               f'style="white-space:pre" {extra}>{rich(s, size)}</text>')


def R(x, y, w, h, stroke="none", fill="none", r=8, sw=1.4, dashed=False, extra=""):
    d = f' stroke-dasharray="{DASH}"' if dashed else ""
    out.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{r}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"{d} {extra}/>')


def P(d, stroke=LINE, sw=2.0, fill="none", dashed=False, arrow=None, extra=""):
    da = f' stroke-dasharray="{DASH}"' if dashed else ""
    mk = f' marker-end="url(#ah-{arrow})"' if arrow else ""
    out.append(f'<path d="{d}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"{da}{mk} stroke-linecap="round" stroke-linejoin="round" {extra}/>')


def O(x, y, r, fill, stroke="none", sw=1.2):
    out.append(f'<circle cx="{x}" cy="{y}" r="{r}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"/>')


# ------------------------------------------------------------------ 블록
HEAD, LH = 34, 19.5


def card(x, y, w, h, col, title, f=(), o=(), planned=False, icon_h=0):
    """블록: 제목 띠 + 기능 줄 (회색 sans) + 출력 띠 (수식). 반환: 출력 띠 위쪽 y."""
    s, tint = C[col]
    _cid[0] += 1
    cid = f"c{_cid[0]}"
    out.append(f'<clipPath id="{cid}"><rect x="{x}" y="{y}" width="{w}" height="{h}" rx="10"/></clipPath>')
    R(x, y, w, h, fill="#FFFFFF", r=10, sw=0)
    out.append(f'<g clip-path="url(#{cid})">')
    R(x, y, w, HEAD, fill=tint, r=0, sw=0)
    ob = 14 + LH * len(o) if o else 0
    if o:
        R(x, y + h - ob, w, ob, fill=BAND, r=0, sw=0)
        P(f"M{x} {y + h - ob} H{x + w}", stroke="#D9DDE3", sw=1)
    out.append("</g>")
    P(f"M{x} {y + HEAD} H{x + w}", stroke=s, sw=1, extra='stroke-opacity="0.35"')
    R(x, y, w, h, stroke=s, fill="none", r=10, sw=1.6, dashed=planned)
    T(x + 12, y + 23, title, 15.5, 700, s, italic=planned)
    for i, ln in enumerate(f):
        T(x + 12, y + HEAD + icon_h + 21 + i * LH, ln, 14, 400, "#374151")
    for i, ln in enumerate(o):
        T(x + 12, y + h - ob + 20 + i * LH, ln, 14, 400, TXT)
    return y + h - ob


def badge(x, y, text, col):
    s, _ = C[col]
    w = 14 + 7.4 * len(text)
    R(x, y - 16, w, 23, fill=s, r=11.5, sw=0)
    T(x + w / 2, y, text, 12.5, 700, "#FFFFFF", "middle")


def rate(x, y, text):
    w = 12 + 7.0 * len(text)
    R(x, y - 15, w, 21, stroke="#9CA3AF", fill="#FFFFFF", r=10.5, sw=1)
    T(x + w / 2, y, text, 12.5, 700, SEC, "middle")


def panel(y, h, label, title, x=12, w=W - 24, tx=0):
    R(x, y, w, h, stroke="#E2E5EA", fill="#F8F9FB", r=14, sw=1.2)
    T(x + 16 + tx, y + 27, f"({label})", 17, 700, TXT)
    T(x + 46 + tx, y + 27, title, 17, 700, TXT)


# ------------------------------------------------------------------ 머리
out.append(f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" font-family="{SANS}">')
out.append("<defs>")
for k, v in dict(dark=LINE, teal=C["teal"][0], orange=C["orange"][0], slate=C["slate"][0], purple=C["purple"][0],
                 blue=C["blue"][0], indigo=C["indigo"][0]).items():
    out.append(f'<marker id="ah-{k}" viewBox="0 0 10 10" refX="8.6" refY="5" markerWidth="6.5" markerHeight="6.5" orient="auto-start-reverse">'
               f'<path d="M0,0.6 L9.6,5 L0,9.4 z" fill="{v}"/></marker>')
out.append('<linearGradient id="fun" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#FDBA8C" stop-opacity="0.15"/>'
           '<stop offset="1" stop-color="#F97316" stop-opacity="0.40"/></linearGradient>')
out.append("</defs>")
R(0, 0, W, H, fill="#FFFFFF", r=0, sw=0)

# ================================================================== (a) 교시 앞단
panel(12, 250, "a", "Markerless bimanual teleoperation")
rate(386, 39, "camera 30 Hz → robot 100 Hz")
# 범례
lx = 878
P(f"M{lx} 34 h24", stroke=LINE, sw=2); T(lx + 30, 39, "implemented (sim)", 13, 400, SEC)
P(f"M{lx + 160} 34 h24", stroke=LINE, sw=2, dashed=True); T(lx + 190, 39, "planned", 13, 400, SEC)
R(lx + 262, 26, 26, 16, stroke="#D9DDE3", fill=BAND, r=3, sw=1); T(lx + 294, 39, "module output", 13, 400, SEC)

ya, ha, ra = 56, 192, 160
xs_a = [28, 250, 472, 694, 916, 1138]
wa = 194
card(xs_a[0], ya, wa, ha, "teal", "RGB-D sensing", f=["RealSense D435i + IMU"],
     o=["$I_t$: 848×480×3 RGB", "$D_t$: 848×480 depth", "$a_t∈ℝ^3$: IMU gravity"], icon_h=40)
# 아이콘: 카메라 → 두 손
ix, iy = xs_a[0] + 14, ya + HEAD + 8
R(ix, iy + 6, 62, 18, stroke="#111827", fill="#374151", r=5, sw=1)
for cx_, rr in [(ix + 10, 4.2), (ix + 25, 5.2), (ix + 41, 4.2), (ix + 54, 3.2)]:
    O(cx_, iy + 15, rr, "#111827", "#6B7280", 0.9)
O(ix + 25, iy + 15, 2, "#60A5FA")
out.append(f'<path d="M{ix + 62} {iy + 11} L{ix + 120} {iy - 2} L{ix + 120} {iy + 32} L{ix + 62} {iy + 20} z" fill="#14B8A6" fill-opacity="0.10" stroke="none"/>')
P(f"M{ix + 62} {iy + 11} L{ix + 120} {iy - 2}", stroke=C["teal"][0], sw=1, dashed=True)
P(f"M{ix + 62} {iy + 20} L{ix + 120} {iy + 32}", stroke=C["teal"][0], sw=1, dashed=True)


def hand_icon(cx, cy, s=1.0, col=C["teal"][0]):
    out.append(f'<ellipse cx="{cx}" cy="{cy}" rx="{6 * s}" ry="{7 * s}" fill="#CCFBF1" stroke="{col}" stroke-width="1.1"/>')
    for dx, ln in [(-4.5, 7), (-1.5, 9.5), (1.5, 10), (4.5, 8)]:
        P(f"M{cx + dx * s} {cy - 6 * s} v{-ln * s}", stroke=col, sw=1.2)
        O(cx + dx * s, cy - 6 * s - ln * s, 1.3, col)
    P(f"M{cx - 6 * s} {cy - 1 * s} l{-5 * s} {-6 * s}", stroke=col, sw=1.2)
    O(cx - 11 * s, cy - 7 * s, 1.3, col)


hand_icon(ix + 136, iy + 22); hand_icon(ix + 160, iy + 22)
T(ix + 136, iy + 3, "L", 10.5, 700, C["teal"][0], "middle"); T(ix + 160, iy + 3, "R", 10.5, 700, C["teal"][0], "middle")

card(xs_a[1], ya, wa, ha, "teal", "2D keypoints", f=["MediaPipe Hands + Pose", "swappable (e.g. GEM-X)"],
     o=["$u^h∈ℝ^{21×2}$: hand px", "$P^h∈ℝ^{21×3}$: hand 3D", "$u^p∈ℝ^{6×2}$: arm joints"])
card(xs_a[2], ya, wa, ha, "teal", "3D hand state", f=["depth palm-plane fit", "landmarks ⊕ depth normal"],
     o=["$p^c∈ℝ^3$: palm (camera)", "$R^c∈$ SO(3): hand frame", "$γ∈ℝ$: grip ratio"])
card(xs_a[3], ya, wa, ha, "teal", "Body frame & filter", f=["IMU tilt · shoulder yaw", "outlier reject · One-Euro"],
     o=["$h_t=(p,R,γ)$, body frame", "per hand (L, R)"])
card(xs_a[4], ya, wa, ha, "indigo", "Retargeting", f=["PRISM gain $g(v)∈[0.4,1]$", "twist & grip mapping"],
     o=["$Δp_{tool}=g(v)Δp_{hand}$", "$T^*_{tool}∈$ SE(3)", "$g_{cmd}∈${0, 1}"])
card(xs_a[5], ya, wa, ha, "indigo", "IK & streaming", f=["DLS IK · pose safety", "100 Hz · |$q̇$| ≤ 60°/s"],
     o=["$q_{nom}, Δq_{nom}∈ℝ^6$", "per arm, 100 Hz"])
for a, b in zip(xs_a[:-1], xs_a[1:]):
    P(f"M{a + wa} {ra} H{b - 2}", stroke=LINE, sw=2, arrow="dark")

# ================================================================== (b) 깔때기
panel(274, 416, "b", "Actual-tip-certified insertion funnel")
badge(388, 301, "Contribution A", "orange")
rate(518, 301, "100 Hz")
T(1222, 300, "command bus ← teleop (a) or policy (c)", 13, 400, SEC, "end", italic=True)
yb, hb, rb = 316, 186, 408
xb = dict(B1=(1138, 194), B2=(862, 250), B3=(640, 196), B4=(444, 170))
card(*[xb["B1"][0], yb, xb["B1"][1], hb], "orange", "Speed governor", f=["tip–mouth dist. $r=‖s−m‖$", "$v(r)$: 15 → 300 mm/s", "(20 → 60 mm)"],
     o=["$Δq_{gov}=κ(r)Δq_{nom}$", "$κ≤1$, direction kept"])
card(xb["B2"][0], yb, xb["B2"][1], hb, "orange", "Funnel CBF-QP", f=["min$_{Δq}$ $‖W(Δq−Δq_{gov})‖^2$", "s.t.  $∇h_i(q_{meas})Δq≥−γh_i$", "|$Δq$| ≤ $Δq_{max}$  (servo box)"],
     o=["$Δq^*∈ℝ^6$  (exact QP)", "$W$: wrist joints penalized"])
card(xb["B3"][0], yb, xb["B3"][1], hb, "orange", "Slide & FK check", f=["slide along funnel wall", "verify $h_i(q+Δq^*)≥0$", "else fix / shrink / stop"],
     o=["$q_{cmd}←q_{cmd}+Δq^*$"])
card(xb["B4"][0], yb, xb["B4"][1], hb, "orange", "Servo comp.", f=["$e=q_{cmd}−q_{meas}$", "$b←$ clip$(b+k_ie\\,dt)$".replace("\\,", " ")],
     o=["$q_{send}=q_{cmd}$", "+ clip$(k_pe+b)$"])
for k1, k2 in [("B1", "B2"), ("B2", "B3"), ("B3", "B4")]:
    P(f"M{xb[k1][0]} {rb} H{xb[k2][0] + xb[k2][1] + 2}", stroke=C["orange"][0], sw=2, arrow="orange")

# 로봇
rx, ry, rw, rh = 28, 316, 388, 360
card(rx, ry, rw, rh, "slate", "Bimanual robot · IKEA UTTER", f=["left: press tabletop · right: insert → screw", "MuJoCo sim · real PiPER (+ Milly)"],
     o=["$q_{meas}∈ℝ^6$ (encoder), $g_{meas}$, $τ_w$", "wrist RGB  (planned)"], icon_h=180)
s_sl, s_or, s_te = C["slate"][0], C["orange"][0], C["teal"][0]
out.append(f'<g transform="translate({rx + 22} {ry + HEAD + 8}) scale(1.12)">')
P("M0 150 H306", stroke="#CBD5E1", sw=1.4)
R(92, 118, 132, 18, stroke="#A8875A", fill="#E7D3B5", r=3, sw=1.2)
R(98, 136, 10, 14, stroke="#A8875A", fill="#E7D3B5", r=1, sw=1); R(208, 136, 10, 14, stroke="#A8875A", fill="#E7D3B5", r=1, sw=1)
out.append('<ellipse cx="208" cy="118" rx="7" ry="2.6" fill="#4B5563"/>')


def arm(pts, grip):
    for (a, b), (c, d) in zip(pts[:-1], pts[1:]):
        P(f"M{a} {b} L{c} {d}", stroke=s_sl, sw=8)
        P(f"M{a} {b} L{c} {d}", stroke="#94A3B8", sw=4.8)
    for p_ in pts[1:-1]:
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
T(212, 22, "wrist cam", 11, 400, s_te, "end", italic=True)
out.append("</g>")

# q_send → 로봇, 실측 되먹임, 손목 카메라
P(f"M{xb['B4'][0]} {rb} H{rx + rw + 2}", stroke=s_or, sw=2, arrow="orange")
yq = 516
P(f"M{rx + rw} 650 H430 V{yq} H{xb['B2'][0] + 125}", stroke=s_sl, sw=1.8)
for xx in (xb["B4"][0] + 85, xb["B3"][0] + 98, xb["B2"][0] + 125):
    P(f"M{xx} {yq} V{yb + hb + 3}", stroke=s_sl, sw=1.8, arrow="slate")
    O(xx, yq, 3, s_sl)
T(452, 534, "$q_{meas}$  encoder feedback", 13.5, 700, s_sl)
# 손목 카메라 상대 자세 (계획)
bx5, by5, bw5, bh5 = 444, 552, 256, 124
card(bx5, by5, bw5, bh5, "teal", "Wrist-cam relative pose", f=["leg tip + hole in one view", "encoder-invisible errors"],
     o=["$δ∈ℝ^3$ tip offset, $ĉ∈ℝ^3$ hole axis"], planned=True)
P(f"M{rx + rw} 668 H{bx5 - 2}", stroke=s_te, sw=1.8, dashed=True, arrow="teal")
P(f"M{bx5 + bw5} 600 H714 V532 H1062 V{yb + hb + 3}", stroke=s_te, sw=1.8, dashed=True, arrow="teal")
T(1070, 530, "$δ, ĉ$", 14, 400, s_te)

# 장벽 그림 + 식
ix0, iy0, iw, ih = 724, 552, 608, 124
R(ix0, iy0, iw, ih, stroke="#F1C9AB", fill="#FFFFFF", r=10, sw=1.3)
cx, ym, yb2 = 830, 638, 670
out.append(f'<path d="M{ix0 + 10} {ym} H{cx - 16} L{cx - 9} {ym + 7} V{yb2} H{ix0 + 10} z" fill="#E7D3B5" stroke="#A8875A" stroke-width="1"/>')
out.append(f'<path d="M{cx + 96} {ym} H{cx + 16} L{cx + 9} {ym + 7} V{yb2} H{cx + 96} z" fill="#E7D3B5" stroke="#A8875A" stroke-width="1"/>')
fp = [(cx - 88, 560), (cx - 40, 600), (cx - 4, ym), (cx - 4, yb2), (cx + 4, yb2), (cx + 4, ym), (cx + 40, 600), (cx + 88, 560)]
out.append('<path d="M' + " L".join(f"{a} {b}" for a, b in fp) + ' z" fill="url(#fun)"/>')
P("M" + " L".join(f"{a} {b}" for a, b in fp[:3]), stroke=s_or, sw=1.8)
P("M" + " L".join(f"{a} {b}" for a, b in fp[5:]), stroke=s_or, sw=1.8)
P(f"M{cx - 4} {ym} V{yb2} M{cx + 4} {ym} V{yb2}", stroke=s_or, sw=1.2, dashed=True)
P(f"M{cx} 558 V{yb2}", stroke="#6B7280", sw=0.9, extra='stroke-dasharray="6 3 2 3"')
R(cx + 1, 562, 9, 46, stroke=s_or, fill="none", r=2, sw=1.1, dashed=True)          # 명령 다리
R(cx + 12, 566, 9, 47, stroke="#8B6B3F", fill="#D9B98A", r=2, sw=1)               # 실제 다리
O(cx + 5.5, 608, 2.6, "#FFFFFF", s_or, 1.4); O(cx + 16.5, 613, 2.6, "#1F2937")
T(cx - 6, 572, "$ĉ$", 14, 400, SEC, "end")
T(cx - 5, 606, "cmd", 11.5, 700, s_or, "end")
T(cx + 25, 626, "actual", 11.5, 700, TXT)
T(cx + 24, 606, "$ε$", 15, 400, TXT)
T(cx + 94, 633, "mouth", 11.5, 400, SEC, "end")
T(ix0 + 12, 582, "$ρ(a)$", 14, 400, s_or)
ex = 948
T(ex, 573, "Barriers on the actual leg tip (at $q_{meas}$)", 14, 700, s_or)
T(ex, 596, "$s(q)=p(q)+R(q)o_{tip}+δ$", 14)
T(ex, 617, "$h_f=(ρ(a)^2−‖s_{xy}−ĉ_{xy}‖^2)/r_b$,  $ρ=r_b+ka$", 14)
T(ex, 638, "$h_θ=$ sin$^2θ_{max}−‖u_{xy}‖^2$,  $θ_{max}=6°$", 14)
T(ex, 659, "$h_d=a+d_{max}$,  $a=s_z−z_m$", 14)

# 명령 버스: (a) → B1, (c) → 오른쪽 가장자리 → 버스
P(f"M1235 {ya + ha} V{yb - 2}", stroke=C["indigo"][0], sw=2.2, arrow="indigo")
O(1235, 292, 4.5, C["indigo"][0])

# ================================================================== (c) 학습
panel(702, 286, "c", "Learning from assisted demonstrations", tx=40)
badge(448, 729, "Contribution B", "purple")
rate(580, 729, "obs 30 Hz · exec 100 Hz")
yc, hc, rc = 744, 230, 856
xc = [(28, 214), (266, 214), (504, 250), (778, 250), (1052, 280)]
card(xc[0][0], yc, xc[0][1], hc, "purple", "Demo logger", f=["30 Hz, synchronized", "conditions $k$:", "none · cmd-CBF · ours"],
     o=["$τ$ = {($o_t, a_t, m_t$)}$_{t=1}^{T}$", "$m_t$: assist trace"])
card(xc[1][0], yc, xc[1][1], hc, "purple", "Dataset & quality", f=["quality $Q(τ)$: success,", "tip error at mouth $ε_m$,", "contact force, jerk, time"],
     o=["$D_k$ = {$τ_i$}$_{i=1}^{N}$ per $k$", "+ public G1 IKEA demos"])
card(xc[2][0], yc, xc[2][1], hc, "blue", "Observation $o_t∈ℝ^{20}$", f=["$q$ 6 · $g$ 1 · $τ_w$ 1  (proprio.)", "leg pt 3 · hole 3 · leg axis 3", "grasp state 3  (TCP frame)"],
     o=["$O_t=[o_{t−9},o_{t−6},o_{t−3},o_t]$", "$∈ℝ^{4×20}$, z-normalized"])
card(xc[3][0], yc, xc[3][1], hc, "blue", "Policy $π_θ$", f=["MLP 4×512  (default)", "or 1D U-Net diffusion, DDIM 10"],
     o=["$Â_t∈ℝ^{16×2}$: ($Δψ_k$, grasp$_k$)", "or $ℝ^{16×7}$: ($Δq_k$, grip$_k$)"], icon_h=52)
# 정책 아이콘: 망 → 행동 묶음
nx0, ny0 = xc[3][0] + 22, yc + HEAD + 24
cols = [(nx0, 3), (nx0 + 26, 4), (nx0 + 52, 4), (nx0 + 78, 3)]
nodes = [[(x_, ny0 + (i - (n - 1) / 2) * 11) for i in range(n)] for x_, n in cols]
for A_, B_ in zip(nodes[:-1], nodes[1:]):
    for a_ in A_:
        for b_ in B_:
            P(f"M{a_[0]} {a_[1]:.1f} L{b_[0]} {b_[1]:.1f}", stroke="#BFDBFE", sw=0.8)
for col_ in nodes:
    for p_ in col_:
        O(p_[0], p_[1], 3.6, "#FFFFFF", C["blue"][0], 1.2)
P(f"M{nx0 + 90} {ny0} H{nx0 + 108}", stroke=C["blue"][0], sw=1.6, arrow="blue")
hs = [20, 23, 25, 26, 25, 22, 18, 15, 12, 10, 9, 8, 8, 9, 10, 11]
for i, hh in enumerate(hs):
    R(nx0 + 116 + i * 7, ny0 + 14 - hh, 5, hh, fill=C["blue"][0] if i < 8 else "#BFDBFE", r=1, sw=0)
T(nx0 + 116 + 28, ny0 + 28, "exec 8", 11, 700, C["blue"][0], "middle"); T(nx0 + 116 + 84, ny0 + 28, "of 16", 11, 400, SEC, "middle")
card(xc[4][0], yc, xc[4][1], hc, "blue", "Async executor", f=["execute 8 of 16, skip stale", "hand-level → retargeting + IK", "joint: $q_{tgt}=q_{meas}(t_{obs})+Δq_k$"],
     o=["$q_{nom}$ → command bus (b)", "same safety stack (+ funnel)"])
for (a, aw), (b, _) in zip(xc[:-1], xc[1:]):
    P(f"M{a + aw} {rc} H{b - 2}", stroke=LINE, sw=2, arrow="dark")
# 로봇 → 기록기, 정책 → 명령 버스
P(f"M{rx + 22} {ry + rh} V{yc - 2}", stroke=s_sl, sw=2, arrow="slate")
P(f"M{xc[4][0] + xc[4][1]} {rc} H1352 V292 H1241", stroke=C["blue"][0], sw=2.2, arrow="blue")
T(1346, 600, "policy actions", 13, 700, C["blue"][0], "middle", extra='transform="rotate(-90 1346 600)"')

out.append("</svg>")
svg = "\n".join(out)
base = os.path.join(HERE, "system_architecture_v2")
with open(base + ".svg", "w", encoding="utf-8") as f:
    f.write(svg)
html = (f"<!doctype html><html><head><meta charset='utf-8'><style>@page{{size:{W}px {H}px;margin:0}}"
        f"html,body{{margin:0;padding:0;background:#fff}}svg{{display:block}}</style></head><body>{svg}</body></html>")
with tempfile.TemporaryDirectory() as td:
    hp = os.path.join(td, "fig.html")
    with open(hp, "w", encoding="utf-8") as f:
        f.write(html)
    cmd = ["google-chrome", "--headless=new", "--disable-gpu", "--no-sandbox", "--hide-scrollbars", f"--user-data-dir={td}/prof"]
    subprocess.run(cmd + ["--force-device-scale-factor=2", f"--window-size={W},{H}", f"--screenshot={base}.png", hp], check=True, capture_output=True)
    subprocess.run(cmd + ["--no-pdf-header-footer", f"--print-to-pdf={base}.pdf", hp], check=True, capture_output=True)
print("saved", base + ".svg/.png/.pdf")
