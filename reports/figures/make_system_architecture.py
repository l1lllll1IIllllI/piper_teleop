"""논문용 전체 아키텍처 그림 (2026-11-17) — SVG 를 만들고 Chrome headless 로 PNG·PDF 로 바꾼다.

    python make_system_architecture.py            # system_architecture.svg / .png / .pdf

글자 배치는 손으로 정한 좌표. 점선 = 아직 구현 안 한 부분 (계획). 최종 원고에서는 PLANNED_STYLE 을 실선으로 바꾸면 됨.
"""
import os
import re
import subprocess
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
W, H = 1600, 1000
FONT = "Liberation Sans, Arial, Helvetica, DejaVu Sans, sans-serif"
TXT, SEC, LINE = "#1F2937", "#4B5563", "#9CA3AF"
C = dict(  # 단계 색: (선·제목, 바탕)
    teal=("#0F766E", "#EEF8F6"), indigo=("#4338CA", "#F0F1FC"), orange=("#C2410C", "#FFF5ED"),
    slate=("#334155", "#F3F5F8"), purple=("#7E22CE", "#F7F0FD"), blue=("#1D4ED8", "#EEF4FE"),
    green=("#15803D", "#EEF8F1"))
DASH = "5 3.5"

out = []


def esc(s):
    return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def rich(s, size):
    """'_{..}' 아래첨자, '^{..}' 위첨자 → tspan (dy 를 px 로 주고 다음 조각에서 되돌림)."""
    parts, pos, shift = [], 0, 0.0
    for m in re.finditer(r"([_^])\{([^}]*)\}", s):
        if m.start() > pos:
            parts.append(f'<tspan dy="{-shift:.2f}">{esc(s[pos:m.start()])}</tspan>' if shift else esc(s[pos:m.start()]))
            shift = 0.0
        d = 0.30 * size if m.group(1) == "_" else -0.36 * size
        parts.append(f'<tspan font-size="{0.72 * size:.1f}" dy="{d - shift:.2f}">{esc(m.group(2))}</tspan>')
        shift = d
        pos = m.end()
    if pos < len(s):
        parts.append(f'<tspan dy="{-shift:.2f}">{esc(s[pos:])}</tspan>' if shift else esc(s[pos:]))
    return "".join(parts)


def T(x, y, s, size=13, w=400, fill=TXT, anchor="start", italic=False, extra=""):
    st = ' font-style="italic"' if italic else ""
    out.append(f'<text x="{x}" y="{y}" font-size="{size}" font-weight="{w}" fill="{fill}" text-anchor="{anchor}"{st} {extra}>{rich(s, size)}</text>')


def R(x, y, w, h, stroke="none", fill="none", r=10, sw=1.4, dashed=False, extra=""):
    d = f' stroke-dasharray="{DASH}"' if dashed else ""
    out.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{r}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"{d} {extra}/>')


def P(d, stroke=TXT, sw=1.6, fill="none", dashed=False, arrow=None, extra=""):
    da = f' stroke-dasharray="{DASH}"' if dashed else ""
    mk = f' marker-end="url(#ah-{arrow})"' if arrow else ""
    out.append(f'<path d="{d}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"{da}{mk} stroke-linecap="round" stroke-linejoin="round" {extra}/>')


def CIRC(x, y, r, fill, stroke="none", sw=1.2, extra=""):
    out.append(f'<circle cx="{x}" cy="{y}" r="{r}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}" {extra}/>')


def stage(x, y, w, h, n, title, col, badge=None, tsize=16.5):
    s, f = C[col]
    R(x, y, w, h, stroke=s, fill=f, r=14, sw=1.6)
    CIRC(x + 26, y + 26, 13, s)
    T(x + 26, y + 31, str(n), 14, 700, "#FFFFFF", "middle")
    T(x + 46, y + 32, title, tsize, 700, s)
    if badge:
        bw = 8 + 7.0 * len(badge)
        R(x + w - bw - 12, y + 13, bw, 24, fill=s, r=12, sw=0)
        T(x + w - bw / 2 - 12, y + 30, badge, 12, 700, "#FFFFFF", "middle")


def bullets(x, y, lines, size=13.2, lh=19, col=TXT):
    for i, s in enumerate(lines):
        c = SEC if s.startswith("  ") else col
        T(x, y + i * lh, s.strip() if not s.startswith("  ") else "   " + s.strip(), size, 400, c, extra='xml:space="preserve"')


def chip(x, y, w, h, col, title, lines, planned=None):
    s, _ = C[col]
    R(x, y, w, h, stroke=s, fill="#FFFFFF", r=9, sw=1.2)
    T(x + 12, y + 20, title, 12.5, 700, s)
    for i, ln in enumerate(lines):
        T(x + 12, y + 40 + i * 18, ln, 12.8)
    if planned:
        yy = y + 45 + len(lines) * 18
        R(x + 7, yy - 13, w - 14, 19, stroke=s, fill="none", r=5, sw=1.0, dashed=True)
        T(x + 12, yy + 1, planned, 12.3, 400, s, italic=True)


# ---------------------------------------------------------------- 정의
out.append(f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" font-family="{FONT}">')
defs = ["<defs>"]
for k, v in dict(dark=TXT, gray=LINE, teal=C["teal"][0], indigo=C["indigo"][0], orange=C["orange"][0], slate=C["slate"][0],
                 purple=C["purple"][0], blue=C["blue"][0], green=C["green"][0]).items():
    defs.append(f'<marker id="ah-{k}" viewBox="0 0 10 10" refX="8.5" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">'
                f'<path d="M0,0.8 L9.5,5 L0,9.2 z" fill="{v}"/></marker>')
defs.append('<pattern id="hatch" width="5" height="5" patternUnits="userSpaceOnUse" patternTransform="rotate(45)">'
            '<line x1="0" y1="0" x2="0" y2="5" stroke="#9CA3AF" stroke-width="1.6"/></pattern>')
defs.append('<linearGradient id="fun" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#FDBA8C" stop-opacity="0.18"/>'
            '<stop offset="1" stop-color="#F97316" stop-opacity="0.38"/></linearGradient>')
defs.append("</defs>")
out += defs
R(0, 0, W, H, fill="#FFFFFF", r=0, sw=0)

# ---------------------------------------------------------------- 띠 (두 단계)
R(6, 8, W - 12, 544, stroke="#E5E7EB", fill="#FCFCFB", r=16, sw=1.2)
R(6, 560, W - 12, 356, stroke="#E5E7EB", fill="#FCFCFB", r=16, sw=1.2)
T(24, 35, "I · Assisted markerless teaching", 15.5, 700, "#374151")
T(272, 35, "demonstration collection with the human in the loop", 14, 400, SEC)
T(24, 588, "II · Learning & autonomous assembly", 15.5, 700, "#374151")

# 범례 (오른쪽 위)
lx = 1052
P(f"M{lx} 30 h26", stroke=TXT, sw=1.6); T(lx + 32, 35, "implemented (simulation)", 12.5, 400, SEC)
P(f"M{lx + 190} 30 h26", stroke=TXT, sw=1.6, dashed=True); T(lx + 222, 35, "planned", 12.5, 400, SEC)
R(lx + 290, 20, 104, 21, fill=C["orange"][0], r=10, sw=0); T(lx + 342, 35, "Contribution A", 11.5, 700, "#FFFFFF", "middle")
R(lx + 402, 20, 104, 21, fill=C["purple"][0], r=10, sw=0); T(lx + 454, 35, "Contribution B", 11.5, 700, "#FFFFFF", "middle")

# ================================================================ ① 추적
x0, y0 = 16, 64
stage(x0, y0, 330, 472, 1, "Markerless bimanual tracking", "teal")
s_teal = C["teal"][0]
# 카메라 (D435i)
R(40, 158, 92, 26, stroke="#111827", fill="#374151", r=7, sw=1)
for cx, rr, cc in [(54, 6, "#111827"), (76, 7.5, "#1F2937"), (100, 6, "#111827"), (119, 4.5, "#4B5563")]:
    CIRC(cx, 171, rr, cc, "#6B7280", 1)
CIRC(76, 171, 3, "#60A5FA")
T(86, 202, "RealSense D435i", 11.5, 700, TXT, "middle")
T(86, 217, "RGB-D + IMU", 11.5, 400, SEC, "middle")
P("M70 226 v20", stroke=s_teal, sw=1.6, arrow="teal"); T(80, 244, "g", 12.5, 700, s_teal, italic=True)
# 시야
P("M132 166 L222 112", stroke=s_teal, sw=1.1, dashed=True); P("M132 176 L222 250", stroke=s_teal, sw=1.1, dashed=True)
out.append('<path d="M132 166 L222 112 L222 250 L132 176 z" fill="#14B8A6" fill-opacity="0.07"/>')
# 사람 (정면, 두 손을 앞으로)
CIRC(272, 128, 15, "#E5E7EB", "#6B7280", 1.2)
P("M244 158 Q272 150 300 158 L304 236 L240 236 z", stroke="#6B7280", sw=1.2, fill="#E5E7EB")
sk = dict(ls=(248, 162), le=(232, 196), lw=(222, 168), rs=(296, 162), re=(312, 196), rw=(322, 168))
P(f"M{sk['ls'][0]} {sk['ls'][1]} L{sk['le'][0]} {sk['le'][1]} L{sk['lw'][0]} {sk['lw'][1]}", stroke=s_teal, sw=2.2)
P(f"M{sk['rs'][0]} {sk['rs'][1]} L{sk['re'][0]} {sk['re'][1]} L{sk['rw'][0]} {sk['rw'][1]}", stroke=s_teal, sw=2.2)
P(f"M{sk['ls'][0]} {sk['ls'][1]} L{sk['rs'][0]} {sk['rs'][1]}", stroke=s_teal, sw=1.4, dashed=True)
for k in sk:
    CIRC(*sk[k], 3.2, "#FFFFFF", s_teal, 1.6)


def hand(cx, cy, flip):
    # 손바닥 + 손가락 5개 (키포인트 점)
    out.append(f'<ellipse cx="{cx}" cy="{cy - 10}" rx="9" ry="10" fill="#CCFBF1" stroke="{s_teal}" stroke-width="1.2"/>')
    for i, (dx, ln) in enumerate([(-8, 10), (-4, 15), (0, 17), (4, 15), (8, 12)]):
        ax = cx + dx * flip
        if i == 0:
            P(f"M{cx - 8 * flip} {cy - 8} L{cx - 15 * flip} {cy - 18}", stroke=s_teal, sw=1.3)
            CIRC(cx - 15 * flip, cy - 18, 1.8, s_teal)
            continue
        P(f"M{ax} {cy - 18} L{ax} {cy - 18 - ln}", stroke=s_teal, sw=1.3)
        CIRC(ax, cy - 18 - ln, 1.8, s_teal); CIRC(ax, cy - 18 - ln / 2, 1.5, s_teal)


hand(222, 168, 1); hand(322, 168, -1)
T(222, 126, "L", 11, 700, s_teal, "middle"); T(322, 126, "R", 11, 700, s_teal, "middle")
bullets(32, 278, ["• RGB 848×480 + aligned depth · 30 Hz",
                  "• 2D keypoints: MediaPipe Hands + Pose",
                  "  swappable backbone (e.g. GEM-X)",
                  "• Palm 3D: depth-plane fit ∩ keypoint ray",
                  "• Rotation: landmarks ⊕ depth normal",
                  "• Camera tilt from IMU gravity",
                  "• Body frame from the shoulder line",
                  "• Outlier rejection · One-Euro filter",
                  "• L / R hand → left / right arm"])
chip(28, 446, 306, 80, "teal", "Output h_{t} @ 30 Hz, per hand", ["p_{palm} ∈ R^{3} · R_{hand} ∈ SO(3) · grip"],
     planned="+ σ_{track}: per-frame tracking uncertainty")

# ================================================================ ② 매핑
x0 = 374
stage(x0, 64, 240, 472, 2, "Human → robot mapping", "indigo", tsize=15)
s_ind = C["indigo"][0]
# g(v) 그래프
gx0, gx1, gy0, gy1 = 410, 590, 214, 124
P(f"M{gx0} {gy0} H{gx1 + 4}", stroke=SEC, sw=1.1, arrow="gray"); P(f"M{gx0} {gy0} V{gy1 - 8}", stroke=SEC, sw=1.1, arrow="gray")
vx = lambda v: gx0 + v / 0.25 * (gx1 - gx0)
gy = lambda g: gy0 + g * (gy1 - gy0)
out.append(f'<path d="M{gx0} {gy0} L{gx0} {gy(0.4)} L{vx(0.03)} {gy(0.4)} L{vx(0.20)} {gy(1)} L{gx1} {gy(1)} L{gx1} {gy0} z" fill="{s_ind}" fill-opacity="0.08"/>')
P(f"M{gx0} {gy(0.4)} L{vx(0.03):.1f} {gy(0.4)} L{vx(0.20):.1f} {gy(1)} L{gx1} {gy(1)}", stroke=s_ind, sw=2.4)
for v in (0.03, 0.20):
    P(f"M{vx(v):.1f} {gy0} v4", stroke=SEC, sw=1); T(vx(v), gy0 + 16, f"{v:.2f}", 10.5, 400, SEC, "middle")
for g in (0.4, 1.0):
    P(f"M{gx0 - 4} {gy(g)} h4", stroke=SEC, sw=1); T(gx0 - 7, gy(g) + 4, f"{g:g}", 10.5, 400, SEC, "end")
T(gx1, gy0 + 30, "hand speed v (m/s)", 11, 400, SEC, "end")
T(gx0 + 6, gy1 - 6, "gain g(v)", 11, 700, s_ind)
T(vx(0.115), gy(0.4) + 26, "fine near · fast far", 10.5, 400, s_ind, "middle", italic=True)
bullets(390, 268, ["• Relative (offset) hand mapping",
                   "• Speed-adaptive gain (PRISM)",
                   "  Δp_{tool} = g(v)·Δp_{hand}",
                   "• Tool-pose target → DLS IK",
                   "• Pose safety · joint limits",
                   "• Streaming 100 Hz servo loop",
                   "• |q̇| ≤ 60°/s, common scaling"])
chip(386, 446, 216, 80, "indigo", "Command bus @ 100 Hz", ["q_{nom}, Δq_{nom} (joint space)", "teleop or policy ⑦ drives it"])

# ================================================================ ③ 깔때기 (핵심 A)
x0 = 654
stage(x0, 64, 556, 472, 3, "Actual-tip-certified insertion funnel", "orange", badge="Contribution A")
s_or = C["orange"][0]


def sub(x, y, w, h, title, lines, size=12.2):
    R(x, y, w, h, stroke=s_or, fill="#FFFFFF", r=9, sw=1.2)
    T(x + 10, y + 21, title, 13, 700, s_or)
    for i, ln in enumerate(lines):
        T(x + 10, y + 42 + i * 18, ln, size)


sub(668, 108, 150, 156, "Speed governor", ["|J_{s}Δq| ≤ v(r)·dt", "15 mm/s for r ≤ 20 mm", "→ 300 mm/s at 60 mm", "direction kept, inner", "guarantee untouched"])
sub(832, 108, 236, 156, "Funnel CBF-QP · 100 Hz", ["min ‖W(Δq − Δq_{nom})‖²  (W: wrist ×)",
                                                    "s.t. ∇h_{i}·Δq ≥ −γ h_{i},  servo box",
                                                    "h_{i}: funnel ρ(a) · tilt ≤ 6° · depth",
                                                    "slide along wall (workspace proj.)",
                                                    "FK check h(q+Δq) → fix / shrink / stop"])
sub(1082, 108, 114, 156, "Servo comp.", ["q_{send} = q_{cmd}", "+ clip(k_{p}e + b)", "e = q_{cmd} − q_{meas}", "b: clipped integral"])
P("M818 186 H830", stroke=s_or, sw=1.8, arrow="orange"); P("M1068 186 H1080", stroke=s_or, sw=1.8, arrow="orange")

# 깔때기 단면 그림
R(668, 274, 262, 192, stroke="#F3D3BC", fill="#FFFFFF", r=9, sw=1.1)
cx, ym, yb = 799, 410, 450
# 상판 (구멍 + 모따기)
out.append(f'<path d="M676 {ym} H{cx - 21} L{cx - 13} {ym + 8} V{yb} H676 z" fill="#E7D3B5" stroke="#A8875A" stroke-width="1.1"/>')
out.append(f'<path d="M922 {ym} H{cx + 21} L{cx + 13} {ym + 8} V{yb} H922 z" fill="#E7D3B5" stroke="#A8875A" stroke-width="1.1"/>')
# 깔때기 장벽 영역
fpts = [(cx - 118, 292), (cx - 58, 350), (cx - 6, ym), (cx - 6, yb), (cx + 6, yb), (cx + 6, ym), (cx + 58, 350), (cx + 118, 292)]
out.append('<path d="M' + " L".join(f"{a} {b}" for a, b in fpts) + f' z" fill="url(#fun)" stroke="none"/>')
P("M" + " L".join(f"{a} {b}" for a, b in fpts[:3]), stroke=s_or, sw=1.8)
P("M" + " L".join(f"{a} {b}" for a, b in fpts[5:]), stroke=s_or, sw=1.8)
P(f"M{cx - 6} {ym} V{yb}", stroke=s_or, sw=1.4, dashed=True); P(f"M{cx + 6} {ym} V{yb}", stroke=s_or, sw=1.4, dashed=True)
P(f"M{cx} 284 V{yb}", stroke="#6B7280", sw=0.9, extra='stroke-dasharray="7 3 2 3"')
T(cx - 6, 300, "ĉ", 12.5, 700, SEC, "end", italic=True)
# 다리: 명령 (점선) · 실제 (실선)
R(cx + 5, 304, 12, 68, stroke=s_or, fill="none", r=3, sw=1.2, dashed=True)
R(cx + 18, 310, 12, 68, stroke="#8B6B3F", fill="#D9B98A", r=3, sw=1.1)
R(cx + 10, 300, 30, 8, stroke="#1F2937", fill="#374151", r=2, sw=0.8)
R(cx + 11, 306, 5, 18, stroke="none", fill="#374151", r=1.5, sw=0); R(cx + 32, 306, 5, 18, stroke="none", fill="#374151", r=1.5, sw=0)
# 손목 카메라 (계획)
R(cx + 44, 292, 18, 11, stroke=s_teal, fill="#CCFBF1", r=2.5, sw=1.1, dashed=True)
P(f"M{cx + 50} 303 L{cx + 2} {ym - 2}", stroke=s_teal, sw=0.9, dashed=True); P(f"M{cx + 58} 303 L{cx + 26} {ym - 2}", stroke=s_teal, sw=0.9, dashed=True)
T(cx + 66, 301, "cam", 10.5, 400, s_teal, italic=True)
CIRC(cx + 11, 372, 3, "#FFFFFF", s_or, 1.5); CIRC(cx + 24, 378, 3, "#1F2937")
P(f"M{cx + 13} 373 L{cx + 21} 377", stroke=TXT, sw=1.1)
T(cx - 2, 370, "cmd", 10.5, 700, s_or, "end")
T(cx + 33, 393, "actual", 10.5, 700, TXT)
T(cx + 40, 380, "ε", 13, 700, TXT, italic=True)
T(678, 402, "ρ(a) = r_{b} + k·a", 11.5, 400, s_or, italic=True)
P(f"M760 397 L{cx - 22} 388", stroke=s_or, sw=0.9)
T(918, 404, "mouth", 10.5, 400, SEC, "end")
T(799, 461, "barrier tube r_{b} inside chamfered hole", 10.5, 400, SEC, "middle")

# 장벽 상태 · 보장 · 기준선
R(944, 274, 252, 192, stroke="#F3D3BC", fill="#FFFFFF", r=9, sw=1.1)
T(956, 296, "Barrier state", 13, 700, s_or)
T(956, 316, "q_{meas}: encoder joints (not q_{cmd})", 12.2)
R(950, 324, 240, 19, stroke=s_teal, fill="none", r=5, sw=1.0, dashed=True)
T(956, 338, "δ, ĉ: wrist-camera tip↔hole pose", 12.2, 400, s_teal, italic=True)
T(956, 366, "Target guarantee", 13, 700, s_or)
T(956, 386, "h(s_{actual}) ≥ 0 at every 10 ms step", 12.2)
T(956, 404, "not just on the commanded tip", 12.2, 400, SEC)
T(956, 432, "Baseline", 13, 700, s_or)
T(956, 451, "command-level CBF-QP (Bloom ToH '26)", 12.2)

# 실제 끝 오차 예산
T(668, 488, "Actual-tip error  ε = Σ sources, each covered by a layer", 12.2, 700, TXT)
segs = [("tracking · mapping", 124, "#FCD9BD", False), ("servo lag / delay", 124, "#F6A36B", False),
        ("in-hand tilt · slip", 116, "#C7EAE4", True), ("DH / calib.", 78, "#C7EAE4", True), ("hole pose", 86, "#C7EAE4", True)]
sx = 668
for name, w_, fc, pl in segs:
    R(sx, 496, w_, 20, stroke=s_teal if pl else s_or, fill=fc, r=4, sw=1.0, dashed=pl)
    T(sx + w_ / 2, 510, name, 11, 700 if not pl else 400, TXT, "middle")
    sx += w_ + 2.5
kx = 668
for fc, lab, pl in [("#FCD9BD", "funnel guides operator", False), ("#F6A36B", "q_{meas} barrier + servo comp. + governor", False),
                    ("#C7EAE4", "wrist camera", True)]:
    R(kx, 520, 11, 11, stroke=s_teal if pl else s_or, fill=fc, r=2, sw=0.9, dashed=pl)
    T(kx + 16, 530, lab, 11, 400, SEC)
    kx += 16 + 6.2 * len(lab) + 14

# ================================================================ ④ 양팔 실행
x0 = 1240
stage(x0, 64, 344, 472, 4, "Bimanual execution · UTTER", "slate")
s_sl = C["slate"][0]
P("M1258 292 H1566", stroke="#CBD5E1", sw=1.4)
# 상판 (뒤집힘) + 구멍
R(1346, 262, 132, 18, stroke="#A8875A", fill="#E7D3B5", r=3, sw=1.2)
R(1352, 280, 10, 12, stroke="#A8875A", fill="#E7D3B5", r=1, sw=1); R(1462, 280, 10, 12, stroke="#A8875A", fill="#E7D3B5", r=1, sw=1)
out.append('<ellipse cx="1462" cy="262" rx="7" ry="2.6" fill="#4B5563"/>')
T(1412, 306, "UTTER tabletop (inverted)", 10.5, 400, SEC, "middle")


def arm(pts, grip):
    for (a, b), (c, d) in zip(pts[:-1], pts[1:]):
        P(f"M{a} {b} L{c} {d}", stroke=s_sl, sw=7.5)
        P(f"M{a} {b} L{c} {d}", stroke="#94A3B8", sw=4.5)
    for p in pts[1:-1]:
        CIRC(*p, 5.2, "#FFFFFF", s_sl, 2)
    gx, gy_ = grip
    P(f"M{gx - 7} {gy_} v12 M{gx + 7} {gy_} v12", stroke="#1F2937", sw=3)


R(1272, 272, 30, 20, stroke=s_sl, fill="#475569", r=3, sw=1)
arm([(1287, 272), (1287, 214), (1334, 184), (1380, 232), (1380, 248)], (1380, 248))
R(1522, 272, 30, 20, stroke=s_sl, fill="#475569", r=3, sw=1)
arm([(1537, 272), (1537, 196), (1494, 160), (1462, 180), (1462, 192)], (1462, 192))
R(1456, 198, 12, 54, stroke="#8B6B3F", fill="#D9B98A", r=3, sw=1.1)   # 다리
P("M1462 254 v5", stroke=s_or, sw=1.4, arrow="orange")
R(1472, 168, 16, 10, stroke=s_teal, fill="#CCFBF1", r=2, sw=1.1, dashed=True)
T(1287, 304, "left: hold", 10.5, 700, s_sl, "middle"); T(1537, 304, "right: insert", 10.5, 700, s_sl, "middle")
T(1482, 150, "wrist cam", 10.5, 400, s_teal, "middle", italic=True)
bullets(1256, 330, ["• 2 × AgileX PiPER, 6-DoF + gripper",
                    "• Left arm presses the tabletop",
                    "• Right arm inserts & screws the leg",
                    "• IKEA UTTER: seat each leg (≈2 turns)",
                    "• Sim: MuJoCo dual-PiPER scene",
                    "• Real: PiPER / Milly arms"])
chip(1252, 446, 320, 80, "slate", "Sensors fed back", ["q_{meas} (encoder) · gripper · wrist torque τ"], planned="wrist RGB camera on the right arm")

# ---------------------------------------------------------------- 위 줄 화살표
P("M346 486 H372", stroke=s_teal, sw=2, arrow="teal")                       # ① → ②
P("M602 486 H620 V186 H666", stroke=s_ind, sw=2, arrow="indigo")            # ② → 명령 버스 → ③
CIRC(646, 186, 4.5, s_ind)
P("M1196 186 H1238", stroke=s_or, sw=2, arrow="orange")                      # ③ → ④
P("M1252 486 H1225 V318 H1198", stroke=s_sl, sw=1.7, arrow="slate")        # ④ → ③ (실측 되먹임)
# 사람 시각 되먹임 (④ → ①)
P("M1412 64 V50 H196 V62", stroke=LINE, sw=1.5, dashed=True, arrow="gray")
R(690, 41, 300, 18, fill="#FCFCFB", r=4, sw=0)
T(840, 54, "visual feedback: operator watches robot & parts", 11.5, 400, SEC, "middle", italic=True)

# ================================================================ ⑤ 데이터셋 (B)
x0, y0 = 1048, 604
stage(x0, y0, 536, 296, 5, "Demonstration dataset", "purple", badge="Contribution B")
s_pu = C["purple"][0]
tx0, tx1 = 1124, 1568
R(1440, 648, 128, 82, fill="#FFF1E6", r=6, sw=0)
for i, (lab, yy, col) in enumerate([("o_{t}", 664, s_teal), ("a_{t}", 690, C["blue"][0]), ("assist", 716, s_or)]):
    T(1064, yy + 4, lab, 12.5, 700, col)
    P(f"M{tx0} {yy} H{tx1}", stroke="#E5E7EB", sw=1.2)
for k in range(0, 31):
    xx = tx0 + 6 + k * 14.4
    P(f"M{xx:.1f} 658 v12", stroke=s_teal, sw=1.6)
    P(f"M{xx:.1f} 684 v12", stroke=C["blue"][0], sw=1.6)
P("M1124 720 C1200 719 1300 721 1440 719 C1452 718 1458 704 1468 705 C1478 706 1482 719 1494 719 "
  "C1504 719 1510 700 1522 701 C1534 702 1538 719 1550 719 L1568 719", stroke=s_or, sw=1.8)
T(1124, 744, "start", 10.5, 400, SEC); T(1504, 744, "near hole → engage", 10.5, 700, s_or, "middle")
bullets(1064, 768, ["o_{t} ∈ R^{17}: q(6) · gripper(1) · wrist τ(1) · leg-axis point(3) ·",
                    "  hole(3) · leg axis(3), TCP frame  (+ wrist RGB, planned)",
                    "a_{t} ∈ R^{7}: Δq(6) + gripper(1) · assist: h_{min}, ‖Δq − Δq_{nom}‖, gov.",
                    "Sources: teleop ④ · public G1 IKEA demos (retargeted)"], size=12.6, lh=18.5)
T(1064, 854, "Quality", 12.5, 700, s_pu)
qx = 1122
for q in ["success", "tip error at mouth", "contact force", "jerk", "time"]:
    w_ = 14 + 6.3 * len(q)
    R(qx, 841, w_, 19, stroke=s_pu, fill="#FFFFFF", r=9.5, sw=1.0); T(qx + w_ / 2, 855, q, 11.5, 400, TXT, "middle")
    qx += w_ + 6
T(1064, 884, "Conditions", 12.5, 700, s_pu)
qx = 1144
for q, bold in [("unassisted", False), ("command-level CBF", False), ("ours: actual-tip funnel", True)]:
    w_ = 16 + 6.4 * len(q)
    R(qx, 871, w_, 20, stroke=s_pu, fill=s_pu if bold else "#FFFFFF", r=10, sw=1.2)
    T(qx + w_ / 2, 885.5, q, 11.8, 700 if bold else 400, "#FFFFFF" if bold else TXT, "middle")
    qx += w_ + 8

# ================================================================ ⑥ 모방학습
x0 = 540
stage(x0, y0, 480, 296, 6, "Imitation learning", "blue")
s_bl = C["blue"][0]
R(560, 676, 66, 50, stroke=s_pu, fill="#F3E8FF", r=8, sw=1.2); T(593, 707, "o_{t}", 15, 700, s_pu, "middle")
P("M626 701 H652", stroke=s_bl, sw=1.8, arrow="blue")
cols = [(672, 4), (712, 5), (752, 5), (792, 4)]
nodes = [[(x, 701 + (i - (n - 1) / 2) * 17) for i in range(n)] for x, n in cols]
for A, B in zip(nodes[:-1], nodes[1:]):
    for a in A:
        for b in B:
            P(f"M{a[0]} {a[1]:.1f} L{b[0]} {b[1]:.1f}", stroke="#BFDBFE", sw=0.8)
for col in nodes:
    for p in col:
        CIRC(p[0], p[1], 5, "#FFFFFF", s_bl, 1.4)
T(732, 760, "MLP / diffusion head", 11.5, 400, SEC, "middle")
P("M806 701 H830", stroke=s_bl, sw=1.8, arrow="blue")
hs = [30, 34, 38, 40, 38, 33, 27, 22, 18, 15, 13, 12, 12, 13, 14, 16]
for i, hh in enumerate(hs):
    xx = 840 + i * 10.5
    R(xx, 724 - hh, 8, hh, fill=s_bl if i < 8 else "#BFDBFE", r=1.5, sw=0)
P("M840 728 H1006", stroke=SEC, sw=1)
T(882, 742, "execute 8", 10.5, 700, s_bl, "middle"); T(966, 742, "predicted 16", 10.5, 400, SEC, "middle")
T(922, 760, "action chunk a_{t:t+H}", 11.5, 400, SEC, "middle")
bullets(556, 788, ["π_{θ}(a_{t:t+H} | o_{t}),  H = 16 frames @ 30 Hz, execute 8",
                   "Heads: MLP · diffusion (DDIM, 10 steps)",
                   "Actions: joint Δq  or  hand-level (tool yaw, grasp)",
                   "  hand-level actions run through the teleop stack ②",
                   "One policy per demo condition ⑤",
                   "→ isolates the effect of assistance on learning"], size=12.8, lh=18.5)

# ================================================================ ⑦ 자율 조립
x0 = 16
stage(x0, y0, 496, 296, 7, "Autonomous assembly", "green")
s_gr = C["green"][0]
T(32, 672, "obs", 11.5, 700, s_teal); T(32, 698, "infer", 11.5, 700, s_bl); T(32, 724, "execute", 11.5, 700, s_gr)
ax0, ax1 = 96, 492
P(f"M{ax0} 740 H{ax1}", stroke=SEC, sw=1.1, arrow="gray"); T(ax1 - 2, 754, "t", 11.5, 400, SEC, "end", italic=True)
for k in range(25):
    xx = ax0 + 6 + k * 15.6
    P(f"M{xx:.1f} 662 v13", stroke=s_teal, sw=1.6)
for j in range(3):
    xs = ax0 + 6 + j * 8 * 15.6
    R(xs, 688, 16, 14, stroke=s_bl, fill="#DBEAFE", r=2.5, sw=1.1)
    P(f"M{xs + 8:.1f} 702 L{xs + 16:.1f} 712", stroke=s_bl, sw=1, dashed=True)
    ex = xs + 16
    R(ex, 714, 8 * 15.6 - 2, 16, stroke=s_gr, fill="#DCFCE7" if j % 2 == 0 else "#BBF7D0", r=2.5, sw=1.1)
    R(ex, 714, 10, 16, stroke="none", fill="url(#hatch)", r=2, sw=0)
T(150, 758, "stale actions skipped", 10.5, 400, SEC, italic=True)
P("M150 750 L124 730", stroke=SEC, sw=0.9)
T(300, 758, "latest chunk replaces the old one", 10.5, 400, SEC, italic=True)
bullets(32, 788, ["q_{target} = q_{meas}(t_{obs}) + Δq_{k}  · async inference (MLP 2.3 ms)",
                  "Same safety stack: pose check · limits · 60°/s",
                  "  + funnel filter ③ kept on at deployment (optional)",
                  "Task: insert → screw each leg to seat (right arm)",
                  "Success: seated · no damage · tilt < 10°",
                  "  · tabletop shift < 10 mm"], size=12.8, lh=18.5)

# ---------------------------------------------------------------- 아래 줄 화살표
P("M1412 536 V602", stroke=s_sl, sw=2, arrow="slate")
T(1422, 584, "logged episodes", 11.5, 700, s_sl)
P("M1048 752 H1022", stroke=s_pu, sw=2, arrow="purple")
P("M540 752 H514", stroke=s_bl, sw=2, arrow="blue")
T(527, 744, "π_{θ}", 11.5, 700, s_bl, "middle")
P("M470 604 V556 H646 V193", stroke=s_gr, sw=2, arrow="green")
T(637, 370, "autonomous mode: π_{θ} drives the command bus", 11.5, 700, s_gr, "middle", extra='transform="rotate(-90 637 370)"')

# ---------------------------------------------------------------- 평가 띠
R(6, 924, W - 12, 68, stroke="#E5E7EB", fill="#FAFAFA", r=14, sw=1.2)
T(24, 954, "Evaluation", 14, 700, "#374151"); T(24, 973, "operators & data", 12, 400, SEC)
ex = 160
for lab, pl in [("Synthetic visual-servo operator", False), ("Replay of real human teleop trajectories", False),
                ("IKEA-ASM human hand motion via GEM-X", True), ("User study with novice operators", True)]:
    w_ = 26 + 6.75 * len(lab)
    R(ex, 941, w_, 34, stroke="#6B7280", fill="#FFFFFF", r=17, sw=1.2, dashed=pl)
    T(ex + w_ / 2, 962.5, lab, 13, 400, TXT, "middle", italic=pl)
    ex += w_ + 12
T(1584, 954, "Metric chain", 13, 700, "#374151", "end")
T(1584, 973, "assist ③ → demo quality ⑤ → policy success ⑦", 12.5, 400, SEC, "end")

out.append("</svg>")
svg = "\n".join(out)
svg_path = os.path.join(HERE, "system_architecture.svg")
with open(svg_path, "w", encoding="utf-8") as f:
    f.write(svg)

# ---------------------------------------------------------------- PNG · PDF (Chrome headless)
html = (f"<!doctype html><html><head><meta charset='utf-8'><style>@page{{size:{W}px {H}px;margin:0}}"
        f"html,body{{margin:0;padding:0;background:#fff}}svg{{display:block}}</style></head><body>{svg}</body></html>")
with tempfile.TemporaryDirectory() as td:
    hp = os.path.join(td, "fig.html")
    with open(hp, "w", encoding="utf-8") as f:
        f.write(html)
    base = ["google-chrome", "--headless=new", "--disable-gpu", "--no-sandbox", "--hide-scrollbars", f"--user-data-dir={td}/prof"]
    subprocess.run(base + ["--force-device-scale-factor=2", f"--window-size={W},{H}",
                           f"--screenshot={os.path.join(HERE, 'system_architecture.png')}", hp], check=True, capture_output=True)
    subprocess.run(base + ["--no-pdf-header-footer", f"--print-to-pdf={os.path.join(HERE, 'system_architecture.pdf')}", hp],
                   check=True, capture_output=True)
print("saved", svg_path, "+ .png .pdf")
