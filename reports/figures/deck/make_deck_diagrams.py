"""발표·논문용 수식·도식 그림 (2026-11-17). SVG → Chrome headless → PNG(2×)·PDF.

    python make_deck_diagrams.py
출력: eq_cbf, geom_cbf, eq_actual, geom_actual, il_rl (각 .svg/.png/.pdf)
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import svgkit as K  # noqa: E402
from svgkit import O, P, R, T, poly  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
OR, BL, TE, PU, SL = "#C2410C", "#1D4ED8", "#0F766E", "#7E22CE", "#334155"
TXT, SEC = K.TXT, K.SEC
COLS = dict(dark=K.LINE, orange=OR, blue=BL, teal=TE, purple=PU, slate=SL, mute=K.MUTE)


def start(W, H, bg="#FFFFFF"):
    K.reset(); K.defs(COLS); R(0, 0, W, H, fill=bg, r=0, sw=0)


# ================================================================== 1. CBF-QP 유도 수식
def eq_panel(name, rows, W=980, lh=66, title=None):
    H = 24 + (40 if title else 0) + lh * len(rows)
    start(W, H)
    y = 20
    if title:
        T(18, y + 18, title, 19, 700, OR); y += 40
    for tag, label, eq, note in rows:
        R(10, y + 2, W - 20, lh - 8, fill="#FAFAF9", r=8, sw=0)
        T(22, y + 24, tag, 15, 700, OR)
        T(64, y + 22, label, 14, 700, SEC)
        T(64, y + 50, eq, 21, 400, TXT)
        if note:
            T(W - 20, y + 22, note, 13, 400, SEC, "end", italic=True)
        y += lh
    K.render(os.path.join(HERE, name), W, H)


eq_panel("eq_cbf", [
    ("(1)", "Safe set on the leg tip  $s(q)=p(q)+R(q)o_{tip}$", "$h_f(q)=(ρ(a)^2−‖s_{xy}−ĉ_{xy}‖^2)/r_b$,   $a=s_z−z_m$,   $ρ(a)=r_b+k·a$", "funnel; + tilt $h_θ$, depth $h_d$"),
    ("(2)", "Continuous-time CBF condition (forward invariance of {h ≥ 0})", "$dh_i/dt=∇h_i(q)q̇ ≥ −α h_i(q)$", "α > 0"),
    ("(3)", "Discrete time, 100 Hz command step  $q_{k+1}=q_k+Δq$", "$h_i(q_k+Δq) ≥ (1−γ)h_i(q_k)$,   $γ=αΔt∈(0,1]$", "h ≥ 0 stays ≥ 0"),
    ("(4)", "First-order expansion of (3)", "$h_i(q+Δq)≈h_i(q)+∇h_i(q)Δq$   ⇒   $∇h_i(q)Δq ≥ −γh_i(q)$", "linear in Δq"),
    ("(5)", "Minimally invasive QP (closest to the operator's step)", "$Δq^*=$ arg min $‖W(Δq−Δq_{nom})‖^2$  s.t.  $AΔq ≥ b$,  |$Δq$| ≤ $Δq_{max}$", "$A=[∇h_i]$, $b=[−γh_i]$"),
    ("(6)", "One active barrier: KKT closed form", "$Δq^*=Δq_{nom}+λ W^{−2}∇h^T$,   $λ$ = max(0, ($−γh−∇hΔq_{nom}$) / ($∇h W^{−2}∇h^T$))", "projection in W-metric"),
    ("(7)", "Barrier gradient through the leg-tip Jacobian", "$∇h_f=(2/r_b)(ρρ'J_z−(s_{xy}−ĉ_{xy})^TJ_{xy})$,   $J=J_p−[R o_{tip}]_×J_ω$", "$J∈ℝ^{3×6}$"),
    ("(8)", "Exact FK check (linearization error)", "if  $h_i(FK(q+Δq^*))<(1−γ)h_i(q)$:  re-solve ×3 → shrink → $Δq=0$", "Δq = 0 always feasible"),
], title="Funnel CBF-QP — derivation")

eq_panel("eq_actual", [
    ("(9)", "Where the leg tip really is", "$s_{act}=s(q_{cmd})+e_{servo}+e_{in-hand}$,    ‖$s_{act}−s(q_{cmd})$‖ ≤ $ε(v)$", "ε grows with speed"),
    ("(10)", "Command-level fixtures certify the wrong point", "$h(s(q_{cmd}))≥0$   ⇏   $h(s_{act})≥0$", "[Bloom'26]"),
    ("(11)", "Ours ①: evaluate barriers at the measured state, add camera offset", "$s=p(q_{meas})+R(q_{meas})o_{tip}+δ$,   $δ$ = wrist-cam (tip − hole) correction", "removes $e_{servo}$, $e_{in-hand}$"),
    ("(12)", "Ours ②: shrink the funnel by the residual budget ε", "$ρ_ε(a)=ρ(a−ε)−ε$   ⇒   $h_{ε}(s)≥0$ and ‖$s_{act}−s$‖ ≤ $ε$  ⇒  $h(s_{act})≥0$", "robust (ISSf-type) margin"),
    ("(13)", "Speed schedule from the budget  ($ε(v)≈ε_0+τv$)", "$r_{cmd}+ε_0+τv+e_ĉ ≤ w$   ⇒   $v ≤ (w−r_{cmd}−ε_0−e_ĉ)/τ$", "w: acceptance width"),
], title="From commanded tip to actual tip")


# ================================================================== 2. 깔때기·QP 기하 그림
def geom_cbf():
    W, H = 860, 400
    start(W, H)
    # (a) 깔때기 단면
    T(16, 26, "(a) Funnel barrier on the leg tip", 17, 700, TXT)
    cx, ym, yb = 220, 300, 360
    poly([(40, ym), (cx - 22, ym), (cx - 12, ym + 10), (cx - 12, yb), (40, yb)], "#E7D3B5", "#A8875A", 1.1)
    poly([(400, ym), (cx + 22, ym), (cx + 12, ym + 10), (cx + 12, yb), (400, yb)], "#E7D3B5", "#A8875A", 1.1)
    fp = [(cx - 170, 70), (cx - 70, 180), (cx - 6, ym), (cx - 6, yb), (cx + 6, yb), (cx + 6, ym), (cx + 70, 180), (cx + 170, 70)]
    poly(fp, "url(#fun)")
    P(f"M{cx - 170} 70 L{cx - 70} 180 L{cx - 6} {ym} V{yb} M{cx + 170} 70 L{cx + 70} 180 L{cx + 6} {ym} V{yb}", stroke=OR, sw=2.2)
    P(f"M{cx} 50 V{yb}", stroke="#6B7280", sw=1, extra='stroke-dasharray="7 3 2 3"')
    T(cx + 6, 58, "$ĉ$", 18, 400, SEC)
    # 치수
    P(f"M{cx + 6} {yb + 18} H{cx - 6}", stroke=TXT, sw=1)
    T(cx + 14, yb + 24, "$2r_b$", 15)
    P(f"M{cx + 110} 180 V{ym}", stroke=TXT, sw=1, arrow="dark"); P(f"M{cx + 110} {ym} V180", stroke=TXT, sw=1, arrow="dark")
    T(cx + 118, 245, "$H$", 15)
    T(26, 222, "$ρ(a)=r_b+ka$", 16, 400, OR)
    P(f"M118 214 L{cx - 58} 204", stroke=OR, sw=1)
    T(cx - 150, 60, "bowl (slope k_top)", 13, 400, SEC)
    T(408, ym - 6, "mouth $z_m$", 14, 400, SEC, "end")
    # 다리 끝
    R(cx + 16, 150, 16, 86, stroke="#8B6B3F", fill="#D9B98A", r=3, sw=1.2)
    O(cx + 24, 236, 4.5, TXT)
    P(f"M{cx + 24} 236 H{cx}", stroke=TE, sw=1.4, dashed=True)
    T(cx + 34, 232, "$s(q)$", 16)
    T(cx - 8, 232, "$‖s_{xy}−ĉ_{xy}‖$", 13, 400, TE, "end")
    P(f"M{cx + 24} 242 V{ym}", stroke=TE, sw=1, dashed=True); T(cx + 30, 280, "$a$", 16, 400, TE)
    # (b) QP 투영
    T(450, 26, "(b) Minimally invasive projection (Δq-space)", 17, 700, TXT)
    ox, oy = 640, 250
    L1, L2 = (470, 380), (800, 70)
    dx, dy = L2[0] - L1[0], L2[1] - L1[1]
    n = math.hypot(dx, dy)
    nx, ny = -dy / n, dx / n
    poly([L2, (850, 70), (850, 390), (470, 390), L1], OR, extra='fill-opacity="0.12"')
    P(f"M{L1[0]} {L1[1]} L{L2[0]} {L2[1]}", stroke=OR, sw=2.4)
    T(792, 58, "$∇hΔq=−γh$", 15, 400, OR, "end")
    T(760, 360, "safe:  $∇hΔq ≥ −γh$", 15, 400, OR, "end")
    G = (560, 140)
    dist = (G[0] - L1[0]) * nx + (G[1] - L1[1]) * ny
    Ps = (G[0] - dist * nx, G[1] - dist * ny)
    out_ell = f'<ellipse cx="{G[0]}" cy="{G[1]}" rx="{abs(dist) * 1.25:.1f}" ry="{abs(dist) * 0.82:.1f}" transform="rotate(-25 {G[0]} {G[1]})" fill="none" stroke="{SEC}" stroke-width="1.2" stroke-dasharray="4 3"/>'
    K.out.append(out_ell)
    R(ox - 110, oy - 95, 220, 190, stroke=SEC, fill="none", r=2, sw=1.2, dashed=True)
    T(ox + 106, oy + 88, "|Δq| ≤ Δq_max", 13, 400, SEC, "end")
    P(f"M{G[0]} {G[1]} L{Ps[0]:.1f} {Ps[1]:.1f}", stroke=TXT, sw=1.8, arrow="dark")
    O(*G, 6, "#FFFFFF", TXT, 2); O(*Ps, 6.5, OR)
    T(G[0] - 12, G[1] - 14, "$Δq_{nom}$ (operator)", 15, 400, TXT, "end")
    T(Ps[0] + 12, Ps[1] + 22, "$Δq^*$", 17, 400, OR)
    T(G[0] - 80, G[1] - 64, "$‖W(Δq−Δq_{nom})‖$ level set", 13, 400, SEC)
    O(ox, oy, 3, SEC); T(ox + 6, oy + 16, "0", 13, 400, SEC)
    K.render(os.path.join(HERE, "geom_cbf"), W, H)


def geom_actual():
    W, H = 1040, 360
    start(W, H)
    T(16, 26, "(a) Command-level vs actual-tip certification", 17, 700, TXT)

    def funnel(cx, top, ym, yb, shrink=False):
        poly([(cx - 150, ym), (cx - 20, ym), (cx - 11, ym + 9), (cx - 11, yb), (cx - 150, yb)], "#E7D3B5", "#A8875A", 1)
        poly([(cx + 150, ym), (cx + 20, ym), (cx + 11, ym + 9), (cx + 11, yb), (cx + 150, yb)], "#E7D3B5", "#A8875A", 1)
        fp = [(cx - 120, top), (cx - 6, ym), (cx - 6, yb), (cx + 6, yb), (cx + 6, ym), (cx + 120, top)]
        poly(fp, "url(#fun)")
        P(f"M{cx - 120} {top} L{cx - 6} {ym} V{yb} M{cx + 120} {top} L{cx + 6} {ym} V{yb}", stroke=OR, sw=2)
        if shrink:
            P(f"M{cx - 100} {top + 4} L{cx - 2} {ym - 10} V{yb} M{cx + 100} {top + 4} L{cx + 2} {ym - 10} V{yb}", stroke=BL, sw=1.6, dashed=True)

    funnel(150, 80, 250, 310)
    R(150 - 3, 120, 12, 120, stroke=OR, fill="none", r=2, sw=1.4, dashed=True); O(153, 246, 4, "#FFFFFF", OR, 1.6)
    R(170, 126, 12, 112, stroke="#8B6B3F", fill="#D9B98A", r=2, sw=1.1, extra='transform="rotate(-5 176 238)"'); O(178, 241, 4, TXT)
    P("M157 246 L174 242", stroke=TXT, sw=1.2); T(186, 232, "$ε$", 17)
    T(150, 60, "certified: $s(q_{cmd})$", 15, 400, OR, "middle")
    T(150, 336, "actual tip hits the chamfer  ✗", 14, 700, "#B91C1C", "middle")
    funnel(420, 80, 250, 310, shrink=True)
    R(416, 128, 12, 118, stroke="#8B6B3F", fill="#D9B98A", r=2, sw=1.1); O(422, 252, 4, TXT)
    T(420, 60, "certified: $s(q_{meas})+δ$ in $ρ_ε$", 15, 400, BL, "middle")
    T(420, 336, "actual tip inside the tube  ✓", 14, 700, "#15803D", "middle")
    T(512, 118, "$ρ_ε$", 16, 400, BL)
    # (b) 오차 예산 막대
    T(590, 26, "(b) Error budget", 17, 700, TXT)
    segs = [("$e_{track}$", 30, "#FDE7D6", OR, "funnel guides operator"), ("$e_{servo}$", 46, "#F6A36B", OR, "$q_{meas}$ barrier, comp., governor"),
            ("$e_{in-hand}$", 34, "#C7EAE4", TE, "wrist camera $δ$"), ("$e_{DH}$", 26, "#C7EAE4", TE, "wrist camera $δ$"), ("$e_{hole}$", 30, "#C7EAE4", TE, "wrist camera $ĉ$")]
    y = 56
    for name, wv, fc, sc, how in segs:
        R(600, y, wv * 2.6, 34, stroke=sc, fill=fc, r=5, sw=1.2, dashed=(sc == TE))
        T(608, y + 23, name, 15, 400, TXT)
        T(600 + wv * 2.6 + 10, y + 23, how, 14, 400, SEC)
        y += 46
    T(600, y + 18, "encoder-visible → $q_{meas}$;  encoder-invisible → camera", 14, 400, SEC, italic=True)
    K.render(os.path.join(HERE, "geom_actual"), W, H)


# ================================================================== 3. 모방학습 vs 강화학습 구조
def il_rl():
    W, H = 1180, 560
    start(W, H)

    def box(x, y, w, h, title, sub, col, fill="#FFFFFF", dashed=False):
        R(x, y, w, h, stroke=col, fill=fill, r=10, sw=1.8, dashed=dashed)
        T(x + w / 2, y + 26, title, 15.5, 700, col, "middle")
        for i, s in enumerate(sub):
            T(x + w / 2, y + 48 + i * 19, s, 13.5, 400, SEC, "middle")

    def arr(x1, y1, x2, y2, col=K.LINE, lab=None, dy=-8):
        P(f"M{x1} {y1} L{x2} {y2}", stroke=col, sw=2, arrow="dark")
        if lab:
            T((x1 + x2) / 2, min(y1, y2) + dy, lab, 13.5, 400, TXT, "middle")

    rows = [(20, "Imitation learning (this work)", PU), (200, "Reinforcement learning", BL), (380, "Residual RL on top of BC  (ResiP, Sha'26 copilot)", TE)]
    for y, lab, col in rows:
        R(10, y, W - 20, 168, fill="#F8F9FB", stroke="#E2E5EA", r=12, sw=1.2)
        T(26, y + 26, lab, 16.5, 700, col)
    # IL
    y0 = 58
    box(30, y0, 210, 100, "Assisted teleop", ["camera + funnel CBF", "human in the loop"], PU)
    arr(240, y0 + 50, 300, y0 + 50, lab="$τ=(o_t,a_t)$")
    box(300, y0, 210, 100, "Demo dataset $D_k$", ["per condition k", "quality Q(τ)"], PU)
    arr(510, y0 + 50, 570, y0 + 50)
    box(570, y0, 250, 100, "Behavior cloning", ["min $E‖π_θ(O_t)−A_t‖^2$", "(MLP · ACT · Diffusion)"], PU)
    arr(820, y0 + 50, 880, y0 + 50, lab="$π_θ$")
    box(880, y0, 270, 100, "Deploy", ["same command bus", "+ safety filter (optional)"], SL)
    # RL
    y1 = 238
    box(30, y1, 210, 100, "Simulator", ["MuJoCo / Isaac", "domain randomization"], BL)
    arr(240, y1 + 35, 300, y1 + 35, lab="$s_t, r_t$")
    P(f"M300 {y1 + 70} L240 {y1 + 70}", stroke=K.LINE, sw=2, arrow="dark"); T(270, y1 + 92, "$a_t$", 13.5, 400, TXT, "middle")
    box(300, y1, 210, 100, "Reward design", ["depth↑, force↓, tilt↓", "shaping / curriculum"], BL)
    arr(510, y1 + 50, 570, y1 + 50)
    box(570, y1, 250, 100, "PPO / SAC", ["max $E[Σ_t γ^t r_t]$", "$10^6$–$10^8$ env steps"], BL)
    arr(820, y1 + 50, 880, y1 + 50, lab="$π_θ$")
    box(880, y1, 270, 100, "Sim-to-real", ["gap: servo lag, friction,", "perception noise"], SL, dashed=True)
    # residual
    y2 = 418
    box(30, y2, 210, 100, "Base policy", ["$π_{BC}(o_t)$ from demos"], TE)
    box(300, y2, 210, 100, "Residual policy", ["$Δa=π_{res}(o_t,a_{BC})$", "PPO in sim"], TE)
    arr(240, y2 + 50, 300, y2 + 50, lab="$a_{BC}$")
    arr(510, y2 + 50, 570, y2 + 50)
    box(570, y2, 250, 100, "$a=a_{BC}+Δa$", ["precision from RL,", "prior from demos"], TE)
    arr(820, y2 + 50, 880, y2 + 50)
    box(880, y2, 270, 100, "Deploy / assist", ["Sha'26: copilot for teleop", "→ assisted demos → DP"], SL)
    K.render(os.path.join(HERE, "il_rl"), W, H)


geom_cbf()
geom_actual()
il_rl()
print("done")
