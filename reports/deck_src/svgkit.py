"""작은 SVG 그림 도구 (2026-11-17) — make_system_architecture_v3.py 의 글자·도형 함수를 떼어 낸 것. 그림마다 out 리스트를 새로 씀."""
import os
import re
import subprocess
import tempfile

SANS = "Liberation Sans, Arial, Helvetica, sans-serif"
SERIF = "Liberation Serif, Times New Roman, DejaVu Serif, serif"
TXT, SEC, LINE, MUTE = "#111827", "#4B5563", "#6B7280", "#9CA3AF"
DASH = "6 4"
out = []


def reset():
    out.clear()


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




def defs(colors):
    out.append("<defs>")
    for k, v in colors.items():
        out.append(f'<marker id="ah-{k}" viewBox="0 0 10 10" refX="8.6" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse">'
                   f'<path d="M0,0.6 L9.6,5 L0,9.4 z" fill="{v}"/></marker>')
    out.append('<linearGradient id="fun" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#FDBA8C" stop-opacity="0.12"/>'
               '<stop offset="1" stop-color="#F97316" stop-opacity="0.38"/></linearGradient>')
    out.append("</defs>")


def render(path_base, W, H, scale=2):
    svg = f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" font-family="{SANS}">' + "\n".join(out) + "</svg>"
    with open(path_base + ".svg", "w", encoding="utf-8") as f:
        f.write(svg)
    html = (f"<!doctype html><html><head><meta charset='utf-8'><style>@page{{size:{W}px {H}px;margin:0}}"
            f"html,body{{margin:0;padding:0;background:#fff}}svg{{display:block}}</style></head><body>{svg}</body></html>")
    with tempfile.TemporaryDirectory() as td:
        hp = os.path.join(td, "f.html")
        with open(hp, "w", encoding="utf-8") as f:
            f.write(html)
        cmd = ["google-chrome", "--headless=new", "--disable-gpu", "--no-sandbox", "--hide-scrollbars", f"--user-data-dir={td}/p"]
        subprocess.run(cmd + [f"--force-device-scale-factor={scale}", f"--window-size={W},{H}", f"--screenshot={path_base}.png", hp], check=True, capture_output=True)
        subprocess.run(cmd + ["--no-pdf-header-footer", f"--print-to-pdf={path_base}.pdf", hp], check=True, capture_output=True)
