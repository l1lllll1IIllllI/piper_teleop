"""시험 위치 100곳 (820000–) 평가 모으기 + 짝 비교 (exp007, 2026-11-19).
성공률 = 학습 seed 3개 평균 (각 100곳). 짝 비교 = 같은 학습 seed · 같은 시험 위치끼리, seed 3개 불일치 수를 합친 McNemar (정확 이항).
    ~/casil_env/bin/python summarize_test_eval.py
"""
import json, os, sys
import numpy as np
from scipy.stats import binomtest
R = os.path.expanduser("~/casil/results/exp007")
B = {}
for f in os.listdir(R):
    if f.startswith("insert_policy_test_") and f.endswith(".json"):
        for r in json.load(open(os.path.join(R, f)))["rows"]:
            B[r["policy"]] = dict(seeds={s: v for s, v in r["by_seed"]}, f=r["f_contact_max_med"], lat=r["tip_lat_mm_at_mouth_med"])


def cell(cond, v, tag, arch):
    ks = [f"{cond}_{v}_{tag}_{arch}_s{s}" for s in (0, 1, 2)]
    ks = [k for k in ks if k in B]
    return ks


def rate(ks):
    x = [sum(B[k]["seeds"].values()) for k in ks]
    return np.mean(x), x


def mc(ka, kb):
    n10 = n01 = 0
    for a, b in zip(ka, kb):
        A, Bb = B[a]["seeds"], B[b]["seeds"]
        n10 += sum(A[k] and not Bb[k] for k in A); n01 += sum(Bb[k] and not A[k] for k in A)
    return n10, n01, (binomtest(n10, n10 + n01).pvalue if n10 + n01 else 1.0)


def table(title, tag, v, conds, ref="ours2_cam"):
    print(f"\n### {title}")
    out = {}
    for arch in ("mlp", "act", "dp"):
        ka = cell(ref, v, tag, arch)
        line = []
        for c in conds:
            ks = cell(c, v, tag, arch)
            if not ks:
                line.append(f"{c}:-"); continue
            m, x = rate(ks)
            fm = np.median([B[k]["f"] for k in ks if B[k]["f"] is not None])
            s = f"{c}:{m:.1f}{x} f{fm:.0f}"
            if c != ref and len(ks) == len(ka):
                n10, n01, p = mc(ka, ks); s += f" [{n10}:{n01} p={p:.3f}]"
            line.append(s); out[(arch, c)] = m
        print(f"  {arch}: " + " | ".join(line))
    return out


table("어긋남 없음 · 성공 데모 전부", "v2g0", "all", ["ours2_cam", "none", "cmd_cbf_cam", "attract_cam", "copilot_gap0", "none_filt", "ours2_cam_raw", "cmd_cbf_cam_raw"])
table("어긋남 없음 · 같은 개수 (seed 0)", "v2g0", "eq", ["ours2_cam", "none", "cmd_cbf_cam", "attract_cam"])
table("옆 1배 · 성공 데모 전부", "g1lat10", "all", ["ours2_cam", "none", "cmd_cbf_cam", "attract_cam", "copilot_gap1", "none_filt"])
table("옆 1배 · 같은 개수 126 (seed 3)", "g1lat10q", "eq", ["ours2_cam", "none", "cmd_cbf_cam"])


if "--trk" in sys.argv or True:
    C3 = ["ours2_cam", "none", "cmd_cbf_cam"]
    for tag, nm in (("g1trk", "추종 어긋남 관측"), ("g1trkc", "추종 어긋남 관측 + 명령 기준 라벨")):
        table(f"옆 1배 · {nm} · 성공 데모 전부", tag, "all", C3)
        table(f"옆 1배 · {nm} · 같은 개수 (seed 3)", tag, "eq", C3)
    # 같은 데모 조건 안에서 관측 바꾼 효과 (기본 → 추종 어긋남)
    print("\n### 관측 바꾼 효과 (같은 조건·같은 seed 짝)")
    for arch in ("mlp", "act"):
        for c in C3:
            for v, base in (("all", "g1lat10"), ("eq", "g1lat10q")):
                kb = cell(c, v, base, arch)
                for tag in ("g1trk", "g1trkc"):
                    kt = cell(c, v, tag, arch)
                    if len(kb) == len(kt) == 3:
                        n10, n01, p = mc(kt, kb)
                        print(f"  {arch} {c:12s} {v}: 기본 {rate(kb)[0]:.1f} → {tag} {rate(kt)[0]:.1f}  [{n10}:{n01} p={p:.3f}]")
