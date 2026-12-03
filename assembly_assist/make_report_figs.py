"""보고서 그림 (make_plot.m 형식: 700 x 500, 선 2, grid · box · 범례 상자, 글자 13, MATLAB 기본 색).
   실행: make_report_figs.py <data 폴더> <out 폴더>     data 폴더 = seek1, screw40, base40, e2e_* 의 JSON 이 든 곳"""
import os, sys, glob, json, numpy as np, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt; from matplotlib import font_manager as fm
D, OUT = sys.argv[1], sys.argv[2]; os.makedirs(OUT, exist_ok=True)
fm.fontManager.addfont("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"); fm.fontManager.addfont("/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"); have = {f.name for f in fm.fontManager.ttflist}
base = next((f for f in ("Arial", "Helvetica", "Liberation Sans", "Arimo", "Nimbus Sans", "DejaVu Sans") if f in have), "DejaVu Sans"); KR = next((n for n in ("Noto Sans CJK KR", "Noto Sans CJK JP") if n in have), next(n for n in have if "Noto Sans CJK" in n))
C = ["#0072BD", "#D95319", "#EDB120", "#7E2F8E", "#77AC30", "#4DBEEE", "#A2142F"]; FS = 13
plt.rcParams.update({"font.family": [KR, base], "font.size": FS, "axes.unicode_minus": False, "axes.titlesize": FS * 1.1, "axes.titleweight": "bold", "axes.labelsize": FS * 1.1, "xtick.labelsize": FS, "ytick.labelsize": FS, "legend.fontsize": FS * 0.9,
                     "lines.linewidth": 2, "axes.linewidth": 0.6, "axes.edgecolor": "#262626", "axes.labelcolor": "#262626", "xtick.color": "#262626", "ytick.color": "#262626", "xtick.direction": "in", "ytick.direction": "in", "xtick.top": True, "ytick.right": True,
                     "axes.grid": True, "grid.color": "#262626", "grid.alpha": 0.15, "grid.linewidth": 0.6, "legend.frameon": True, "legend.fancybox": False, "legend.edgecolor": "#262626", "legend.framealpha": 1.0, "figure.facecolor": "white", "axes.facecolor": "white"})


def fig():
    f, ax = plt.subplots(figsize=(7, 5), dpi=100); ax.set_position([0.13, 0.13, 0.775, 0.79]); return f, ax


def save(f, name): f.savefig(os.path.join(OUT, name + ".png"), dpi=200); plt.close(f); print("saved", name)


def leg(ax, **kw): l = ax.legend(**kw); l.get_frame().set_linewidth(0.6); return l


def load(d): return [(os.path.basename(p)[:-5], json.load(open(p))) for p in sorted(glob.glob(os.path.join(D, d, "*.json")))]


def ok(r): return r["skill"] == "done" and r["tilt"] < 6 and r["lat_mm"] < 3


def regrasps(runs):
    """놓고 다시 쥔 횟수와, 그동안 다리가 12 deg 넘게 기운 횟수: (물리기 전, 그중 넘어짐, 물린 뒤, 그중 넘어짐)"""
    un = unf = en = enf = 0
    for _, d in runs:
        rows = d["rows"]; i = 0
        while i < len(rows):
            if rows[i]["st"] == "regrasp" and (i == 0 or rows[i - 1]["st"] != "regrasp"):
                j = i
                while j < len(rows) and rows[j]["st"] == "regrasp": j += 1
                tip = max(e["tilt"] for e in rows[i:j]) > 12
                if rows[i]["thread"] >= 0.25: en += 1; enf += tip
                else: un += 1; unf += tip
                i = j
            else: i += 1
    return un, unf, en, enf


# 그림 1: 거꾸로 돌릴 때의 높이 (나사 시작점에서 떨어짐)
f, ax = fig()
for k, y in enumerate((180, 225, 260, 60)):
    p = os.path.join(D, "seek1", "y%03d.json" % y)
    if not os.path.exists(p): continue
    rows = [e for e in json.load(open(p))["rows"] if e["sk"] == "seek"]; a = np.degrees(np.unwrap(np.radians([e["leg_turn"] for e in rows]))); a = np.abs(a - a[0])
    ax.plot(a, [e["h"] for e in rows], color=C[k], label="처음 놓인 각 %d°" % y + (" (시작점이 범위 밖)" if y == 60 else ""))
ax.set_xlabel("거꾸로 돌린 각 (deg)"); ax.set_ylabel("나사 끝의 높이 (mm, 소켓 윗면 기준)"); ax.set_title("거꾸로 돌리면 나사 시작점에서 높이가 뚝 떨어진다"); ax.set_xlim(0, 115); leg(ax, loc="upper left"); save(f, "fig1_reverse_turn_click")

# 그림 2: 같은 40 개 조건에서 고치기 전 / 후 (조이기 단독)
B, N = load("base40"), load("screw40"); f, ax = fig(); sb, sn = sum(ok(d["res"]) for _, d in B), sum(ok(d["res"]) for _, d in N); rb, rn = regrasps(B), regrasps(N)
vals = [[100 * sb / len(B), 100 * sn / len(N)], [100 * rb[1] / max(rb[0], 1), 100 * rn[1] / max(rn[0], 1)], [100 * rb[3] / max(rb[2], 1), 100 * rn[3] / max(rn[2], 1)]]
txt = [["%d / %d" % (sb, len(B)), "%d / %d" % (sn, len(N))], ["%d / %d" % (rb[1], rb[0]), "%d / %d" % (rn[1], rn[0])], ["%d / %d" % (rb[3], rb[2]), "%d / %d" % (rn[3], rn[2])]]
x = np.arange(3); w = 0.36
for k, (lab, col) in enumerate((("고치기 전", C[1]), ("고친 뒤", C[0]))):
    bars = ax.bar(x + (k - 0.5) * w, [v[k] for v in vals], w, color=col, label=lab, edgecolor="#262626", linewidth=0.6)
    for i, b in enumerate(bars): ax.text(b.get_x() + b.get_width() / 2, b.get_height() + 1.5, txt[i][k], ha="center", va="bottom", fontsize=FS * 0.85)
ax.set_xticks(x); ax.set_xticklabels(["끝까지 성공", "물리기 전 놓을 때\n넘어짐", "물린 뒤 놓을 때\n넘어짐"]); ax.set_ylabel("비율 (%)"); ax.set_ylim(0, 108); ax.set_title("조이기 단독: 위상 · 소켓 오차 무작위 40 회 (같은 조건)"); leg(ax, loc="upper right"); ax.grid(axis="x", visible=False); save(f, "fig2_before_after_same_40")
json.dump(dict(before=dict(success=sb, n=len(B), regrasp_before_engage=rb[0], tipped=rb[1], regrasp_after_engage=rb[2], tipped_after=rb[3]), after=dict(success=sn, n=len(N), regrasp_before_engage=rn[0], tipped=rn[1], regrasp_after_engage=rn[2], tipped_after=rn[3])),
          open(os.path.join(OUT, "summary_screw.json"), "w"), indent=1)

# 그림 3: 전체 흐름 (집기 → 옮기기 → 맞추기 · 조이기 → 놓기)
E = [json.load(open(p))["res"] for d in sorted(glob.glob(os.path.join(D, "e2e_*"))) for p in sorted(glob.glob(os.path.join(d, "run_*.json")))]
if E:
    good = [r for r in E if r["state"] == "done" and r["final_tilt"] < 6 and r["final_lat_mm"] < 3 and r["final_depth_leads"] > 0.8]; stop = [r for r in E if r not in good and r["final_tilt"] < 20 and r["final_lat_mm"] < 10]; n = len(E)
    f, ax = fig(); names = ["다리 집기", "소켓까지\n옮기기", "나사 1줄 물림\n(끝까지 성공)", "안전 정지\n(다리는 서 있음)", "넘어짐 · 이탈"]; v = [sum(r["picked"] for r in E), sum(r["inserted"] for r in E), len(good), len(stop), n - len(good) - len(stop)]
    bars = ax.bar(range(5), [100 * a / n for a in v], 0.6, color=[C[0], C[0], C[4], C[2], C[1]], edgecolor="#262626", linewidth=0.6)
    for b, a in zip(bars, v): ax.text(b.get_x() + b.get_width() / 2, b.get_height() + 1.5, "%d / %d" % (a, n), ha="center", va="bottom", fontsize=FS * 0.9)
    ax.set_xticks(range(5)); ax.set_xticklabels(names, fontsize=FS * 0.85); ax.set_ylabel("비율 (%)"); ax.set_ylim(0, 110); ax.set_title("전체 흐름 %d 회 (모든 조건 무작위)" % n); ax.grid(axis="x", visible=False); save(f, "fig3_end_to_end")
    tt = [r["time_s"] for r in good]; dd = [r["final_depth_leads"] for r in good]
    json.dump(dict(n=n, picked=v[0], reached_socket=v[1], success=v[2], safe_stop=v[3], fell=v[4], success_time_s=dict(median=float(np.median(tt)), min=float(min(tt)), max=float(max(tt))) if good else None,
                   success_depth_leads=dict(median=float(np.median(dd)), min=float(min(dd)), max=float(max(dd))) if good else None, pick_push_mm_median=float(np.median([r.get("pick_pushed_mm", 0) for r in E if r["picked"]]))), open(os.path.join(OUT, "summary_e2e.json"), "w"), indent=1)

# 그림 4: 멈췄을 때의 실제 깊이와 걸린 시간 (조이기 단독, 성공한 실행)
f, ax = fig()
for runs, col, lab, mk in ((B, C[1], "고치기 전", "s"), (N, C[0], "고친 뒤", "o")):
    g = [d["res"] for _, d in runs if ok(d["res"])]; ax.plot([r["sim_s"] for r in g], [r["depth_leads"] for r in g], mk, color=col, markerfacecolor="none", markeredgewidth=1.6, markersize=7, label="%s (성공 %d 회)" % (lab, len(g)))
ax.axhline(1.0, color="#262626", linewidth=1.0, linestyle="--"); ax.set_xlabel("걸린 시간 (s)"); ax.set_ylabel("멈췄을 때의 실제 나사 깊이 (줄)"); ax.set_title("성공한 실행의 깊이와 시간 (점선 = 목표 1줄)"); leg(ax, loc="lower right"); save(f, "fig4_depth_time")

# 그림 5: 한 실행의 시간 흐름 (구멍 찾기 → 가라앉히기 → 거꾸로 돌려 찾기 → 조이기)
cand = [(n_, d) for n_, d in N if ok(d["res"]) and any(e["sk"] == "sink" for e in d["rows"]) and any(e["sk"] == "seek" for e in d["rows"])]
if cand:
    name, d = min(cand, key=lambda x: x[1]["res"]["sim_s"]); rows = d["rows"]; t = np.array([e["t"] for e in rows]); h = np.array([e["h"] for e in rows]); f, ax = fig()
    KO = dict(search="입구 찾기 (나선)", sink="가라앉히기", seek="거꾸로 돌려 찾기", screw="조이기", regrasp="감싼 채 손 되돌리기"); col = dict(search=C[2], sink=C[5], seek=C[3], screw=C[0], regrasp=C[1]); seen = set(); i = 0
    st = [("regrasp" if e["st"] == "regrasp" else e["sk"]) for e in rows]
    while i < len(rows):
        j = i
        while j < len(rows) and st[j] == st[i]: j += 1
        if st[i] in col: ax.axvspan(t[i], t[min(j, len(rows) - 1)], color=col[st[i]], alpha=0.28, linewidth=0, label=KO[st[i]] if st[i] not in seen else None); seen.add(st[i])
        i = j
    off = [float(v) for v in name.split("off")[1].split("_")]
    ax.plot(t, np.clip(h, -14, 14), color="#262626", linewidth=1.8); ax.axhline(0, color="#262626", linewidth=0.8, linestyle=":")
    ax.set_xlabel("시간 (s)"); ax.set_ylabel("나사 끝의 높이 (mm, 소켓 윗면 기준)"); ax.set_ylim(-13, 14); ax.set_xlim(0, t[-1]); ax.set_title("한 실행의 흐름 (소켓 위치 오차 %.1f mm)" % np.hypot(*off)); leg(ax, loc="upper right", ncol=2, fontsize=FS * 0.8); save(f, "fig5_one_run_timeline")

# ---------- 왼손 받치기를 넣은 뒤 (sup40 = 조이기 단독 같은 40 개 조건, sup_e2e = 전체 흐름 같은 40 개 seed) ----------
S3 = load("sup40")
if S3:
    ss = sum(ok(d["res"]) for _, d in S3); rs3 = regrasps(S3); f, ax = fig(); x = np.arange(2); w = 0.26
    vals = [[100 * sb / len(B), 100 * sn / len(N), 100 * ss / len(S3)], [100 * rb[1] / max(rb[0], 1), 100 * rn[1] / max(rn[0], 1), 100 * rs3[1] / max(rs3[0], 1)]]
    txt = [["%d / %d" % (sb, len(B)), "%d / %d" % (sn, len(N)), "%d / %d" % (ss, len(S3))], ["%d / %d" % (rb[1], rb[0]), "%d / %d" % (rn[1], rn[0]), "%d / %d" % (rs3[1], rs3[0])]]
    for k, (lab, col) in enumerate((("고치기 전", C[1]), ("오른손만 (감싼 채 되돌리기)", C[0]), ("+ 왼손이 다리를 받침", C[4]))):
        bars = ax.bar(x + (k - 1) * w, [v[k] for v in vals], w, color=col, label=lab, edgecolor="#262626", linewidth=0.6)
        for i, b in enumerate(bars): ax.text(b.get_x() + b.get_width() / 2, b.get_height() + 1.5, txt[i][k], ha="center", va="bottom", fontsize=FS * 0.8)
    ax.set_xticks(x); ax.set_xticklabels(["끝까지 성공", "물리기 전 놓을 때 넘어짐"]); ax.set_ylabel("비율 (%)"); ax.set_ylim(0, 118); ax.set_title("조이기 단독 40 회 (같은 조건): 왼손 받치기의 효과"); leg(ax, loc="upper right", fontsize=FS * 0.8); ax.grid(axis="x", visible=False); save(f, "fig6_support_same_40")
    f, ax = fig()                                             # 걸린 시간의 누적 분포 (성공한 실행)
    for runs, col, lab in ((N, C[0], "오른손만"), (S3, C[4], "+ 왼손이 다리를 받침")):
        tt = np.sort([d["res"]["sim_s"] for _, d in runs if ok(d["res"])]); ax.step(tt, 100 * np.arange(1, len(tt) + 1) / len(runs), where="post", color=col, label="%s (성공 %d / %d, 중앙값 %.0f s)" % (lab, len(tt), len(runs), np.median(tt)))
    ax.set_xlabel("걸린 시간 (s)"); ax.set_ylabel("그 시간 안에 끝난 실행 (%)"); ax.set_ylim(0, 105); ax.set_title("받치기의 대가: 조이기 단독의 걸린 시간"); leg(ax, loc="lower right", fontsize=FS * 0.85); save(f, "fig7_support_time")
    okr = [d["res"] for _, d in S3 if ok(d["res"])]; ns = [d["res"].get("n_sup", 0) for _, d in S3]
    out = dict(screw=dict(success=ss, n=len(S3), regrasp_before_engage=rs3[0], tipped=rs3[1], regrasp_after_engage=rs3[2], tipped_after=rs3[3], supports_total=int(sum(ns)), supports_per_run_median=float(np.median(ns)),
                          time_s=dict(median=float(np.median([r["sim_s"] for r in okr])), min=float(min(r["sim_s"] for r in okr)), max=float(max(r["sim_s"] for r in okr))),
                          depth_leads=dict(median=float(np.median([r["depth_leads"] for r in okr])), min=float(min(r["depth_leads"] for r in okr)), max=float(max(r["depth_leads"] for r in okr))),
                          plate_moved_mm=dict(median=float(np.median([r["socket_moved_mm"] for r in okr])), max=float(max(r["socket_moved_mm"] for r in okr)))))
    E2 = [json.load(open(p))["res"] for p in sorted(glob.glob(os.path.join(D, "sup_e2e", "run_*.json")))]
    if E2 and E:
        def split(R):
            g = [r for r in R if r["state"] == "done" and r["final_tilt"] < 6 and r["final_lat_mm"] < 3 and r["final_depth_leads"] > 0.8]; st_ = [r for r in R if r not in g and r["final_tilt"] < 20 and r["final_lat_mm"] < 10]; return g, st_, [r for r in R if r not in g and r not in st_]
        seeds = {r["seed"] for r in E2}; E1 = [r for r in E if r["seed"] in seeds]      # 같은 seed 끼리만 견준다
        (g1, s1, h1), (g2, s2, h2) = split(E1), split(E2); f, ax = fig(); x = np.arange(3); w = 0.36
        for k, (lab, col, v, n) in enumerate((("오른손만", C[0], (g1, s1, h1), len(E1)), ("+ 왼손이 다리를 받침", C[4], (g2, s2, h2), len(E2)))):
            bars = ax.bar(x + (k - 0.5) * w, [100 * len(a) / n for a in v], w, color=col, label=lab, edgecolor="#262626", linewidth=0.6)
            for b, a in zip(bars, v): ax.text(b.get_x() + b.get_width() / 2, b.get_height() + 1.5, "%d / %d" % (len(a), n), ha="center", va="bottom", fontsize=FS * 0.85)
        ax.set_xticks(x); ax.set_xticklabels(["끝까지 성공", "안전 정지\n(다리는 서 있음)", "넘어짐 · 이탈"]); ax.set_ylabel("비율 (%)"); ax.set_ylim(0, 112); ax.set_title("전체 흐름 %d 회 (같은 seed): 왼손 받치기의 효과" % len(E2)); leg(ax, loc="upper right", fontsize=FS * 0.85); ax.grid(axis="x", visible=False); save(f, "fig8_support_end_to_end")
        out["e2e_without_support_same_seeds"] = dict(n=len(E1), success=len(g1), safe_stop=len(s1), fell=len(h1))
        out["e2e"] = dict(n=len(E2), picked=sum(r["picked"] for r in E2), reached_socket=sum(r["inserted"] for r in E2), success=len(g2), safe_stop=len(s2), fell=len(h2), success_time_s=dict(median=float(np.median([r["time_s"] for r in g2])), min=float(min(r["time_s"] for r in g2)), max=float(max(r["time_s"] for r in g2))) if g2 else None,
                          success_depth_leads=dict(median=float(np.median([r["final_depth_leads"] for r in g2])), min=float(min(r["final_depth_leads"] for r in g2)), max=float(max(r["final_depth_leads"] for r in g2))) if g2 else None, plate_moved_mm_max=float(max(r["plate_moved_mm"] for r in g2)) if g2 else None)
    json.dump(out, open(os.path.join(OUT, "summary_support.json"), "w"), indent=1)


# ---- 치수를 다시 확인한 뒤 (UTTER_DIMS=ruler): 같은 조건 · 같은 seed 로 견줌 ----
R_ON, R_OFF = [d["res"] for _, d in load("ruler40")], [d["res"] for _, d in load("ruler40_nosup")]; ER = [json.load(open(p))["res"] for p in sorted(glob.glob(os.path.join(D, "ruler_e2e", "run_*.json")))]
EC = [json.load(open(p))["res"] for d in ("e2e_a", "e2e_b") for p in sorted(glob.glob(os.path.join(D, d, "run_*.json")))]
if R_ON and R_OFF and ER and EC:
    def split3(R):
        g = [r for r in R if r["state"] == "done" and r["final_tilt"] < 6 and r["final_lat_mm"] < 3 and r["final_depth_leads"] > 0.8]; st_ = [r for r in R if r not in g and r["final_tilt"] < 20 and r["final_lat_mm"] < 10]; return g, st_, [r for r in R if r not in g and r not in st_]
    seeds = {r["seed"] for r in ER} & {r["seed"] for r in EC}; EC = [r for r in EC if r["seed"] in seeds]; ER = [r for r in ER if r["seed"] in seeds]; vc, vr = split3(EC), split3(ER); f, ax = fig(); x = np.arange(3); w = 0.36
    for k, (lab, col, v, n) in enumerate((("카메라로 잰 치수 (lead 4.9 mm, 지름 38 mm)", C[0], vc, len(EC)), ("자 + 공개 STL 의 치수 (lead 6.64 mm, 지름 44 mm)", C[1], vr, len(ER)))):
        bars = ax.bar(x + (k - 0.5) * w, [100 * len(a) / n for a in v], w, color=col, label=lab, edgecolor="#262626", linewidth=0.6)
        for b, a in zip(bars, v): ax.text(b.get_x() + b.get_width() / 2, b.get_height() + 1.5, "%d / %d" % (len(a), n), ha="center", va="bottom", fontsize=FS * 0.85)
    ax.set_xticks(x); ax.set_xticklabels(["끝까지 성공", "안전 정지\n(다리는 서 있음)", "넘어짐 · 이탈"]); ax.set_ylabel("비율 (%)"); ax.set_ylim(0, 125); ax.set_title("전체 흐름 %d 회 (같은 seed): 부품 치수를 고친 뒤" % len(ER)); leg(ax, loc="upper right", fontsize=FS * 0.8); ax.grid(axis="x", visible=False); save(f, "fig9_dims_end_to_end")
    def scr(R):
        g = [r for r in R if ok(r)]; return dict(n=len(R), success=len(g), runs_with_support=sum(r.get("n_sup", 0) > 0 for r in R), supports_total=int(sum(r.get("n_sup", 0) for r in R)), depth_leads=dict(median=float(np.median([r["depth_leads"] for r in g])), min=float(min(r["depth_leads"] for r in g)), max=float(max(r["depth_leads"] for r in g))),
                                                 time_s=dict(median=float(np.median([r["sim_s"] for r in g])), min=float(min(r["sim_s"] for r in g)), max=float(max(r["sim_s"] for r in g))), plate_moved_over_10mm=sum(r["socket_moved_mm"] > 10 for r in R))
    def e2(v, n): g = v[0]; return dict(n=n, success=len(g), safe_stop=len(v[1]), fell=len(v[2]), success_time_s=dict(median=float(np.median([r["time_s"] for r in g])), min=float(min(r["time_s"] for r in g)), max=float(max(r["time_s"] for r in g))), success_depth_leads=dict(median=float(np.median([r["final_depth_leads"] for r in g])), min=float(min(r["final_depth_leads"] for r in g)), max=float(max(r["final_depth_leads"] for r in g))))
    json.dump(dict(screw_ruler_support_on=scr(R_ON), screw_ruler_support_off=scr(R_OFF), e2e_cam=e2(vc, len(EC)), e2e_ruler=e2(vr, len(ER))), open(os.path.join(OUT, "summary_dims.json"), "w"), indent=1)
