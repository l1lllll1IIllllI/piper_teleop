"""held-out T4 두 실행(A=수정 전, B=수정 후) 비교: 성공·Wilson·구멍별·실패 단계·짝 비교(부호 검정)·접촉·상판 이동.
  python t4_heldout_cmp.py folderA folderB
"""
import sys, json, os
from math import comb
from collections import Counter


def load(d):
    s = json.load(open(os.path.join(d, "summary.json"), encoding="utf-8"))
    e = {r["seed"]: r for r in map(json.loads, open(os.path.join(d, "episodes.jsonl"), encoding="utf-8"))}
    return s, e


def sign_p(a, b):  # 양측 이항 부호 검정 (a: A 만 성공, b: B 만 성공)
    n = a + b
    if n == 0:
        return 1.0
    k = min(a, b)
    p = sum(comb(n, i) for i in range(k + 1)) / 2 ** n
    return min(1.0, 2 * p)


def key(p):
    return f"{p['arm']}_{'far' if p['hole'] in (2, 3) else 'near'}"


A, EA = load(sys.argv[1])
B, EB = load(sys.argv[2])
print(f"seeds A {A['seeds']} B {B['seeds']}  n {A['n']}/{B['n']}")
for lab, S in (("A(전)", A), ("B(후)", B)):
    w = S["success_wilson95"]
    print(f"{lab}: 성공 {S['success']}/{S['n']} Wilson [{w[0]:.2f}, {w[1]:.2f}]  잠김분포 {S['n_locked_hist']}  "
          f"집기실패 {S['pick_failed']} 인식실패 {S['percep_failed']} 손상 {S['damaged']} 오류 {S['errors']}")
    ph = S["per_hole"]
    print("   구멍별 잠김/맞물림:", {k: f"{v['locked']}/{v['engaged']}" for k, v in ph.items()},
          " R_near Wilson", [round(x, 2) for x in ph["R_near"]["locked_wilson95"]])
    print(f"   접촉 에피소드 팔-팔 {S['episodes_with_arm_arm_contact']} 팔-상판 {S['episodes_with_arm_top_contact']} "
          f"팔-다른다리 {S['episodes_with_arm_other_leg_contact']}  상판 이동 최대 {S['top_shift_mm_max']:.1f} mm "
          f"회전 최대 {S['top_rot_deg_max']:.2f}°  구멍 추정 오차 평균 {S['hole_err_mm_mean']:.2f} mm  "
          f"다리 끝 오차 평균 {S['leg_tip_err_mm_mean']:.2f} mm  전부 잠김 평균 {S['t_all_locked_mean_s']:.0f} s")
    maxN = max((r["arm_other_leg_maxN"] for r in (EA if S is A else EB).values()), default=0)
    print(f"   팔-다른다리 접촉 힘 최대 {maxN:.1f} N")

# R_near 실패 단계
for lab, E in (("A(전)", EA), ("B(후)", EB)):
    for k in ("R_near", "L_near"):
        ph, rg = Counter(), []
        for r in E.values():
            for p in r["per_leg"]:
                if key(p) != k:
                    continue
                for x in r["log"][p["arm"]]:
                    if x["hole"] == p["hole"]:
                        rg.append(x.get("regrasps") or 0)
                        if not p["locked"]:
                            ph[(x.get("phase"), "engaged" if p["engaged"] else "not_engaged")] += 1
        print(f"{lab} {k} 실패 (phase, engaged): {dict(ph)}  재파지 최대 {max(rg) if rg else None}")

common = sorted(set(EA) & set(EB))
onlyA = [s for s in common if EA[s]["success"] and not EB[s]["success"]]
onlyB = [s for s in common if EB[s]["success"] and not EA[s]["success"]]
print(f"짝 비교(4개 성공): A 만 {len(onlyA)} {onlyA}  B 만 {len(onlyB)} {onlyB}  부호검정 p={sign_p(len(onlyA), len(onlyB)):.4f}")
worse = [(s, EA[s]["n_locked"], EB[s]["n_locked"]) for s in common if EB[s]["n_locked"] < EA[s]["n_locked"]]
better = [(s, EA[s]["n_locked"], EB[s]["n_locked"]) for s in common if EB[s]["n_locked"] > EA[s]["n_locked"]]
print(f"n_locked 나빠진 시드 {len(worse)}: {worse}")
print(f"n_locked 좋아진 시드 {len(better)}")
# R_near 짝 비교
ra = rb = 0
for s in common:
    la = [p["locked"] for p in EA[s]["per_leg"] if key(p) == "R_near"][0]
    lb = [p["locked"] for p in EB[s]["per_leg"] if key(p) == "R_near"][0]
    ra += la and not lb
    rb += lb and not la
print(f"R_near 잠김 짝 비교: A 만 {ra}  B 만 {rb}  p={sign_p(ra, rb):.4f}")
same_hole = all(abs(a - b) < 1e-9 for s in common for a, b in zip(EA[s]["percep"].get("hole_err_mm", []), EB[s]["percep"].get("hole_err_mm", [])))
print("구멍 추정(카메라) 두 실행 동일:", same_hole)
