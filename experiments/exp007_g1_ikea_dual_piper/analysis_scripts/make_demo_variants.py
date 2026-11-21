"""데이터 쪽 비교용 데모 변형 만들기 (exp007, 2026-11-18). 원본 데모 폴더는 건드리지 않고 같은 폴더 안에 새 조건 하위 폴더를 만든다.

  <cond>_filt : 가이드 없음 (등) 의 성공 데모 중 '품질' 좋은 절반만 (DemInf / CUPID 류 데이터 거르기의 단순판)
                품질 = 누른 힘 최대 (f_contact_max) 순위 + 명령 거칠기 (cmd_jerk_deg) 순위 — 둘 다 작을수록 좋음. summary.jsonl 에서 읽음.
  <cond>_raw  : 행동 라벨을 '필터 앞 사람 원 명령' (act_raw) 으로 바꾼 것 — 가이드가 고친 명령 대신 사람이 낸 명령을 흉내 내면?
                (act_raw 는 collect_insert_demos 2026-11-18 이후 수집분에만 있음)

    ~/casil_env/bin/python make_demo_variants.py --demos ~/casil/datasets/derived/insert_demos_v2_g0 --filt none --raw ours2_cam,cmd_cbf_cam
"""
import argparse
import json
import os

import numpy as np


def filt(root, cond, keep=0.5):
    S = [json.loads(l) for l in open(os.path.join(root, cond, "summary.jsonl"))]
    S = [s for s in S if s["success"] and s.get("n") and s.get("f_contact_max") is not None and s.get("cmd_jerk_deg") is not None]
    f = np.argsort(np.argsort([s["f_contact_max"] for s in S]))
    j = np.argsort(np.argsort([s["cmd_jerk_deg"] for s in S]))
    order = np.argsort(f + j)
    k = max(1, int(round(keep * len(S))))
    out = os.path.join(root, f"{cond}_filt")
    os.makedirs(out, exist_ok=True)
    for i in order[:k]:
        src = os.path.join(root, cond, f"s{S[i]['seed']}.npz")
        dst = os.path.join(out, f"s{S[i]['seed']}.npz")
        if not os.path.exists(dst):
            os.symlink(src, dst)
    with open(os.path.join(out, "summary.jsonl"), "w") as fo:
        for i in order[:k]:
            fo.write(json.dumps(dict(S[i], cond=f"{cond}_filt")) + "\n")
    print(f"{cond}_filt: 성공 {len(S)} 중 {k} 개")


def raw(root, cond):
    out = os.path.join(root, f"{cond}_raw")
    os.makedirs(out, exist_ok=True)
    n = 0
    for fn in sorted(os.listdir(os.path.join(root, cond))):
        if not fn.endswith(".npz"):
            continue
        z = np.load(os.path.join(root, cond, fn))
        if "act_raw" not in z:
            raise SystemExit(f"{cond}/{fn}: act_raw 없음 — 2026-11-18 이후 수집분만 가능")
        np.savez_compressed(os.path.join(out, fn), obs=z["obs"], act=z["act_raw"], success=z["success"])
        n += 1
    src = os.path.join(root, cond, "summary.jsonl")
    with open(os.path.join(out, "summary.jsonl"), "w") as fo:
        for l in open(src):
            fo.write(json.dumps(dict(json.loads(l), cond=f"{cond}_raw")) + "\n")
    print(f"{cond}_raw: {n} 개")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--demos", required=True)
    ap.add_argument("--filt", default="")
    ap.add_argument("--raw", default="")
    ap.add_argument("--keep", type=float, default=0.5)
    a = ap.parse_args()
    for c in filter(None, a.filt.split(",")):
        filt(a.demos, c, a.keep)
    for c in filter(None, a.raw.split(",")):
        raw(a.demos, c)


if __name__ == "__main__":
    main()
