"""results/t4 의 val_skill* 폴더 요약 한 줄씩 (구간 끝 나사 상태 포함). 사용: python t4_val_summ.py [필터]"""
import sys, json, glob, os
pat = sys.argv[1] if len(sys.argv) > 1 else "val_skill"
root = r"C:\Users\PC\Desktop\Claude\casil\results\t4"
for d in sorted(glob.glob(os.path.join(root, f"*{pat}*"))):
    sp = os.path.join(d, "summary.json")
    if not os.path.exists(sp):
        print(os.path.basename(d), "pending"); continue
    s = json.load(open(sp, encoding="utf-8"))
    eps = [json.loads(l) for l in open(os.path.join(d, "episodes.jsonl"), encoding="utf-8")]
    cat = dict(done_locked=0, timeout_locked=0, timeout_engaged=0, timeout_not_engaged=0, done_not_engaged=0, done_engaged_unlocked=0, damaged=0, pick_failed=0, other=0)
    for e in eps:
        for arm in ("L", "R"):
            for x in e.get("log", {}).get(arm, []):
                ph = x.get("phase"); el, ee = x.get("end_locked"), x.get("end_engaged")
                if ph == "pick_failed": cat["pick_failed"] += 1
                elif ph == "damaged": cat["damaged"] += 1
                elif el is None: cat["other"] += 1
                elif ph == "done" and el: cat["done_locked"] += 1
                elif ph == "timeout" and el: cat["timeout_locked"] += 1
                elif ph == "timeout" and ee: cat["timeout_engaged"] += 1
                elif ph == "timeout": cat["timeout_not_engaged"] += 1
                elif ph == "done" and ee: cat["done_engaged_unlocked"] += 1
                elif ph == "done": cat["done_not_engaged"] += 1
                else: cat["other"] += 1
    ph = " ".join(f"{k}={v['locked']}" for k, v in s["per_hole"].items())
    print(f"{os.path.basename(d)[14:]}: {s['success']}/{s['n']} dmg={s['damaged']} | {ph} | " + " ".join(f"{k}={v}" for k, v in cat.items() if v))
