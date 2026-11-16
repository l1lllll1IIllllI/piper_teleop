"""results/t4 폴더의 에피소드별 구간 상세. 사용: python t4_ep_dump.py <folder-substring>"""
import sys, json, glob, os
root = r"C:\Users\PC\Desktop\Claude\casil\results\t4"
for d in sorted(glob.glob(os.path.join(root, f"*{sys.argv[1]}*"))):
    print("==", os.path.basename(d))
    for l in open(os.path.join(d, "episodes.jsonl"), encoding="utf-8"):
        e = json.loads(l); row = []
        for arm in "LR":
            for x in e["log"].get(arm, []):
                dt = (x.get("t_end") or 0) - (x.get("t_start") or 0)
                row.append(f"{arm}h{x.get('hole')} {x.get('phase')} ps={x.get('policy_steps')} dt={dt:.0f} eng={x.get('end_engaged')} seat={x.get('end_seated')} lock={x.get('end_locked')}")
        print(e["seed"], e["n_locked"], "dmg" if e["damaged"] else "", "|", " ; ".join(row))
