"""IKEA-ASM 동작 라벨(gt_segments.json)에서 다리 관련 구간을 가구별로 센다 (공개 데이터, 사용자 실측과 섞지 않음).

    python scripts/ikea_asm_leg_segments.py [--ann datasets/public/ikea_asm/action_annotations] [--out results/ikea_asm/leg_segments_v1.json]

- 구간 프레임 번호는 라벨 파일 그대로 (dev3 위 카메라 영상 기준, 25 fps 로 초 환산 — 영상 메타의 fps 25 와 같음).
- 출력이 이미 있으면 덮어쓰지 않음.
"""
import argparse
import collections
import json
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FPS = 25.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ann", default=os.path.join(ROOT, "datasets", "public", "ikea_asm", "action_annotations"))
    ap.add_argument("--out", default=os.path.join(ROOT, "results", "ikea_asm", "leg_segments_v1.json"))
    a = ap.parse_args()
    sys.stdout.reconfigure(encoding="utf-8")
    if os.path.exists(a.out):
        sys.exit(f"이미 있음 (덮어쓰지 않음): {a.out}")
    db = json.load(open(os.path.join(a.ann, "gt_segments.json"), encoding="utf-8"))["database"]
    labels = collections.Counter(s["label"] for v in db.values() for s in v["annotation"])
    leg_labels = sorted(l for l in labels if "leg" in l)
    per = collections.defaultdict(lambda: collections.defaultdict(list))
    scans = collections.defaultdict(set)
    segs = []
    for scan, v in db.items():
        fu = scan.split("/")[0]
        scans[fu].add(scan)
        for s in v["annotation"]:
            if s["label"] in leg_labels:
                f0, f1 = s["segment"]
                dur = (f1 - f0 + 1) / FPS
                per[fu][s["label"]].append(dur)
                segs.append(dict(scan=scan, subset=v["subset"], label=s["label"], f0=f0, f1=f1, sec=round(dur, 2)))
    summary = {}
    for fu in sorted(per):
        summary[fu] = dict(scans=len(scans[fu]))
        for l, ds in sorted(per[fu].items()):
            ds = sorted(ds)
            summary[fu][l] = dict(n=len(ds), median_s=round(ds[len(ds) // 2], 2), total_min=round(sum(ds) / 60, 1))
    out = dict(source="IKEA-ASM action_annotations/gt_segments.json (CC BY-NC 4.0)", fps=FPS, all_labels=dict(labels.most_common()),
               leg_labels=leg_labels, summary=summary, segments=segs)
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    with open(a.out, "w", encoding="utf-8") as f:
        json.dump(out, f, ensure_ascii=False, indent=1)
    print("다리 라벨:", leg_labels)
    for fu, s in summary.items():
        print(fu, json.dumps(s, ensure_ascii=False))
    print("저장:", a.out)


if __name__ == "__main__":
    main()
