"""exp006 C: 에피소드 파일들(사람 영상·전문가 등) → single_arm_demo h5 + 정규화 통계(train 만) + 출처별 비교.

  python build_demo_dataset.py --episodes <폴더> [<폴더> …] --out <dataset.h5> [--human_split <video_split.py 출력 split.json>]
                               [--frozen_test <json>] [--norm_sources human_video,kinematic_expert]

- 사람 영상 에피소드의 split 은 video_split.py 결과(그룹 단위·최종평가 고정)를 그대로 쓴다. 없으면 split_group 으로 이 스크립트가 나눔.
- 사용 불가(제외) 에피소드도 manifest 에 이유와 함께 남긴다 (h5 에는 배열이 있는 것만).
- 정규화 통계는 train split · usable · 학습 가능 프레임만 (출처 선택 가능). 비교 지표는 출처 × split 별 (계획 단계 지표).
"""
import argparse, glob, json, os, sys
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path.insert(0, ROOT)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--episodes", nargs="+", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--human_split")
    ap.add_argument("--frozen_test")
    ap.add_argument("--norm_sources", default="")
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    from casil.single_arm.demo_dataset import load_episode, assign_groups, write_dataset, norm_stats, source_metrics
    out = a.out if os.path.isabs(a.out) else os.path.join(ROOT, a.out)
    assert not os.path.exists(out), out
    eps = []
    for d in a.episodes:
        for p in sorted(glob.glob(os.path.join(d, "ep_*.npz"))):
            eps.append((p,) + load_episode(p))
    human_split = {}
    if a.human_split:
        for t in json.load(open(a.human_split, encoding="utf-8"))["takes"]:
            human_split[t["take_id"]] = None if t["excluded"] else t["split"]
    frozen = set(json.load(open(a.frozen_test, encoding="utf-8"))["test_groups"]) if a.frozen_test else None
    by_src = {}
    for p, ep, plan, attrs, has in eps:
        by_src.setdefault(attrs["source_type"], set()).add(attrs.get("split_group"))
    gsplit = {s: assign_groups([g for g in gs if g], seed=a.seed, frozen_test=frozen) for s, gs in by_src.items()}
    write, manifest = [], []
    for p, ep, plan, attrs, has in eps:
        sp = human_split.get(attrs.get("take_id")) if attrs["source_type"] == "human_video" and human_split else gsplit[attrs["source_type"]].get(attrs.get("split_group"))
        attrs = dict(attrs, split=sp)
        manifest.append(dict(file=p, ep_id=ep, source_type=attrs["source_type"], split=sp, usable=plan["usable"], has_arrays=has,
                             excluded_reasons=plan["excluded_reasons"]))
        if has and sp in ("train", "val", "test"):
            write.append(dict(ep_id=ep, plan=plan, attrs=attrs))
    write_dataset(out, write, note="planned_kinematic — 실행·물리 검증 전. 출처별로 따로 평가할 것")
    srcs = [s for s in a.norm_sources.split(",") if s] or None
    stats = norm_stats(out, sources=srcs)
    base = os.path.splitext(out)[0]
    json.dump(stats, open(base + "_norm_train.json", "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    met = source_metrics(out)
    json.dump(dict(manifest=manifest, metrics=met), open(base + "_manifest.json", "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
    print("h5 에피소드", len(write), "/ 전체", len(eps)); print(json.dumps(met, ensure_ascii=False, indent=1, default=float))
    print("정규화 통계: train 에피소드", len(stats.get("used_episodes", [])), "프레임", stats.get("n_frames"))


if __name__ == "__main__":
    main()
