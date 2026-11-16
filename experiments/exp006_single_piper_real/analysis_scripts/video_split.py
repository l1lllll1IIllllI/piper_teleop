"""exp006 B: 촬영 테이크를 그룹(split_group) 단위로 학습/검증/최종평가에 나눔.

  python video_split.py <테이크 상위 폴더> --frozen <frozen_test.json> --out <split.json> [--qc <qc_summary.json>] [--new_test 그룹,…]

최종평가 그룹은 처음 실행 때 frozen 파일에 고정되고 이후 바뀌지 않는다 (casil/single_arm/splits.py).
"""
import argparse, json, os, sys
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path.insert(0, ROOT)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("root")
    ap.add_argument("--frozen", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--qc")
    ap.add_argument("--new_test", default="")
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    from casil.single_arm.splits import make_split
    assert not os.path.exists(a.out), a.out
    qc = None
    if a.qc:
        qc = {d: v["status"] for d, v in json.load(open(a.qc, encoding="utf-8")).items()}
    r = make_split(a.root, a.frozen, seed=a.seed, qc_status=qc, new_test_groups=[g for g in a.new_test.split(",") if g])
    json.dump(r, open(a.out, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print("그룹:", r["groups"]); print("테이크 수(제외 빼고):", r["counts"])
    for x in r["leaks"] + [f"고정 test 그룹이 지금 없음: {g}" for g in r["frozen_groups_missing_now"]]:
        print("⚠️", x)


if __name__ == "__main__":
    main()
