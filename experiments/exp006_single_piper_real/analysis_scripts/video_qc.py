"""exp006 B: 촬영 테이크 품질 검사.

  python video_qc.py <테이크 폴더 또는 여러 테이크가 든 상위 폴더> [--out <보고 폴더>] [--hands]

테이크마다 qc_<take_id>.json 과 전체 요약 qc_summary.json 을 --out 에 쓴다 (없으면 화면만).
실제 영상이 없는 지금은 tests/test_video_io_qc.py 의 합성 테이크(임시 폴더)로만 동작을 확인했다.
"""
import argparse, json, os, sys
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path.insert(0, ROOT)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("path")
    ap.add_argument("--out")
    ap.add_argument("--hands", action="store_true", help="MediaPipe 손 검출 비율도 계산 (느림)")
    a = ap.parse_args()
    from casil.single_arm.video_io import find_takes
    from casil.single_arm.video_qc import run_qc, QCConfig
    takes = find_takes(a.path)
    if not takes:
        print("take.json 이 있는 폴더 없음:", a.path); sys.exit(1)
    if a.out:
        assert not os.path.exists(a.out), a.out
        os.makedirs(a.out)
    summ = {}
    for d in takes:
        rep = run_qc(d, QCConfig(hands=a.hands))
        summ[d] = dict(take_id=rep["take_id"], status=rep["status"], checks={k: v["status"] for k, v in rep["checks"].items()})
        print(f"{rep['take_id']}: {rep['status']}  " + " ".join(f"{k}={v['status']}" for k, v in rep["checks"].items()))
        for k, v in rep["checks"].items():
            for msg in (v.get("errors") or []) + (v.get("warnings") or []) + ([v["reason"]] if v.get("reason") else []):
                print(f"   {k}: {msg}")
        if a.out:
            json.dump(rep, open(os.path.join(a.out, f"qc_{rep['take_id']}.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    if a.out:
        json.dump(summ, open(os.path.join(a.out, "qc_summary.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)


if __name__ == "__main__":
    main()
