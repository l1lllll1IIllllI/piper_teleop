"""추론 패키지 생성 (Windows→GitHub Releases→Ubuntu 전달용). 업로드는 하지 않는다.

  python scripts/package_inference.py --run runs/EXP-002/<run_id> --out dist
포함: validation 기준 선택 checkpoint(infer_*.pt), config_resolved.yaml, manifest.json, 데이터 manifest, 환경 설정, 패키지 버전, sha256 목록.
재개용 checkpoint(resume_*.pt: optimizer·scheduler·RNG)는 --with-resume 일 때만 별도 zip 으로 만든다.
"""
import argparse, json, os, sys, zipfile
from pathlib import Path
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from casil.expman.provenance import REPO_ROOT, sha256_file, env_info, code_fingerprint, git_info, rel
from casil.expman.run import atomic_write_json, now_iso


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    ap.add_argument("--out", default="dist")
    ap.add_argument("--with-resume", action="store_true")
    a = ap.parse_args()
    rd = Path(a.run).resolve()
    man = json.loads((rd / "manifest.json").read_text(encoding="utf-8"))
    if man["status"] != "completed" or not man.get("best_checkpoint"):
        sys.exit("completed 이고 best_checkpoint 가 있는 run 만 패키징")
    ck = REPO_ROOT / man["best_checkpoint"]["checkpoint"]
    files = [ck, rd / "config_resolved.yaml", rd / "manifest.json"]
    dm = REPO_ROOT / "data" / man["axes"]["dataset_id"] / "data_manifest.json"
    if dm.exists():
        files.append(dm)
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    pkg = dict(created=now_iso(), run_id=man["run_id"], experiment_id=man["experiment_id"], checkpoint=rel(ck),
               selection=man["best_checkpoint"], eval_seed_ranges=dict(val=[300000, 300999], test=[200000, 200999]),
               env=env_info(), git=git_info(), code_fingerprint=code_fingerprint(),
               files={rel(f): sha256_file(f) for f in files},
               note="env asset 은 코드(casil/envs/peg_insert.py)가 MJCF 를 생성 — 별도 파일 없음")
    atomic_write_json(out / f"{man['run_id']}_infer_manifest.json", pkg)
    zp = out / f"{man['run_id']}_infer.zip"
    with zipfile.ZipFile(zp, "w", zipfile.ZIP_DEFLATED) as z:
        for f in files:
            z.write(f, rel(f))
        z.write(out / f"{man['run_id']}_infer_manifest.json", "PACKAGE_MANIFEST.json")
    print(f"{rel(zp)}  sha256={sha256_file(zp)}")
    if a.with_resume:
        rs = sorted((rd / "checkpoints").glob("resume_*.pt"))
        zr = out / f"{man['run_id']}_resume.zip"
        with zipfile.ZipFile(zr, "w", zipfile.ZIP_DEFLATED) as z:
            for f in rs + [rd / "config_resolved.yaml", rd / "manifest.json"]:
                z.write(f, rel(f))
        print(f"{rel(zr)}  sha256={sha256_file(zr)}")


if __name__ == "__main__":
    main()
