"""PC 전용: 인터넷 없는 Xavier 로 USB 로 옮길 묶음 폴더 만들기.

  python deploy/tools/build_xavier_bundle.py --out C:\\Users\\PC\\Desktop\\Claude\\xavier_bundle_<날짜> [--policy <export_policy_npz 결과.npz>] [--no_download]

묶음 내용:
  code/deploy/piper_runtime, code/deploy/tools (Xavier 에서 쓰는 것만), install_xavier.sh, verify_xavier.py, BUNDLE_README.md
  wheels/   PyPI 에서 받은 linux_aarch64·cp38 휠 (numpy==1.24.4 — Python 3.8 을 지원하는 마지막 계열, python-can, piper_sdk 와 의존성)
  policy/   (선택) numpy 런타임용 정책 npz
  MANIFEST.sha256  모든 파일의 sha256
PyTorch(NVIDIA JetPack 휠)는 받지 않는다 — numpy 런타임으로 대신하며, 필요하면 BUNDLE_README 의 공식 주소·절차로 별도 반입.
"""
import argparse, hashlib, json, os, shutil, subprocess, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
DEPLOY = os.path.dirname(HERE)
XAVIER_TOOLS = ["state_read.py", "command_preview.py", "robot_runtime.py", "pc_client.py", "np_latency_bench.py"]
PIP_REQS = ["numpy==1.24.4", "python-can", "piper_sdk"]


def sha256(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--policy")
    ap.add_argument("--no_download", action="store_true")
    a = ap.parse_args()
    assert not os.path.exists(a.out), a.out
    code = os.path.join(a.out, "code", "deploy")
    shutil.copytree(os.path.join(DEPLOY, "piper_runtime"), os.path.join(code, "piper_runtime"), ignore=shutil.ignore_patterns("__pycache__"))
    os.makedirs(os.path.join(code, "tools"))
    for t in XAVIER_TOOLS:
        shutil.copy2(os.path.join(HERE, t), os.path.join(code, "tools", t))
    for f in ("install_xavier.sh", "verify_xavier.py", "BUNDLE_README.md"):
        shutil.copy2(os.path.join(DEPLOY, "xavier", f), os.path.join(a.out, f))
    if a.policy:
        os.makedirs(os.path.join(a.out, "policy"))
        shutil.copy2(a.policy, os.path.join(a.out, "policy", os.path.basename(a.policy)))
    log = {}
    if not a.no_download:
        wd = os.path.join(a.out, "wheels")
        cmd = [sys.executable, "-m", "pip", "download", "--dest", wd, "--only-binary=:all:", "--python-version", "3.8",
               "--implementation", "cp", "--abi", "cp38", "--platform", "manylinux2014_aarch64", "--platform", "manylinux_2_17_aarch64",
               "--platform", "linux_aarch64", "--platform", "any"] + PIP_REQS
        r = subprocess.run(cmd, capture_output=True, text=True)
        log = dict(cmd=" ".join(cmd), returncode=r.returncode, stdout_tail=r.stdout[-3000:], stderr_tail=r.stderr[-3000:])
        print(r.stdout[-2000:], r.stderr[-2000:])
    files = []
    for dp, dn, fn in os.walk(a.out):
        for f in fn:
            p = os.path.join(dp, f)
            files.append((os.path.relpath(p, a.out).replace("\\", "/"), sha256(p), os.path.getsize(p)))
    with open(os.path.join(a.out, "MANIFEST.sha256"), "w", newline="\n") as f:
        for rel, h, n in sorted(files):
            f.write("%s  %s\n" % (h, rel))
    json.dump(dict(built=time.strftime("%Y-%m-%d %H:%M:%S"), pip=log, n_files=len(files), bytes=sum(n for _, _, n in files),
                   files=[dict(path=r, size=n) for r, _, n in sorted(files)]), open(os.path.join(a.out, "bundle_info.json"), "w"), indent=1)
    print("묶음", a.out, "파일", len(files), "크기 MB", round(sum(n for _, _, n in files) / 1e6, 1))


if __name__ == "__main__":
    main()
