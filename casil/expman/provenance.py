"""코드·환경 출처 정보. 자격증명/비밀값은 수집하지 않는다 (환경변수 덤프 금지)."""
import hashlib, os, platform, shutil, socket, subprocess, sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
_FINGERPRINT_GLOBS = ("casil/**/*.py", "scripts/**/*.py", "configs/**/*.yaml", "experiments/**/*.yaml")


def code_fingerprint(root: Path = REPO_ROOT) -> str:
    """추적 대상 소스 파일 내용의 sha256 (git 이 없거나 미커밋 변경이 있어도 코드 상태 식별용)."""
    h = hashlib.sha256()
    files = sorted({p for g in _FINGERPRINT_GLOBS for p in root.glob(g) if p.is_file() and "__pycache__" not in p.parts})
    for p in files:
        h.update(p.relative_to(root).as_posix().encode())
        h.update(p.read_bytes().replace(b"\r\n", b"\n"))
    return "sha256:" + h.hexdigest()[:16]


def git_info(root: Path = REPO_ROOT) -> dict:
    git = shutil.which("git")
    if git is None:
        return dict(available=False, commit=None, branch=None, dirty=None, note="git 실행 파일 없음")
    def run(*a):
        r = subprocess.run([git, *a], cwd=root, capture_output=True, text=True, timeout=20)
        return r.stdout.strip() if r.returncode == 0 else None
    commit = run("rev-parse", "HEAD")
    if commit is None:
        return dict(available=True, commit=None, branch=None, dirty=None, note="git 저장소 아님 또는 커밋 없음")
    status = run("status", "--porcelain")
    return dict(available=True, commit=commit, branch=run("rev-parse", "--abbrev-ref", "HEAD"),
                dirty=bool(status), changed_files=[l[3:] for l in (status or "").splitlines()][:200], note=None)


def env_info() -> dict:
    info = dict(python=sys.version.split()[0], platform=platform.platform(), hostname=socket.gethostname(),
                cpu=platform.processor(), cpu_count=os.cpu_count())
    for mod in ("numpy", "torch", "mujoco", "h5py"):
        try:
            info[mod] = __import__(mod).__version__
        except Exception:
            info[mod] = None
    try:
        import torch
        info["cuda_available"] = bool(torch.cuda.is_available())
        info["cuda"] = torch.version.cuda
        info["gpu"] = torch.cuda.get_device_name(0) if torch.cuda.is_available() else None
    except Exception:
        pass
    return info


def sha256_file(path, chunk=1 << 20) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(chunk), b""):
            h.update(b)
    return "sha256:" + h.hexdigest()


def rel(path) -> str:
    """저장소 기준 POSIX 상대경로 (외부 경로면 절대경로 그대로)."""
    p = Path(path).resolve()
    try:
        return p.relative_to(REPO_ROOT).as_posix()
    except ValueError:
        return p.as_posix()
