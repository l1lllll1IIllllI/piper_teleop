"""pytest 없이 test_* 함수를 차례로 실행 (대상: FILES 의 두 파일. 다른 tests/test_*.py 는 각자 main() 으로 실행하는 예전 방식).

    python tests/run_tests.py                 # test_teleop_sim + test_hw_measure
    python tests/run_tests.py funnel,cbf      # 이름에 이 글자가 들어간 테스트만
    python tests/test_teleop_sim.py           # 그 파일만

piper_teleop 원본 위치는 환경변수 CASIL_PIPER_TELEOP (기본: <작업폴더>/external/piper_teleop_src/piper_teleop-main).
"""
import importlib.util
import os
import sys
import time
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
FILES = ["test_teleop_sim.py", "test_hw_measure.py"]


def run_namespace(ns, keys=None, label=""):
    """ns(모듈 globals) 안의 test_* 를 정의 순서대로 실행. 실패 수를 돌려줌."""
    names = [n for n, v in ns.items() if n.startswith("test_") and callable(v)
             and (keys is None or any(k in n for k in keys))]
    names.sort(key=lambda n: ns[n].__code__.co_firstlineno)
    ok = 0
    for n in names:
        t = time.time()
        try:
            ns[n]()
            ok += 1
            print(f"PASS {n} ({time.time() - t:.1f} s)", flush=True)
        except Exception:
            print(f"FAIL {n}", flush=True)
            traceback.print_exc(file=sys.stdout)
    print(f"{label}{ok}/{len(names)} 통과", flush=True)
    return len(names) - ok


def main(argv):
    keys = argv[0].split(",") if argv else None
    fails = 0
    for path in [os.path.join(HERE, f) for f in FILES]:
        name = os.path.splitext(os.path.basename(path))[0]
        spec = importlib.util.spec_from_file_location(name, path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        fails += run_namespace(vars(mod), keys, label=f"[{name}] ")
    print("전체 통과" if fails == 0 else f"실패 {fails}개")
    return 1 if fails else 0


if __name__ == "__main__":
    for s in (sys.stdout, sys.stderr):
        try:
            s.reconfigure(encoding="utf-8", errors="replace")
        except AttributeError:
            pass
    sys.path.insert(0, ROOT)
    sys.exit(main(sys.argv[1:]))
