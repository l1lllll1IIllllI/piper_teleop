"""Xavier 설치 점검 (팔·CAN 없이 실행 가능). python3 verify_xavier.py
1) 패키지 import·버전  2) numpy 정책 추론 1 회 (policy/ 에 npz 가 있으면) + 지연  3) 가짜 팔 루프백 (로봇 실행기 ↔ PC 클라이언트, 같은 기계)
4) CAN 장치·커널 모듈 존재 여부만 조회 (활성화하지 않음).
"""
import glob, json, os, platform, subprocess, sys, threading, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "code", "deploy"))
out = dict(machine=platform.machine(), python=platform.python_version())
try:
    import numpy as np
    out["numpy"] = np.__version__
except Exception as e:
    out["numpy"] = "FAIL %s" % e
for mod in ("can", "piper_sdk"):
    try:
        m = __import__(mod)
        out[mod] = getattr(m, "__version__", "ok")
    except Exception as e:
        out[mod] = "FAIL %s" % e
pols = glob.glob(os.path.join(HERE, "policy", "*.npz"))
if pols:
    from piper_runtime.np_policy import NpPolicy
    for s in (50, 20):
        p = NpPolicy(pols[0], ddim_steps=s)
        x = np.zeros((1, len(p.stats["x_mean"])))
        p.forward_norm(x)
        ts = []
        for _ in range(5):
            t0 = time.perf_counter(); p.forward_norm(x); ts.append(time.perf_counter() - t0)
        out["np_policy_ddim%d_ms_median" % s] = round(1000 * sorted(ts)[2], 1)
from piper_runtime.backends import FakePiper
from piper_runtime.transport import Server, connect
from piper_runtime.executor import Runtime
from piper_runtime.pc_client import Client, HoldPolicy
srv = Server("127.0.0.1", 0)
rt = Runtime(FakePiper(), srv.accept, hz=50, simulate=True)
th = threading.Thread(target=rt.run, args=(2.0,)); th.start(); time.sleep(0.05)
cl = Client(connect("127.0.0.1", srv.port), HoldPolicy())
t0 = time.monotonic()
while time.monotonic() - t0 < 1.8:
    cl.step(); time.sleep(0.002)
th.join(); srv.close()
out["loopback"] = dict(rt.sup.counters, last_reject=rt.sup.last_reject)
try:
    out["can_ifaces"] = subprocess.run(["ip", "-br", "link"], capture_output=True, text=True).stdout.split("\n")
    out["can_modules"] = [l for l in open("/proc/modules").read().split("\n") if l.startswith(("gs_usb", "can", "mttcan"))]
except Exception as e:
    out["can_check"] = "skip %s" % e
print(json.dumps(out, ensure_ascii=False, indent=1))
