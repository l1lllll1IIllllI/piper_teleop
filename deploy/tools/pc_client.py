"""PC 쪽 추론 클라이언트 — 로봇 실행기(robot_runtime.py)에 붙어 state 를 받고 action 을 보냄.

  python deploy/tools/pc_client.py --host <xavier IP 또는 127.0.0.1> --port 47100 --policy replay:<에피소드.npz> --seconds 20
  python deploy/tools/pc_client.py --policy hold --seconds 10                      # 통신·지연만 시험

출력 요약: 보낸 action 수, 추론 시간 중앙·최대, 하트비트 왕복 시간 중앙·최대 (LAN 측정은 현장에서 — 미측정).
"""
import argparse, json, os, sys, time
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from piper_runtime.transport import connect
from piper_runtime.pc_client import Client, HoldPolicy, ReplayPolicy


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=47100)
    ap.add_argument("--policy", default="hold")
    ap.add_argument("--execute", type=int, default=8)
    ap.add_argument("--seconds", type=float, default=10.0)
    a = ap.parse_args()
    pol = HoldPolicy() if a.policy == "hold" else ReplayPolicy(a.policy.split(":", 1)[1])
    cl = Client(connect(a.host, a.port), pol, execute=a.execute)
    t_end = time.monotonic() + a.seconds
    t_hb = 0.0
    while time.monotonic() < t_end and not cl.conn.closed:
        cl.step()
        if time.monotonic() - t_hb > 0.2:
            cl.heartbeat(); t_hb = time.monotonic()
        time.sleep(0.002)
    r = lambda v: None if not v else dict(median_ms=round(1000 * float(np.median(v)), 2), max_ms=round(1000 * float(np.max(v)), 2))
    print(json.dumps(dict(sent=cl.sent, kind=pol.kind, infer=r(cl.infer), rtt=r(cl.rtt), bad_lines=cl.conn.bad), ensure_ascii=False))


if __name__ == "__main__":
    main()
