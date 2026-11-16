"""로봇(Xavier) 쪽 실행기 — 기본 dry-run (장치 명령 미전송). PC 추론 클라이언트를 기다린다.

  python3 deploy/tools/robot_runtime.py --backend fake --simulate --seconds 30 --port 47100 --log run.jsonl     # 하드웨어 없이 폐루프 시험
  python3 deploy/tools/robot_runtime.py --backend sdk --seconds 30 --port 47100 --log run.jsonl                  # 실제 팔 '읽기' + dry-run

--simulate 는 fake 백엔드에서만: 감독이 낸 목표를 가짜 팔에 적용. sdk 백엔드는 읽기 전용이라 목표는 기록만 된다.
"""
import argparse, json, os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from piper_runtime.backends import FakePiper, PiperSDKReader
from piper_runtime.transport import Server
from piper_runtime.executor import Runtime
from piper_runtime.supervisor import Supervisor, SupervisorCfg


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--backend", choices=["sdk", "fake"], default="fake")
    ap.add_argument("--simulate", action="store_true")
    ap.add_argument("--can", default="can0")
    ap.add_argument("--interface", default="v2")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=47100)
    ap.add_argument("--hz", type=float, default=50.0)
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--log")
    ap.add_argument("--max_obs_age", type=float, default=0.25)
    a = ap.parse_args()
    be = PiperSDKReader(a.can, a.interface) if a.backend == "sdk" else FakePiper()
    srv = Server(a.host, a.port)
    rt = Runtime(be, srv.accept, Supervisor(SupervisorCfg(max_obs_age=a.max_obs_age)), hz=a.hz, log_path=a.log,
                 simulate=a.simulate and a.backend == "fake")
    print("robot runtime: backend=%s mode=%s port=%d — 장치 명령 미전송" % (be.name, rt.mode, srv.port))
    try:
        rt.run(a.seconds)
    finally:
        srv.close()
    print(json.dumps(dict(counters=rt.sup.counters, last_reject=rt.sup.last_reject, stopped=rt.sup.stopped), ensure_ascii=False))


if __name__ == "__main__":
    main()
