"""현장 도구 1 — 상태 읽기 전용 (Xavier, Python 3.8). 어떤 명령도 보내지 않는다.

  python3 deploy/tools/state_read.py --backend sdk --can can0 --interface v2 --seconds 10 --hz 100 --out state.jsonl
  python3 deploy/tools/state_read.py --backend fake --seconds 2          # 하드웨어 없이 형식 확인

출력: 화면에 1 초마다 관절(°)·그리퍼(mm)·effort(SDK 원값)·실제 읽기 주기, --out 에 JSON 한 줄/읽기.
끝에 요약: 읽기 수, 실제 주기(중앙·최대 간격), 관절별 변화 범위(정지 상태면 엔코더 잡음 크기), 펌웨어 문자열.
확인할 것: (1) 관절 값이 팔 자세와 맞는지(부호·영점), (2) 그리퍼 폭, (3) effort 가 오는지, (4) 원하는 제어 주기로 읽히는지.
"""
import argparse, json, math, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from piper_runtime.backends import FakePiper, PiperSDKReader


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--backend", choices=["sdk", "fake"], default="sdk")
    ap.add_argument("--can", default="can0")
    ap.add_argument("--interface", choices=["v1", "v2", "v3"], default="v2")
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--hz", type=float, default=100.0)
    ap.add_argument("--out")
    a = ap.parse_args()
    be = PiperSDKReader(a.can, a.interface) if a.backend == "sdk" else FakePiper()
    print("backend", be.name, "firmware", getattr(be, "firmware", "-"), "| 쓰기 명령 없음 (읽기 전용)")
    f = open(a.out, "w") if a.out else None
    ts, Q = [], []
    t_end = time.monotonic() + a.seconds
    t_print = 0.0
    while time.monotonic() < t_end:
        s = be.read()
        ts.append(s["t_mono"]); Q.append(s["q"])
        if f:
            f.write(json.dumps(s) + "\n")
        if s["t_mono"] - t_print >= 1.0:
            t_print = s["t_mono"]
            print("q(deg)", [round(math.degrees(x), 2) for x in s["q"]], "grip(mm)", round(s["grip"] * 1000, 1) if s["grip"] == s["grip"] else None,
                  "effort", s.get("effort"), "flags", s.get("flags"))
        time.sleep(max(0.0, 1.0 / a.hz - 0.0005))
    if f:
        f.close()
    import numpy as np
    dt = np.diff(ts); Q = np.asarray(Q)
    summ = dict(n=len(ts), rate_hz=float(1 / np.median(dt)) if len(dt) else None, dt_max_s=float(dt.max()) if len(dt) else None,
                joint_range_deg=[round(float(np.degrees(Q[:, j].max() - Q[:, j].min())), 4) for j in range(6)],
                firmware=str(getattr(be, "firmware", "-")), backend=be.name)
    print(json.dumps(summ, ensure_ascii=False))


if __name__ == "__main__":
    main()
