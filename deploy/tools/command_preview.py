"""현장 도구 2 — 명령 출력 확인 (명령 미전송). 행동 궤적을 감독에 통과시켜 '보냈을' SDK 명령을 화면·파일로 보여 준다.

  python3 deploy/tools/command_preview.py --traj <에피소드.npz> [--backend sdk|fake|given --q0 "0,1.57,-1.35,0,0,0"] [--steps 50] [--out preview.jsonl]

- 궤적: exp006 C 의 에피소드 npz (q, grip, t). 행동 종류는 open_loop_replay 로 표시된다 (폐루프 정책 아님).
- 현재 자세: sdk(읽기 전용) / fake / given(--q0). 첫 목표가 현재 자세에서 max_jump 넘게 멀면 감독이 거부하는 것까지 확인.
- 출력: 틱마다 감독 결정, 목표(rad·°), SDK 정수 단위(JointCtrl 0.001°, GripperCtrl 0.001 mm). 어떤 장치 쓰기도 하지 않는다.
"""
import argparse, json, math, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from piper_runtime import protocol as P
from piper_runtime.supervisor import Supervisor
from piper_runtime.backends import FakePiper, PiperSDKReader, sdk_units


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--traj", required=True)
    ap.add_argument("--backend", choices=["sdk", "fake", "given"], default="given")
    ap.add_argument("--q0")
    ap.add_argument("--can", default="can0")
    ap.add_argument("--interface", default="v2")
    ap.add_argument("--steps", type=int, default=50)
    ap.add_argument("--chunk", type=int, default=16)
    ap.add_argument("--out")
    a = ap.parse_args()
    z = np.load(a.traj, allow_pickle=False)
    q, g, t = z["q"], z["grip"], z["t"]
    dt = float(np.median(np.diff(t)))
    if a.backend == "sdk":
        q0 = PiperSDKReader(a.can, a.interface).read()["q"]
    elif a.backend == "fake":
        q0 = list(q[0])
    else:
        q0 = [float(x) for x in a.q0.split(",")] if a.q0 else list(q[0])
    sup = Supervisor()
    sup.note_state(1, 0.0)
    msg = P.make("action", seq=1, ref_state_seq=1, kind="open_loop_replay", policy_id="preview:%s" % a.traj, dt=dt,
                 q_targets=q[:a.chunk].tolist(), grip_targets=g[:a.chunk].tolist())
    d = sup.offer(msg, 0.0, q0)
    print("현재 자세(°)", [round(math.degrees(x), 2) for x in q0], "| 첫 chunk 판정:", d)
    f = open(a.out, "w") if a.out else None
    k, n_rej = 0, 0
    cur = list(q0)                     # 미리보기 속 '현재 자세': 감독이 낸 목표를 그대로 따라간다고 가정, 거부·hold 면 그대로
    for i in range(a.steps):
        tt = i * dt
        if sup.chunk is None or tt - sup.chunk["t_start"] >= (len(sup.chunk["q"]) - 2) * dt:
            j = min(i, len(q) - 1)
            k += 1
            sup.note_state(k + 1, tt)
            m = P.make("action", seq=k + 1, ref_state_seq=k + 1, kind="open_loop_replay", policy_id="preview", dt=dt,
                       q_targets=q[j:j + a.chunk].tolist(), grip_targets=g[j:j + a.chunk].tolist())
            r = sup.offer(m, tt, cur)
            n_rej += 0 if r["accepted"] else 1
            if not r["accepted"]:
                print("  t=%.2f chunk 거부: %s" % (tt, r["reason"]))
        o = sup.tick(tt)
        rec = dict(t=round(tt, 3), decision=o["mode"], reason=o.get("reason"))
        if o.get("q_target") is not None:
            cur = list(o["q_target"])
            rec.update(q_deg=[round(math.degrees(x), 3) for x in o["q_target"]], sdk=sdk_units(o["q_target"], o["grip_target"]))
        if f:
            f.write(json.dumps(rec) + "\n")
        if i < 5 or i == a.steps - 1:
            print(rec)
    print("요약: 틱 %d, 거부된 chunk %d, 감독 카운터 %s — 장치에 보낸 명령 0 (미리보기)" % (a.steps, n_rej, sup.counters))
    if f:
        f.close()


if __name__ == "__main__":
    main()
