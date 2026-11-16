"""잡는 높이가 올라가는 원인 추적: reanchor_measured 호출마다 기준 높이(ref T z) 전/후, 측정 TCP z, 관절 오차를 기록 (읽기만).
사용: ratchet_probe.py <seed> <max_sec> [overrides.json]"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, ROOT); sys.path.insert(0, HERE)

seed, max_sec = int(sys.argv[1]), float(sys.argv[2])
ov = json.load(open(sys.argv[3])) if len(sys.argv) > 3 else {}

from gen_statgen_demos import env_params  # noqa: E402
import casil.teleop_sim.replay as RP  # noqa: E402
from casil.teleop_sim.scene import DualPiperSim, SimSpec  # noqa: E402
from casil.teleop_sim.twist_policy import Policy, _HandHist, _obs  # noqa: E402

sim = DualPiperSim(SimSpec(**ov.get("sim", {})))
ex = RP.HandExecutor(sim, seed, env_params(seed), realtime=False)
assert ex.ok
ev = []
orig = RP.reanchor_measured


def patched(tele, arm, sim_, a, st):
    z0 = float(tele.ref["T"][2, 3])
    q_cmd = arm._q_cmd.copy()
    q = sim_.q(a)
    tip, lax, _ = sim_.leg_pose()
    p, _ = sim_.tcp_world("R")
    orig(tele, arm, sim_, a, st)
    z1 = float(tele.ref["T"][2, 3])
    ev.append(dict(t=sim_.time, z0=z0, z1=z1, tcp_z=float(p[2] - sim_.base["R"][2]), h=float((p - tip) @ lax),
                   qerr_deg=np.degrees(q_cmd - q).round(2).tolist(), grip_open=sim_.gripper_opening("R"),
                   tilt=float(np.degrees(np.arccos(np.clip(lax[2], -1, 1)))), turns=float((sim_.threads[0].last or {}).get("turns", 0.0))))


RP.reanchor_measured = patched
pol = Policy(os.path.join(ROOT, "runs", "exp007v2h_hand_mlp_s0", "best.pt"))
pol.reset()
H = _HandHist()
ex.step(0.0, True)
chunk, j, base = None, 0, 0.0
fr = []
while sim.time < max_sec and not sim.threads[0].tight:
    pol.push(np.concatenate([_obs(sim), H.extra()]))
    if chunk is None or j >= pol.execute:
        chunk = pol.predict(); j, base = 0, H.yaw[-1]
    y, c = base + chunk[j, 0], bool(chunk[j, 1] > 0.5)
    n0 = len(ev)
    ex.step(y, c); H.add(y, c); j += 1
    if len(ev) > n0:
        ev[-1]["to_closed"] = bool(ex.gate.closed)
    p, _ = sim.tcp_world("R")
    fr.append([sim.time, float(ex.gate.closed), float(ex.tele["R"].ref["T"][2, 3]), float(p[2] - sim.base["R"][2])])

fr = np.array(fr)
print(f"seed {seed} t_end {sim.time:.1f} tight {sim.threads[0].tight} reanchor {len(ev)}")
print("  t      전환   기준z전  기준z후  Δ(mm)  측정tcp_z  축높이mm  기울기  grip  turns  관절오차(명령−측정,°)")
for e in ev:
    print(f"  {e['t']:6.2f} {'닫힘' if e['to_closed'] else '열림'} {1000*e['z0']:7.1f} {1000*e['z1']:7.1f} {1000*(e['z1']-e['z0']):6.1f} "
          f"{1000*e['tcp_z']:8.1f} {1000*e['h']:7.1f} {e['tilt']:5.2f} {e['grip_open']:5.2f} {e['turns']:.3f}  {e['qerr_deg']}")
for k, name in ((True, "닫힘으로 전환"), (False, "열림으로 전환")):
    d = np.array([1000 * (e["z1"] - e["z0"]) for e in ev if e["to_closed"] == k])
    if len(d):
        print(f"{name}: n={len(d)} 합 {d.sum():.1f} mm, 중앙 {np.median(d):.2f}, 범위 {d.min():.1f}..{d.max():.1f}")
for g, name in ((1.0, "닫힌 구간"), (0.0, "열린 구간")):
    m = fr[:, 1] == g
    d = 1000 * (fr[m, 3] - fr[m, 2])
    print(f"{name} 프레임: 측정z−기준z 중앙 {np.median(d):.2f} mm, p10 {np.percentile(d,10):.2f}, p90 {np.percentile(d,90):.2f}")
