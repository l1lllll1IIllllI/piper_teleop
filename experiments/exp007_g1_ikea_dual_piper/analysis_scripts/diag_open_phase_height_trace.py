"""열린 구간에서 측정 높이가 목표보다 위로 뜨는 이유: 프레임마다 목표 z / FK(q_target) z / FK(q_cmd) z / 측정 z, 경고, 관절 오차.
사용: open_trace.py <seed> <t0> <t1>"""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, ROOT); sys.path.insert(0, HERE)
seed, t0, t1 = int(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])

from gen_statgen_demos import env_params  # noqa: E402
import casil.teleop_sim.replay as RP  # noqa: E402
from casil.teleop_sim import mj_kin  # noqa: E402
from casil.teleop_sim.scene import DualPiperSim, SimSpec  # noqa: E402
from casil.teleop_sim.twist_policy import Policy, _HandHist, _obs  # noqa: E402

sim = DualPiperSim(SimSpec())
ex = RP.HandExecutor(sim, seed, env_params(seed), realtime=False)
assert ex.ok
K, tele, arm = ex.K, ex.tele["R"], ex.arms["R"]
fkz = lambda q: float(K.fk(q, mj_kin.TCP_OFFSET)[2, 3])
last = {}
orig_cp = RP.concentric_palm


def cp(tele_, sim_, st, o_tool, **kw):
    st = orig_cp(tele_, sim_, st, o_tool, **kw)
    ref = tele_.ref
    last["zt"] = float(ref["T"][2, 3] + (st.palm[2] - ref["palm"][2]))
    return st


RP.concentric_palm = cp
pol = Policy(os.path.join(ROOT, "runs", "exp007v2h_hand_mlp_s0", "best.pt"))
pol.reset()
H = _HandHist()
ex.step(0.0, True)
chunk, j, base = None, 0, 0.0
print("   t    want gate yaw°   목표z  FK(tgt) FK(cmd)  측정z  |tgt-cmd|° cmd-측정°[J2,J3,J5,J6]            grip  경고")
while sim.time < t1:
    pol.push(np.concatenate([_obs(sim), H.extra()]))
    if chunk is None or j >= pol.execute:
        chunk = pol.predict(); j, base = 0, H.yaw[-1]
    y, c = base + chunk[j, 0], bool(chunk[j, 1] > 0.5)
    ex.step(y, c); H.add(y, c); j += 1
    if sim.time >= t0:
        q = sim.q("R")
        e = np.degrees(arm.q_cmd - q)
        p, _ = sim.tcp_world("R")
        print(f"{sim.time:7.2f} {int(c)}    {int(ex.gate.closed)}  {np.degrees(y):7.1f} {1000*last['zt']:7.1f} {1000*fkz(arm.q_target):7.1f} {1000*fkz(arm.q_cmd):7.1f} "
              f"{1000*(p[2]-sim.base['R'][2]):7.1f}  {np.degrees(np.max(np.abs(arm.q_target-arm.q_cmd))):6.1f}   "
              f"[{e[1]:5.1f},{e[2]:5.1f},{e[4]:5.1f},{e[5]:6.1f}]  {sim.gripper_opening('R'):5.2f}  {tele.warn}")
