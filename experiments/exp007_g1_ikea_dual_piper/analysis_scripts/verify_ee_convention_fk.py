"""G1 관절값(robot_q_current[7:36]) → menagerie g1.xml FK 손목 자세와 데이터 ee_state 회전 3 값을 비교해 회전 표기 확정.

메시 없이 운동학만 쓰므로 g1.xml 에서 mesh asset·mesh geom 을 지우고 컴파일.
판정: 올바른 표기면 R_fk(t)ᵀ R_ee(t) 가 시간에 대해 상수 (손 프레임 고정 오프셋) → 그 흩어짐(°)이 가장 작은 표기.
위치도 비교: p_ee(t) − p_fk(t) 를 손목 좌표로 본 오프셋의 흩어짐 (mm).
"""
import argparse
import json
import os
import re
import sys

import mujoco
import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..")))
from casil.teleop_sim.g1_data import CONVENTIONS, G1Blocks, rot_from, rotvec_of  # noqa: E402

G1_XML = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", "third_party", "unitree_g1_menagerie", "g1.xml"))


def load_g1():
    x = open(G1_XML, encoding="utf-8").read()
    x = re.sub(r"<mesh [^>]*/>", "", x)
    x = re.sub(r"<geom [^>]*mesh=\"[^\"]*\"[^>]*/>", "", x)
    x = re.sub(r'meshdir="[^"]*"', "", x)
    return mujoco.MjModel.from_xml_string(x)


ap = argparse.ArgumentParser()
ap.add_argument("--n_blocks", type=int, default=60)
ap.add_argument("--out", required=True)
args = ap.parse_args()

m = load_g1()
d = mujoco.MjData(m)
hinge = [j for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE]
names = [m.joint(j).name for j in hinge]
assert len(hinge) == 29, len(hinge)
qadr = np.array([m.jnt_qposadr[j] for j in hinge])
pelvis = m.body("pelvis").id
hand_body = {"L": m.body("left_wrist_yaw_link").id, "R": m.body("right_wrist_yaw_link").id}

D = G1Blocks()
rng = np.random.default_rng(0)
stats = {c: {"L": [], "R": []} for c in CONVENTIONS}
pos_spread = {"L": [], "R": []}
for i in rng.choice(len(D), args.n_blocks, replace=False):
    b = D.get(int(i))
    q = b["q"].astype(float)[::5]
    ee = b["ee"].astype(float)[::5]
    Rfk = {"L": [], "R": []}; pfk = {"L": [], "R": []}
    for t in range(len(q)):
        d.qpos[:] = 0; d.qpos[3] = 1.0
        d.qpos[qadr] = q[t, 7:36]
        mujoco.mj_kinematics(m, d)
        Rp = d.xmat[pelvis].reshape(3, 3); pp = d.xpos[pelvis]
        for s in "LR":
            Rfk[s].append(Rp.T @ d.xmat[hand_body[s]].reshape(3, 3))
            pfk[s].append(Rp.T @ (d.xpos[hand_body[s]] - pp))
    for s, o in (("L", 0), ("R", 6)):
        Rf = np.array(Rfk[s]); pf = np.array(pfk[s])
        for c in CONVENTIONS:
            Re = rot_from(c, ee[:, o + 3:o + 6])
            off = np.array([rotvec_of(Rf[t].T @ Re[t]) for t in range(len(Rf))])
            # 상수 오프셋 주변 흩어짐: 평균 오프셋 기준 각도 편차 중간값
            Rm = np.array([np.eye(3)])
            ref = Rf[0].T @ Re[0]
            dev = [np.degrees(np.linalg.norm(rotvec_of(ref.T @ (Rf[t].T @ Re[t])))) for t in range(len(Rf))]
            stats[c][s].append(float(np.median(dev)))
        loc = np.array([Rf[t].T @ (ee[t, o:o + 3] - pf[t]) for t in range(len(Rf))])
        pos_spread[s].append(float(np.median(np.linalg.norm(loc - np.median(loc, 0), axis=1)) * 1000))
summary = {c: {s: float(np.median(v)) for s, v in st.items()} for c, st in stats.items()}
best = min(summary, key=lambda c: summary[c]["L"] + summary[c]["R"])
out = dict(joint_order_from_g1_xml=names, rot_offset_deviation_deg_median=summary, best=best,
           wrist_frame_position_offset_spread_mm_median={s: float(np.median(v)) for s, v in pos_spread.items()},
           note="dev = |R_fk(t)^T R_ee(t)| 의 t=0 대비 변화 (상수면 0). 손목 body = *_wrist_yaw_link (menagerie g1.xml).")
print(json.dumps(out, ensure_ascii=False, indent=1))
os.makedirs(os.path.dirname(args.out), exist_ok=True)
json.dump(out, open(args.out, "w", encoding="utf-8"), ensure_ascii=False, indent=2)
