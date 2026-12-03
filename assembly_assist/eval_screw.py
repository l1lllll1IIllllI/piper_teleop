"""조이기 단독 평가 (집기 없이: 다리를 쥐고 소켓 위에 든 상태에서 시작). 5 Hz 로 기록한다: 높이, 기울기, 동작의 상태와 나사 깊이, 다리에 닿은 것 (상판 제외, 그 사이의 최대 힘). 나사산 위상은 LEG_YAW (deg).
   실행: LEG_YAW=60 eval_screw.py out.json [off_x off_y (mm)]"""
import os, sys, json, numpy as np, mujoco, piper_scene as P, piper_engage as E, piper_bimanual as B, leg_vision
B.set_left("collar"); off = [float(v) / 1000 for v in sys.argv[2:4]] if len(sys.argv) > 3 else [0.0, 0.0]; s = E.Setup(offset=off, tilt_source="vision", left_pose=B.left_pose); m, d = s.r.m, s.r.d; lid = m.body("leg").id; f = np.zeros(6); acc = {}; rows = []; last = [-1.0]
def hook(r, sk, e):
    for i in range(d.ncon):
        c = d.contact[i]; b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
        if lid not in (b1, b2): continue
        o = m.body(b2 if b1 == lid else b1).name
        if o == "plate": continue
        mujoco.mj_contactForce(m, d, i, f); acc[o] = max(acc.get(o, 0.0), float(f[0]))
    if e is None or d.time - last[0] < 0.1995: return True
    last[0] = d.time; rows.append(dict(t=e["t"], st=e["state"], sk=sk.state, h=1000 * e["h"], hm=1000 * e["h_meas"], tilt=e["tilt"], lat=1000 * e["lat"], az=e["az_w"], turns=e["turns"], leg_turn=e["leg_turn"], thread=float(getattr(sk, "thread", 0.0)) / P.LEAD, seated=bool(getattr(sk, "seated", False)), n_re=e["n_re"], Fp=e["F_press"], Fl=e["F_lat"], adm=1000 * e["xy_adm"], xy=[1000 * v for v in e["xy_cmd"]], ik=1000 * e["ik"], lim=e["lim"], touch={k: round(v, 1) for k, v in acc.items()})); acc.clear(); return True
eye = leg_vision.LegEye(s.r); why = []; _look = eye.look
def look(*a, **k):
    m_ = _look(*a, **k)
    why.append((round(float(d.time), 1), "ok" if m_ is not None else str(eye.why))); return m_
eye.look = look
log, sk = B.run(s, t_max=260.0, on_cycle=hook, bimanual=False, eye=eye); eye.close(); res = B.score(s, log); res.update(skill=sk.state, why=getattr(sk, "why", ""), sim_s=log[-1]["t"], yaw=float(os.environ.get("LEG_YAW", 0)), hist=[(round(a, 1), b) for a, b in getattr(sk, "log", [])])
res["looks_tail"] = why[-24:]; res["n_catch"] = int(getattr(sk, "n_catch", 0)); res["n_sup"] = int(getattr(sk, "n_sup", 0)); res["sup_log"] = getattr(sk, "sup_log", []); res["n_re"] = int(log[-1]["n_re"]); res["rejected"] = sum(1 for w in why if w[1] != "ok"); res["looks"] = len(why)
json.dump(dict(res=res, rows=rows), open(sys.argv[1], "w")); print("RESULT", res)
