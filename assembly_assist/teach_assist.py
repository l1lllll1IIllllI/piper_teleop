"""교시 보조를 처음부터 끝까지 잇는다 (시뮬레이션):  조작자가 큰 움직임만 주면, 로봇이 단계를 알아채 집기 · 맞추기 · 조이기를 넘겨받는다.

    reach    조작자가 다리 쪽으로 손을 뻗는다 (로봇 손은 조작자의 지령을 따라감). 카메라는 그 근처의 다리를 잰다
    pick     조작자의 지령이 다리의 쥘 자리에서 6 cm 안으로 오면 로봇이 넘겨받는다: 카메라로 잰 쥘 자리로 보정 → 다가가 쥠 → 조금 들어 올림 → 돌려줌
    carry    조작자가 다리를 소켓 쪽으로 옮긴다 (로봇은 다리를 세운 채 따라감. 손의 방위각은 로봇이 정함)
    insert   나사 끝이 믿는 소켓 축에서 4 cm 안, 윗면에서 6 cm 안으로 오면 로봇이 넘겨받는다: 맞추기 · 세우기 · 조이기 (piper_bimanual.run)
    release  물렸으면 손을 놓고 물러난다

    조작자는 대역이다 (Operator): 쥘 점의 목표 위치만 주고, 일부러 cm 수준으로 틀린다. 실제 사람의 손 궤적이 아니다.
    다리가 어디쯤 있는지 (처음 3 cm 오차) 는 '어디에' 층이 준다고 본다 (여기서는 참값에 오차를 더한 대역). 그 뒤는 카메라 측정 (leg_vision) 뿐이다.
    가정: 다리는 탁자 위에 나사 쪽을 아래로 서 있다 (누워 있는 다리를 집어 세우는 것은 아직 하지 않음)."""
import os, sys, time, json, numpy as np, mujoco
import piper_scene as P, piper_engage as E, piper_bimanual as B, piper_kin as K

R_PICK, R_INSERT, H_INSERT = 0.06, 0.04, 0.06      # 넘겨받는 범위: 쥘 자리까지 (m), 소켓 축까지 (m), 소켓 윗면 위로 (m)
LIFT = 0.03                                         # 쥔 뒤 들어 올리는 높이 (m)
KI = 8.0
PICK_BACK = 0.06                                    # 집을 때 다리 앞에서 물러나 있는 거리 (m). 여기서 손이 제자리에 왔는지 보고 다가간다
AZ_RATE = 30.0                                      # 손의 방위각을 바꾸는 빠르기 (deg/s)


def minjerk(u): u = float(np.clip(u, 0, 1)); return u * u * u * (10 - 15 * u + 6 * u * u)

class Operator:
    """조작자의 대역: 쥘 점이 가야 할 곳을 시간에 따라 준다 (min-jerk 로 경유점을 잇는다). 넘겨받은 동안에는 기다린다"""
    def __init__(self): self.p0 = self.p1 = None; self.t0 = 0.0; self.T = 1.0; self.queue = []
    def goto(self, t, p_now, waypoints): self.queue = [(np.asarray(p, float), float(T)) for p, T in waypoints]; self.p1 = np.asarray(p_now, float); self._next(t)
    def _next(self, t):
        if self.queue: self.p0 = self.p1.copy(); (self.p1, self.T) = self.queue.pop(0); self.t0 = t
    def pos(self, t):
        if t - self.t0 > self.T and self.queue: self._next(t)
        return self.p0 + (self.p1 - self.p0) * minjerk((t - self.t0) / self.T)


class PickScene(E.Setup):
    """왼손은 소켓 턱을 쥐고, 오른손은 빈손, 다리는 탁자 위 leg_xy 에 서 있다"""
    def __init__(self, offset=(0.0, 0.0), leg_xy=(0.26, -0.50), home=(0.16, -0.50, 0.14), tilt_source="vision", leg_yaw=0.0):
        self.tilt_source, self.axis_seen, self.plate_th = tilt_source, None, 0.0; self.r = r = P.Rig(); m, d = r.m, r.d; d.eq_active[m.equality("hold_leg").id] = 0
        TL = P.side_pose(E.L_GRASP[0], E.L_GRASP[1], E.L_GRASP[2], False); TL[:3, 3] -= TL[:3, 2] * 0.020; qL = P.ik_any("left", TL); r.set_arm("left", qL, 1.0)
        S_true = np.eye(4); S_true[:3, 3] = P.SOCKET; Eo = np.eye(4); Eo[:3, 3] = [offset[0], offset[1], 0]; self.S_bel0 = S_true @ Eo
        self.az_home = 0.0; self.home = np.array(home); qR = P.ik_any("right", P.side_pose(self.home, self.az_home, E.PITCH, False)); r.set_arm("right", qR, 1.0)
        self.leg0 = np.eye(4); cy, sy = np.cos(np.radians(leg_yaw)), np.sin(np.radians(leg_yaw)); self.leg0[:2, :2] = [[cy, -sy], [sy, cy]]; self.leg0[:3, 3] = [leg_xy[0], leg_xy[1], 0.0005];      # leg_yaw = 다리가 제 축 둘레로 돌아 놓인 각 (나사산의 위상을 정한다. 로봇은 모른다) self.set_leg(self.leg0); mujoco.mj_forward(m, d)
        for k in range(700):
            if 100 <= k <= 500 and k % 10 == 0: r.command("left", qL, 1.0 - (k - 100) / 400.0)
            self.set_leg(self.leg0); r.step()
        r.step(500); self.T_R_leg = None
        S_now = r.truth("plate"); S_now[:3, 3] = (S_now @ np.r_[-(P.HALF - P.INSET), -(P.HALF - P.INSET), P.H_SOCK, 1.0])[:3]; self.T_L_S = np.linalg.inv(r.tcp("left")) @ (S_now @ Eo)


def best_az(hold, prefer=E.AZ_START):
    """쥘 방위각을 로봇이 정한다: 그 자리에서 IK 가 되고 관절 여유가 넉넉한 (15 deg 이상) 각 가운데, 조이기를 시작할 각 (prefer) 에 가장 가까운 것. 없으면 여유가 가장 큰 것"""
    c = []
    for az in range(0, 181, 10):
        ms = []
        for dz, back in ((0.0, 0.0), (0.0, PICK_BACK), (0.06, 0.0)):      # 쥘 자리, 물러난 자리, 들어 올린 자리가 모두 닿아야 한다
            T = P.side_pose(np.asarray(hold) + np.array([0, 0, dz]), float(az), E.PITCH, False); T[:3, 3] -= T[:3, 2] * (E.GRIP_OUT + back); q = P.ik_any("right", T); ms.append(None if q is None else P.margin(q))
        if None not in ms: c.append((min(ms), float(az)))
    if not c: return None
    good = [x for x in c if x[0] >= 15.0]; return min(good, key=lambda x: abs(x[1] - prefer))[1] if good else max(c)[1]


def leg_pose(axis, top, length, x_ref=np.array([1.0, 0, 0])):
    z = axis / np.linalg.norm(axis); x = x_ref - (x_ref @ z) * z; x /= np.linalg.norm(x); T = np.eye(4); T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, np.cross(z, x), z, top - length * z; return T


def teach(sc, eye, rng, e_where=0.03, e_pick=0.025, e_place=0.015, on_cycle=None, verbose=False, t_max=240.0, until=None, support=False):
    """반환: dict(결과), 기록.  e_where = 다리가 어디쯤인지의 처음 오차, e_pick / e_place = 조작자가 쥘 자리 / 소켓 위를 겨냥할 때의 오차 (m, 옆 방향)"""
    r = sc.r; dt = 0.01; t0 = r.d.time; op = Operator(); rec = []; ev = []
    def noise(e): a = rng.uniform(0, 2 * np.pi); return e * np.array([np.cos(a), np.sin(a), 0.0])
    leg_t = r.truth("leg"); guess = leg_t[:3, 3] + leg_t[:3, 2] * P.GRASP_H + noise(e_where)                 # '어디에' 층의 대역: 쥘 자리의 거친 위치
    w_pick = leg_t[:3, 3] + leg_t[:3, 2] * P.GRASP_H + noise(e_pick) + np.array([0, 0, rng.uniform(-0.015, 0.015)])
    w_place = sc.S_bel0[:3, 3] + np.array([0, 0, 0.03 + P.GRASP_H]) + noise(e_place)                          # 조작자가 겨냥하는 곳: 믿는 소켓 위 3 cm
    state = "reach"; op.goto(0.0, sc.home, [(w_pick, 4.0)]); az = sc.az_home; grip = 1.0; I_p = np.zeros(3); I_r = np.zeros(3); u = 0.0; track = 1.0; still = 0.0; tr_prev = 0.0
    Lw = None; cal0 = []; R_leg = L_leg = None; T_cam = None; az_pick = None; g = {}; res = dict(picked=False, inserted=False, engaged=False, state="reach"); log_run = None; k = 0; n_look = n_rej = 0
    Tt = r.tcp("right").copy()
    while r.d.time - t0 < t_max and state not in ("done", "fail"):
        t = r.d.time - t0; k += 1; tcp = r.tcp("right")
        # ---------- 카메라 (5 Hz) ----------
        if eye is not None and k % 20 == 0:
            if sc.T_R_leg is None:                              # 서 있는 다리: 조작자가 향하는 곳 근처 (처음에는 거친 위치) 에서 찾아 잰다
                prior = eye.find(guess) if Lw is None else (Lw[:3, 3] + Lw[:3, 2] * P.GRASP_H, Lw[:3, 2]); m = None if prior is None else eye.look(prior[0], prior[1], radius=R_leg); n_look += 1      # 처음에는 거친 위치 둘레에서 depth 로 찾고, 그 뒤로는 앞서 잰 자세를 믿음으로 쓴다
                if m is None: n_rej += 1
                else:
                    if L_leg is None:                           # 굵기와 길이: 처음 세 번 본 값. 길이 = 탁자면 (z = 0) 에서 위쪽 끝까지 (서 있으므로)
                        cal0.append((m["radius"], float(m["top"][2] / m["axis"][2])))
                        if len(cal0) >= 3: R_leg, L_leg = [float(x) for x in np.median(cal0, 0)]
                    if L_leg is not None: Lw = leg_pose(m["axis"], m["top"], L_leg)
            else:                                               # 쥐고 있는 다리: 손 안의 자세를 고친다 (piper_bimanual 과 같은 방식)
                Lb = tcp @ sc.T_R_leg; m = eye.look(Lb[:3, 3] + Lb[:3, 2] * P.GRASP_H, Lb[:3, 2], radius=R_leg, top_w=Lb[:3, 3] + Lb[:3, 2] * L_leg); n_look += 1
                if m is None: n_rej += 1
                else: T_cam = np.linalg.inv(tcp) @ leg_pose(m["axis"], m["top"], L_leg, Lb[:3, 0])
        if T_cam is not None and sc.T_R_leg is not None:
            a = min(1.0, dt / 0.2); sc.T_R_leg[:3, 3] += a * (T_cam[:3, 3] - sc.T_R_leg[:3, 3]); w = E.rotvec(T_cam[:3, :3] @ sc.T_R_leg[:3, :3].T) * a; ang = np.linalg.norm(w)
            if ang > 1e-12: kx = w / ang; Kx = np.array([[0, -kx[2], kx[1]], [kx[2], 0, -kx[0]], [-kx[1], kx[0], 0]]); sc.T_R_leg[:3, :3] = (np.eye(3) + np.sin(ang) * Kx + (1 - np.cos(ang)) * Kx @ Kx) @ sc.T_R_leg[:3, :3]
        # ---------- 단계 ----------
        p_op = op.pos(t)
        if state == "reach":
            Tt = P.side_pose(p_op, az, E.PITCH, False); Tt[:3, 3] -= Tt[:3, 2] * E.GRIP_OUT; grip = 1.0
            if Lw is not None:
                hold = Lw[:3, 3] + Lw[:3, 2] * P.GRASP_H
                if np.linalg.norm(p_op[:2] - hold[:2]) < R_PICK and abs(p_op[2] - hold[2]) < R_PICK:          # 조작자가 이 다리를 집으려 한다 → 넘겨받는다
                    az_pick = best_az(hold); state = "pick"; u = 0.0; g = dict(T0=tcp.copy(), az0=az, w1=0.0, w2=0.0); ev.append((t, "pick")); res["op_err_pick_mm"] = 1000 * float(np.linalg.norm(w_pick[:2] - (leg_t[:3, 3] + leg_t[:3, 2] * P.GRASP_H)[:2]))
                    if az_pick is None: state = "fail"; res["why"] = "no reachable grasp direction"
            if np.degrees(np.arccos(np.clip(r.truth("leg")[2, 2], -1, 1))) > 30: state = "fail"; res["why"] = "knocked the leg over before it was measured (%s)" % (eye.why if eye is not None else "")
        elif state == "pick":       # 뒤로 물러난 자리로 (1.5 s) → 손이 제자리에 오면 다가가 (1.0) → 다시 확인하고 쥔다 (0.4 + 0.4) → 들어 올린다 (1.0)
            if u < 2.65: g["hold"] = Lw[:3, 3] + Lw[:3, 2] * P.GRASP_H      # 쥘 자리는 손가락을 닫기 시작할 때 굳힌다. 닫는 동안에도 다리를 따라가면, 쥔 다리가 손과 함께 움직이는 것을 다리가 밀린 것으로 보고 계속 쫓아간다 (확인됨: 1.5 s 에 27 mm)
            hold = g["hold"]; still = still + dt if abs(track - tr_prev) < 2e-5 else 0.0; tr_prev = track
            gate1 = 1.5 <= u < 1.55 and track > 0.002 and still < 0.2 and g["w1"] < 3.0; gate2 = 2.6 <= u < 2.65 and track > 0.0015 and still < 0.2 and g["w2"] < 3.0
            g["w1"] += dt if gate1 else 0.0; g["w2"] += dt if gate2 else 0.0; u += 0.0 if (gate1 or gate2) else dt
            az = g["az0"] + (az_pick - g["az0"]) * minjerk(u / 1.5); back = PICK_BACK * (1.0 - minjerk((u - 1.5) / 1.0)); g_open = min(1.0, (2 * R_leg + 0.024) / 0.070)
            Tg = P.side_pose(hold, az, E.PITCH, False); Tg[:3, 3] -= Tg[:3, 2] * (back + E.GRIP_OUT)
            if u < 1.5: s_ = minjerk(u / 1.5); Tt = Tg.copy(); Tt[:3, 3] = g["T0"][:3, 3] + (Tg[:3, 3] - g["T0"][:3, 3]) * s_; grip = 1.0 + (g_open - 1.0) * s_
            else: Tt = Tg; grip = g_open * (1.0 - float(np.clip((u - 2.65) / 0.4, 0, 1)))
            if u >= 3.45 and sc.T_R_leg is None: sc.T_R_leg = np.linalg.inv(tcp) @ Lw; g["z0"] = float(Tg[2, 3]); res["picked"] = True; res["pick_pushed_mm"] = 1000 * float(np.linalg.norm(r.truth("leg")[:2, 3] - leg_t[:2, 3])); res["pick_az"] = az_pick; res["L_leg_mm"], res["R_leg_mm"] = 1000 * L_leg, 1000 * R_leg      # 쥐었다: 손 안의 다리 자세 = 카메라가 본 다리 자세
            if u >= 3.45: Tt = Tg.copy(); Tt[2, 3] = g["z0"] + LIFT * minjerk((u - 3.45) / 1.0); grip = 0.0
            if u >= 4.6:                                        # 조작자에게 돌려준다: 조작자는 조금 더 들어 올린 뒤 소켓 위로 옮긴다
                Lb = tcp @ sc.T_R_leg; h_now = Lb[:3, 3] + Lb[:3, 2] * P.GRASP_H; state = "carry"; ev.append((t, "carry")); g = dict(p_start=h_now.copy(), az0=az)
                op.goto(t, h_now, [(h_now + np.array([0, 0, 0.03]), 1.0), (w_place + np.array([0, 0, 0.01]), 4.0), (w_place, 1.0)])
        elif state == "carry":
            Lb = tcp @ sc.T_R_leg; hold_w = Lb[:3, 3] + Lb[:3, 2] * P.GRASP_H; d_all = np.linalg.norm(sc.S_bel0[:2, 3] - g["p_start"][:2]); d_now = np.linalg.norm(sc.S_bel0[:2, 3] - hold_w[:2])
            az_goal = g["az0"] + (E.AZ_START - g["az0"]) * minjerk(1.0 - (d_now - R_INSERT) / max(d_all - R_INSERT, 1e-6)); az += float(np.clip(az_goal - az, -AZ_RATE * dt, AZ_RATE * dt))      # 손의 방위각은 로봇이 정한다: 소켓에 가까워질수록 조이기를 시작할 각으로 (천천히: 빨리 돌리면 다리가 손 안에서 미끄러진다)
            Tt = P.side_pose(p_op, az, E.PITCH, False); Tt[:3, 3] -= Tt[:3, :3] @ (sc.T_R_leg[:3, 3] + sc.T_R_leg[:3, 2] * P.GRASP_H); grip = 0.0      # 다리의 쥘 점이 조작자 지령에 오게
            tip = Lb[:3, 3]; near = np.linalg.norm(tip[:2] - sc.S_bel0[:2, 3]) < R_INSERT and 0.0 < tip[2] - P.H_SOCK < H_INSERT and abs(az - E.AZ_START) < 3.0
            if np.degrees(np.arccos(np.clip(r.truth("leg")[2, 2], -1, 1))) > 45: state = "fail"; res["why"] = "dropped the leg while carrying"
            elif near: state = "approach"; u = 0.0; g = dict(p0=hold_w.copy(), still=0.0); ev.append((t, "approach")); res["op_err_place_mm"] = 1000 * float(np.linalg.norm(w_place[:2] - sc.S_bel0[:2, 3])); res["handover_lat_mm"] = 1000 * float(np.linalg.norm(tip[:2] - sc.S_bel0[:2, 3]))
        elif state == "approach":                               # 넘겨받았다: 쥘 점을 믿는 소켓 축 위 (나사 끝이 윗면에서 12 mm) 로 부드럽게 옮기고 (2 s), 멈출 때까지 기다린다
            u += dt; goal = sc.S_bel0[:3, 3] + np.array([0, 0, 0.012 + P.GRASP_H]); p = g["p0"] + (goal - g["p0"]) * minjerk(u / 2.0); az += float(np.clip(E.AZ_START - az, -AZ_RATE * dt, AZ_RATE * dt))
            Tt = P.side_pose(p, az, E.PITCH, False); Tt[:3, 3] -= Tt[:3, :3] @ (sc.T_R_leg[:3, 3] + sc.T_R_leg[:3, 2] * P.GRASP_H); grip = 0.0
            g["still"] = g["still"] + dt if (u > 2.0 and abs(track - tr_prev) < 2e-4) else 0.0; tr_prev = track
            if u > 2.0 and (g["still"] > 0.3 or u > 4.0): state = "insert"; ev.append((t, "insert"))
        elif state == "insert":                                 # 맞추기 · 세우기 · 조이기 (검증해 둔 동작 그대로)
            B.SUPPORT = bool(support); log_run, sk = B.run(sc, t_max=260.0 if support else 200.0, eye=eye, bimanual=False, on_cycle=on_cycle); res["n_sup"] = int(getattr(sk, "n_sup", 0))      # 왼손 받치기는 전체 흐름에서는 기본으로 끈다: 조이기 단독에서는 35 → 39 / 40 이지만, 전체 흐름의 같은 seed 20 개에서는 14 → 10 으로 나빠졌다 (확인됨. 까닭은 보고서)
            res["skill"] = sk.state; res["why"] = getattr(sk, "why", ""); res["inserted"] = True; sco = B.score(sc, log_run); res.update({"run_" + a: b for a, b in sco.items()})
            state = "release" if sk.state == "done" else "fail"; ev.append((r.d.time - t0, state)); u = 0.0; g = dict(H0=r.tcp("right").copy()); I_p[:] = 0; I_r[:] = 0; continue
        elif state == "release":    # 힘을 빼고 (0.3) → 천천히 벌리고 (0.4) → 기다렸다가 (0.2) → 뒤로 물러난다 (1.0)
            u += dt; grip = float(np.clip((u - 0.3) / 0.4, 0, 1)) * min(1.0, (2 * (R_leg or 0.013) + 0.024) / 0.070); Tt = g["H0"].copy(); Tt[:3, 3] -= Tt[:3, 2] * 0.07 * minjerk((u - 0.9) / 1.0)
            if u > 2.4: state = "done"; ev.append((t, "done"))
        # ---------- 손 지령 (위치 오차를 쌓아 고친다) ----------
        frozen = state == "release" and u < 0.9
        if not frozen: I_p = np.clip(I_p + KI * (Tt[:3, 3] - tcp[:3, 3]) * dt, -0.04, 0.04); I_r = np.clip(I_r + KI * E.rotvec(Tt[:3, :3] @ tcp[:3, :3].T) * dt, -0.3, 0.3)
        track = float(np.linalg.norm(Tt[:3, 3] - tcp[:3, 3])); Tc = Tt.copy(); Tc[:3, 3] += I_p * (0.0 if frozen else 1.0); ang = np.linalg.norm(I_r)
        if ang > 1e-9 and not frozen: kx = I_r / ang; Kx = np.array([[0, -kx[2], kx[1]], [kx[2], 0, -kx[0]], [-kx[1], kx[0], 0]]); Tc[:3, :3] = (np.eye(3) + np.sin(ang) * Kx + (1 - np.cos(ang)) * Kx @ Kx) @ Tt[:3, :3]
        q, pe, re = r.ik("right", Tc); r.command("right", q, grip); r.command("left", r.q_cmd["left"], 0.0)
        if state == until: break
        if k % 10 == 0:
            Tl = r.truth("leg"); e = dict(t=t, state=state, u=u, ik=float(pe), inhand=(np.linalg.inv(tcp) @ np.r_[Tl[:3, 3] + Tl[:3, 2] * P.GRASP_H, 1.0])[:3].tolist(), tilt=float(np.degrees(np.arccos(np.clip(Tl[2, 2], -1, 1)))), leg=Tl[:3, 3].tolist(), track=track, grip=grip, op=p_op.tolist(), az=az,
                                         meas_err=(1000 * float(np.linalg.norm(np.cross((Lw if sc.T_R_leg is None else tcp @ sc.T_R_leg)[:3, 3] - Tl[:3, 3], Tl[:3, 2]))) if (Lw is not None or sc.T_R_leg is not None) else None)); rec.append(e)
            if verbose and k % verbose == 0: print("  t %5.1f %-7s | leg at (%.3f, %.3f, %.3f) tilt %4.1f | operator (%.3f, %.3f, %.3f) az %5.1f | hand err %4.1f mm | leg measured within %s mm" % (t, state, *Tl[:3, 3], e["tilt"], *p_op, az, 1000 * track, "-" if e["meas_err"] is None else "%.1f" % e["meas_err"]), flush=True)
        if on_cycle is not None: on_cycle(r, None, dict(t=t, state=state, h=float(r.truth("leg")[2, 3] - P.H_SOCK), h_meas=float(r.truth("leg")[2, 3] - P.H_SOCK), tilt=rec[-1]["tilt"] if rec else 0.0, n_re=0, teach=True, op=p_op.copy(), grasp=None if (Lw is None or sc.T_R_leg is not None) else Lw[:3, 3] + Lw[:3, 2] * P.GRASP_H))
        r.step(10)
    # ---------- 채점 (참값) ----------
    tr = sc.truth(); res["state"] = state; res["events"] = [(round(a, 1), b) for a, b in ev]; res["time_s"] = float(r.d.time - t0); res["looks"], res["rejected"] = n_look, n_rej
    res["final_depth_leads"] = float((B.SEAT_H - tr["h"]) / P.LEAD); res["final_tilt"] = tr["tilt"]; res["final_lat_mm"] = tr["lat"] * 1000; res["plate_moved_mm"] = tr["plate_move"] * 1000
    res["engaged"] = bool(state == "done" and res["final_depth_leads"] > 0.8 and tr["tilt"] < 6 and tr["lat"] < 0.003)
    return res, rec, log_run


if __name__ == "__main__":
    import argparse, leg_vision
    ap = argparse.ArgumentParser(); ap.add_argument("--seed", type=int, default=0); ap.add_argument("--off", type=float, nargs=2, default=[0.0, 0.0]); ap.add_argument("--leg", type=float, nargs=2, default=[0.26, -0.50]); ap.add_argument("--print", type=int, default=200)
    ap.add_argument("--leg-rand", action="store_true"); ap.add_argument("--rand-all", action="store_true", help="다리 위치 · 놓인 각 · 소켓 위치 오차 (0~8 mm, 모든 방향) 를 seed 로 무작위"); ap.add_argument("--out", default=None); ap.add_argument("--e-pick", type=float, default=25.0); ap.add_argument("--e-place", type=float, default=15.0); ap.add_argument("--support", action="store_true", help="나사가 물리기 전에 고쳐 쥘 때 왼손이 다리 윗부분을 받친다 (시험용)"); a = ap.parse_args()
    B.set_left("collar"); w = time.time(); rng = np.random.default_rng(a.seed); a.leg = [float(rng.uniform(0.24, 0.28)), float(rng.uniform(-0.54, -0.47))] if (a.leg_rand or a.rand_all) else a.leg; yaw = float(rng.uniform(0, 360)) if a.rand_all else 0.0
    if a.rand_all: m_, a_ = rng.uniform(0, 8), rng.uniform(0, 2 * np.pi); a.off = [float(m_ * np.cos(a_)), float(m_ * np.sin(a_))]
    sc = PickScene(leg_yaw=yaw, offset=(a.off[0] / 1000, a.off[1] / 1000), leg_xy=tuple(a.leg)); eye = leg_vision.LegEye(sc.r)
    res, rec, log_run = teach(sc, eye, rng, e_pick=a.e_pick / 1000, e_place=a.e_place / 1000, verbose=a.print, support=a.support, t_max=320.0 if a.support else 240.0); eye.close()
    res["leg_yaw"] = yaw
    res["leg_xy"], res["off_mm"], res["seed"] = [round(x, 3) for x in a.leg], a.off, a.seed
    if a.out: json.dump(dict(res=res, rec=rec, log=log_run if res["state"] != "done" else None), open(a.out, "w"), default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
    print("RESULT", json.dumps({k_: (round(v, 2) if isinstance(v, float) else v) for k_, v in res.items()}, default=str), "| wall %.0f s" % (time.time() - w))
