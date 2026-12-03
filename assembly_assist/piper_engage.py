"""양팔 PiPER 로 나사 물리기 (engage_skill.py) 를 돌린다. 왼팔 = 상판 테두리를 쥠 (받침), 오른팔 = 다리를 옆에서 쥠 (작업).
   동작이 쓰는 측정은 두 팔의 관절각 → FK 뿐이다 (소켓 좌표 = 왼손 기준, 다리 = 오른손 기준: 쥘 때의 상대 자세가 유지된다고 봄).
   시뮬레이터의 참값은 초기 배치, 쥘 때의 상대 자세 (나중에는 '어디에' 층이 줌), 채점에만 쓴다."""
import os, sys, time, numpy as np, mujoco
import piper_scene as P
from engage_skill import EngageSkill
PITCH, AZ0, AZ1 = 60.0, 90.0, -35.0         # 오른손: 툴이 아래로 향한 각, 다리 축 둘레로 도는 범위 (deg). 조이는 방향 = az 가 줄어드는 쪽 (위에서 보아 시계 방향)
L_GRASP = (np.array([0.41, P.PLATE_C[1] + P.HALF - 0.002, 0.016]), 0.0, 55.0)      # 왼손: 테두리 벽의 쥘 곳, 방위각, 아래로 향한 각
AZ_START = float(os.environ.get("START_AZ", 30.0))      # 다리를 내려놓을 때의 손 방위각 (시험용)
RETREAT = float(os.environ.get("RETREAT", 0.004))                               # 다시 쥐러 돌아가는 동안 손을 툴 축 뒤로 빼는 거리 (m): 벌린 손가락이 다리를 치지 않게
GRIP_OUT = float(__import__("os").environ.get("GRIP_OUT", 0.016))   # 다리를 접촉면 가운데보다 이만큼 (m) 손가락 끝 쪽에서 쥔다. 가운데에서 쥐면 손바닥 쪽 (link6) 과 다리 사이가 2 mm 도 안 되어, 다시 쥐러 다가올 때마다 다리를 쳤다 (확인됨: 20 번 중 20 번)
PRESS = 0.002                                 # 누르기: 높이 지령을 측정보다 이만큼 아래로 둔다 (m)
def Rz(a): c, s = np.cos(a), np.sin(a); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
def rotvec(R):
    ang = np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1)); v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]); return v * (ang / (2 * np.sin(ang))) if ang > 1e-9 else v / 2

class Setup:
    """두 팔이 이미 쥐고 있는 상태를 만든다 (집기는 다른 동작의 일). offset = 믿고 있는 소켓 위치의 오차 (m, 소켓 좌표), tilt = 믿고 있는 축의 오차 (deg)"""
    def __init__(self, offset=(0.0, 0.0), tilt_deg=0.0, lift=0.012, tilt_source="fk", plate_th=0.0, left_pose=None):
        self.tilt_source, self.axis_seen = tilt_source, None          # 다리 기울기를 무엇으로 아는가: fk (손 자세, 손 안에서 도는 것은 못 봄) | truth | vision
        self.r = r = P.Rig(); m, d = r.m, r.d; d.eq_active[m.equality("hold_leg").id] = 0          # 손가락 두 개를 묶는 구속은 그대로 둔다
        TL = P.side_pose(L_GRASP[0], L_GRASP[1], L_GRASP[2], False); TL[:3, 3] -= TL[:3, 2] * 0.020; self.plate_th = plate_th
        if plate_th:                                           # 상판을 소켓 축 둘레로 plate_th 만큼 돌려 놓은 상태에서 시작 (왼손도 그 자리를 쥠)
            th = np.radians(plate_th); Rw = Rz(th); j = m.joint("plate"); c = P.SOCKET[:2]; pc = c + Rw[:2, :2] @ (P.PLATE_C - c); qd = np.zeros(4); mujoco.mju_mat2Quat(qd, np.ascontiguousarray(Rw).reshape(9))
            d.qpos[j.qposadr[0]:j.qposadr[0] + 7] = [pc[0], pc[1], 0, *qd]; TL = left_pose(c, plate_th)
        qL = P.ik_any("left", TL); r.set_arm("left", qL, 1.0)
        # 믿고 있는 소켓: 참 소켓에서 옆으로 offset, 축이 y 둘레로 tilt 만큼 기울어 있다고 잘못 알고 있음
        S_true = np.eye(4); S_true[:3, 3] = P.SOCKET; E = np.eye(4); E[:3, 3] = [offset[0], offset[1], 0]; t = np.radians(tilt_deg); E[:3, :3] = np.array([[np.cos(t), 0, np.sin(t)], [0, 1, 0], [-np.sin(t), 0, np.cos(t)]]); S_true[:3, :3] = Rz(np.radians(plate_th)); self.S_bel0 = S_true @ E
        # 다리를 믿고 있는 소켓 축 위에 세워 들고 있는 상태에서 시작 (나사 끝이 입구 위 lift)
        self.leg0 = self.S_bel0 @ np.array([[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, lift], [0, 0, 0, 1.0]]); Y = np.eye(4); Y[:3, :3] = Rz(np.radians(float(os.environ.get("LEG_YAW", 0.0)))); self.leg0 = self.leg0 @ Y; TR = self.hand_pose(self.S_bel0, np.zeros(2), lift + P.GRASP_H, AZ_START - plate_th); TR[:3, 3] -= TR[:3, 2] * GRIP_OUT
        qR = P.ik_any("right", TR); r.set_arm("right", qR, 1.0); self.set_leg(self.leg0); mujoco.mj_forward(m, d)
        for k in range(700):                                   # 쥐는 동안 다리는 제자리에 붙들어 둔다 (초기화용)
            if 100 <= k <= 500 and k % 10 == 0: g = 1.0 - (k - 100) / 400.0; r.command("left", qL, g); r.command("right", qR, g)      # 0.4 s 에 걸쳐 닫는다. 한 번에 닫으면 손가락이 1 m/s 로 움직여 얇은 벽 (4 mm) 을 뚫고 지나갔다 (접촉이 무른 시뮬레이션의 한계)
            self.set_leg(self.leg0); r.step()
        r.step(300)
        self.T_R_leg = np.linalg.inv(r.tcp("right")) @ r.truth("leg")                                       # 오른손 → 다리 (쥔 순간)
        S_now = r.truth("plate"); S_now[:3, 3] = (S_now @ np.r_[-(P.HALF - P.INSET), -(P.HALF - P.INSET), P.H_SOCK, 1.0])[:3]
        self.T_L_S = np.linalg.inv(r.tcp("left")) @ (S_now @ E)                                              # 왼손 → 믿고 있는 소켓 (쥔 순간)
    def set_leg(self, T):
        m, d = self.r.m, self.r.d; j = m.joint("leg"); q = np.zeros(4); mujoco.mju_mat2Quat(q, np.ascontiguousarray(T[:3, :3]).reshape(9)); d.qpos[j.qposadr[0]:j.qposadr[0] + 7] = [*T[:3, 3], *q]; d.qvel[j.dofadr[0]:j.dofadr[0] + 6] = 0
    @staticmethod
    def hand_pose(S, xy, z, az_deg):
        """소켓 좌표 S 에서: 쥔 곳이 (xy, z), 다리 축 = S 의 z, 툴이 S 의 z 둘레 방위각 az 에서 PITCH 만큼 아래 → 오른손 자세 (공통 좌표)"""
        T = P.side_pose(np.array([xy[0], xy[1], z]), az_deg, PITCH, False); return S @ T
    # ---------- 측정 (관절각 → FK) ----------
    def socket_meas(self):
        """소켓 좌표 = 받치는 손 (FK) 기준. 받치는 손이 상판을 놓고 다른 일을 하는 동안에는 떠날 때의 값 (S_fix) 을 그대로 쓴다"""
        return self.S_fix if getattr(self, "S_fix", None) is not None else self.r.tcp("left") @ self.T_L_S
    def leg_meas(self):
        """소켓 좌표에서: 쥔 곳의 xy, 나사 끝 높이 h, 기울기 (rx, ry), 툴의 방위각 (deg)"""
        S = self.socket_meas(); H = np.linalg.inv(S) @ self.r.tcp("right"); Lg = H @ self.T_R_leg; a = Lg[:3, 2]                       # 다리 축 (소켓 좌표)
        hold = Lg[:3, 3] + a * P.GRASP_H
        if self.tilt_source == "truth": a = (np.linalg.inv(S) @ self.r.truth("leg"))[:3, 2]                      # 다리 축의 참값 (영상으로 볼 수 있다면 얻을 값의 상한)
        elif self.tilt_source == "vision" and self.axis_seen is not None: a = np.linalg.inv(S)[:3, :3] @ self.axis_seen       # 카메라로 본 다리 축 (공통 좌표) → 소켓 좌표
        return hold[:2], Lg[2, 3], np.array([-np.arcsin(np.clip(a[1], -1, 1)), np.arcsin(np.clip(a[0], -1, 1))]), np.degrees(np.arctan2(H[1, 2], H[0, 2]))
    # ---------- 채점 (참값) ----------
    def truth(self):
        r = self.r; Sp = r.truth("plate"); S = Sp.copy(); S[:3, 3] = (Sp @ np.r_[-(P.HALF - P.INSET), -(P.HALF - P.INSET), P.H_SOCK, 1.0])[:3]; Lg = np.linalg.inv(S) @ r.truth("leg")
        return dict(lat=float(np.linalg.norm(Lg[:2, 3])), h=float(Lg[2, 3]), tilt=float(np.degrees(np.arccos(np.clip(Lg[2, 2], -1, 1)))), plate_move=float(np.linalg.norm(S[:2, 3] - P.SOCKET[:2])),
                    plate_th=float(np.degrees(np.arctan2(Sp[1, 0], Sp[0, 0]))), leg_turn=float(np.degrees(np.arctan2(Lg[1, 0], Lg[0, 0]))))        # plate_move = 소켓이 처음 자리에서 움직인 거리, leg_turn = 다리가 상판에 대해 돈 각


def run(setup, skill_kw=None, t_max=90.0, on_cycle=None, verbose=False, eye=None):
    """물리기 동작을 100 Hz 로 돌린다. 반환: 기록 (list of dict)
       로봇에 맞춘 부분 (동작 밖):  누르기 = 높이 지령을 측정보다 PRESS 아래로 / 돌리기 = 손 전체를 다리 축 둘레로 (AZ0 → AZ1) /
                                   범위 끝에 닿으면 놓고 되돌아가 다시 쥠 (그동안 다리는 놓인 자리에 그대로 있다고 봄)"""
    s, r = setup, setup.r; kw = dict(spin=0.3, try_turns=1.2, goal=1.0); kw.update(skill_kw or {})
    I_p, I_r, KI, KP = np.zeros(2), np.zeros(3), 8.0, float(kw.pop('kp', 0.0))               # 바깥 루프: 측정한 손 자세가 지령과 어긋난 만큼 지령을 보정 (옆 위치와 방향만. 높이는 누르는 힘이라 보정하지 않음)
    sk = EngageSkill(P.LEAD, P.R_THREAD, P.GRASP_H, **kw)
    xy, h, tilt, az = s.leg_meas(); h_cmd, az_cmd, xy_cmd = h, AZ0, np.zeros(2); bias = None; contact = False; landed = False; wait_up = 0.0; track_prev = 0.0; seen, missed = [], []; turns = 0.0; az_prev = az; st = "land"; log = []; t0 = r.d.time; regrasp = None; n_re = 0; dt = 0.01
    while r.d.time - t0 < t_max and st not in ("done", "fail") and np.isfinite(r.d.qpos).all():
        t = r.d.time - t0; grip = 0.0; back = 0.0
        if eye is not None and regrasp is None and int(round(t / dt)) % 20 == 0:        # 카메라로 다리 축을 본다 (5 Hz). 손이 아는 자리 (FK) 를 찍어 주고, 본 축을 받는다
            Lg = r.tcp("right") @ s.T_R_leg; res = eye.see(Lg[:3, 3] + Lg[:3, 2] * P.GRASP_H, Lg[:3, 2]); tru = r.truth("leg")[:3, 2]
            if res is not None: s.axis_seen = res["axis"]; seen.append((t, float(np.degrees(np.arccos(np.clip(abs(res["axis"] @ tru), -1, 1)))), float(np.degrees(np.arccos(np.clip(abs(Lg[:3, 2] @ tru), -1, 1)))), float(np.degrees(np.arccos(np.clip(tru[2], -1, 1))))))
            else: missed.append(t)
        xy, h, tilt, az = s.leg_meas()
        if regrasp is None:
            turns += -(az - az_prev) / 360.0; az_prev = az
            if not contact:                                     # 닿을 때까지 내려간다. 닿음 = 높이가 지령을 못 따라감
                err = h - h_cmd; bias = err if bias is None else bias; h_cmd -= 0.010 * dt
                if err - bias > PRESS: contact = True
                xy_cmd, spin = np.zeros(2), 0.0
            else:
                xy_cmd, spin, st = sk.update(t, xy, h, turns, tilt, np.zeros(2))
                h_cmd = max(h - PRESS, h_cmd - (1.6 * P.LEAD * abs(spin) / (2 * np.pi) + 0.001) * dt) if landed else h - PRESS      # 내려앉은 뒤에는 나사가 허용하는 속도 (돈 만큼) 보다 빨리 내려가지 않는다
                landed = landed or st != "land"
            az_new = az_cmd - np.degrees(spin) * dt
            if spin > 0 and az_new < AZ1:                       # 범위 끝: 놓기 전에 다리가 서 있어야 한다 (기울어 있으면 놓는 순간 쓰러짐) → 설 때까지 돌리지 않고 기다림
                wait_up = wait_up + dt if np.degrees(np.linalg.norm(tilt)) > 4.0 and wait_up < 1.5 else -1.0; sk.stall = 0.0      # 기다리는 동안은 "걸려서 안 돈다" 로 세지 않는다
                if wait_up < 0: regrasp = dict(t=t, u=0.0, wait=0.0, L=np.linalg.inv(s.socket_meas()) @ s.r.tcp("right") @ s.T_R_leg, az_from=az_cmd); n_re += 1; wait_up = 0.0
            else: az_cmd = float(np.clip(az_new, AZ1, AZ0))
        else:                                                   # 놓고 (0.5 s) → 손을 뒤로 빼고 (0.5) → 되돌아가고 (1.2) → 다가가서 (0.5) → 다시 쥔다 (0.6)
            hold_on = 2.7 <= regrasp["u"] < 2.75 and track_prev > 0.0015 and regrasp["wait"] < 3.0        # 다가간 뒤 손이 제자리에 올 때까지 기다렸다가 쥔다 (어긋난 채 쥐면 다리를 밀어 쓰러뜨림)
            regrasp["wait"] += dt if hold_on else 0.0; regrasp["u"] += 0.0 if hold_on else dt; u = regrasp["u"]; grip = 1.0 if u < 2.75 else 0.0
            back = RETREAT * float(np.clip((u - 0.5) / 0.5, 0, 1) - np.clip((u - 2.2) / 0.5, 0, 1))
            if 1.0 <= u < 2.2: az_cmd = regrasp["az_from"] + (AZ0 - regrasp["az_from"]) * (u - 1.0) / 1.2
            if u >= 3.3:
                s.T_R_leg = np.linalg.inv(s.r.tcp("right")) @ s.socket_meas() @ regrasp["L"]; regrasp = None; az_prev = s.leg_meas()[3]; sk.t_prev = t     # 다리는 놓은 자리에 있다고 보고 손 → 다리 관계를 새로 적는다
        S = s.socket_meas(); Tt = P.side_pose(np.array([xy_cmd[0], xy_cmd[1], h_cmd + P.GRASP_H]), az_cmd, PITCH, False); Tt[:3, 3] -= Tt[:3, 2] * back; Hm = np.linalg.inv(S) @ r.tcp("right")
        if True:                                                # 다시 쥐러 가는 동안에도 보정한다 (그래야 쥘 때 손이 제자리에 있음)
            I_p = np.clip(I_p + KI * (Tt[:2, 3] - Hm[:2, 3]) * dt, -0.04, 0.04); I_r = np.clip(I_r + KI * rotvec(Tt[:3, :3] @ Hm[:3, :3].T) * dt, -0.4, 0.4)
        Tc = Tt.copy(); Tc[:2, 3] += I_p + KP * (Tt[:2, 3] - Hm[:2, 3]); ang = np.linalg.norm(I_r); track = track_prev = float(np.linalg.norm(Tt[:3, 3] - Hm[:3, 3]))
        if ang > 1e-9: k = I_r / ang; Kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]]); Tc[:3, :3] = (np.eye(3) + np.sin(ang) * Kx + (1 - np.cos(ang)) * Kx @ Kx) @ Tt[:3, :3]
        q, pe, re = r.ik("right", S @ Tc); r.command("right", q, grip); r.command("left", r.q_cmd["left"], 0.0)
        if int(round(t / dt)) % 10 == 0:
            tr = s.truth(); log.append(dict(t=t, state=st if regrasp is None else "regrasp", contact=contact, turns=turns, h_meas=h, az=az, ik_err=pe, n_re=n_re, tilt_meas=float(np.degrees(np.linalg.norm(tilt))), track=track, **tr))
            if verbose and (int(round(t / dt)) % 100 == 0 or (regrasp is not None and int(round(t / dt)) % 30 == 0 and n_re == 1)): print("  t %5.1f %-8s turns %5.2f | meas h %6.2f mm | truth: lateral %5.1f mm, h %6.2f mm, tilt %4.1f deg (hand says %4.1f), plate moved %4.1f mm | az %5.1f | hand position error %.1f mm" % (t, log[-1]["state"], turns, h * 1000, tr["lat"] * 1000, tr["h"] * 1000, tr["tilt"], log[-1]["tilt_meas"], tr["plate_move"] * 1000, az, track * 1000), flush=True)
        if on_cycle and on_cycle(r, sk, log[-1] if log else None) is False: break
        r.step(10)
    sk.seen, sk.missed = seen, missed
    return log, sk

if __name__ == "__main__":
    off = (float(sys.argv[1]) / 1000, float(sys.argv[2]) / 1000) if len(sys.argv) > 2 else (0.0, 0.0); w = time.time(); s = Setup(offset=off, tilt_source=sys.argv[7] if len(sys.argv) > 7 else "fk")
    eye = None
    if len(sys.argv) > 8 and sys.argv[8] == "eye": import leg_vision; eye = leg_vision.LegEye(s.r)
    log, sk = run(s, dict(search=len(sys.argv) < 4 or sys.argv[3] != "nosearch", kp=float(sys.argv[5]) if len(sys.argv) > 5 else 0.0, spin=float(sys.argv[6]) if len(sys.argv) > 6 else 0.3), t_max=float(sys.argv[4]) if len(sys.argv) > 4 else 60.0, verbose=True, eye=eye)
    if eye is not None:
        eye.close(); A = np.array(sk.seen)
        if len(A):
            print("leg axis seen by the camera: %d looks, %d rejected | error vs truth: median %.1f deg, p90 %.1f, max %.1f | hand-based (FK) error: median %.1f, p90 %.1f, max %.1f" % (len(A), len(sk.missed), np.median(A[:, 1]), np.percentile(A[:, 1], 90), A[:, 1].max(), np.median(A[:, 2]), np.percentile(A[:, 2], 90), A[:, 2].max()))
            big = A[A[:, 3] > 8]
            if len(big): print("   when the leg is truly tilted > 8 deg (%d looks): seen error median %.1f deg | hand-based error median %.1f deg" % (len(big), np.median(big[:, 1]), np.median(big[:, 2])))
    print("skill log:", [(round(t, 1), st) for t, st in sk.log]); print("end:", {k: (round(v * 1000, 2) if k != "tilt" else round(v, 1)) for k, v in s.truth().items()}, "| regrasps", log[-1]["n_re"], "| wall %.0f s" % (time.time() - w))
