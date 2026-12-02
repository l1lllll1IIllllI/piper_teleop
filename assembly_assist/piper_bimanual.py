"""양손으로 돌리는 나사 물리기. 공개 시연 (G1) 에서 본 방식: 작업하는 손이 다리를 돌리는 동안 받치는 손이 상판을 반대로 돌린다.

    오른손   다리를 옆에서 쥐고 다리 축 둘레로 돈다 (공통 좌표 방위각 AZ0 → AZ1, 조이는 방향)
    왼손     소켓에서 10 cm 떨어진 테두리 벽을 쥐고 상판을 소켓 축 둘레로 반대로 돌린다 (TH0 → TH1)
    한 번에 도는 각 (다리와 상판 사이) = (AZ0 - AZ1) + (TH1 - TH0)
    범위 끝:  다리를 세우고 → 놓고 → 손을 빼고 → 두 손이 함께 처음 자리로 (상판이 되돌아가는 동안 다리는 소켓에 선 채 따라감) → 다가가서 → 다시 쥠

    측정은 두 팔의 관절각 (FK) + 카메라로 본 다리 축 (leg_vision.py). 소켓 좌표는 왼손 기준이라 상판이 돌면 함께 돈다
    → 소켓 좌표에서 잰 오른손의 방위각이 곧 "다리가 상판에 대해 돈 각" 이다.
"""
import os, sys, time, numpy as np, mujoco
import piper_scene as P, piper_engage as E, hand_force
from engage_skill import EngageSkill

AZ0, AZ1, PITCH = E.AZ0, E.AZ1, E.PITCH
PRESS_HOLD = float(os.environ.get("PRESS_HOLD", 0.002)); SOFT = os.environ.get("SOFT", "0") == "1"                             # 내려앉은 뒤 누르기: 높이 지령을 측정보다 이만큼만 아래로 (m). 2 mm 로 누르면 나사에 10~20 N 이 걸려, 1 deg 만 기울어도 걸렸다 (tilt_tolerance.py)
FORCE = os.environ.get("FORCE", "1") == "1"      # 손에 걸리는 힘 (관절 토크로 추정, hand_force.py) 으로 누르는 힘과 기울기를 조절한다. 0 이면 예전처럼 위치만으로
F_PRESS = float(os.environ.get("F_PRESS", 5.0))  # 누르는 힘의 목표 (N). 나사만 따로 본 시험에서 5 N 이면 1.5 deg 까지, 20 N 이면 1 deg 에서 걸렸다 (tilt_tolerance.py)
G_Z, V_Z = 0.0007, 0.005                        # 높이 지령의 속도 = G_Z x (힘 오차) (m/s per N), 최대 V_Z. 팔의 위아래 강성 약 7 N/mm 에서 시상수 0.2 s
M_DEAD, G_TILT, ADM_MAX, ADM_LEAK = float(os.environ.get("M_DEAD", 0.7)), 0.2, np.radians(3.0), 3.0   # 쥔 점 둘레 모멘트가 M_DEAD (N m) 를 넘으면 그 방향으로 손을 기울여 물러난다 (rad/s per N m, 최대각, 되돌아오는 시상수 s).
                                                # 모멘트 추정의 오차가 0.3~0.4 N m (최악 0.8) 이라 그보다 작은 신호는 쓰지 못한다 (force_test.py)
T_RET = 3.0                                     # 다시 쥐러 처음 방위각으로 되돌아오는 시간 (s). 1.8 s 에 돌아오면 손이 지령에서 24~28 mm 벗어나 손바닥이 다리를 쳤다 (확인됨: 4.7 N)
T_APP, T_GATE = 1.4 + T_RET, 1.4 + T_RET + 1.1                         # 다시 쥐기에서: 다가가기 시작 (그 전에 손이 제자리에 왔는지 확인), 쥐기 전에 다시 확인하는 시점 (s)
T_GATE_OLD = 3.7                                    # 다시 쥐기에서 손이 제자리에 왔는지 확인하는 시점 (s)
LAT = os.environ.get("LAT", "1") == "1"         # 입구에 든 뒤에는 옆 방향을 위치가 아니라 힘으로 다룬다 (옆 힘 = 0). 나사와 입구가 옆 위치를 정하므로 (natural constraint), 손이 위치를 고집하면 그 차이가 그대로 상판을 미는 힘이 된다 (확인됨: 최대 20 N, 상판 35~48 mm 끌림)
F_DEAD_XY, G_XY, V_XY, XY_MAX = 1.5, 0.002, 0.010, 0.030    # 옆 힘이 F_DEAD_XY (N, 추정 오차 1~2 N) 를 넘으면 그 방향으로 손을 물린다: 속도 = G_XY x 힘 (m/s per N, 팔의 옆 강성 약 1.2 N/mm 에서 시상수 0.4 s), 최대 속도, 최대 거리
LIM_DEG = 5.0                                   # 관절 한계까지 이만큼 (deg) 남으면 더 돌리지 않고 놓았다 다시 쥔다
I_LIM = 0.012                                   # 닿은 뒤 옆 위치 보정이 더 쌓일 수 있는 한계 (m)
TH0, TH1 = -35.0, 20.0                          # 상판을 돌리는 범위 (deg). IK 로는 +90 까지 되지만 상판 모서리가 왼팔 받침 쪽으로 오므로 +20 까지만
BETA = (TH1 - TH0) / ((TH1 - TH0) + (AZ0 - AZ1))   # 돌리는 양 가운데 상판이 맡는 비율 (두 손이 동시에 끝에 닿도록). 0.41. 공개 시연의 사람은 0.35
LEFT = {   # 받치는 손이 쥐는 곳: (손가락 끝에서 10 mm 안쪽 점, 방위각, 아래로 향한 각)
    "wall": (np.array([P.PLATE_C[0] - P.HALF + 0.002, P.SOCKET[1] + 0.10, 0.0215]), -90.0, 70.0),   # 소켓에서 10 cm 떨어진 테두리 벽 (두께 4 mm). 높이: 손가락 끝이 판에 닿지 않게 (0.016 이면 안쪽 손가락이 판을 파고들어 손이 튕겨 올라갔다)
    "collar": (np.array([P.SOCKET[0], P.SOCKET[1] + 0.012, 0.021]), -90.0, 55.0),
    "collar2": (np.array([P.SOCKET[0], P.SOCKET[1] + 0.231 + 0.012, 0.021]), -90.0, 70.0),          # 같은 변의 옆 소켓의 턱 (작업 소켓에서 231 mm). 작업 소켓의 턱은 회전축 바로 옆 (24 mm) 이라 상판을 돌릴 힘이 안 걸려 손만 헛돌았다 (확인됨)                   # 작업 중인 소켓의 턱 (바깥 벽 + 48 mm 블록을 x 방향으로 집음). 손은 +y 쪽 (오른손이 도는 범위의 반대편)
}
AZ1_OF = {"wall": E.AZ1, "collar": -25.0, "collar2": E.AZ1}       # 오른손이 도는 범위의 끝. 소켓 턱을 쥐면 왼손이 +y 쪽에 있어 -33 deg 부터 두 손이 닿는다 (확인됨) → -25 까지만
TH_OF = {"wall": (-35.0, 20.0), "collar": (-35.0, 20.0), "collar2": (-15.0, 40.0)}      # 쥐는 곳마다 상판을 돌릴 수 있는 범위 (왼팔 IK 와 관절 여유로 훑어 본 값. 실행 중에는 관절 여유로 다시 확인한다)
def set_left(name):
    global AZ1, TH0, TH1, BETA; E.L_GRASP = LEFT[name]; AZ1 = AZ1_OF[name]; TH0, TH1 = TH_OF[name]; BETA = (TH1 - TH0) / ((TH1 - TH0) + (AZ0 - AZ1))
set_left("wall")


CLEAR_MIN = 0.006                               # 두 손 (손목 · 손가락) 사이가 이보다 가까워지면 더 돌리지 않는다 (m)
def hand_clearance(r, dmax=0.05):
    """두 손 사이의 가장 가까운 거리 (m). 두 팔의 관절각과 로봇 모델로 계산한다 (자기 충돌 여유 검사)"""
    m, d = r.m, r.d
    if not hasattr(r, "_hg"): r._hg = tuple([g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name in (f"{sd}_link6", f"{sd}_link7", f"{sd}_link8") and (m.geom_contype[g] or m.geom_conaffinity[g])] for sd in ("left", "right"))
    return min((mujoco.mj_geomDistance(m, d, a, b, dmax, None) for a in r._hg[0] for b in r._hg[1]), default=dmax)


def left_pose(center, th_deg):
    """상판을 center (소켓 축) 둘레로 th 만큼 돌렸을 때 왼손의 자세"""
    g0, az0, pitch = E.L_GRASP; th = np.radians(th_deg); c, s = np.cos(th), np.sin(th)
    p = np.r_[center + np.array([[c, -s], [s, c]]) @ (g0[:2] - center), g0[2]]; T = P.side_pose(p, az0 + th_deg, pitch, False); T[:3, 3] -= T[:3, 2] * 0.020; return T


F_PRE, XY_PRE = float(os.environ.get("F_PRE", 2.0)), 0.006
F_SINK, XY_SINK = float(os.environ.get("F_SINK", 1.5)), 0.008      # 가라앉히는 동안 (sink): 옆 힘이 이보다 크면 (N) 그 방향으로 손을 물린다, 이 범위 (m) 안에서      # 나사가 물리기 전: 옆 힘이 이보다 클 때만 (N), 이 범위 안에서만 (m) 손을 물린다 (힘 추정의 오차 1~2 N 보다 크게, 기울기로는 4 deg 이내)
LEAN_CATCH = float(os.environ.get("LEAN_CATCH", 3.5))      # 놓아 둔 다리가 이만큼 (deg) 기울면 되잡는다
V_JOINT = float(os.environ.get("V_JOINT", 60.0))
V_JOINT_PRE = float(os.environ.get("V_JOINT_PRE", 60.0))      # 나사가 물리기 전의 다리를 놓고 되돌아갈 때는 더 천천히 (deg/s): 손의 위치 오차 (빠르기에 비례) 가 감싼 틈보다 작아야 다리를 건드리지 않는다      # 다시 쥐러 되돌아갈 때 관절 지령의 빠르기 한계 (deg/s)
CAGE = float(os.environ.get("CAGE", 0.006))      # 다시 쥘 때 손가락을 다리 굵기보다 양쪽으로 이만큼만 벌린다 (m). 손은 뒤로 빼지 않고 (E.RETREAT = 0) 벌린 손가락으로 다리를 감싼 채 처음 방위각으로 되돌아간다.
# 나사가 물리기 전의 다리는 입구의 나사산 위에 얹혀 있을 뿐이라, 손을 완전히 떼면 서 있지 못한다 (확인됨: 위상에 따라 첫 돌리기 115 deg 안에 물리지 않으면 놓는 순간 넘어감, 10 가지 위상 가운데 6 가지). 감싼 채로는 다리가 CAGE / 쥔 높이 (약 5 deg) 넘게 기울 수 없다

def run(setup, skill_kw=None, t_max=120.0, on_cycle=None, verbose=False, eye=None, bimanual=True):
    s, r = setup, setup.r; kw = dict(spin=0.3, try_turns=1.2, goal=1.0, timeout=180.0, speed=float(os.environ.get("SEARCH_SPEED", 0.25)), pitch=float(os.environ.get("SEARCH_PITCH", 0.2)), try_first=0.8 * ((AZ0 - AZ1) + ((TH1 - TH0) if bimanual else 0.0)) / 360.0); kw.update(skill_kw or {}); kw.setdefault('face', 0.0); kw.setdefault('seek', float(os.environ.get('SEEK', 0.5))); kw.setdefault('comply_seated', 4.0 if bimanual else None); sk = EngageSkill(P.LEAD, P.R_THREAD, P.GRASP_H, **kw)
    # 다리를 세우는 일은 둘로 나뉜다.  손 안에서 기운 만큼 (a_h) 은 손의 방향으로 미리 고친다.  나사 끝이 잡힌 채 손이 옆으로 어긋나 생긴 기울기는 동작의 "세우기" 가 쥔 점을 나사 끝 위로 옮겨 없앤다 (범위는 comply 로 제한).
    # 옆 위치의 기준은 손이 아니라 쥔 다리 (쥔 점) 다: 손 지령 = 동작의 지령 - (쥔 점 - 손). 바깥 루프도 쥔 점의 오차로 쌓는다.
    hf = hand_force.HandForce(r, "right"); F0, F_press, M_h, adm = None, 0.0, np.zeros(2), np.zeros(3); F0_xy, F_lat, xy_adm, eng = None, np.zeros(2), np.zeros(2), False      # F0 = 공중에서 잰 축 방향 힘 (다리 무게 + 추정의 치우침)
    a_h = None                                                  # 손 좌표에서 본 다리 축 (본 것). 손의 목표 방향 = 이 축이 소켓 축과 나란해지는 방향
    I_p, I_p0, I_r, I_r0, KI = np.zeros(2), np.zeros(2), np.zeros(3), np.zeros(3), 8.0; off = np.zeros(2); center = s.S_bel0[:2, 3].copy(); th_lo, th_hi = (TH0, TH1) if bimanual else (0.0, 0.0); beta = BETA if bimanual else 0.0
    xy, h, tilt, az = s.leg_meas(); h_cmd, az_w, th, xy_cmd = h, E.AZ_START, float(s.plate_th), np.zeros(2); bias = None; stuck = 0.0; contact = landed = False; limR = limL = False; clear = 1.0; I_L = np.zeros(2); wait_up = 0.0; ok_rel = 0.0; vh = 0.0; h_last = h; track = 0.0; turns = 0.0; az_prev = az
    dq_cmd = 0.0; rot_err = 0.0; off_z = 0.0; sunk = np.zeros(2); eng_rel = False; n_catch = 0; t_fix = -1.0
    st = "prep"; log, seen, missed = [], [], []; t0 = r.d.time; regrasp = None; n_re = 0; dt = 0.01; strokes = []; turn_at_grasp = 0.0; cal, cal0, T_cam, lost = {}, [], None, 0.0; z_last = 0.0; t_seen = -1.0
    while r.d.time - t0 < t_max and st not in ("done", "fail") and np.isfinite(r.d.qpos).all():
        t = r.d.time - t0; grip = 0.0; back = 0.0
        if eye is not None and int(round(t / dt)) % 20 == 0:    # 카메라로 다리를 잰다 (5 Hz): 축, 축의 위치, 위쪽 끝 → 손 안의 다리 자세 (T_R_leg) 를 고친다. 놓고 있는 동안에는 소켓 좌표의 다리 자세 (L)
            Lw = r.tcp("right") @ s.T_R_leg if regrasp is None else s.socket_meas() @ regrasp["L"]; m = eye.look(Lw[:3, 3] + Lw[:3, 2] * P.GRASP_H, Lw[:3, 2], radius=cal.get("R"), top_w=Lw[:3, 3] + Lw[:3, 2] * cal["L"] if "L" in cal else None); Tl = r.truth("leg")
            lost = 0.0 if (m is not None or "L" not in cal) else lost + 0.2
            if m is None: missed.append((t, eye.why))
            elif "L" not in cal:                                # 공중에서 처음 본 몇 번으로 다리의 굵기와 길이 (나사 끝 ~ 위쪽 끝) 를 정한다. 그 뒤로는 위쪽 끝만 보면 나사 끝의 높이를 안다 (나사 끝은 소켓 안에 들어가 보이지 않음)
                cal0.append((m["radius"], float((m["top"] - Lw[:3, 3]) @ m["axis"])))
                if len(cal0) >= 3: cal["R"], cal["L"] = [float(x) for x in np.median(cal0, 0)]
            else:
                z = m["axis"]; x = Lw[:3, 0] - (Lw[:3, 0] @ z) * z; x /= np.linalg.norm(x); Tc = np.eye(4); Tc[:3, 0], Tc[:3, 1], Tc[:3, 2], Tc[:3, 3] = x, np.cross(z, x), z, m["top"] - cal["L"] * z       # 다리 축 둘레의 각은 카메라로 볼 수 없다 (둥근 막대) → 믿던 값 그대로
                t_seen = t
                if regrasp is None: T_cam = np.linalg.inv(r.tcp("right")) @ Tc
                else: regrasp["L"] = np.linalg.inv(s.socket_meas()) @ Tc
                seen.append((t, float(np.degrees(np.arccos(np.clip(z @ Tl[:3, 2], -1, 1)))), float(np.degrees(np.arccos(np.clip(Lw[:3, 2] @ Tl[:3, 2], -1, 1)))), 1000 * float((Tc[:3, 3] - Tl[:3, 3]) @ Tl[:3, 2]), 1000 * float((Lw[:3, 3] - Tl[:3, 3]) @ Tl[:3, 2]),
                             1000 * float(np.linalg.norm(np.cross(Tc[:3, 3] - Tl[:3, 3], Tl[:3, 2]))), 1000 * float(np.linalg.norm(np.cross(Lw[:3, 3] - Tl[:3, 3], Tl[:3, 2]))), regrasp is not None))
        if T_cam is not None and regrasp is None:               # 본 자세 쪽으로 0.2 s 시상수로 옮긴다 (한 번에 옮기면 측정이 계단처럼 뛴다). 보는 사이에는 손의 움직임 (FK) 이 잇는다
            k = min(1.0, dt / 0.2); s.T_R_leg[:3, 3] += k * (T_cam[:3, 3] - s.T_R_leg[:3, 3]); w = E.rotvec(T_cam[:3, :3] @ s.T_R_leg[:3, :3].T) * k; ang = np.linalg.norm(w)
            if ang > 1e-12: kw_ = w / ang; Kw = np.array([[0, -kw_[2], kw_[1]], [kw_[2], 0, -kw_[0]], [-kw_[1], kw_[0], 0]]); s.T_R_leg[:3, :3] = (np.eye(3) + np.sin(ang) * Kw + (1 - np.cos(ang)) * Kw @ Kw) @ s.T_R_leg[:3, :3]
        xy, h, tilt, az = s.leg_meas(); W = hf.read(dt); S_w = s.socket_meas()[:3, :3]; Fz = float(S_w[:, 2] @ W[:3]); M_h = (S_w.T @ W[3:])[:2]; F_xy = (S_w.T @ W[:3])[:2]; lat_on = False
        if F0 is not None: F_press = Fz - F0; F_lat = F_xy - F0_xy
        if regrasp is None:
            d_az = az - az_prev; d_az = (d_az + 180) % 360 - 180; turns += -d_az / 360.0; az_prev = az; spin = 0.0; vh += 0.1 * ((h - h_last) / dt - vh); h_last = h
            if st == "prep":                                    # 시작 전: 상판을 돌리는 범위의 처음 자리로
                th = max(th_lo, th - 25.0 * dt)
                if th <= th_lo and t > 0.5: st = "align"; t_al = t; ok_al = 0.0
            elif st == "align":                                 # 내려가기 전에 소켓 위에서 맞춘다: 쥔 점이 축 위에 오고 다리가 설 때까지 (최대 3 s)
                F0 = Fz if F0 is None else F0 + 0.05 * (Fz - F0); F0_xy = F_xy.copy() if F0_xy is None else F0_xy + 0.05 * (F_xy - F0_xy)
                ok_al = ok_al + dt if np.linalg.norm(xy) < 0.001 and np.degrees(np.linalg.norm(tilt)) < 1.5 else 0.0
                if ok_al > 0.3 or t - t_al > 3.0: st = "land"
            elif not contact:                                   # 닿을 때까지 내려간다. 닿음 = 높이가 지령을 못 따라감
                err = h - h_cmd; bias = err if bias is None else bias; contact = (err - bias > E.PRESS or (FORCE and F0 is not None and F_press > F_PRESS + 3.0)) and h < 0.003      # 나사 끝이 소켓 윗면보다 3 mm 넘게 위에 있으면 닿은 것이 아니다 (팔이 지령을 늦게 따라가는 것을 닿음으로 잘못 봐, 공중에서 돌리기 시작했었다: 확인됨)
                stuck = 0.0 if np.linalg.norm(xy) < 0.003 else stuck + dt    # 축에서 3 mm 안일 때만 내려간다. 밀리면 멈춰서 맞춘 뒤 다시 (시뮬레이션 팔은 관절 마찰로 2~4 mm 를 오가므로 1 s 넘게 못 맞추면 그냥 내려감)
                if stuck == 0.0 or stuck > 1.0: h_cmd -= 0.010 * dt
            else:
                st_was = sk.state
                xy_cmd, spin, st = sk.update(t, xy, h, turns, tilt, np.zeros(2), h_valid=eye is None or t - t_seen < 0.5)
                h_new = max(h - PRESS_HOLD, h_cmd - (1.6 * P.LEAD * abs(spin) / (2 * np.pi) + 0.001) * dt) if landed else h - E.PRESS; landed = landed or st != "land"
                if FORCE: h_new = h_cmd + float(np.clip(G_Z * (F_press - F_PRESS), -V_Z, V_Z)) * dt      # 누르는 힘이 목표보다 크면 올리고 작으면 내린다 (다리가 나사를 따라 내려가면 손도 따라 내려감)
                h_cmd = h_new if (FORCE or st in ("land", "search")) else min(h_cmd, h_new)      # 세우고 돌리는 동안에는 높이 지령이 올라가지 않는다. 측정 높이를 그대로 따라 올리면, 손이 지령보다 조금 높이 머무는 팔에서는 지령이 계속 올라가 다리를 입구에서 들어 올린다 (확인됨: 2 s 에 6 mm)
            eng = contact and st in ("settle", "screw") and (eng or sk.thread > 0.3 * P.LEAD)      # 나사를 타기 시작했다 (0.3 lead). 그 전 (입구에 놓였을 뿐) 에는 옆 힘을 따라가면 안 된다: 끝이 잡힌 다리는 손이 옆으로 가도 버티는 힘이 없어 그대로 기운다 (확인됨: 24 deg)
            sink = st == "sink"; lat_on = LAT and FORCE and contact and eng and st == "screw"
            pre = LAT and FORCE and contact and not eng and (sink or (sk.seated and st in ("settle", "screw", "seek")))
            if lat_on:                                          # 나사를 탄 뒤: 옆 힘을 0 으로. 바깥이 손을 미는 방향으로 손을 물린다 (admittance)
                mg = float(np.linalg.norm(F_lat))
                if mg > F_DEAD_XY: xy_adm += min(G_XY * (mg - F_DEAD_XY), V_XY) * F_lat / mg * dt; xy_adm *= min(1.0, XY_MAX / max(np.linalg.norm(xy_adm), 1e-9))
            elif pre:
                # 나사를 타기 전 (입구의 경사면에 걸쳤거나, 입구에 들어 돌리는 중): 옆 힘을 따라 동작의 지령 자체 (sk.cmd) 를 옮긴다. 손이 자리를 고집하면 끝이 중심에서 2 mm 어긋난 경사면에 걸린 채 남는다 (확인됨).
                # 끝이 미끄러지면 카메라가 보는 끝의 자리도 함께 가므로 그대로 따라가고, 끝이 잡혀 있어 다리만 기우는 경우에는 세우기 (sk._stand: 지령을 끝 위로 0.2 s 에 당김) 가 맞서 기울기가 힘 1 N 에 0.3 deg 로 묶인다.
                # (Suarez-Ruiz 2018: 구멍을 찾은 뒤 옆 힘을 0 으로 누른다. Nicolson & Fearing 1993: 옆 오차는 유연성이 고치고, 기울기는 걸림을 만든다)
                mg = float(np.linalg.norm(F_lat)); fd = F_SINK if sink else F_PRE
                if mg > fd:
                    step = min(G_XY * (mg - fd), V_XY) * F_lat / mg * dt; sunk = (sunk + step) if sink else np.zeros(2)
                    if not sink or np.linalg.norm(sunk) <= XY_SINK: sk.cmd = sk.cmd + step; xy_cmd = sk.cmd.copy()
                if not sink: sunk = np.zeros(2)
                xy_adm *= 1.0 - dt / 0.2
            elif not eng: xy_adm *= 1.0 - dt / 0.2; sunk = np.zeros(2)
            mag = float(np.linalg.norm(M_h)); adm *= 1.0 - dt / ADM_LEAK
            if FORCE and contact and spin != 0.0 and mag > M_DEAD: adm[:2] += G_TILT * (mag - M_DEAD) * M_h / mag * dt; adm *= min(1.0, ADM_MAX / max(np.linalg.norm(adm), 1e-9))
            d = np.degrees(abs(spin)) * dt
            if st == "search": az_w += float(np.clip(E.AZ_START - az_w, -np.degrees(0.5) * dt, np.degrees(0.5) * dt)); th = max(th_lo, th - beta * np.degrees(0.5) * dt)      # 훑는 동안 손을 팔의 여유가 가장 큰 방위각 (내려놓는 각) 으로 옮긴다. 범위의 끝 (90 deg) 에서 훑으면 관절 여유가 모자라 IK 가 2 cm 틀어지고 다리가 들렸다 (확인됨: 오차 (+5, +5) mm 에서 6 번 모두 실패)      # 훑는 동안 손을 처음 방위각으로 되감는다 (쥔 채로). 들어간 뒤 한 번에 돌 범위를 다 쓰기 위해
            if spin > 0:
                close = clear < CLEAR_MIN                       # 두 손이 닿기 직전: 어느 쪽도 더 돌리지 않는다 (오른손이 돌수록, 상판이 돌수록 두 손이 가까워진다)
                can_p = 0.0 if (limL or close) else th_hi - th; can_r = 0.0 if (limR or close) else az_w - AZ1
                dp = min(beta * d, can_p); dr = min(d - dp, can_r); dp = min(d - dr, can_p)      # 한 손이 끝에 닿으면 남은 손이 나머지를 맡는다
                if False: pass                           # 팔이 더 돌 수 없다 (관절 한계까지 여유가 없거나 IK 가 목표에 못 미침) = 여기가 범위의 끝. 정해 둔 각 (AZ1) 까지 밀고 가면 J6 가 한계에 걸려 손이 지령보다 15 mm 높이 올라가 다리를 입구에서 뽑아 올렸다 (확인됨)
                if dp + dr < 0.5 * d and not sk.seated:         # 범위 끝인데 입구에 든 것을 못 봤다: 놓으면 쓰러진다 → 놓지 않고 탐색으로 (손은 탐색하는 동안 처음 방위각으로 되감긴다)
                    if st == "screw": sk._to("search", t, h); st = "search"
                elif dp + dr < 0.5 * d and st == "screw" and not eng and not sk.sought and sk.seek > 0 and n_re == 0:      # (첫 범위에서만: 다시 쥔 뒤의 범위는 방금 앞으로 지나온 곳이라 거꾸로 훑어도 새로 볼 것이 없다)      # 범위 끝인데 아직 나사를 타지 못했다: 놓지 않고, 거꾸로 돌려 나사 시작점을 찾는다 (물리기 전의 다리는 놓으면 넘어지기 쉽다)
                    sk._to("seek", t, h, turns); st = "seek"
                elif dp + dr < 0.5 * d:                         # 두 손 모두 범위 끝: 다리가 서 있을 때만 놓는다
                    # 놓기 전에: 다리가 서 있고 (2 deg), 눌려 있고 (목표 힘의 0.6), 높이가 멈춰 있어야 한다 (0.3 mm/s, 0.3 s 동안). 최대 2.5 s 기다린다.
                    # 범위 끝에서 손이 다리를 2~3 mm 들어 올린 채 놓으면 (팔의 손목이 무르다), 다리가 입구로 떨어지며 3~4 deg 기울고 드물게 넘어갔다 (확인됨)
                    rest = abs(vh) < 0.0003 and np.degrees(np.linalg.norm(tilt)) <= 2.0 and (not FORCE or F_press > 0.6 * F_PRESS)
                    ok_rel = ok_rel + dt if rest else 0.0; wait_up += dt; sk.stall = 0.0
                    if ok_rel > 0.3 or wait_up > 2.5:
                        ok_rel = 0.0
                        xy_adm[:] = 0.0; strokes.append(turns - turn_at_grasp); S_ = s.socket_meas(); regrasp = dict(u=0.0, wait=0.0, w1=0.0, still=0.0, tr=0.0, azr=az_w - float(np.degrees(np.arctan2(S_[1, 0], S_[0, 0]))), Hrel=np.linalg.inv(r.tcp("right") @ s.T_R_leg) @ r.tcp("right"), L=np.linalg.inv(s.socket_meas()) @ r.tcp("right") @ s.T_R_leg, az=az_w, th=th, H0=np.linalg.inv(s.socket_meas()) @ r.tcp("right")); n_re += 1; wait_up = 0.0; eng_rel = bool(eng)
                else: th += dp; az_w -= dr
            elif spin < 0:
                dp = min(beta * d, th - th_lo); dr = min(d - dp, AZ0 - az_w); th -= dp; az_w += dr
        else:   # 힘을 빼고 (0.3 s: 지령 = 지금 측정한 손 자세) → 천천히 벌리고 (0.4) → 기다렸다가 (0.2) → 그 자세에서 툴 축 뒤로 빼고 (0.5) → 처음 자리로 (1.8) → 다가가서 (0.5) → 손이 제자리에 오면 천천히 쥔다 (0.4 + 0.4)
            # 힘을 빼지 않고 놓으면, 쥐고 있던 동안 쌓인 위치 오차만큼 손이 튀어 서 있는 다리를 친다 (확인됨: 나사가 걸리기 전의 다리가 놓자마자 쓰러짐)
            g = regrasp; g["still"] = g["still"] + dt if abs(track - g["tr"]) < 2e-5 else 0.0; g["tr"] = track       # 손이 멈췄는가 (2 mm/s 미만)
            gate1 = T_APP <= g["u"] < T_APP + 0.05 and track > 0.002 and g["still"] < 0.2 and g["w1"] < 3.0; g["w1"] += dt if gate1 else 0.0      # 다가가기 전에 손이 제자리 (2 mm) 에 오거나 멈출 때까지 기다린다 (뒤로 뺀 자리는 팔이 다 못 가기도 한다). 되돌아오자마자 1 cm 어긋난 채 빠르게 다가가면 손바닥 쪽 (link6) 이 다리를 쳤다 (확인됨: 매번 4~5 deg 기울고, 20 번에 1~3 번 넘어감)
            hold_on = gate1 or (T_GATE <= g["u"] < T_GATE + 0.05 and (track > 0.0015 or rot_err > np.radians(1.0)) and g["wait"] < 3.0)      # 쥐기 전에 손의 방향도 맞아야 한다 (1 deg). 손목이 덜 돌아온 채로 쥐면 손가락 면이 다리를 제 방향으로 끌어, 물리기 전의 다리가 6 deg 기울었다 (확인됨)
            orbit = 1.4 <= g["u"] < T_APP                       # 감싼 채 처음 방위각으로 되돌아가는 구간: 관절 지령이 V_JOINT 를 넘지 않게 시간을 늦춘다. 손이 다리 둘레를 115 deg 돌려면 손목 (J6) 이 208 deg 를 돌아야 한다. 정해 둔 3 s 에 맞추면 지령이 188 deg/s 가 되어 관절이 28 deg 뒤처지고 손이 14 mm 어긋나 집게 몸통이 다리에 닿았다 (확인됨)
            g["slow"] = float(np.clip(g.get("slow", 1.0) * (0.8 if dq_cmd > np.radians(V_JOINT if eng_rel else V_JOINT_PRE) * dt else 1.1), 0.05, 1.0)) if orbit else 1.0
            g["wait"] += dt if (hold_on and not gate1) else 0.0; g["u"] += 0.0 if hold_on else dt * g["slow"]; u = g["u"]; g_open = min(1.0, (2 * cal.get("R", 0.035) + 2 * CAGE) / 0.070)      # 다리 굵기 (카메라로 잰 값) + 양쪽 12 mm 만큼만 벌린다. 끝까지 (70 mm) 벌리면 벌린 손가락이 받치는 손에 닿았다 (확인됨)
            grip = g_open * (float(np.clip((u - 0.3) / 0.4, 0, 1)) if u < T_GATE + 0.05 else max(0.0, 1.0 - (u - T_GATE - 0.05) / 0.4))
            back = E.RETREAT * float(np.clip((u - 0.9) / 0.5, 0, 1) - np.clip((u - T_APP) / 1.0, 0, 1)); k = float(np.clip((u - 1.4) / T_RET, 0, 1)); k = k * k * (3 - 2 * k)       # 부드럽게 출발하고 멈춘다 (다리가 선 채 따라가므로)
            az_w = g["az"] + (AZ0 - g["az"]) * k; th = g["th"] + (th_lo - g["th"]) * k; g["k"] = k
            # 감시하며 되돌아간다: 놓아 둔 다리가 기울기 시작하면 (카메라, 5 Hz) 그 자리에서 손가락을 닫아 다시 세우고, 거기서부터 돌린다. 나사가 물리기 전의 다리는 입구에 얹혀 있을 뿐이라 0.5 N 의 닿음에도 넘어가기 시작한다 (확인됨: 물리기 전 놓기 16 번에 3 번, 물린 뒤 48 번에 0 번)
            lean = float(np.degrees(np.arccos(np.clip(g["L"][2, 2], -1.0, 1.0))))
            if "catch" not in g and 0.5 <= u < T_GATE and not eng_rel and lean > LEAN_CATCH: g["catch"] = (az_w, back); g["u"] = u = T_GATE + 0.05; n_catch += 1; sk.n_catch = n_catch
            if "catch" in g: az_w, back = g["catch"]; grip = g_open * max(0.0, 1.0 - (u - T_GATE - 0.05) / 0.4)
            xy_cmd = g["L"][:2, 3].copy()      # (다리 끝 바로 위 = 곧게 선 자리. 기운 다리의 쥘 자리를 따라가면, 손이 다리를 밀어 기울인 만큼 목표가 달아나 끝까지 밀어 넘어뜨린다: 확인됨)      # 되돌아갈 곳 = 카메라로 본 다리의 쥘 자리 (놓기 직전의 지령이 아니라). 돌리던 끝에서 힘을 빼느라 옮겨 둔 만큼을 그대로 들고 돌아오면 손가락이 다리를 밀었다 (확인됨: 5~8 N, 그 뒤 상판 40 mm)
            adm[:] = 0.0
            if u >= T_GATE + 0.85:
                s.T_R_leg = np.linalg.inv(r.tcp("right")) @ s.socket_meas() @ g["L"]; regrasp = None; T_cam = None; xy, h, tilt, az_prev = s.leg_meas(); sk.t_prev = t; sk.sought = False; t_fix = t + 2.0; turn_at_grasp = turns; sk.cmd = xy.copy(); sk.anchor = xy.copy(); xy_adm[:] = 0.0; a_h = None if sk.seated else a_h      # 다시 쥔 뒤에는 정해 둔 손 방향 (PITCH) 그대로 (방향 보정 없음)      # 쥔 점의 추정이 새로 잡혔으므로 세우기의 기준도 여기서 다시 시작      # 다리는 소켓 좌표에서 놓은 자리에 있다고 본다
        S = s.socket_meas(); th_meas = np.degrees(np.arctan2(S[1, 0], S[0, 0]))
        Hm = np.linalg.inv(S) @ r.tcp("right")
        if regrasp is None: off = xy - Hm[:2, 3]; off_z = float(h + P.GRASP_H - Hm[2, 3])      # 높이도 마찬가지다: 쥔 점은 손 (접촉면 가운데) 보다 GRIP_OUT x sin(PITCH) 만큼 낮다. 이것을 빼먹으면 시작하자마자 손이 그만큼 (GRIP_OUT 16 mm 에서 13.9 mm) 내려가 다리를 소켓에 내리꽂는다 (확인됨)                # 쥔 점이 손 (접촉면 가운데) 에서 벗어난 만큼 (소켓 좌표). 놓고 있는 동안은 놓을 때의 값을 쓴다
        Tt = P.side_pose(np.array([xy_cmd[0] - off[0] + xy_adm[0], xy_cmd[1] - off[1] + xy_adm[1], h_cmd + P.GRASP_H - off_z]), az_w - th_meas, PITCH, False); Tt[:3, 3] -= Tt[:3, 2] * back
        if regrasp is not None:                                 # 다시 쥐러 가는 길의 목표: 카메라가 본 다리의 쥘 자리 (높이까지) 에, 정해 둔 손 방향 (PITCH) 과 손바닥 여유 (GRIP_OUT) 로.
            Lh = regrasp["L"][:3, 3] + np.array([0.0, 0.0, P.GRASP_H]); Tt = P.side_pose(Lh, az_w - th_meas, PITCH, False); Tt[:3, 3] -= Tt[:3, 2] * (back + E.GRIP_OUT)
            if regrasp["u"] >= 1.4:                             # 되돌아가기는 놓을 때의 손 자세에서 출발해 정해 둔 자세로 서서히 옮겨 간다. 목표를 한 번에 바꾸면 손이 튀어, 벌린 손가락이 얹혀 있는 다리를 쳤다 (확인됨: 2 N, 12 deg)
                if "d0" not in regrasp:                         # 출발점 = 실제 손 자세 (Hm). 지령 (Hb) 과 실제는 팔이 처진 만큼 (5~10 mm) 다르다: 그 차이는 쌓아 둔 보정 (I_p, I_r) 의 처음 값으로 넣어, 지령도 실제도 튀지 않게 한다. 보정을 0 에서 다시 쌓게 두면 0.3 s 안에 손이 그만큼 당겨져 손가락이 다리를 쳤다 (확인됨: 실패 11 번이 모두 되돌아가기의 첫 10 deg)
                    Hb = regrasp["H0"].copy(); Hb[:3, 3] -= Hb[:3, 2] * back; dp = Hm[:3, 3] - Tt[:3, 3]; dp[2] = Hb[2, 3] - Tt[2, 3]; regrasp["d0"] = (dp, E.rotvec(Hm[:3, :3] @ Tt[:3, :3].T))
                    I_p = np.clip((Hb[:3, 3] - Hm[:3, 3])[:2], -0.04, 0.04); I_r = np.clip(E.rotvec(Hb[:3, :3] @ Hm[:3, :3].T), -0.4, 0.4)
                w0 = regrasp["d0"][1] * (1.0 - regrasp["k"]); a0 = np.linalg.norm(w0); Tt[:3, 3] += regrasp["d0"][0] * (1.0 - regrasp["k"])
                if a0 > 1e-9: k0 = w0 / a0; Kd = np.array([[0, -k0[2], k0[1]], [k0[2], 0, -k0[0]], [-k0[1], k0[0], 0]]); Tt[:3, :3] = (np.eye(3) + np.sin(a0) * Kd + (1 - np.cos(a0)) * Kd @ Kd) @ Tt[:3, :3]
            # 지령 (h_cmd, off) 으로 되돌아가면 누르느라 낮춰 둔 만큼 손이 깊이 들어가 손바닥이 다리에 닿았고 (확인됨: 4~9 mm), 놓을 때 잰 손 자세를 그대로 되풀이하면 손목이 눌려 틀어진 방향이 쥘 때마다 쌓였다 (확인됨: 15 deg → 쓰러짐)
        soft = SOFT and contact and regrasp is None and sk.seated and st == "screw"     # 입구에 들어 돌리는 동안에는 손목이 다리의 방향을 고집하지 않는다 (방향 보정을 멈춤) → 나사가 다리를 세운다. 단단히 고집하면 믿는 소켓 축이 1~2 deg 틀렸을 때 걸린다 (확인됨)
        held_by_socket = contact and sk.seated                  # 입구에 든 뒤에는 다리의 방향을 소켓이 잡는다. 이때 "손 안에서 다리가 기운 만큼 손을 돌려 세우기" 를 계속하면, 손을 돌려도 다리는 안 돌고 쥔 자리만 미끄러져
        fix = t < t_fix and not eng                             # 다시 쥔 직후 2 s: 입구에 들어 있어도 손의 방향을 고친다. 물리기 전의 다리를 기운 채로 (되잡을 때 5 deg) 쥐면 그 기울기가 그대로 남아, 돌리는 동안 다리가 입구에서 기어 올라왔다 (확인됨)
        if regrasp is None and s.tilt_source != "fk" and (fix or (not soft and not held_by_socket)):      # 보정이 한계 (15 deg) 까지 커지고 다리를 1~2 mm 들어 올린다 (확인됨) → 든 뒤에는 그때의 값으로 멈춘다           # 다리 축 (소켓 좌표) → 손 좌표. 천천히 따라간다
            a_S = np.array([np.sin(tilt[1]), -np.sin(tilt[0]), 0.0]); a_S[2] = np.sqrt(max(1e-9, 1 - a_S[0] ** 2 - a_S[1] ** 2)); an = Hm[:3, :3].T @ a_S
            a_h = an if a_h is None else a_h + 0.1 * (an - a_h); a_h /= np.linalg.norm(a_h)
        if a_h is not None:                                     # 손의 목표 방향을 고친다: 본 다리 축이 소켓 축 (z) 을 향하도록
            u = Tt[:3, :3] @ a_h; kxz = np.cross(u, [0, 0, 1.0]); sn = np.linalg.norm(kxz)
            if sn > 1e-6 and regrasp is None:
                kxz /= sn; ang0 = min(np.arctan2(sn, u[2]), np.radians(15.0)); K0 = np.array([[0, -kxz[2], kxz[1]], [kxz[2], 0, -kxz[0]], [-kxz[1], kxz[0], 0]]); Tt[:3, :3] = (np.eye(3) + np.sin(ang0) * K0 + (1 - np.cos(ang0)) * K0 @ K0) @ Tt[:3, :3]
        ang_a = np.linalg.norm(adm)
        if ang_a > 1e-9: ka = adm / ang_a; Ka = np.array([[0, -ka[2], ka[1]], [ka[2], 0, -ka[0]], [-ka[1], ka[0], 0]]); Tt[:3, :3] = (np.eye(3) + np.sin(ang_a) * Ka + (1 - np.cos(ang_a)) * Ka @ Ka) @ Tt[:3, :3]
        # 바깥 루프 (적분): 닿은 뒤에는 닿을 때의 값에서 I_LIM 안으로만 쌓는다. 한계가 없으면 구멍에 막힌 채 옆으로 미는 힘이 끝없이 커져 다리가 튕겨 나간다 (확인됨: 3 s 에 보정량 36 mm).
        # 아예 멈추면 팔의 위치 오차 (돌리는 동안 약 1 cm) 가 그대로 남아, 끝이 잡힌 다리가 그만큼 기운다 (확인됨: 소켓을 단단히 잡자 0.2 바퀴에 8.5 deg)
        free = (not contact) or regrasp is not None; frozen = regrasp is not None and regrasp["u"] < 1.4      # 놓는 동안: 측정한 자세를 그대로 지령 (보정을 쌓지 않음)
        if not frozen and not (regrasp is not None and np.linalg.norm(F_lat) > 3.0) and not (contact and not eng and (sk.seated or st == "sink") and np.linalg.norm(F_lat) > (F_SINK if st == "sink" else F_PRE)): I_p = np.clip(I_p + KI * (Tt[:2, 3] - Hm[:2, 3]) * dt, -0.04, 0.04)      # 위치 오차는 계속 쌓는다 (팔이 돌리는 범위의 끝에서 2 cm 까지 어긋나므로). 옆 힘을 따르는 쪽 (xy_adm) 이 바깥 루프로 목표를 옮겨, 둘이 맞서면 힘이 F_DEAD_XY 아래에서 멈춘다.
        # 위치 오차 쌓기를 아예 멈추면, 얕게 물린 다리가 팔의 어긋남만큼 기울어 쓰러졌다 (확인됨: 7 deg). 다시 쥐러 가는 동안 손이 무엇에 닿아 있으면 (3 N) 쌓지 않는다
        if free: I_p0 = I_p.copy(); I_r0 = I_r.copy()
        else: dI = I_p - I_p0; nI = np.linalg.norm(dI); I_p = I_p0 + dI * min(1.0, I_LIM / max(nI, 1e-9))
        lim = 0.4 if free else 0.05                              # 닿은 뒤 방향 보정은 닿을 때의 값에서 3 deg 안으로만
        if not soft and not frozen: I_r = np.clip(I_r + KI * E.rotvec(Tt[:3, :3] @ Hm[:3, :3].T) * dt, (I_r0 if not free else 0) - lim, (I_r0 if not free else 0) + lim)
        track = float(np.linalg.norm(Tt[:3, 3] - Hm[:3, 3])); rot_err = float(np.linalg.norm(E.rotvec(Tt[:3, :3] @ Hm[:3, :3].T)))
        Tc = Tt.copy(); Tc[:2, 3] += I_p; ang = np.linalg.norm(I_r)
        if ang > 1e-9: kx = I_r / ang; Kx = np.array([[0, -kx[2], kx[1]], [kx[2], 0, -kx[0]], [-kx[1], kx[0], 0]]); Tc[:3, :3] = (np.eye(3) + np.sin(ang) * Kx + (1 - np.cos(ang)) * Kx @ Kx) @ Tt[:3, :3]
        if frozen:
            Tc = regrasp["H0"].copy(); Tc[:3, 3] -= Tc[:3, 2] * back
            if regrasp["u"] < 0.9: Tc[2, 3] = z_last            # 손가락이 다 벌어질 때까지 높이 지령은 그대로 둔다 (누르던 힘을 유지). 높이까지 측정값으로 바꾸면 누르던 힘이 빠지면서 손이 다리를 쥔 채 1.5 mm 올라가고, 벌리는 순간 다리가 입구로 떨어지며 넘어갔다 (확인됨)
        else: z_last = float(Tc[2, 3])
        qR, pe, re = r.ik("right", S @ Tc); dq_cmd = float(np.max(np.abs(np.asarray(qR) - np.asarray(r.q_cmd["right"])))); r.command("right", qR, grip); limR = regrasp is None and (P.margin(qR) < LIM_DEG or pe > 0.001); TL = left_pose(center, th); I_L = np.clip(I_L + (KI * (TL[:2, 3] - r.tcp("left")[:2, 3]) * dt if bimanual else 0.0), -0.03, 0.03); TLc = TL.copy(); TLc[:2, 3] += I_L      # 옆 위치만 (높이까지 고치면 손이 상판 모서리를 들어 올려 상판이 7 deg 기울었다: 확인됨)      # 받치는 손도 위치 오차를 쌓아 고친다. 그냥 두면 상판을 돌릴 때 손이 원호에서 2 cm 벗어나고, 그만큼 소켓이 끌려간다 (확인됨: 27 mm)
        qL, peL, reL = r.ik("left", TLc); limL = P.margin(qL) < LIM_DEG or peL > 0.001; clear = hand_clearance(r) if regrasp is None else 1.0; r.command("left", qL, 0.0)
        if int(round(t / dt)) % 10 == 0:
            tr = s.truth(); log.append(dict(t=t, lim=bool(limR) + 2 * bool(limL) + 4 * bool(clear < CLEAR_MIN), clear=float(clear), F_lat=float(np.linalg.norm(F_lat)), xy_adm=float(np.linalg.norm(xy_adm)), state=st if regrasp is None else "regrasp", turns=turns, h_meas=h, az_w=az_w, th=th, th_meas=float(th_meas), n_re=n_re, tilt_meas=float(np.degrees(np.linalg.norm(tilt))), track=track, ik=max(pe, peL), xy_cmd=xy_cmd.tolist(), xy=xy.tolist(), I_p=I_p.tolist(), h_cmd=h_cmd, F_press=F_press, M_h=float(np.linalg.norm(M_h)), adm=float(np.degrees(np.linalg.norm(adm))), hand_tilt=float(np.degrees(np.arccos(np.clip((Hm[:3, :3] @ s.T_R_leg[:3, 2])[2], -1, 1)))), **tr))
            if verbose and int(round(t / dt)) % verbose == 0:
                print("  t %5.1f %-8s turns %5.2f | truth: thread end %6.2f mm, off axis %5.1f mm, tilt %4.1f deg (seen %4.1f) | hand az %5.1f | plate: cmd %5.1f, left hand %5.1f, true %5.1f deg, socket moved %4.1f mm | hand err %4.1f mm | regrasps %d"
                      % (t, log[-1]["state"], turns, tr["h"] * 1000, tr["lat"] * 1000, tr["tilt"], log[-1]["tilt_meas"], az_w, th, th_meas, tr["plate_th"], tr["plate_move"] * 1000, track * 1000, n_re), flush=True)
        if lost > 3.0 and st not in ("done", "fail"): sk._to("fail", t); sk.why = "lost sight of the leg for 3 s"; st = "fail"      # 쥐고 있다고 (또는 놓아 둔 자리에 서 있다고) 믿는 자리에서 카메라가 3 s 동안 다리를 찾지 못했다 = 놓쳤거나 쓰러졌다 → 빈손으로 계속 돌리지 않는다
        if on_cycle and on_cycle(r, sk, log[-1] if log else None) is False: break
        r.step(10)
    sk.seen, sk.missed, sk.strokes = seen, missed, strokes; sk.cal = cal
    return log, sk


SEAT_H = -0.0061                                # 나사가 물리지 않은 채 입구에 놓였을 때 나사 끝의 높이 (m, 소켓 윗면 기준). 이 장면에서 잰 값 (-6.07, -6.33 mm)
def score(setup, log):
    """참값으로 채점. 깊이 = 입구에 놓인 높이 (SEAT_H) 에서 더 내려간 양 (줄 수). 물림 = 1 줄 넘게 내려가 있고, 다리가 서 있고, 축 위에 있음.
       leg_turns = 다리가 상판에 대해 실제로 돈 바퀴 (손이 헛돈 것은 빠짐), thread_turns = 입구에 놓인 뒤 (깊이가 처음 0 을 넘은 뒤) 돈 바퀴"""
    tr = setup.truth(); depth = (SEAT_H - tr["h"]) / P.LEAD; a = np.unwrap(np.radians([x["leg_turn"] for x in log])); turns = -(a - a[0]) / (2 * np.pi)
    k = next((i for i, x in enumerate(log) if x["h"] < SEAT_H + 0.001), None)
    return dict(engaged=bool(depth > 1.0 and tr["tilt"] < 6 and tr["lat"] < 0.003), depth_leads=float(depth), end_mm=tr["h"] * 1000, leg_turns=float(turns[-1]), thread_turns=float(turns[-1] - turns[k]) if k is not None else 0.0,
                tilt=tr["tilt"], lat_mm=tr["lat"] * 1000, fell=bool(tr["tilt"] > 30), socket_moved_mm=tr["plate_move"] * 1000)


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser(); ap.add_argument("--off", type=float, nargs=2, default=[0.0, 0.0], help="믿는 소켓 위치의 오차 (mm)"); ap.add_argument("--tilt", default="vision", choices=["fk", "truth", "vision"])
    ap.add_argument("--one-hand", action="store_true"); ap.add_argument("--left", default="wall", choices=list(LEFT)); ap.add_argument("--t", type=float, default=120.0); ap.add_argument("--print", type=int, default=300); a = ap.parse_args()
    set_left(a.left); w = time.time(); s = E.Setup(offset=(a.off[0] / 1000, a.off[1] / 1000), tilt_source=a.tilt, plate_th=0.0 if a.one_hand else TH0, left_pose=left_pose); eye = None
    if a.tilt == "vision": import leg_vision; eye = leg_vision.LegEye(s.r)
    log, sk = run(s, t_max=a.t, verbose=a.print, eye=eye, bimanual=not a.one_hand)
    if eye is not None: eye.close()
    print("skill log:", [(round(t, 1), st) for t, st in sk.log][:14]); print("strokes (turns each):", np.round(sk.strokes, 2).tolist())
    if eye is not None:
        A = np.array(sk.seen) if sk.seen else np.zeros((0, 8)); why = {}
        for _, w_ in sk.missed: w_ = "".join(c for c in w_.split(" (")[0] if not c.isdigit()).replace("  ", " "); why[w_] = why.get(w_, 0) + 1
        print("camera: %d looks used, %d rejected %s | leg radius %.1f mm, length %.1f mm (true 13.0, %.0f)" % (len(A), len(sk.missed), why, 1000 * sk.cal.get("R", 0), 1000 * sk.cal.get("L", 0), 1000 * P.LEG_LEN))
        for nm, k in (("while held", A[:, 7] == 0), ("while released", A[:, 7] == 1)):
            if k.any(): B_ = A[k]; print("   %-14s (%3d looks) camera vs belief before the look | axis: %.1f vs %.1f deg (worst %.1f vs %.1f) | thread end height: rms %.1f vs %.1f mm (worst %.1f vs %.1f) | lateral: %.1f vs %.1f mm (worst %.1f vs %.1f)"
                                           % (nm, len(B_), np.median(B_[:, 1]), np.median(B_[:, 2]), B_[:, 1].max(), B_[:, 2].max(), np.sqrt((B_[:, 3] ** 2).mean()), np.sqrt((B_[:, 4] ** 2).mean()), np.abs(B_[:, 3]).max(), np.abs(B_[:, 4]).max(), np.median(B_[:, 5]), np.median(B_[:, 6]), B_[:, 5].max(), B_[:, 6].max()))
    hm = np.array([(x["h_meas"] - x["h"]) * 1000 for x in log if x["state"] not in ("prep", "align", "regrasp")]); print("thread-end height the skill used vs truth: rms %.1f mm, worst %.1f mm" % (np.sqrt((hm ** 2).mean()), np.abs(hm).max()))
    print("result:", {k: (round(v, 2) if isinstance(v, float) else v) for k, v in score(s, log).items()}, "| skill state:", sk.state, getattr(sk, "why", ""), "| regrasps", log[-1]["n_re"], "| sim %.0f s, wall %.0f s" % (log[-1]["t"], time.time() - w))
