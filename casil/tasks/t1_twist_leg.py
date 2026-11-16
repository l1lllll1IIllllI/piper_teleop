"""T1: 다리 하나 체결 — 두 하위 과제로 분리 (2026-10-28).

- T1a mode="insert": 다리를 쥔 채 추정 구멍 위에서 시작 → 스터드를 구멍에 넣어 나사가 맞물릴 때까지.
    성공 = 종료 시 나사 맞물림(특권 판정) & 손상 없음.  전문가의 '삽입됨' 판단이 실제와 맞았는지도 기록.
- T1b mode="twist": 스터드가 실제 구멍에 2.5 mm 들어가 나사가 맞물린 상태 + 손으로 쥔 상태에서 시작 → 손으로 조인 정도까지.
    성공 = 조임 판정으로 잠김(weld) & 손상 없음.
- mode="full": T1a → T1b 연결 (전문가 판단으로 넘어감).

초기 상태 공통: 상판(뒤집힘)의 목표 구멍이 배치 명당 sweet=(0.18, 0) 근처(±top_pos_noise). 체결 팔(L)이 다리 윗끝 2 cm 아래를
위에서 잡음. 다른 다리 3개는 작업 영역 밖, 다른 팔(R)은 대기(상판 지지 없음).
전문가·정책 정보: 관절 각(엔코더)·순기구학 TCP, 손목 토크 추정(joint6 서보 힘), 그리퍼 상태, 추정 구멍 위치(T1a), 명목 나사 피치.
특권 정보(실제 구멍 위치·나사 상태·접촉력)는 평가에만.
"""
from dataclasses import dataclass
import time
import numpy as np
import mujoco
from casil.envs.bimanual_utter import BimanualUtterEnv, down_rot, HOME_Q, ARMS


@dataclass
class T1Config:
    mode: str = "full"              # insert | twist | full
    hole: int = 0
    leg: int = 0
    arm: str = "L"
    sweet: tuple = (0.18, 0.0)
    top_pos_noise: float = 0.01
    hole_est_noise: float = 0.0015  # T1a: 카메라 추정 오차 흉내
    start_height: float = 0.012     # T1a: 스터드 끝 ↔ 구멍 입구 (m)
    twist_start_depth: float = 0.0025   # T1b: 시작 시 스터드 삽입 깊이
    max_time: float = 25.0          # insert·twist 각각. full 은 run_episode 에서 2 배
    ctrl_dt: float = 0.02           # 제어 주기 (50 Hz)
    # T2 (2026-10-29): 다른 팔(R)이 구멍 근처 상판을 위에서 눌러 고정. 근거: 상판-바닥 μ ≤ 0.2 에서 한 팔 전문가 성공 15/20 → 5/20,
    #  원인은 끼우는 동안 상판 밀림 (results/t2_need). press_dist = 구멍 → 상판 중심 방향 거리, press_depth = 접촉 추정 높이 아래 명령 깊이
    support: bool = False
    press_dist: float = 0.10
    press_depth: float = 0.006
    finger_below_tcp: float = 0.03  # 닫힌 손가락 끝이 TCP 아래로 내려온 거리 (모델 충돌 geom AABB 로 잰 근사값)


class T1Task:
    def __init__(self, cfg: T1Config | None = None, env: BimanualUtterEnv | None = None):
        self.cfg = cfg or T1Config()
        self.env = env or BimanualUtterEnv()
        self.env.active_threads = [(self.cfg.hole, self.cfg.leg)]
        m = self.env.model
        self.top_q = m.jnt_qposadr[m.joint("top_free").id]
        self.leg_q = {i: m.jnt_qposadr[m.joint(f"leg{i}_free").id] for i in range(4)}
        self.j7 = {a: m.jnt_qposadr[m.joint(f"{a}/joint7").id] for a in ARMS}
        self.j8 = {a: m.jnt_qposadr[m.joint(f"{a}/joint8").id] for a in ARMS}

    @property
    def thread(self):
        return self.env.threads[self.cfg.hole * 4 + self.cfg.leg]

    def grasp_offset(self):
        u = self.env.u
        return u.stud_len + u.leg_len - 0.02          # 스터드 끝 → TCP (다리 축 위)

    def reset(self, seed):
        env, c, u = self.env, self.cfg, self.env.u
        rng = np.random.default_rng(seed)
        env.reset()
        d, m = env.data, env.model
        hx, hy = u.holes_xy()[c.hole]
        target = np.array(c.sweet) + rng.uniform(-c.top_pos_noise, c.top_pos_noise, 2)
        cx, cy = target[0] - hx, target[1] + hy       # 뒤집힌 상판(x 축 180°): body (hx, hy) → 세계 (cx + hx, cy − hy)
        d.qpos[self.top_q:self.top_q + 7] = [cx, cy, u.top_t, 0, 1, 0, 0]
        for i in range(4):
            if i != c.leg:
                # 작업 영역 밖 바닥에 x 축 방향으로 눕혀 y 로 0.1 m 간격 나란히.
                # (2026-10-29 수정: 이전에는 x 로 0.1 m 간격이라 길이 ~0.43 m 다리끼리 겹친 채 생성 → 리셋 직후 튕겨 날아가
                #  최대 1.3 m 높이까지 솟고 상판 근처에 떨어짐. 이전 T1·BC·데이터셋 결과는 이 교란이 있는 조건)
                d.qpos[self.leg_q[i]:self.leg_q[i] + 7] = [1.2, -0.15 + 0.1 * i, u.leg_r, np.cos(np.pi / 4), 0, np.sin(np.pi / 4), 0]
        hole_true = np.array([target[0], target[1], u.top_t])
        hole_est = hole_true + np.r_[rng.normal(0, c.hole_est_noise, 2), 0.0]
        if c.mode == "twist":
            tip = hole_true - np.array([0, 0, c.twist_start_depth])
        else:
            tip = hole_est + np.array([0, 0, c.start_height])
        d.qpos[self.leg_q[c.leg]:self.leg_q[c.leg] + 7] = [*tip, 1, 0, 0, 0]
        tcp = tip + np.array([0, 0, self.grasp_offset()])
        q, pe, re = env.ik(c.arm, tcp, down_rot(0.0), q0=HOME_Q)
        if pe > 2e-3 or re > np.radians(3):
            raise RuntimeError(f"초기 파지 자세 IK 실패 pe={pe:.4f} re={re:.3f}")
        q[5] = env.jrange[c.arm][5, 0] + 0.25          # 손목을 하한 근처에서 시작 (조임 방향 여유 최대)
        d.qpos[env.qadr[c.arm]] = q
        d.qpos[self.j7[c.arm]], d.qpos[self.j8[c.arm]] = u.leg_r, -u.leg_r
        for a in ARMS:
            qa = q if a == c.arm else HOME_Q
            d.ctrl[env.act[a]] = qa
            env.set_target(a, qa, grip=0.0 if a == c.arm else 0.035)
        mujoco.mj_forward(m, d)
        if c.mode == "twist":
            self.thread.force_engage()
        env.step(300)                                     # 0.3 s 안정화
        self.t0 = d.time
        self.top_init = d.qpos[self.top_q:self.top_q + 7].copy()
        self.info = dict(seed=seed, hole_true=hole_true, hole_est=hole_true.copy() if c.mode == "twist" else hole_est)
        # T2 누를 점: 추정 구멍 → 상판 중심 방향(카메라 추정 상판 중심, 구멍과 같은 오차 크기로 흉내)
        top_c_est = d.qpos[self.top_q:self.top_q + 2] + rng.normal(0, c.hole_est_noise, 2)
        v = top_c_est - self.info["hole_est"][:2]
        self.info["press_xy"] = self.info["hole_est"][:2] + c.press_dist * v / np.linalg.norm(v)
        return self.observe()

    def support_force(self):
        """누르는 팔 손가락-상판 법선 접촉력 합 [N] (특권 — 진단용)."""
        env = self.env; m, d = env.model, env.data
        b = "R" if self.cfg.arm == "L" else "L"
        top = m.body("top").id
        f6, tot = np.zeros(6), 0.0
        for i in range(d.ncon):
            con = d.contact[i]
            b1, b2 = m.geom_bodyid[con.geom1], m.geom_bodyid[con.geom2]
            names = (m.body(b1).name, m.body(b2).name)
            if top in (b1, b2) and any(n.startswith(f"{b}/") for n in names):
                mujoco.mj_contactForce(m, d, i, f6); tot += abs(f6[0])
        return float(tot)

    def observe(self):
        """정책·전문가가 쓰는 관측 (특권 정보 없음)."""
        env, c = self.env, self.cfg
        p, R = env.tcp_pose(c.arm)
        return dict(q=env.data.qpos[env.qadr[c.arm]].copy(), tcp=p, tcp_R=R, wrist_tau=env.wrist_torque_est(c.arm),
                    grip_q=float(env.data.qpos[self.j7[c.arm]]), hole_est=self.info["hole_est"].copy(),
                    t=env.data.time - self.t0)

    def metrics(self):
        """평가 지표 (특권 정보 사용)."""
        d = self.env.data
        th = self.thread
        top = d.qpos[self.top_q:self.top_q + 7]
        dq, q_rel = np.zeros(3), np.zeros(4)
        mujoco.mju_negQuat(q_rel, self.top_init[3:])
        mujoco.mju_mulQuat(q_rel, top[3:], q_rel)
        mujoco.mju_quat2Vel(dq, q_rel, 1.0)
        rel = lambda t: None if t is None else float(t - self.t0)
        return dict(engaged=bool(th.engaged), seated=bool(th.seated), locked=bool(th.locked), damaged=bool(th.damaged),
                    t_engaged=rel(th.t_engaged), t_locked=rel(th.t_locked),
                    depth_mm=float(th.last.get("depth", np.nan)) * 1e3, turns=float(th.last.get("turns", 0.0)),
                    peak_thread_tau=float(th.peak_tau), peak_axial_N=float(th.peak_force),
                    top_shift_mm=float(np.linalg.norm(top[:2] - self.top_init[:2])) * 1e3,
                    top_rot_deg=float(np.degrees(np.linalg.norm(dq))),
                    hole_est_err_mm=float(np.linalg.norm(self.info["hole_est"][:2] - self.info["hole_true"][:2])) * 1e3)


PHASES = ("insert", "twist", "regrasp", "release")      # 전문가 단계 라벨 (support 는 아직 라벨 없음)


def _rotvec(r):
    """회전 벡터 → 회전 행렬 (Rodrigues)."""
    th = np.linalg.norm(r)
    if th < 1e-12:
        return np.eye(3)
    k = r / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K


class ScriptedTwister:
    """T1 스크립트 전문가 (특권 정보 없음). insert() → twist() → release().

    insert (T1a): 추정 구멍 위로 정렬 → 순응 하강 → 들어가지 않으면 '쪼기(peck)' 탐색: 들고(1.5 mm) → 옆 점으로 이동 → 누르기.
      (끌며 찾는 나선 탐색은 긴 다리 끝이 표면 마찰에 붙고 다리만 기울어 실패 — 2026-10-28 추적)
      삽입 판정 = 손 기준 끝 깊이 ≥ probe_depth 이면 '누른 채 반 바퀴' 탐침 → 반 피치 중 probe_drop 이상 내려가면 나사 걸림
      (깊이 문턱 하나로는 모따기 위/구멍 안 구별 불가: 낮추면 오판(모따기 위), 높이면 나사가 2 mm 에서 막아 영영 못 넘음 — 2026-10-28)
    twist (T1b): 손목(joint6) 회전 + 명목 피치로 손 높이 따라가기(완전 체결 깊이 이후 정지), 손은 시작 xy 에 고정,
      손목 한계에서 재파지(크게 열고 일정 속도로 되돌림). 조임 판정 = 이번 파지 30° 이후 손목 토크 ≥ tau_stop 이 tight_hold 지속
      또는 ≥ tau_hard 즉시.  조임 방향: joint6 + = 접근축(세계 −z) 기준 + = 오른나사 조임."""

    def __init__(self, pitch=0.006, seat_depth=0.018, tau_stop=0.5, tight_hold=0.1, tau_hard=1.2, omega=3.0, q6_margin=0.25,
                 search_r=0.005, search_step=0.0012, press=0.004, probe_depth=0.001, probe_drop=0.0015,
                 k_xy=0.3, xy_corr_max=0.008, regrasp_gap=0.015, omega_back=4.0, insert_time=15.0, insert_grip_force=8.0,
                 peck_firm_move=True, peck_move_time=0.25, press_correct_xy=False, tight_extra_deg=0.0, tilt_k=0.0, tilt_max_deg=4.0,
                 tip_bias_k=0.0, tip_bias_max=0.015, tip_bias_after=0, tip_bias_avg=5, release_no_corr=False):
        self.tight_extra_deg = tight_extra_deg                          # 조임 감지 후 추가 회전 (기본 0 = 이전 동작)
        # 놓기 때 xy 누적 보정(_corr) 을 0 으로 하고 보정 없이 제자리에서 들기 (기본 False = 이전 동작).
        #  근거 (2026-10-31 T4 seed 4·8·14, results/t4/README.md): 조이는 동안 손이 다리에 묶여 _corr 가 감기고(놓기 끝 (3, 8) mm),
        #  놓기 목표 = 실제 손 + corr 라 손가락을 연 뒤 손이 다리 축에서 11 mm 벗어나며 열린 손가락이 잠긴 다리를 8–18 N 으로 쳐 weld 가 풀림.
        self.release_no_corr = release_no_corr
        # 다리 끝 적응 보정 (2026-10-29, 기본 0 = 이전 동작): 누를 때마다 엔코더 순기구학으로 '추정 다리 끝 − 명령 손 xy'
        #  (= 손 추종 오차 + 손 기울기 × 파지 오프셋) 를 재서 지수평균 b 로 쌓고, 다음 쪼기의 명령을 b 만큼 반대로 옮김.
        #  근거: 가까운 구멍에서 손이 ~1° 기울어 다리 끝이 같은 방향으로 8–11 mm 어긋남 (탐색 반경 5 mm 밖).
        #  정렬 후 정착 대기는 효과 없음 (적분 켠 채로는 팔이 계속 진동, 시도 후 삭제 — results/t4/README.md)
        self.tip_bias_k, self.tip_bias_max, self.tip_bias_after, self.tip_bias_avg = tip_bias_k, tip_bias_max, tip_bias_after, tip_bias_avg
        # 손 기울기 보정 (2026-10-29, 기본 0 = 이전 동작): 엔코더 순기구학으로 잰 TCP 접근축과 수직의 차이를 적분해 IK 목표 자세에 반영.
        #  근거: 실제 구멍 위치(베이스 옆 x 0.04–0.10)에서 정적 IK 오차 0° 인데 접촉 중 TCP 가 1–2° 기울어(서보 적분 꺼짐)
        #  다리 끝(0.38 m 아래)이 ~9 mm 벗어나 탐색 반경 5 mm 밖 → 넣기 3–9/12 (T1, arm_y 0.37)
        self.tilt_k, self.tilt_max = tilt_k, np.radians(tilt_max_deg)
        self.pitch, self.seat_depth = pitch, seat_depth                 # 명목 사양 (실물 측정 전 임시값)
        self.tau_stop, self.tight_hold, self.tau_hard, self.omega, self.q6_margin = tau_stop, tight_hold, tau_hard, omega, q6_margin
        self.search_r, self.search_step, self.press = search_r, search_step, press
        self.probe_depth, self.probe_drop, self.insert_time = probe_depth, probe_drop, insert_time
        self.k_xy, self.xy_corr_max, self.regrasp_gap, self.omega_back = k_xy, xy_corr_max, regrasp_gap, omega_back
        # 넣을 때는 가볍게 쥠(손 안 순응 → 모따기 자기정렬), 조일 때는 최대로 쥠(비틀림 토크 전달).
        # 20 N 으로 넣으면 삽입 성공이 8/12 → 3/12 로 떨어짐 (2026-10-28) — 그리퍼 위치 목표를 다리 반지름 − F/kp 로 줘서 힘 조절
        self.insert_grip_force = insert_grip_force
        self.label = 0              # 현재 단계 라벨 (PHASES 인덱스) — 데이터셋 labels/expert_phase 로 기록, 단계 조건부 BC 학습용
        self.peck_firm_move, self.peck_move_time, self.press_correct_xy = peck_firm_move, peck_move_time, press_correct_xy
        # 개발 세트(seed 0–47) 삽입 비교 (2026-10-28): 기존 25/48 → 이동 중 세게 쥐고 천천히 옮기기 43/48 (오인지 0), 누를 때 xy 보정 추가 42/48
        # tau_stop 0.4 → 0.5: 0.4 는 모델의 잠금 기준과 같아 경계(0.396–0.399)에서 멈추는 실패 5 건 (dev) — 잠금 후 멈추도록 여유

    # ---------------- 공통
    @staticmethod
    def _abort(task):
        return task.thread.damaged or task.env.data.time - task.t0 > task.cfg.max_time

    def _wait(self, task, secs):
        env = task.env
        env.step(max(1, int(round(secs / env.model.opt.timestep))))

    def _pose(self, task):
        """전문가가 쓰는 '손 위치' = TCP + 손 좌표계 다리 치우침 (task.info["tip_offset_hand"], 없으면 TCP 그대로).
        집기 기술로 잡은 다리는 손가락 패드 폭 방향으로 수 mm 치우쳐 잡히므로(지그에서 엔코더로 측정) 다리 축 위치를 목표로 삼음.
        손이 돌면(조이기) 치우침도 돌아 매 스텝 현재 손 방향으로 환산 → 손이 작은 원을 그리며 스터드는 제자리."""
        p, R = task.env.tcp_pose(task.cfg.arm)
        if self._toff is not None:
            p = p.copy(); p[:2] += R[:2, :2] @ self._toff
        return p, R

    def _ik_hold_q6(self, task, tcp_target, q6):
        """다리 축(_pose) 을 목표 위치로, 접근축은 수직(세계 −z) 유지, joint6 는 지정값."""
        env, a = task.env, task.cfg.arm
        _, R = env.tcp_pose(a)
        if self._toff is not None:
            tcp_target = np.r_[tcp_target[:2] - R[:2, :2] @ self._toff, tcp_target[2]]
        y = R[:, 1].copy(); y[2] = 0; y /= np.linalg.norm(y)
        Rt = np.stack([np.cross(y, [0, 0, -1.0]), y, [0, 0, -1.0]], 1)
        if self.tilt_k:
            Rt = _rotvec(self._tilt) @ Rt
        q, _, _ = env._ik_once(a, tcp_target, Rt, env.data.qpos[env.qadr[a]].copy())
        q[5] = q6
        return q

    def _goto(self, task, xyz, q6, secs, integrate=False, until=None, correct_xy=True):
        """xyz 로 이동/유지 (correct_xy: xy 를 엔코더 TCP 로 누적 보정). until() 참이면 조기 종료 → True."""
        env, a, dt = task.env, task.cfg.arm, task.cfg.ctrl_dt
        xyz = np.asarray(xyz, float)
        for _ in range(max(1, int(round(secs / dt)))):
            p, R = self._pose(task)
            if self.tilt_k:
                e = np.cross(R[:, 2], [0, 0, -1.0])                    # 실제 접근축 → 수직으로 돌리는 회전 (축·sin각)
                self._tilt = np.clip(self._tilt + self.tilt_k * e, -self.tilt_max, self.tilt_max)
                self._tilt[2] = 0.0
            if correct_xy:
                self._corr = np.clip(self._corr + self.k_xy * (xyz[:2] - p[:2]), -self.xy_corr_max, self.xy_corr_max)
            env.set_target(a, self._ik_hold_q6(task, np.r_[xyz[:2] + self._corr, xyz[2]], q6), integrate=integrate)
            self._wait(task, dt)
            if self._abort(task):
                return False
            if until is not None and until():
                return True
        return False

    def run(self, task):
        self._corr, self._tilt = np.zeros(2), np.zeros(3)
        t_off = task.info.get("tip_offset_hand") if isinstance(task.info, dict) else None
        self._toff = None if t_off is None else np.asarray(t_off, float)[:2]
        ev = dict(phase="start", expert_inserted=None, search_steps=0, regrasps=0, tight_detected=False, t_tight=None)
        mode = task.cfg.mode
        if task.cfg.support:
            self.support_down(task, ev)
        if mode in ("insert", "full"):
            ok = self.insert(task, ev)
            ev["expert_inserted"] = ok
            if mode == "insert" or not ok:
                ev["phase"] = "insert_done" if ok else "insert_failed"
                if task.cfg.support:
                    self.support_up(task, ev)
                return ev
        self.twist(task, ev)
        self.release(task, ev)
        if task.cfg.support:
            self.support_up(task, ev)
        return ev

    # ---------------- T2: 다른 팔로 상판 누르기 (구멍·상판 위치는 hole_est 와 추정 상판 방향만 사용)
    def _support_arm(self, task):
        return "R" if task.cfg.arm == "L" else "L"

    def _goto_support(self, task, xyz, secs, integrate):
        env, b, dt = task.env, self._support_arm(task), task.cfg.ctrl_dt
        q0 = env.q_ref[b].copy() if env.q_ref[b] is not None else env.data.qpos[env.qadr[b]].copy()
        q, _, _ = env._ik_once(b, np.asarray(xyz, float), down_rot(0.0), env.data.qpos[env.qadr[b]].copy())
        n = max(1, int(round(secs / dt)))
        for i in range(n):          # 관절 목표를 부드럽게 보간 (한 번에 바꾸면 팔이 휘둘러져 상판을 침 — 2026-10-29)
            s = (i + 1) / n
            env.set_target(b, q0 + (q - q0) * (3 * s * s - 2 * s ** 3), integrate=integrate)
            self._wait(task, dt)
            if self._abort(task):
                return

    def support_down(self, task, ev):
        """상판 위 누를 점 = 추정 구멍에서 상판 중심 쪽으로 press_dist (상판 중심 방향은 카메라로 아는 상판 윤곽을 가정해 task.info 에서)."""
        env, c, b = task.env, task.cfg, self._support_arm(task)
        ev["phase"] = "support"
        p = task.info["press_xy"]
        z_touch = env.u.top_t + c.finger_below_tcp
        env.data.ctrl[env.grip[b]] = 0.0                                   # 손가락 닫고 끝으로 누름
        self._goto_support(task, np.r_[p, z_touch + 0.15], 1.2, integrate=True)
        self._goto_support(task, np.r_[p, z_touch + 0.02], 0.8, integrate=True)
        self._goto_support(task, np.r_[p, z_touch + 0.005], 0.4, integrate=True)
        self._goto_support(task, np.r_[p, z_touch - c.press_depth], 0.4, integrate=False)   # 접촉 중 적분 끔 → 누르는 힘 = 서보 강성 × 깊이
        ev["support_force_N"] = task.support_force()

    def support_up(self, task, ev):
        p = task.info["press_xy"]
        z = task.env.u.top_t + task.cfg.finger_below_tcp + 0.06
        self._goto_support(task, np.r_[p, z], 0.6, integrate=True)

    # ---------------- T1a
    def _search_points(self, prior=None):
        """쪼기 탐색점 (추정 구멍 기준 xy 오프셋, m): 간격 search_step 의 정사각 격자(반경 search_r 안), 중심에서 가까운 순.
        기본(prior 없음): 중심 = 원점, 원점 제외 (이전 동작 그대로). prior (xy, m) 가 있으면 격자 중심 = prior (prior 자체 포함) —
        첫 누르기(원점)는 insert() 가 이미 하므로 즉시 들어가는 경우는 그대로 두고, 둘째 누르기가 '예상 끝 오프셋' 자리.
        근거 (2026-10-31 results/t4/README.md): 가까운 구멍은 첫 누르기 끝−구멍이 일정 (R −0.25 손목 (−2.9, −3.4) mm, L (−2, +9) mm)
        한데 원점 격자(±6 mm)·손 기울기 기반 보정으론 못 닿거나 경계 상태 → 격자 중심을 거기로."""
        pts = []
        n = int(np.ceil(self.search_r / self.search_step))
        for ring in range(0 if prior is not None else 1, n + 1):
            for i in range(-ring, ring + 1):
                for j in range(-ring, ring + 1):
                    if max(abs(i), abs(j)) == ring:
                        pts.append(np.array([i, j]) * self.search_step)
        c = np.zeros(2) if prior is None else np.asarray(prior, float)[:2]
        pts = [p + c for p in pts]
        pts.sort(key=lambda p: np.linalg.norm(p - c))
        return pts

    def insert(self, task, ev):
        env, a = task.env, task.cfg.arm
        off = task.grasp_offset()
        hole = task.info["hole_est"]
        mouth_z = hole[2]
        q6 = float(env.data.qpos[env.qadr[a]][5])
        tcp_z = lambda: self._pose(task)[0][2]
        q6_start = q6
        dt = task.cfg.ctrl_dt
        ev.setdefault("probes", 0)

        stalls = []

        def candidate():
            """모따기·구멍 안으로 내려갔을 가능성 (확정 아님 → 탐침). 두 기준 중 하나:
            (a) 손 기준 깊이 ≥ probe_depth, (b) 직전 쪼기들이 멈춘 높이보다 1 mm 이상 낮게 멈춤.
            (b) 가 필요한 이유: 가볍게 쥔 다리가 쪼기를 반복하며 손 안에서 위로 ~5 mm 밀려 올라가 손 기준 깊이가 −3 mm 로 나옴
             (실제 +2.2 mm 맞물림) — 2026-10-28 seed 0. 미끄러짐은 쪼기당 ~0.2 mm 로 느려 직전 값과 비교하면 상쇄됨."""
            z = tcp_z()
            rel = len(stalls) > 0 and z < max(stalls[-3:]) - 0.001
            stalls.append(z)
            return mouth_z - (z - off) >= self.probe_depth or rel

        def probe():
            """누른 채 반 바퀴 돌려 나사가 걸리는지 확인: 걸리면 반 피치만큼 내려감, 아니면 그대로.
            (한 번의 깊이 문턱으로는 '모따기 위'와 '구멍 안'을 구별 못함 — 2026-10-28 T1a)"""
            nonlocal q6
            ev["probes"] += 1
            env.data.ctrl[env.grip[a]] = 0.0                              # 탐침 회전은 세게 쥐고 (가볍게 쥐면 미끄러져 다리가 안 돎)
            self._goto(task, self._pose(task)[0], q6, 0.1, correct_xy=False)
            z_start, xy = tcp_z(), self._pose(task)[0][:2].copy()
            q6_0 = q6
            while q6 < q6_0 + np.pi and not self._abort(task):
                q6 = min(q6 + self.omega * dt, q6_0 + np.pi)
                z_t = z_start - self.pitch * (q6 - q6_0) / (2 * np.pi) - 0.001
                self._goto(task, np.r_[xy, z_t], q6, dt, correct_xy=False)
            ok = z_start - tcp_z() >= self.probe_drop
            if getattr(self, "debug", False):
                print(f"  [probe t {env.data.time - task.t0:.2f}] 손 기준 하강 {(z_start - tcp_z()) * 1e3:.2f} mm → {ok}")
            if not ok:
                env.data.ctrl[env.grip[a]] = soft_grip
            return ok

        ev["phase"] = "insert"
        self.label = 0
        soft_grip = max(0.0, env.u.leg_r - self.insert_grip_force / env.sc.gripper_kp)
        env.data.ctrl[env.grip[a]] = soft_grip
        t_end = env.data.time + self.insert_time
        self._goto(task, hole + [0, 0, 0.005 + off], q6, 0.8, integrate=True)          # 정렬 (자유공간: 서보 적분)
        z_press = mouth_z - self.press + off
        # 순응 하강: 접근 후 xy 보정을 끄고 현재 위치를 목표로 → 모따기가 스터드를 중심으로 밀어 넣을 수 있게
        #  (추정 위치에 손을 고정하면 0.6 mm 어긋난 채 모따기 위에 멈춤 — 2026-10-28 T1a seed 0·1)
        self._goto(task, np.r_[hole[:2], mouth_z + 0.001 + off], q6, 0.3)
        if self.peck_firm_move:
            env.data.ctrl[env.grip[a]] = soft_grip                         # 누를 때만 가볍게
            self._goto(task, np.r_[hole[:2], mouth_z + 0.001 + off], q6, 0.1)
        xy_press = hole[:2] if self.press_correct_xy else self._pose(task)[0][:2]
        self._goto(task, np.r_[xy_press, z_press], q6, 0.8, correct_xy=self.press_correct_xy)
        bias, meas = np.zeros(2), []
        info = task.info if isinstance(task.info, dict) else {}
        # 과제가 다리별로 넘길 수 있는 값 (T4 가까운 구멍): 끝 보정 상한, 탐색 순서 사전 오프셋 (없으면 기본 동작)
        bias_max = float(info.get("tip_bias_max", self.tip_bias_max))
        prior = info.get("search_prior")

        def update_bias(cmd):
            """누른 상태의 '엔코더 추정 다리 끝 − 명령 xy(cmd)' 를 쌓고, 누르기가 tip_bias_after 회 넘게 실패한 뒤부터
            최근 tip_bias_avg 개 평균 × tip_bias_k 를 보정량으로 씀 (tip_bias_k > 0 일 때만)."""
            if self.tip_bias_k:
                p, R = self._pose(task)
                meas.append(p[:2] + off * R[:2, 2] - cmd)
                if len(meas) > self.tip_bias_after:
                    bias[:] = np.clip(self.tip_bias_k * np.mean(meas[-self.tip_bias_avg:], 0), -bias_max, bias_max)
                    ev["tip_bias_mm"] = np.round(bias * 1e3, 2).tolist()
        update_bias(hole[:2])
        if candidate() and probe():
            return True
        # peck 탐색: 정사각 나선 격자 (간격 search_step), 각 점에서 들기 → 이동 → 누르기
        pts = self._search_points(prior)
        z_up = mouth_z + 0.0015 + off
        # 보정량이 생긴 뒤에는 '보정한 중심 나선'과 '원래 중심 나선'을 번갈아 쪼기 (보정 추정이 틀리는 먼 구멍 대비:
        #  다리 끝이 모따기에 걸려 손만 기울면 추정이 +10–15 mm 틀림 — 2026-10-29 T1 seed 12–47)
        i_u, i_b, use_b = 0, 0, False
        while i_u < len(pts):
            if env.data.time > t_end or self._abort(task):
                break
            ev["search_steps"] += 1
            use_b = bool(bias.any()) and not use_b
            if use_b:
                xy = hole[:2] + (pts[i_b - 1] if i_b else 0.0) - bias
                i_b += 1
            else:
                xy = hole[:2] + pts[i_u]
                i_u += 1
            if self.peck_firm_move:                                    # 이동 중에는 세게 쥐어 다리가 진자처럼 흔들리지 않게
                env.data.ctrl[env.grip[a]] = 0.0                          # (가볍게 쥔 채 빨리 옮기면 끝이 최대 15 mm 흔들림 — 2026-10-28 dev seed 29)
            self._goto(task, np.r_[self._pose(task)[0][:2], z_up], q6, 0.08, correct_xy=False)
            while q6 > q6_start and not self._abort(task):                  # 탐침에 쓴 손목 회전을 든 상태에서 되돌림
                q6 = max(q6 - self.omega_back * dt, q6_start)
                self._goto(task, np.r_[self._pose(task)[0][:2], z_up], q6, dt, correct_xy=False)
            self._goto(task, np.r_[xy, z_up], q6, self.peck_move_time)
            if self.peck_firm_move:
                env.data.ctrl[env.grip[a]] = soft_grip
                self._goto(task, np.r_[xy, z_up], q6, 0.06)
            xy_press = xy if self.press_correct_xy else self._pose(task)[0][:2]
            self._goto(task, np.r_[xy_press, z_press], q6, 0.25, correct_xy=self.press_correct_xy)
            update_bias(xy)
            if candidate() and probe():
                return True
        return False

    # ---------------- T1b
    def twist(self, task, ev):
        env, c, a = task.env, task.cfg, task.cfg.arm
        off = task.grasp_offset()
        mouth_z = task.info["hole_est"][2]
        q6 = float(env.data.qpos[env.qadr[a]][5])
        q6_hi = env.jrange[a][5, 1] - self.q6_margin
        q6_lo = env.jrange[a][5, 0] + self.q6_margin
        ev["phase"] = "twist"
        self.label = 1
        env.data.ctrl[env.grip[a]] = 0.0                                   # 최대 조임력
        self._goto(task, self._pose(task)[0], q6, 0.2)
        xy_hold = self._pose(task)[0][:2].copy()
        z0 = self._pose(task)[0][2]
        depth0 = max(0.0, mouth_z - (z0 - off))
        z_floor = z0 - max(0.0, self.seat_depth - depth0)                # 완전 체결 깊이 이후로는 더 누르지 않음
        turned, tight_count, q6_grasp = 0.0, 0, q6
        while not self._abort(task):
            if q6 >= q6_hi:
                ev["regrasps"] += 1                                        # 재파지: 크게 열고 → 일정 속도로 되돌림 → 닫기
                self.label = 2
                z_now = self._pose(task)[0][2]
                env.data.ctrl[env.grip[a]] = env.u.leg_r + self.regrasp_gap
                self._goto(task, np.r_[xy_hold, z_now], q6, 0.3)
                while q6 > q6_lo and not self._abort(task):
                    q6 = max(q6 - self.omega_back * c.ctrl_dt, q6_lo)
                    self._goto(task, np.r_[xy_hold, z_now], q6, c.ctrl_dt)
                self._goto(task, np.r_[xy_hold, z_now], q6, 0.2)
                env.data.ctrl[env.grip[a]] = 0.0
                self._goto(task, np.r_[xy_hold, z_now], q6, 0.3)
                q6_grasp = q6
                self.label = 1
                continue
            q6 = min(q6 + self.omega * c.ctrl_dt, q6_hi)
            turned += self.omega * c.ctrl_dt
            z = max(z0 - self.pitch * turned / (2 * np.pi), z_floor)      # 명목 피치로 다리 하강 따라가기
            self._goto(task, np.r_[xy_hold, z], q6, c.ctrl_dt)              # 손을 시작 xy 에 고정 (다리 수직 유지)
            tau = env.wrist_torque_est(a)
            settled = q6 - q6_grasp >= np.radians(30)                       # 파지·회전 시작 직후 과도 토크 제외
            if settled and tau >= self.tau_hard:
                ev["tight_detected"], ev["t_tight"] = True, env.data.time - task.t0
                break
            if settled and tau >= self.tau_stop:
                tight_count += 1
                if tight_count * c.ctrl_dt >= self.tight_hold:
                    ev["tight_detected"], ev["t_tight"] = True, env.data.time - task.t0
                    break
            else:
                tight_count = 0
        # 조임 감지 후 추가 회전 (2026-10-29): 감지 시점이 잠금 경계와 0.1–0.6° 차이라 놓기 실패 (exp004 놓기 진단) → 여유
        extra = np.radians(self.tight_extra_deg) if ev["tight_detected"] else 0.0
        q6_end, z_hold = min(q6 + extra, q6_hi), self._pose(task)[0][2]
        while q6 < q6_end and not self._abort(task):
            q6 = min(q6 + self.omega * c.ctrl_dt, q6_end)
            self._goto(task, np.r_[xy_hold, z_hold], q6, c.ctrl_dt)

    def release(self, task, ev):
        env, a = task.env, task.cfg.arm
        ev["phase"] = "release"
        self.label = 3
        q6_now = float(env.data.qpos[env.qadr[a]][5])
        p = self._pose(task)[0]
        cx = not self.release_no_corr
        if self.release_no_corr:
            self._corr[:] = 0.0
        self._goto(task, p, q6_now, 0.2, correct_xy=cx)
        env.data.ctrl[env.grip[a]] = 0.035
        self._goto(task, p, q6_now, 0.4, correct_xy=cx)
        self._goto(task, p + [0, 0, 0.04], q6_now, 0.6, integrate=True, correct_xy=cx)
        ev["phase"] = "done"


def success_of(mode, ev, mt):
    if mode == "insert":
        return bool(mt["engaged"] and not mt["damaged"])
    return bool(mt["locked"] and not mt["damaged"])      # twist / full: 조임 판정으로 잠김 & 무손상


def run_episode(seed, cfg=None, expert=None, task=None):
    task = task or T1Task(cfg)
    if task.cfg.mode == "full" and task.cfg.max_time < 40.0:
        task.cfg.max_time = 40.0
    expert = expert or ScriptedTwister()
    w0 = time.perf_counter()
    task.reset(seed)
    ev = expert.run(task)
    mt = task.metrics()
    out = dict(seed=seed, mode=task.cfg.mode, **ev, **mt, sim_time_s=task.env.data.time - task.t0, wall_s=time.perf_counter() - w0)
    out["success"] = success_of(task.cfg.mode, ev, mt)
    if task.cfg.mode in ("insert", "full") and ev.get("expert_inserted") is not None:
        out["insert_judgement_correct"] = bool(ev["expert_inserted"] == mt["engaged"])
    return out
