"""T4: 상판 실제 구멍 4 개에 다리 4 개 체결 — 팔마다 같은 쪽 구멍 2 개 (2026-10-29).

근거: results/reach/20261029-113459 (구멍마다 같은 쪽 팔만 닿음), results/t4_layout (상판 위치·받침대 간격·충돌 검사).
순서: 팔마다 먼 구멍 → 가까운 구멍 (가까운 구멍에 먼저 세운 다리 0.4 m 가 먼 구멍으로 가는 팔 경로를 막기 때문).
두 팔은 동시에 움직임 (simultaneous=True). 각 팔은 T1 스크립트 전문가(ScriptedTwister, 수정 없음)를 그대로 쓰고,
두 전문가를 스레드로 돌려 시뮬레이션 스텝만 맞춤(Lockstep) — 스텝은 두 팔이 모두 다음 제어 주기를 요청했을 때만 진행되므로
결과는 스레드 순서와 무관하게 결정적.

다리 공급 (supply_mode):
 - "oracle" (기본): 팔이 빈 손으로 다음 구멍 위로 이동 → 다리를 손가락 사이에 순간 배치 → 쥠. ⚠️ 실제 기술 아님.
 - "pick": 팔 바깥쪽 바닥에 눕힌 다리를 집어(중력 피벗) 정렬 지그에서 수직으로 세우고 쥔 길이를 재서 운반 (casil/tasks/leg_pick.py,
   results/t4/README.md). 지그 위치는 보정값.
구멍·다리 추정 (perception):
 - "oracle_noise" (기본): 참값 + 정규 잡음 (구멍 σ hole_est_noise, 다리 σ leg_est_noise·1°). ⚠️ 카메라 아님.
 - "camera": 리셋 직후(팔 HOME, 정지 장면) 장면의 RealSense 자리 깊이 카메라 한 장으로 구멍 4 개 중심과 눕힌 다리의 스터드 끝·축을
   추정 (casil/perception/depth_parts.py). 검출 실패는 에피소드 실패 (percep_fail). 다리는 집기 직전 다시 찍지 않음.
어느 쪽이든 넣기 실패 다리 치우기는 오라클이고 테이블 뒤집기가 없음 → T4 성공 ≠ 테이블 조립 성공.
정보: 전문가는 T1 과 같음(엔코더·손목 토크·추정 구멍 위치). 특권 정보(실제 구멍·나사 상태·접촉)는 평가에만.
"""
from dataclasses import dataclass, field
import threading, time
import numpy as np
import mujoco
from casil.envs.bimanual_utter import BimanualUtterEnv, SceneSpec, down_rot, HOME_Q, ARMS
from casil.tasks.t1_twist_leg import T1Config, ScriptedTwister


@dataclass
class T4Config:
    # results/t4_layout/20261029-134355: arm_y 0.37 에서 상판 x 0.17–0.24 전 구간 네 구멍 통과(IK·정적 충돌), 받침대 간격 19.5 mm
    #  (0.35 = 기존 70 cm 간격은 간격 −0.5 mm 로 상판 위치 오차 ±1 cm 를 못 견딤) → 가운데 0.205
    top_center: tuple = (0.205, 0.0)
    arm_y: float = 0.37
    top_pos_noise: float = 0.01
    hole_est_noise: float = 0.0015
    start_height: float = 0.012
    leg_time: float = 40.0              # 다리 하나(넣기+조이기+놓기) 시간 상한
    ctrl_dt: float = 0.02
    simultaneous: bool = True
    grip_force: float = 20.0            # T1 전문가 기준선과 같음 (eval_t1 --grip 20)
    tight_extra_deg: float = 6.0        # 데이터셋 v4 전문가와 같음
    supply_time: float = 2.0            # 오라클 공급 전 빈 손 이동 시간
    settle_max: float = 3.0             # 공급 전 팔 정지 대기 상한 (s)
    settle_qvel: float = 0.005          # 정지 판정 관절 속도 (rad/s)
    settle_after: float = 0.5           # 쥔 뒤 대기 (s)
    expert_kw: dict = field(default_factory=dict)   # ScriptedTwister 추가 인자 (예: tip_bias_k, insert_time). 기본 {} = 기준선
    # 다리 공급 방식: "oracle" (손에 순간 배치, 기본) | "pick" (바닥 다리 집기 + 정렬 지그, casil/tasks/leg_pick.py)
    supply_mode: str = "oracle"
    # pick 배치 (scratch pick_test, 48 회 집기 48/48): 지그 x 0.06 (다리 윗끝 x ≥ 0.136 과 2.6 cm 여유), 다리 줄 |y| 0.50·0.56
    #  (바깥 줄 0.60 은 z 0.04 에서 도달 한계 → IK 가 손 방향을 포기, 집기 실패 2/24)
    #  줄 0.50·0.56 은 안쪽 다리를 집을 때 벌린 손가락이 6 cm 옆 다리를 쳐 굴림 (T4 pick 집기 실패 35/96); 0.50·0.58 + 바깥 먼저도
    #  잡는 점 흩어짐(놓기 ±1 cm, 기울기 ±3° × 0.37 m = ±1.9 cm)에 9 N 접촉 → 간격 10 cm: 바깥 0.56 먼저, 안쪽 0.46
    #  (안쪽 줄은 받침대 y ≤ 0.43 과 x 범위(다리 x ≥ 0.136, 받침대 ≤ 0.06)가 달라 안 겹침). 손가락 벌림 0.035 → 0.028
    jigs: tuple = ((0.06, 0.50), (0.06, -0.50))     # pick: 팔별 정렬 지그 위치 (L, R)
    leg_slots_y: tuple = (0.56, 0.46)                # pick: 팔 바깥쪽 눕힌 다리 줄 (|y|), 집는 순서 = 바깥 → 안쪽
    # carry_z 0.48 은 구멍 위 먼 지점에서 도달 한계(IK 오차 20 mm) → 손이 4° 기울며 매달린 다리가 패드를 따라 4 mm 미끄러짐
    #  (scratch t4_pick_trace seed 5 R: 지그에서 0 mm → 운반 뒤 −4 mm → R 먼 구멍 넣기 실패) → 0.44 (다리 바닥 z 0.056, 눕힌 다리 위 1.6 cm)
    pick_kw: dict = field(default_factory=lambda: dict(open_ctrl=0.028, carry_z=0.44))   # PickConfig 인자
    carry_fwd_x: float = 0.25                        # pick: 운반 첫 경유점 x (받침대 x ≤ 0.06 을 지나지 않게 앞으로 먼저)
    use_tip_offset: bool = True                      # pick: 지그에서 잰 손 좌표계 다리 치우침을 전문가에 넘김
    # 평면 찍기 재보정은 쥔 길이를 ±0.8 mm 밖에 못 고치고 누르는 동안 다리가 패드를 따라 미끄러져(치우침 −4~−17 mm) 악화 → 기본 꺼짐
    touch_calib: bool = False                        # pick: 운반 후 구멍 옆 평면을 찍어 쥔 길이 재보정
    grasp_off_bias: float = 0.0                      # pick: 지그에서 잰 쥔 길이에 더하는 상수 (운반 중 다리가 0.3~1.3 mm 내려감, 시뮬 측정)
    touch_dx: float = 0.015                          # pick: 찍는 점 = 추정 구멍 + x 방향 이 거리 (입구 반폭 10 mm 밖)
    leg_tip_x: float = 0.55                          # pick: 눕힌 다리 스터드 끝 x (윗끝이 팔 쪽, x ≈ 0.15)
    leg_place_noise: float = 0.01                    # pick: 다리 놓인 위치 ± (m), 방향 ± 3°
    leg_est_noise: float = 0.002                     # pick: 카메라 추정 잡음 (위치 σ, m), 방향 σ 1°
    floor_roll: float = 0.002                        # pick: 바닥 구름 마찰 계수 (m) ⚠️ 카펫 가정
    # 구멍·다리 추정: "oracle_noise" (참값 + 잡음, 기본) | "camera" (깊이 카메라 한 장, casil/perception/depth_parts.py)
    perception: str = "oracle_noise"
    cam_kw: dict = field(default_factory=dict)       # DepthCamConfig 인자 (예: noise_1m)
    # 가까운 구멍(h0·h1) 넣기 시작 손목각 (팔별, rad). 기본 {} = 모든 구멍 joint6 하한 + 0.25 (= −2.89, 두 팔 같음).
    #  두 팔은 거울상 배치인데 손목각이 같아 손가락 여닫는 축이 거울상이 아님 (L 3°, R 147°) → 가볍게 쥔 다리가 패드 면을 따라 피벗할 때
    #  R 만 −x 2 mm 성분이 생기고, 누르는 중 x 추종 이득이 0.3 이라 못 고침 → R 가까운 구멍이 구멍 추정 −x 0.7 mm 에 2/12 로 무너짐
    #  (2026-10-30 원인 분석, results/t4/README.md). {"R": -0.25} 면 R 의 손가락 축이 L 의 거울상(176°). 조이기 재파지 하한은 그대로 −2.89.
    near_q6_start: dict = field(default_factory=dict)
    # 가까운 구멍(h0·h1) 쪼기 탐색 격자의 중심(사전 명령 오프셋 = −예상 끝 치우침, 팔별, m) 과 끝 보정(tip_bias) 상한 (팔별, m). 기본 {} = 이전 동작.
    #  근거 (2026-10-31 results/t4/README.md): 가까운 구멍은 첫 누르기 끝−구멍이 일정 (dev 추적: R(손목 −0.25) (−2.6, −3.2) ± (0.5, 0.8) mm,
    #  L (−2.4, +7.9) ± (0.8, 1.3) mm) 한데 원점 격자(±6 mm)·손 기울기 기반 끝 보정(R 은 y 로 −10~−14 mm 틀림: 다리가 패드 면을 따라 피벗)으로는
    #  못 닿거나 경계 상태 → 격자 중심을 사전값(= −끝 치우침)으로. 현재 배치 권장: {"R": [0.0026, 0.0032], "L": [0.0024, -0.0079]}, R 보정 상한 0.005
    #  (dev 30 → 45/48, held-out 32 → 45/48). 값은 현재 배치 측정값 (배치가 바뀌면 다시 측정).
    near_search_prior: dict = field(default_factory=dict)
    near_tip_bias_max: dict = field(default_factory=dict)
    # 기술 정책 교체 (2026-10-31): 비어 있지 않으면 팔마다 ScriptedTwister 대신 casil.policies.skill_bc.SkillRunner(**skill_policy) 가
    #  '넣기+조이기+놓기' 구간을 맡는다 (예: {"ckpt": "experiments/exp005_t4_skill_bc/<run>/model.pt", "ens": 0.1}).
    #  집기·운반·치우기·평가는 그대로. 기본 {} = 스크립트 전문가 (이전 동작).
    skill_policy: dict = field(default_factory=dict)


class Lockstep:
    """여러 스레드(팔별 전문가)가 env.step 요청을 모으면 가장 짧은 요청만큼 한 번에 진행."""

    def __init__(self, env, on_chunk=None):
        self.env, self.on_chunk = env, on_chunk
        self.cv = threading.Condition()
        self.req, self.done, self.err = {}, set(), []

    def wait(self, k, n):
        with self.cv:
            self.req[k] = n
            self.cv.notify_all()
            while self.req.get(k, 0) > 0:
                self.cv.wait()

    def run(self, fns):
        def body(k, f):
            try:
                f()
            except BaseException as e:          # noqa: BLE001 — 다른 스레드가 영원히 기다리지 않게 기록 후 종료 처리
                self.err.append((k, e))
            finally:
                with self.cv:
                    self.done.add(k); self.req.pop(k, None); self.cv.notify_all()
        ths = [threading.Thread(target=body, args=(k, f), daemon=True) for k, f in fns.items()]
        for t in ths:
            t.start()
        while True:
            with self.cv:
                while True:
                    live = [k for k in fns if k not in self.done]
                    if not live or all(self.req.get(k, 0) > 0 for k in live):
                        break
                    self.cv.wait()
                if not live:
                    break
                n = min(self.req[k] for k in live)
                self.env.step(n)
                if self.on_chunk:
                    self.on_chunk()
                for k in live:
                    self.req[k] -= n
                self.cv.notify_all()
        for t in ths:
            t.join()
        if self.err:
            raise RuntimeError(f"팔 스레드 오류 {self.err[0][0]}: {self.err[0][1]!r}") from self.err[0][1]


class _ArmEnv:
    """전문가에게 주는 env: 모든 속성은 실제 env, step 만 Lockstep 으로."""

    def __init__(self, env, lock, k):
        object.__setattr__(self, "_env", env); object.__setattr__(self, "_lock", lock); object.__setattr__(self, "_k", k)

    def __getattr__(self, name):
        return getattr(self._env, name)

    def step(self, n=1):
        if self._lock is None:
            self._env.step(n)
        else:
            self._lock.wait(self._k, n)


class LegJob:
    """ScriptedTwister 가 쓰는 T1Task 인터페이스 (env, cfg, thread, t0, info, grasp_offset)."""

    def __init__(self, env, arm, hole, leg, hole_true, hole_est, max_time, ctrl_dt, grasp_off=None, tip_offset=None, **info):
        self.env = env
        self.cfg = T1Config(mode="full", hole=hole, leg=leg, arm=arm, max_time=max_time, ctrl_dt=ctrl_dt)
        self.info = dict(hole_true=hole_true, hole_est=hole_est, tip_offset_hand=tip_offset, **info)   # 추가: search_prior, tip_bias_max
        self.t0 = env.data.time
        self._off = grasp_off          # 집기 기술이 지그에서 잰 쥔 길이 (None = 오라클 공급의 설계값)

    @property
    def thread(self):
        return self.env.threads[self.cfg.hole * 4 + self.cfg.leg]

    def grasp_offset(self):
        if self._off is not None:
            return self._off
        u = self.env.u
        return u.stud_len + u.leg_len - 0.02


class T4Task:
    def __init__(self, cfg: T4Config | None = None):
        self.cfg = c = cfg or T4Config()
        self.env = BimanualUtterEnv(scene=SceneSpec(top_center=c.top_center, arm_y=c.arm_y, gripper_force=c.grip_force,
                                                    **(dict(jigs=c.jigs, floor_condim=6, floor_roll=c.floor_roll)
                                                       if c.supply_mode == "pick" else {})))
        m = self.env.model
        self.top_q = m.jnt_qposadr[m.joint("top_free").id]
        self.leg_q = {i: m.jnt_qposadr[m.joint(f"leg{i}_free").id] for i in range(4)}
        self.leg_v = {i: m.jnt_dofadr[m.joint(f"leg{i}_free").id] for i in range(4)}
        self.j7 = {a: m.jnt_qposadr[m.joint(f"{a}/joint7").id] for a in ARMS}
        self.j8 = {a: m.jnt_qposadr[m.joint(f"{a}/joint8").id] for a in ARMS}
        self.arm_bodies = {a: {b for b in range(m.nbody) if m.body(b).name.startswith(f"{a}/")} for a in ARMS}
        self.leg_body = {i: m.body(f"leg{i}").id for i in range(4)}
        self.top_body = m.body("top").id
        self.percep = None
        if c.perception == "camera":
            from casil.perception.depth_parts import DepthPartEstimator, DepthCamConfig
            self.percep = DepthPartEstimator(self.env, DepthCamConfig(**c.cam_kw))
        elif c.perception != "oracle_noise":
            raise ValueError(f"perception={c.perception!r}")
        # 기록·확장 지점 (기본 없음): hooks["arm_env"](aenv, arm) → 팔 전문가에 줄 env (예: 기술 구간 기록기),
        #  hooks["skill_end"](arm, job, ev, ctx) → 기술 구간 종료 직후. ctx[arm] = 기술 구간 동안 dict(job, expert), 그 외 None.
        self.hooks = {}
        self.ctx = {a: None for a in ARMS}
        self._skill = {}
        if c.skill_policy:
            from casil.policies.skill_bc import SkillRunner
            self._skill = {a: SkillRunner(**c.skill_policy) for a in ARMS}       # 팔마다 인스턴스 (스레드 간 상태 공유 없음)

    def reset(self, seed):
        env, c, u = self.env, self.cfg, self.env.u
        rng = np.random.default_rng(seed)
        env.reset()
        d = env.data
        cx, cy = np.array(c.top_center) + rng.uniform(-c.top_pos_noise, c.top_pos_noise, 2)
        d.qpos[self.top_q:self.top_q + 7] = [cx, cy, u.top_t, 0, 1, 0, 0]
        self.holes_true = [np.array([cx + hx, cy - hy, u.top_t]) for hx, hy in u.holes_xy()]   # 뒤집힌 상판: body y → 세계 −y
        self.holes_est = [h + np.r_[rng.normal(0, c.hole_est_noise, 2), 0.0] for h in self.holes_true]
        # 계획: 팔마다 같은 쪽 구멍, 먼(x 큰) 구멍 먼저. 다리 번호 = 순서대로 L0, R0, L1, R1
        self.plan = {}
        for a, sgn in (("L", 1), ("R", -1)):
            hs = sorted([h for h in range(4) if np.sign(self.holes_true[h][1]) == sgn], key=lambda h: -self.holes_true[h][0])
            self.plan[a] = hs
        self.legs_of = {"L": [0, 2], "R": [1, 3]}
        env.active_threads = [(h, l) for a in ARMS for h in self.plan[a] for l in self.legs_of[a]]
        for i in range(4):          # 공급 전 다리는 작업 영역 밖 (T1 수정판과 같은 비겹침 배치)
            d.qpos[self.leg_q[i]:self.leg_q[i] + 7] = [1.2, -0.15 + 0.1 * i, u.leg_r, np.cos(np.pi / 4), 0, np.sin(np.pi / 4), 0]
        self.leg_est = {}
        if c.supply_mode == "pick":
            # 팔 바깥쪽 바닥에 눕힘: 윗끝이 팔 쪽(−x), 팔마다 첫 다리가 안쪽 줄. 놓인 위치·방향 잡음 + 카메라 추정 잡음
            for a, sgn in (("L", 1), ("R", -1)):
                for slot, i in enumerate(self.legs_of[a]):
                    yaw = rng.uniform(-np.radians(3), np.radians(3))
                    ax = np.array([-np.cos(yaw), -np.sin(yaw), 0.0])
                    tip = np.array([c.leg_tip_x, sgn * c.leg_slots_y[slot], u.leg_r]) + np.r_[rng.uniform(-1, 1, 2) * c.leg_place_noise, 0]
                    xb = np.array([0, 0, 1.0])
                    qq = np.zeros(4); mujoco.mju_mat2Quat(qq, np.stack([xb, np.cross(ax, xb), ax], 1).reshape(9))
                    d.qpos[self.leg_q[i]:self.leg_q[i] + 7] = [*tip, *qq]
                    # 카메라 추정 잡음 (집기 직전 실제 자세에 더함 — supply)
                    self.leg_est[i] = (rng.normal(0, c.leg_est_noise, 2), rng.normal(0, np.radians(1)))
        for a in ARMS:
            d.qpos[env.qadr[a]] = HOME_Q
            env.set_target(a, HOME_Q, grip=0.035)
            d.ctrl[env.act[a]] = HOME_Q
        mujoco.mj_forward(env.model, d)
        env.step(300)
        self.percep_fail, self.percep_info = None, {}
        if self.percep is not None:
            self._perceive(seed)
        self.t0 = d.time
        self.top_init = d.qpos[self.top_q:self.top_q + 7].copy()
        self.current = {a: None for a in ARMS}       # 팔이 지금 다루는 다리 (충돌 집계에서 제외)
        self.tip_offset = {a: None for a in ARMS}    # pick: 지그에서 잰 손 좌표계 다리 치우침
        self.col = dict(arm_arm_steps=0, arm_top_steps=0, arm_other_leg_steps=0, arm_other_leg_maxN=0.0, discard_damaged=0, discard_engaged=0)
        self.log = {a: [] for a in ARMS}
        self.ctx = {a: None for a in ARMS}
        self.seed = seed

    # ---------------- 카메라 추정 (perception="camera"): 정지 장면 한 장 → holes_est, leg_cam
    def _perceive(self, seed):
        env, c, u = self.env, self.cfg, self.env.u
        self.percep.rng = np.random.default_rng(seed + 10_000)      # 깊이 잡음 (cam_kw noise_1m > 0 일 때만)
        r = self.percep.estimate(u)
        info = dict(hole_fail=r["hole_info"].get("fail"), n_legs_detected=len(r["legs"]))
        if r["holes"] is None:
            self.percep_fail = f"holes:{info['hole_fail']}"
        else:
            self.holes_est = [np.asarray(h, float) for h in r["holes"]]
            info["hole_err_mm"] = [round(float(np.linalg.norm(self.holes_est[i][:2] - self.holes_true[i][:2])) * 1e3, 2) for i in range(4)]
        self.leg_cam = {}
        if c.supply_mode == "pick":
            d = env.data
            for a, sgn in (("L", 1), ("R", -1)):
                side = sorted([x for x in r["legs"] if np.sign(x[0][1]) == sgn], key=lambda x: -abs(x[0][1]))   # 바깥 줄 먼저
                if len(side) != 2:
                    self.percep_fail = self.percep_fail or f"legs_{a}:{len(side)}"
                    continue
                for slot, i in enumerate(self.legs_of[a]):
                    tip, ax, _ = side[slot]
                    self.leg_cam[i] = (tip, ax)
                    b = self.leg_body[i]
                    info[f"leg{i}_tip_err_mm"] = round(float(np.linalg.norm(tip[:2] - d.xpos[b][:2])) * 1e3, 2)
        self.percep_info = info

    # ---------------- 오라클 공급 (⚠️ 실제 기술 아님)
    def supply(self, aenv, a, leg, hole, ev=None):
        """다리를 쥔 채 구멍 위 시작 자세로. pick 모드: 집기 기술 → 반환 쥔 길이 (실패 시 None). oracle 모드: 순간 배치 → None."""
        env, c, u = self.env, self.cfg, self.env.u
        off = u.stud_len + u.leg_len - 0.02
        pick = c.supply_mode == "pick"
        grip = 0.035
        tip = self.holes_est[hole] + [0, 0, c.start_height]
        q6_start = env.jrange[a][5, 0] + 0.25                   # T1 과 같이 손목 하한 근처에서 시작
        if hole in (0, 1) and a in c.near_q6_start:
            q6_start = float(c.near_q6_start[a])
        if pick:
            from casil.tasks.leg_pick import LegPicker, PickConfig
            b = self.leg_body[leg]
            if self.percep is not None:                          # 카메라 추정 (리셋 때 찍은 값)
                tip_est, ax_est = self.leg_cam[leg]
            else:                                                # ⚠️ 참값 + 잡음
                dxy, dyaw = self.leg_est[leg]
                ax = env.data.xmat[b].reshape(3, 3)[:, 2]
                ye = np.arctan2(ax[1], ax[0]) + dyaw
                tip_est, ax_est = env.data.xpos[b] + np.r_[dxy, 0.0], np.array([np.cos(ye), np.sin(ye), 0.0])
            ev["pick_leg_true_xy"] = np.round(env.data.xpos[b][:2], 4).tolist()
            ev["pick_leg_est_err_mm"] = round(float(np.linalg.norm(tip_est[:2] - env.data.xpos[b][:2])) * 1e3, 2)
            pk = LegPicker(env, aenv.step, a, c.ctrl_dt, cfg=PickConfig(**c.pick_kw))
            jig = c.jigs[0 if a == "L" else 1]
            # 두 번째 다리부터: 세워 둔 다리 위에서 바로 관절 보간으로 돌면 손 몸체가 그 다리를 100 N 으로 밂 (seed 0·14) → 먼저 바깥쪽으로 물러남
            retreat = (c.carry_fwd_x, jig[1]) if self.log[a] else None
            off = pk.run(tip_est, ax_est, jig, ev, retreat_xy=retreat)
            if off is None:
                return None
            self.tip_offset[a] = pk.tip_offset_hand if c.use_tip_offset else None
            off += c.grasp_off_bias
            # 운반: 직교 좌표 직선 (지그 위 → 앞으로 x carry_fwd_x → 구멍 위 → 하강), 손 방향 유지, IK 는 직전 해에서 이어감.
            #  관절 공간 보간은 매달린 다리(바닥 z ≈ 0.10)가 받침대(높이 0.35) 옆을 휘둘러 지나며 기울고, 그 다리가 상판을 쳐
            #  팔이 튕김 (2026-10-29 scratch t4_pick_trace seed 1: 넣기 시작 시 다리 끝 7 cm 벗어남, 11°)
            #  경유점: 앞으로(x carry_fwd_x) → 구멍 줄(y)까지 옆으로 → 구멍 위까지 x 방향 → 하강. 지그→가까운 구멍 대각선은 받침대 모서리
            #  (0.06, ±0.31)에서 3 cm 라 운반 중 흔들림(≤ 2.7 cm)에 매달린 다리가 스침 (seed 5·7: 가까운 구멍 도착 시 치우침 +6~11 mm)
            p0 = env.tcp_pose(a)[0]
            w1 = np.array([c.carry_fwd_x, p0[1], p0[2]])
            w2 = np.array([c.carry_fwd_x, tip[1], p0[2]])
            w3 = np.array([tip[0], tip[1], p0[2]])
            w4 = tip + [0, 0, off]
            pes = [pk._cart(p0, w1, pk.R, 1.5, 0.0)[0], pk._cart(w1, w2, pk.R, 1.5, 0.0)[0],
                   pk._cart(w2, w3, pk.R, 1.5, 0.0)[0], pk._cart(w3, w4, pk.R, 1.0, 0.0)[0]]
            ev["carry_ik_pe_mm"] = round(max(pes) * 1e3, 2)
            if c.touch_calib:
                # 쥔 길이 재보정: 구멍 옆 평면(구멍 중심 +15 mm, 입구 반폭 10 mm 밖)에 스터드 끝을 대고 손 높이 − 상판면 높이(추정 구멍 z).
                #  지그에서 잰 값은 운반 중 다리가 1~1.5 mm 미끄러져 실제보다 짧음 → 엔코더 깊이가 얕게 읽혀 맞물림을 못 알아챔 (seed 5·14)
                dt_c = int(round(c.ctrl_dt / env.model.opt.timestep))
                xy_t = tip[:2] + [c.touch_dx, 0.0]
                z_surf = self.holes_est[hole][2]
                p = env.tcp_pose(a)[0]
                pk._cart(p, np.r_[xy_t, p[2]], pk.R, 0.6, 0.0)
                pk._cart(env.tcp_pose(a)[0], np.r_[xy_t, z_surf + off + 0.003], pk.R, 0.6, 0.0)
                q_t, _, _ = env._ik_once(a, np.r_[xy_t, z_surf + off - 0.004], pk.R, env.q_ref[a].copy())
                env.set_target(a, q_t, grip=0.0, integrate=False)          # 접촉 중 적분 끔 (T1 누르기와 같음)
                zs = []
                for _ in range(int(round(1.2 / c.ctrl_dt))):
                    aenv.step(dt_c)
                    zs.append(env.tcp_pose(a)[0][2])
                    if len(zs) > 10 and abs(zs[-1] - zs[-6]) < 2e-5:
                        break
                off_cal = float(zs[-1] - z_surf)
                ev["touch_off_mm"], ev["touch_off_delta_mm"] = round(off_cal * 1e3, 2), round((off_cal - off) * 1e3, 2)
                if abs(off_cal - off) < 0.005:
                    off = off_cal
                pk._cart(env.tcp_pose(a)[0], np.r_[xy_t, z_surf + off + 0.02], pk.R, 0.5, 0.0)
                pk._cart(env.tcp_pose(a)[0], w4, pk.R, 0.8, 0.0)
            # 손목을 시작각으로 (기본 하한 근처, T1 시작 자세와 같이; TCP 는 link6 축 위라 손목 회전으로 움직이지 않음)
            q = env.q_ref[a].copy(); q6_0, q6_1 = q[5], q6_start
            n = max(1, int(round(1.0 / c.ctrl_dt)))
            for i in range(n):
                s = (i + 1) / n
                q[5] = q6_0 + (q6_1 - q6_0) * (3 * s * s - 2 * s ** 3)
                env.set_target(a, q, grip=0.0, integrate=True)
                aenv.step(int(round(c.ctrl_dt / env.model.opt.timestep)))
            dt_c = int(round(c.ctrl_dt / env.model.opt.timestep))
            for _ in range(int(round(c.settle_max / c.ctrl_dt))):
                aenv.step(dt_c)
                if np.abs(env.data.qvel[env.dadr[a]]).max() < c.settle_qvel:
                    break
            aenv.step(int(round(c.settle_after / env.model.opt.timestep)))
            return off
        # IK 시작점 = HOME (T1 초기화와 같음). 현재 자세에서 시작하면 다른 해(팔꿈치 방향)로 가 먼 구멍 넣기가 실패 (T1 12/12 vs T4 2/6, dev)
        q, pe, re = env.ik(a, tip + [0, 0, off], down_rot(0.0), q0=HOME_Q)
        if pe > 2e-3 or re > np.radians(3):
            raise RuntimeError(f"공급 자세 IK 실패 {a} hole{hole} pe={pe:.4f}")
        q[5] = q6_start
        q0 = env.q_ref[a].copy() if env.q_ref[a] is not None else env.data.qpos[env.qadr[a]].copy()
        # 위로 들어 올린 뒤 이동 (다른 다리·상판 위를 쓸지 않게): 현재 → 위 → 목표 위 → 목표
        p_now = env.tcp_pose(a)[0]
        lift = max(p_now[2], tip[2] + off) + 0.03
        q_up, _, _ = env._ik_once(a, np.r_[p_now[:2], lift], down_rot(0.0), env.data.qpos[env.qadr[a]].copy())
        q_up2, _, _ = env._ik_once(a, np.r_[tip[:2], lift], down_rot(0.0), q)
        q_up[5] = q_up2[5] = q[5]
        n = max(1, int(round(c.supply_time / 3 / c.ctrl_dt)))
        for qa, qb in ((q0, q_up), (q_up, q_up2), (q_up2, q)):
            for i in range(n):
                s = (i + 1) / n
                env.set_target(a, qa + (qb - qa) * (3 * s * s - 2 * s ** 3), grip=grip)
                aenv.step(int(round(c.ctrl_dt / env.model.opt.timestep)))
        # 정지 대기: 이동 직후엔 서보 적분이 풀리며 손이 ~4 mm/s 흘러 쥔 다리가 흔들림 (tip−TCP 12 mm, 먼 구멍 넣기 50 % — dev seed 1)
        #  → 관절 속도가 작아질 때까지 (최대 settle_max) 기다린 뒤 공급. T1 초기화는 정지 자세에서 시작
        dt_c = int(round(c.ctrl_dt / env.model.opt.timestep))
        for _ in range(int(round(c.settle_max / c.ctrl_dt))):
            aenv.step(dt_c)
            if np.abs(env.data.qvel[env.dadr[a]]).max() < c.settle_qvel:
                break
        p, R = env.tcp_pose(a)
        tip_now = p - R[:, 2] * 0.0 - np.array([0, 0, off])      # 접근축 = −z 가정 (IK 자세오차 < 3°)
        d = env.data
        d.qpos[self.leg_q[leg]:self.leg_q[leg] + 7] = [*tip_now, 1, 0, 0, 0]
        d.qvel[self.leg_v[leg]:self.leg_v[leg] + 6] = 0
        d.qpos[self.j7[a]], d.qpos[self.j8[a]] = u.leg_r, -u.leg_r
        env.data.ctrl[env.grip[a]] = 0.0
        aenv.step(int(round(c.settle_after / env.model.opt.timestep)))

    def _arm_script(self, aenv, a):
        c = self.cfg
        for hole, leg in zip(self.plan[a], self.legs_of[a]):
            self.current[a] = leg
            pev = {}
            t_s = self.env.data.time
            off = self.supply(aenv, a, leg, hole, pev)
            if c.supply_mode == "pick" and off is None:          # 집기 실패: 넣기 안 함 (다리는 오라클로 치움)
                self.log[a].append(dict(hole=hole, leg=leg, t_start=float(t_s - self.t0), t_end=float(self.env.data.time - self.t0),
                                        phase="pick_failed", **pev))
                self.discard(aenv, a, leg)
                self.current[a] = None
                continue
            extra = {}
            if hole in (0, 1):                                       # 가까운 구멍 전용 전문가 인자 (기본 {} = 없음)
                if a in c.near_search_prior:
                    extra["search_prior"] = np.asarray(c.near_search_prior[a], float)[:2]
                if a in c.near_tip_bias_max:
                    extra["tip_bias_max"] = float(c.near_tip_bias_max[a])
            job = LegJob(aenv, a, hole, leg, self.holes_true[hole], self.holes_est[hole].copy(), c.leg_time, c.ctrl_dt, grasp_off=off,
                         tip_offset=self.tip_offset.get(a), **extra)
            ex = self._skill.get(a) or ScriptedTwister(tight_extra_deg=c.tight_extra_deg, **c.expert_kw)
            self.ctx[a] = dict(job=job, expert=ex)
            ev = ex.run(job)
            if self.hooks.get("skill_end"):
                self.hooks["skill_end"](a, job, ev, self.ctx[a])
            self.ctx[a] = None
            th = job.thread          # 구간 끝 나사 상태 (특권, 진단 로그 전용 — 치우기 전 값: 잠겼지만 안 놓은 경우를 구별)
            self.log[a].append(dict(hole=hole, leg=leg, t_start=float(job.t0 - self.t0), t_end=float(self.env.data.time - self.t0),
                                    **{k: ev.get(k) for k in ("phase", "expert_inserted", "tight_detected", "regrasps", "search_steps")},
                                    **({"policy_steps": ev["policy_steps"]} if "policy_steps" in ev else {}),
                                    **{k: ev[k] for k in ev if k.startswith("safety_")},          # 안전층 통계 (skill_policy.safety, 2026-11-02)
                                    end_engaged=bool(th.engaged), end_seated=bool(th.seated), end_locked=bool(th.locked),
                                    peak_tau=round(float(th.peak_tau), 3), peak_force=round(float(th.peak_force), 1),   # 특권 진단: 구간 중 나사 토크·축력 최대
                                    **pev))
            if ev.get("phase") != "done":
                self.discard(aenv, a, leg)
            self.current[a] = None

    def discard(self, aenv, a, leg):
        """⚠️ 오라클: 넣기 실패 시 전문가는 다리를 쥔 채 끝남 → 손을 열고 다리를 작업 영역 밖으로 치움 (복구 기술 없음)."""
        env, u = self.env, self.env.u
        env.data.ctrl[env.grip[a]] = 0.035
        aenv.step(int(round(0.3 / env.model.opt.timestep)))
        d = env.data
        # 나사 모델 상태 해제 후 순간이동 (전문가가 '넣기 실패'로 판단했어도 실제로는 맞물려 있을 수 있음 — 맞물린 채 1 m 밖으로 옮기면
        #  나사 구속력이 발산해 시뮬레이션 NaN, 2026-10-29 pick seed 14·17·27·44). 손상 여부는 지표용으로 보존
        for k, th in enumerate(env.threads):
            if k % 4 == leg:
                self.col["discard_damaged"] += int(bool(th.damaged))
                self.col["discard_engaged"] += int(bool(th.engaged))
                th.reset()
        d.qpos[self.leg_q[leg]:self.leg_q[leg] + 7] = [1.2, -0.15 + 0.1 * leg, u.leg_r, np.cos(np.pi / 4), 0, np.sin(np.pi / 4), 0]
        d.qvel[self.leg_v[leg]:self.leg_v[leg] + 6] = 0
        # 파생량 갱신: 안 하면 다음 스텝의 나사 모델이 옛 xpos(구멍 안)로 다시 맞물림 판정 → 1 m 떨어진 다리에 구속력 → 발산 (seed 14 재현)
        mujoco.mj_forward(env.model, d)

    def _contacts(self):
        m, d = self.env.model, self.env.data
        hit = dict(aa=False, at=False, al=False)
        f6 = np.zeros(6)
        for i in range(d.ncon):
            con = d.contact[i]
            b1, b2 = m.geom_bodyid[con.geom1], m.geom_bodyid[con.geom2]
            for a in ARMS:
                o = "R" if a == "L" else "L"
                mine = (b1 in self.arm_bodies[a], b2 in self.arm_bodies[a])
                if not any(mine):
                    continue
                other = b2 if mine[0] else b1
                if other in self.arm_bodies[o]:
                    hit["aa"] = True
                elif other == self.top_body:
                    hit["at"] = True
                else:
                    for l, bl in self.leg_body.items():
                        if other == bl and l != self.current[a]:
                            hit["al"] = True
                            mujoco.mj_contactForce(m, d, i, f6)
                            self.col["arm_other_leg_maxN"] = max(self.col["arm_other_leg_maxN"], abs(float(f6[0])))
        self.col["arm_arm_steps"] += hit["aa"]
        self.col["arm_top_steps"] += hit["at"]
        self.col["arm_other_leg_steps"] += hit["al"]

    def run(self):
        if self.percep_fail:                 # 카메라 추정 실패: 아무 것도 안 함 (성공 0, 지표는 초기 상태)
            return
        wrap = self.hooks.get("arm_env") or (lambda aenv, a: aenv)
        if self.cfg.simultaneous:
            lock = Lockstep(self.env, on_chunk=self._contacts)
            lock.run({a: (lambda a=a: self._arm_script(wrap(_ArmEnv(self.env, lock, a), a), a)) for a in ARMS})
        else:
            for a in ARMS:
                lock = Lockstep(self.env, on_chunk=self._contacts)
                lock.run({a: (lambda a=a: self._arm_script(wrap(_ArmEnv(self.env, lock, a), a), a))})

    def metrics(self):
        env, d = self.env, self.env.data
        per = []
        for a in ARMS:
            for hole, leg in zip(self.plan[a], self.legs_of[a]):
                th = env.threads[hole * 4 + leg]
                per.append(dict(arm=a, hole=hole, leg=leg, engaged=bool(th.engaged), seated=bool(th.seated),
                                locked=bool(th.locked), damaged=bool(th.damaged),
                                t_locked=None if th.t_locked is None else float(th.t_locked - self.t0)))
        top = d.qpos[self.top_q:self.top_q + 7]
        q_rel, dq = np.zeros(4), np.zeros(3)
        mujoco.mju_negQuat(q_rel, self.top_init[3:]); mujoco.mju_mulQuat(q_rel, top[3:], q_rel); mujoco.mju_quat2Vel(dq, q_rel, 1.0)
        n_locked = sum(p["locked"] for p in per)
        damaged = any(env.threads[k].damaged for k in range(16)) or self.col["discard_damaged"] > 0
        tl = [p["t_locked"] for p in per if p["locked"]]
        return dict(n_locked=n_locked, damaged=damaged, success=bool(n_locked == 4 and not damaged),
                    t_all_locked=float(max(tl)) if n_locked == 4 else None, sim_time_s=float(d.time - self.t0),
                    top_shift_mm=float(np.linalg.norm(top[:2] - self.top_init[:2])) * 1e3, top_rot_deg=float(np.degrees(np.linalg.norm(dq))),
                    per_leg=per, **self.col)


def run_episode(seed, cfg=None, task=None):
    task = task or T4Task(cfg)
    w0 = time.perf_counter()
    task.reset(seed)
    err = None
    try:
        task.run()
    except RuntimeError as e:
        err = repr(e)
    out = dict(seed=seed, **task.metrics(), log=task.log, wall_s=time.perf_counter() - w0)
    if task.percep is not None:
        out["percep"] = dict(fail=task.percep_fail, **task.percep_info)
    if err:
        out["error"], out["success"] = err, False
    return out
