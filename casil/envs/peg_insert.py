"""CASIL-PegInsert-Dev: 최소 자체 MuJoCo 펙 삽입 환경 (개발용).

공식 벤치마크가 아니다. 3축 직교 갠트리(슬라이드 관절 x,y,z)가 정사각 펙을 쥐고(용접) 정사각 구멍에 삽입한다.
- 정책 행동: 직교 임피던스 setpoint 증분 Δx_d (m), 정책 주기 20 Hz
- 하위 제어기: MuJoCo affine actuator 로 구현한 PD 임피던스 F = Kp (x_d - x) - Kd xdot + 중력보상(캐리지+펙 전체 무게)
- 물리 적분: dt = 1 ms, 정책 1스텝 = 50 물리 스텝
- 손목 F/T: 펙 body 상단 site 의 force/torque 센서 (부모→펙 subtree 구속력; 펙 무게·관성 포함)
- 정답 접촉력(평가 전용): 펙 geom 에 걸린 접촉력 합 (world frame, 펙이 받는 힘)

정보 접근 권한은 obs 딕셔너리 키로 분리한다. 'priv_' 접두어 키는 정책/추정기/제어기에 절대 전달하지 않는다.
"""
from __future__ import annotations

from dataclasses import dataclass, asdict
import numpy as np
import mujoco


@dataclass
class EnvConfig:
    # 기하
    peg_half: float = 0.010          # 펙 단면 반폭 (m)
    peg_half_len: float = 0.030
    clearance: float = 0.0006        # 한쪽 틈새 (m)
    hole_depth: float = 0.030
    wall_outer: float = 0.045
    # 제어
    physics_dt: float = 0.001
    substeps: int = 50               # 정책 주기 = 1/(dt*substeps) = 20 Hz
    kp: float = 800.0                # N/m
    kd: float = 60.0                 # N s/m
    act_force_limit: float = 80.0    # 액추에이터 힘 한계 (N)
    max_delta: float = 0.004         # 정책 1스텝당 setpoint 최대 증분 (m)
    max_lead: float = 0.05           # |x_d - x| 상한 (setpoint wind-up 방지용 하위 제어기 클립)
    max_steps: int = 200             # 10 s
    # 무작위화
    hole_xy_range: float = 0.03
    hole_est_noise: float = 0.0015   # 시각 추정 구멍 위치 오차 표준편차 (m), 에피소드 내 고정
    friction_range: tuple = (0.3, 0.8)
    solref_tc_range: tuple = (0.004, 0.008)   # 접촉 시간상수 (강성); MuJoCo 권장 >= 2*dt
    # 센서
    ft_noise_std: float = 0.2        # N
    ft_bias_std: float = 0.3         # N, 에피소드마다 샘플
    ft_lpf_alpha: float = 0.5        # 1차 저역통과 (정책 주기 기준)
    ft_delay_steps: int = 0          # 정책 주기 단위 지연
    motor_gain_err: float = 0.03     # 추정기용 모터 힘 이득 오차 (상대, 에피소드마다)
    motor_noise_std: float = 0.3     # N
    # 안전/성공
    force_limit: float = 30.0        # 안전 제약: 정답 접촉력 크기 한계 (N)
    success_depth_frac: float = 0.85
    # 시작 위치
    start_xy_range: float = 0.04
    start_height: float = 0.09       # 구멍 상면 위 높이 (m)


def _build_xml(cfg: EnvConfig) -> str:
    a = cfg.peg_half + cfg.clearance
    b = cfg.wall_outer
    hd = cfg.hole_depth
    w = (b - a) / 2.0
    m_car, m_peg = 1.0, 0.1
    g = 9.81
    return f"""
<mujoco model="casil_peg_insert_dev">
  <option timestep="{cfg.physics_dt}" gravity="0 0 -{g}" cone="elliptic" impratio="5" integrator="implicitfast"/>
  <visual><global offwidth="640" offheight="480"/></visual>
  <default>
    <geom condim="4" friction="0.5 0.005 0.0001" solref="0.005 1" solimp="0.95 0.99 0.001"/>
  </default>
  <asset>
    <texture name="grid" type="2d" builtin="checker" rgb1=".85 .85 .85" rgb2=".7 .7 .7" width="256" height="256"/>
    <material name="grid" texture="grid" texrepeat="8 8"/>
  </asset>
  <worldbody>
    <light pos="0 -0.3 0.6" dir="0 0.4 -1" diffuse="0.8 0.8 0.8"/>
    <light pos="0.3 0.3 0.6" dir="-0.4 -0.4 -1" diffuse="0.4 0.4 0.4"/>
    <geom name="floor" type="plane" size="0.4 0.4 0.01" material="grid"/>
    <body name="hole" pos="0 0 0">
      <geom name="wall_px" type="box" pos="{a + w} 0 {hd/2}" size="{w} {b} {hd/2}" rgba=".3 .4 .7 1"/>
      <geom name="wall_nx" type="box" pos="{-(a + w)} 0 {hd/2}" size="{w} {b} {hd/2}" rgba=".3 .4 .7 1"/>
      <geom name="wall_py" type="box" pos="0 {a + w} {hd/2}" size="{a} {w} {hd/2}" rgba=".3 .4 .7 1"/>
      <geom name="wall_ny" type="box" pos="0 {-(a + w)} {hd/2}" size="{a} {w} {hd/2}" rgba=".3 .4 .7 1"/>
      <site name="hole_bottom" pos="0 0 0" size="0.002" rgba="1 0 0 1"/>
    </body>
    <body name="carriage" pos="0 0 0">
      <joint name="jx" type="slide" axis="1 0 0" range="-0.2 0.2"/>
      <joint name="jy" type="slide" axis="0 1 0" range="-0.2 0.2"/>
      <joint name="jz" type="slide" axis="0 0 1" range="0 0.3"/>
      <geom name="carriage" type="box" size="0.025 0.025 0.01" mass="{m_car}" contype="0" conaffinity="0" rgba=".5 .5 .5 1"/>
      <body name="peg" pos="0 0 {-0.01 - cfg.peg_half_len}">
        <site name="ft_site" pos="0 0 {cfg.peg_half_len}" size="0.003"/>
        <geom name="peg" type="box" size="{cfg.peg_half} {cfg.peg_half} {cfg.peg_half_len}" mass="{m_peg}" rgba=".9 .6 .2 1"/>
        <site name="peg_tip" pos="0 0 {-cfg.peg_half_len}" size="0.002"/>
      </body>
    </body>
    <camera name="front" pos="0 -0.25 0.16" xyaxes="1 0 0 0 0.45 0.9"/>
    <camera name="side" pos="0.25 0 0.12" xyaxes="0 1 0 -0.35 0 0.94"/>
  </worldbody>
  <actuator>
    <general name="ax" joint="jx" gaintype="fixed" biastype="affine" gainprm="{cfg.kp}" biasprm="0 {-cfg.kp} {-cfg.kd}" forcelimited="true" forcerange="{-cfg.act_force_limit} {cfg.act_force_limit}" ctrlrange="-0.3 0.3"/>
    <general name="ay" joint="jy" gaintype="fixed" biastype="affine" gainprm="{cfg.kp}" biasprm="0 {-cfg.kp} {-cfg.kd}" forcelimited="true" forcerange="{-cfg.act_force_limit} {cfg.act_force_limit}" ctrlrange="-0.3 0.3"/>
    <general name="az" joint="jz" gaintype="fixed" biastype="affine" gainprm="{cfg.kp}" biasprm="{(m_car + m_peg) * g} {-cfg.kp} {-cfg.kd}" forcelimited="true" forcerange="{-cfg.act_force_limit} {cfg.act_force_limit + (m_car + m_peg) * g}" ctrlrange="-0.3 0.5"/>
  </actuator>
  <sensor>
    <force name="ft_force" site="ft_site"/>
    <torque name="ft_torque" site="ft_site"/>
  </sensor>
</mujoco>
"""


FORCE_MODES = ("none", "measured", "estimated", "oracle")


class PegInsertEnv:
    """Gym 스타일 (reset/step) 이지만 gymnasium 의존성 없음."""

    def __init__(self, cfg: EnvConfig | None = None, force_mode: str = "measured", seed: int = 0):
        assert force_mode in FORCE_MODES
        self.cfg = cfg or EnvConfig()
        self.force_mode = force_mode
        self.model = mujoco.MjModel.from_xml_string(_build_xml(self.cfg))
        self.data = mujoco.MjData(self.model)
        self.rng = np.random.default_rng(seed)
        m = self.model
        self._peg_gid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "peg")
        self._peg_bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "peg")
        self._hole_bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "hole")
        self._tip_sid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "peg_tip")
        self._wall_gids = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, n) for n in ("wall_px", "wall_nx", "wall_py", "wall_ny")]
        self.peg_mass = float(m.body_mass[self._peg_bid])
        self.total_mass = float(m.body_mass[self._peg_bid] + m.body_mass[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "carriage")])
        # 펙 끝 ↔ 캐리지 원점 오프셋 (z)
        self.tip_offset = -0.01 - 2 * self.cfg.peg_half_len
        self.ft_bias = np.zeros(3)
        self.motor_gain = 1.0
        self.renderer = None

    @property
    def hole_top_z(self):
        return self.cfg.hole_depth

    def tip_pos(self):
        return self.data.site_xpos[self._tip_sid].copy()

    # ------------------------------------------------------------------ 리셋
    def reset(self, seed: int | None = None, overrides: dict | None = None):
        if seed is not None:
            self.rng = np.random.default_rng(seed)
        c, r, m, d = self.cfg, self.rng, self.model, self.data
        ov = overrides or {}
        hole_xy = ov.get("hole_xy", r.uniform(-c.hole_xy_range, c.hole_xy_range, 2))
        self.hole_pos = np.array([hole_xy[0], hole_xy[1], 0.0])
        m.body_pos[self._hole_bid] = self.hole_pos
        est_err = ov.get("hole_est_err", r.normal(0, c.hole_est_noise, 2))
        self.hole_est = self.hole_pos + np.array([est_err[0], est_err[1], 0.0])
        self.friction = float(ov.get("friction", r.uniform(*c.friction_range)))
        self.solref_tc = float(ov.get("solref_tc", r.uniform(*c.solref_tc_range)))
        for gid in self._wall_gids + [self._peg_gid]:
            m.geom_friction[gid, 0] = self.friction
            m.geom_solref[gid, 0] = self.solref_tc
        self.ft_bias = np.asarray(ov.get("ft_bias", r.normal(0, c.ft_bias_std, 3)), dtype=np.float64)
        self.motor_gain = float(ov.get("motor_gain", 1.0 + r.uniform(-c.motor_gain_err, c.motor_gain_err)))

        mujoco.mj_resetData(m, d)
        start_xy = ov.get("start_xy", self.hole_pos[:2] + r.uniform(-c.start_xy_range, c.start_xy_range, 2))
        tip_z = self.hole_top_z + c.start_height
        q0 = np.array([start_xy[0], start_xy[1], tip_z - self.tip_offset])
        d.qpos[:3] = q0
        d.ctrl[:3] = q0
        mujoco.mj_forward(m, d)
        self.x_d = q0.copy()
        self.t = 0
        self._ft_hist = []
        self._ft_filt = None
        self._last_peak_force = 0.0
        self.ep_stats = dict(max_contact_force=0.0, viol_steps=0, viol_max_excess=0.0, contact_steps=0)
        mujoco.mj_step(m, d, nstep=c.substeps)
        self._obs_init_observer()
        return self._get_obs()

    # ------------------------------------------------------------------ 추정기: 일반화 운동량 관측기 (분석적)
    # 갠트리는 M 이 상수 대각이므로 p = M qdot.  실행 시 사용 정보: 관절 속도(엔코더), 모터 힘(이득 오차·노이즈 포함), 모델 질량.
    # r 은 접촉 + 미모델 외력의 관절공간 추정치 (1차 지연, 대역폭 K). 갠트리 자코비안이 단위행렬이라 직교 외력과 동일.
    # 관측기는 물리 주기(1 kHz)로 갱신된다 — 실제 로봇의 1 kHz 토크/전류 루프에 해당하는 정보 가정.
    def _obs_init_observer(self):
        self._obs_K = 50.0
        self._obs_r = np.zeros(3)
        self._obs_int = np.zeros(3)
        self._obs_p0 = self.total_mass * self.data.qvel[:3].copy()

    def _motor_force_measured(self):
        tau = self.data.actuator_force[:3].copy()
        return self.motor_gain * tau + self.rng.normal(0, self.cfg.motor_noise_std, 3)

    # ------------------------------------------------------------------ 스텝
    def step(self, action):
        c, m, d = self.cfg, self.model, self.data
        a = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
        x = d.qpos[:3].copy()
        self.x_d = self.x_d + a * c.max_delta
        lead = np.clip(self.x_d - x, -c.max_lead, c.max_lead)
        self.x_d = x + lead
        d.ctrl[:3] = self.x_d
        dt = c.physics_dt
        g_vec = np.array([0.0, 0.0, -self.total_mass * 9.81])
        peak_f = 0.0
        for _ in range(c.substeps):
            tau_meas = self._motor_force_measured()
            # 운동량 관측기 이산 업데이트: r = K (p - p0 - ∫(τ + g + r) dt)
            self._obs_int += (tau_meas + g_vec + self._obs_r) * dt
            p = self.total_mass * d.qvel[:3]
            self._obs_r = self._obs_K * (p - self._obs_p0 - self._obs_int)
            mujoco.mj_step(m, d)
            f = np.linalg.norm(self._contact_force_world())
            peak_f = max(peak_f, f)
        self.t += 1
        self._last_peak_force = peak_f
        self.ep_stats["max_contact_force"] = max(self.ep_stats["max_contact_force"], peak_f)
        if peak_f > 0.05:
            self.ep_stats["contact_steps"] += 1
        if peak_f > c.force_limit:
            self.ep_stats["viol_steps"] += 1
            self.ep_stats["viol_max_excess"] = max(self.ep_stats["viol_max_excess"], peak_f - c.force_limit)
        obs = self._get_obs()
        info = self._info()
        reward = self._reward(info)
        terminated = bool(info["success"])
        truncated = self.t >= c.max_steps
        return obs, reward, terminated, truncated, info

    # ------------------------------------------------------------------ 접촉력 (정답, 평가 전용)
    def _contact_force_world(self):
        m, d = self.model, self.data
        f_tot = np.zeros(3)
        buf = np.zeros(6)
        for i in range(d.ncon):
            con = d.contact[i]
            if con.geom1 != self._peg_gid and con.geom2 != self._peg_gid:
                continue
            mujoco.mj_contactForce(m, d, i, buf)
            fw = con.frame.reshape(3, 3).T @ buf[:3]   # 접촉 frame → world
            sign = -1.0 if con.geom1 == self._peg_gid else 1.0   # check_env 에서 부호 검증 (누르면 +z)
            f_tot += sign * fw
        return f_tot

    # ------------------------------------------------------------------ 센서
    def _raw_ft(self):
        return self.data.sensordata[0:3].copy()   # site frame (world 와 정렬, 회전 없음)

    def _measured_ft(self):
        c = self.cfg
        f = self._raw_ft()
        # 자유공간 정지 시 원 센서 z = +m_peg g (check_env 검증). 무게 제거 후 접촉력 부호 규약(펙이 받는 힘)으로 변환.
        # 펙 관성 성분(m_peg a)은 보정하지 않는다 — 가속 구간 오차로 남음.
        f_comp = -(f - np.array([0.0, 0.0, self.peg_mass * 9.81]))
        f_meas = f_comp + self.ft_bias + self.rng.normal(0, c.ft_noise_std, 3)
        self._ft_hist.append(f_meas)
        idx = max(0, len(self._ft_hist) - 1 - c.ft_delay_steps)
        f_del = self._ft_hist[idx]
        if self._ft_filt is None:
            self._ft_filt = f_del.copy()
        else:
            self._ft_filt = c.ft_lpf_alpha * f_del + (1 - c.ft_lpf_alpha) * self._ft_filt
        return self._ft_filt.copy()

    def _estimated_ft(self):
        return self._obs_r.copy()

    def _get_obs(self):
        d = self.data
        x = d.qpos[:3].copy()
        tip = self.tip_pos()
        obs = {
            "tip_rel_hole_est": tip - (self.hole_est + np.array([0, 0, self.hole_top_z])),
            "tip_vel": d.qvel[:3].copy(),
            "setpoint_lead": self.x_d - x,
            "t_frac": np.array([self.t / self.cfg.max_steps]),
        }
        f_meas = self._measured_ft()   # 항상 계산(필터 상태 유지), 노출은 force_mode 로 제한
        if self.force_mode == "measured":
            obs["force"] = f_meas
        elif self.force_mode == "estimated":
            obs["force"] = self._estimated_ft()
        elif self.force_mode == "oracle":
            obs["force"] = self._contact_force_world()
        # 특권 정보 (평가·로깅 전용)
        obs["priv_contact_force"] = self._contact_force_world()
        obs["priv_tip_rel_hole"] = tip - (self.hole_pos + np.array([0, 0, self.hole_top_z]))
        obs["priv_ft_measured"] = f_meas
        obs["priv_ft_estimated"] = self._estimated_ft()
        return obs

    def _info(self):
        c = self.cfg
        tip = self.tip_pos()
        rel = tip - self.hole_pos
        depth = self.hole_top_z - tip[2]
        inside = float(np.max(np.abs(rel[:2]))) < (c.peg_half + c.clearance) and depth > 0
        success = inside and depth >= c.success_depth_frac * c.hole_depth
        return dict(
            success=bool(success),
            depth=float(depth),
            xy_err=float(np.linalg.norm(rel[:2])),
            inside=bool(inside),
            peak_force=float(self._last_peak_force),
            force_violation=bool(self._last_peak_force > c.force_limit),
            t=self.t,
        )

    def _reward(self, info):
        # 희소 성공 보상 (IQL 용). 진행도 shaping 은 별도 키로 저장해 실험 조건으로 구분.
        return 1.0 if info["success"] else 0.0

    # ------------------------------------------------------------------ 렌더링
    def render(self, camera="front", width=640, height=480):
        if self.renderer is None:
            self.renderer = mujoco.Renderer(self.model, height=height, width=width)
        self.renderer.update_scene(self.data, camera=camera)
        return self.renderer.render()

    def close(self):
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None

    def config_dict(self):
        return asdict(self.cfg)


POLICY_OBS_KEYS = ("tip_rel_hole_est", "tip_vel", "setpoint_lead", "t_frac")


def policy_obs_vector(obs: dict, use_force: bool) -> np.ndarray:
    parts = [obs[k] for k in POLICY_OBS_KEYS]
    if use_force:
        parts.append(obs["force"])
    return np.concatenate(parts).astype(np.float32)
