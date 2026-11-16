"""BimanualUtterEnv 실행 기록기: env.step 을 감싸 일정 물리 스텝마다 관측·실행 행동·이미지·충돌 여부를 기록.

- 시간 정렬 (2026-10-28 개정, schema 1.1): 기록 k 의 관측 = 제어 구간 시작 직전 상태, 행동 = 그 구간 [t_k, t_k+dt) 동안 적용된 명령.
  (v1 은 구간 끝 상태와 직전 구간 명령을 같은 행에 기록 → 행동이 관측보다 한 칸 늦음. bimanual_v1.h5 는 그대로 둠)
- 행동 = 정책 수준 명령 (env.q_ref: 관절 목표, ctrl[grip]: 그리퍼 목표) + 실제 서보 명령 ctrl(= q_ref + 적분 보정) + 적분 사용 여부.
- object_pose = 시뮬레이터 상태(특권)의 조작 대상 다리 자세 — attrs.object_pose_source 로 표시.
- collision_free = 팔 링크(손가락 제외)가 무엇과든 접촉하지 않고, 두 팔끼리 접촉하지 않음. 손가락(link7/8)과 물체 접촉은 의도된 접촉으로 허용.
- extra_obs: 과제가 정책에 주는 추가 관측(예: 추정 구멍 위치)을 돌려주는 함수 — observations/<키> 로 저장.
"""
from __future__ import annotations
import numpy as np
import mujoco
from casil.envs.bimanual_utter import ARMS as ENV_ARMS

SIDE = {"left": "L", "right": "R"}


class EnvRecorder:
    def __init__(self, env, every_steps=20, img_hw=(96, 128), object_body=None, camera=None, extra_obs=None, label_fn=None):
        self.env, self.every = env, every_steps
        m = env.model
        self.rend = mujoco.Renderer(m, img_hw[0], img_hw[1]) if img_hw else None
        self.cam = camera
        if camera is None:      # 조이기 명당(0.18, 0) 위 작업 영역을 정면 위에서 (72×96·거리 1.4 m 에서는 다리가 거의 안 보였음)
            self.cam = mujoco.MjvCamera(); self.cam.lookat[:] = [0.20, 0.0, 0.22]
            self.cam.distance, self.cam.azimuth, self.cam.elevation = 0.95, 180, -40
        self.obj = None if object_body is None else m.body(object_body).id
        self.extra_obs = extra_obs
        self.label_fn, self.lab = label_fn, {}            # 학습용 라벨 (예: 전문가 단계) — 관측 아님, labels/<키> 로 저장
        self.j7 = {s: m.jnt_qposadr[m.joint(f"{a}/joint7").id] for s, a in SIDE.items()}
        self.arm_link = {}
        for b in range(m.nbody):
            n = m.body(b).name
            if "/" in n:
                arm, link = n.split("/", 1)
                self.arm_link[b] = (arm, link)
        self.buf = {k: [] for k in ("t", "q_l", "q_r", "g_l", "g_r", "ee_l", "ee_r", "tau_l", "tau_r", "obj", "a_l", "a_r", "c_l", "c_r",
                                    "i_l", "i_r", "ga_l", "ga_r", "img", "coll")}
        self.extra = {}
        self._count = 0
        self._orig = env.step
        env.step = self._step

    def detach(self):
        self.env.step = self._orig
        if self.rend is not None:
            self.rend.close()

    def _collision(self):
        m, d = self.env.model, self.env.data
        for i in range(d.ncon):
            c = d.contact[i]
            b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            a1, a2 = self.arm_link.get(b1), self.arm_link.get(b2)
            if a1 is None and a2 is None:
                continue
            if a1 and a2:
                if a1[0] != a2[0]:
                    return True                                     # 두 팔끼리
                if {a1[1], a2[1]} == {"link7", "link8"}:
                    continue                                        # 같은 그리퍼 두 패드
                return True                                         # 자기 충돌
            arm = a1 or a2
            if arm[1] in ("link7", "link8"):
                continue                                            # 손가락-물체/환경: 의도된 접촉 허용
            return True                                             # 팔 링크-환경/물체
        return False

    def _record_obs(self):
        env = self.env; d = env.data; b = self.buf
        b["t"].append(float(d.time))
        for s, a in SIDE.items():
            k = s[0]
            b[f"q_{k}"].append(d.qpos[env.qadr[a]].copy())
            b[f"g_{k}"].append(float(d.qpos[self.j7[s]]))
            p, R = env.tcp_pose(a)
            q = np.zeros(4); mujoco.mju_mat2Quat(q, R.reshape(9))
            b[f"ee_{k}"].append(np.r_[p, q])
            b[f"tau_{k}"].append(env.wrist_torque_est(a))
        if self.obj is not None:
            b["obj"].append(np.r_[d.xpos[self.obj], d.xquat[self.obj]])
        else:
            b["obj"].append(np.full(7, np.nan))
        if self.extra_obs is not None:
            for k, v in self.extra_obs().items():
                self.extra.setdefault(k, []).append(np.asarray(v, float).copy())
        if self.label_fn is not None:
            for k, v in self.label_fn().items():
                self.lab.setdefault(k, []).append(v)
        if self.rend is not None:
            self.rend.update_scene(d, camera=self.cam)
            b["img"].append(self.rend.render().copy())
        b["coll"].append(not self._collision())

    def _record_act(self):
        """첫 물리 스텝 직후: ctrl 은 그 스텝 시작에 q_ref + 적분으로 정해져 구간 내내 쓰인 명령."""
        env = self.env; d = env.data; b = self.buf
        for s, a in SIDE.items():
            k = s[0]
            qref = env.q_ref[a] if env.q_ref[a] is not None else d.ctrl[env.act[a]]
            b[f"a_{k}"].append(np.array(qref, float).copy())
            b[f"c_{k}"].append(d.ctrl[env.act[a]].copy())
            b[f"i_{k}"].append(bool(env.integrate[a]))
            b[f"ga_{k}"].append(float(d.ctrl[env.grip[a]]))

    def _step(self, n=1):
        for _ in range(n):
            rec = self._count % self.every == 0
            if rec:
                self._record_obs()
            self._orig(1)
            if rec:
                self._record_act()
            self._count += 1

    def labels(self):
        return {k: np.asarray(v) for k, v in self.lab.items()} or None

    def episode(self):
        b = self.buf
        A = lambda k: np.asarray(b[k])
        obs = dict(left_joint_position=A("q_l"), right_joint_position=A("q_r"), left_gripper_position=A("g_l"),
                   right_gripper_position=A("g_r"), left_ee_pose=A("ee_l"), right_ee_pose=A("ee_r"), object_pose=A("obj"),
                   left_wrist_torque=A("tau_l"), right_wrist_torque=A("tau_r"))
        obs.update({k: np.asarray(v) for k, v in self.extra.items()})
        act = dict(left_arm_action=A("a_l"), right_arm_action=A("a_r"), left_gripper_action=A("ga_l"), right_gripper_action=A("ga_r"),
                   left_arm_ctrl=A("c_l"), right_arm_ctrl=A("c_r"), left_servo_integrate=A("i_l"), right_servo_integrate=A("i_r"))
        imgs = {"front": A("img")} if b["img"] else None
        return A("t") - (b["t"][0] if b["t"] else 0.0), obs, act, A("coll").astype(bool), imgs
