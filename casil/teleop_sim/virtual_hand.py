"""가상 카메라 앞의 손 모형 — RealSense 없이 손 추적 경로를 MuJoCo 안에서 시험하기 위한 '사람 쪽' 장면 (2026-11-14, 사용자 결정 'MuJoCo 안에 가상 카메라').

로봇 장면 (scene.DualPiperSim) 과는 별개의 작은 모델: 고정 카메라 1 대 + 손 모형 1 개 (+ 아래팔, 배경 벽·바닥). 물리는 돌리지 않고 자세를 직접 넣어 그린다.
손 모형은 사람 손 스캔이 아니라 **캡슐·상자로 만든 근사** (손가락 3 마디 × 4 + 엄지 3 마디, 살색) — MediaPipe 가 이것을 손으로 알아보는지는 시험해 봐야 아는 것이고,
알아본다 해도 실제 손 영상 (피부 결·조명·흐림·배경) 에서의 인식률·정확도를 뜻하지 않는다.

좌표계 (사람 쪽 세계 = 원본 human_tracker 의 body frame): X = 사람 정면 (카메라 쪽), Y = 사람 왼쪽, Z = 위. 카메라는 +X 쪽에서 −X 를 봄 (수평, 기울기 0).
손 좌표계: x = 손가락 방향 (손목 → 가운뎃손가락 뿌리), y = 엄지 쪽, z = 손등 바깥 (오른손). 원본의 R_hand 셋째 열 (손바닥 바깥 법선) = −z.
랜드마크 21 개 번호는 MediaPipe Hands 와 같음 (0 손목, 1–4 엄지, 5–8 검지, 9–12 중지, 13–16 약지, 17–20 새끼).

카메라 (D435 컬러 640×480 을 흉내 낸 값 — 실제 장치의 값이 아님): fx = fy = 615 px, 주점 (320, 240). 깊이 = 렌더러의 광축 방향 거리 (m).
깊이 오차 모형 (선택, 가정): 거리 제곱에 비례하는 픽셀별 독립 잡음 (depth_noise_at_1m) + 프레임 전체가 같이 움직이는 성분 (depth_common_at_1m), 눈금 1 mm.
    원본 human_tracker 의 주석 (정적 물체 2 m 실측 7.0 mm) 을 거리 제곱으로 줄이면 1 m 에서 ≈ 1.75 mm. 가장자리 구멍·반사·움직임 흐림은 넣지 않음.
"""
from __future__ import annotations

import mujoco
import numpy as np

W, H, FX = 640, 480, 615.0
FOVY = float(np.degrees(2 * np.arctan(H / 2 / FX)))
SKIN = [0.80, 0.60, 0.49, 1.0]
# 손 좌표계의 뿌리 위치 (m) 와 마디 길이 — 어른 손의 대략적인 비율 (손목 → 중지 끝 ≈ 0.19 m). 실측 아님
MCP = {"index": (0.094, 0.026, 0.0), "middle": (0.098, 0.003, 0.0), "ring": (0.092, -0.019, 0.0), "pinky": (0.082, -0.039, 0.0)}
PHAL = {"index": (0.044, 0.026, 0.021), "middle": (0.049, 0.030, 0.022), "ring": (0.045, 0.028, 0.021), "pinky": (0.035, 0.021, 0.019)}
RAD = {"index": 0.0095, "middle": 0.010, "ring": 0.0095, "pinky": 0.0085, "thumb": 0.0115}
THUMB = dict(cmc=(0.022, 0.030, -0.004), yaw_deg=38.0, lens=(0.042, 0.034, 0.028))
LM_ORDER = ["wrist", "thumb1", "thumb2", "thumb3", "thumb4"] + [f"{f}{k}" for f in ("index", "middle", "ring", "pinky") for k in (1, 2, 3, 4)]


def build_model(cam_dist=0.75, cam_h=1.10, light=1.0, forearm=True):
    s = mujoco.MjSpec()
    s.visual.global_.offwidth, s.visual.global_.offheight = W, H
    s.visual.headlight.ambient = [0.35 * light] * 3
    s.visual.headlight.diffuse = [0.55 * light] * 3
    s.visual.map.znear = 0.02
    wb = s.worldbody
    wb.add_light(pos=[cam_dist, 0.3, cam_h + 0.8], dir=[-0.6, -0.2, -0.75], diffuse=[0.6 * light] * 3)
    wb.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[3, 3, 0.01], rgba=[0.45, 0.42, 0.40, 1])
    wb.add_geom(name="wall", type=mujoco.mjtGeom.mjGEOM_BOX, pos=[-1.6, 0, 1.2], size=[0.02, 2.5, 1.3], rgba=[0.78, 0.80, 0.82, 1])
    wb.add_camera(name="rs", pos=[cam_dist, 0.0, cam_h], xyaxes=[0, 1, 0, 0, 0, 1], fovy=FOVY)
    hand = wb.add_body(name="hand", pos=[0, 0, cam_h])
    hand.add_freejoint(name="hand_free")
    s.add_material(name="skin", rgba=SKIN, specular=0.04, shininess=0.05)      # 번들거림 없이 (기본 재질은 정면 조명에서 하얗게 날아감)
    g = dict(material="skin", contype=0, conaffinity=0)
    # 손바닥: 납작한 타원체 + 손허리뼈 자리의 캡슐 4 개 + 엄지 두덩 — 상자 한 장으로 하면 MediaPipe 가 거의 못 알아봄 (첫 시험 20 / 60)
    hand.add_geom(type=mujoco.mjtGeom.mjGEOM_ELLIPSOID, pos=[0.050, -0.006, 0.0], size=[0.050, 0.043, 0.0125], **g)
    for f in ("index", "middle", "ring", "pinky"):
        m = MCP[f]
        hand.add_geom(type=mujoco.mjtGeom.mjGEOM_CAPSULE, fromto=[0.012, 0.45 * m[1], 0, m[0], m[1], 0], size=[0.0115, 0, 0], **g)
    hand.add_geom(type=mujoco.mjtGeom.mjGEOM_ELLIPSOID, pos=[0.036, 0.026, -0.006], size=[0.026, 0.017, 0.013], **g)           # 엄지 두덩
    hand.add_geom(type=mujoco.mjtGeom.mjGEOM_CAPSULE, fromto=[0.004, 0.020, 0, 0.004, -0.024, 0], size=[0.0135, 0, 0], **g)   # 손목 쪽
    if forearm:
        hand.add_geom(type=mujoco.mjtGeom.mjGEOM_CAPSULE, fromto=[-0.02, -0.002, 0, -0.24, -0.002, 0.0], size=[0.027, 0, 0], **g)
    hand.add_site(name="wrist", pos=[0, 0, 0], size=[0.002, 0, 0])
    for f in ("index", "middle", "ring", "pinky"):
        parent, pos = hand, MCP[f]
        for k, L in enumerate(PHAL[f], start=1):
            b = parent.add_body(name=f"{f}_b{k}", pos=list(pos))
            b.add_joint(name=f"{f}_j{k}", type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 1, 0], range=[-0.2, 1.8])
            b.add_geom(type=mujoco.mjtGeom.mjGEOM_CAPSULE, fromto=[0, 0, 0, L, 0, 0], size=[RAD[f] * (1.0 - 0.07 * (k - 1)), 0, 0], **g)
            b.add_site(name=f"{f}{k}", pos=[0, 0, 0], size=[0.002, 0, 0])
            parent, pos = b, (L, 0.0, 0.0)
        parent.add_site(name=f"{f}4", pos=[PHAL[f][2], 0, 0], size=[0.002, 0, 0])
    # 엄지: 손바닥 옆으로 벌어진 방향 (yaw) 의 사슬. 접는 축은 손바닥 법선에 가까운 쪽 (검지 쪽으로 오므림)
    yaw = np.deg2rad(THUMB["yaw_deg"])
    q = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
    parent, pos, quat = hand, THUMB["cmc"], q
    for k, L in enumerate(THUMB["lens"], start=1):
        b = parent.add_body(name=f"thumb_b{k}", pos=list(pos), quat=quat)
        b.add_joint(name=f"thumb_j{k}", type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 0.5, 0.866] if k == 1 else [0, 0.35, 0.94], range=[-0.6, 1.4])
        b.add_geom(type=mujoco.mjtGeom.mjGEOM_CAPSULE, fromto=[0, 0, 0, L, 0, 0], size=[RAD["thumb"] * (1.0 - 0.08 * (k - 1)), 0, 0], **g)
        b.add_site(name=f"thumb{k}", pos=[0, 0, 0], size=[0.002, 0, 0])
        parent, pos, quat = b, (L, 0.0, 0.0), [1, 0, 0, 0]
    parent.add_site(name="thumb4", pos=[THUMB["lens"][2], 0, 0], size=[0.002, 0, 0])
    return s.compile()


class VirtualHandCam:
    """손 자세를 넣으면 컬러 (BGR uint8)·깊이 (m) 한 장과 참값 (랜드마크 3D — 카메라 좌표·body 좌표) 을 돌려줌."""

    def __init__(self, cam_dist=0.75, cam_h=1.10, light=1.0, depth_noise_at_1m=0.0, seed=0, forearm=True, depth_common_at_1m=0.0):
        self.model = build_model(cam_dist, cam_h, light, forearm)
        self.data = mujoco.MjData(self.model)
        self.rgb = mujoco.Renderer(self.model, H, W)
        self.dep = mujoco.Renderer(self.model, H, W)
        self.dep.enable_depth_rendering()
        self.cam_pos = np.array([cam_dist, 0.0, cam_h])
        # body → 카메라 (OpenCV 축: x 오른쪽, y 아래, z 앞). 카메라 x = body Y, 아래 = −Z, 앞 = −X
        self.R_cv = np.array([[0.0, 1.0, 0.0], [0.0, 0.0, -1.0], [-1.0, 0.0, 0.0]])
        self.sid = [self.model.site(n).id for n in LM_ORDER]
        self.jadr = {self.model.joint(i).name: self.model.jnt_qposadr[i] for i in range(self.model.njnt)}
        self.noise, self.rng = float(depth_noise_at_1m), np.random.default_rng(seed + 8_000_000)
        self.common = float(depth_common_at_1m)           # 프레임마다 화면 전체가 같이 움직이는 깊이 오차 (픽셀 평균으로 안 줄어드는 성분)
        self.intr = dict(fx=FX, fy=FX, ppx=W / 2, ppy=H / 2, width=W, height=H)

    def set_pose(self, wrist_pos, R_hand, curl=0.0, thumb=0.0):
        """wrist_pos: 손목 위치 (body 좌표, m). R_hand: 손 좌표계 (열 = 손가락 방향, 엄지 쪽, 손등 바깥). curl·thumb: 0 (편 손) – 1 (쥠)."""
        d, m = self.data, self.model
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, np.asarray(R_hand, float).reshape(9))
        a = self.jadr["hand_free"]
        d.qpos[a:a + 3], d.qpos[a + 3:a + 7] = wrist_pos, q
        for f in ("index", "middle", "ring", "pinky"):
            for k, w in zip((1, 2, 3), (1.25, 1.45, 0.9)):
                d.qpos[self.jadr[f"{f}_j{k}"]] = curl * w
        for k, w in zip((1, 2, 3), (0.9, 0.5, 0.5)):
            d.qpos[self.jadr[f"thumb_j{k}"]] = thumb * w
        mujoco.mj_forward(m, d)

    def landmarks_body(self):
        return self.data.site_xpos[self.sid].copy()

    def to_cam(self, p_body):
        return (np.asarray(p_body, float) - self.cam_pos) @ self.R_cv.T

    def project(self, p_cam):
        p = np.atleast_2d(p_cam)
        return np.column_stack([FX * p[:, 0] / p[:, 2] + W / 2, FX * p[:, 1] / p[:, 2] + H / 2])

    def render(self):
        self.rgb.update_scene(self.data, camera="rs")
        self.dep.update_scene(self.data, camera="rs")
        color = self.rgb.render()[:, :, ::-1].copy()                 # RGB → BGR (RealSense bgr8 형식)
        depth = self.dep.render().astype(np.float32).copy()
        if self.noise > 0:
            depth = depth + self.noise * depth ** 2 * self.rng.standard_normal(depth.shape).astype(np.float32)
        if self.common > 0:
            depth = depth + np.float32(self.common * self.rng.standard_normal()) * depth ** 2
        depth = np.round(depth * 1000.0) / 1000.0                    # z16 · 눈금 1 mm
        return color, depth
