"""손에 걸리는 힘을 관절 토크로 추정한다 (힘 센서 없음).

    준정적 평형   tau_motor + tau_friction + J^T W = 0      (W = 바깥이 손에 주는 힘 · 모멘트, 쥔 점 기준, 팔 base 좌표)
                  → W = -(J^T)^-1 (tau_motor + tau_friction)
    tau_motor     관절 구동기가 내는 토크. 실제 PiPER 에서는 관절 전류 피드백이 이 자리다 (SDK 에 정의는 있으나 정확도는 확인하지 못함)
    tau_friction  움직이는 관절은 -f sign(qdot) 로 뺀다. 멈춘 관절은 +-f 안의 어디인지 알 수 없다 → 그만큼이 이 추정의 한계
    중력          이 시뮬레이션 모델은 링크 중력이 보상되어 있다 (gravcomp). 실제 팔에서는 중력 모델을 빼야 한다
    쥔 물체의 무게는 빼지 않는다 (W 에 들어 있음)
"""
import numpy as np, piper_kin as K, piper_scene as P, sim_mujoco as SM

FRICTION = 0.3          # 관절 마찰 (N m): 공개 모델의 값. 실제 팔의 값은 모름
V_MOVING = 0.01         # 이보다 빠르면 움직이는 관절로 본다 (rad/s)


class HandForce:
    def __init__(self, rig, side, tau=0.05):
        self.r, self.side, self.tau = rig, side, tau; m = rig.m
        self.vadr = [m.joint(f"{side}_joint{i}").dofadr[0] for i in range(1, 7)]; self.W = None; self.unknown = np.zeros(6)

    def read(self, dt=0.01):
        """반환: (힘 3, 쥔 점 둘레 모멘트 3) 공통 좌표, 낮은 대역 통과. self.unknown = 멈춘 관절의 마찰 때문에 알 수 없는 폭 (같은 단위)"""
        r = self.r; q = r.joints(self.side); qd = r.d.qvel[self.vadr]; tau = r.d.actuator_force[r.uadr[self.side]].copy()
        J, _ = K.jacobian(q, P.TCP); moving = np.abs(qd) > V_MOVING; fr = np.where(moving, -FRICTION * np.sign(qd), 0.0)
        JT_inv = np.linalg.pinv(J.T, rcond=1e-3); R = P.BASE[self.side][:3, :3]; W = -JT_inv @ (tau + fr); W = np.r_[R @ W[:3], R @ W[3:]]
        self.unknown = np.abs(JT_inv) @ np.where(moving, 0.0, FRICTION); a = min(1.0, dt / self.tau)
        self.W = W if self.W is None else self.W + a * (W - self.W); return self.W.copy()
