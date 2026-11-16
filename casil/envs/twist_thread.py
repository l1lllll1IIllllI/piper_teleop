"""트위스트온 다리(나사) 접촉 모델 — MuJoCo 에 나선 관절·나사산 접촉이 없어 외력(xfrc_applied)으로 근사.

구성
- 구멍 정렬·걸림: 실제 충돌 기하 (plate_with_holes_geoms 로 상판을 구멍 뺀 박스들로 만든다). 스터드는 원통 충돌체.
- 나사 맞물림: 스터드 끝이 구멍 축 방향으로 start_depth 이상 들어가면 '맞물림'. 이후
      d_thread(φ) = d_eng + p (φ − φ_eng) / 2π      (d: 축 방향 깊이, φ: 구멍 축에 대한 다리의 상대 회전, 오른나사)
  포텐셜 V = ½ k_ax (d − d_thread(φ))² 에서
      다리에 작용하는 축력  F = −(k_ax δ + c_ax δ̇) A          (δ = d − d_thread)
      다리에 작용하는 토크  τ = +(k_ax δ + c_ax δ̇) p/2π · A
  상판(자유 물체일 때)에는 크기가 같고 방향이 반대인 힘·토크. 회전 없이 밀면 δ>0 이 되어 더 들어가지 못한다.
- 나사 마찰: τ_f = −(τ0 + μ_t r_t |F_ax|) tanh(ω/ω_s) A   (맞물림 중, 상대 각속도 ω)
- 완전 체결: d_thread 가 seat_depth 에 도달하면 깊이 고정 + 회전 정지 스프링 τ = −k_seat (φ − φ_seat) − c_seat ω
- 손상: |나사 토크| > tau_damage 또는 |축력| > f_damage → damaged=True (챌린지: 부품 손상 = 실행 종료)

매개변수 기본값은 **실물 측정 전 임시값** (UTTER 다리 피치·회전 수·조임 토크 미확인).
보장하지 않는 것: 나사산 교차 체결(cross-threading)의 기하, 나사산 탄성 변형, 다리 섬유/플라스틱 마모.
"""
from dataclasses import dataclass, asdict
import numpy as np
import mujoco


@dataclass
class ThreadSpec:
    pitch: float = 0.006            # m/회전 ⚠️ 임시
    start_depth: float = 0.002      # 회전 없이 들어가는 깊이 (첫 나사산까지)
    seat_depth: float = 0.018       # 완전 체결 깊이 (= 상판 두께 = 스터드 길이) ⚠️ 임시
    k_ax: float = 2.0e4             # N/m
    c_ax: float = 100.0
    tau0: float = 0.01              # N·m, 무부하 나사 마찰
    mu_t: float = 0.15              # 나사 마찰계수 (축력 비례)
    r_t: float = 0.008              # m, 유효 나사 반경
    omega_s: float = 0.5            # rad/s, 마찰 평활화 (정지마찰 없음 — 한계: 체결 후 손을 떼면 체결 반발로 일부 풀림, 아래 참조)
    k_seat: float = 5.0             # N·m/rad
    c_seat: float = 0.03
    tau_tight: float = 0.4          # N·m, '손으로 조임' 판정 토크 ⚠️ 임시 (그리퍼 마찰로 전달 가능한 토크 ≈ 0.4–0.6 N·m 이하로 맞춤)
    tau_damage: float = 4.0         # N·m ⚠️ 임시
    f_damage: float = 150.0         # N ⚠️ 임시
    # 맞물린 나사산이 다리를 구멍 축에 동축으로 붙잡는 효과 (맞물림 깊이에 비례): 정사각 충돌 구멍만으로는 대각선 틈이 커서
    # 7 mm 물린 다리가 손가락에 살짝 밀려 13° 기울었음 (2026-10-28 T1 추적) → 횡·기울기 강성 추가
    k_lat: float = 2.0e3            # N/m (완전 체결 기준). 2e4 였을 때 손을 뗀 다리가 스터드 끝(질량중심에서 0.2 m)의 강한 횡 스프링 때문에
                                    # 1 ms 양적분 안정 한계를 넘어 진동·튐 (2026-10-28 T1 seed 3) → 10 배 낮춤 (횡 구속은 구멍 벽 충돌이 담당)
    c_lat: float = 5.0
    k_tilt: float = 20.0            # N·m/rad (완전 체결 기준)
    c_tilt: float = 0.05
    capture_lat: float = 0.002      # m, 맞물림 허용 횡 오프셋 (스터드 끝 ↔ 구멍 축) — 여러 다리·구멍이 있는 장면에서 오판 방지
    capture_angle_deg: float = 15.0 # 맞물림 허용 축 기울기
    capture_max_depth: float = 0.01 # 이 깊이보다 깊은 위치에서 처음 발견되면(구멍 밖 다른 곳) 맞물리지 않음


def _rot(data, bid):
    return data.xmat[bid].reshape(3, 3)


class ThreadJoint:
    """상판 구멍 하나 ↔ 다리 하나. 매 물리 스텝 apply() 호출 (data.xfrc_applied 에 '더한다' — 호출 측이 스텝마다 0 으로 초기화)."""

    def __init__(self, model, data, top_body, leg_body, hole_pos, hole_axis, hole_ref,
                 stud_tip, stud_axis, stud_ref, spec: ThreadSpec | None = None, lock_eq: str | None = None):
        """lock_eq: (선택) 상판-다리 weld equality 이름 (비활성으로 정의). 조임 판정 시 활성화해 체결 상태를 암시적 구속으로 유지
        — 점성형 나사 마찰만으로는 손을 떼면 체결 반발로 풀리는 한계 보완. 잠금 중 다리에 걸리는 축 토크는 weld 구속력에서 계산:
        조이는 방향 > tau_damage → 손상, 푸는 방향 > tau_tight(풀림 토크 ≈ 조임 토크 근사) → 잠금 해제. (모델은 jacobian dense 필요)"""
        self.m, self.d = model, data
        self.top = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, top_body)
        self.leg = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, leg_body)
        assert self.top >= 0 and self.leg >= 0
        self.eq = None if lock_eq is None else mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_EQUALITY, lock_eq)
        if lock_eq is not None:
            assert self.eq >= 0, lock_eq
        jid = model.body_jntadr[self.leg]
        self.leg_dof = model.jnt_dofadr[jid]
        self.hp, self.ha, self.hr = (np.asarray(v, float) for v in (hole_pos, hole_axis, hole_ref))   # 상판 좌표계
        self.st, self.sa, self.sr = (np.asarray(v, float) for v in (stud_tip, stud_axis, stud_ref))   # 다리 좌표계
        self.spec = spec or ThreadSpec()
        self.reset()

    def reset(self):
        self.engaged, self.seated, self.damaged, self.tight = False, False, False, False
        self.phi = None            # 언랩된 상대 회전
        self.phi_eng = self.d_eng = self.phi_seat = None
        self._prev_delta = self._prev_phi = None
        self.last = {}
        self.peak_tau = self.peak_force = 0.0
        self.locked = False
        self.lock_count = 0
        self.t_engaged = self.t_locked = None
        if self.eq is not None:
            self.d.eq_active[self.eq] = 0

    def _lock(self):
        m, d = self.m, self.d
        p1, p2 = d.xpos[self.top], d.xpos[self.leg]
        R1 = _rot(d, self.top)
        q1i, qrel = np.zeros(4), np.zeros(4)
        mujoco.mju_negQuat(q1i, d.xquat[self.top])
        mujoco.mju_mulQuat(qrel, q1i, d.xquat[self.leg])
        m.eq_data[self.eq, 0:3] = 0.0                    # anchor (body2 원점)
        m.eq_data[self.eq, 3:6] = R1.T @ (p2 - p1)       # relpose: body1 좌표계에서 본 body2 위치
        m.eq_data[self.eq, 6:10] = qrel                  #          자세
        m.eq_data[self.eq, 10] = 1.0                     # torquescale
        d.eq_active[self.eq] = 1
        self.locked = True
        self.lock_count += 1
        if self.t_locked is None:
            self.t_locked = float(d.time)

    def force_engage(self):
        """현재 자세에서 나사가 이미 맞물린 상태로 시작 (T1b: '물린 상태에서 조이기' 초기화용)."""
        P, A, S, U, ang = self._geometry()
        self.phi = self._prev_phi = ang
        self.engaged, self.phi_eng, self.d_eng = True, ang, float((S - P) @ A)
        self.t_engaged = float(self.d.time)

    def _lock_wrench(self, A):
        """weld 가 다리에 가하는 (축 토크, 축 방향 힘). 직전 스텝의 구속력 사용."""
        m, d = self.m, self.d
        rows = np.where((d.efc_type == mujoco.mjtConstraint.mjCNSTR_EQUALITY) & (d.efc_id == self.eq))[0]
        if len(rows) == 0:
            return 0.0, 0.0
        J = d.efc_J.reshape(-1, m.nv)[rows] if d.efc_J.size >= d.nefc * m.nv else None
        if J is None:
            raise RuntimeError("weld 잠금 토크 계산에는 dense jacobian 필요 (option.jacobian = dense)")
        qf = J.T @ d.efc_force[rows]
        a = self.leg_dof
        tau_world = _rot(d, self.leg) @ qf[a + 3:a + 6]   # 자유관절 회전 dof = 국소 좌표 토크
        return float(tau_world @ A), float(qf[a:a + 3] @ A)

    def _geometry(self):
        d, top, leg = self.d, self.top, self.leg
        Rt, Rl = _rot(d, top), _rot(d, leg)
        P = d.xpos[top] + Rt @ self.hp
        A = Rt @ self.ha
        S = d.xpos[leg] + Rl @ self.st
        U = Rl @ self.sa
        W = Rt @ self.hr; W = W - (W @ A) * A
        V = Rl @ self.sr; V = V - (V @ A) * A
        ang = np.arctan2(np.cross(W, V) @ A, W @ V)
        return P, A, S, U, ang

    def apply(self, dt):
        s = self.spec
        P, A, S, U, ang = self._geometry()
        depth = float((S - P) @ A)
        lat = float(np.linalg.norm((S - P) - depth * A))
        # 회전 언랩
        if self.phi is None:
            self.phi = ang
        else:
            dphi = (ang - (self.phi % (2 * np.pi)) + np.pi) % (2 * np.pi) - np.pi
            self.phi += dphi
        omega = 0.0 if self._prev_phi is None else (self.phi - self._prev_phi) / dt
        self._prev_phi = self.phi
        if self.locked:
            tau_A, f_A = self._lock_wrench(A)       # 조이는 손 토크는 weld 가 −A 방향으로 받음 (tau_A < 0)
            self.peak_tau = max(self.peak_tau, abs(tau_A))
            self.peak_force = max(self.peak_force, abs(f_A))
            if -tau_A > s.tau_damage or abs(f_A) > s.f_damage:
                self.damaged = True
            if tau_A > s.tau_tight:                 # 푸는 토크가 조임 토크 이상 → 잠금 해제, 현재 위치를 새 기준으로
                self.d.eq_active[self.eq] = 0
                self.locked = False
                self.phi_eng, self.d_eng = self.phi, min(depth, s.seat_depth)
                self.phi_seat, self._prev_delta = None, None
            self.last = dict(depth=depth, lateral=lat, axis_angle_deg=float(np.degrees(np.arccos(np.clip(U @ A, -1, 1)))),
                             phi=float(self.phi), omega=omega, engaged=True, seated=self.seated, tight=self.locked,
                             damaged=self.damaged, f_axial=f_A, tau=tau_A, locked=self.locked,
                             turns=float((self.phi - self.phi_eng) / (2 * np.pi)))
            return self.last
        F_ax = tau_thread = 0.0
        tilt = float(np.degrees(np.arccos(np.clip(U @ A, -1, 1))))
        if (not self.engaged and s.start_depth <= depth <= s.capture_max_depth and lat <= s.capture_lat
                and tilt <= s.capture_angle_deg):
            self.engaged, self.phi_eng, self.d_eng = True, self.phi, depth
            if self.t_engaged is None:
                self.t_engaged = float(self.d.time)
        if self.engaged:
            d_thr = self.d_eng + s.pitch * (self.phi - self.phi_eng) / (2 * np.pi)
            if d_thr <= s.start_depth - 0.0005:          # 풀려 나옴
                self.engaged = self.seated = self.tight = False
                self._prev_delta = None
            else:
                self.seated = d_thr >= s.seat_depth
                if self.seated and self.phi_seat is None:
                    self.phi_seat = self.phi_eng + (s.seat_depth - self.d_eng) * 2 * np.pi / s.pitch
                d_thr = min(d_thr, s.seat_depth)
                delta = depth - d_thr
                ddelta = 0.0 if self._prev_delta is None else (delta - self._prev_delta) / dt
                self._prev_delta = delta
                F_ax = s.k_ax * delta + s.c_ax * ddelta          # 양수 = 다리를 구멍 밖(−A)으로 미는 크기
                tau_thread = 0.0 if self.seated else F_ax * s.pitch / (2 * np.pi)
                tau_seat = 0.0
                if self.phi_seat is not None and self.phi > self.phi_seat:
                    tau_seat = -s.k_seat * (self.phi - self.phi_seat) - s.c_seat * omega
                elif self.phi_seat is not None and not self.seated:
                    self.phi_seat = None                          # 다시 풀림
                # 나사 마찰 (점성형 근사, 정지마찰 없음). 알려진 한계 (2026-10-28 T1 추적): 체결 후 손을 떼면 체결 반발(seat 토크)로
                # 다리가 일부 풀림. 강모형 정지마찰을 외력으로 구현하면 다리 회전 관성(~5e-5 kg·m²)이 작아 1 ms 양적분에서 떨림 →
                # 다음 단계: 체결 시 MuJoCo weld equality(암시적·안정)로 잠그고, 푸는 토크가 기준을 넘으면 해제.
                tau_fric = -(s.tau0 + s.mu_t * s.r_t * abs(F_ax)) * np.tanh(omega / s.omega_s)
                tau_total = tau_thread + tau_fric + tau_seat
                self._add_wrench(-F_ax * A, S, tau_total * A)
                # 동축 유지: 맞물린 길이 비율 w 로 횡 오프셋·축 기울기 복원 (스터드 끝 기준)
                w = float(np.clip((min(depth, s.seat_depth) - s.start_depth) / (s.seat_depth - s.start_depth), 0.1, 1.0))
                e_lat = (S - P) - depth * A
                v_rel = self._point_vel(S)
                v_lat = v_rel - (v_rel @ A) * A
                F_lat = -w * (s.k_lat * e_lat + s.c_lat * v_lat)
                w_rel = self._ang_vel()
                tau_tilt = w * (s.k_tilt * np.cross(U, A) - s.c_tilt * (w_rel - (w_rel @ A) * A))
                self._add_wrench(F_lat, S, tau_tilt)
                self.peak_tau = max(self.peak_tau, abs(tau_seat) + abs(tau_thread))
                self.peak_force = max(self.peak_force, abs(F_ax))
                self.tight = self.seated and abs(tau_seat) >= s.tau_tight
                if abs(tau_seat) + abs(tau_thread) > s.tau_damage or abs(F_ax) > s.f_damage:
                    self.damaged = True
                if self.tight and self.eq is not None and not self.damaged:
                    self._lock()
                tau_thread = tau_total
        self.last = dict(depth=depth, lateral=lat, axis_angle_deg=float(np.degrees(np.arccos(np.clip(U @ A, -1, 1)))),
                         phi=float(self.phi), omega=omega, engaged=self.engaged, seated=self.seated, tight=self.tight,
                         damaged=self.damaged, f_axial=F_ax, tau=tau_thread,
                         turns=0.0 if self.phi_eng is None else float((self.phi - self.phi_eng) / (2 * np.pi)))
        return self.last

    def _vel6(self, bid):
        v = np.zeros(6)
        mujoco.mj_objectVelocity(self.m, self.d, mujoco.mjtObj.mjOBJ_BODY, bid, v, 0)   # [ω, v(원점)] 세계 좌표
        return v

    def _point_vel(self, point):
        """스터드 끝 점의 다리-상판 상대 선속도."""
        out = np.zeros(3)
        for bid, sgn in ((self.leg, 1.0), (self.top, -1.0)):
            if self.m.body_dofnum[bid] == 0:
                continue
            v = self._vel6(bid)
            out += sgn * (v[3:] + np.cross(v[:3], point - self.d.xpos[bid]))
        return out

    def _ang_vel(self):
        out = np.zeros(3)
        for bid, sgn in ((self.leg, 1.0), (self.top, -1.0)):
            if self.m.body_dofnum[bid] > 0:
                out += sgn * self._vel6(bid)[:3]
        return out

    def _add_wrench(self, F, point, tau):
        d = self.d
        for bid, sgn in ((self.leg, 1.0), (self.top, -1.0)):
            if self.m.body_dofnum[bid] == 0:      # 고정 물체(상판을 고정한 시험 등)는 반작용 생략
                continue
            com = d.xipos[bid]
            d.xfrc_applied[bid, :3] += sgn * F
            d.xfrc_applied[bid, 3:] += sgn * (np.cross(point - com, F) + tau)

    def status(self):
        return dict(self.last, spec=asdict(self.spec))


def plate_with_holes_boxes(size_x, size_y, thickness, holes_xy, hole_half, z0=0.0, chamfer=0.0, mouth="top"):
    """구멍(정사각 반폭 hole_half)을 뺀 판을 박스들로 구성. 반환: [(pos, size, quat)] (판 아랫면 z0, 윗면 z0+thickness, body 좌표계).
    chamfer > 0 이면 구멍 입구(mouth='top' 이면 윗면, 'bottom' 이면 아랫면)에 45° 모따기(lead-in): 입구 반폭 hole_half+chamfer →
    깊이 chamfer 에서 hole_half. 구현 = 격자 구멍을 hole_half+chamfer 로 넓히고, 모따기 아래는 칼라 박스 4개로 다시 채우고,
    경사면은 45° 기울인 얇은 판 4개 (판 몸체 안쪽에만 놓이고 윗면 밖으로 튀어나오지 않음)."""
    c = float(chamfer)
    H = hole_half + c
    xs = sorted({-size_x / 2, size_x / 2} | {x + s * H for x, _ in holes_xy for s in (-1, 1)})
    ys = sorted({-size_y / 2, size_y / 2} | {y + s * H for _, y in holes_xy for s in (-1, 1)})
    ident = [1.0, 0.0, 0.0, 0.0]
    out = []
    for i in range(len(xs) - 1):
        for j in range(len(ys) - 1):
            cx, cy = (xs[i] + xs[i + 1]) / 2, (ys[j] + ys[j + 1]) / 2
            hx, hy = (xs[i + 1] - xs[i]) / 2, (ys[j + 1] - ys[j]) / 2
            if hx <= 1e-9 or hy <= 1e-9:
                continue
            if any(abs(cx - x) < H - 1e-9 and abs(cy - y) < H - 1e-9 for x, y in holes_xy):
                continue
            out.append(([cx, cy, z0 + thickness / 2], [hx, hy, thickness / 2], ident))
    if c > 0:
        a = hole_half
        mz = np.array([0, 0, 1.0]) if mouth == "top" else np.array([0, 0, -1.0])
        z_m = z0 + thickness if mouth == "top" else z0
        zc_lo, zc_hi = (z0, z0 + thickness - c) if mouth == "top" else (z0 + c, z0 + thickness)
        for x, y in holes_xy:
            # 칼라 (모따기 아래, a ~ a+c 영역 채움)
            zc, hz = (zc_lo + zc_hi) / 2, (zc_hi - zc_lo) / 2
            for sx in (-1, 1):
                out.append(([x + sx * (a + c / 2), y, zc], [c / 2, H, hz], ident))
            for sy in (-1, 1):
                out.append(([x, y + sy * (a + c / 2), zc], [a, c / 2, hz], ident))
            # 경사면 판
            for o in (np.array([1.0, 0, 0]), np.array([-1.0, 0, 0]), np.array([0, 1.0, 0]), np.array([0, -1.0, 0])):
                u = -(o + mz) / np.sqrt(2)               # 경사 방향 (입구 바깥 → 안쪽 아래)
                n = (-o + mz) / np.sqrt(2)               # 경사면 법선 (구멍 축·입구 쪽)
                e1 = np.cross(u, n)
                h = c / 2
                mid = np.array([x, y, z_m]) + (a + c / 2) * o - (c / 2) * mz
                ctr = mid - n * h
                q = np.zeros(4)
                mujoco.mju_mat2Quat(q, np.stack([e1, u, n], 1).reshape(9))
                out.append((ctr.tolist(), [H, c / np.sqrt(2), h], q.tolist()))
    return out


def plate_with_holes_geoms(name, size_x, size_y, thickness, holes_xy, hole_half, z0=0.0, extra="", chamfer=0.0, mouth="top"):
    """plate_with_holes_boxes 를 MJCF geom 문자열로 (시험용)."""
    out = []
    for k, (p, s_, q) in enumerate(plate_with_holes_boxes(size_x, size_y, thickness, holes_xy, hole_half, z0, chamfer, mouth)):
        out.append(f'<geom name="{name}_{k}" type="box" pos="{p[0]:.6f} {p[1]:.6f} {p[2]:.6f}" '
                   f'size="{s_[0]:.6f} {s_[1]:.6f} {s_[2]:.6f}" quat="{q[0]:.7f} {q[1]:.7f} {q[2]:.7f} {q[3]:.7f}" {extra}/>')
    return "\n".join(out)
