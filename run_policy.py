"""
학습된 정책 (LeRobot ACT 등) 을 PiPER 에서 실행

학습 환경에서 실행 (teleop 환경이 아님):
    ~/lerobot_env/bin/python run_policy.py outputs/leg_pick/checkpoints/last/pretrained_model --base-sep 0.35
    ~/lerobot_env/bin/python run_policy.py <checkpoint> --base-sep 0.35 --execute       # 실제로 움직임

기본은 "그림자 모드": 로봇 상태와 손목 카메라를 읽어 정책이 낼 목표만 계산해 출력한다. CAN 으로 아무것도 보내지 않는다.
--execute 를 줘야 로봇에 명령을 보내며, 그때도 팔마다 터미널에서 y 를 받아야 enable 한다.

정책 입출력 (demo_recorder.py / scripts/demos_to_lerobot.py 와 같은 정의)
    observation.state                팔마다 실제 관절각 6 (rad) + 실제 그리퍼 열림 (0 ~ 1)
    observation.images.wrist_<side>  손목 카메라 RGB
    action                           팔마다 목표 관절각 6 (rad) + 그리퍼 명령 (0 ~ 1) → arm.set_target / arm.set_gripper

안전 장치 (--execute 일 때). 하나라도 걸리면 그 자리에서 멈추고 (hold) 끝낸다. 팔은 enable 상태로 자세 유지
    1. 시작 자세: 정책의 첫 목표가 지금 관절각과 START_MAX_DEG 넘게 다르면 시작하지 않음 (시연과 다른 자세에서 시작한 것)
    2. 관절 속도 제한 (--max-vel, arm_base 의 속도 제한을 그대로 씀) 과 관절 한계 (set_target 이 자름)
    3. TCP 작업 공간 (WORKSPACE_MIN/MAX), base 근처 최소 반경
    4. 양팔 사이 거리 (--base-sep 필요, collision.py)
    5. 명령-실제 관절 오차가 TRACKING_ERR_DEG 넘게 TRACKING_ERR_SEC 지속 → 명령을 실제 위치로 되돌리고 정지 (걸림)
    6. 모터 드라이버 오류, 손목 카메라 영상 끊김 (STALE_IMAGE_SEC), 시간 제한 (--max-sec)
    7. 창에서 아무 키 = 정지
소프트웨어 정지만으로 안전이 보장되지 않는다. 전원 스위치에 손이 닿는 상태에서 실행할 것.
"""

import argparse
import json
import os
import sys
import time

import cv2
import numpy as np

import collision
import demo_recorder
import piper_kin as K
from piper_arm import PIPER_CAN_USB, PIPER_USB_PORT, PiperArm, resolve_piper_cans

TCP_OFFSET = 0.13                 # teleop.ROBOTS["piper"].tcp_offset 와 같은 값
WORKSPACE_MIN = np.array([0.10, -0.40, 0.05])
WORKSPACE_MAX = np.array([0.55, 0.40, 0.55])
MIN_RADIUS = 0.12
ARM_CLEARANCE_M = 0.03
GRIPPER_MAX_UM = 70000
START_MAX_DEG = 15.0
TRACKING_ERR_DEG = 15.0
TRACKING_ERR_SEC = 0.5
STALE_IMAGE_SEC = 0.5


class ReadOnlyArm:
    """그림자 모드용: Feedback 만 듣는다. 전송 없음"""

    def __init__(self, can_name, name):

        from piper_sdk import C_PiperInterface_V2

        self.name, self.can_name = name, can_name
        self.piper = C_PiperInterface_V2(can_name)
        self.piper.ConnectPort(piper_init=False)            # piper_init=False: 조회 프레임도 보내지 않음
        time.sleep(1.0)
        if self.piper.GetArmJointMsgs().Hz < 1.0:
            raise RuntimeError(f"{name} ({can_name}): 관절 Feedback 이 오지 않음 (전원 / CAN 확인)")
        self._target = self.read_joints()

    def read_joints(self):

        j = self.piper.GetArmJointMsgs().joint_state
        return np.deg2rad(np.array([j.joint_1, j.joint_2, j.joint_3, j.joint_4, j.joint_5, j.joint_6]) / 1000.0)

    def gripper_value(self):

        return self.piper.GetArmGripperMsgs().gripper_state.grippers_angle

    # 아래는 실행 모드와 같은 호출을 받기만 함
    q_cmd = property(lambda self: self._target.copy())

    def set_target(self, q, **kw):
        self._target = np.asarray(q, dtype=float)

    def set_gripper(self, r):
        pass

    def hold(self, at_actual=False):
        pass

    def motor_faults(self):
        return {}

    def stop(self):
        self.piper.DisconnectPort()


def load_policy(path, device, n_action_steps):

    import torch
    from lerobot.policies.factory import get_policy_class, make_pre_post_processors

    cfg = json.load(open(os.path.join(path, "config.json")))
    policy = get_policy_class(cfg["type"]).from_pretrained(path).to(device).eval()
    if n_action_steps:
        policy.config.n_action_steps = min(int(n_action_steps), int(getattr(policy.config, "chunk_size", n_action_steps)))
    pre, post = make_pre_post_processors(policy.config, pretrained_path=path)
    policy.reset()

    def infer(obs):
        with torch.inference_mode():
            return post(policy.select_action(pre(obs)))[0].float().cpu().numpy()

    return policy, infer


def dataset_info(path):
    """checkpoint 옆의 train_config.json → 데이터셋 meta/info.json (fps, 팔 순서)"""

    try:
        tc = json.load(open(os.path.join(path, "train_config.json")))
        info = json.load(open(os.path.join(tc["dataset"]["root"], "meta", "info.json")))
        names = info["features"]["action"]["names"]
        arms = list(dict.fromkeys(n.split("_")[0] for n in names))
        return int(info["fps"]), arms
    except (OSError, KeyError, TypeError, ValueError):
        return None, None


def check_target(arms_order, q_by_side, base_T):
    """목표 관절각 묶음의 문제 → 문자열 (없으면 "")"""

    caps = {}
    for sd in arms_order:
        q = q_by_side[sd]
        p = K.fk(q, TCP_OFFSET)[:3, 3]
        if np.any(p < WORKSPACE_MIN - 1e-6) or np.any(p > WORKSPACE_MAX + 1e-6):
            return f"{sd}: TCP {np.round(p, 3)} 가 작업 공간 밖"
        if np.hypot(p[0], p[1]) < MIN_RADIUS:
            return f"{sd}: TCP 가 base 축에 너무 가까움"
        caps[sd] = collision.arm_capsules(K, q, TCP_OFFSET, base_T.get(sd))
    if len(arms_order) == 2:
        d = collision.clearance(caps[arms_order[0]], caps[arms_order[1]])
        if d < ARM_CLEARANCE_M:
            return f"두 팔 사이 거리 {d * 100:.1f} cm"
    return ""


def main():

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("checkpoint", help=".../checkpoints/<step>/pretrained_model")
    ap.add_argument("--execute", action="store_true", help="실제로 로봇에 명령을 보냄 (없으면 그림자 모드: 계산만)")
    ap.add_argument("--arms", nargs="+", default=None, choices=["left", "right"], help="기본: 데이터셋에 적힌 순서")
    ap.add_argument("--base-sep", type=float, default=None, help="두 base 중심 사이 거리 (m). 양팔 실행에 필요")
    ap.add_argument("--fps", type=int, default=None, help="제어 주기 (기본: 데이터셋 fps)")
    ap.add_argument("--max-vel", type=float, default=40.0, help="관절 최대 속도 (deg/s)")
    ap.add_argument("--max-sec", type=float, default=60.0)
    ap.add_argument("--n-action-steps", type=int, default=20, help="한 번 추론한 동작 묶음에서 실행할 step 수 (작을수록 자주 다시 봄)")
    ap.add_argument("--task-text", default=None)
    ap.add_argument("--device", default="cuda")
    args = ap.parse_args()

    fps_ds, arms_ds = dataset_info(args.checkpoint)
    fps = args.fps or fps_ds or 20
    arms_order = args.arms or arms_ds or ["left", "right"]

    policy, infer = load_policy(args.checkpoint, args.device, args.n_action_steps)
    feats = policy.config.input_features
    cams_needed = [k.split(".")[-1] for k in feats if k.startswith("observation.images.")]
    dim = feats["observation.state"].shape[0]
    if dim != 7 * len(arms_order):
        sys.exit(f"정책의 state 크기 {dim} 가 팔 {arms_order} (팔마다 7) 과 맞지 않음 → --arms 확인")
    task_text = args.task_text or ""
    print(f"정책: {policy.config.type}, 팔 {arms_order}, 카메라 {cams_needed}, {fps} Hz, 묶음에서 {policy.config.n_action_steps} step 실행")

    if len(arms_order) == 2 and args.base_sep is None:
        sys.exit("양팔 실행에는 --base-sep <두 base 중심 사이 거리 m> 이 필요함 (충돌 검사)")
    base_T = {"left": np.eye(4)}
    if args.base_sep is not None:
        base_T["right"] = collision.base_transform(0.0, -abs(args.base_sep), 0.0, 0.0)
    if arms_order == ["right"]:
        base_T = {"right": np.eye(4)}

    # ---------------- 카메라 ----------------
    wrist_sides = [c.split("_", 1)[1] for c in cams_needed if c.startswith("wrist_")]
    other = [c for c in cams_needed if not c.startswith("wrist_")]
    if other:
        sys.exit(f"이 실행기는 손목 카메라 입력만 지원함. 정책이 요구하는 다른 영상: {other}")
    cams, missing = demo_recorder.open_wrist_cameras(wrist_sides)
    if missing:
        for c in cams.values():
            c.close()
        sys.exit("정책에 필요한 손목 카메라가 없음: " + "; ".join(missing))

    # ---------------- 로봇 ----------------
    cans = resolve_piper_cans(arms_order, {sd: "auto" for sd in arms_order}, PIPER_USB_PORT, PIPER_CAN_USB)
    arms = {}
    try:
        for sd in arms_order:
            name = f"PiPER-{sd[0].upper()}"
            print(f"{'왼팔' if sd == 'left' else '오른팔'} ← {cans[sd]}")
            if args.execute:
                arm = PiperArm(can_name=cans[sd], follow=True, max_joint_vel_deg=args.max_vel,
                               gripper_max_um=GRIPPER_MAX_UM, name=name)
                arm.connect()                         # 여기서 팔마다 y 확인을 받음
                arm.start()
            else:
                arm = ReadOnlyArm(cans[sd], name)
            arms[sd] = arm
    except BaseException:
        for a in arms.values():
            a.stop()
        for c in cams.values():
            c.close()
        raise

    def observe():
        state, imgs, t_imgs = [], {}, []
        for sd in arms_order:
            g = arms[sd].gripper_value()
            state += list(arms[sd].read_joints()) + [float(g) / GRIPPER_MAX_UM if g != "" else 0.0]
        for sd, cam in cams.items():
            img, t_img = cam.latest()
            imgs[sd] = img
            t_imgs.append(t_img)
        return np.array(state, dtype=np.float32), imgs, t_imgs

    import torch

    win = "run_policy (any key = stop)"
    cv2.namedWindow(win, cv2.WINDOW_AUTOSIZE)
    mode = "EXECUTE" if args.execute else "SHADOW (nothing is sent)"
    print(f"\n=== {mode} ===  창에서 아무 키나 누르면 정지")
    if args.execute and input("정책 실행을 시작할까요? 주변이 비어 있고 전원 스위치에 손이 닿는지 확인. [y/N] ").strip().lower() != "y":
        for a in arms.values():
            a.stop()
        for c in cams.values():
            c.close()
        sys.exit("취소함 (정책 명령을 보내지 않았음)")

    reason, step, err_since = "", 0, None
    t0 = time.perf_counter()
    next_t = t0
    log = []
    try:
        while True:
            now = time.perf_counter()
            if now - t0 > args.max_sec:
                reason = f"시간 제한 {args.max_sec:.0f} s"
                break

            state, imgs, t_imgs = observe()
            if any(v is None for v in imgs.values()) or (t_imgs and now - min(t_imgs) > STALE_IMAGE_SEC):
                if step > 0 or now - t0 > 3.0:
                    reason = "손목 카메라 영상이 끊김"
                    break
                time.sleep(0.05)
                continue

            obs = {"observation.state": torch.from_numpy(state), "task": task_text}
            for sd, img in imgs.items():
                rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
                obs[f"observation.images.wrist_{sd}"] = torch.from_numpy(rgb).permute(2, 0, 1).float() / 255.0
            action = infer(obs)

            q_tgt = {sd: np.clip(action[7 * i: 7 * i + 6], K.JOINT_MIN, K.JOINT_MAX) for i, sd in enumerate(arms_order)}
            grip = {sd: float(np.clip(action[7 * i + 6], 0.0, 1.0)) for i, sd in enumerate(arms_order)}
            q_now = {sd: state[7 * i: 7 * i + 6] for i, sd in enumerate(arms_order)}

            if step == 0:
                d0 = max(float(np.max(np.abs(np.rad2deg(q_tgt[sd] - q_now[sd])))) for sd in arms_order)
                print(f"첫 목표와 현재 자세의 차이: 최대 {d0:.1f} deg")
                if args.execute and d0 > START_MAX_DEG:
                    reason = f"첫 목표가 현재 자세와 {d0:.0f} deg 다름 (시연의 시작 자세로 옮긴 뒤 다시 실행)"
                    break

            problem = check_target(arms_order, q_tgt, base_T)
            if problem:
                reason = "목표가 안전 범위 밖: " + problem
                if args.execute:
                    break
                if step % fps == 0:
                    print("[그림자] " + reason)
                reason = ""

            for sd in arms_order:
                arms[sd].set_target(q_tgt[sd])
                arms[sd].set_gripper(grip[sd])

            if args.execute:
                faults = {sd: arms[sd].motor_faults() for sd in arms_order}
                if any(faults.values()):
                    reason = f"모터 오류 {faults}"
                    break
                err = max(float(np.max(np.abs(np.rad2deg(arms[sd].read_joints() - arms[sd].q_cmd)))) for sd in arms_order)
                if err > TRACKING_ERR_DEG:
                    err_since = err_since or now
                    if now - err_since > TRACKING_ERR_SEC:
                        reason = f"관절 오차 {err:.0f} deg (걸림?) → 미는 힘을 풀고 정지"
                        for a in arms.values():
                            a.hold(at_actual=True)
                        break
                else:
                    err_since = None

            log.append(np.r_[now - t0, state, action])
            if step % fps == 0:
                txt = "  ".join(f"{sd}: dq max {np.max(np.abs(np.rad2deg(q_tgt[sd] - q_now[sd]))):4.1f} deg, grip {grip[sd]:.2f}" for sd in arms_order)
                print(f"t={now - t0:5.1f} s  {txt}")

            view = np.hstack([imgs[sd] for sd in imgs]) if imgs else np.zeros((120, 480, 3), np.uint8)
            cv2.putText(view, f"{mode}  t={now - t0:4.1f}s  any key = stop", (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            cv2.imshow(win, view)
            if cv2.waitKey(1) & 0xFF != 255:
                reason = "키 입력으로 정지"
                break

            step += 1
            next_t += 1.0 / fps
            sleep = next_t - time.perf_counter()
            if sleep > 0:
                time.sleep(sleep)
            else:
                next_t = time.perf_counter()
    except KeyboardInterrupt:
        reason = "Ctrl+C"
    finally:
        for a in arms.values():
            a.hold()
        time.sleep(0.1)
        for a in arms.values():
            a.stop()
        for c in cams.values():
            c.close()
        cv2.destroyAllWindows()
        if log:
            os.makedirs("teleop_logs", exist_ok=True)
            path = f"teleop_logs/policy_{time.strftime('%Y%m%d_%H%M%S')}_{'exec' if args.execute else 'shadow'}.npy"
            np.save(path, np.array(log, dtype=np.float32))
            print(f"기록: {path} (열: t, state {dim}, action {dim})")

    print(f"끝: {reason or '정상 종료'} ({step} step). " + ("팔은 enable 상태로 마지막 자세를 유지합니다." if args.execute else "로봇에 보낸 명령 없음."))


if __name__ == "__main__":
    main()
