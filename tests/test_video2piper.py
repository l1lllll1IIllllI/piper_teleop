"""영상→Piper 파이프라인 검증 (2026-11-02, exp006 C).

⚠️ 실제 사람 영상이 없어 '정답을 아는 합성 손 궤적' 으로 검증한다: 다리 궤적(정답) → 손 파지 변환 → 카메라 좌표 → 깊이 축척 오차·잡음·결측.
  파이프라인이 정답 다리 회전각·진행량을 되찾는지, 결측·제외 규칙이 동작하는지 본다. 사람 시연 성과가 아니다.
  python tests/test_video2piper.py
"""
import json, os, shutil, sys, tempfile
import numpy as np
import cv2
from scipy.spatial.transform import Rotation
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from casil.single_arm.calib import se3, inv, hole_frame, estimate_tag_pose, tag_object_points, SceneCalib
from casil.single_arm.video2piper import hand_from_human_data, leg_traj_from_hand, V2PConfig, F_INTERP, F_LONGGAP
from casil.single_arm.robot_plan import Planner, Layout, RobotCfg
from casil.single_arm.kin_expert import expert_leg_traj, ExpertCfg
from casil.single_arm.demo_dataset import save_episode, load_episode, assign_groups, write_dataset, norm_stats, source_metrics

K = dict(fx=600.0, fy=600.0, cx=320.0, cy=240.0)
T_CAM_TAG = se3(Rotation.from_euler("xyz", [200, 10, 5], degrees=True).as_matrix(), [0.02, -0.03, 0.70])
T_TAG_HOLE = hole_frame([0.10, 0.05, 0.12], [1.0, 0.0, 0.0])


def synth_human(dt=1 / 30, turns=3.0, step_deg=150, seat=0.018, s_true=1 / 0.86, noise=0.001, gaps=((2.0, 0.1),), seed=0):
    """정답 다리 궤적 + 합성 손. 반환 (npz 경로용 dict, annotations, GT dict)."""
    rng = np.random.default_rng(seed)
    T_leg, ph, th, pr, hand_in = [], [], [], [], []
    t = 0.0

    def add(Tl, p, theta=np.nan, prog=np.nan, inh=True):
        T_leg.append(Tl); ph.append(p); th.append(theta); pr.append(prog); hand_in.append(inh)

    for i in range(30):                                                       # idle (손 없음 상관없음)
        add(se3(np.eye(3), [0, 0, -0.08]), "idle", inh=False)
    for i in range(45):                                                       # align: 끝이 −6 cm → −1 cm
        add(se3(Rotation.from_rotvec([0.05 * (1 - i / 44), 0, 0]).as_matrix(), [0.004 * (1 - i / 44), 0, -0.06 + 0.05 * i / 44]), "align")
    for i in range(1, 31):
        add(se3(np.eye(3), [0, 0, -0.01 + 0.01 * i / 30]), "insert")
    total = np.radians(turns * 360); step = np.radians(step_deg)
    theta = 0.0; e_idx = len(T_leg) - 1
    while theta < total - 1e-9:
        nxt = min(total, theta + step)
        n = int((nxt - theta) / np.radians(100) / dt)                          # 100°/s
        if theta > 0:
            for i in range(6):                                                # 다시 쥔 뒤 0.2 s 멈춤 (쥐는 동작)
                add(T_leg[-1], "twist", theta, seat * theta / total)
        for i in range(1, n + 1):
            a = theta + (nxt - theta) * i / n
            add(se3(Rotation.from_euler("z", a).as_matrix(), [0, 0, seat * a / total]), "twist", a, seat * a / total)
        theta = nxt
        if theta < total - 1e-9:
            for i in range(18):                                               # 사람이 손 고쳐 잡기 0.6 s (다리 정지)
                add(T_leg[-1], "regrasp_release" if i < 9 else "regrasp_grasp", theta, seat * theta / total, inh=False)
    for i in range(15):
        add(T_leg[-1], "seat_check", theta, seat)
    for i in range(15):
        add(T_leg[-1], "release", theta, seat, inh=False)
    N = len(T_leg); tt = np.arange(N) * dt
    # 손 파지: 다리 축에서 3 cm 옆, 끝에서 15 cm 위. 손 고쳐 잡을 때마다 손이 축 둘레 −step 만큼 돌아가서 다시 쥠
    T_leg_hand0 = se3(Rotation.from_euler("xyz", [90, 0, 20], degrees=True).as_matrix(), [0.03, 0.0, -0.15])
    k_grasp = 0
    T_cam_H = T_CAM_TAG @ T_TAG_HOLE
    pos = np.zeros((N, 3)); quat = np.zeros((N, 4)); valid = np.ones(N, bool)
    away = se3(np.eye(3), [0.0, 0.0, -0.06])                                  # 손 뗄 때 다리 축 방향으로 6 cm 물러남 (부드럽게)
    for i in range(N):
        if ph[i] in ("regrasp_release", "regrasp_grasp"):
            j0 = i - next(j for j in range(i, -1, -1) if ph[j] not in ("regrasp_release", "regrasp_grasp")) - 1   # 일시정지 안 위치
            w = np.sin(np.pi * (j0 + 0.5) / 18)                                # 0 → 1 → 0
            ka = k_grasp + (1 if ph[i] == "regrasp_grasp" else 0)
            Ta = se3(Rotation.from_euler("z", -step * (k_grasp + (j0 + 0.5) / 18)).as_matrix()) @ T_leg_hand0
            Tlh = se3(np.eye(3), away[:3, 3] * w) @ Ta
            if i + 1 < N and ph[i + 1] == "twist":
                k_grasp += 1
        elif hand_in[i]:
            Tlh = se3(Rotation.from_euler("z", -step * k_grasp).as_matrix()) @ T_leg_hand0
        else:
            Tlh = se3(np.eye(3), [0.0, 0.0, -0.10]) @ T_leg_hand0
        Th = T_cam_H @ T_leg[i] @ Tlh
        p = Th[:3, 3] / s_true + rng.normal(0, noise, 3)
        R = Th[:3, :3] @ Rotation.from_rotvec(rng.normal(0, np.radians(1.0), 3)).as_matrix()
        pos[i] = p; q = Rotation.from_matrix(R).as_quat(); quat[i] = [q[3], q[0], q[1], q[2]]
    for (g0, gl) in gaps:
        valid[(tt >= g0) & (tt < g0 + gl)] = False
    J = np.repeat(pos[:, None, :], 21, 1); J[:, 8] += [0.03, 0, 0]
    data = dict(timestamp=tt, frame_index=np.arange(N), right_hand_3d=J, right_hand_pose7=np.c_[pos, quat],
                right_conf=np.full(N, 0.9), right_valid=valid, depth_A_right=pos[:, 2], depth_B_right=pos[:, 2] * 1.05,
                camera_K=np.array([K["fx"], K["fy"], K["cx"], K["cy"]]), gravity_up_cam=np.array([0, -1, 0], np.float32),
                missing_fields=np.array(["object_pose", "left_contact", "right_contact"]))
    for k in ("right_hand_pose7",):
        data[k][~valid] = np.nan
    segs = []
    for i in range(N):
        if not segs or segs[-1]["label"] != ph[i]:
            segs.append(dict(t0=float(tt[i]), t1=float(tt[i] + dt), label=ph[i], source="human_demo"))
        else:
            segs[-1]["t1"] = float(tt[i] + dt)
    ann = dict(outcome="full_seat", segments=segs, events=[dict(t=float(tt[e_idx]), type="thread_engaged"), dict(t=float(tt[N - 31]), type="full_seat")])
    gt = dict(t=tt, theta=np.array(th), progress=np.array(pr), T_leg=np.stack(T_leg), phase=np.array(ph), e_idx=e_idx)
    return data, ann, gt


def test_tag_pose():
    tag = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), 5, 200)
    size = 0.08
    obj = tag_object_points(size)
    Km = np.array([[K["fx"], 0, K["cx"]], [0, K["fy"], K["cy"]], [0, 0, 1]])
    img_pts = (Km @ ((T_CAM_TAG[:3, :3] @ obj.T).T + T_CAM_TAG[:3, 3]).T).T
    img_pts = (img_pts[:, :2] / img_pts[:, 2:]).astype(np.float32)
    src = np.array([[-0.5, -0.5], [199.5, -0.5], [199.5, 199.5], [-0.5, 199.5]], np.float32)     # 마커 바깥 모서리 = 화소 경계
    Hm = cv2.getPerspectiveTransform(src, img_pts)
    canvas = np.full((480, 640), 255, np.uint8)
    warped = cv2.warpPerspective(tag, Hm, (640, 480), borderValue=255)
    mask = cv2.warpPerspective(np.full_like(tag, 255), Hm, (640, 480)) > 0
    canvas[mask] = warped[mask]
    est = estimate_tag_pose([canvas] * 3, K, size)
    assert est is not None
    T = est["T_cam_tag"]
    perr = np.linalg.norm(T[:3, 3] - T_CAM_TAG[:3, 3]); rerr = np.degrees(Rotation.from_matrix(T[:3, :3].T @ T_CAM_TAG[:3, :3]).magnitude())
    assert perr < 0.006 and rerr < 2.0, (perr, rerr)        # 0.7 m 에서 8 cm 마커(≈68 px): 모서리 0.3 px 오차 ≈ 깊이 3 mm
    print(f"ok 마커 PnP 위치 오차 {perr * 1000:.2f} mm, 회전 {rerr:.2f}°")


def run_pipeline(tmp, name, **kw):
    data, ann, gt = synth_human(**kw)
    p = os.path.join(tmp, f"{name}.npz"); np.savez(p, **data)
    hd = hand_from_human_data(p, "right")
    calib = SceneCalib("tag", T_cam_tag=T_CAM_TAG, T_tag_hole=T_TAG_HOLE, depth_scale=1 / 0.86)
    lt = leg_traj_from_hand(hd, calib, ann, V2PConfig())
    return lt, gt, hd


def test_leg_recovery_and_plan():
    tmp = tempfile.mkdtemp(prefix="exp006_v2p_")
    try:
        lt, gt, hd = run_pipeline(tmp, "ok")
        assert not lt.info["excluded_reasons"], lt.info["excluded_reasons"]
        m = np.isfinite(lt.theta) & np.isfinite(gt["theta"])
        th_err = np.degrees(np.abs(lt.theta[m] - gt["theta"][m]))
        pr_err = np.abs(lt.progress[m] - gt["progress"][m]) * 1000
        # 손 회전 잡음 1°/프레임에서 손 고쳐 잡기 7 번 → 끝 오차 ≈ 7° 누적 (방법의 성질 — README 에 한계로 기록)
        assert np.median(th_err) < 7 and th_err.max() < 12, (np.median(th_err), th_err.max())
        assert np.median(pr_err) < 2.0, np.median(pr_err)
        pre = [i for i in range(len(gt["t"])) if gt["phase"][i] in ("align", "insert") and np.isfinite(lt.T_leg[i]).all()]
        perr = np.array([np.linalg.norm(lt.T_leg[i][:3, 3] - gt["T_leg"][i][:3, 3]) for i in pre]) * 1000
        assert len(pre) > 30 and np.median(perr) < 5, (len(pre), np.median(perr))
        cr = lt.info["constraint_residual"]
        assert cr["tip_mm_median"] < 8, cr
        assert len(lt.info["grasps"]) == 8                                         # 3 바퀴 ÷ 150° → 파지 8 번 (손 고쳐 잡기 7 번)
        assert np.sum((lt.flags & F_INTERP) > 0) > 0                                # 0.1 s 결측 → 보간
        assert np.isclose(lt.info["turns_estimated"], 3.0, atol=0.1), lt.info["turns_estimated"]
        print(f"ok 다리 복원: 회전각 오차 중앙 {np.median(th_err):.2f}° 최대 {th_err.max():.2f}°, 진행 {np.median(pr_err):.2f} mm, 정렬 위치 {np.median(perr):.2f} mm, "
              f"구속 잔차 {cr['tip_mm_median']:.2f} mm, 추정 바퀴 {lt.info['turns_estimated']:.2f}")
        plan = Planner(Layout(), RobotCfg()).plan(lt)
        s = plan["summary"]
        assert plan["usable"], plan["excluded_reasons"]
        assert s["robot_regrasps"] >= 4 and s["ik_fail_rows"] == 0 and s["collision_rows"] == 0
        assert s["vmax_after"] <= RobotCfg().vmax + 1e-6 and s["amax_after"] <= RobotCfg().amax * 1.05
        orig = set(plan["origin"])
        assert {"human_core", "human_pause", "robot_regrasp", "robot_release"} <= orig, orig
        rr = plan["origin"] == "robot_regrasp"
        assert np.all(np.isnan(plan["t_src"][rr]))                                  # 로봇이 덧붙인 동작은 원 영상 시각 없음
        assert np.all(plan["act"][:-1, :6] == plan["obs"][1:, :6])                   # 시간 정렬: act_k = 다음 상태 목표
        print(f"ok 계획: 로봇 재파지 {s['robot_regrasps']}, k {s['time_scale_k']:.2f}, 사람 동작 비율 {s['frac_human_core']:.2f}, 로봇 추가 {s['frac_robot_added']:.2f}")
        # 데이터셋: 사람 1 + 전문가 6 (그룹 3), 정규화는 train 만
        eps = []
        save_episode(os.path.join(tmp, "ep_h.npz"), "human_synth", plan, dict(source_type="human_video", source_id="synthetic_test",
                                                                             take_id="synth", split_group="hg0"))
        eps.append(load_episode(os.path.join(tmp, "ep_h.npz")))
        for sd in range(6):
            pe = Planner(Layout(), RobotCfg()).plan(expert_leg_traj(sd, ExpertCfg()))
            save_episode(os.path.join(tmp, f"ep_e{sd}.npz"), f"kinexp_s{sd}", pe, dict(source_type="kinematic_expert", source_id=f"seed{sd}", split_group=f"b{sd // 2}"))
            eps.append(load_episode(os.path.join(tmp, f"ep_e{sd}.npz")))
        gs = assign_groups([a["split_group"] for _, _, a, _ in eps if a["source_type"] == "kinematic_expert"])
        w = []
        for ep, pl, a, has in eps:
            sp = "train" if a["source_type"] == "human_video" else gs[a["split_group"]]
            w.append(dict(ep_id=ep, plan=pl, attrs=dict(a, split=sp)))
        h5 = os.path.join(tmp, "ds.h5")
        write_dataset(h5, w)
        st = norm_stats(h5)
        train_eps = {x["ep_id"] for x in w if x["attrs"]["split"] == "train" and x["plan"]["usable"]}
        assert set(st["used_episodes"]) == train_eps and len(train_eps) < len(w)
        st_h = norm_stats(h5, sources=["human_video"])
        assert st_h["used_episodes"] == ["human_synth"]
        met = source_metrics(h5)
        assert any(k.startswith("human_video/") for k in met) and any(k.startswith("kinematic_expert/") for k in met)
        print("ok 데이터셋: 정규화 train 에피소드", sorted(st["used_episodes"]), "| 비교 키", sorted(met))
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_exclusions():
    tmp = tempfile.mkdtemp(prefix="exp006_v2p_")
    try:
        lt, gt, _ = run_pipeline(tmp, "gap", gaps=((6.0, 1.0),))                     # 돌리기 중 1 s 결측
        assert any("key_phase_long_gap" in x for x in lt.info["excluded_reasons"]), lt.info["excluded_reasons"]
        assert np.sum((lt.flags & F_LONGGAP) > 0) >= 25
        data, ann, gt = synth_human()
        p = os.path.join(tmp, "u.npz"); np.savez(p, **data)
        hd = hand_from_human_data(p, "right")
        cal = SceneCalib("uncalibrated", up_cam=[0, -1, 0], origin_cam=np.nanmedian(hd.pos_cam, 0))
        lt = leg_traj_from_hand(hd, cal, ann, V2PConfig())
        assert any("uncalibrated" in x for x in lt.info["excluded_reasons"])
        plan = Planner(Layout(), RobotCfg()).plan(lt)
        assert "obs" not in plan and not plan.get("usable", False)
        lt2 = leg_traj_from_hand(hd, SceneCalib("tag", T_cam_tag=T_CAM_TAG, T_tag_hole=T_TAG_HOLE, depth_scale=1 / 0.86), None, V2PConfig())
        assert any("no_annotations" in x for x in lt2.info["excluded_reasons"])
        # 축척 보정을 빼면(s = 1) 구속 잔차가 커져 표시됨 — 자기 일관성 지표가 보정 오류를 드러내는지
        lt3 = leg_traj_from_hand(hd, SceneCalib("tag", T_cam_tag=T_CAM_TAG, T_tag_hole=T_TAG_HOLE, depth_scale=1.0), ann, V2PConfig())
        r3 = lt3.info.get("constraint_residual", {}).get("tip_mm_median")
        print(f"ok 제외 규칙: 핵심 구간 긴 결측·미보정·라벨 없음 | 축척 미보정 때 구속 잔차 중앙 {r3:.1f} mm")
        assert r3 is not None and r3 > 10
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    test_tag_pose()
    test_leg_recovery_and_plan()
    test_exclusions()
