"""exp006 C: 사람 손 추출 결과(human_data.npz) → 구멍 좌표 다리 궤적 → 단일 Piper 계획 → 에피소드 파일.

  python video_to_piper.py --human_data <npz> --out <폴더> [--take <테이크 폴더>] [--layout <json> --hole 0] [--side right]
                           [--depth_scale S | --scale_from_tag]

- --take 가 있고 take.json 에 마커 크기·내부 파라미터·구멍(마커 기준) 실측이 있으면 마커 PnP 로 보정 (mode tag).
  없으면 'uncalibrated' — 품질 보고만 쓰고 로봇 에피소드는 만들지 않는다 (2D·추정 깊이를 보정 없이 로봇 좌표로 쓰지 않음).
- 깊이 축척: 단안 추정 깊이(MoGe)면 --scale_from_tag (같은 프레임 마커 거리/추정 깊이) 또는 --depth_scale 로 명시해야 한다.
  둘 다 없으면 depth_scale_unverified 로 제외.
- 출력: report.json (품질 비트·결측·구속 잔차·계획 요약·제외 이유), ep_<take>.npz (제외돼도 이유와 함께 저장).
"""
import argparse, json, os, sys
import numpy as np
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


def calib_from_take(take, hd, args, report):
    import cv2
    from casil.single_arm.calib import SceneCalib, estimate_tag_pose, hole_frame, depth_scale_from_tag
    from casil.single_arm.video_io import get_path
    m = take.meta
    size = get_path(m, "scale_reference.tag_size_m")
    hole = get_path(m, "scene_frame.hole_in_tag_m"); axis = get_path(m, "scene_frame.hole_axis_in_tag")
    K = get_path(m, "camera.intrinsics")
    if not (size and hole and axis):
        report["calibration_problem"] = "take.json 에 tag_size_m · hole_in_tag_m · hole_axis_in_tag 중 빈 값"
        return None
    if not K:
        Kl = hd.source["camera_K"]
        K = dict(fx=Kl[0], fy=Kl[1], cx=Kl[2], cy=Kl[3]); report["intrinsics_note"] = "take.json 내부 파라미터 없음 → 손 추출이 쓴 값 사용 (MoGe 추정일 수 있음)"
    win = float(get_path(m, "scale_reference.visible_first_s") or 5)
    grays = [cv2.cvtColor(fr.rgb, cv2.COLOR_RGB2GRAY) for fr in take.frames(stride=5, with_depth=False) if fr.t <= win]
    est = estimate_tag_pose(grays, K, float(size))
    if est is None:
        report["calibration_problem"] = "기준 마커 검출 없음"
        return None
    report["tag_pose"] = dict(n_used=est["n_used"], reproj_px_median=est["reproj_px_median"], pos_spread_mm=est["pos_spread_mm"])
    s = args.depth_scale
    if s is None and args.scale_from_tag:
        from casil.video.hand_extract import MoGe2
        fr = next(take.frames(with_depth=False))
        sd = 960 / fr.rgb.shape[1]
        mo = MoGe2().infer(cv2.resize(fr.rgb, None, fx=sd, fy=sd, interpolation=cv2.INTER_AREA))
        p = est["T_cam_tag"][:3, 3]
        u, v = (K["fx"] * p[0] / p[2] + K["cx"]) * sd, (K["fy"] * p[1] / p[2] + K["cy"]) * sd
        D = mo["depth"]; r = 4
        patch = D[max(0, int(v) - r):int(v) + r + 1, max(0, int(u) - r):int(u) + r + 1]
        patch = patch[np.isfinite(patch) & (patch > 0)]
        if patch.size:
            s = depth_scale_from_tag(est["T_cam_tag"], float(np.median(patch)))
    if s is None:
        report["calibration_problem"] = "depth_scale_unverified: --depth_scale 또는 --scale_from_tag 필요"
        return None
    report["depth_scale"] = s
    return SceneCalib("tag", T_cam_tag=est["T_cam_tag"], T_tag_hole=hole_frame(hole, axis), depth_scale=s,
                      info=dict(K=K, tag_size=size))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--human_data", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--take")
    ap.add_argument("--layout", default=os.path.join(ROOT, "experiments", "exp006_single_piper_real", "spec", "layout_template.json"))
    ap.add_argument("--hole", type=int, default=0)
    ap.add_argument("--side", default="right")
    ap.add_argument("--depth_scale", type=float)
    ap.add_argument("--scale_from_tag", action="store_true")
    ap.add_argument("--source_type", default="human_video")
    a = ap.parse_args()
    import warnings; warnings.filterwarnings("ignore")
    from casil.single_arm.video2piper import hand_from_human_data, leg_traj_from_hand, V2PConfig, flag_summary, quality, fill_gaps
    from casil.single_arm.calib import SceneCalib
    from casil.single_arm.video_io import load_take
    from casil.single_arm.robot_plan import Planner, RobotCfg
    from casil.single_arm.demo_dataset import save_episode
    from expert_baseline import layout_from_json
    out = a.out if os.path.isabs(a.out) else os.path.join(ROOT, a.out)
    assert not os.path.exists(out), out
    os.makedirs(out)
    hd = hand_from_human_data(a.human_data, a.side)
    cfg = V2PConfig(side=a.side)
    lay = layout_from_json(a.layout, a.hole)
    cfg.seat_depth = lay.leg.seat_depth
    rep = dict(human_data=a.human_data, take=a.take, side=a.side, n_frames=int(len(hd.t)), duration_s=float(hd.t[-1]),
               hand_missing_fields=hd.source.get("missing_fields"))
    take = load_take(a.take) if a.take else None
    calib = calib_from_take(take, hd, a, rep) if take else None
    if calib is None:
        up = np.array(hd.source["up_cam"], float)
        org = np.nanmedian(hd.pos_cam[hd.valid], 0) if hd.valid.any() else np.zeros(3)
        calib = SceneCalib("uncalibrated", up_cam=up, origin_cam=org)
    lt = leg_traj_from_hand(hd, calib, take.annotations if take else None, cfg)
    f0, use = quality(hd, cfg)
    _, _, ok, interp, longgap = fill_gaps(hd.t, hd.pos_cam, hd.R_cam, use, cfg.max_interp_s)
    gaps = []
    k = 0
    while k < len(ok):
        if not ok[k]:
            j = k
            while j + 1 < len(ok) and not ok[j + 1]:
                j += 1
            gaps.append(float(hd.t[min(j + 1, len(hd.t) - 1)] - hd.t[max(k - 1, 0)])); k = j + 1
        else:
            k += 1
    dr = hd.depth_ratio[hd.valid & np.isfinite(hd.depth_ratio)]
    rep["hand_quality"] = dict(valid_frac=float(hd.valid.mean()), usable_frac_before_interp=float(use.mean()), usable_frac_after_interp=float(ok.mean()),
                               interpolated_frames=int(interp.sum()), long_gap_frames=int(longgap.sum()), n_gaps=len(gaps),
                               longest_gap_s=max(gaps) if gaps else 0.0, depth_ratio_median=float(np.median(dr)) if len(dr) else None,
                               depth_ratio_p90=float(np.percentile(dr, 90)) if len(dr) else None, flags=flag_summary(lt.flags),
                               note="depth_ratio = |깊이A(MoGe) − 깊이B(손 크기)| / 깊이A — 교차 확인용, 정답 아님")
    rep["leg_traj"] = {k: v for k, v in lt.info.items() if k != "config"}
    plan = Planner(lay, RobotCfg()).plan(lt) if not lt.info["excluded_reasons"] else dict(excluded_reasons=lt.info["excluded_reasons"], usable=False)
    rep["plan"] = dict(usable=plan.get("usable"), excluded_reasons=plan.get("excluded_reasons"), summary=plan.get("summary"))
    ep = (take.meta.get("take_id") if take else os.path.basename(os.path.dirname(os.path.abspath(a.human_data))))
    attrs = dict(source_type=a.source_type, source_id=ep, take_id=ep, split_group=(take.meta.get("split_group") if take else None),
                 product=(take.meta.get("product") if take else None), calibration=calib.mode, layout=lay.name, layout_measured=lay.measured,
                 human_data=a.human_data, obs_source="planned_kinematic")
    save_episode(os.path.join(out, f"ep_{ep}.npz"), ep, plan, attrs)
    json.dump(rep, open(os.path.join(out, "report.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)
    print(json.dumps(dict(hand_quality=rep["hand_quality"], excluded=plan.get("excluded_reasons"), usable=plan.get("usable")), ensure_ascii=False, indent=1, default=float))


if __name__ == "__main__":
    main()
