"""exp002: 사람 IKEA 조립 RGB 영상 → 양손 3D 궤적 추출(MediaPipe + MoGe-2) → 시각화 → (정답이 있으면) 정량 평가 → EgoInfinity 클립 형식 저장.

  python scripts/process_ikea_video.py --video <scan_video.avi> --intrinsics <ColorIns.txt> --pose_gt <.../dev3> --out experiments/exp002_ikea_video/<이름>
출력: human_data.npz (프레임별 timestamp, 양손 21 관절 3D, 손목 자세, 신뢰도, 결측 플래그; object_pose·contact 는 미구현=missing),
      clip/ (hand_joints.bin, hand_meta.json, scene.json, rgb.mp4 — scripts/retarget_to_piper.py 입력), overlay.mp4, traj3d.png, timeline.png,
      metrics.json (프록시 지표 + 정답 대비 지표 분리), run_info.json
이 영상은 개발(조정)용 — 사용자 촬영 영상 평가(held-out)와 섞지 않는다.
"""
import argparse, json, sys, time, platform, glob, os
from pathlib import Path
import numpy as np
import cv2
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from casil.video.hand_extract import HandExtractor, ExtractConfig
from casil.retarget.piper import RETARGET_DIR

BONES = [(0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8), (0, 9), (9, 10), (10, 11), (11, 12),
         (0, 13), (13, 14), (14, 15), (15, 16), (0, 17), (17, 18), (18, 19), (19, 20)]


def wrist_frames(J, side):
    """공식 EgoInfinity clip_io 와 같은 손목 자세 정의 (y 손가락, x 옆, z 손바닥 법선)."""
    if str(RETARGET_DIR) not in sys.path:
        sys.path.insert(0, str(RETARGET_DIR))
    from utils.clip_io import _joints_to_wrist_pose
    out = np.full((len(J), 7), np.nan)
    for t in range(len(J)):
        if np.isfinite(J[t]).all():
            p = _joints_to_wrist_pose(J[t].astype(np.float32), side)
            if p is not None:
                out[t] = p
    return out


def load_gt(pose_dir):
    gt = {}
    for f in sorted(glob.glob(os.path.join(pose_dir, "pose2d", "*.json"))):
        fr = int(Path(f).stem)
        d2 = json.load(open(f, encoding="utf-8"))
        f3 = os.path.join(pose_dir, "pose3d", Path(f).name)
        p3 = None
        if os.path.exists(f3):
            v = np.array(json.load(open(f3, encoding="utf-8"))["pose_keypoints_3d"]).reshape(-1, 4)
            p3 = {"left": v[9, :3] / 100.0 if v[9, 2] > 0 else None, "right": v[10, :3] / 100.0 if v[10, 2] > 0 else None}   # cm → m, COCO 9/10 = 왼/오 손목
        gt[fr] = dict(uv={"left": np.array(d2["left wrist"]["position"], float), "right": np.array(d2["right wrist"]["position"], float)},
                      conf={"left": d2["left wrist"]["confidence"], "right": d2["right wrist"]["confidence"]}, p3=p3)
    return gt


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--video", required=True)
    ap.add_argument("--intrinsics", default=None, help="IKEA ASM ColorIns.txt (fx fy cx cy 순서 첫 4 줄)")
    ap.add_argument("--pose_gt", default=None, help="IKEA ASM pose 어노테이션 dev 폴더 (pose2d/, pose3d/)")
    ap.add_argument("--out", required=True)
    ap.add_argument("--start", type=float, default=0.0)
    ap.add_argument("--dur", type=float, default=None)
    ap.add_argument("--stride", type=int, default=2)
    ap.add_argument("--mirrored", action="store_true", help="MediaPipe 좌우 라벨 반전")
    a = ap.parse_args()
    out_dir = Path(a.out); (out_dir / "clip").mkdir(parents=True, exist_ok=True)
    K = None
    if a.intrinsics:
        v = [float(x) for x in Path(a.intrinsics).read_text().split()[:4]]
        K = dict(fx=v[0], fy=v[1], cx=v[2], cy=v[3])
    cfg = ExtractConfig(stride=a.stride, handedness_mirrored=a.mirrored)
    t0 = time.time()
    ex = HandExtractor(cfg, intrinsics=K)
    res = ex.run(a.video, start_s=a.start, dur_s=a.dur, progress=lambda k, T: print(f"  {k}/{T}", flush=True) if k % 100 == 0 else None)
    wall = time.time() - t0
    T = res["T"]
    up = np.mean(res["up"], 0) if res["up"] else np.array([0, -1.0, 0]); up /= np.linalg.norm(up)
    wrist = {s: wrist_frames(res["joints"][s], s) for s in ("left", "right")}
    valid = {s: np.isfinite(res["joints"][s][:, 0, 0]) for s in ("left", "right")}
    # ---- human_data
    np.savez(out_dir / "human_data.npz", timestamp=res["t"], frame_index=res["frames"],
             left_hand_3d=res["joints"]["left"], right_hand_3d=res["joints"]["right"],
             left_hand_pose7=wrist["left"], right_hand_pose7=wrist["right"],
             left_uv=res["uv"]["left"], right_uv=res["uv"]["right"],
             left_conf=res["score"]["left"], right_conf=res["score"]["right"],
             left_valid=valid["left"], right_valid=valid["right"],
             depth_A_left=res["depth_A"]["left"], depth_A_right=res["depth_A"]["right"],
             depth_B_left=res["depth_B"]["left"], depth_B_right=res["depth_B"]["right"],
             object_pose=np.full((T, 7), np.nan), left_contact=np.full(T, np.nan), right_contact=np.full(T, np.nan),
             missing_fields=np.array(["object_pose", "left_contact", "right_contact"]), camera_K=np.array([res["K"][k] for k in ("fx", "fy", "cx", "cy")]),
             gravity_up_cam=up, roi=np.array(res["roi"]))
    # ---- EgoInfinity 클립 형식 (Piper 리타게팅 입력)
    J = np.stack([res["joints"]["left"], res["joints"]["right"]], 1).astype(np.float32)          # (T, 2, 21, 3), NaN = 없음
    J.tofile(out_dir / "clip" / "hand_joints.bin")
    meta = dict(n_frames=T, max_hands=2, n_hands_per_frame=[int(valid["left"][t]) + int(valid["right"][t]) for t in range(T)],
                is_right_per_frame=[[False if valid["left"][t] else None, True if valid["right"][t] else None] for t in range(T)],
                joints_dtype="float32", joints_shape=[T, 2, 21, 3], nan_means_absent=True, source="casil MediaPipe+MoGe-2 baseline")
    (out_dir / "clip" / "hand_meta.json").write_text(json.dumps(meta), encoding="utf-8")
    W, H = res["size"]
    # id 는 공식 clip_io 가 '영상id_시작초_끝초' 로 파싱하므로 그 형식을 따름
    scene = dict(id=f"{Path(a.out).name.replace('_', '-')}_{res['t'][0]:.1f}_{res['t'][-1]:.1f}", fps=res["fps"], camera=dict(focal=res["K"]["fx"], cx=res["K"]["cx"], cy=res["K"]["cy"], width=W, height=H,
                 gravity_up=up.tolist()), _note="gravity_up 은 MoGe 점군의 수평면 법선 추정 (정답 아님)", _license="IKEA ASM: CC BY-NC 4.0")
    (out_dir / "clip" / "scene.json").write_text(json.dumps(scene, ensure_ascii=False, indent=1), encoding="utf-8")
    # ---- 오버레이 영상 (+ 클립 배경 rgb.mp4)
    cap = cv2.VideoCapture(a.video)
    vw_o = cv2.VideoWriter(str(out_dir / "overlay.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), res["fps"], (W // 2, H // 2))
    vw_c = cv2.VideoWriter(str(out_dir / "clip" / "rgb.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), res["fps"], (W // 2, H // 2))
    x0, y0, x1, y1 = res["roi"]
    for k, fr in enumerate(res["frames"]):
        cap.set(cv2.CAP_PROP_POS_FRAMES, int(fr)); ok, img = cap.read()
        if not ok:
            break
        vw_c.write(cv2.resize(img, (W // 2, H // 2)))
        cv2.rectangle(img, (x0, y0), (x1, y1), (128, 128, 128), 2)
        for s, col in (("left", (0, 220, 0)), ("right", (0, 140, 255))):
            if valid[s][k]:
                uv = res["uv"][s][k].astype(int)
                for p_, q_ in BONES:
                    cv2.line(img, tuple(uv[p_]), tuple(uv[q_]), col, 3)
                cv2.putText(img, f"{s[0].upper()} {res['score'][s][k]:.2f} z={res['depth_A'][s][k]:.2f}m", tuple(uv[0] + [10, 25]),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.9, col, 2)
            else:
                cv2.putText(img, f"{s}: MISSING", (20, 50 if s == "left" else 90), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 0, 255), 3)
        cv2.putText(img, f"t={res['t'][k]:.2f}s frame {fr}", (20, H - 30), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2)
        vw_o.write(cv2.resize(img, (W // 2, H // 2)))
    vw_o.release(); vw_c.release(); cap.release()
    # ---- 지표
    tt = res["t"]
    proxy = {}
    for s in ("left", "right"):
        P = res["joints"][s][:, 0]
        acc = np.diff(P, n=2, axis=0) * res["fps"] ** 2
        proxy[s] = dict(coverage=float(valid[s].mean()), conf_mean=float(np.nanmean(res["score"][s])) if valid[s].any() else None,
                        depth_A_vs_B_median_abs_m=float(np.nanmedian(np.abs(res["depth_A"][s] - res["depth_B"][s]))) if valid[s].any() else None,
                        reproj_A_median_px=float(np.nanmedian(res["reproj_A"][s])) if valid[s].any() else None,
                        wrist_acc_median_m_s2=float(np.nanmedian(np.linalg.norm(acc, axis=1))) if np.isfinite(acc).any() else None,
                        label_corrections=int(res["label_fixed"][s].sum()))
    metrics = dict(n_frames=T, fps=res["fps"], proxy=proxy, gravity_plane_inlier_frac=float(np.mean(res["plane_frac"])) if res["plane_frac"] else None,
                   proxy_note="정답 없이 계산한 프록시 지표 (정확도 아님)")
    if a.pose_gt:
        gt = load_gt(a.pose_gt)
        rows = []
        fidx = {int(f): k for k, f in enumerate(res["frames"])}
        for fr, g in gt.items():
            k = fidx.get(fr)
            if k is None:
                continue
            r = dict(frame=fr)
            for s in ("left", "right"):
                r[f"{s}_detected"] = bool(valid[s][k])
                if valid[s][k]:
                    r[f"{s}_err2d_px"] = float(np.linalg.norm(res["uv"][s][k][0] - g["uv"][s]))
                    other = "right" if s == "left" else "left"
                    r[f"{s}_closer_to_swapped_gt"] = bool(np.linalg.norm(res["uv"][s][k][0] - g["uv"][other]) < r[f"{s}_err2d_px"])
                    if g["p3"] and g["p3"][s] is not None:
                        r[f"{s}_err3d_A_m"] = float(np.linalg.norm(res["joints"][s][k][0] - g["p3"][s]))
                        dB = res["depth_B"][s][k]; ray = res["joints"][s][k][0] / res["joints"][s][k][0][2]
                        r[f"{s}_err3d_B_m"] = float(np.linalg.norm(ray * dB - g["p3"][s]))
                        r[f"{s}_err_depth_A_m"] = float(res["joints"][s][k][0][2] - g["p3"][s][2])
            rows.append(r)
        def agg(key):
            v = [r[key] for r in rows if key in r]
            return dict(n=len(v), median=float(np.median(v)), mean=float(np.mean(v)), p90=float(np.percentile(v, 90))) if v else None
        metrics["vs_gt"] = dict(n_gt_frames=len(rows), gt_note="IKEA ASM 수작업 2D 몸 관절의 손목(50 프레임 간격) + 3D 손목(cm→m, dev3 카메라 좌표)",
                                **{f"{s}_{m}": agg(f"{s}_{m}") for s in ("left", "right") for m in ("err2d_px", "err3d_A_m", "err3d_B_m", "err_depth_A_m")},
                                **{f"{s}_detect_rate": float(np.mean([r[f'{s}_detected'] for r in rows])) for s in ("left", "right")},
                                **{f"{s}_label_swapped_rate": float(np.mean([r[f'{s}_closer_to_swapped_gt'] for r in rows if f'{s}_closer_to_swapped_gt' in r]))
                                   if any(f'{s}_closer_to_swapped_gt' in r for r in rows) else None for s in ("left", "right")})
        (out_dir / "gt_rows.json").write_text(json.dumps(rows, indent=1), encoding="utf-8")
    (out_dir / "metrics.json").write_text(json.dumps(metrics, ensure_ascii=False, indent=1), encoding="utf-8")   # 그래프 실패해도 지표 보존
    # ---- 그래프
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams["font.family"] = "Malgun Gothic"; plt.rcParams["axes.unicode_minus"] = False
    fig = plt.figure(figsize=(13, 8))
    ax = fig.add_subplot(2, 2, 1, projection="3d")
    for s, c in (("left", "g"), ("right", "tab:orange")):
        P = res["joints"][s][:, 0]; ax.plot(P[:, 0], P[:, 2], -P[:, 1], c, lw=1, label=f"{s} 손목")
    ax.set_xlabel("x"); ax.set_ylabel("z(깊이)"); ax.set_zlabel("-y(위)"); ax.set_title("손목 3D 궤적 (카메라 좌표, m)"); ax.legend(fontsize=7)
    for i, (key, lab) in enumerate((("score", "MediaPipe 신뢰도"), ("depth_A", "손목 깊이 A(MoGe) m"))):
        axx = fig.add_subplot(2, 2, 2 + i)
        for s, c in (("left", "g"), ("right", "tab:orange")):
            axx.plot(tt, res[key][s], c, lw=1, label=s)
            if key == "depth_A":
                axx.plot(tt, res["depth_B"][s], c, lw=0.8, ls="--", label=f"{s} 깊이 B(손 크기)")
        miss = ~valid["left"] | ~valid["right"]
        axx.fill_between(tt, *axx.get_ylim(), where=miss, color="red", alpha=0.08, label="한 손 이상 결측")
        axx.set_title(lab); axx.legend(fontsize=7)
    if a.pose_gt:
        axg = fig.add_subplot(2, 2, 4)
        for s, c in (("left", "g"), ("right", "tab:orange")):
            fr_ = [r["frame"] / res["src_fps"] for r in rows if f"{s}_err3d_A_m" in r]
            axg.plot(fr_, [r[f"{s}_err3d_A_m"] * 100 for r in rows if f"{s}_err3d_A_m" in r], "o-", color=c, ms=3, label=f"{s} 3D 손목 오차 A (cm)")
        axg.set_title("정답 대비 손목 3D 오차"); axg.legend(fontsize=7); axg.set_xlabel("s")
    fig.tight_layout(); fig.savefig(out_dir / "traj3d_timeline.png", dpi=110); plt.close(fig)
    import torch, mujoco, mediapipe
    info = dict(experiment_id="exp002_ikea_video", video=a.video, intrinsics=a.intrinsics, pose_gt=a.pose_gt, split="dev (조정용, held-out 아님)",
                time=time.strftime("%Y-%m-%dT%H:%M:%S"), wall_s=round(wall, 1), roi=res["roi"], extract_config=cfg.__dict__,
                models=dict(hand="MediaPipe hand_landmarker.task (float16 latest)", depth="MoGe-2 ViT-L Ruicheng/moge-2-vitl-normal"),
                env=dict(os=platform.platform(), python=platform.python_version(), torch=torch.__version__, mediapipe=mediapipe.__version__,
                         gpu=torch.cuda.get_device_name(0) if torch.cuda.is_available() else None), git_commit=None, command=" ".join(sys.argv))
    (out_dir / "run_info.json").write_text(json.dumps(info, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
    (out_dir / "metrics.json").write_text(json.dumps(metrics, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps(metrics, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
