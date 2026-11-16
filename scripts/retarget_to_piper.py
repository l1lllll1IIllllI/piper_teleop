"""exp003: 사람 손 3D 궤적 클립(EgoInfinity 형식) → Piper 양팔 리타게팅 → MuJoCo 재생·검사·영상·지표.

  python scripts/retarget_to_piper.py                                    # 공식 예제 클립
  python scripts/retarget_to_piper.py --clip <clip_dir> --out experiments/exp003_piper_retargeting/<이름>
출력: trajectory.npz(관절·그리퍼·목표·성공 플래그), metrics.json, piper_sim.mp4, compare.mp4(입력 위 손 관절 투영 | Piper),
      traj_plot.png, config_used.json, run_info.json
"""
import argparse, json, os, sys, time, platform
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import mujoco, imageio, cv2
from casil.retarget.piper import (PiperRetargeter, load_clip, summarize, RETARGET_DIR)

DEFAULT_CLIP = RETARGET_DIR / "examples" / "-QALmP1nHtM_678.2_682.2"
BONES = [(0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8), (0, 9), (9, 10), (10, 11), (11, 12),
         (0, 13), (13, 14), (14, 15), (15, 16), (0, 17), (17, 18), (18, 19), (19, 20)]


def overlay(frame, clip, cam, t):
    img = frame.copy()
    f, cx, cy = cam["focal"], cam["cx"], cam["cy"]
    for side, col in (("left", (0, 220, 0)), ("right", (230, 120, 0))):
        J = clip["joints"][side][t]
        if np.isnan(J[0, 0]):
            cv2.putText(img, f"{side}: missing", (10, 20 if side == "left" else 40), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 1)
            continue
        uv = np.stack([f * J[:, 0] / J[:, 2] + cx, f * J[:, 1] / J[:, 2] + cy], 1).astype(int)
        for a, b in BONES:
            cv2.line(img, tuple(uv[a]), tuple(uv[b]), col, 2)
        cv2.putText(img, "L" if side == "left" else "R", tuple(uv[0] + [5, -5]), cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
    cv2.putText(img, f"human (input) t={t}", (10, img.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    return img


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--clip", default=str(DEFAULT_CLIP))
    ap.add_argument("--config", default=str(ROOT / "configs" / "retarget_piper.json"))
    ap.add_argument("--out", default=str(ROOT / "experiments" / "exp003_piper_retargeting" / "egoinfinity_example"))
    a = ap.parse_args()
    out_dir = Path(a.out); out_dir.mkdir(parents=True, exist_ok=True)
    cfg = json.loads(Path(a.config).read_text(encoding="utf-8"))
    (out_dir / "config_used.json").write_text(json.dumps(cfg, ensure_ascii=False, indent=1), encoding="utf-8")
    scene = json.loads((Path(a.clip) / "scene.json").read_text(encoding="utf-8"))
    t0 = time.time()
    clip = load_clip(a.clip)
    rt = PiperRetargeter(cfg)
    fr, out = rt.retarget(clip)
    t_ik = time.time() - t0
    kin = rt.kinematic_checks(out, clip["fps"])
    # ---- 동역학 재생 + 렌더
    env = rt.env
    rend = mujoco.Renderer(env.model, 480, 640)
    camv = mujoco.MjvCamera(); camv.lookat[:] = cfg["frame"]["workspace_center_m"]; camv.distance, camv.azimuth, camv.elevation = 1.3, 200, -25
    sim_frames = []

    def render(t):
        rend.update_scene(env.data, camera=camv)
        sim_frames.append(rend.render().copy())
    track = rt.dynamic_replay(out, clip["fps"], render=render)
    res = summarize(out, kin, track, clip["fps"])
    # ---- 저장
    np.savez(out_dir / "trajectory.npz",
             q_left=out["left"]["q"], q_right=out["right"]["q"], grip_left=out["left"]["grip"], grip_right=out["right"]["grip"],
             ik_ok_left=out["left"]["ok"], ik_ok_right=out["right"]["ok"], input_valid_left=out["left"]["valid_in"],
             input_valid_right=out["right"]["valid_in"], target_pos_left=out["left"]["target_pos"], target_pos_right=out["right"]["target_pos"],
             target_R_left=out["left"]["target_R"], target_R_right=out["right"]["target_R"],
             cam_to_world_R=fr.R, cam_ref_point=fr.c_cam, world_ref_point=fr.w0, scale=fr.scale, fps=clip["fps"],
             joint_names=np.array([f"joint{i}" for i in range(1, 7)]), clip_id=clip["clip_id"])
    imageio.mimsave(out_dir / "piper_sim.mp4", sim_frames, fps=clip["fps"])
    depth = None
    vp = Path(a.clip) / "depth.mp4"
    if not vp.exists() and (Path(a.clip) / "rgb.mp4").exists():
        vp = Path(a.clip) / "rgb.mp4"                     # 우리 추출기 클립은 RGB 배경 (해상도 절반 → 오버레이 좌표도 절반)
        scene["camera"] = dict(scene["camera"], focal=scene["camera"]["focal"] / 2, cx=scene["camera"]["cx"] / 2, cy=scene["camera"]["cy"] / 2)
    if vp.exists():                      # imageio 리더는 이 파일에서 MemoryError (2026-10-28) → OpenCV 로 읽음
        cap = cv2.VideoCapture(str(vp)); depth = []
        while True:
            okf, fr_ = cap.read()
            if not okf:
                break
            depth.append(cv2.cvtColor(fr_, cv2.COLOR_BGR2RGB))
        cap.release()
        if not depth:
            print("경고: 입력 영상을 읽지 못해 compare.mp4 를 만들지 않음:", vp)
            depth = None
    else:
        print("경고: 입력 영상 없음 → compare.mp4 생략:", vp)
    if depth is not None:
        comp = []
        for t in range(min(len(depth), clip["n"], len(sim_frames))):
            left = overlay(np.asarray(depth[t])[..., :3], clip, scene["camera"], t)
            right = sim_frames[t].copy()
            okL, okR = out["left"]["ok"][t], out["right"]["ok"][t]
            cv2.putText(right, f"Piper L:{'ok' if okL else 'IK fail'} R:{'ok' if okR else 'IK fail'}", (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2)
            h = right.shape[0]
            left = cv2.resize(left, (int(left.shape[1] * h / left.shape[0]), h))
            comp.append(np.concatenate([left, right], 1))
        imageio.mimsave(out_dir / "compare.mp4", comp, fps=clip["fps"])
    # ---- 그래프
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams["font.family"] = "Malgun Gothic"; plt.rcParams["axes.unicode_minus"] = False
    fig = plt.figure(figsize=(13, 7))
    ax = fig.add_subplot(2, 2, 1, projection="3d")
    for s, c in (("left", "g"), ("right", "tab:orange")):
        p = out[s]["target_pos"]; ax.plot(p[:, 0], p[:, 1], p[:, 2], c, label=f"{s} 목표(사람→로봇)")
    ax.set_title("손목 목표 (로봇 월드, m)"); ax.legend(fontsize=7)
    tt = np.arange(clip["n"]) / clip["fps"]
    for k, s in enumerate(("left", "right")):
        axq = fig.add_subplot(2, 2, 2 + k)
        axq.plot(tt, out[s]["q"]); axq.set_title(f"{s} 팔 관절 (rad), IK 실패 프레임 = 빨간 점")
        bad = ~out[s]["ok"] & out[s]["valid_in"]
        axq.plot(tt[bad], np.zeros(bad.sum()), "r.", ms=6)
    axg = fig.add_subplot(2, 2, 4)
    for s in ("left", "right"):
        axg.plot(tt, out[s]["grip"] * 1e3, label=f"{s} 그리퍼 명령 (mm)")
        axg.plot(tt, track[s] * 1e3, "--", label=f"{s} 시뮬 추종 오차 (mm)")
    axg.legend(fontsize=7); axg.set_xlabel("s")
    fig.tight_layout(); fig.savefig(out_dir / "traj_plot.png", dpi=110); plt.close(fig)
    import torch
    info = dict(experiment_id="exp003_piper_retargeting", clip=str(a.clip), clip_license=scene.get("_license"),
                action=scene.get("action100m_metadata", {}).get("action_brief"), time=time.strftime("%Y-%m-%dT%H:%M:%S"),
                git_commit=None, ik_wall_s=round(t_ik, 1), total_wall_s=round(time.time() - t0, 1),
                env=dict(os=platform.platform(), python=platform.python_version(), torch=torch.__version__, mujoco=mujoco.__version__),
                command=" ".join(sys.argv),
                notes=["카메라→로봇 변환은 '중력 + 사람이 카메라를 마주 봄' 가정 + 작업공간 중심 정렬 (실제 외부 보정 아님)",
                       "물체 정보 없음 → 파지·접촉·조립 지표는 계산하지 않음",
                       "IK 실패 프레임은 직전 성공 자세를 유지(강제 없음)"])
    (out_dir / "run_info.json").write_text(json.dumps(info, ensure_ascii=False, indent=1), encoding="utf-8")
    (out_dir / "metrics.json").write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps(res, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
