"""Phase 4: 양팔 Piper 모방학습 데이터셋 생성 → datasets/processed/<이름>.h5 (+ split.json, validation.json)

  python scripts/build_dataset.py --name bimanual_v1 --t1_train 40 --t1_val 10
소스
1) sim_expert: T1(다리 넣고 조이기, full) 스크립트 전문가를 시뮬레이션에서 실행하며 기록. success = 시뮬레이션 물리 판정(잠김 & 무손상).
   seed: train 200000+, val 400000+ (평가에 쓴 100000–100049 와 겹치지 않음). 실패 에피소드도 success=false 로 보관.
2) video_retarget: exp003 리타게팅 결과(trajectory.npz)를 같은 환경 서보로 재생하며 기록. 영상 추정 목표는 targets/ 에 따로,
   success='unverified' (물체·조립 판정 없음 — 성공 시연으로 쓰지 않음).
분할: source_id 단위(시뮬레이션 = seed, 영상 = 원본 영상). test = 사용자 촬영 영상 전용으로 비워 둠.
"""
import argparse, json, os, sys, time
from multiprocessing import Pool
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
ALIGN = "obs_t -> action over [t, t+dt)"
sys.path.insert(0, str(ROOT))

VIDEO_SOURCES = {   # 결과 폴더 → (source_id, split, task, license)
    "experiments/exp003_piper_retargeting/ikea_lack_side_0007": ("ikea_asm/Lack_Side_Table/0007_black_table_02_01_2019_08_16_13_18/dev3", "train",
                                                                 "IKEA Lack side table leg attach (human video)", "CC BY-NC 4.0"),
    "experiments/exp003_piper_retargeting/egoinfinity_example": ("egoinfinity/-QALmP1nHtM_678.2_682.2", "val",
                                                                 "Action100M clip (human bimanual, non-IKEA)", "FAIR Noncommercial Research License v1"),
}


def record_t1(args):
    seed, split, grip, img, extra = args
    from casil.tasks.t1_twist_leg import T1Task, T1Config, ScriptedTwister, run_episode, PHASES
    from casil.envs.bimanual_utter import BimanualUtterEnv, SceneSpec
    from casil.datasets.recorder import EnvRecorder
    task = T1Task(T1Config(mode="full"), env=BimanualUtterEnv(scene=SceneSpec(gripper_force=grip)))
    expert = ScriptedTwister(tight_extra_deg=extra)
    rec = None
    orig_reset = task.reset

    def reset_and_record(s):
        nonlocal rec
        o = orig_reset(s)                       # 초기화(0.3 s 안정화) 이후부터 기록
        rec = EnvRecorder(task.env, every_steps=20, object_body=f"leg{task.cfg.leg}", img_hw=(96, 128) if img else None,
                          extra_obs=lambda: dict(task_hole_est=task.info["hole_est"]), label_fn=lambda: dict(expert_phase=expert.label))
        return o
    task.reset = reset_and_record
    r = run_episode(seed, task=task, expert=expert)
    t, obs, act, coll, imgs = rec.episode(); labels = rec.labels(); rec.detach()
    T = len(t)
    validity = dict(left_input_valid=np.ones(T, bool), right_input_valid=np.ones(T, bool), left_ik_ok=np.ones(T, bool),
                    right_ik_ok=np.ones(T, bool), collision_free=coll)
    attrs = dict(source_type="sim_expert", source_id=f"t1_seed{seed}", split=split, task="T1 full: insert + tighten one UTTER leg (sim)",
                 fps=50.0, action_alignment=ALIGN, success="true" if r["success"] else "false",
                 success_basis="시뮬레이션 물리 판정: 나사 잠김(weld) & 손상 없음 (casil.tasks.t1_twist_leg.success_of)",
                 object_pose_source="sim_state(privileged): leg body pose", gripper_force_N=grip, expert_tight_extra_deg=extra,
                 calibration=dict(note="시뮬레이션 — 카메라/로봇 보정 불필요"), episode_metrics={k: r.get(k) for k in ("t_engaged", "t_locked", "regrasps", "damaged", "phase")})
    attrs["label_names"] = dict(expert_phase=list(PHASES))
    return f"sim_t1_{seed}", t, obs, act, validity, attrs, imgs, None, labels


def record_video(res_dir, img=True):
    import mujoco
    from casil.retarget.piper import PiperRetargeter
    from casil.datasets.recorder import EnvRecorder
    res_dir = ROOT / res_dir
    z = np.load(res_dir / "trajectory.npz", allow_pickle=True)
    cfg = json.loads((res_dir / "config_used.json").read_text(encoding="utf-8"))
    rt = PiperRetargeter(cfg); env = rt.env; m, d = env.model, env.data
    fps = float(z["fps"]); steps = int(round(1.0 / fps / m.opt.timestep))
    q = {"left": z["q_left"], "right": z["q_right"]}; g = {"left": z["grip_left"], "right": z["grip_right"]}
    for s, a in rt.side_arm.items():
        d.qpos[env.qadr[a]] = q[s][0]
    mujoco.mj_forward(m, d)
    rec = EnvRecorder(env, every_steps=steps, img_hw=(96, 128) if img else None)
    for k in range(len(q["left"])):
        for s, a in rt.side_arm.items():
            gr = g[s][k]
            env.set_target(a, q[s][k], grip=None if np.isnan(gr) else float(gr), integrate=True)
        env.step(steps)
    t, obs, act, coll, imgs = rec.episode(); rec.detach()
    sid, split, task, lic = VIDEO_SOURCES[str(Path(res_dir).relative_to(ROOT)).replace("\\", "/")]
    validity = dict(left_input_valid=z["input_valid_left"].astype(bool), right_input_valid=z["input_valid_right"].astype(bool),
                    left_ik_ok=z["ik_ok_left"].astype(bool), right_ik_ok=z["ik_ok_right"].astype(bool), collision_free=coll)
    targets = dict(left_ee_target_pos=z["target_pos_left"], right_ee_target_pos=z["target_pos_right"],
                   left_ee_target_R=z["target_R_left"], right_ee_target_R=z["target_R_right"])
    attrs = dict(source_type="video_retarget", source_id=sid, split=split, task=task, fps=fps, action_alignment=ALIGN, success="unverified",
                 success_basis="물체·조립 상태를 판정할 수 없음 (손 궤적만 리타게팅) — 성공 시연으로 사용 금지",
                 object_pose_source="missing", data_license=lic,
                 calibration=dict(cam_to_world_R=z["cam_to_world_R"].tolist(), cam_ref_point=z["cam_ref_point"].tolist(),
                                  world_ref_point=z["world_ref_point"].tolist(), scale=float(z["scale"]),
                                  note="가정 기반 변환(중력 + 사람이 카메라를 마주 봄) — 실제 외부 보정 아님"),
                 retarget_dir=str(Path(res_dir).relative_to(ROOT)).replace("\\", "/"))
    return f"video_{Path(res_dir).name}", t, obs, act, validity, attrs, imgs, targets, None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", default="bimanual_v1")
    ap.add_argument("--t1_train", type=int, default=40)
    ap.add_argument("--t1_val", type=int, default=10)
    ap.add_argument("--grip", type=float, default=20.0)
    ap.add_argument("--procs", type=int, default=12)
    ap.add_argument("--extra_deg", type=float, default=0.0, help="전문가 조임 감지 후 추가 회전 (v4: 6, dev seed 0–99 선택)")
    ap.add_argument("--no_images", action="store_true", help="렌더 이미지 생략 (상태 기반 정책용, 파일 크기 절감)")
    a = ap.parse_args()
    from casil.datasets.bimanual_h5 import open_dataset, write_episode, validate
    out = ROOT / "datasets" / "processed" / f"{a.name}.h5"
    out.parent.mkdir(parents=True, exist_ok=True)
    if out.exists():
        sys.exit(f"이미 존재 (덮어쓰지 않음): {out}")
    w0 = time.time()
    img = not a.no_images
    jobs = [(200000 + i, "train", a.grip, img, a.extra_deg) for i in range(a.t1_train)] + [(400000 + i, "val", a.grip, img, a.extra_deg) for i in range(a.t1_val)]
    with Pool(a.procs) as p:
        sim_eps = p.map(record_t1, jobs)
    vid_eps = [record_video(r, img) for r in VIDEO_SOURCES]
    f = open_dataset(out, "w")
    f.attrs["builder"] = "scripts/build_dataset.py"
    f.attrs["test_split_note"] = "test = 사용자 촬영 IKEA 영상 전용 (현재 없음 — 생성하지 않음)"
    for ep_id, t, obs, act, val, attrs, imgs, tg, lab in sim_eps + vid_eps:
        write_episode(f, ep_id, t, obs, act, val, attrs, targets=tg, images=imgs, labels=lab)
    f.close()
    rep = validate(out)
    split = {}
    for ep_id, t, obs, act, val, attrs, imgs, tg, lab in sim_eps + vid_eps:
        split.setdefault(attrs["split"], []).append(dict(episode=ep_id, source_id=attrs["source_id"], source_type=attrs["source_type"],
                                                         success=attrs["success"], steps=len(t)))
    (out.parent / f"{a.name}_split.json").write_text(json.dumps(split, ensure_ascii=False, indent=1), encoding="utf-8")
    (out.parent / f"{a.name}_validation.json").write_text(json.dumps(rep, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps(dict(file=str(out), size_MB=round(out.stat().st_size / 1e6, 1), wall_s=round(time.time() - w0, 1),
                          errors=rep["errors"][:10], n_warnings=len(rep["warnings"]), summary=rep["summary"]), ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
