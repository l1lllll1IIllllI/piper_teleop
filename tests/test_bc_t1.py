"""T1 BC 구성 요소 단위 검증 (casil/policies/bc.py).

  python tests/test_bc_t1.py [datasets/processed/smoke_v2.h5]
1) 이력 쌓기: [t, t−s, …], 시작 전은 0 번 프레임
2) schema 1.0 파일(행동 한 칸 늦음)은 거부
3) 실시간 관측 특징 == 기록 특징 (같은 seed 리셋 직후)
4) 기록된 행동을 apply_action 으로 넣으면 서보 명령이 기록값과 같음
"""
import os, sys
import numpy as np
import h5py
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from casil.policies.bc import stack_history, ChunkDataset, frame_features, action_targets, live_frame, apply_action, ARM_OF


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "datasets", "processed", "smoke_v2.h5")
    checks = {}
    F = np.arange(10, dtype=np.float32)[:, None]
    H = stack_history(F, 3, 2)
    checks["이력 쌓기"] = H[5].tolist() == [5, 3, 1] and H[1].tolist() == [1, 0, 0]
    try:
        ChunkDataset(os.path.join(ROOT, "datasets", "processed", "bimanual_v1.h5"), "train")
        checks["schema 1.0 거부"] = False
    except ValueError:
        checks["schema 1.0 거부"] = True
    from casil.tasks.t1_twist_leg import T1Task, T1Config
    from casil.envs.bimanual_utter import BimanualUtterEnv, SceneSpec
    with h5py.File(path, "r") as f:
        ep = next(k for k, g in f["episodes"].items() if g.attrs["source_type"] == "sim_expert")
        g = f["episodes"][ep]
        seed = int(g.attrs["source_id"].replace("t1_seed", ""))
        o = {k: v[:] for k, v in g["observations"].items() if isinstance(v, h5py.Dataset)}
        a = {k: v[:] for k, v in g["actions"].items()}
    task = T1Task(T1Config(mode="full"), env=BimanualUtterEnv(scene=SceneSpec(gripper_force=20.0)))
    task.reset(seed)
    lf = frame_features(live_frame(task))[0]
    checks["실시간 특징 == 기록 특징"] = bool(np.abs(lf - frame_features(o)[0]).max() < 1e-5)
    A = action_targets(o, a)
    q_now = {s: task.env.data.qpos[task.env.qadr[arm]].copy() for s, arm in ARM_OF.items()}
    apply_action(task.env, A[0], q_now)
    task.env.step(1)
    env = task.env
    ctrl = np.r_[env.data.ctrl[env.act["L"]], env.data.ctrl[env.act["R"]]]
    checks["apply_action 서보 명령 == 기록"] = bool(np.abs(ctrl - np.r_[a["left_arm_ctrl"][0], a["right_arm_ctrl"][0]]).max() < 1e-4)
    bad = 0
    for k, v in checks.items():
        print(("PASS " if v else "FAIL ") + k); bad += not v
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
