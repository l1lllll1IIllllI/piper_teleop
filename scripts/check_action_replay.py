"""행동 표현 검증: 데이터셋(schema 1.1)에 기록된 서보 명령·그리퍼 목표만 열린 고리로 다시 넣어 같은 seed 에피소드를 재현하는가.
BC 가 배울 행동 층(ctrl, 적분 0 고정)이 전문가 결과를 담는지 확인 — 재현이 안 되면 정책 학습 이전에 표현이 틀린 것.

  python scripts/check_action_replay.py datasets/processed/smoke_v2.h5
"""
import sys
from pathlib import Path
import numpy as np
import h5py
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from casil.tasks.t1_twist_leg import T1Task, T1Config, success_of
from casil.envs.bimanual_utter import BimanualUtterEnv, SceneSpec
from casil.policies.bc import apply_action, ARM_OF


def main():
    path = sys.argv[1]
    bad = 0
    with h5py.File(path, "r") as f:
        for ep_id, g in f["episodes"].items():
            if g.attrs["source_type"] != "sim_expert":
                continue
            seed = int(g.attrs["source_id"].replace("t1_seed", ""))
            task = T1Task(T1Config(mode="full"), env=BimanualUtterEnv(scene=SceneSpec(gripper_force=float(g.attrs["gripper_force_N"]))))
            task.reset(seed)
            o, a = g["observations"], g["actions"]
            q_rec = {s: o[f"{s}_joint_position"][:] for s in ARM_OF}
            A = np.concatenate([a["left_arm_ctrl"][:] - q_rec["left"], a["right_arm_ctrl"][:] - q_rec["right"],
                                a["left_gripper_action"][:][:, None], a["right_gripper_action"][:][:, None]], 1)
            err = []
            for t in range(len(A)):
                q_now = {s: task.env.data.qpos[task.env.qadr[arm]].copy() for s, arm in ARM_OF.items()}
                err.append(max(np.abs(q_now[s] - q_rec[s][t]).max() for s in ARM_OF))
                apply_action(task.env, A[t] + np.r_[q_rec["left"][t] - q_now["left"], q_rec["right"][t] - q_now["right"], 0, 0], q_now)
                task.env.step(20)
            ok = success_of("full", {}, task.metrics())
            rec_ok = str(g.attrs["success"]) == "true"
            same = ok == rec_ok
            bad += not same
            print(f"{ep_id}: 기록 success={rec_ok} 재생 success={ok} 관절 오차 최대 {np.max(err):.2e} rad  {'일치' if same else '불일치'}")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
