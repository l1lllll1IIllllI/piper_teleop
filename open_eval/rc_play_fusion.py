"""
Residual Copilot 환경 (third_party/Residual_Copilot, Isaac Lab) 에서 조작자만 / 조작자 + 우리 명령 융합 을 돌려 성공률을 낸다

그 저장소의 scripts/play.py 의 "pilot-only" 경로와 같은 순서로 환경을 만들고 (같은 과제 등록, 같은 조작자, 성공 기준 180 deg),
copilot 자리에 0 (보조 없음) 또는 open_eval/rc_fusion.residual 이 낸 값을 넣는다. 환경 하나가 episode 하나를 돈다.
그 논문의 copilot (ResidualCopilot, ResidualBC) 도 여기서 돌린다: play.py 와 같은 방법으로 공개 checkpoint 를 불러 같은 반복문에서 성공을 센다.
(play.py --record 는 카메라를 켜는데, 이 PC (RTX 5090, driver 595) 에서는 Isaac Sim 5.1 의 RTX renderer 가 시작하다 죽는다. 물리 계산만 쓰면 돈다.)

실행 (그 저장소의 Python 환경으로, 저장소 폴더에서):
    cd third_party/Residual_Copilot
    export LD_PRELOAD=/lib/x86_64-linux-gnu/libgomp.so.1
    .venv/bin/python ../../open_eval/rc_play_fusion.py --task NutThread --pilot kNNPilot --copilot fusion --num_envs 16 --headless
"""

import argparse
import json
import os
import sys
import time

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--task", required=True, choices=["GearMesh", "PegInsert", "NutThread"])
parser.add_argument("--pilot", required=True, choices=["LaggyPilot", "NoisyPilot", "ExpertPilot", "BCPilot", "kNNPilot", "ResidualPilot"])
parser.add_argument("--copilot", default="none", choices=["none", "fusion", "fusion_fb", "ResidualCopilot", "ResidualBC"],
                    help="none = 조작자만, fusion = 우리 명령 융합 (조작자 목표 자세를 고침), fusion_fb = 거기에 실제 오차 되먹임을 더한 것, "
                         "ResidualCopilot / ResidualBC = 그 논문의 copilot (공개 checkpoint)")
parser.add_argument("--copilot-task", default=None, choices=["GearMesh", "PegInsert", "NutThread"],
                    help="[ResidualCopilot / ResidualBC] 다른 과제에서 학습한 copilot 을 끼운다 (기본: --task 와 같은 과제). 보조를 잘못 골랐을 때를 재는 용도")
parser.add_argument("--num_envs", type=int, default=16)
parser.add_argument("--no_rand", action="store_true", help="무작위화를 끄고 episode 를 순서대로 (play.py 의 --no_rand 와 같음)")
parser.add_argument("--mode", default="split", choices=["split", "joint"])
parser.add_argument("--prior", type=float, default=0.5, help="단계 믿음 (이 환경에는 단계 판단이 없다)")
parser.add_argument("--sigma-h", type=float, nargs=2, default=None, metavar=("M", "DEG"),
                    help="조작자 명령의 불확실도 (위치 m, 방향 deg). 주지 않으면 그 조작자의 teleop 자료에서 구한다 (rc_fusion.pilot_sigma)")
parser.add_argument("--seed", type=int, default=None, help="환경의 seed (같은 값이면 같은 episode 들이 뽑힌다)")
parser.add_argument("--out", default=None, help="결과 json")
parser.add_argument("--trace", default=None, help="step 마다의 상태를 적을 npz (참값으로 본 부품 위치, 돌린 각 등. 확인용)")
parser.add_argument("--trace-full", action="store_true", help="--trace 에 조작자 목표, 실제 손끝, 부품 위치, copilot 이 낸 값 전체를 같이 적음")
parser.add_argument("--replay", default=None, help="다시 그리기용 기록 (npz): 로봇 · 부품의 형상과 step 마다의 자세. open_eval/rc_replay_video.py 가 MuJoCo 로 그린다")
parser.add_argument("--replay-envs", type=int, default=4, help="--replay 에 적을 환경 수 (앞에서부터)")
AppLauncher.add_app_launcher_args(parser)
parser.set_defaults(kit_args="--/log/level=error --/log/fileLogLevel=error --/log/outputStreamLevel=error")
args, hydra_args = parser.parse_known_args()
sys.argv = [sys.argv[0]] + hydra_args
simulation_app = AppLauncher(args).app

import gymnasium as gym                                           # noqa: E402
import numpy as np                                                # noqa: E402
import torch                                                      # noqa: E402
from isaaclab_tasks.utils.hydra import hydra_task_config          # noqa: E402

import residual_copilot                                           # noqa: E402, F401
from residual_copilot.utils.constants import PILOT_NAME_MAP       # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rc_fusion as RC                                            # noqa: E402


def export_shapes(u):
    """
    환경 0 의 로봇 · 부품 형상을 USD 에서 꺼낸다 → {"자산/body 이름": (꼭짓점 (V, 3) body 좌표 m, 삼각형 (F, 3))}, 그리고 자산별 body 이름 목록.
    이 PC 에서는 Isaac Sim 의 renderer 가 죽으므로 (RTX 5090, driver 595), 물리만 돌리고 그림은 밖에서 그리기 위한 것.
    """
    import omni.usd
    from pxr import Usd, UsdGeom

    stage = omni.usd.get_context().get_stage()
    cache = UsdGeom.XformCache()
    assets = {"robot": u._robot, "held": u._held_asset, "fixed": u._fixed_asset}
    for nm in ("small_gear", "large_gear"):
        if hasattr(u, f"_{nm}_asset"):
            assets[nm] = getattr(u, f"_{nm}_asset")
    shapes, bodies = {}, {}
    for an, asset in assets.items():
        names = list(asset.body_names)
        paths = [str(x) for x in asset.root_physx_view.link_paths[0]]
        bodies[an] = names
        for name, lp in zip(names, paths):
            link = stage.GetPrimAtPath(lp)
            M = np.array(cache.GetLocalToWorldTransform(link), dtype=np.float64)        # USD: 행벡터 기준 (world = local @ M)
            Rn = M[:3, :3] / np.linalg.norm(M[:3, :3], axis=1, keepdims=True)           # 크기 조절을 뺀 회전 (물리의 body 자세에는 크기가 없다)
            t = M[3, :3]
            V, F, n0 = [], [], 0
            for prim in Usd.PrimRange(link, Usd.TraverseInstanceProxies()):
                pth = str(prim.GetPath())
                if not prim.IsA(UsdGeom.Mesh) or "collision" in pth.lower():
                    continue
                if any(pth.startswith(o + "/") for o in paths if o != lp and o.startswith(lp + "/")):       # 아래에 달린 다른 body 의 것
                    continue
                img = UsdGeom.Imageable(prim)
                if img.ComputeVisibility() == UsdGeom.Tokens.invisible or img.ComputePurpose() == UsdGeom.Tokens.guide:
                    continue
                mesh = UsdGeom.Mesh(prim)
                pts, cnt, idx = mesh.GetPointsAttr().Get(), mesh.GetFaceVertexCountsAttr().Get(), mesh.GetFaceVertexIndicesAttr().Get()
                if pts is None or cnt is None or idx is None or len(pts) == 0:
                    continue
                pts, cnt, idx = np.array(pts, dtype=np.float64), np.array(cnt), np.array(idx)
                Mm = np.array(cache.GetLocalToWorldTransform(prim), dtype=np.float64)
                pw = (np.c_[pts, np.ones(len(pts))] @ Mm)[:, :3]
                tris, k = [], 0
                for c in cnt:                                   # 다각형 → 삼각형 (부채꼴)
                    for j in range(1, c - 1):
                        tris.append((idx[k], idx[k + j], idx[k + j + 1]))
                    k += c
                if not tris:
                    continue
                V.append((pw - t) @ Rn.T)
                F.append(np.array(tris, dtype=np.int64) + n0)
                n0 += len(pts)
            if V:
                shapes[f"{an}/{name}"] = (np.concatenate(V).astype(np.float32), np.concatenate(F).astype(np.int32))
    return shapes, bodies, assets


def main():
    pilot_type, pilot_model = PILOT_NAME_MAP[args.pilot]
    task_id = f"XArm-{args.task}-Residual"

    @hydra_task_config(task_id, "rl_games_cfg_entry_point")
    def _run(env_cfg, agent_cfg):
        env_cfg.scene.num_envs = args.num_envs
        env_cfg.pilot_model, env_cfg.pilot_type = pilot_model, pilot_type
        if args.seed is not None:
            env_cfg.seed = args.seed
        if args.no_rand:
            env_cfg.dmr.rand_ctrl = False
            env_cfg.dmr.aug_data = False
            env_cfg.vis.order_envs = True
        env = gym.make(task_id, cfg=env_cfg)
        u = env.unwrapped
        u.cfg_task.success_rotation_threshold_deg = 180.0           # play.py 가 평가할 때 쓰는 기준

        P = RC.Params(close_gripper=float(u.cfg_task.close_gripper), sigma_obs=float(u.cfg.dmr.fixed_asset_pos[0]),
                      prior=args.prior, mode=args.mode)
        if args.sigma_h is not None:
            P.sigma_h_pos, P.sigma_h_rot = args.sigma_h[0], np.deg2rad(args.sigma_h[1])
        elif args.copilot in ("fusion", "fusion_fb"):
            from residual_copilot.utils.utils import resolve_hf
            from residual_copilot.xarm_assembly_env.assembly_tasks_cfg import HF_DATA_REPO
            teleop = np.load(resolve_hf(HF_DATA_REPO, u.cfg_task.train_data_path), allow_pickle=True).item()       # 환경이 조작자 모델을 만들 때 읽는 것과 같은 파일
            P.sigma_h_pos, P.sigma_h_rot = RC.pilot_sigma(teleop, P.close_gripper)
            print(f"[fusion] 조작자 명령의 불확실도 (teleop 자료 {len(teleop)} episode): {P.sigma_h_pos * 1e3:.1f} mm, {np.degrees(P.sigma_h_rot):.1f} deg")
        assert tuple(u.cfg.ctrl.pos_action_threshold) == (RC.POS_THRESHOLD,) * 3 and tuple(u.cfg.ctrl.rot_action_threshold) == (RC.ROT_THRESHOLD,) * 3

        N = u.num_envs
        actions = torch.zeros((N, u.cfg.action_space), device=u.device)
        done, success, steps = np.zeros(N, bool), np.zeros(N, bool), np.zeros(N, int)
        p_sum, moved_sum, held_steps = np.zeros(N), np.zeros(N), np.zeros(N, int)
        cpu = lambda x: x.detach().cpu().numpy()
        trace = []
        integ = np.zeros((N, 7)) if args.copilot == "fusion_fb" else None       # 되먹임의 적분값 (환경마다)
        P.dt = float(u.cfg.sim.dt * u.cfg.decimation)

        def snap(p_now=None, res=None):
            """참값으로 본 지금 상태 (확인용): 쥔 부품이 목표에서 옆으로 벗어난 거리, 높이 차, 돌린 각, gripper, 손끝 기울기, 명령 - 실제 손끝"""
            if args.trace is None:
                return
            held, target = u._get_held_target_pos()
            z = torch.stack([1 - 2 * (u.fingertip_midpoint_quat[:, 1] ** 2 + u.fingertip_midpoint_quat[:, 2] ** 2)], dim=-1)       # 손끝 z 축의 세계 z 성분
            row = dict(xy=cpu(torch.linalg.vector_norm(target[:, :2] - held[:, :2], dim=1)), dz=cpu(held[:, 2] - target[:, 2]),
                       rot=cpu(u.cumulative_rotation) if hasattr(u, "cumulative_rotation") else np.zeros(N), grip=cpu(u.gripper[:, 0]),
                       tilt=np.degrees(np.arccos(np.clip(-cpu(z[:, 0]), -1, 1))),
                       lead=cpu(torch.linalg.vector_norm(u.env_actions[:, :3] - u.fingertip_midpoint_pos, dim=1)),
                       base_xy=cpu(torch.linalg.vector_norm(u.base_actions[:, :2] - u.fixed_pos_obs_frame[:, :2], dim=1)),
                       tip_held=cpu(torch.linalg.vector_norm(u.fingertip_midpoint_pos - u.held_pos_obs_frame, dim=1)),
                       p=np.zeros(N) if p_now is None else p_now, res=np.zeros(N) if res is None else res, done=done.copy())
            if args.trace_full:                                    # copilot 이 무엇을 고치는지 보려고: 조작자 목표, 실제 손끝, 부품 위치, 쥔 부품의 기울기
                hz = 1 - 2 * (u.held_quat[:, 1] ** 2 + u.held_quat[:, 2] ** 2)
                row.update(base=cpu(u.base_actions), tip=cpu(u.fingertip_midpoint_pos), tipq=cpu(u.fingertip_midpoint_quat), held=cpu(held),
                           target=cpu(target), held_tilt=np.degrees(np.arccos(np.clip(cpu(hz), -1, 1))), force=cpu(torch.linalg.vector_norm(u.held_asset_force, dim=1)))
            trace.append(row)

        agent = None
        if args.copilot in ("ResidualCopilot", "ResidualBC"):          # 그 논문의 copilot: play.py 의 RL-Games 경로와 같은 순서
            import math
            from isaaclab_rl.rl_games import RlGamesGpuEnv, RlGamesVecEnvWrapper
            from rl_games.common import env_configurations, vecenv
            from rl_games.torch_runner import Runner
            from residual_copilot.utils.utils import resolve_hf
            from residual_copilot.xarm_assembly_env.assembly_tasks_cfg import HF_MODELS_REPO

            sub = "noisy_knn" if args.copilot == "ResidualCopilot" else "bc_teleop"
            ckpt = resolve_hf(HF_MODELS_REPO, f"shared_autonomy_policies/residual_copilot/{args.copilot_task or args.task}_{sub}/nn/FactoryXarm.pth", repo_type="model")
            print(f"[copilot] {args.copilot} ({args.copilot_task or args.task} 에서 학습한 것) → 과제 {args.task}: {ckpt}")
            cfg_env = agent_cfg["params"]["env"]
            env = RlGamesVecEnvWrapper(env, agent_cfg["params"]["config"]["device"], cfg_env.get("clip_observations", math.inf),
                                       cfg_env.get("clip_actions", math.inf), cfg_env.get("obs_groups"), cfg_env.get("concate_obs_groups", True))
            vecenv.register("IsaacRlgWrapper", lambda config_name, num_actors, **kw: RlGamesGpuEnv(config_name, num_actors, **kw))
            env_configurations.register("rlgpu", {"vecenv_type": "IsaacRlgWrapper", "env_creator": lambda **kw: env})
            agent_cfg["params"]["load_checkpoint"] = True
            agent_cfg["params"]["load_path"] = ckpt
            agent_cfg["params"]["config"]["num_actors"] = N
            runner = Runner()
            runner.load(agent_cfg)
            agent = runner.create_player()
            agent.restore(ckpt)
            agent.reset()
            obs = env.reset()
            obs = obs["obs"] if isinstance(obs, dict) else obs
            agent.get_batch_size(obs, 1)
            if agent.is_rnn:
                agent.init_rnn()
        else:
            env.reset()

        replay = None
        if args.replay:
            shapes, bodies, assets = export_shapes(u)
            K = min(args.replay_envs, N)
            replay = dict(K=K, poses={an: [] for an in assets}, grip=[], done=[])
            print(f"[replay] 형상 {len(shapes)} 개 (꼭짓점 {sum(len(v) for v, _ in shapes.values())} 개), 환경 {K} 개의 자세를 적습니다")

        def log_pose():
            if replay is None:
                return
            K = replay["K"]
            org = u.scene.env_origins[:K, None, :]
            for an, asset in assets.items():
                replay["poses"][an].append(np.concatenate([cpu(asset.data.body_pos_w[:K] - org), cpu(asset.data.body_quat_w[:K])], axis=-1).astype(np.float32))
            replay["grip"].append(cpu(u.gripper[:K, 0]))
            replay["done"].append(done[:K].copy())

        t0, k = time.time(), 0
        while simulation_app.is_running() and not done.all():
            log_pose()
            with torch.inference_mode():
                if agent is not None:
                    act = agent.get_action(agent.obs_to_torch(obs), is_deterministic=agent.is_deterministic)
                    snap(res=np.linalg.norm(cpu(act)[:, :3], axis=1))
                    if args.trace_full and trace:
                        trace[-1]["act"] = cpu(act).copy()
                    obs, _rew, dones, _info = env.step(act)
                    d = cpu(dones).astype(bool)
                    new = d & ~done
                    success[new] = cpu(u.ep_succeeded).astype(bool)[new]
                    steps[~done] += 1
                    done |= d
                    k += 1
                    print(f"\r[step {k:4d}] 끝난 episode {done.sum()}/{N}, 성공 {success.sum()}, {time.time() - t0:.0f} s", end="", flush=True)
                    continue
                if args.copilot in ("fusion", "fusion_fb"):
                    base, tip_p, tip_q = cpu(u.base_actions), cpu(u.fingertip_midpoint_pos), cpu(u.fingertip_midpoint_quat)
                    held = cpu(u.held_pos_obs_frame + u.init_held_pos_obs_noise)            # copilot 이 보는 것과 같은 관측 (잡음 포함)
                    fixed = cpu(u.fixed_pos_obs_frame + u.init_fixed_pos_obs_noise)
                    res, p_now = np.zeros((N, u.cfg.action_space)), np.zeros(N)
                    for i in np.flatnonzero(~done):
                        res[i], info = RC.residual(base[i, :3], base[i, 3:7], float(base[i, 7]), tip_p[i], tip_q[i], held[i], fixed[i], P,
                                                   None if integ is None else integ[i])
                        p_sum[i] += info["p"]
                        moved_sum[i] += info["moved_mm"]
                        held_steps[i] += info["name"].startswith("held")
                        p_now[i] = info["p"] * (1 if info["name"].startswith("held") else -1)      # 부호: + 쥔 부품 구속, - 집기 구속
                    actions = torch.as_tensor(res, dtype=torch.float32, device=u.device)
                    snap(p_now, np.linalg.norm(res[:, :3], axis=1))
                    if args.trace_full and trace:
                        trace[-1]["act"] = res.copy()
                else:
                    snap()
                    if args.trace_full and trace:
                        trace[-1]["act"] = np.zeros((N, u.cfg.action_space))
                _obs, _rew, terminated, truncated, _info = env.step(actions)
                d = cpu(terminated | truncated).astype(bool)
                new = d & ~done
                success[new] = cpu(u.ep_succeeded).astype(bool)[new]
                steps[~done] += 1
                done |= d
            k += 1
            print(f"\r[step {k:4d}] 끝난 episode {done.sum()}/{N}, 성공 {success.sum()}, {time.time() - t0:.0f} s", end="", flush=True)

        dt = float(u.cfg.sim.dt * u.cfg.decimation)
        ok = success
        print(f"\n\n{args.task} / {args.pilot} / copilot {args.copilot}: 성공 {ok.sum()}/{N} ({100 * ok.mean():.1f} %), "
              f"성공한 episode 의 걸린 시간 중앙값 {np.median(steps[ok]) * dt if ok.any() else float('nan'):.1f} s")
        if args.copilot in ("fusion", "fusion_fb"):
            print(f"  구속이 맞을 확률의 평균 {np.mean(p_sum / np.maximum(steps, 1)):.2f}, 고친 양의 평균 {np.mean(moved_sum / np.maximum(steps, 1)):.1f} mm, "
                  f"쥔 부품 구속을 쓴 step 의 비율 {np.mean(held_steps / np.maximum(steps, 1)):.2f}")
        if replay is not None:
            os.makedirs(os.path.dirname(os.path.abspath(args.replay)), exist_ok=True)
            K = replay["K"]
            out = dict(task=args.task, pilot=args.pilot, copilot=args.copilot, dt=dt, success=ok[:K], steps=steps[:K], grip=np.stack(replay["grip"]),
                       done=np.stack(replay["done"]), names=np.array(list(shapes)))
            for an in assets:
                out[f"pose/{an}"] = np.stack(replay["poses"][an])                 # (T, K, body 수, 7 = 위치 3 + quaternion wxyz 4)
                out[f"bodies/{an}"] = np.array(bodies[an])
            for key, (V, F) in shapes.items():
                out[f"V/{key}"], out[f"F/{key}"] = V, F
            np.savez_compressed(args.replay, **out)
            print(f"[replay] 저장: {args.replay}")
        if args.trace:
            os.makedirs(os.path.dirname(os.path.abspath(args.trace)), exist_ok=True)
            np.savez(args.trace, success=ok, steps=steps, dt=dt, **{k: np.stack([r[k] for r in trace]) for k in trace[0]})
        if args.out:
            os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
            json.dump(dict(task=args.task, pilot=args.pilot, copilot=args.copilot, copilot_task=args.copilot_task or args.task, seed=args.seed,
                           no_rand=args.no_rand, mode=args.mode, prior=args.prior,
                           sigma_h=[P.sigma_h_pos, float(np.degrees(P.sigma_h_rot))], success=ok.tolist(), steps=steps.tolist(), dt=dt),
                      open(args.out, "w"), indent=1)
        env.close()

    _run()


if __name__ == "__main__":
    main()
    simulation_app.close()
