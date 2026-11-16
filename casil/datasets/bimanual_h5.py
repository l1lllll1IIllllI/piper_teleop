"""양팔 Piper 모방학습 데이터셋 (HDF5) — 스키마 정의·저장·검증·BC 로더.

파일 구조 (OS 독립: 경로는 모두 상대/문자열, 수치는 float32·little-endian HDF5)
/attrs: schema_version, created, robot, control_note
/episodes/<episode_id>/
    observations/
        left_joint_position (T,6) right_joint_position (T,6)      실행된(측정) 관절각 [rad]
        left_gripper_position (T,) right_gripper_position (T,)    측정 손가락 개폐 [m, 0 닫힘 ~ 0.035]
        left_ee_pose (T,7) right_ee_pose (T,7)                    측정 TCP [x y z qw qx qy qz], 로봇 월드
        object_pose (T,7)                                         물체 자세 (없으면 NaN, metadata.validity 에 missing 표시)
        images/<camera> (T,H,W,3) uint8                           시뮬레이션 렌더 (로봇 관측)
    actions/
        left_arm_action (T,6) right_arm_action (T,6)              시뮬레이션에 실제로 보낸 관절 목표 [rad]
        left_gripper_action (T,) right_gripper_action (T,)        그리퍼 명령 [m]
    targets/        (영상 유래 에피소드만) 영상에서 추정한 목표 — 실행값과 분리
        left_ee_target_pos (T,3) right_ee_target_pos (T,3) left_ee_target_R (T,3,3) right_ee_target_R (T,3,3)
    validity/       프레임별 bool: left_input_valid, right_input_valid, left_ik_ok, right_ik_ok, collision_free
    timestamp (T,) [s]
    attrs: source_type ('sim_expert' | 'video_retarget'), source_id(분할 단위), split, task, fps,
           success (true/false = 시뮬레이션에서 물리적으로 판정, 'unverified' = 판정 불가), success_basis, calibration(json), notes
성공 시연 분류 원칙: 시뮬레이션 물리 판정이 없는 에피소드는 success='unverified' — 성공 시연으로 쓰지 않는다.
"""
from __future__ import annotations
import json, time
from pathlib import Path
import numpy as np
import h5py

SCHEMA_VERSION = "casil-bimanual-h5/1.1"
# 1.1 (2026-10-28): 관측-행동 시간 정렬 개정(recorder 머리말), 선택 필드 추가 — 1.0 파일도 읽고 검증함
#   observations/{left,right}_wrist_torque (T,), task_hole_est (T,3)  과제가 주는 비특권 추정 구멍 위치
#   actions/{left,right}_arm_ctrl (T,6) 실제 서보 명령, {left,right}_servo_integrate (T,) 0/1
#   labels/expert_phase (T,) int: 전문가 단계 (casil.tasks.t1_twist_leg.PHASES) — 학습용, 관측 아님 (2026-10-29)
#   attrs.action_alignment: 'obs_t -> action over [t, t+dt)' (1.1) | 없음 = 1.0: action_t 는 (t-dt, t] 에 적용된 명령
COMPAT_VERSIONS = ("casil-bimanual-h5/1.0", SCHEMA_VERSION)
OPT_OBS = {f"{s}_wrist_torque": () for s in ("left", "right")} | {"task_hole_est": (3,)}
OPT_ACT = {f"{s}_arm_ctrl": (6,) for s in ("left", "right")} | {f"{s}_servo_integrate": () for s in ("left", "right")}
ARMS = ("left", "right")
REQ_OBS = {f"{s}_joint_position": (6,) for s in ARMS} | {f"{s}_gripper_position": () for s in ARMS} | \
          {f"{s}_ee_pose": (7,) for s in ARMS} | {"object_pose": (7,)}
REQ_ACT = {f"{s}_arm_action": (6,) for s in ARMS} | {f"{s}_gripper_action": () for s in ARMS}
REQ_VALID = [f"{s}_input_valid" for s in ARMS] + [f"{s}_ik_ok" for s in ARMS] + ["collision_free"]
SOURCE_TYPES = ("sim_expert", "video_retarget")
SPLITS = ("train", "val", "test")


def open_dataset(path, mode="a"):
    f = h5py.File(path, mode)
    if mode in ("w", "a") and "schema_version" not in f.attrs:
        f.attrs["schema_version"] = SCHEMA_VERSION
        f.attrs["created"] = time.strftime("%Y-%m-%dT%H:%M:%S")
        f.attrs["robot"] = "AgileX Piper x2 (mujoco_menagerie agilex_piper), casil BimanualUtterEnv layout"
        f.attrs["control_note"] = "actions = 관절 위치 목표(서보 PI) + 그리퍼 위치 목표"
        f.require_group("episodes")
    return f


def write_episode(f, ep_id, timestamp, obs, act, validity, attrs, targets=None, images=None, labels=None):
    g = f["episodes"].create_group(ep_id)                 # 이미 있으면 오류 (덮어쓰지 않음)
    g.create_dataset("timestamp", data=np.asarray(timestamp, np.float32))
    go = g.create_group("observations")
    for k, v in obs.items():
        go.create_dataset(k, data=np.asarray(v, np.float32))
    if images:
        gi = go.create_group("images")
        for cam, arr in images.items():
            gi.create_dataset(cam, data=np.asarray(arr, np.uint8), compression="gzip", compression_opts=4, chunks=(1,) + np.asarray(arr).shape[1:])
    ga = g.create_group("actions")
    for k, v in act.items():
        ga.create_dataset(k, data=np.asarray(v, np.float32))
    gv = g.create_group("validity")
    for k, v in validity.items():
        gv.create_dataset(k, data=np.asarray(v, bool))
    if targets:
        gt = g.create_group("targets")
        for k, v in targets.items():
            gt.create_dataset(k, data=np.asarray(v, np.float32))
    if labels:
        gl = g.create_group("labels")
        for k, v in labels.items():
            gl.create_dataset(k, data=np.asarray(v))
    for k, v in attrs.items():
        g.attrs[k] = json.dumps(v, ensure_ascii=False) if isinstance(v, (dict, list)) else v
    return g


def validate(path):
    """스키마 검증. 반환: dict(errors=[...], warnings=[...], summary=...)."""
    errs, warns = [], []
    summ = dict(episodes=0, steps=0, by_split={}, by_source_type={}, success={})
    with h5py.File(path, "r") as f:
        if f.attrs.get("schema_version") not in COMPAT_VERSIONS:
            errs.append(f"schema_version 불일치: {f.attrs.get('schema_version')}")
        sources_by_split = {}
        for ep_id, g in f["episodes"].items():
            summ["episodes"] += 1
            T = g["timestamp"].shape[0]
            summ["steps"] += T
            a = dict(g.attrs)
            for key in ("source_type", "source_id", "split", "task", "fps", "success", "success_basis"):
                if key not in a:
                    errs.append(f"{ep_id}: attrs.{key} 없음")
            st, sp, ok = a.get("source_type"), a.get("split"), a.get("success")
            if st not in SOURCE_TYPES:
                errs.append(f"{ep_id}: source_type '{st}'")
            if sp not in SPLITS:
                errs.append(f"{ep_id}: split '{sp}'")
            if st == "video_retarget" and ok not in ("unverified", "false", False):
                errs.append(f"{ep_id}: 영상 유래 에피소드가 success={ok} (물리 판정 없이 성공 표시 금지)")
            summ["by_split"][sp] = summ["by_split"].get(sp, 0) + 1
            summ["by_source_type"][st] = summ["by_source_type"].get(st, 0) + 1
            summ["success"][str(ok)] = summ["success"].get(str(ok), 0) + 1
            sources_by_split.setdefault(sp, set()).add(a.get("source_id"))
            ts = g["timestamp"][:]
            if T < 2 or not np.all(np.diff(ts) > 0):
                errs.append(f"{ep_id}: timestamp 단조 증가 아님 또는 길이 < 2")
            for grp, req in (("observations", REQ_OBS), ("actions", REQ_ACT)):
                for k, shp in req.items():
                    if k not in g[grp]:
                        errs.append(f"{ep_id}: {grp}/{k} 없음"); continue
                    d = g[grp][k]
                    if d.shape != (T,) + shp:
                        errs.append(f"{ep_id}: {grp}/{k} shape {d.shape} != {(T,) + shp}")
                    x = d[:]
                    if k != "object_pose" and not np.isfinite(x).all():
                        errs.append(f"{ep_id}: {grp}/{k} 에 NaN/Inf (실행값은 항상 유한해야 함)")
            for grp, opt in (("observations", OPT_OBS), ("actions", OPT_ACT)):
                for k, shp in opt.items():
                    if k in g[grp]:
                        d = g[grp][k]
                        if d.shape != (T,) + shp:
                            errs.append(f"{ep_id}: {grp}/{k} shape {d.shape} != {(T,) + shp}")
                        elif not np.isfinite(d[:]).all():
                            errs.append(f"{ep_id}: {grp}/{k} 에 NaN/Inf")
            for k in REQ_VALID:
                if k not in g["validity"] or g["validity"][k].shape != (T,):
                    errs.append(f"{ep_id}: validity/{k} 없음 또는 길이 불일치")
            if "labels" in g:
                for k, d in g["labels"].items():
                    if d.shape[0] != T:
                        errs.append(f"{ep_id}: labels/{k} 길이 {d.shape[0]} != {T}")
            if "images" in g["observations"]:
                for cam, d in g["observations"]["images"].items():
                    if d.shape[0] != T or d.dtype != np.uint8 or d.shape[-1] != 3:
                        errs.append(f"{ep_id}: images/{cam} 형식 {d.shape} {d.dtype}")
            else:
                warns.append(f"{ep_id}: 이미지 없음")
            if st == "video_retarget" and "targets" not in g:
                errs.append(f"{ep_id}: 영상 유래인데 targets(영상 추정 목표) 없음")
            ob = g["observations"]["object_pose"][:]
            if np.isnan(ob).all():
                warns.append(f"{ep_id}: object_pose 전부 결측")
        # 분할 누수: 같은 source_id 가 여러 split 에
        allsrc = {}
        for sp, ss in sources_by_split.items():
            for s in ss:
                allsrc.setdefault(s, set()).add(sp)
        for s, sps in allsrc.items():
            if len(sps) > 1:
                errs.append(f"분할 누수: source_id '{s}' 가 {sorted(sps)} 에 동시에 있음")
    return dict(errors=errs, warnings=warns, summary=summ)


class BCDataset:
    """BC 로더: 관측(양팔 관절 12 + 그리퍼 2 + 양 TCP 위치 6) → 행동(관절 목표 12 + 그리퍼 2), 선택적 action chunk.
    정규화 통계는 train split 에서만 계산해 다른 split 에 재사용. 성공 판정된 에피소드만(기본) 사용."""
    STD_FLOOR = 1e-3        # [rad 또는 m]

    def __init__(self, path, split, chunk=1, stats=None, only_success=True, source_types=("sim_expert",), with_images=False, camera="front"):
        import torch
        self.torch = torch
        self.chunk, self.with_images, self.camera = chunk, with_images, camera
        X, Y, IMG, self.index = [], [], [], []
        with h5py.File(path, "r") as f:
            for ep_id, g in f["episodes"].items():
                a = g.attrs
                if a["split"] != split or a["source_type"] not in source_types:
                    continue
                if only_success and str(a["success"]).lower() != "true":
                    continue
                o, ac = g["observations"], g["actions"]
                x = np.concatenate([o["left_joint_position"][:], o["right_joint_position"][:], o["left_gripper_position"][:][:, None],
                                    o["right_gripper_position"][:][:, None], o["left_ee_pose"][:, :3], o["right_ee_pose"][:, :3]], 1)
                y = np.concatenate([ac["left_arm_action"][:], ac["right_arm_action"][:], ac["left_gripper_action"][:][:, None],
                                    ac["right_gripper_action"][:][:, None]], 1)
                base = sum(len(v) for v in X)
                X.append(x); Y.append(y)
                if with_images:
                    IMG.append(o["images"][camera][:])
                T = len(x)
                self.index += [(base, t, base + T) for t in range(T)]
        if not X:
            raise ValueError(f"split={split} 에 해당 에피소드 없음")
        self.X, self.Y = np.concatenate(X).astype(np.float32), np.concatenate(Y).astype(np.float32)
        self.IMG = np.concatenate(IMG) if with_images else None
        # float64 로 계산(float32 누적 오차로 거의 상수인 차원 평균이 어긋났음), 표준편차 하한 STD_FLOOR:
        # T1 은 한 팔만 쓰므로 쉬는 팔 차원은 거의 상수 — 하한 없이 나누면 서보 잡음(~1e-4)이 단위 분산으로 증폭됨
        if stats is None:
            X64, Y64 = self.X.astype(np.float64), self.Y.astype(np.float64)
            f32 = lambda v: v.astype(np.float32)
            stats = dict(x_mean=f32(X64.mean(0)), x_std=f32(np.maximum(X64.std(0), self.STD_FLOOR)),
                         y_mean=f32(Y64.mean(0)), y_std=f32(np.maximum(Y64.std(0), self.STD_FLOOR)))
        self.stats = stats

    def __len__(self):
        return len(self.index)

    def __getitem__(self, i):
        base, t, end = self.index[i]
        s = self.stats
        x = (self.X[base + t] - s["x_mean"]) / s["x_std"]
        idx = np.minimum(np.arange(base + t, base + t + self.chunk), end - 1)      # 에피소드 끝은 마지막 행동 반복
        y = (self.Y[idx] - s["y_mean"]) / s["y_std"]
        out = dict(obs=self.torch.from_numpy(x), action=self.torch.from_numpy(y if self.chunk > 1 else y[0]))
        if self.IMG is not None:
            out["image"] = self.torch.from_numpy(self.IMG[base + t]).permute(2, 0, 1).float() / 255.0
        return out
