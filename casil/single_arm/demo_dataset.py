"""단일 팔 시연 데이터셋 (schema single_arm_demo 1.0, 2026-11-02, exp006 C).

- 에피소드마다 출처 source_type ∈ SOURCE_TYPES 를 반드시 기록. 출처끼리 섞을지는 학습 설정이 정하고, 섞어도 출처별 평가를 따로 낸다.
- 분할: split_group 단위 (사람 영상 = 촬영 세션, 전문가 = 시드 묶음). 최종평가 그룹은 frozen 목록으로 고정 (splits.py 와 같은 원칙).
- 정규화 통계: train split · usable 에피소드 · 학습 가능 프레임만 (val/test 통계를 쓰지 않음). 쓴 에피소드 목록을 함께 저장.
- 학습 가능 프레임: IK 성공 & 충돌 없음 & 품질 비트(결측·긴 결측·미보정·구속 잔차·라벨 없음) 없음. 보간(INTERP) 프레임은 표시만 하고 포함.
"""
from __future__ import annotations
import hashlib, json, os, time
import numpy as np
import h5py
from casil.single_arm.robot_plan import OBS_NAMES, ACT_NAMES, ALIGN
from casil.single_arm.video2piper import F_MISSING, F_LONGGAP, F_UNCAL, F_RESID, F_NOLABEL, FLAG_NAMES

SCHEMA = "single_arm_demo 1.0"
SOURCE_TYPES = ["human_video", "sim_corrected", "sim_expert", "kinematic_expert", "real_robot"]
BAD_FLAGS = F_MISSING | F_LONGGAP | F_UNCAL | F_RESID | F_NOLABEL


EP_ARRAYS = ("t", "obs", "act", "q", "grip", "tcp", "flags", "t_src", "ik_ok", "coll")


def save_episode(path, ep_id, plan, attrs):
    """에피소드 하나 (계획 결과 + 출처 속성) → npz. 제외된 에피소드도 이유와 함께 저장 (배열 없이)."""
    assert not os.path.exists(path), path
    assert attrs["source_type"] in SOURCE_TYPES, attrs["source_type"]
    meta = dict(ep_id=ep_id, attrs=attrs, usable=bool(plan.get("usable", False)), excluded_reasons=plan.get("excluded_reasons", []),
                summary=plan.get("summary"), has_arrays="obs" in plan)
    arrs = {k: np.asarray(plan[k]) for k in EP_ARRAYS if k in plan}
    if "obs" in plan:
        arrs["origin"] = np.array([str(x) for x in plan["origin"]]); arrs["phase"] = np.array([str(x) for x in plan["phase"]])
    np.savez_compressed(path, meta=json.dumps(meta, ensure_ascii=False, default=float), **arrs)


def load_episode(path):
    z = np.load(path, allow_pickle=False)
    meta = json.loads(str(z["meta"]))
    plan = {k: z[k] for k in z.files if k != "meta"}
    plan.update(usable=meta["usable"], excluded_reasons=meta["excluded_reasons"], summary=meta["summary"])
    return meta["ep_id"], plan, meta["attrs"], meta["has_arrays"]


def trainable_mask(ep):
    return ep["ik_ok"].astype(bool) & ~ep["coll"].astype(bool) & ((ep["flags"].astype(np.uint16) & BAD_FLAGS) == 0)


def assign_groups(groups, ratios=(0.6, 0.2, 0.2), seed=0, frozen_test=None):
    g = sorted(set(groups), key=lambda x: hashlib.sha256(f"{seed}:{x}".encode()).hexdigest())
    out = {}
    if frozen_test is None:
        n = len(g)
        nt = int(round(ratios[2] * n)) if n >= 3 else 0
        nv = int(round(ratios[1] * n)) if n >= 3 else 0
        for i, x in enumerate(g):
            out[x] = "test" if i < nt else ("val" if i < nt + nv else "train")
    else:
        rest = [x for x in g if x not in frozen_test]
        nv = int(round(ratios[1] / (ratios[0] + ratios[1]) * len(rest)))
        for x in g:
            out[x] = "test" if x in frozen_test else None
        for i, x in enumerate(rest):
            out[x] = "val" if i < nv else "train"
    return out


def write_dataset(path, episodes, note=""):
    """episodes: [dict(ep_id, plan (robot_plan.plan 결과), attrs (source_type, source_id, split_group, split, …))]."""
    assert not os.path.exists(path), path
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with h5py.File(path, "w") as f:
        f.attrs.update(schema=SCHEMA, created=time.strftime("%Y-%m-%d %H:%M:%S"), obs_names=json.dumps(OBS_NAMES),
                       act_names=json.dumps(ACT_NAMES), align=ALIGN, flag_names=json.dumps({str(k): v for k, v in FLAG_NAMES.items()}),
                       note=note)
        g0 = f.create_group("episodes")
        for e in episodes:
            a, p = e["attrs"], e["plan"]
            assert a["source_type"] in SOURCE_TYPES, a["source_type"]
            assert a.get("split") in ("train", "val", "test"), a
            g = g0.create_group(e["ep_id"])
            for k in ("t", "obs", "act", "q", "grip", "tcp", "flags", "t_src", "ik_ok", "coll"):
                g.create_dataset(k, data=np.asarray(p[k]))
            for k in ("origin", "phase"):
                g.create_dataset(k, data=np.array([str(x) for x in p[k]], dtype=h5py.string_dtype()))
            g.create_dataset("trainable", data=trainable_mask(p))
            g.attrs.update({k: (json.dumps(v, ensure_ascii=False) if isinstance(v, (dict, list)) else v) for k, v in a.items()})
            g.attrs["usable"] = bool(p["usable"])
            g.attrs["excluded_reasons"] = json.dumps(p["excluded_reasons"], ensure_ascii=False)
            g.attrs["summary"] = json.dumps(p["summary"], ensure_ascii=False, default=float)
    return path


def norm_stats(path, sources=None, split="train"):
    """train split · usable · trainable 프레임만으로 obs/act 평균·표준편차."""
    obs, act, used = [], [], []
    with h5py.File(path, "r") as f:
        for k, g in f["episodes"].items():
            if g.attrs["split"] != split or not g.attrs["usable"]:
                continue
            if sources is not None and g.attrs["source_type"] not in sources:
                continue
            m = g["trainable"][:]
            if m.any():
                obs.append(g["obs"][:][m]); act.append(g["act"][:][m]); used.append(k)
    if not used:
        return dict(used_episodes=[], note="해당 split·출처에 학습 가능 에피소드 없음")
    O, A = np.concatenate(obs), np.concatenate(act)
    return dict(split=split, sources=sources, used_episodes=used, n_frames=int(len(O)),
                obs_mean=O.mean(0).tolist(), obs_std=np.maximum(O.std(0), 1e-6).tolist(),
                act_mean=A.mean(0).tolist(), act_std=np.maximum(A.std(0), 1e-6).tolist())


def source_metrics(path):
    """출처 × split 별 비교 지표 (계획 단계 지표 — 실행·체결 성공 아님)."""
    rows = {}
    with h5py.File(path, "r") as f:
        for k, g in f["episodes"].items():
            key = f"{g.attrs['source_type']}/{g.attrs['split']}"
            s = json.loads(g.attrs["summary"]) if g.attrs["summary"] else {}
            r = rows.setdefault(key, dict(n=0, usable=0, frames=0, trainable_frames=0, duration=[], k=[], regrasps=[], robot_added=[],
                                          ik_fail_rows=0, collision_rows=0, excluded={}))
            r["n"] += 1; r["usable"] += int(g.attrs["usable"])
            r["frames"] += int(len(g["t"])); r["trainable_frames"] += int(g["trainable"][:].sum())
            if s:
                r["duration"].append(s["duration_s"]); r["k"].append(s["time_scale_k"]); r["regrasps"].append(s["robot_regrasps"])
                r["robot_added"].append(s["frac_robot_added"]); r["ik_fail_rows"] += s["ik_fail_rows"]; r["collision_rows"] += s["collision_rows"]
            for x in json.loads(g.attrs["excluded_reasons"]):
                kk = x.split(":")[0].split("=")[0]
                r["excluded"][kk] = r["excluded"].get(kk, 0) + 1
    for r in rows.values():
        for x in ("duration", "k", "regrasps", "robot_added"):
            v = r.pop(x)
            r[f"{x}_median"] = float(np.median(v)) if v else None
    return rows
