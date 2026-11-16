"""T4 스크립트 전문가 실행을 기록해 기술 구간(한 팔·한 다리: 넣기+조이기+놓기) 데이터셋 생성 → datasets/processed/<이름>.h5 (+ _episodes.json)

  python scripts/build_t4_skill_dataset.py --name t4_skill_v1 --train 192 --val 24
- 설정 기본값 = 현재 채택된 T4 배치 (pick + camera, expert_kw tip_bias_k 1.5·tip_bias_after 6·insert_time 25,
  near_q6_start R −0.25, near_search_prior R/L, near_tip_bias_max R 0.005 — results/t4/README.md 2026-10-31).
- seed: train 300000+, val 500000+ (dev 0–47·held-out 100000–100047·T1 데이터 200000+/400000+ 와 겹치지 않음).
- 구간마다 success(특권 라벨) = 구간 끝 그 다리 잠김 & 무손상. 실패 구간도 success=false 로 보관 (기본 로더는 제외).
- 기록은 casil/datasets/t4_skill.py (팔 자신의 제어 틱, schema t4_skill 1.0). 기존 파일은 덮어쓰지 않음.
"""
import argparse, json, sys, time
from multiprocessing import Pool
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

DEFAULT_EXPERT_KW = {"tip_bias_k": 1.5, "tip_bias_after": 6, "insert_time": 25}
DEFAULT_T4_KW = {"supply_mode": "pick", "perception": "camera", "near_q6_start": {"R": -0.25},
                 "near_search_prior": {"R": [0.0026, 0.0032], "L": [0.0024, -0.0079]}, "near_tip_bias_max": {"R": 0.005}}


def record_one(args):
    seed, split, expert_kw, t4_kw = args
    from casil.tasks.t4_four_legs import T4Task, T4Config, run_episode
    from casil.datasets.t4_skill import SkillArmRecorder, finish_segment
    task = T4Task(T4Config(expert_kw=expert_kw, **t4_kw))
    segs = []
    task.hooks["arm_env"] = lambda aenv, a: SkillArmRecorder(aenv, task, a, every=int(round(task.cfg.ctrl_dt / task.env.model.opt.timestep)))

    def on_end(a, job, ev, ctx):
        s = finish_segment(task, a, job, ev, ctx, seed, split)
        if s is not None:
            segs.append(s)
    task.hooks["skill_end"] = on_end
    try:
        r = run_episode(seed, task=task)
    except Exception as e:                                 # noqa: BLE001 — 에피소드 하나의 오류는 기록만
        return dict(seed=seed, split=split, success=False, error=repr(e)[:300]), []
    ep = dict(seed=seed, split=split, success=bool(r["success"]), n_locked=r["n_locked"], damaged=bool(r["damaged"]),
              error=r.get("error"), sim_time_s=r["sim_time_s"], wall_s=r["wall_s"],
              per_leg=[{k: p[k] for k in ("arm", "hole", "leg", "locked")} for p in r["per_leg"]], n_segments=len(segs))
    return ep, segs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", default="t4_skill_v1")
    ap.add_argument("--train", type=int, default=192)
    ap.add_argument("--val", type=int, default=24)
    ap.add_argument("--procs", type=int, default=12)
    ap.add_argument("--expert_kw", default=json.dumps(DEFAULT_EXPERT_KW))
    ap.add_argument("--t4_kw", default=json.dumps(DEFAULT_T4_KW))
    a = ap.parse_args()
    from casil.datasets.t4_skill import write_dataset
    from casil.expman.provenance import code_fingerprint
    out = ROOT / "datasets" / "processed" / f"{a.name}.h5"
    if out.exists():
        sys.exit(f"이미 존재 (덮어쓰지 않음): {out}")
    expert_kw, t4_kw = json.loads(a.expert_kw), json.loads(a.t4_kw)
    jobs = [(300000 + i, "train", expert_kw, t4_kw) for i in range(a.train)] + [(500000 + i, "val", expert_kw, t4_kw) for i in range(a.val)]
    w0 = time.time()
    with Pool(a.procs) as p:
        res = p.map(record_one, jobs)
    eps = [r[0] for r in res]
    segs = [s for r in res for s in r[1]]
    config = dict(expert_kw=expert_kw, t4_kw=t4_kw, train_seeds=[300000, 300000 + a.train - 1], val_seeds=[500000, 500000 + a.val - 1],
                  code_fingerprint=code_fingerprint(), builder="scripts/build_t4_skill_dataset.py")
    write_dataset(out, segs, config)
    summ = {}
    for sp in ("train", "val"):
        e = [x for x in eps if x["split"] == sp]
        s = [x for x in segs if x["attrs"]["split"] == sp]
        summ[sp] = dict(episodes=len(e), episode_success=sum(x["success"] for x in e), errors=sum(bool(x.get("error")) for x in e),
                        segments=len(s), segments_success=sum(x["attrs"]["success"] for x in s),
                        frames_success=int(sum(len(x["t"]) for x in s if x["attrs"]["success"])),
                        per_arm_near_success={f"{arm}_{'near' if near else 'far'}": [sum(x["attrs"]["success"] for x in s if x["attrs"]["arm"] == arm and x["attrs"]["near"] == near),
                                                                                       sum(1 for x in s if x["attrs"]["arm"] == arm and x["attrs"]["near"] == near)]
                                              for arm in ("L", "R") for near in (True, False)})
    (out.parent / f"{a.name}_episodes.json").write_text(json.dumps(dict(config=config, summary=summ, episodes=eps, wall_s=time.time() - w0),
                                                                   ensure_ascii=False, indent=1, default=str), encoding="utf-8")
    print(json.dumps(dict(file=str(out), size_MB=round(out.stat().st_size / 1e6, 1), wall_s=round(time.time() - w0), summary=summ), ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
