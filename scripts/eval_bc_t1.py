"""Phase 5: 학습된 T1 BC 정책을 MuJoCo 에서 실행해 물리 판정으로 평가 → <run>/eval_<tag>/ (episodes.csv, summary.json)

  python scripts/eval_bc_t1.py --run mlp_h3_c16 --split val --tag val_e4 --execute 4
  python scripts/eval_bc_t1.py --run mlp_h3_c16 --split heldout --tag heldout_e4 --execute 4
seed: val = 400000–400019 (데이터셋 val 과 같은 초기 조건, 학습에 안 씀 — 설정 선택용),
      heldout = 100000–100049 (스크립트 전문가 평가와 같은 seed, 전문가 44/50 — 설정 확정 후 1 회만).
성공 = 시뮬레이션 물리 판정(나사 잠김 & 무손상, casil.tasks.t1_twist_leg.success_of). 정책은 특권 정보를 보지 않음.
"""
import argparse, csv, json, os, sys, time
from multiprocessing import Pool
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

SEEDS = {"val": list(range(400000, 400020)), "heldout": list(range(100000, 100050)),
         # 2026-10-29 추가: val 20 은 기준선이 이미 18/20 이라 개선안 비교에 변별력 부족 → 학습·held-out 과 겹치지 않는 100 seed
         "val100": list(range(400000, 400100))}


def wilson(k, n, z=1.96):
    if n == 0:
        return [0.0, 0.0]
    p = k / n; d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d; h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return [float(c - h), float(c + h)]


def run_one(args):
    seed, ckpt, execute, ens, grip, max_time, k_rel = args
    import torch
    torch.set_num_threads(1)
    from casil.tasks.t1_twist_leg import T1Task, T1Config, success_of
    from casil.envs.bimanual_utter import BimanualUtterEnv, SceneSpec
    from casil.policies.bc import BCRunner
    task = T1Task(T1Config(mode="full", max_time=max_time), env=BimanualUtterEnv(scene=SceneSpec(gripper_force=grip)))
    pol = BCRunner(ckpt, execute=execute, temporal_ens=ens, switch_k_release=k_rel)
    w0 = time.perf_counter()
    try:
        sim_t = pol.run(task, seed, max_time=max_time)
    except Exception as e:                                         # 시뮬레이션 발산 등 — 실패로 기록하고 원인 남김
        return dict(seed=seed, success=False, error=repr(e)[:200])
    mt = task.metrics()
    pl = np.asarray(pol.phase_log)
    ph = dict(phase_final=int(pl[-1]), phase_switches=int((np.diff(pl) != 0).sum())) if len(pl) else {}
    return dict(seed=seed, success=success_of("full", {}, mt), **ph, **{k: mt[k] for k in ("engaged", "seated", "locked", "damaged", "t_engaged",
                "t_locked", "depth_mm", "turns", "peak_thread_tau", "peak_axial_N", "top_shift_mm")},
                sim_time_s=sim_t, wall_s=time.perf_counter() - w0, error="")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    ap.add_argument("--split", choices=list(SEEDS), required=True)
    ap.add_argument("--tag", required=True)
    ap.add_argument("--execute", type=int, default=4)
    ap.add_argument("--ens", type=float, default=0.0, help=">0 이면 temporal ensembling (매 스텝 추론)")
    ap.add_argument("--grip", type=float, default=20.0)
    ap.add_argument("--max_time", type=float, default=40.0)
    ap.add_argument("--procs", type=int, default=12)
    ap.add_argument("--k_release", type=int, default=None, help="단계 조건부: 놓기 전환 연속 확인 스텝 수 (기본 = switch_k 3)")
    a = ap.parse_args()
    rd = ROOT / "experiments" / "exp004_bc_t1" / a.run
    out = rd / f"eval_{a.tag}"
    if out.exists():
        sys.exit(f"이미 존재 (덮어쓰지 않음): {out}")
    seeds = SEEDS[a.split]
    w0 = time.time()
    with Pool(a.procs) as p:
        rows = p.map(run_one, [(s, str(rd / "model.pt"), a.execute, a.ens, a.grip, a.max_time, a.k_release) for s in seeds])
    out.mkdir()
    keys = sorted({k for r in rows for k in r})
    with open(out / "episodes.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, keys); w.writeheader(); w.writerows(rows)
    k = sum(r["success"] for r in rows); n = len(rows)
    cnt = lambda key: int(sum(bool(r.get(key)) for r in rows))
    summ = dict(run=a.run, split=a.split, seeds=[seeds[0], seeds[-1]], n=n, execute=a.execute, temporal_ens=a.ens, k_release=a.k_release, grip_N=a.grip,
                max_time_s=a.max_time, success=k, success_rate=k / n, success_wilson95=wilson(k, n), engaged=cnt("engaged"),
                locked=cnt("locked"), damaged=cnt("damaged"), errors=sum(bool(r.get("error")) for r in rows),
                t_locked_mean_s=float(np.mean([r["t_locked"] for r in rows if r.get("t_locked") is not None])) if cnt("locked") else None,
                wall_s=time.time() - w0,
                success_basis="시뮬레이션 물리 판정: 나사 잠김(weld) & 손상 없음")
    (out / "summary.json").write_text(json.dumps(summ, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps(summ, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
