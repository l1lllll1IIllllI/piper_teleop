"""기록기 유무로 같은 seed 결과가 같은지 + 세그먼트 통계. 사용: python t4_skill_smoke.py 300000"""
import sys, json, time
import numpy as np
sys.path.insert(0, r"C:\Users\PC\Desktop\Claude\casil")
sys.path.insert(0, r"C:\Users\PC\Desktop\Claude\casil\scripts")
from build_t4_skill_dataset import record_one, DEFAULT_EXPERT_KW, DEFAULT_T4_KW
from casil.tasks.t4_four_legs import T4Task, T4Config, run_episode

seed = int(sys.argv[1])
w = time.time()
ep, segs = record_one((seed, "train", DEFAULT_EXPERT_KW, DEFAULT_T4_KW))
print("recorded:", json.dumps(ep, ensure_ascii=False, default=str), f"{time.time() - w:.0f}s")
for s in segs:
    a = s["attrs"]
    print(f"  {s['id']}: T={len(s['t'])} dur={s['t'][-1]:.1f}s success={a['success']} phase={a['expert_phase_final']} "
          f"labels={np.bincount(s['label'].astype(int) + 1, minlength=5).tolist()} act|dq|max={np.abs(s['act'][:, :6]).max():.3f} grip∈[{s['act'][:, 6].min():.3f},{s['act'][:, 6].max():.3f}]")
w = time.time()
r = run_episode(seed, T4Config(expert_kw=DEFAULT_EXPERT_KW, **DEFAULT_T4_KW))
print("plain:", json.dumps({k: r[k] for k in ("success", "n_locked", "t_all_locked", "top_shift_mm", "sim_time_s")}, default=str), f"{time.time() - w:.0f}s")
print("plain per_leg:", [(p["arm"], p["hole"], p["locked"], p["t_locked"]) for p in r["per_leg"]])
print("rec   per_leg:", ep["per_leg"])
