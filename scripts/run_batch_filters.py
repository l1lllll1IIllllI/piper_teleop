"""G3: EXP-002 의 completed run(학습 seed 별) 각각에 보정 제어기 설정을 붙여 test 평가. Windows/Ubuntu 공통.

  python scripts/run_batch_filters.py --parallel 6
필터 설정은 사전에 고정(아래 SETTINGS)하며 test 결과로 조정하지 않는다.
"""
import argparse, json, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SETTINGS = {
    "EXP-010": ["--filter", "lead_limit", "--f_lim", "25"],
    "EXP-011": ["--filter", "lead_limit", "--f_lim", "10"],
    "EXP-012": ["--filter", "cbf", "--f_lim", "25", "--gamma", "0.3", "--force_source", "measured_ft"],
    "EXP-013": ["--filter", "cbf", "--f_lim", "10", "--gamma", "0.3", "--force_source", "measured_ft"],
    "EXP-014": ["--filter", "cbf", "--f_lim", "10", "--gamma", "0.3", "--force_source", "proprio_impedance_model"],
    "EXP-015": ["--filter", "contact_speed", "--dxy_max", "0.001"],
    "EXP-016": ["--filter", "contact_speed", "--dxy_max", "0.002"],
    "EXP-017": ["--filter", "vel_cbf", "--v_max", "0.02", "--gamma", "0.3"],
    "EXP-018": ["--filter", "vel_cbf", "--v_max", "0.03", "--gamma", "0.3"],
    "EXP-019": ["--filter", "vel_cbf", "--v_max", "0.02", "--gamma", "1.0"],
    # 마찰 인지 속도 CBF: EXP-017..019 와 v_max·γ 동일, μ_min = 무작위화 하한 0.3 만 추가
    "EXP-020": ["--filter", "vel_cbf", "--v_max", "0.02", "--gamma", "0.3", "--mu_min", "0.3"],
    "EXP-021": ["--filter", "vel_cbf", "--v_max", "0.03", "--gamma", "0.3", "--mu_min", "0.3"],
    "EXP-022": ["--filter", "vel_cbf", "--v_max", "0.02", "--gamma", "1.0", "--mu_min", "0.3"],
    # 적응형 μ 추정 속도 CBF: EXP-020..022 와 v_max·γ 동일, μ̂ 초기값 0.3, 상한 0.8, F_z margin 1.0 N (센서 사양 3σ). val 점검 후 test.
    "EXP-023": ["--filter", "adaptive_vel_cbf", "--v_max", "0.02", "--gamma", "0.3", "--mu_min", "0.3", "--mu_max", "0.8", "--fz_margin", "1.0"],
    "EXP-024": ["--filter", "adaptive_vel_cbf", "--v_max", "0.03", "--gamma", "0.3", "--mu_min", "0.3", "--mu_max", "0.8", "--fz_margin", "1.0"],
    "EXP-025": ["--filter", "adaptive_vel_cbf", "--v_max", "0.02", "--gamma", "1.0", "--mu_min", "0.3", "--mu_max", "0.8", "--fz_margin", "1.0"],
    # 개정 1: EXP-023..025 와 동일 + 구멍 추정 위치에서 축별 26 mm 이상 떨어진 표면에서만 μ̂ 갱신
    "EXP-026": ["--filter", "adaptive_vel_cbf", "--v_max", "0.02", "--gamma", "0.3", "--mu_min", "0.3", "--mu_max", "0.8", "--fz_margin", "1.0", "--xy_clear_min", "0.026"],
    "EXP-027": ["--filter", "adaptive_vel_cbf", "--v_max", "0.03", "--gamma", "0.3", "--mu_min", "0.3", "--mu_max", "0.8", "--fz_margin", "1.0", "--xy_clear_min", "0.026"],
    "EXP-028": ["--filter", "adaptive_vel_cbf", "--v_max", "0.02", "--gamma", "1.0", "--mu_min", "0.3", "--mu_max", "0.8", "--fz_margin", "1.0", "--xy_clear_min", "0.026"],
}


def existing_run(e, base_run_id, split):
    """같은 (실험, 부모 run) 의 기존 filter_eval run. 반환: (run_dir or None, 해당 split 평가 존재 여부)."""
    for m in sorted((ROOT / "runs" / e).glob("*/manifest.json")):
        man = json.loads(m.read_text(encoding="utf-8"))
        cfg = (m.parent / "config_resolved.yaml").read_text(encoding="utf-8")
        if man.get("kind") == "filter_eval" and f"run_id: {base_run_id}" in cfg:
            return m.parent, any((m.parent / "evals").glob(f"*__{split}__*"))
    return None, False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--base_experiment", default="EXP-002")
    ap.add_argument("--parallel", type=int, default=6)
    ap.add_argument("--n", type=int, default=100)
    ap.add_argument("--only", nargs="*", default=None)
    ap.add_argument("--split", choices=["val", "test"], default="test")
    a = ap.parse_args()
    bases = [rd for rd in sorted((ROOT / "runs" / a.base_experiment).glob("*/"))
             if json.loads((rd / "manifest.json").read_text(encoding="utf-8"))["status"] == "completed"]
    jobs = []
    for e, s in SETTINGS.items():
        if a.only and e not in a.only:
            continue
        for rd in bases:
            prev, done = existing_run(e, rd.name, a.split)
            if done:
                print(f"건너뜀 (이미 {a.split} 평가 있음): {e} <- {rd.name}")
                continue
            jobs.append((e, s + (["--resume_run", str(prev)] if prev else []), rd))
    (ROOT / "logs").mkdir(exist_ok=True)

    def run(j):
        e, s, rd = j
        with open(ROOT / "logs" / f"filter_{e}_{a.split}_{rd.name}.log", "w", encoding="utf-8") as f:
            return subprocess.run([sys.executable, "scripts/eval_filtered.py", "--experiment", e, "--base_run", str(rd), "--n", str(a.n),
                                   "--split", a.split, *s], cwd=ROOT, stdout=f, stderr=subprocess.STDOUT).returncode
    with ThreadPoolExecutor(a.parallel) as ex:
        rcs = list(ex.map(run, jobs))
    print({f"{e}<-{rd.name}": rc for (e, _, rd), rc in zip(jobs, rcs)})


if __name__ == "__main__":
    main()
