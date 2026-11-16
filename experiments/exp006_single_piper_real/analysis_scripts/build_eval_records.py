"""exp006 E: 여러 출처 결과 → 공통 평가 기록(casil-eval 1.0) jsonl + 출처×split 요약.

  python build_eval_records.py --out results/eval_records/<이름> \
      [--t4 <T4 결과 폴더> …] [--plan <에피소드 폴더> …] [--video_report <report.json> …] [--deploy <run.jsonl>[::<trial.json>] …]

출력: records.jsonl (검증 통과 기록만), summary.json, summary.md (출처를 섞지 않은 표).
"""
import argparse, glob, json, os, sys
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path.insert(0, ROOT)


def fmt_rate(x):
    return "—" if not x else "%d/%d (%.2f) [%s–%s]%s" % (x["k"], x["n"], x["rate"], x["wilson95"][0], x["wilson95"][1],
                                                         " 미판정 %d" % x["not_judged"] if x["not_judged"] else "")


def fmt_q(x, k="median"):
    return "—" if not x else "%g" % x[k]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--t4", nargs="*", default=[])
    ap.add_argument("--plan", nargs="*", default=[])
    ap.add_argument("--video_report", nargs="*", default=[])
    ap.add_argument("--deploy", nargs="*", default=[])
    a = ap.parse_args()
    from casil.single_arm.eval_convert import from_t4_run, from_plan_episode, from_video_report, from_deploy_run
    from casil.single_arm.eval_record import aggregate, save_jsonl
    out = a.out if os.path.isabs(a.out) else os.path.join(ROOT, a.out)
    assert not os.path.exists(out), out
    os.makedirs(out)
    recs = []
    for d in a.t4:
        recs += from_t4_run(d)
    for d in a.plan:
        recs += [from_plan_episode(p) for p in sorted(glob.glob(os.path.join(d, "ep_*.npz")))]
    for p in a.video_report:
        recs.append(from_video_report(p))
    for s in a.deploy:                                   # "run.jsonl" 또는 "run.jsonl::trial.json"
        run, _, trial = s.partition("::")
        recs.append(from_deploy_run(run, trial or None))
    save_jsonl(os.path.join(out, "records.jsonl"), recs)
    summ = aggregate(recs)
    json.dump(summ, open(os.path.join(out, "summary.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    L = ["# 평가 기록 요약 (casil-eval 1.0)", "", "출처 × split × 설정 별. 출처·설정을 합친 값 없음. '—' = 측정·판정 안 함 (또는 그 기록에 해당 칸 없음).", "",
         "| 출처/split/설정 | 에피소드 | 에피소드 성공 | 구멍 맞물림 | 구멍 완전 체결 | 판정자 | 손상 | 실패 유형 | 안전층 개입률(중앙) | 추론 p95 ms(중앙) | IK 실패(중앙) | 나사 토크 시뮬 진단 최대(중앙) |",
         "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for k, s in summ.items():
        L.append("| %s | %d | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s |" % (
            k, s["n_episodes"], fmt_rate(s["episode_success"]), fmt_rate(s["unit_engaged"]), fmt_rate(s["unit_full_seat"]),
            ",".join(s["judged_by"]) or "—", fmt_rate(s["damage"]), json.dumps(s["failure_types"], ensure_ascii=False) if s["failure_types"] else "—",
            fmt_q(s["safety_intervention_rate"]), fmt_q(s["infer_ms_p95"]), fmt_q(s["ik_fail"]), fmt_q(s["thread_tau_sim_diag_peak"])))
    open(os.path.join(out, "summary.md"), "w", encoding="utf-8").write("\n".join(L) + "\n")
    print("\n".join(L))


if __name__ == "__main__":
    main()
