"""exp007 결과 짝 비교: 실행기(StatTwist, 결정적) vs 손 수준 MLP 정책 (test 50, 시뮬 시간), 시뮬 시간 vs 실시간 (test 앞 20).
짝 부호 검정 = 불일치 쌍의 이항 검정 (양측). 출력 results/exp007/compare_v1.json."""
import glob
import json
import math
import os

R = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
EXPERT = os.path.join(os.path.dirname(R), "datasets_public", "derived", "statgen_twist_v2_expert_deterministic")


def sign_test(b, c):
    n = b + c
    if n == 0:
        return 1.0
    k = min(b, c)
    p = sum(math.comb(n, i) for i in range(0, k + 1)) / 2 ** n
    return min(1.0, 2 * p)


def paired(a, b, seeds):
    both = sum(a[s] and b[s] for s in seeds); only_a = sum(a[s] and not b[s] for s in seeds)
    only_b = sum(b[s] and not a[s] for s in seeds); none = len(seeds) - both - only_a - only_b
    return dict(n=len(seeds), a_success=sum(a[s] for s in seeds), b_success=sum(b[s] for s in seeds), both=both, only_a=only_a, only_b=only_b,
                neither=none, sign_test_p=sign_test(only_a, only_b))


ex = {}
for p in glob.glob(os.path.join(EXPERT, "summary_w*.jsonl")):
    for l in open(p, encoding="utf-8"):
        r = json.loads(l)
        ex[r["seed"]] = bool(r["keep"])
pol = {e["seed"]: bool(e.get("success")) for e in json.load(open(os.path.join(R, "results", "exp007", "policies", "TEST_hand_mlp_s0_simtime.json"), encoding="utf-8"))["episodes"]}
rt_path = os.path.join(R, "results", "exp007", "policies", "REALTIME_hand_mlp_s0_test20.json")
out = dict(expert_vs_policy_test=paired(ex, pol, sorted(s for s in pol if 820000 <= s < 820050)))
out["expert_vs_policy_test"]["a"], out["expert_vs_policy_test"]["b"] = "expert(StatTwist)", "hand-MLP"
if os.path.exists(rt_path):
    RT = json.load(open(rt_path, encoding="utf-8"))
    rt = {e["seed"]: bool(e.get("success")) for e in RT["episodes"]}
    s20 = sorted(rt)
    out["simtime_vs_realtime_test20"] = paired(pol, rt, s20) | dict(a="hand-MLP sim-time", b="hand-MLP realtime")
    out["realtime_latency"] = RT["summary"]
    tt = [(e["seed"], e.get("t_tight")) for e in RT["episodes"]]
    out["realtime_t_tight"] = tt
print(json.dumps(out, ensure_ascii=False, indent=1))
json.dump(out, open(os.path.join(R, "results", "exp007", "compare_v1.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
