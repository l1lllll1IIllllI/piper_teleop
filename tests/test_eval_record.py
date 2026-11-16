"""casil/single_arm/eval_record·eval_convert·torque_timeline 검증 (2026-11-03, exp006 E).  python tests/test_eval_record.py"""
import copy, glob, json, os, sys, tempfile, threading, time
import numpy as np
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "deploy"))
from casil.single_arm.eval_record import new_record, unit, validate, aggregate, RecordError, save_jsonl, load_jsonl, wilson
from casil.single_arm.eval_convert import from_t4_run, from_plan_episode, from_deploy_run
from casil.single_arm.torque_timeline import from_run_jsonl, COLS


def bad(r):
    try:
        validate(r); return False
    except RecordError:
        return True


def test_validation_rules():
    r = new_record("x", "real_robot", "test", kind="closed_loop_policy")
    r["outcome"]["units"] = [unit("h0", engaged=True)]                             # 판정자 없음
    assert bad(r)
    r["outcome"]["units"] = [unit("h0", engaged=True, full_seat=True, judged_by="sim_privileged")]   # 실기에 시뮬 판정
    assert bad(r)
    r["outcome"]["units"] = [unit("h0", inserted=True, engaged=True, full_seat=True, judged_by="human_visual", failure_type="none")]
    validate(r)
    r2 = copy.deepcopy(r); r2["torque"]["thread"]["sim_diag_peak_Nm"] = 0.4; assert bad(r2)      # 실기에 시뮬 나사 토크
    r3 = copy.deepcopy(r); r3["torque"]["thread"]["real_measured_Nm"] = 0.5; assert bad(r3)      # 계측기 없음
    r3["torque"]["thread"]["instrument"] = "토크 드라이버 (모델명)"; validate(r3)
    s = new_record("y", "sim_t4", "val", kind="expert"); s["torque"]["thread"]["real_measured_Nm"] = 0.4; s["torque"]["thread"]["instrument"] = "x"
    assert bad(s)
    p = new_record("z", "kinematic_expert", "train", kind="expert"); p["outcome"]["units"] = [unit("h0", engaged=True, judged_by="sim_privileged")]
    assert bad(p)                                                                  # 실행하지 않은 출처에 조립 판정
    f = copy.deepcopy(r); f["outcome"]["units"][0]["failure_type"] = "magic"; assert bad(f)
    w = copy.deepcopy(r); w["torque"]["wrist"]["obs_source"] = "thread"; assert bad(w)
    e = copy.deepcopy(r); e["outcome"]["units"][0].update(engaged=False, full_seat=True); assert bad(e)
    assert wilson(0, 0) is None and wilson(22, 24)[0] < 0.92 < wilson(22, 24)[1]
    print("ok 검증 규칙 (판정자 필수, 출처별 판정 종류, 시뮬·실측 나사 토크 분리, 계측기, 실패 유형, 손목 토크 출처)")


def test_aggregate_never_mixes():
    a = new_record("a", "sim_t4", "val", kind="expert"); a["outcome"] = dict(units=[unit(0, engaged=True, full_seat=True, judged_by="sim_privileged")], episode_success=True, success_rule="r")
    b = new_record("b", "real_robot", "val", kind="closed_loop_policy"); b["outcome"] = dict(units=[unit(0, engaged=True, full_seat=False, judged_by="human_visual", failure_type="partial_seat")], episode_success=False, success_rule="r")
    c = new_record("c", "real_robot", "val", kind="closed_loop_policy"); c["outcome"] = dict(units=[unit(0)], episode_success=None, success_rule="r")
    d = new_record("d", "sim_t4", "val", kind="expert", config="other_cfg"); d["outcome"] = dict(units=[unit(0, engaged=True, full_seat=False, judged_by="sim_privileged")], episode_success=False, success_rule="r")
    s = aggregate([a, b, c, d])
    assert set(s) == {"sim_t4/val/-", "sim_t4/val/other_cfg", "real_robot/val/-"}, set(s)          # 설정이 다르면 따로
    assert s["real_robot/val/-"]["unit_full_seat"]["n"] == 1 and s["real_robot/val/-"]["unit_full_seat"]["not_judged"] == 1
    assert s["real_robot/val/-"]["failure_types"] == {"partial_seat": 1}
    tmp = tempfile.mkdtemp(); save_jsonl(os.path.join(tmp, "r.jsonl"), [a, b, c]); assert len(load_jsonl(os.path.join(tmp, "r.jsonl"))) == 3
    print("ok 집계: 출처×split×설정 분리, 미판정은 분모에서 빼고 따로 셈")


def test_convert_t4_and_plan():
    runs = sorted(glob.glob(os.path.join(ROOT, "results", "t4", "*val_skill_diffs0_ddim30_exec8*")))
    if runs:
        recs = from_t4_run(runs[0])
        agg = aggregate(recs); assert len(agg) == 1, list(agg)
        s = list(agg.values())[0]
        sm = json.load(open(os.path.join(runs[0], "summary.json"), encoding="utf-8"))
        assert s["n_episodes"] == sm["n"] and s["episode_success"]["k"] == sm["success"], (s["episode_success"], sm["success"])
        locked = sum(v["locked"] for v in sm["per_hole"].values())
        assert s["unit_full_seat"]["k"] == locked, (s["unit_full_seat"], locked)
        print("ok T4 변환: 에피소드 성공 %d/%d, 구멍 잠김 %d — summary.json 과 일치" % (s["episode_success"]["k"], s["n_episodes"], locked))
    eps = sorted(glob.glob(os.path.join(ROOT, "results", "single_arm_demo", "kinexp_candidate_h0_v2_20261103", "ep_*.npz")))
    if eps:
        r = from_plan_episode(eps[0])
        assert r["outcome"]["units"] is None and r["kinematics"]["ik_fail"] == 0
        print("ok 계획 에피소드 변환: 조립 판정 없음, IK 실패", r["kinematics"]["ik_fail"])


def test_deploy_dry_run_and_timeline():
    from piper_runtime.backends import FakePiper
    from piper_runtime.transport import Server, connect
    from piper_runtime.executor import Runtime
    from piper_runtime.pc_client import Client, HoldPolicy
    tmp = tempfile.mkdtemp(); log = os.path.join(tmp, "run.jsonl")
    srv = Server("127.0.0.1", 0); rt = Runtime(FakePiper(), srv.accept, hz=50, simulate=True, log_path=log)
    th = threading.Thread(target=rt.run, args=(1.5,)); th.start(); time.sleep(0.05)
    cl = Client(connect("127.0.0.1", srv.port), HoldPolicy()); t0 = time.monotonic()
    while time.monotonic() - t0 < 1.3:
        cl.step(); time.sleep(0.002)
    th.join(); srv.close(); rt.log.close()
    r = from_deploy_run(log)
    assert r["source"] == "real_robot_dry_run" and r["timing"]["offered_actions"] > 0 and r["outcome"]["units"] is None
    trial = os.path.join(tmp, "trial.json")
    json.dump(dict(trial_id="t", armed_real_motion=False, units=[dict(hole="h0", engaged=True, judged_by="human_visual")]), open(trial, "w"))
    try:
        from_deploy_run(log, trial); raise AssertionError("dry-run 에 판정이 들어가면 안 됨")
    except ValueError:
        pass
    rows = from_run_jsonl(log)
    assert len(rows) > 50 and set(rows[0]) == set(COLS)
    print("ok 실행기 기록 변환: dry-run 기록(제출 %d, 거부 %d, 추론 p95 %s ms), 판정 넣기 거부, 시간축 %d 행"
          % (r["timing"]["offered_actions"], r["timing"]["rejected_actions"], (r["timing"]["infer_ms"] or {}).get("p95"), len(rows)))


if __name__ == "__main__":
    test_validation_rules(); test_aggregate_never_mixes(); test_convert_t4_and_plan(); test_deploy_dry_run_and_timeline()
