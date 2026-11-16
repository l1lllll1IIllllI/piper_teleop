"""출처별 결과 → 공통 평가 기록 casil-eval 1.0 (2026-11-03, exp006 E).

- from_t4_run(run_dir)            : 시뮬 T4 결과 폴더(config.json + episodes.jsonl) → source sim_t4, 판정 sim_privileged
- from_plan_episode(npz)          : exp006 C 계획 에피소드 → source kinematic_expert / human_video / sim_single_arm_plan, 조립 판정 없음
- from_video_report(report.json)  : video_to_piper 보고 → source human_video, 손 추정 품질만
- from_deploy_run(run.jsonl, trial): D 실행기 기록 + (선택) 사람이 채운 실기 시험지 → real_robot 또는 real_robot_dry_run
"""
from __future__ import annotations
import json, os
import numpy as np
from casil.single_arm.eval_record import new_record, unit, validate

TAU_DAMAGE_SIM = 4.0          # ThreadSpec.tau_damage (시뮬 가정값) — 시뮬 '과조임' 판정 기준


def _split_from(tag, seed0):
    t = (tag or "").lower()
    for s in ("heldout", "val", "dev", "test"):
        if s in t:
            return s
    return "dev" if seed0 < 100000 else ("heldout" if seed0 < 500000 else "val")


def from_t4_run(run_dir):
    cfg = json.load(open(os.path.join(run_dir, "config.json"), encoding="utf-8"))
    args = cfg["args"]
    t4kw = json.loads(args.get("t4_kw") or "{}")
    pol = t4kw.get("skill_policy")
    split = _split_from(args.get("tag"), int(args.get("seed0", 0)))
    recs = []
    for line in open(os.path.join(run_dir, "episodes.jsonl"), encoding="utf-8"):
        ep = json.loads(line)
        r = new_record("%s:seed%d" % (os.path.basename(run_dir), ep["seed"]), "sim_t4", split,
                       policy_id=(pol or {}).get("ckpt", "scripted_expert"), kind="closed_loop_policy" if pol else "expert",
                       ddim_steps=((pol or {}).get("infer_kw") or {}).get("ddim_steps"), product="UTTER (sim 치수 가정)",
                       layout="T4 bimanual (sim)", config=args.get("tag"), provenance=dict(run_dir=run_dir, tag=args.get("tag")))
        units, saf_steps, saf_int, corr_max, corr_sum, wmax, peaks = [], 0, 0, 0.0, 0.0, None, []
        for arm, entries in (ep.get("log") or {}).items():
            for e in entries:
                eng, lock = bool(e.get("end_engaged")), bool(e.get("end_locked"))
                dmg = bool(e.get("phase") == "damaged" or any(p.get("damaged") for p in ep.get("per_leg", []) if p.get("hole") == e["hole"]))
                if lock and not dmg:
                    ft = "none"
                elif dmg:
                    ft = "damage"
                elif eng:
                    ft = "released_early" if e.get("phase") == "done" else "timeout"
                else:
                    ft = "not_engaged"
                pk = e.get("peak_tau")
                if pk is not None:
                    peaks.append(pk)
                units.append(unit(e["hole"], inserted=True if eng else None, engaged=eng, full_seat=lock, judged_by="sim_privileged",
                                  regrasps_robot=e.get("regrasps"), t_complete_s=round(e["t_end"] - e["t_start"], 2) if lock else None,
                                  failure_type=ft, damage=dmg, overtighten=(pk >= TAU_DAMAGE_SIM) if pk is not None else None, slip=None,
                                  evidence=dict(arm=arm, phase=e.get("phase"), peak_tau_sim=pk, peak_force_sim=e.get("peak_force"))))
                if e.get("safety_steps"):
                    saf_steps += e["safety_steps"]; saf_int += e.get("safety_intervened", 0)
                    corr_max = max(corr_max, e.get("safety_max_corr_rad", 0.0)); corr_sum += e.get("safety_mean_corr_rad", 0.0) * e["safety_steps"]
                    if e.get("safety_max_tau") is not None:
                        wmax = max(wmax or 0.0, e["safety_max_tau"])
        pc = ep.get("percep") or {}
        if pc.get("fail"):
            units.append(unit(None, failure_type="perception", evidence=dict(percep_fail=pc.get("fail"))))
        r["outcome"] = dict(units=units, episode_success=bool(ep.get("success")), success_rule="T4 sim: 다리 4 개 모두 잠김 & 손상 없음 (특권 판정)")
        if pc.get("hole_err_mm"):
            r["perception"]["part_pose"] = dict(hole_err_mm=pc["hole_err_mm"], leg_tip_err_mm=[v for k, v in pc.items() if k.endswith("_tip_err_mm")],
                                                reference="sim_privileged_gt")
        if saf_steps:
            r["safety"] = dict(kind=((pol or {}).get("safety") or {}).get("kind"), steps=saf_steps, intervened=saf_int,
                               intervention_rate=round(saf_int / saf_steps, 5), corr_max_rad=corr_max, corr_mean_rad=round(corr_sum / saf_steps, 6),
                               max_wrist_tau=wmax)
        r["torque"]["wrist"] = dict(obs_source="sim_servo_force", units="N·m (시뮬 joint6 서보 힘)", max_abs=wmax)
        r["torque"]["thread"]["sim_diag_peak_Nm"] = max(peaks) if peaks else None
        r["notes"].append("inserted 는 맞물림 전 단계를 따로 기록하지 않아 맞물리지 않은 구멍은 None. slip 미추적. 과조임 = 시뮬 나사 토크 ≥ 4.0 N·m (가정 손상 기준)")
        recs.append(validate(r))
    return recs


def from_plan_episode(npz_path):
    from casil.single_arm.demo_dataset import load_episode
    ep_id, plan, attrs, has = load_episode(npz_path)
    st = attrs["source_type"]
    src = {"kinematic_expert": "kinematic_expert", "human_video": "human_video"}.get(st, "sim_single_arm_plan")
    r = new_record(ep_id, src, attrs.get("split"), policy_id=None, kind="expert" if st == "kinematic_expert" else "none",
                   product=attrs.get("product"), layout=attrs.get("layout"), config="%s|%s" % (os.path.basename(os.path.dirname(npz_path)), attrs.get("layout")),
                   provenance=dict(file=npz_path))
    s = plan.get("summary") or {}
    r["kinematics"] = dict(usable=bool(plan.get("usable")), excluded_reasons=plan.get("excluded_reasons"),
                           ik_fail=s.get("ik_fail_rows"), collision=s.get("collision_rows"), joint_limit=None,
                           time_scale_k=s.get("time_scale_k"), vmax_after=s.get("vmax_after"), amax_after=s.get("amax_after"),
                           planned_duration_s=s.get("duration_s"), planned_robot_regrasps=s.get("robot_regrasps"),
                           frac_robot_added=s.get("frac_robot_added"), j6_range=s.get("j6_range_used"), obs_source=s.get("obs_source"))
    r["notes"].append("계획(운동학)만 — 실행·접촉 없음, 조립 판정 없음")
    return validate(r)


def from_video_report(report_path, episode_id=None):
    rep = json.load(open(report_path, encoding="utf-8"))
    hq = rep.get("hand_quality", {})
    cr = (rep.get("leg_traj") or {}).get("constraint_residual") or {}
    r = new_record(episode_id or os.path.basename(os.path.dirname(report_path)), "human_video", None, provenance=dict(report=report_path))
    r["perception"]["hand"] = dict(valid_frac=hq.get("valid_frac"), usable_frac_after_interp=hq.get("usable_frac_after_interp"),
                                   longest_gap_s=hq.get("longest_gap_s"), depth_ratio_median=hq.get("depth_ratio_median"),
                                   constraint_residual_mm=cr.get("tip_mm_median"), calibration=(rep.get("leg_traj") or {}).get("calibration"),
                                   gt_available=False)
    r["kinematics"] = dict(usable=bool((rep.get("plan") or {}).get("usable")), excluded_reasons=(rep.get("plan") or {}).get("excluded_reasons"))
    r["notes"].append("손 추정 품질은 자기 일관성·교차 확인 지표 (정답 없음)")
    return validate(r)


def from_deploy_run(run_jsonl, trial_json=None):
    rows = [json.loads(l) for l in open(run_jsonl, encoding="utf-8") if l.strip()]
    trial = json.load(open(trial_json, encoding="utf-8")) if trial_json else {}
    armed = bool(trial.get("armed_real_motion"))
    src = "real_robot" if armed else "real_robot_dry_run"
    acts = [a for r in rows for a in (r.get("actions") or [])]
    acc = [a for a in acts if a.get("accepted")]
    kinds = sorted({a["kind"] for a in acts})
    r = new_record(trial.get("trial_id") or os.path.basename(run_jsonl), src, trial.get("split"), policy_id=trial.get("policy_id"),
                   kind=kinds[0] if len(kinds) == 1 else ("none" if not kinds else "closed_loop_policy"), product=trial.get("product"),
                   layout=trial.get("layout_id"), config=trial.get("config") or "/".join(kinds) or None,
                   provenance=dict(run=run_jsonl, trial=trial_json, action_kinds=kinds))
    q = lambda v: None if not v else dict(median=round(float(np.median(v)), 2), p95=round(float(np.percentile(v, 95)), 2), max=round(float(np.max(v)), 2))
    ticks = len(rows)
    holds = sum(1 for x in rows if x.get("decision") == "hold")
    r["timing"] = dict(infer_ms=q([1000 * a["t_infer_s"] for a in acts if a.get("t_infer_s") is not None]),
                       obs_age_ms=q([1000 * a["age"] for a in acc if a.get("age") is not None]),
                       rejected_actions=len(acts) - len(acc), offered_actions=len(acts), hold_ticks=holds, ticks=ticks,
                       stopped=any(x.get("decision") == "stopped" for x in rows))
    corr = [float(np.max(np.abs(np.asarray(x["cmd_applied"]["q"]) - np.asarray(x["cmd_orig"])))) for x in rows
            if x.get("cmd_applied") and x.get("cmd_orig") is not None]
    r["safety"] = dict(kind="supervisor_reject_hold", steps=ticks, intervened=len(acts) - len(acc) + holds,
                       intervention_rate=round((len(acts) - len(acc)) / max(1, len(acts)), 4), hold_tick_rate=round(holds / max(1, ticks), 4),
                       corr_max_rad=max(corr) if corr else 0.0, corr_mean_rad=float(np.mean(corr)) if corr else 0.0,
                       reject_reasons=sorted({a["reason"].split(" ")[0] for a in acts if not a.get("accepted")}))
    eff = [x["effort_obs"][5] for x in rows if x.get("effort_obs")]
    r["torque"]["wrist"] = dict(obs_source="sdk_effort_raw" if eff else None, units="SDK effort 원값 (단위 미확정)" if eff else None,
                                max_abs=max(abs(e) for e in eff) if eff else None)
    th = trial.get("thread_torque") or {}
    r["torque"]["thread"] = dict(sim_diag_peak_Nm=None, real_measured_Nm=th.get("measured_Nm"), instrument=th.get("instrument"))
    if trial.get("units"):
        r["outcome"] = dict(units=[unit(**u) for u in trial["units"]], episode_success=trial.get("episode_success"),
                            success_rule=trial.get("success_rule"))
    if not armed:
        r["notes"].append("dry-run: 장치에 명령을 보내지 않음 — 조립 판정 대상 아님")
        if any(u.get(k) is not None for u in (r["outcome"]["units"] or []) for k in ("inserted", "engaged", "full_seat")):
            raise ValueError("dry-run 기록에 조립 판정을 넣을 수 없음")
    return validate(r)
