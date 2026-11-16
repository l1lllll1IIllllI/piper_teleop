"""공통 평가 기록 'casil-eval 1.0' (2026-11-03, exp006 E). 시뮬·계획·사람 영상·실기 결과를 같은 칸에 담되 출처를 섞지 않는다.

원칙
- None = 측정·판정하지 않음. 0 이나 False 로 채우지 않는다.
- 성공 판정(inserted / engaged / full_seat)에는 judged_by 가 반드시 있어야 한다:
    sim_privileged (시뮬 특권 상태) | human_visual (사람 눈 확인 — 절차는 spec/real_trial_template.json) | gauge_or_tool (틈새 게이지·토크 렌치 등)
  judged_by 가 없으면 세 값 모두 None 이어야 한다 (예: 계획만 있고 실행하지 않은 에피소드).
- 나사(체결) 토크: thread.sim_diag_peak_Nm (시뮬 진단, 특권) 와 thread.real_measured_Nm (실측, 계측기 기록 필수) 를 다른 칸에 둔다.
  실기 기록에 시뮬 값을, 시뮬 기록에 실측 칸을 넣으면 검증 오류.
- 손목 토크: wrist.obs_source = sim_servo_force (시뮬 joint6 서보 힘) | sdk_effort_raw (Piper SDK effort 원값, 단위 미확정) — 나사 토크와 다름.
- 집계는 source × split 단위로만 (aggregate). 출처를 합친 성공률을 만들지 않는다.
"""
from __future__ import annotations
import json, math, time
import numpy as np

SCHEMA = "casil-eval 1.0"
SOURCES = ("sim_t4", "sim_single_arm_plan", "kinematic_expert", "human_video", "real_robot", "real_robot_dry_run")
JUDGES = ("sim_privileged", "human_visual", "gauge_or_tool")
FAILURES = ("none", "perception", "ik_or_collision", "not_inserted", "not_engaged", "cross_thread", "partial_seat", "released_early",
            "timeout", "damage", "slip", "comm_or_latency", "safety_stop", "operator_abort", "other")
KINDS = ("closed_loop_policy", "open_loop_replay", "expert", "none")


class RecordError(ValueError):
    pass


def new_record(episode_id, source, split=None, policy_id=None, kind="none", **kw):
    r = dict(schema=SCHEMA, episode_id=str(episode_id), source=source, split=split, config=kw.pop("config", None),
             created=time.strftime("%Y-%m-%d %H:%M:%S"),
             policy=dict(id=policy_id, kind=kind, ddim_steps=kw.pop("ddim_steps", None)),
             product=kw.pop("product", None), layout=kw.pop("layout", None),
             perception=dict(hand=None, part_pose=None),
             kinematics=None, outcome=dict(units=None, episode_success=None, success_rule=None),
             timing=None, safety=None,
             torque=dict(wrist=dict(obs_source=None, units=None, max_abs=None),
                         thread=dict(sim_diag_peak_Nm=None, real_measured_Nm=None, instrument=None)),
             notes=[], provenance=kw.pop("provenance", {}))
    r.update(kw)
    return r


def unit(hole, inserted=None, engaged=None, full_seat=None, judged_by=None, **kw):
    u = dict(hole=hole, inserted=inserted, engaged=engaged, full_seat=full_seat, judged_by=judged_by,
             regrasps_robot=None, regrasps_human=None, t_complete_s=None, failure_type=None, damage=None, overtighten=None, slip=None,
             evidence=None)
    u.update(kw)
    return u


def validate(r):
    if r.get("schema") != SCHEMA:
        raise RecordError("schema")
    if r["source"] not in SOURCES:
        raise RecordError("source %r" % r["source"])
    if r["policy"]["kind"] not in KINDS:
        raise RecordError("policy.kind %r" % r["policy"]["kind"])
    units = r["outcome"]["units"]
    if units is not None:
        for u in units:
            judged = u.get("judged_by")
            vals = [u.get(k) for k in ("inserted", "engaged", "full_seat")]
            if judged is None and any(v is not None for v in vals):
                raise RecordError("판정자 없이 성공 판정: hole %s" % u.get("hole"))
            if judged is not None and judged not in JUDGES:
                raise RecordError("judged_by %r" % judged)
            if r["source"].startswith("real_robot") and judged == "sim_privileged":
                raise RecordError("실기 기록에 시뮬 판정")
            if r["source"].startswith("sim") and judged in ("human_visual", "gauge_or_tool"):
                raise RecordError("시뮬 기록에 실기 판정")
            if u.get("failure_type") is not None and u["failure_type"] not in FAILURES:
                raise RecordError("failure_type %r" % u["failure_type"])
            if u.get("full_seat") and u.get("engaged") is False:
                raise RecordError("체결인데 맞물림 False")
    if r["source"] in ("sim_single_arm_plan", "kinematic_expert", "human_video") and units is not None:
        if any(u.get(k) is not None for u in units for k in ("inserted", "engaged", "full_seat")):
            raise RecordError("실행하지 않은 출처(%s)에 조립 판정" % r["source"])
    th = r["torque"]["thread"]
    if r["source"].startswith("real_robot") and th.get("sim_diag_peak_Nm") is not None:
        raise RecordError("실기 기록에 시뮬 나사 토크")
    if r["source"].startswith("sim") and th.get("real_measured_Nm") is not None:
        raise RecordError("시뮬 기록에 나사 토크 실측값")
    if th.get("real_measured_Nm") is not None and not th.get("instrument"):
        raise RecordError("나사 토크 실측값에 계측기 기록 없음")
    wsrc = r["torque"]["wrist"]["obs_source"]
    if wsrc is not None and wsrc not in ("sim_servo_force", "sdk_effort_raw"):
        raise RecordError("wrist.obs_source %r" % wsrc)
    return r


# ---------------------------------------------------------------- 집계
def wilson(k, n, z=1.96):
    if n == 0:
        return None
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return [round(c - h, 3), round(c + h, 3)]


def _rate(vals):
    v = [x for x in vals if x is not None]
    if not v:
        return None
    k = int(sum(bool(x) for x in v))
    return dict(k=k, n=len(v), rate=round(k / len(v), 3), wilson95=wilson(k, len(v)), not_judged=len(vals) - len(v))


def _q(vals):
    v = [x for x in vals if x is not None]
    if not v:
        return None
    return dict(n=len(v), median=round(float(np.median(v)), 4), p95=round(float(np.percentile(v, 95)), 4), max=round(float(np.max(v)), 4))


def aggregate(records):
    """source × split × config 별 요약. 출처도, 설정(정책·스텝·안전층·배치)도 합치지 않는다."""
    groups = {}
    for r in records:
        validate(r)
        groups.setdefault("%s/%s/%s" % (r["source"], r.get("split") or "unsplit", r.get("config") or r["policy"].get("id") or "-"), []).append(r)
    out = {}
    for key, rs in sorted(groups.items()):
        units = [u for r in rs for u in (r["outcome"]["units"] or [])]
        fails = {}
        for u in units:
            if u.get("failure_type") not in (None, "none"):
                fails[u["failure_type"]] = fails.get(u["failure_type"], 0) + 1
        judges = sorted({u["judged_by"] for u in units if u.get("judged_by")})
        saf = [r["safety"] for r in rs if r.get("safety")]
        tim = [r["timing"] for r in rs if r.get("timing")]
        kin = [r["kinematics"] for r in rs if r.get("kinematics")]
        hand = [r["perception"]["hand"] for r in rs if r["perception"].get("hand")]
        part = [r["perception"]["part_pose"] for r in rs if r["perception"].get("part_pose")]
        out[key] = dict(
            n_episodes=len(rs),
            episode_success=_rate([r["outcome"]["episode_success"] for r in rs]),
            unit_inserted=_rate([u.get("inserted") for u in units]), unit_engaged=_rate([u.get("engaged") for u in units]),
            unit_full_seat=_rate([u.get("full_seat") for u in units]), judged_by=judges,
            damage=_rate([u.get("damage") for u in units]), overtighten=_rate([u.get("overtighten") for u in units]),
            slip=_rate([u.get("slip") for u in units]), failure_types=fails,
            regrasps_robot=_q([u.get("regrasps_robot") for u in units]), t_complete_s=_q([u.get("t_complete_s") for u in units]),
            safety_intervention_rate=_q([s.get("intervention_rate") for s in saf]), safety_corr_max_rad=_q([s.get("corr_max_rad") for s in saf]),
            infer_ms_p95=_q([(t.get("infer_ms") or {}).get("p95") for t in tim]), obs_age_ms_p95=_q([(t.get("obs_age_ms") or {}).get("p95") for t in tim]),
            rejected_actions=_q([t.get("rejected_actions") for t in tim]),
            ik_fail=_q([k.get("ik_fail") for k in kin]), collision=_q([k.get("collision") for k in kin]), time_scale_k=_q([k.get("time_scale_k") for k in kin]),
            hand_valid_frac=_q([h.get("valid_frac") for h in hand]), hand_constraint_residual_mm=_q([h.get("constraint_residual_mm") for h in hand]),
            hole_err_mm=_q([e for p in part for e in (p.get("hole_err_mm") or [])]), part_pose_reference=sorted({p.get("reference") for p in part if p.get("reference")}),
            wrist_tau_max=_q([r["torque"]["wrist"].get("max_abs") for r in rs]),
            thread_tau_sim_diag_peak=_q([r["torque"]["thread"].get("sim_diag_peak_Nm") for r in rs]),
            thread_tau_real_measured=_q([r["torque"]["thread"].get("real_measured_Nm") for r in rs]))
    return out


def save_jsonl(path, records):
    with open(path, "w", encoding="utf-8") as f:
        for r in records:
            f.write(json.dumps(validate(r), ensure_ascii=False, default=float) + "\n")


def load_jsonl(path):
    return [validate(json.loads(l)) for l in open(path, encoding="utf-8") if l.strip()]
