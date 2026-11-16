"""T4 기술 구간 기록기 + h5 쓰기 (schema t4_skill 1.0, 2026-10-31).

T4Task 가 팔마다 쓰는 _ArmEnv 프록시를 감싸, 그 팔이 '기술 구간'(task.ctx[arm] 이 설정된 동안 = ScriptedTwister.run(job))
에 있을 때 팔의 제어 틱마다 (관측, 적용 명령) 을 기록한다.
- 시간 정렬 = T1 schema 1.1 과 같음: 관측 = 구간 시작 직전 상태, 행동 = 첫 물리 스텝 뒤의 ctrl(= q_ref + 적분, 구간 동안 쓰인 명령).
- 전문가가 step(n) 을 n > every 로 부르면(대기) every 스텝씩 나눠 기록 — 물리 결과는 같고 (MuJoCo 스텝은 순차), Lockstep 은
  원래부터 두 팔 요청의 최솟값 단위로 진행하므로 다른 팔과의 교차도 바뀌지 않는다.
- 기록 = 팔 자신의 틱이므로 관측-행동 쌍이 전역 50 Hz 격자보다 정확 (두 팔 틱이 20 스텝 안에서 어긋날 수 있음).
- 라벨 expert_phase = ScriptedTwister.label (insert/twist/regrasp/release) — 학습용 라벨, 관측 아님.
- success (특권, 라벨 전용) = 구간 끝에 그 다리의 나사 잠김 & 손상 없음.
"""
from __future__ import annotations
import json
import numpy as np
import h5py
from casil.policies.skill_bc import skill_frame, FEAT_NAMES, ACT_NAMES, ALIGN, PHASES

SCHEMA = "t4_skill 1.0"


class SkillArmRecorder:
    """_ArmEnv 감싸기: step 만 가로채고 나머지 속성은 그대로 넘김."""

    def __init__(self, aenv, task, arm, every=20):
        self.aenv, self.task, self.arm, self.every = aenv, task, arm, int(every)

    def __getattr__(self, name):
        if name in ("aenv", "task", "arm", "every"):
            raise AttributeError(name)
        return getattr(self.aenv, name)

    def _ctx(self):
        return self.task.ctx.get(self.arm)

    def step(self, n=1):
        ctx = self._ctx()
        if ctx is None:
            return self.aenv.step(n)
        buf = ctx.setdefault("buf", dict(t=[], obs=[], act=[], qref=[], integ=[], label=[]))
        job, env = ctx["job"], self.task.env
        info = job.info
        near = job.cfg.hole in (0, 1)
        while n > 0:
            k = min(n, self.every)
            buf["t"].append(float(env.data.time))
            buf["obs"].append(skill_frame(env, self.arm, info["hole_est"], info.get("tip_offset_hand"), job.grasp_offset(), near))
            buf["label"].append(int(getattr(ctx.get("expert"), "label", -1)))
            self.aenv.step(1)
            qref = env.q_ref[self.arm] if env.q_ref[self.arm] is not None else env.data.ctrl[env.act[self.arm]]
            q_at_obs = buf["obs"][-1][:6]
            buf["act"].append(np.r_[env.data.ctrl[env.act[self.arm]] - q_at_obs, env.data.ctrl[env.grip[self.arm]]].astype(np.float32))
            buf["qref"].append(np.asarray(qref, float).copy())
            buf["integ"].append(bool(env.integrate[self.arm]))
            if k > 1:
                self.aenv.step(k - 1)
            n -= k


def finish_segment(task, arm, job, ev, ctx, seed, split):
    """구간 종료 시 (T4Task.hooks['skill_end']) 버퍼 → 세그먼트 dict. 기록 없으면 None."""
    buf = ctx.get("buf")
    if not buf or not buf["t"]:
        return None
    th = job.thread
    A = lambda k: np.asarray(buf[k])
    return dict(id=f"s{seed}_{arm}_h{job.cfg.hole}", t=A("t") - buf["t"][0], obs=A("obs"), act=A("act"), qref=A("qref"), integ=A("integ"),
                label=A("label").astype(np.int8),
                attrs=dict(seed=int(seed), split=split, arm=arm, hole=int(job.cfg.hole), leg=int(job.cfg.leg), near=bool(job.cfg.hole in (0, 1)),
                           success=bool(th.locked and not th.damaged), locked=bool(th.locked), engaged=bool(th.engaged), damaged=bool(th.damaged),
                           expert_phase_final=str(ev.get("phase")), expert_inserted=str(ev.get("expert_inserted")),
                           tight_detected=bool(ev.get("tight_detected") or False), regrasps=int(ev.get("regrasps") or 0),
                           search_steps=int(ev.get("search_steps") or 0), t_start=float(job.t0 - task.t0), t_end=float(task.env.data.time - task.t0),
                           grasp_off=float(job.grasp_offset()),
                           tip_offset_hand=json.dumps(None if job.info.get("tip_offset_hand") is None else np.asarray(job.info["tip_offset_hand"], float).tolist())))


def write_dataset(path, segments, config, fps=50.0):
    """segments: finish_segment dict 목록. 존재하는 파일은 덮어쓰지 않는다 (호출 쪽에서 확인)."""
    with h5py.File(path, "w") as f:
        f.attrs["schema"] = SCHEMA
        f.attrs["action_alignment"] = ALIGN
        f.attrs["feature_names"] = json.dumps(FEAT_NAMES)
        f.attrs["action_names"] = json.dumps(ACT_NAMES)
        f.attrs["label_names"] = json.dumps(dict(expert_phase=list(PHASES)))
        f.attrs["fps"] = fps
        f.attrs["config"] = json.dumps(config, ensure_ascii=False, default=str)
        f.attrs["success_basis"] = "특권 라벨: 구간 끝 그 다리 나사 잠김(weld) & 손상 없음 — 학습 필터 전용, 관측 아님"
        g0 = f.create_group("segments")
        for s in segments:
            g = g0.create_group(s["id"])
            for k in ("t", "obs", "act", "qref", "integ", "label"):
                g.create_dataset(k, data=s[k], compression="gzip" if k in ("obs", "act", "qref") else None)
            for k, v in s["attrs"].items():
                g.attrs[k] = v
