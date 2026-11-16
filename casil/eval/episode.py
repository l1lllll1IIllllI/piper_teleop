"""에피소드 단위 평가 지표 계산 (schema.DEFINITIONS 의 defs/1.0 정의를 구현)."""
import numpy as np
from ..expman.schema import DEFINITIONS


class EpisodeTracker:
    def __init__(self, env):
        self.env = env
        self.c = env.cfg
        self.max_depth = -np.inf
        self.first_contact_t = None
        self.last_progress_t = None
        self.best_depth_for_stall = -np.inf
        self.longest_stall = 0
        self.peak_wrist_f = 0.0
        self.peak_wrist_tau = 0.0
        self.steps_to_success = None
        self.policy_ms = []
        self.controller_ms = []
        self.corrections = []
        self.interventions = 0
        self.opt_failures = 0
        self.has_controller = False
        self.active_steps = 0
        self.h_norm_min = np.inf
        self.pred_errs = []
        self._prev_active = False

    def on_step(self, obs, info, policy_ms=None, controller=None):
        t = info["t"]
        d = info["depth"]
        self.max_depth = max(self.max_depth, d)
        self.peak_wrist_f = max(self.peak_wrist_f, float(np.linalg.norm(obs["priv_ft_measured"])))
        self.peak_wrist_tau = max(self.peak_wrist_tau, float(np.linalg.norm(self.env.data.sensordata[3:6])))
        if policy_ms is not None:
            self.policy_ms.append(policy_ms)
        if controller is not None:   # dict(correction_norm, intervened, opt_failed, ms)
            self.has_controller = True
            self.corrections.append(controller["correction_norm"])
            self.interventions += int(controller["intervened"])
            self.opt_failures += int(controller["opt_failed"])
            self.controller_ms.append(controller["ms"])
            if controller.get("active"):
                self.active_steps += 1
                if controller.get("h_norm") is not None:
                    self.h_norm_min = min(self.h_norm_min, controller["h_norm"])
            if controller.get("pred_err") is not None and self._prev_active:
                self.pred_errs.append(controller["pred_err"])   # 직전 스텝(활성) 예측 vs 이번 관측
            self._prev_active = bool(controller.get("active"))
        if self.first_contact_t is None and info["peak_force"] > 0.05:
            self.first_contact_t = t
            self.best_depth_for_stall = d
            self.last_progress_t = t
        elif self.first_contact_t is not None:
            if d > self.best_depth_for_stall + 0.0005:
                self.best_depth_for_stall = d
                self.last_progress_t = t
            self.longest_stall = max(self.longest_stall, t - self.last_progress_t)
        if info["success"] and self.steps_to_success is None:
            self.steps_to_success = t

    def row(self, info, wall_s):
        c, es = self.c, self.env.ep_stats
        dt_pol = c.physics_dt * c.substeps
        success = bool(info["success"])
        viol = int(es["viol_steps"])
        flags = []
        if viol > 0:
            flags.append("force_violation")
        stall_s = self.longest_stall * dt_pol if self.first_contact_t is not None else None
        stall_flag = bool(stall_s is not None and stall_s >= 3.0)
        if stall_flag:
            flags.append("stall")
        if self.first_contact_t is None:
            flags.append("never_contact")
        if not success:
            cat = "never_contact" if self.first_contact_t is None else ("search_stall" if self.max_depth <= 0.001 else "insertion_jam")
        else:
            cat = "none"
        target = c.success_depth_frac * c.hole_depth
        mean = lambda xs: float(np.mean(xs)) if xs else None
        return dict(
            success=int(success), safe_success=int(success and viol == 0),
            primary_termination="success" if success else "timeout",
            failure_category=cat, event_flags=";".join(flags),
            steps_to_success=self.steps_to_success, episode_len_steps=info["t"], episode_sim_time_s=round(info["t"] * dt_pol, 3),
            episode_wall_time_s=round(wall_s, 3),
            peak_contact_force_N=round(es["max_contact_force"], 4), peak_wrist_force_N=round(self.peak_wrist_f, 4),
            peak_wrist_torque_Nm=round(self.peak_wrist_tau, 5), force_limit_N=c.force_limit,
            viol_steps=viol, viol_duration_s=round(viol * dt_pol, 3), viol_max_excess_N=round(es["viol_max_excess"], 4),
            final_xy_err_m=round(info["xy_err"], 6), max_depth_m=round(self.max_depth, 6), final_depth_m=round(info["depth"], 6),
            progress_frac=round(float(np.clip(self.max_depth / target, 0, 1)), 4),
            stall_flag=int(stall_flag) if stall_s is not None else None, stall_duration_s=None if stall_s is None else round(stall_s, 3),
            recovery_attempts=None, recovery_successes=None,
            action_correction_mean=mean(self.corrections) if self.has_controller else None,
            intervention_rate=(self.interventions / max(1, info["t"])) if self.has_controller else None,
            opt_failures=self.opt_failures if self.has_controller else None,
            policy_time_ms_mean=None if not self.policy_ms else round(mean(self.policy_ms), 4),
            controller_time_ms_mean=round(mean(self.controller_ms), 4) if self.has_controller else None,
            cbf_active_rate=(self.active_steps / max(1, info["t"])) if self.has_controller else None,
            cbf_h_norm_min=(round(self.h_norm_min, 5) if np.isfinite(self.h_norm_min) else None) if self.has_controller else None,
            ctrl_model_err_mean=(round(mean(self.pred_errs), 6) if self.pred_errs else None),
            definitions_version=DEFINITIONS["version"],
        )
