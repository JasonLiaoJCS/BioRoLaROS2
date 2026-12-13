"""Isaac-only V13 subclass; V12 modules and registered tasks stay untouched."""
from __future__ import annotations
import torch
from RedRhex.tasks.direct.redrhex.redrhex_spring_run_v2_env import RedrhexSpringRunV2Env
from RedRhex.tasks.direct.redrhex.spring_run_v2_objective import bounded_buehler_residual_velocity
from . import protocol as p


class ResearchEnv(RedrhexSpringRunV2Env):
    def _debug_print_info(self):
        print('V13 research: six forward-velocity actions; removable reference; NOT production')

    def __init__(self, *args, research_control=None, evaluation=False, **kwargs):
        self.research_control = research_control or p.schedule('D1', 'A', 0)
        self.research_evaluation = evaluation
        self.research_ready = False
        super().__init__(*args, **kwargs)
        n, device = self.num_envs, self.device
        self.research_velocity_history = torch.zeros((p.WINDOW, n), device=device)
        self.research_distance = torch.zeros(n, device=device)
        self.research_count = torch.zeros(n, device=device)
        self.research_prior_cost = torch.full((n,), 5., device=device)
        self.research_cursor = 0
        self.research_unsafe = torch.zeros(n, device=device, dtype=torch.bool)
        self.research_reset = torch.zeros_like(self.research_unsafe)
        self.research_reference = torch.zeros((n, 6), device=device)
        self.research_ready = True

    def _command_cycle_period_s(self):
        # Legacy diagnostic buffers use fixed time too; not the reference clock.
        return torch.full_like(self.commands[:, 0], 1.4)

    def _pre_physics_step(self, actions):
        super()._pre_physics_step(actions)
        # Parent projects onto tripods. Restore independent six-action values;
        # only the explicit research_control projection may constrain them.
        self.actions = actions.clamp(-1, 1).clone()
        self._spring_run_invalid_evidence |= ~torch.isfinite(actions).all(dim=1)

    def _apply_action(self):
        self._apply_explicit_torsion_spring()
        if getattr(self, '_action_targets_computed', False):
            self._sample_completed_physics_substep()
            self._apply_sim2real_command_delay(self._requested_target_drive_vel, self._requested_target_abad_pos)
            self._capture_diagnostic_actuator_preclip_velocity()
            return
        actual = torch.remainder(self.robot.data.joint_pos[:, self._main_drive_indices] * self._direction_multiplier, 2 * torch.pi)
        lag = torch.atan2(torch.sin(self._spring_run_v2_reference_phase-actual), torch.cos(self._spring_run_v2_reference_phase-actual))
        self.research_reference = bounded_buehler_residual_velocity(
            self._spring_run_v2_reference_velocity, torch.zeros_like(self.actions), lag,
            residual_fraction=self._spring_run_v2_decoder_residual_fraction,
            phase_lock_gain_s=float(self.cfg.spring_run_phase_lock_gain_s),
            phase_lock_authority=self._spring_run_v2_decoder_seed_authority,
            minimum_reference_fraction=self._spring_run_v2_decoder_minimum_fraction,
            velocity_limit_rad_s=p.LIMIT)
        control = self.research_control
        target = p.target_velocity(self.actions, self.research_reference,
                                   alpha=control['alpha'], independent=control['independent'])
        before = target * self._direction_multiplier
        requested = self._compute_main_drive_targets(before, p.LIMIT)
        self._capture_diagnostic_decoder_target(before, requested, velocity_limit_rad_s=p.LIMIT)
        self._mode_fwd, self._mode_lat, self._mode_diag, self._mode_yaw, self._mode_id = self._resolve_command_modes()
        self._masked_action_norm_main = self.actions.norm(dim=1)
        self._masked_action_norm_abad.zero_()
        self._base_velocity = target
        self._apply_sim2real_command_delay(requested, self._abad_rest_pos.expand(self.num_envs, -1))
        self._action_targets_computed = True
        self._capture_diagnostic_actuator_preclip_velocity()

    def _get_rewards(self):
        # Retain parent accounting/contact/diagnostic updates, discard its reward.
        super()._get_rewards()
        vx = self.base_lin_vel[:, 0]
        self.research_velocity_history[self.research_cursor] = vx
        self.research_cursor = (self.research_cursor + 1) % p.WINDOW
        self.research_count += 1
        self.research_distance += vx * self.step_dt
        recent = self.research_velocity_history.sum(dim=0) / self.research_count.clamp(1, p.WINDOW)
        mean = self.research_distance / (self.research_count * self.step_dt)
        tracking = p.speed_score(mean)
        tracking = torch.where(self.research_count >= p.WINDOW, tracking*p.speed_score(recent), tracking)
        unsafe = self._body_contact | self._spring_run_invalid_evidence | ~torch.isfinite(vx)
        self.research_unsafe |= unsafe
        healthy = ~unsafe
        cost = p.energy_cost(self._spring_run_episode_energy_j, self.research_distance, tracking,
                             healthy & (self.research_count >= p.WINDOW))
        potential = self.research_prior_cost-cost-(self.research_count == 1)*5.
        self.research_prior_cost = cost
        tilt = torch.acos((self.projected_gravity*self.reference_projected_gravity).sum(1).clamp(-1,1))
        safety = -(1.5*self.base_lin_vel[:,1].abs()+.75*self.base_ang_vel[:,2].abs()
                   +1.5*tilt.square()+.25*(self.base_lin_vel[:,2].abs()-1.5).clamp(min=0))*self.step_dt
        reward = (8*tracking*self.step_dt + self.research_control['energy_weight']*potential)*healthy + safety-10*unsafe
        self.extras.setdefault('log', {})['V13/alpha'] = torch.tensor(self.research_control['alpha'], device=self.device)
        self.extras['log']['V13/tracking'] = tracking.mean()
        self.extras['log']['V13/motor_cot'] = cost.mean()
        return torch.nan_to_num(reward).clamp(-50,50)

    def _get_dones(self):
        terminated, timeout = super()._get_dones()
        if self.research_ready:
            self.research_unsafe |= terminated
            self.research_reset |= timeout
        if self.research_evaluation:
            return torch.zeros_like(terminated), torch.zeros_like(timeout)
        return terminated, timeout

    def _reset_idx(self, env_ids):
        super()._reset_idx(env_ids)
        if self.research_ready:
            ids = slice(None) if env_ids is None else env_ids
            self.research_velocity_history[:,ids] = 0
            self.research_distance[ids] = 0
            self.research_count[ids] = 0
            self.research_prior_cost[ids] = 5
            self.research_unsafe[ids] = False
            self.research_reset[ids] = False
