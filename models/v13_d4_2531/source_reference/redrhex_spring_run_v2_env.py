# Copyright (c) 2022-2025, The Isaac Lab Project Developers.
# SPDX-License-Identifier: BSD-3-Clause

"""Dynamics-seeded, constrained-efficiency SpringRun v2 environment."""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence

import torch

from isaaclab.utils.math import quat_apply

from .redrhex_env import RedrhexEnv
from .redrhex_spring_run_env import (
    EXPECTED_BODY_CONTACT_NAMES,
    RedrhexSpringRunEnv,
)
from .redrhex_spring_run_v2_env_cfg import RedrhexSpringRunV2EnvCfg
from .spring_run_objective import (
    EXPECTED_FOOT_BODY_NAMES,
    exact_speed_tracking,
    signed_projected_displacement,
)
from .spring_run_v2_objective import (
    CLASSIC_TRIPOD_A,
    CLASSIC_TRIPOD_B,
    bounded_buehler_residual_velocity,
    causal_command_cycle_speed,
    command_conditioned_clock_scale,
    locomotion_viability,
    phase_coherent_residual_cost,
    normalized_effective_participation,
    phase_lag_clock_governor,
    post_transition_cycle_readiness,
    specific_resistance_potential_step,
    spring_energy_accounting_step,
    speed_gated_specific_resistance,
    startup_dense_speed_tracking,
    temporal_alternating_tripod_metrics,
    time_warped_alternating_tripod_seed,
    tripod_coherent_residual_actions,
    viability_shaped_speed_reward,
)


_SPRING_RUN_V2_DEV_SCENARIO_COUNT = 48
_SPRING_RUN_V2_DEV_COMMAND_BANDS = (
    *("low",) * 8,
    *("mid",) * 8,
    *("high",) * 32,
)
_SPRING_RUN_V2_DEV_STATE_INDICES = (
    *range(0, 32, 4),
    0,
    2,
    6,
    10,
    14,
    18,
    22,
    26,
    *range(32),
)
_SPRING_RUN_V2_DEV_ROW_KEYS = {
    "env_slot",
    "scenario_id",
    "command_band",
    "command_m_s",
    "state_index",
    "initial_clock_offset_s",
    "initial_main_joint_phase_error_rad",
    "spring_stiffness_scales",
    "spring_damping_scales",
    "root_local_xy_m",
    "root_yaw_rad",
    "root_linear_velocity_m_s",
    "root_angular_velocity_rad_s",
}
_SPRING_RUN_V2_DEV_SPRING_PHASES = {
    "teacher_efficiency",
    "student_distillation",
}


def _spring_run_v2_dev_number(value: object, *, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be numeric")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


def _spring_run_v2_dev_vector(
    value: object,
    *,
    name: str,
    size: int,
) -> list[float]:
    if (
        not isinstance(value, Sequence)
        or isinstance(value, (str, bytes))
        or len(value) != size
    ):
        raise ValueError(f"{name} must contain exactly {size} values")
    return [
        _spring_run_v2_dev_number(item, name=f"{name}[{index}]")
        for index, item in enumerate(value)
    ]


def _validate_spring_run_v2_dev_scenario_rows(
    rows: object,
    *,
    phase: str,
    command_ladder: object,
) -> tuple[dict[str, object], ...]:
    """Validate and detach the exact 48-row diagnostic reset topology."""

    if (
        not isinstance(rows, Sequence)
        or isinstance(rows, (str, bytes))
        or len(rows) != _SPRING_RUN_V2_DEV_SCENARIO_COUNT
    ):
        raise ValueError("SpringRun v2 DEV scenarios must contain exactly 48 rows")
    if phase not in {
        "teacher_bootstrap",
        "teacher_spring",
        "teacher_efficiency",
        "student_distillation",
    }:
        raise ValueError("SpringRun v2 DEV phase is unsupported")
    if (
        not isinstance(command_ladder, Sequence)
        or isinstance(command_ladder, (str, bytes))
        or len(command_ladder) != 3
    ):
        raise ValueError("SpringRun v2 DEV command ladder must contain three rows")
    commands: dict[str, float] = {}
    for band, command in zip(("low", "mid", "high"), command_ladder, strict=True):
        values = _spring_run_v2_dev_vector(
            command, name=f"command_ladder.{band}", size=3
        )
        if values[0] <= 0.0 or values[1:] != [0.0, 0.0]:
            raise ValueError("SpringRun v2 DEV commands must be positive forward-only rows")
        commands[band] = values[0]

    expected_scenarios = {
        f"{phase}.{band}.s{state_index:02d}": (band, state_index)
        for band, state_index in zip(
            _SPRING_RUN_V2_DEV_COMMAND_BANDS,
            _SPRING_RUN_V2_DEV_STATE_INDICES,
            strict=True,
        )
    }
    normalized: list[dict[str, object]] = []
    scenario_ids: set[str] = set()
    spring_phase = phase in _SPRING_RUN_V2_DEV_SPRING_PHASES
    for slot, row in enumerate(rows):
        if not isinstance(row, Mapping) or set(row) != _SPRING_RUN_V2_DEV_ROW_KEYS:
            raise ValueError(f"SpringRun v2 DEV row {slot} keys are invalid")
        env_slot = row["env_slot"]
        state_index = row["state_index"]
        if isinstance(env_slot, bool) or not isinstance(env_slot, int) or env_slot != slot:
            raise ValueError("SpringRun v2 DEV env slots must be ordered 0..47")
        if isinstance(state_index, bool) or not isinstance(state_index, int):
            raise ValueError(f"SpringRun v2 DEV row {slot} state index is invalid")
        command_band = row["command_band"]
        if command_band not in commands:
            raise ValueError(f"SpringRun v2 DEV row {slot} command band is invalid")
        scenario_id = row["scenario_id"]
        expected = expected_scenarios.get(str(scenario_id))
        if (
            expected is None
            or expected != (command_band, state_index)
            or scenario_id in scenario_ids
        ):
            raise ValueError(f"SpringRun v2 DEV row {slot} scenario identity is invalid")
        scenario_ids.add(scenario_id)
        command_m_s = _spring_run_v2_dev_number(
            row["command_m_s"], name=f"row[{slot}].command_m_s"
        )
        if command_m_s != commands[str(command_band)]:
            raise ValueError(f"SpringRun v2 DEV row {slot} command is not exact")
        clock_offset_s = _spring_run_v2_dev_number(
            row["initial_clock_offset_s"],
            name=f"row[{slot}].initial_clock_offset_s",
        )
        phase_error_rad = _spring_run_v2_dev_number(
            row["initial_main_joint_phase_error_rad"],
            name=f"row[{slot}].initial_main_joint_phase_error_rad",
        )
        if not -0.02 <= clock_offset_s <= 0.02:
            raise ValueError(f"SpringRun v2 DEV row {slot} clock offset is out of range")
        if not -0.02 <= phase_error_rad <= 0.02:
            raise ValueError(f"SpringRun v2 DEV row {slot} phase error is out of range")

        stiffness_value = row["spring_stiffness_scales"]
        damping_value = row["spring_damping_scales"]
        if spring_phase:
            stiffness_scales = _spring_run_v2_dev_vector(
                stiffness_value,
                name=f"row[{slot}].spring_stiffness_scales",
                size=6,
            )
            damping_scales = _spring_run_v2_dev_vector(
                damping_value,
                name=f"row[{slot}].spring_damping_scales",
                size=6,
            )
            if any(not 0.85 <= value <= 1.15 for value in stiffness_scales):
                raise ValueError(
                    f"SpringRun v2 DEV row {slot} stiffness scale is out of range"
                )
            if any(not 0.75 <= value <= 1.25 for value in damping_scales):
                raise ValueError(
                    f"SpringRun v2 DEV row {slot} damping scale is out of range"
                )
        else:
            if stiffness_value is not None or damping_value is not None:
                raise ValueError("D1/D2 DEV rows must not vary spring parameters")
            stiffness_scales = None
            damping_scales = None

        root_xy = _spring_run_v2_dev_vector(
            row["root_local_xy_m"], name=f"row[{slot}].root_local_xy_m", size=2
        )
        root_yaw = _spring_run_v2_dev_number(
            row["root_yaw_rad"], name=f"row[{slot}].root_yaw_rad"
        )
        root_linear_velocity = _spring_run_v2_dev_vector(
            row["root_linear_velocity_m_s"],
            name=f"row[{slot}].root_linear_velocity_m_s",
            size=3,
        )
        root_angular_velocity = _spring_run_v2_dev_vector(
            row["root_angular_velocity_rad_s"],
            name=f"row[{slot}].root_angular_velocity_rad_s",
            size=3,
        )
        if (
            root_xy != [0.0, 0.0]
            or root_yaw != 0.0
            or root_linear_velocity != [0.0, 0.0, 0.0]
            or root_angular_velocity != [0.0, 0.0, 0.0]
        ):
            raise ValueError("SpringRun v2 DEV root state must remain canonical")
        normalized.append(
            {
                "env_slot": slot,
                "scenario_id": scenario_id,
                "command_band": command_band,
                "command_m_s": command_m_s,
                "state_index": state_index,
                "initial_clock_offset_s": clock_offset_s,
                "initial_main_joint_phase_error_rad": phase_error_rad,
                "spring_stiffness_scales": stiffness_scales,
                "spring_damping_scales": damping_scales,
                "root_local_xy_m": root_xy,
                "root_yaw_rad": root_yaw,
                "root_linear_velocity_m_s": root_linear_velocity,
                "root_angular_velocity_rad_s": root_angular_velocity,
            }
        )
    if scenario_ids != set(expected_scenarios):
        raise ValueError("SpringRun v2 DEV scenario population is incomplete")
    return tuple(normalized)


class RedrhexSpringRunV2Env(RedrhexSpringRunEnv):
    """Alternating-tripod residual policy with a speed-first CoT objective."""

    cfg: RedrhexSpringRunV2EnvCfg

    def _debug_print_info(self) -> None:
        phase = str(self.cfg.spring_run_training_phase)
        period_s = self._gait_period_s()
        stance_s = self._stance_duration_s()
        print("\n" + "=" * 70)
        print("RedRHex SpringRun v2 research environment")
        print("=" * 70)
        print(
            "  Active seed: "
            f"T={period_s:.3f} s / stance={stance_s:.3f} s "
            f"/ duty={stance_s / period_s:.3f} / sweep=51 deg"
        )
        print("  Running target: T=.45 s / stance=.17 s / 812 deg/s peak at .21 m/s")
        print("  USD order: [RM,RF,RR,LR,LM,LF]")
        print("  Tripods: classic mirrored A={RF,RR,LM}, B={RM,LR,LF}")
        print("  Contact evidence: six independently ground-filtered foot sensors")
        print(f"  Training phase: {phase}")
        print("  Objective: exact speed first; gated motor CoT second")
        print("  Gate: six loaded/moving legs + balanced alternating tripods")
        print("  Teacher: contact, per-leg spring, impulse, and energy state")
        print("  Student: phase-aware proprioception with 133 ms causal history")
        print("  Status: simulation-only; D0 analytical spring-seed gate required")
        print("=" * 70 + "\n")

    def _setup_buffers(self) -> None:
        super()._setup_buffers()
        shape = (self.num_envs, self.num_main_drive_joints)
        self._spring_run_v2_clock_s = torch.zeros(self.num_envs, device=self.device)
        self._spring_run_v2_asset_phase_offset_rad = torch.full(
            (self.num_envs, 1),
            float(self.cfg.spring_run_asset_phase_offset_rad),
            device=self.device,
        )
        self._spring_run_v2_reference_phase = torch.zeros(shape, device=self.device)
        self._spring_run_v2_reference_velocity = torch.zeros(shape, device=self.device)
        self._spring_run_v2_clock_governor_scale = torch.ones(
            self.num_envs, device=self.device
        )
        self._spring_run_v2_command_clock_scale = torch.ones(
            self.num_envs, device=self.device
        )
        self._spring_run_v2_transition_progress = torch.ones(
            self.num_envs, device=self.device
        )
        self._spring_run_v2_decoder_seed_authority = torch.ones(
            self.num_envs, device=self.device
        )
        self._spring_run_v2_decoder_residual_fraction = torch.zeros(
            self.num_envs, device=self.device
        )
        self._spring_run_v2_decoder_minimum_fraction = torch.ones(
            self.num_envs, device=self.device
        )
        self._spring_run_v2_max_positive_phase_lag_rad = torch.zeros(
            self.num_envs, device=self.device
        )
        self._action_warmup_scale = torch.ones(self.num_envs, device=self.device)
        self._spring_run_v2_previous_effective_position = torch.zeros(
            shape, device=self.device
        )
        self._spring_run_v2_previous_tripod_contact = torch.zeros(
            self.num_envs, 2, dtype=torch.bool, device=self.device
        )
        self._spring_run_v2_normal_force_n = torch.zeros(shape, device=self.device)
        self._spring_run_v2_control_motor_energy_per_leg_j = torch.zeros(
            shape, device=self.device
        )
        self._spring_run_v2_episode_motor_energy_per_leg_j = torch.zeros(
            shape, device=self.device
        )
        self._spring_run_v2_episode_angular_travel_rad = torch.zeros(
            shape, device=self.device
        )
        self._spring_run_v2_episode_normal_impulse_n_s = torch.zeros(
            shape, device=self.device
        )
        self._spring_run_v2_episode_spring_store_j = torch.zeros(
            shape, device=self.device
        )
        self._spring_run_v2_episode_spring_release_j = torch.zeros(
            shape, device=self.device
        )
        self._spring_run_v2_episode_spring_damping_loss_j = torch.zeros(
            shape, device=self.device
        )
        self._spring_run_v2_control_angular_travel_rad = torch.zeros(
            shape, device=self.device
        )
        self._spring_run_v2_control_normal_impulse_n_s = torch.zeros(
            shape, device=self.device
        )
        self._spring_run_v2_control_spring_store_j = torch.zeros(
            shape, device=self.device
        )
        self._spring_run_v2_control_spring_release_j = torch.zeros(
            shape, device=self.device
        )
        self._spring_run_v2_control_spring_damping_loss_j = torch.zeros(
            shape, device=self.device
        )
        self._spring_run_v2_viability_window_steps = max(
            1,
            int(
                math.ceil(
                    float(self.cfg.spring_run_viability_window_s)
                    / float(self.step_dt)
                )
            ),
        )
        window_shape = (
            self._spring_run_v2_viability_window_steps,
            self.num_envs,
            self.num_main_drive_joints,
        )
        self._spring_run_v2_window_motor_energy_per_leg_j = torch.zeros(
            window_shape, device=self.device
        )
        self._spring_run_v2_window_angular_travel_rad = torch.zeros(
            window_shape, device=self.device
        )
        self._spring_run_v2_window_normal_impulse_n_s = torch.zeros(
            window_shape, device=self.device
        )
        self._spring_run_v2_window_spring_damping_loss_per_leg_j = torch.zeros(
            window_shape, device=self.device
        )
        self._spring_run_v2_window_forward_distance_m = torch.zeros(
            self._spring_run_v2_viability_window_steps,
            self.num_envs,
            device=self.device,
        )
        self._spring_run_v2_window_motor_energy_sum_j = torch.zeros(
            shape, device=self.device
        )
        self._spring_run_v2_window_angular_travel_sum_rad = torch.zeros(
            shape, device=self.device
        )
        self._spring_run_v2_window_normal_impulse_sum_n_s = torch.zeros(
            shape, device=self.device
        )
        self._spring_run_v2_window_spring_damping_loss_sum_j = torch.zeros(
            shape, device=self.device
        )
        self._spring_run_v2_window_valid = torch.zeros(
            self._spring_run_v2_viability_window_steps,
            self.num_envs,
            dtype=torch.bool,
            device=self.device,
        )
        self._spring_run_v2_window_sample_count = torch.zeros(
            self.num_envs, dtype=torch.long, device=self.device
        )
        self._spring_run_v2_cycle_mean_speed_m_s = torch.zeros(
            self.num_envs, device=self.device
        )
        self._spring_run_v2_cycle_speed_tracking = torch.zeros(
            self.num_envs, device=self.device
        )
        self._spring_run_v2_cycle_speed_window_ready = torch.zeros(
            self.num_envs, dtype=torch.bool, device=self.device
        )
        self._spring_run_v2_cycle_speed_window_steps = torch.zeros(
            self.num_envs, dtype=torch.long, device=self.device
        )
        self._spring_run_v2_post_transition_sample_count = torch.zeros(
            self.num_envs, dtype=torch.long, device=self.device
        )
        self._spring_run_v2_viability_window_cursor = 0
        self._spring_run_v2_episode_elapsed_s = torch.zeros(
            self.num_envs, device=self.device
        )
        self._spring_run_v2_tripod_coherence_sum = torch.zeros(
            self.num_envs, device=self.device
        )
        self._spring_run_v2_tripod_alternation_sum = torch.zeros(
            self.num_envs, device=self.device
        )
        self._spring_run_v2_tripod_samples = torch.zeros(
            self.num_envs, dtype=torch.long, device=self.device
        )
        self._spring_run_v2_tripod_a_dominant_samples = torch.zeros(
            self.num_envs, device=self.device
        )
        self._spring_run_v2_tripod_b_dominant_samples = torch.zeros(
            self.num_envs, device=self.device
        )
        self._spring_run_v2_tripod_switch_count = torch.zeros(
            self.num_envs, device=self.device
        )
        self._spring_run_v2_tripod_a_to_b_switch_count = torch.zeros(
            self.num_envs, device=self.device
        )
        self._spring_run_v2_tripod_b_to_a_switch_count = torch.zeros(
            self.num_envs, device=self.device
        )
        self._spring_run_v2_tripod_dwell_score_sum = torch.zeros(
            self.num_envs, device=self.device
        )
        self._spring_run_v2_last_tripod_transition_time_s = torch.zeros(
            self.num_envs, device=self.device
        )
        self._spring_run_v2_previous_tripod_dominance = torch.zeros(
            self.num_envs, device=self.device
        )
        self._spring_run_v2_previous_specific_resistance = torch.full(
            (self.num_envs,),
            float(self.cfg.spring_run_specific_resistance_max),
            device=self.device,
        )
        self._spring_run_v2_current_specific_resistance = torch.full_like(
            self._spring_run_v2_previous_specific_resistance,
            float(self.cfg.spring_run_specific_resistance_max),
        )
        self._spring_run_v2_viable = torch.zeros(
            self.num_envs, dtype=torch.bool, device=self.device
        )
        self._spring_run_v2_viability_score = torch.zeros(
            self.num_envs, device=self.device
        )
        self._spring_run_v2_motion_effective = torch.zeros(
            self.num_envs, device=self.device
        )
        self._spring_run_v2_impulse_effective = torch.zeros(
            self.num_envs, device=self.device
        )
        self._spring_run_v2_motor_effective = torch.zeros(
            self.num_envs, device=self.device
        )
        self._spring_run_v2_phase_sync_events = torch.zeros(
            self.num_envs, device=self.device
        )
        self._spring_run_v2_phase_sync_events_step = torch.zeros(
            self.num_envs, device=self.device
        )
        self._spring_run_v2_history_step = torch.full(
            (self.num_envs,), -1, dtype=torch.long, device=self.device
        )

        for name in (
            "rew_spring_run_v2_tracking",
            "rew_spring_run_v2_efficiency",
            "rew_spring_run_v2_viability",
            "rew_spring_run_v2_residual",
            "diag_spring_run_v2_specific_resistance",
            "diag_spring_run_v2_viable",
            "diag_spring_run_v2_motion_effective",
            "diag_spring_run_v2_impulse_effective",
            "diag_spring_run_v2_motor_effective",
            "diag_spring_run_v2_tripod_coherence",
            "diag_spring_run_v2_tripod_alternation",
            "diag_spring_run_v2_episode_mean_speed_tracking",
            "diag_spring_run_v2_combined_speed_tracking",
            "diag_spring_run_v2_training_speed_tracking",
            "diag_spring_run_v2_cycle_mean_speed",
            "diag_spring_run_v2_cycle_speed_tracking",
            "diag_spring_run_v2_residual_imbalance",
            "diag_spring_run_v2_residual_common_mode",
            "diag_spring_run_v2_action_saturation_fraction",
            "diag_spring_run_v2_spring_store_j",
            "diag_spring_run_v2_spring_release_j",
            "diag_spring_run_v2_spring_damping_loss_j",
            "diag_spring_run_v2_phase_sync_events",
        ):
            self.episode_sums[name] = torch.zeros(self.num_envs, device=self.device)
        for leg_index in range(self.num_main_drive_joints):
            for prefix in (
                "diag_spring_run_v2_leg_motion",
                "diag_spring_run_v2_leg_impulse",
                "diag_spring_run_v2_leg_motor_energy",
            ):
                self.episode_sums[f"{prefix}_{leg_index}"] = torch.zeros(
                    self.num_envs, device=self.device
                )

    def _phase_value(self, mapping: object) -> object:
        if not isinstance(mapping, dict):
            raise RuntimeError("SpringRun v2 phase mapping must be a dictionary")
        phase = str(self.cfg.spring_run_training_phase)
        if phase not in mapping:
            raise RuntimeError(f"SpringRun v2 has no value for phase {phase!r}")
        return mapping[phase]

    def _gait_period_s(self) -> float:
        return float(self._phase_value(self.cfg.spring_run_phase_gait_period_s))

    def _stance_duration_s(self) -> float:
        return float(
            self._phase_value(self.cfg.spring_run_phase_stance_duration_s)
        )

    def _phase_transition_progress(self) -> torch.Tensor:
        """Return governor-gated per-episode startup progress in ``[0, 1]``."""

        return torch.clamp(
            self._spring_run_v2_transition_progress,
            min=0.0,
            max=1.0,
        )

    @staticmethod
    def _phase_transition_blend(progress: torch.Tensor) -> torch.Tensor:
        """Return a zero-end-slope cubic blend for the capture transition."""

        bounded = torch.clamp(progress, min=0.0, max=1.0)
        return bounded * bounded * (3.0 - 2.0 * bounded)

    def _phase_transition_value(
        self,
        target_mapping: object,
        start_mapping: object,
        *,
        progress: torch.Tensor | None = None,
    ) -> torch.Tensor:
        start = float(self._phase_value(start_mapping))
        target = float(self._phase_value(target_mapping))
        if progress is None:
            progress = self._phase_transition_progress()
        blend = self._phase_transition_blend(progress)
        return start + (target - start) * blend

    def _current_stance_duration_s(
        self, *, progress: torch.Tensor | None = None
    ) -> torch.Tensor:
        """Interpolate from a capturable reset duty to the phase target."""

        period_s = self._gait_period_s()
        target_duty = self._stance_duration_s() / period_s
        start_duty = float(
            self._phase_value(self.cfg.spring_run_phase_start_duty_factor)
        )
        if progress is None:
            progress = self._phase_transition_progress()
        blend = self._phase_transition_blend(progress)
        duty = start_duty + (target_duty - start_duty) * blend
        return duty * period_s

    def configure_spring_run_v2_dev_scenarios(
        self, rows: Sequence[Mapping[str, object]]
    ) -> None:
        """Install one exact diagnostic-only 48-row reset batch.

        Production and formal evaluation never call this method.  Once called,
        every reset re-applies the same slot-indexed commands and physical
        initial conditions; a second configuration attempt is rejected so one
        process cannot silently mix scenario banks.
        """

        if self.num_envs != _SPRING_RUN_V2_DEV_SCENARIO_COUNT:
            raise ValueError("SpringRun v2 DEV scenarios require exactly 48 envs")
        if getattr(self, "_spring_run_v2_dev_scenarios", None) is not None:
            raise RuntimeError("SpringRun v2 DEV scenarios are already configured")
        if self.num_main_drive_joints != 6 or self.num_damper_joints != 6:
            raise RuntimeError("SpringRun v2 DEV scenarios require exactly six legs")
        if str(getattr(self.cfg, "spring_run_training_reset_jitter_kind", "none")) != "none":
            raise ValueError("SpringRun v2 DEV scenarios cannot stack training reset jitter")
        phase = str(self.cfg.spring_run_training_phase)
        command_ladder = self.cfg.spring_run_phase_command_ladders.get(phase)
        scenarios = _validate_spring_run_v2_dev_scenario_rows(
            rows,
            phase=phase,
            command_ladder=command_ladder,
        )
        dtype = self.commands.dtype
        self._spring_run_v2_dev_scenarios = scenarios
        self._spring_run_v2_dev_command_m_s = torch.tensor(
            [row["command_m_s"] for row in scenarios],
            device=self.device,
            dtype=dtype,
        )
        self._spring_run_v2_dev_clock_offset_s = torch.tensor(
            [row["initial_clock_offset_s"] for row in scenarios],
            device=self.device,
            dtype=self._spring_run_v2_clock_s.dtype,
        )
        self._spring_run_v2_dev_main_phase_error_rad = torch.tensor(
            [row["initial_main_joint_phase_error_rad"] for row in scenarios],
            device=self.device,
            dtype=self.robot.data.joint_pos.dtype,
        )
        if phase in _SPRING_RUN_V2_DEV_SPRING_PHASES:
            self._spring_run_v2_dev_spring_stiffness_scale = torch.tensor(
                [row["spring_stiffness_scales"] for row in scenarios],
                device=self.device,
                dtype=self._spring_k.dtype,
            )
            self._spring_run_v2_dev_spring_damping_scale = torch.tensor(
                [row["spring_damping_scales"] for row in scenarios],
                device=self.device,
                dtype=self._spring_d.dtype,
            )
        else:
            self._spring_run_v2_dev_spring_stiffness_scale = torch.ones(
                self.num_envs,
                self.num_damper_joints,
                device=self.device,
                dtype=self._spring_k.dtype,
            )
            self._spring_run_v2_dev_spring_damping_scale = torch.ones_like(
                self._spring_run_v2_dev_spring_stiffness_scale
            )
        self._spring_run_v2_dev_reset_applied = torch.zeros(
            self.num_envs, device=self.device, dtype=torch.bool
        )
        self.external_control = True
        self.commands.zero_()
        self.commands[:, 0] = self._spring_run_v2_dev_command_m_s

    def _spring_run_v2_training_reset_jitter_kind(self) -> str:
        kind = str(
            getattr(self.cfg, "spring_run_training_reset_jitter_kind", "none")
        )
        if kind not in {
            "none",
            "initial_clock",
            "initial_main_joint_phase",
        }:
            raise RuntimeError(f"unsupported SpringRun v2 reset jitter kind {kind!r}")
        if getattr(self, "_spring_run_v2_dev_scenarios", None) is not None:
            if kind != "none":
                raise RuntimeError(
                    "SpringRun v2 DEV scenarios cannot stack training reset jitter"
                )
            return "none"
        return kind

    def _spring_run_v2_training_jitter_range(
        self, name: str
    ) -> tuple[float, float]:
        value = getattr(self.cfg, name, None)
        if (
            not isinstance(value, Sequence)
            or isinstance(value, (str, bytes))
            or len(value) != 2
        ):
            raise RuntimeError(f"{name} must contain exactly two values")
        low = _spring_run_v2_dev_number(value[0], name=f"{name}[0]")
        high = _spring_run_v2_dev_number(value[1], name=f"{name}[1]")
        if (low, high) != (-0.02, 0.02):
            raise RuntimeError(f"{name} must remain exactly [-0.02, 0.02]")
        return low, high

    def _spring_run_v2_sample_training_reset_jitter(
        self,
        env_ids: torch.Tensor,
        *,
        range_name: str,
        dtype: torch.dtype,
    ) -> torch.Tensor:
        low, high = self._spring_run_v2_training_jitter_range(range_name)
        return low + (high - low) * torch.rand(
            len(env_ids), device=self.device, dtype=dtype
        )

    def _apply_spring_run_v2_dev_reset(self, env_ids: torch.Tensor) -> None:
        scenarios = getattr(self, "_spring_run_v2_dev_scenarios", None)
        if scenarios is None:
            return
        if env_ids.ndim != 1 or not bool(
            ((env_ids >= 0) & (env_ids < self.num_envs)).all().item()
        ):
            raise RuntimeError("SpringRun v2 DEV reset received invalid environment ids")

        commands = torch.zeros(
            len(env_ids),
            self.commands.shape[1],
            device=self.device,
            dtype=self.commands.dtype,
        )
        commands[:, 0] = self._spring_run_v2_dev_command_m_s[env_ids]
        self.commands[env_ids] = commands

        root_state = self.robot.data.default_root_state[env_ids].clone()
        root_state[:, :3] += self.scene.env_origins[env_ids]
        root_state[:, :2] = self.scene.env_origins[env_ids, :2]
        root_state[:, 7:] = 0.0
        self.robot.write_root_pose_to_sim(root_state[:, :7], env_ids)
        self.robot.write_root_velocity_to_sim(root_state[:, 7:], env_ids)

        joint_pos = self.robot.data.joint_pos[env_ids].clone()
        joint_vel = self.robot.data.joint_vel[env_ids].clone()
        phase_error = self._spring_run_v2_dev_main_phase_error_rad[
            env_ids
        ].unsqueeze(1)
        joint_pos[:, self._main_drive_indices] += (
            phase_error * self._direction_multiplier
        )
        joint_vel[:, self._main_drive_indices] = 0.0
        self.robot.write_joint_state_to_sim(joint_pos, joint_vel, None, env_ids)
        self.joint_pos[env_ids] = joint_pos
        self.joint_vel[env_ids] = joint_vel
        self._spring_run_v2_previous_effective_position[env_ids] = (
            joint_pos[:, self._main_drive_indices] * self._direction_multiplier
        )

        local_forward = torch.zeros(
            len(env_ids), 3, device=self.device, dtype=root_state.dtype
        )
        local_forward[:, 0] = 1.0
        episode_heading_xy = quat_apply(root_state[:, 3:7], local_forward)[:, :2]
        episode_heading_xy /= torch.clamp(
            torch.linalg.vector_norm(episode_heading_xy, dim=1, keepdim=True),
            min=1.0e-6,
        )
        self._spring_run_previous_root_xy_m[env_ids] = root_state[:, :2]
        self._spring_run_episode_heading_xy[env_ids] = episode_heading_xy
        self._base_velocity[env_ids] = 0.0
        self._spring_run_v2_dev_reset_applied[env_ids] = True

    def spring_run_v2_dev_reset_receipt(self) -> dict[str, object]:
        """Return a fail-closed snapshot of the applied diagnostic reset batch."""

        scenarios = getattr(self, "_spring_run_v2_dev_scenarios", None)
        if scenarios is None:
            raise RuntimeError("SpringRun v2 DEV scenarios are not configured")
        if not bool(self._spring_run_v2_dev_reset_applied.all().item()):
            raise RuntimeError("SpringRun v2 DEV reset was not applied to every slot")

        expected_commands = torch.zeros_like(self.commands)
        expected_commands[:, 0] = self._spring_run_v2_dev_command_m_s
        expected_spring_k = (
            self._spring_run_nominal_spring_k.unsqueeze(0)
            * self._spring_run_v2_dev_spring_stiffness_scale
        )
        expected_spring_d = (
            self._spring_run_nominal_spring_d.unsqueeze(0)
            * self._spring_run_v2_dev_spring_damping_scale
        )
        period_s = self._gait_period_s()
        start_duty = float(
            self._phase_value(self.cfg.spring_run_phase_start_duty_factor)
        )
        overlap_s = max(period_s * start_duty - 0.5 * period_s, 0.0)
        expected_clock = torch.remainder(
            torch.full_like(
                self._spring_run_v2_clock_s,
                0.5 * overlap_s,
            )
            + self._spring_run_v2_dev_clock_offset_s,
            period_s,
        )
        initial_stance_duration_s = torch.full_like(
            expected_clock, period_s * start_duty
        )
        expected_phase, expected_seed_velocity = time_warped_alternating_tripod_seed(
            expected_clock,
            cycle_period_s=period_s,
            stance_duration_s=initial_stance_duration_s,
            stance_sweep_rad=float(self.cfg.spring_run_stance_sweep_rad),
        )
        expected_reference_phase = torch.remainder(
            expected_phase
            + float(self.cfg.spring_run_touchdown_angle_rad)
            + self._spring_run_v2_asset_phase_offset_rad,
            2.0 * math.pi,
        )
        expected_desired_phase = torch.remainder(
            expected_reference_phase + math.pi, 2.0 * math.pi
        ) - math.pi
        expected_main_joint_position = (
            expected_desired_phase
            + self._spring_run_v2_dev_main_phase_error_rad.unsqueeze(1)
        ) * self._direction_multiplier
        expected_warmup = self._reference_warmup_scale()
        expected_command_scale = command_conditioned_clock_scale(
            self._spring_run_v2_dev_command_m_s,
            cycle_period_s=period_s,
            stance_duration_s=self._stance_duration_s(),
            stance_sweep_rad=float(self.cfg.spring_run_stance_sweep_rad),
            effective_stride_m_per_revolution=float(
                self.cfg.spring_run_effective_stride_m_per_leg_revolution
            ),
            velocity_limit_rad_s=float(
                self.cfg.spring_run_reference_velocity_limit_rad_s
            ),
        )
        expected_reference_velocity = (
            expected_seed_velocity
            * expected_warmup.unsqueeze(1)
            * expected_command_scale.unsqueeze(1)
        )
        expected_root_state = self.robot.data.default_root_state.clone()
        expected_root_state[:, :3] += self.scene.env_origins
        expected_root_state[:, :2] = self.scene.env_origins[:, :2]
        expected_root_state[:, 7:] = 0.0
        actual_root_state = self.robot.data.root_state_w
        actual_joint_pos = self.robot.data.joint_pos
        checks = {
            "commands": (self.commands, expected_commands),
            "root_state": (actual_root_state, expected_root_state),
            "clock": (self._spring_run_v2_clock_s, expected_clock),
            "reference_phase": (
                self._spring_run_v2_reference_phase,
                expected_reference_phase,
            ),
            "reference_velocity": (
                self._spring_run_v2_reference_velocity,
                expected_reference_velocity,
            ),
            "main_joint_position": (
                actual_joint_pos[:, self._main_drive_indices],
                expected_main_joint_position,
            ),
            "spring_stiffness": (self._spring_k, expected_spring_k),
            "spring_damping": (self._spring_d, expected_spring_d),
        }
        native_gain = 1.0 if self._spring_backend == "native" else 0.0
        checks["physx_spring_stiffness"] = (
            self.robot.data.default_joint_stiffness[:, self._damper_indices],
            expected_spring_k * native_gain,
        )
        checks["physx_spring_damping"] = (
            self.robot.data.default_joint_damping[:, self._damper_indices],
            expected_spring_d * native_gain,
        )
        for name, (actual, expected) in checks.items():
            if not bool(torch.isfinite(actual).all().item()) or not bool(
                torch.allclose(actual, expected, rtol=0.0, atol=1.0e-6)
            ):
                raise RuntimeError(
                    f"SpringRun v2 DEV reset verification failed for {name}"
                )

        local_root_state = actual_root_state.clone()
        local_root_state[:, :3] -= self.scene.env_origins
        return {
            "schema": "redrhex.spring-run-v2-dev-reset-receipt.v1",
            "phase": str(self.cfg.spring_run_training_phase),
            "scenario_count": self.num_envs,
            "scenario_ids": [row["scenario_id"] for row in scenarios],
            "simulation_only": True,
            "development_only": True,
            "nonpromotable": True,
            "semantics": {
                "commands": "exact forward-only frozen-bank values",
                "root": "canonical asset pose with zero local XY, extra yaw, and velocity",
                "clock_offset": "recomputes clock, reference, and analytical reset pose",
                "main_phase_error": (
                    "logical phase error is direction-mapped into physical main "
                    "joints only; reference remains unchanged"
                ),
                "spring_parameters": (
                    "nominal per-leg k/d multiplied by frozen scales and written "
                    "through the PhysX joint-property API"
                ),
            },
            "applied": {
                "commands": self.commands.detach().cpu().tolist(),
                "root_state_local": local_root_state.detach().cpu().tolist(),
                "clock_s": self._spring_run_v2_clock_s.detach().cpu().tolist(),
                "reference_phase_rad": self._spring_run_v2_reference_phase.detach()
                .cpu()
                .tolist(),
                "reference_velocity_rad_s": (
                    self._spring_run_v2_reference_velocity.detach().cpu().tolist()
                ),
                "main_joint_position_rad": actual_joint_pos[
                    :, self._main_drive_indices
                ]
                .detach()
                .cpu()
                .tolist(),
                "spring_stiffness_nm_per_rad": self._spring_k.detach()
                .cpu()
                .tolist(),
                "spring_damping_nm_s_per_rad": self._spring_d.detach()
                .cpu()
                .tolist(),
            },
        }

    def _initial_gait_clock_s(self, env_ids: torch.Tensor) -> torch.Tensor:
        """Start at the midpoint of the first available double-stance overlap."""

        period_s = self._gait_period_s()
        start_duty = float(
            self._phase_value(self.cfg.spring_run_phase_start_duty_factor)
        )
        overlap_s = max(
            period_s * start_duty - 0.5 * period_s,
            0.0,
        )
        initial = torch.full(
            (len(env_ids),),
            0.5 * overlap_s,
            device=self.device,
            dtype=self._spring_run_v2_clock_s.dtype,
        )
        offsets = getattr(self, "_spring_run_v2_dev_clock_offset_s", None)
        if offsets is not None:
            initial = torch.remainder(initial + offsets[env_ids], period_s)
        elif self._spring_run_v2_training_reset_jitter_kind() == "initial_clock":
            jitter = self._spring_run_v2_sample_training_reset_jitter(
                env_ids,
                range_name="spring_run_training_clock_offset_range_s",
                dtype=initial.dtype,
            )
            initial = torch.remainder(initial + jitter, period_s)
        return initial

    def _command_cycle_period_s(self) -> torch.Tensor:
        """Return the requested physical cycle period ``stride / speed``."""

        command = self.commands[:, 0]
        finite_positive = torch.isfinite(command) & (command > 0.0)
        self._spring_run_invalid_evidence |= ~finite_positive
        safe_command = torch.where(
            finite_positive,
            command,
            torch.full_like(command, 1.0e-6),
        )
        return float(
            self.cfg.spring_run_effective_stride_m_per_leg_revolution
        ) / safe_command

    def _reference_warmup_scale(self) -> torch.Tensor:
        """Return the per-environment analytical-clock time scale."""

        warmup_steps = int(
            self._phase_value(self.cfg.spring_run_phase_reference_warmup_steps)
        )
        transition_steps = int(
            self._phase_value(self.cfg.spring_run_phase_duty_transition_steps)
        )
        if transition_steps > 0:
            # Cadence and duty must leave the statically capturable reset gait
            # on the same zero-end-slope trajectory.  A linear cadence ramp
            # outran the still-overlapping support waveform at the upper D3
            # commands and produced an early body strike before take-off.
            progress = self._phase_transition_blend(
                self._phase_transition_progress()
            )
        else:
            progress = torch.clamp(
                (self.episode_length_buf.float() + 1.0)
                / max(float(warmup_steps), 1.0),
                min=0.0,
                max=1.0,
            )
        floor = float(
            self._phase_value(self.cfg.spring_run_phase_reference_warmup_floor)
        )
        return floor + (1.0 - floor) * progress

    def _sample_spring_parameter_uncertainty(self, env_ids: torch.Tensor) -> None:
        dev_stiffness_scale = getattr(
            self, "_spring_run_v2_dev_spring_stiffness_scale", None
        )
        if dev_stiffness_scale is not None:
            self._spring_k[env_ids] = (
                self._spring_run_nominal_spring_k.unsqueeze(0)
                * dev_stiffness_scale[env_ids]
            )
            self._spring_d[env_ids] = (
                self._spring_run_nominal_spring_d.unsqueeze(0)
                * self._spring_run_v2_dev_spring_damping_scale[env_ids]
            )
            self._write_torsion_spring_properties(env_ids)
            self._reset_torsion_spring_accounting(env_ids)
            return
        phase = str(self.cfg.spring_run_training_phase)
        if phase in {"teacher_efficiency", "student_distillation"}:
            super()._sample_spring_parameter_uncertainty(env_ids)
            return
        if len(env_ids) == 0:
            return
        self._spring_k[env_ids] = self._spring_run_nominal_spring_k.unsqueeze(0)
        self._spring_d[env_ids] = self._spring_run_nominal_spring_d.unsqueeze(0)
        self._write_torsion_spring_properties(env_ids)
        self._reset_torsion_spring_accounting(env_ids)

    def _bind_exact_contact_sensors(self) -> None:
        """Bind aggregate body names and six one-body ground-force views."""

        super()._bind_exact_contact_sensors()
        sensors = tuple(
            getattr(self, "_ground_filtered_foot_contact_sensors", ())
        )
        if len(sensors) != len(EXPECTED_FOOT_BODY_NAMES):
            raise RuntimeError(
                "SpringRun v2 requires six independently ground-filtered foot sensors"
            )
        expected_filter = str(self.cfg.ground_contact_filter_prim_path)
        for expected_body_name, sensor in zip(
            EXPECTED_FOOT_BODY_NAMES, sensors, strict=True
        ):
            if tuple(sensor.body_names) != (expected_body_name,):
                raise RuntimeError(
                    "SpringRun v2 ground sensor resolved the wrong body: "
                    f"expected {expected_body_name!r}, got {tuple(sensor.body_names)!r}"
                )
            if tuple(sensor.cfg.filter_prim_paths_expr) != (expected_filter,):
                raise RuntimeError(
                    "SpringRun v2 foot sensor is not filtered exclusively to ground"
                )
            if bool(sensor.cfg.track_air_time):
                raise RuntimeError(
                    "SpringRun v2 ground sensors must not expose unfiltered air-time"
                )
            if int(sensor.cfg.max_contact_data_count_per_prim) < 16:
                raise RuntimeError(
                    "SpringRun v2 ground sensor contact capacity is too small"
                )

    def _ground_foot_force_w(self, *, history: bool) -> torch.Tensor:
        """Return ground-only normal-force vectors in verified actuator order."""

        if not hasattr(self, "_spring_run_foot_order"):
            self._bind_exact_contact_sensors()
        force_parts: list[torch.Tensor] = []
        for sensor in self._ground_filtered_foot_contact_sensors:
            value = (
                sensor.data.force_matrix_w_history
                if history
                else sensor.data.force_matrix_w
            )
            expected_ndim = 5 if history else 4
            if (
                not isinstance(value, torch.Tensor)
                or value.ndim != expected_ndim
                or value.shape[-3:-1] != (1, 1)
            ):
                kind = "history" if history else "sample"
                raise RuntimeError(
                    f"SpringRun v2 ground-contact {kind} is unavailable"
                )
            if history:
                force_parts.append(value[:, :, 0, 0, :])
            else:
                force_parts.append(value[:, 0, 0, :])
        return torch.stack(force_parts, dim=2 if history else 1)

    def _update_measured_contacts(self) -> None:
        """Use debounced world-normal force, not a 0.05 N vector-norm bit."""

        if not hasattr(self, "_spring_run_foot_order"):
            self._bind_exact_contact_sensors()
        current_step = int(self.common_step_counter)
        if current_step == self._spring_run_last_contact_update_step:
            return

        threshold = float(self.cfg.spring_run_contact_force_threshold_n)
        debounce = int(self.cfg.spring_run_contact_debounce_physics_frames)
        foot_history = self._ground_foot_force_w(history=True)
        body_history = self._body_contact_sensor.data.net_forces_w_history
        if (
            not isinstance(foot_history, torch.Tensor)
            or foot_history.ndim != 4
            or foot_history.shape[1] < debounce
        ):
            raise RuntimeError("SpringRun v2 foot-contact history is unavailable")
        if (
            not isinstance(body_history, torch.Tensor)
            or body_history.ndim != 4
            or body_history.shape[1] < debounce
        ):
            raise RuntimeError("SpringRun v2 body-contact history is unavailable")

        ordered = foot_history[:, :debounce, :, :]
        normal_history = torch.relu(ordered[..., 2])
        normal_force = normal_history[:, 0, :]
        body_norm = torch.linalg.vector_norm(body_history[:, :debounce], dim=-1)
        invalid = (~torch.isfinite(ordered).all(dim=(1, 2, 3))) | (
            ~torch.isfinite(body_norm).all(dim=(1, 2))
        )
        self._spring_run_invalid_evidence |= invalid
        normal_history = torch.nan_to_num(
            normal_history, nan=0.0, posinf=0.0, neginf=0.0
        )
        normal_force = torch.nan_to_num(
            normal_force, nan=0.0, posinf=0.0, neginf=0.0
        )
        body_norm = torch.nan_to_num(body_norm, nan=0.0, posinf=0.0, neginf=0.0)

        contact = torch.all(normal_history > threshold, dim=1)
        all_feet_clear = torch.all(normal_history <= threshold, dim=(1, 2))
        # This intentionally remains conservative: the multi-body view cannot
        # distinguish chassis/ground from non-adjacent self-collision.  Either
        # is unsafe and may terminate an episode, but neither defines support.
        unsafe_nonfoot_contact = torch.any(body_norm > threshold, dim=(1, 2))
        airborne = all_feet_clear
        prior_airborne = self._spring_run_consecutive_airborne_steps
        landed = contact.any(dim=1) & (prior_airborne > 0)
        self._spring_run_landing_flight_steps = torch.where(
            landed, prior_airborne, torch.zeros_like(prior_airborne)
        )
        self._spring_run_consecutive_airborne_steps = torch.where(
            airborne & (self.episode_length_buf > 0),
            prior_airborne + 1,
            torch.zeros_like(prior_airborne),
        )
        self._spring_run_normal_force_n = normal_force
        self._spring_run_v2_normal_force_n = normal_force
        self._spring_run_foot_contact_mask = contact
        self._spring_run_body_contact = unsafe_nonfoot_contact
        self._spring_run_unsafe_nonfoot_contact = unsafe_nonfoot_contact
        self._spring_run_airborne = airborne
        self._current_leg_in_stance = contact
        self._contact_count = contact.float().sum(dim=1)
        self._spring_run_last_contact_update_step = current_step

    def _touchdown_phase_sync(self) -> None:
        """Nudge the clock only when at least two legs of one tripod land."""

        contact_a = self._spring_run_foot_contact_mask[:, CLASSIC_TRIPOD_A].sum(dim=1) >= 2
        contact_b = self._spring_run_foot_contact_mask[:, CLASSIC_TRIPOD_B].sum(dim=1) >= 2
        tripod_contact = torch.stack((contact_a, contact_b), dim=1)
        rising = tripod_contact & (~self._spring_run_v2_previous_tripod_contact)
        self._spring_run_v2_previous_tripod_contact = tripod_contact

        period = self._gait_period_s()
        current = torch.remainder(self._spring_run_v2_clock_s, period)
        target_a = torch.zeros_like(current)
        target_b = torch.full_like(current, 0.5 * period)
        targets = torch.stack((target_a, target_b), dim=1)
        error = torch.remainder(targets - current.unsqueeze(1) + 0.5 * period, period)
        error -= 0.5 * period
        error_rad = error * (2.0 * math.pi / period)
        accepted = rising & (
            torch.abs(error_rad)
            <= float(self.cfg.spring_run_touchdown_sync_window_rad)
        )
        accepted_count = accepted.sum(dim=1)
        self._spring_run_v2_phase_sync_events_step = (accepted_count > 0).float()
        correction = torch.where(
            accepted_count > 0,
            torch.sum(torch.where(accepted, error, torch.zeros_like(error)), dim=1)
            / torch.clamp(accepted_count, min=1),
            torch.zeros_like(current),
        )
        self._spring_run_v2_clock_s = torch.remainder(
            self._spring_run_v2_clock_s
            + float(self.cfg.spring_run_touchdown_sync_gain) * correction,
            period,
        )
        self._spring_run_v2_phase_sync_events += self._spring_run_v2_phase_sync_events_step

    def _pre_physics_step(self, actions: torch.Tensor) -> None:
        if actions.ndim != 2 or actions.shape != (
            self.num_envs,
            self.num_main_drive_joints,
        ):
            raise ValueError("SpringRun v2 policy action must contain six values")
        super()._pre_physics_step(actions)
        self._reset_diagnostic_actuator_trace_step()
        # The policy controls two physical tripod residuals, not six
        # independent motors. This preserves useful stance/swing correction
        # while structurally excluding one-leg and within-tripod exploits.
        self.actions = tripod_coherent_residual_actions(self.actions)
        self._spring_run_v2_control_motor_energy_per_leg_j.zero_()
        self._spring_run_v2_control_angular_travel_rad.zero_()
        self._spring_run_v2_control_normal_impulse_n_s.zero_()
        self._spring_run_v2_control_spring_store_j.zero_()
        self._spring_run_v2_control_spring_release_j.zero_()
        self._spring_run_v2_control_spring_damping_loss_j.zero_()
        self._update_measured_contacts()
        self._touchdown_phase_sync()
        warmup = self._reference_warmup_scale()
        transition_progress = self._phase_transition_progress()
        seed_authority = self._phase_transition_value(
            self.cfg.spring_run_phase_seed_authority,
            self.cfg.spring_run_phase_start_seed_authority,
            progress=transition_progress,
        )
        self._spring_run_v2_decoder_seed_authority = seed_authority
        self._spring_run_v2_decoder_residual_fraction = (
            self._phase_transition_value(
                self.cfg.spring_run_phase_residual_fraction,
                self.cfg.spring_run_phase_start_residual_fraction,
                progress=transition_progress,
            )
        )
        self._spring_run_v2_decoder_minimum_fraction = (
            self._phase_transition_value(
                self.cfg.spring_run_phase_minimum_reference_fraction,
                self.cfg.spring_run_phase_start_minimum_reference_fraction,
                progress=transition_progress,
            )
        )
        actual_phase = torch.remainder(
            self.robot.data.joint_pos[:, self._main_drive_indices]
            * self._direction_multiplier,
            2.0 * math.pi,
        )
        finite_phase = torch.isfinite(actual_phase).all(dim=1) & torch.isfinite(
            self._spring_run_v2_reference_phase
        ).all(dim=1)
        self._spring_run_invalid_evidence |= ~finite_phase
        wrapped_lag = torch.atan2(
            torch.sin(self._spring_run_v2_reference_phase - actual_phase),
            torch.cos(self._spring_run_v2_reference_phase - actual_phase),
        )
        self._spring_run_v2_max_positive_phase_lag_rad = torch.where(
            finite_phase,
            torch.relu(torch.nan_to_num(wrapped_lag)).amax(dim=1),
            torch.full_like(warmup, float("inf")),
        )
        governed = phase_lag_clock_governor(
            self._spring_run_v2_reference_phase,
            actual_phase,
            soft_lag_rad=float(
                self.cfg.spring_run_clock_lag_governor_soft_rad
            ),
            stop_lag_rad=float(
                self.cfg.spring_run_clock_lag_governor_stop_rad
            ),
        )
        governor = torch.where(
            seed_authority > 0.0,
            governed,
            torch.ones_like(governed),
        )
        transition_steps = int(
            self._phase_value(self.cfg.spring_run_phase_duty_transition_steps)
        )
        if transition_steps > 0:
            next_transition_progress = torch.clamp(
                transition_progress + governor / float(transition_steps),
                min=0.0,
                max=1.0,
            )
        else:
            next_transition_progress = torch.ones_like(transition_progress)
        command_clock_scale = command_conditioned_clock_scale(
            self.commands[:, 0],
            cycle_period_s=self._gait_period_s(),
            stance_duration_s=self._stance_duration_s(),
            stance_sweep_rad=float(self.cfg.spring_run_stance_sweep_rad),
            effective_stride_m_per_revolution=float(
                self.cfg.spring_run_effective_stride_m_per_leg_revolution
            ),
            velocity_limit_rad_s=float(
                self.cfg.spring_run_reference_velocity_limit_rad_s
            ),
        )
        clock_rate = warmup * governor * command_clock_scale
        self._spring_run_v2_clock_governor_scale = governor
        self._spring_run_v2_command_clock_scale = command_clock_scale
        self._action_warmup_scale = clock_rate
        current_stance_duration_s = self._current_stance_duration_s(
            progress=transition_progress
        )
        phase, _ = time_warped_alternating_tripod_seed(
            self._spring_run_v2_clock_s,
            cycle_period_s=self._gait_period_s(),
            stance_duration_s=current_stance_duration_s,
            stance_sweep_rad=float(self.cfg.spring_run_stance_sweep_rad),
        )
        next_clock_s = torch.remainder(
            self._spring_run_v2_clock_s + float(self.step_dt) * clock_rate,
            self._gait_period_s(),
        )
        next_phase, _ = time_warped_alternating_tripod_seed(
            next_clock_s,
            cycle_period_s=self._gait_period_s(),
            stance_duration_s=self._current_stance_duration_s(
                progress=next_transition_progress
            ),
            stance_sweep_rad=float(self.cfg.spring_run_stance_sweep_rad),
        )
        reference_velocity = torch.remainder(
            next_phase - phase,
            2.0 * math.pi,
        ) / float(self.step_dt)
        finite_reference = torch.isfinite(reference_velocity).all(dim=1)
        within_reference_limit = (
            reference_velocity
            <= float(self.cfg.spring_run_reference_velocity_limit_rad_s) + 1.0e-5
        ).all(dim=1)
        self._spring_run_invalid_evidence |= ~(
            finite_reference & within_reference_limit
        )
        if not bool((finite_reference & within_reference_limit).all().item()):
            raise RuntimeError(
                "SpringRun v2 startup transition exceeds the reference motor limit"
            )
        self._spring_run_v2_reference_phase = torch.remainder(
            phase
            + float(self.cfg.spring_run_touchdown_angle_rad)
            + self._spring_run_v2_asset_phase_offset_rad,
            2.0 * math.pi,
        )
        # The finite phase difference includes both the cadence time warp and
        # the duty-factor derivative.  Omitting the latter would inject a
        # hidden phase jump while the capture gait transitions into flight.
        self._spring_run_v2_reference_velocity = reference_velocity
        self._spring_run_v2_clock_s = next_clock_s
        self._spring_run_v2_transition_progress = next_transition_progress

    def enable_spring_run_v2_diagnostic_actuator_trace(self) -> None:
        """Enable exact, one-control-step actuator buffers for a diagnostic client."""

        if self.num_envs > 64:
            raise RuntimeError("SpringRun v2 diagnostic trace is limited to 64 envs")
        if int(self.cfg.decimation) != 4:
            raise RuntimeError(
                "SpringRun v2 diagnostic trace requires exactly four physics substeps"
            )
        if getattr(self, "_spring_run_v2_diagnostic_actuator_trace_enabled", False):
            raise RuntimeError("SpringRun v2 diagnostic actuator trace is already enabled")
        shape = (
            int(self.cfg.decimation),
            self.num_envs,
            self.num_main_drive_joints,
        )
        dtype = self.robot.data.joint_vel.dtype
        self._spring_run_v2_diagnostic_main_velocity_preclip = torch.full(
            shape, float("nan"), device=self.device, dtype=dtype
        )
        self._spring_run_v2_diagnostic_main_computed_torque = torch.full(
            shape, float("nan"), device=self.device, dtype=dtype
        )
        self._spring_run_v2_diagnostic_main_applied_torque = torch.full(
            shape, float("nan"), device=self.device, dtype=dtype
        )
        self._spring_run_v2_diagnostic_main_velocity_poststep = torch.full(
            shape, float("nan"), device=self.device, dtype=dtype
        )
        self._spring_run_v2_diagnostic_normal_force_substep = torch.full(
            shape, float("nan"), device=self.device, dtype=dtype
        )
        control_shape = (self.num_envs, self.num_main_drive_joints)
        self._spring_run_v2_diagnostic_decoder_target_preclip = torch.full(
            control_shape, float("nan"), device=self.device, dtype=dtype
        )
        self._spring_run_v2_diagnostic_decoder_target = torch.full(
            control_shape, float("nan"), device=self.device, dtype=dtype
        )
        self._spring_run_v2_diagnostic_decoder_clip_category = torch.full(
            control_shape, 2, device=self.device, dtype=torch.int8
        )
        self._spring_run_v2_diagnostic_preclip_written = torch.zeros(
            int(self.cfg.decimation), device=self.device, dtype=torch.bool
        )
        self._spring_run_v2_diagnostic_completed_written = torch.zeros_like(
            self._spring_run_v2_diagnostic_preclip_written
        )
        self._spring_run_v2_diagnostic_actuator_trace_enabled = True

    def _reset_diagnostic_actuator_trace_step(self) -> None:
        if not getattr(
            self, "_spring_run_v2_diagnostic_actuator_trace_enabled", False
        ):
            return
        self._spring_run_v2_diagnostic_main_velocity_preclip.fill_(float("nan"))
        self._spring_run_v2_diagnostic_main_computed_torque.fill_(float("nan"))
        self._spring_run_v2_diagnostic_main_applied_torque.fill_(float("nan"))
        self._spring_run_v2_diagnostic_main_velocity_poststep.fill_(float("nan"))
        self._spring_run_v2_diagnostic_normal_force_substep.fill_(float("nan"))
        self._spring_run_v2_diagnostic_decoder_target_preclip.fill_(float("nan"))
        self._spring_run_v2_diagnostic_decoder_target.fill_(float("nan"))
        self._spring_run_v2_diagnostic_decoder_clip_category.fill_(2)
        self._spring_run_v2_diagnostic_preclip_written.zero_()
        self._spring_run_v2_diagnostic_completed_written.zero_()

    def _capture_diagnostic_decoder_target(
        self,
        target_before_strength_and_clip: torch.Tensor,
        target_after_clip: torch.Tensor,
        *,
        velocity_limit_rad_s: float,
    ) -> None:
        if not getattr(
            self, "_spring_run_v2_diagnostic_actuator_trace_enabled", False
        ):
            return
        expected_shape = (self.num_envs, self.num_main_drive_joints)
        if (
            target_before_strength_and_clip.shape != expected_shape
            or target_after_clip.shape != expected_shape
            or not bool(torch.isfinite(target_before_strength_and_clip).all().item())
            or not bool(torch.isfinite(target_after_clip).all().item())
        ):
            raise RuntimeError("SpringRun v2 diagnostic decoder target is invalid")
        preclip = (
            target_before_strength_and_clip
            * self._main_strength_scale_per_leg
        )
        if not bool(torch.isfinite(preclip).all().item()):
            raise RuntimeError("SpringRun v2 diagnostic decoder preclip is invalid")
        expected_target = torch.clamp(
            preclip,
            min=-float(velocity_limit_rad_s),
            max=float(velocity_limit_rad_s),
        )
        if not bool(torch.equal(expected_target, target_after_clip)):
            raise RuntimeError(
                "SpringRun v2 diagnostic decoder target does not match its clip"
            )
        category = torch.where(
            preclip < -float(velocity_limit_rad_s),
            torch.full_like(preclip, -1, dtype=torch.int8),
            torch.where(
                preclip > float(velocity_limit_rad_s),
                torch.ones_like(preclip, dtype=torch.int8),
                torch.zeros_like(preclip, dtype=torch.int8),
            ),
        )
        self._spring_run_v2_diagnostic_decoder_target_preclip.copy_(preclip)
        self._spring_run_v2_diagnostic_decoder_target.copy_(target_after_clip)
        self._spring_run_v2_diagnostic_decoder_clip_category.copy_(category)

    def _capture_diagnostic_actuator_preclip_velocity(self) -> None:
        if not getattr(
            self, "_spring_run_v2_diagnostic_actuator_trace_enabled", False
        ):
            return
        index = int(self._spring_run_completed_physics_substeps)
        if not 0 <= index < int(self.cfg.decimation):
            raise RuntimeError("SpringRun v2 diagnostic preclip index is invalid")
        if bool(self._spring_run_v2_diagnostic_preclip_written[index].item()):
            raise RuntimeError("SpringRun v2 diagnostic preclip sample was duplicated")
        joint_velocity = self.robot.data.joint_vel
        if not isinstance(joint_velocity, torch.Tensor) or joint_velocity.ndim != 2:
            raise RuntimeError("SpringRun v2 diagnostic preclip velocity is unavailable")
        main_velocity = joint_velocity[:, self._main_drive_indices]
        if main_velocity.shape != (
            self.num_envs,
            self.num_main_drive_joints,
        ) or not bool(torch.isfinite(main_velocity).all().item()):
            raise RuntimeError("SpringRun v2 diagnostic preclip velocity is invalid")
        self._spring_run_v2_diagnostic_main_velocity_preclip[index].copy_(
            main_velocity
        )
        self._spring_run_v2_diagnostic_preclip_written[index] = True

    def _capture_diagnostic_completed_actuator_sample(self) -> None:
        if not getattr(
            self, "_spring_run_v2_diagnostic_actuator_trace_enabled", False
        ):
            return
        index = int(self._spring_run_completed_physics_substeps)
        if not 0 <= index < int(self.cfg.decimation):
            raise RuntimeError("SpringRun v2 diagnostic completed index is invalid")
        if not bool(self._spring_run_v2_diagnostic_preclip_written[index].item()):
            raise RuntimeError("SpringRun v2 diagnostic preclip sample is missing")
        if bool(self._spring_run_v2_diagnostic_completed_written[index].item()):
            raise RuntimeError("SpringRun v2 diagnostic actuator sample was duplicated")
        computed = getattr(self.robot.data, "computed_torque", None)
        applied = getattr(self.robot.data, "applied_torque", None)
        if (
            not isinstance(computed, torch.Tensor)
            or computed.ndim != 2
            or not isinstance(applied, torch.Tensor)
            or applied.ndim != 2
        ):
            raise RuntimeError("SpringRun v2 diagnostic actuator torque is unavailable")
        main_computed = computed[:, self._main_drive_indices]
        main_applied = applied[:, self._main_drive_indices]
        main_velocity_poststep = self.robot.data.joint_vel[
            :, self._main_drive_indices
        ]
        expected_shape = (self.num_envs, self.num_main_drive_joints)
        if (
            main_computed.shape != expected_shape
            or main_applied.shape != expected_shape
            or main_velocity_poststep.shape != expected_shape
            or not bool(torch.isfinite(main_computed).all().item())
            or not bool(torch.isfinite(main_applied).all().item())
            or not bool(torch.isfinite(main_velocity_poststep).all().item())
        ):
            raise RuntimeError("SpringRun v2 diagnostic actuator torque is invalid")
        self._spring_run_v2_diagnostic_main_computed_torque[index].copy_(
            main_computed
        )
        self._spring_run_v2_diagnostic_main_applied_torque[index].copy_(main_applied)
        self._spring_run_v2_diagnostic_main_velocity_poststep[index].copy_(
            main_velocity_poststep
        )
        self._spring_run_v2_diagnostic_completed_written[index] = True

    def spring_run_v2_diagnostic_actuator_trace(self) -> dict[str, torch.Tensor]:
        """Return the completed substep batch captured for the last control step."""

        if not getattr(
            self, "_spring_run_v2_diagnostic_actuator_trace_enabled", False
        ):
            raise RuntimeError("SpringRun v2 diagnostic actuator trace is not enabled")
        expected = int(self.cfg.decimation)
        if (
            int(self._spring_run_completed_physics_substeps) != expected
            or not bool(self._spring_run_v2_diagnostic_preclip_written.all().item())
            or not bool(self._spring_run_v2_diagnostic_completed_written.all().item())
            or not bool(
                torch.isfinite(
                    self._spring_run_v2_diagnostic_decoder_target_preclip
                ).all().item()
            )
            or not bool(
                torch.isfinite(
                    self._spring_run_v2_diagnostic_decoder_target
                ).all().item()
            )
            or not bool(
                torch.isfinite(
                    self._spring_run_v2_diagnostic_normal_force_substep
                ).all().item()
            )
            or not bool(
                torch.isin(
                    self._spring_run_v2_diagnostic_decoder_clip_category,
                    torch.tensor((-1, 0, 1), device=self.device, dtype=torch.int8),
                ).all().item()
            )
        ):
            raise RuntimeError("SpringRun v2 diagnostic actuator trace is incomplete")
        return {
            "main_velocity_preclip_rad_s": (
                self._spring_run_v2_diagnostic_main_velocity_preclip.clone()
            ),
            "main_computed_torque_nm": (
                self._spring_run_v2_diagnostic_main_computed_torque.clone()
            ),
            "main_applied_torque_nm": (
                self._spring_run_v2_diagnostic_main_applied_torque.clone()
            ),
            "main_velocity_poststep_rad_s": (
                self._spring_run_v2_diagnostic_main_velocity_poststep.clone()
            ),
            "normal_force_substep_n": (
                self._spring_run_v2_diagnostic_normal_force_substep.clone()
            ),
            "main_decoder_target_preclip_velocity_rad_s": (
                self._spring_run_v2_diagnostic_decoder_target_preclip.clone()
            ),
            "main_decoder_target_velocity_rad_s": (
                self._spring_run_v2_diagnostic_decoder_target.clone()
            ),
            "main_decoder_target_clip_category": (
                self._spring_run_v2_diagnostic_decoder_clip_category.clone()
            ),
        }

    def _sample_completed_physics_substep(self) -> None:
        if self._spring_run_completed_physics_substeps >= int(self.cfg.decimation):
            raise RuntimeError("SpringRun v2 physics accounting ran too often")
        torque = self.robot.data.applied_torque
        velocity = self.robot.data.joint_vel
        if not isinstance(torque, torch.Tensor) or not isinstance(velocity, torch.Tensor):
            raise RuntimeError("SpringRun v2 actuator evidence is unavailable")
        self._capture_diagnostic_completed_actuator_sample()
        main_torque = torque[:, self._main_drive_indices]
        abad_torque = torque[:, self._abad_indices]
        main_velocity = velocity[:, self._main_drive_indices]
        abad_velocity = velocity[:, self._abad_indices]
        finite = (
            torch.isfinite(main_torque).all(dim=1)
            & torch.isfinite(abad_torque).all(dim=1)
            & torch.isfinite(main_velocity).all(dim=1)
            & torch.isfinite(abad_velocity).all(dim=1)
        )
        self._spring_run_invalid_evidence |= ~finite
        main_torque = torch.nan_to_num(main_torque)
        abad_torque = torch.nan_to_num(abad_torque)
        main_velocity = torch.nan_to_num(main_velocity)
        abad_velocity = torch.nan_to_num(abad_velocity)
        per_leg_power = (
            torch.abs(main_torque * main_velocity)
            + float(self.cfg.spring_run_main_copper_loss_w_per_nm2)
            * torch.square(main_torque)
            + torch.abs(abad_torque * abad_velocity)
            + float(self.cfg.spring_run_abad_copper_loss_w_per_nm2)
            * torch.square(abad_torque)
        )

        dt = float(self.physics_dt)
        per_leg_energy = torch.clamp(per_leg_power, min=0.0) * dt
        self._spring_run_v2_control_motor_energy_per_leg_j += per_leg_energy
        self._spring_run_v2_control_angular_travel_rad += torch.abs(main_velocity) * dt

        foot_force = self._ground_foot_force_w(history=False)
        if isinstance(foot_force, torch.Tensor) and foot_force.ndim == 3:
            ordered_force = foot_force
            self._spring_run_invalid_evidence |= ~torch.isfinite(ordered_force).all(
                dim=(1, 2)
            )
            ordered_force = torch.nan_to_num(
                ordered_force, nan=0.0, posinf=0.0, neginf=0.0
            )
            normal_force = torch.relu(ordered_force[:, :, 2])
            self._spring_run_v2_control_normal_impulse_n_s += normal_force * dt
            self._spring_run_v2_normal_force_n = normal_force
            if getattr(
                self, "_spring_run_v2_diagnostic_actuator_trace_enabled", False
            ):
                substep_index = int(self._spring_run_completed_physics_substeps)
                self._spring_run_v2_diagnostic_normal_force_substep[
                    substep_index
                ].copy_(normal_force)
        else:
            self._spring_run_invalid_evidence[:] = True

        raw_spring_position = self.robot.data.joint_pos[:, self._damper_indices]
        spring_velocity = velocity[:, self._damper_indices]
        self._spring_run_invalid_evidence |= (
            ~torch.isfinite(raw_spring_position).all(dim=1)
            | ~torch.isfinite(spring_velocity).all(dim=1)
        )
        spring_position = self._update_unwrapped_spring_position()
        self._spring_run_invalid_evidence |= ~torch.isfinite(spring_position).all(dim=1)
        spring_position = torch.nan_to_num(
            spring_position, nan=0.0, posinf=0.0, neginf=0.0
        )
        spring_velocity = torch.nan_to_num(
            spring_velocity, nan=0.0, posinf=0.0, neginf=0.0
        )
        spring_energy = spring_energy_accounting_step(
            spring_position,
            spring_velocity,
            self._spring_rest_pos.expand_as(spring_position),
            self._spring_k,
            self._spring_d,
            dt_s=dt,
        )
        for value in spring_energy.values():
            self._spring_run_invalid_evidence |= ~torch.isfinite(value).all(dim=1)
        self._spring_run_v2_control_spring_store_j += torch.nan_to_num(
            spring_energy["elastic_store_j"], nan=0.0, posinf=0.0, neginf=0.0
        )
        self._spring_run_v2_control_spring_release_j += torch.nan_to_num(
            spring_energy["elastic_release_j"], nan=0.0, posinf=0.0, neginf=0.0
        )
        self._spring_run_v2_control_spring_damping_loss_j += torch.nan_to_num(
            spring_energy["viscous_damping_loss_j"],
            nan=0.0,
            posinf=0.0,
            neginf=0.0,
        )

        root_position = self.robot.data.root_pos_w
        displacement = signed_projected_displacement(
            root_position[:, :2],
            self._spring_run_previous_root_xy_m,
            self._spring_run_episode_heading_xy,
        )
        self._spring_run_invalid_evidence |= (
            ~torch.isfinite(root_position).all(dim=1)
            | ~torch.isfinite(per_leg_energy).all(dim=1)
            | ~torch.isfinite(displacement)
        )
        self._spring_run_previous_root_xy_m.copy_(torch.nan_to_num(root_position[:, :2]))
        self._spring_run_control_energy_j += per_leg_energy.sum(dim=1)
        self._spring_run_control_distance_m += displacement
        self._spring_run_completed_physics_substeps += 1

    def _apply_action(self) -> None:
        """Apply a bounded residual around the dynamics-derived seed."""

        self._apply_explicit_torsion_spring()
        if getattr(self, "_action_targets_computed", False):
            self._sample_completed_physics_substep()
            self._apply_sim2real_command_delay(
                self._requested_target_drive_vel,
                self._requested_target_abad_pos,
            )
            self._capture_diagnostic_actuator_preclip_velocity()
            return

        seed_authority = self._spring_run_v2_decoder_seed_authority
        residual_fraction = self._spring_run_v2_decoder_residual_fraction
        actual_phase = torch.remainder(
            self.robot.data.joint_pos[:, self._main_drive_indices]
            * self._direction_multiplier,
            2.0 * math.pi,
        )
        phase_error = torch.atan2(
            torch.sin(self._spring_run_v2_reference_phase - actual_phase),
            torch.cos(self._spring_run_v2_reference_phase - actual_phase),
        )
        minimum_reference_fraction = self._spring_run_v2_decoder_minimum_fraction
        effective_velocity = bounded_buehler_residual_velocity(
            self._spring_run_v2_reference_velocity,
            self.actions,
            phase_error,
            residual_fraction=residual_fraction,
            phase_lock_gain_s=float(self.cfg.spring_run_phase_lock_gain_s),
            phase_lock_authority=seed_authority,
            minimum_reference_fraction=minimum_reference_fraction,
            velocity_limit_rad_s=float(
                self.cfg.spring_run_reference_velocity_limit_rad_s
            ),
        )
        requested_drive_before_clip = effective_velocity * self._direction_multiplier
        requested_drive = self._compute_main_drive_targets(
            requested_drive_before_clip,
            float(self.cfg.spring_run_reference_velocity_limit_rad_s),
        )
        self._capture_diagnostic_decoder_target(
            requested_drive_before_clip,
            requested_drive,
            velocity_limit_rad_s=float(
                self.cfg.spring_run_reference_velocity_limit_rad_s
            ),
        )
        requested_abad = self._abad_rest_pos.expand(self.num_envs, -1)
        mode_fwd, mode_lat, mode_diag, mode_yaw, mode_id = self._resolve_command_modes()
        self._spring_run_invalid_evidence |= ~mode_fwd
        self._mode_fwd = mode_fwd
        self._mode_lat = mode_lat
        self._mode_diag = mode_diag
        self._mode_yaw = mode_yaw
        self._mode_id = mode_id
        self._masked_action_norm_main = torch.linalg.vector_norm(self.actions, dim=1)
        self._masked_action_norm_abad.zero_()
        self._base_velocity = self._spring_run_v2_reference_velocity
        self._apply_sim2real_command_delay(requested_drive, requested_abad)
        self._action_targets_computed = True
        self._capture_diagnostic_actuator_preclip_velocity()

    def _resample_commands(self, env_ids: Sequence[int]) -> None:
        ids = self._as_env_id_tensor(env_ids)
        assert ids is not None
        ladder = torch.tensor(
            self._phase_value(self.cfg.spring_run_phase_command_ladders),
            dtype=self.commands.dtype,
            device=self.device,
        )
        choices = torch.randint(0, ladder.shape[0], (len(ids),), device=self.device)
        self.commands[ids] = ladder[choices]

    def _append_policy_history_once_per_control_step(
        self, policy_obs: torch.Tensor
    ) -> None:
        """Advance causal history once, even if a runner queries observations twice."""

        current_step = int(self.common_step_counter)
        pending = self._spring_run_v2_history_step != current_step
        if not bool(pending.any().item()):
            return
        if policy_obs.shape[-1] != self._policy_obs_history.shape[-1]:
            raise RuntimeError("SpringRun v2 policy-history width changed at runtime")
        prior = self._policy_obs_history[pending].clone()
        self._policy_obs_history[pending, 1:, :] = prior[:, :-1, :]
        self._policy_obs_history[pending, 0, :] = policy_obs[pending]
        self._spring_run_v2_history_step[pending] = current_step

    def _get_observations(self) -> dict[str, torch.Tensor]:
        self._update_state()
        self._update_measured_contacts()
        main_pos = self.joint_pos[:, self._main_drive_indices]
        main_vel = self.joint_vel[:, self._main_drive_indices]
        abad_pos = self.joint_pos[:, self._abad_indices]
        abad_vel = self.joint_vel[:, self._abad_indices]
        clock_phase = self._spring_run_v2_clock_s * (
            2.0 * math.pi / self._gait_period_s()
        )
        obs = torch.cat(
            (
                self.base_lin_vel,
                self.base_ang_vel,
                self.projected_gravity,
                torch.sin(main_pos),
                torch.cos(main_pos),
                main_vel / float(self.cfg.main_drive_vel_scale),
                (abad_pos - self._abad_rest_pos.expand(self.num_envs, -1))
                / max(float(self.cfg.abad_pos_scale), 1.0e-6),
                abad_vel,
                self.commands,
                torch.sin(clock_phase).unsqueeze(1),
                torch.cos(clock_phase).unsqueeze(1),
                self.actions,
            ),
            dim=1,
        )
        if obs.shape[1] != int(self.cfg.observation_space):
            raise RuntimeError(
                f"SpringRun v2 observation width {obs.shape[1]} != {self.cfg.observation_space}"
            )
        obs = self._apply_observation_domain_randomization(obs)
        obs = torch.clamp(torch.nan_to_num(obs), min=-100.0, max=100.0)
        self._append_policy_history_once_per_control_step(obs)
        history = torch.clamp(self._get_history_observations(), -100.0, 100.0)
        critic = torch.clamp(self._get_privileged_observations(), -100.0, 100.0)
        teacher = torch.clamp(torch.cat((obs, history, critic), dim=1), -100.0, 100.0)
        if teacher.shape[1] != int(self.cfg.teacher_observation_space):
            raise RuntimeError(
                f"SpringRun v2 teacher width {teacher.shape[1]} != {self.cfg.teacher_observation_space}"
            )
        return {"policy": obs, "history": history, "critic": critic, "teacher": teacher}

    def _get_privileged_observations(self) -> torch.Tensor:
        base = RedrhexEnv._get_privileged_observations(self)
        spring_position = self._update_unwrapped_spring_position()
        spring_velocity = self.robot.data.joint_vel[:, self._damper_indices]
        spring_deflection = spring_position - self._spring_rest_pos
        spring_energy = 0.5 * self._spring_k * torch.square(spring_deflection)
        body_weight = float(self.cfg.spring_run_robot_mass_kg) * float(
            self.cfg.spring_run_gravity_m_s2
        )
        impulse_sum = self._spring_run_v2_episode_normal_impulse_n_s.sum(
            dim=1, keepdim=True
        )
        impulse_share = torch.where(
            impulse_sum > 0.0,
            self._spring_run_v2_episode_normal_impulse_n_s
            / torch.clamp(impulse_sum, min=1.0e-9),
            torch.zeros_like(self._spring_run_v2_episode_normal_impulse_n_s),
        )
        expected_distance = torch.clamp(
            self.commands[:, 0] * float(self.cfg.episode_length_s), min=1.0
        )
        efficiency_state = torch.stack(
            (
                torch.log1p(self._spring_run_episode_energy_j).clamp(max=12.0) / 12.0,
                torch.clamp(
                    self._spring_run_episode_distance_m / expected_distance,
                    min=0.0,
                    max=2.0,
                ),
                self._spring_run_v2_current_specific_resistance
                / float(self.cfg.spring_run_specific_resistance_max),
            ),
            dim=1,
        )
        privileged = torch.cat(
            (
                base,
                spring_deflection / 0.20,
                spring_velocity / 10.0,
                spring_energy / 5.0,
                self._spring_run_v2_normal_force_n / max(body_weight, 1.0),
                impulse_share,
                efficiency_state,
            ),
            dim=1,
        )
        if privileged.shape[1] != int(self.cfg.critic_privileged_observation_space):
            raise RuntimeError(
                "SpringRun v2 privileged width "
                f"{privileged.shape[1]} != {self.cfg.critic_privileged_observation_space}"
            )
        return torch.nan_to_num(privileged, nan=0.0, posinf=10.0, neginf=-10.0)

    def _advance_v2_accounting(self) -> dict[str, torch.Tensor]:
        self._finalize_v2_physics_accounting()
        if self._spring_run_completed_physics_substeps != int(self.cfg.decimation):
            raise RuntimeError("SpringRun v2 missed a physics accounting sample")
        first_step = self._spring_run_episode_samples == 0
        self._spring_run_episode_energy_j += self._spring_run_control_energy_j
        self._spring_run_episode_distance_m += self._spring_run_control_distance_m
        self._spring_run_episode_samples += 1
        self._spring_run_v2_episode_elapsed_s += float(self.step_dt)
        self._spring_run_v2_episode_motor_energy_per_leg_j += (
            self._spring_run_v2_control_motor_energy_per_leg_j
        )
        self._spring_run_v2_episode_angular_travel_rad += (
            self._spring_run_v2_control_angular_travel_rad
        )
        self._spring_run_v2_episode_normal_impulse_n_s += (
            self._spring_run_v2_control_normal_impulse_n_s
        )
        self._spring_run_v2_episode_spring_store_j += (
            self._spring_run_v2_control_spring_store_j
        )
        self._spring_run_v2_episode_spring_release_j += (
            self._spring_run_v2_control_spring_release_j
        )
        self._spring_run_v2_episode_spring_damping_loss_j += (
            self._spring_run_v2_control_spring_damping_loss_j
        )

        window_slot = self._spring_run_v2_viability_window_cursor
        self._spring_run_v2_window_forward_distance_m[window_slot].copy_(
            self._spring_run_control_distance_m
        )
        window_channels = (
            (
                self._spring_run_v2_window_motor_energy_per_leg_j,
                self._spring_run_v2_window_motor_energy_sum_j,
                self._spring_run_v2_control_motor_energy_per_leg_j,
            ),
            (
                self._spring_run_v2_window_angular_travel_rad,
                self._spring_run_v2_window_angular_travel_sum_rad,
                self._spring_run_v2_control_angular_travel_rad,
            ),
            (
                self._spring_run_v2_window_normal_impulse_n_s,
                self._spring_run_v2_window_normal_impulse_sum_n_s,
                self._spring_run_v2_control_normal_impulse_n_s,
            ),
            (
                self._spring_run_v2_window_spring_damping_loss_per_leg_j,
                self._spring_run_v2_window_spring_damping_loss_sum_j,
                self._spring_run_v2_control_spring_damping_loss_j,
            ),
        )
        for window, rolling_sum, current in window_channels:
            rolling_sum += current - window[window_slot]
            window[window_slot].copy_(current)
        previous_valid = self._spring_run_v2_window_valid[window_slot]
        self._spring_run_v2_window_sample_count += (~previous_valid).long()
        previous_valid.fill_(True)
        self._spring_run_v2_viability_window_cursor = (
            window_slot + 1
        ) % self._spring_run_v2_viability_window_steps

        cycle_speed = causal_command_cycle_speed(
            self._spring_run_v2_window_forward_distance_m,
            self._spring_run_v2_window_valid,
            self.commands[:, 0],
            next_write_index=self._spring_run_v2_viability_window_cursor,
            effective_stride_m_per_revolution=float(
                self.cfg.spring_run_effective_stride_m_per_leg_revolution
            ),
            step_dt_s=float(self.step_dt),
        )
        self._spring_run_invalid_evidence |= ~cycle_speed["request_valid"]
        cycle_epoch = post_transition_cycle_readiness(
            cycle_speed["ready"],
            self._spring_run_v2_transition_progress,
            self._spring_run_v2_post_transition_sample_count,
            cycle_speed["required_steps"],
        )
        self._spring_run_v2_post_transition_sample_count = cycle_epoch[
            "post_transition_sample_count"
        ]
        self._spring_run_invalid_evidence |= ~torch.isfinite(
            self._spring_run_v2_transition_progress
        )
        self._spring_run_v2_cycle_mean_speed_m_s = cycle_speed[
            "mean_speed_m_s"
        ]
        self._spring_run_v2_cycle_speed_window_ready = cycle_epoch["ready"]
        self._spring_run_v2_cycle_speed_window_steps = cycle_speed[
            "required_steps"
        ]
        self._spring_run_v2_cycle_speed_tracking = torch.where(
            cycle_epoch["ready"],
            exact_speed_tracking(
                cycle_speed["mean_speed_m_s"],
                self.commands[:, 0],
                sigma_m_s=float(
                    self.cfg.spring_run_training_velocity_tracking_sigma_m_s
                ),
            ),
            torch.zeros_like(cycle_speed["mean_speed_m_s"]),
        )

        contact_a = self._spring_run_foot_contact_mask[:, CLASSIC_TRIPOD_A].float()
        contact_b = self._spring_run_foot_contact_mask[:, CLASSIC_TRIPOD_B].float()
        frac_a = contact_a.mean(dim=1)
        frac_b = contact_b.mean(dim=1)
        coherence = 1.0 - 2.0 * (
            contact_a.var(dim=1, unbiased=False) + contact_b.var(dim=1, unbiased=False)
        )
        coherence = torch.clamp(coherence, min=0.0, max=1.0)
        instantaneous_separation = torch.abs(frac_a - frac_b)
        topology_start_s = max(
            float(self.cfg.spring_run_viability_min_elapsed_s),
            int(
                self._phase_value(
                    self.cfg.spring_run_phase_reference_warmup_steps
                )
            )
            * float(self.step_dt),
        )
        eligible = (
            self._spring_run_v2_episode_elapsed_s >= topology_start_s
        ) & (self._spring_run_v2_transition_progress >= 1.0 - 1.0e-6)
        eligible_weight = eligible.float()
        self._spring_run_v2_tripod_coherence_sum += coherence * eligible_weight
        # Retain the old accumulator only as an instantaneous diagnostic.  The
        # viability gate below uses temporal occupancy and switch cadence.
        self._spring_run_v2_tripod_alternation_sum += (
            instantaneous_separation * eligible_weight
        )
        self._spring_run_v2_tripod_samples += eligible.long()
        dominance = torch.where(
            frac_a > frac_b,
            torch.ones_like(frac_a),
            torch.where(
                frac_b > frac_a,
                -torch.ones_like(frac_a),
                torch.zeros_like(frac_a),
            ),
        )
        dominant = (
            eligible
            & (
                coherence
                >= float(self.cfg.spring_run_viability_tripod_coherence_min)
            )
            & (
                instantaneous_separation
                >= float(
                    self.cfg.spring_run_viability_tripod_dominance_separation_min
                )
            )
        )
        self._spring_run_v2_tripod_a_dominant_samples += (
            dominant & (dominance > 0.0)
        ).float()
        self._spring_run_v2_tripod_b_dominant_samples += (
            dominant & (dominance < 0.0)
        ).float()
        previous_dominance = self._spring_run_v2_previous_tripod_dominance
        first_dominance = dominant & (previous_dominance == 0.0)
        switched = (
            dominant
            & (previous_dominance != 0.0)
            & (dominance != previous_dominance)
        )
        self._spring_run_v2_tripod_switch_count += switched.float()
        a_to_b = switched & (previous_dominance > 0.0) & (dominance < 0.0)
        b_to_a = switched & (previous_dominance < 0.0) & (dominance > 0.0)
        self._spring_run_v2_tripod_a_to_b_switch_count += a_to_b.float()
        self._spring_run_v2_tripod_b_to_a_switch_count += b_to_a.float()
        dwell_s = (
            self._spring_run_v2_episode_elapsed_s
            - self._spring_run_v2_last_tripod_transition_time_s
        )
        desired_cycle_period_s = self._command_cycle_period_s()
        half_period_s = 0.5 * desired_cycle_period_s
        dwell_ratio = dwell_s / half_period_s
        safe_dwell_ratio = torch.clamp(dwell_ratio, min=1.0e-6)
        dwell_score = torch.minimum(
            safe_dwell_ratio,
            torch.reciprocal(safe_dwell_ratio),
        ).clamp(0.0, 1.0)
        self._spring_run_v2_tripod_dwell_score_sum += torch.where(
            switched,
            dwell_score,
            torch.zeros_like(dwell_score),
        )
        transition = first_dominance | switched
        self._spring_run_v2_last_tripod_transition_time_s = torch.where(
            transition,
            self._spring_run_v2_episode_elapsed_s,
            self._spring_run_v2_last_tripod_transition_time_s,
        )
        self._spring_run_v2_previous_tripod_dominance = torch.where(
            dominant,
            dominance,
            previous_dominance,
        )
        sample_count = torch.clamp(self._spring_run_v2_tripod_samples, min=1).float()
        mean_coherence = self._spring_run_v2_tripod_coherence_sum / sample_count
        temporal_alternation = temporal_alternating_tripod_metrics(
            self._spring_run_v2_tripod_a_dominant_samples,
            self._spring_run_v2_tripod_b_dominant_samples,
            self._spring_run_v2_tripod_a_to_b_switch_count,
            self._spring_run_v2_tripod_b_to_a_switch_count,
            self._spring_run_v2_tripod_dwell_score_sum,
            torch.clamp(
                self._spring_run_v2_episode_elapsed_s
                - self._spring_run_v2_last_tripod_transition_time_s,
                min=0.0,
            ),
            self._spring_run_v2_tripod_samples.float(),
            self._spring_run_v2_tripod_samples.float() * float(self.step_dt),
            cycle_period_s=desired_cycle_period_s,
            maximum_transition_age_half_periods=float(
                self.cfg.spring_run_viability_tripod_transition_age_half_periods_max
            ),
        )
        mean_alternation = temporal_alternation["score"]

        # The evaluator requires both sustained one-cycle tracking and signed
        # whole-rollout progress.  Optimize their product so a policy cannot
        # earn the full speed reward by reaching the target only after a slow
        # startup, or by bursting for one cycle and then coasting/stopping.
        # Control-step velocity stays diagnostic: spring running is expected
        # to exchange speed within stance and flight.
        cycle_speed_tracking = self._spring_run_v2_cycle_speed_tracking
        episode_mean_speed_m_s = (
            self._spring_run_episode_distance_m
            / self._spring_run_v2_episode_elapsed_s.clamp(min=float(self.step_dt))
        )
        episode_mean_speed_tracking = exact_speed_tracking(
            episode_mean_speed_m_s,
            self.commands[:, 0],
            sigma_m_s=float(
                self.cfg.spring_run_training_velocity_tracking_sigma_m_s
            ),
        )
        speed_tracking = cycle_speed_tracking * episode_mean_speed_tracking
        training_speed_tracking = startup_dense_speed_tracking(
            cycle_speed_tracking,
            episode_mean_speed_tracking,
            self._spring_run_v2_cycle_speed_window_ready,
        )
        viability = locomotion_viability(
            self._spring_run_v2_window_angular_travel_sum_rad,
            self._spring_run_v2_window_normal_impulse_sum_n_s,
            self._spring_run_v2_window_motor_energy_sum_j,
            minimum_angular_travel_rad=float(
                self.cfg.spring_run_viability_min_leg_angular_travel_rad
            ),
            minimum_normal_impulse_n_s=float(
                self.cfg.spring_run_viability_min_leg_normal_impulse_n_s
            ),
            minimum_motor_energy_j=float(
                self.cfg.spring_run_viability_min_leg_motor_energy_j
            ),
            minimum_effective_participation=float(
                self.cfg.spring_run_viability_energy_effective_min
            ),
        )
        motion_effective = normalized_effective_participation(
            self._spring_run_v2_window_angular_travel_sum_rad
        )
        impulse_effective = normalized_effective_participation(
            self._spring_run_v2_window_normal_impulse_sum_n_s
        )
        motor_effective = normalized_effective_participation(
            self._spring_run_v2_window_motor_energy_sum_j
        )
        impulse_sum = self._spring_run_v2_window_normal_impulse_sum_n_s.sum(
            dim=1, keepdim=True
        )
        impulse_share = torch.where(
            impulse_sum > 0.0,
            self._spring_run_v2_window_normal_impulse_sum_n_s
            / torch.clamp(impulse_sum, min=1.0e-9),
            torch.zeros_like(self._spring_run_v2_window_normal_impulse_sum_n_s),
        )
        motion_sum = self._spring_run_v2_window_angular_travel_sum_rad.sum(
            dim=1, keepdim=True
        )
        motion_share = torch.where(
            motion_sum > 0.0,
            self._spring_run_v2_window_angular_travel_sum_rad
            / torch.clamp(motion_sum, min=1.0e-9),
            torch.zeros_like(self._spring_run_v2_window_angular_travel_sum_rad),
        )
        window_ready = (
            self._spring_run_v2_window_sample_count
            >= self._spring_run_v2_viability_window_steps
        ) & (
            self._spring_run_v2_post_transition_sample_count
            >= self._spring_run_v2_viability_window_steps
        ) & self._spring_run_v2_cycle_speed_window_ready
        elapsed_ok = (
            self._spring_run_v2_episode_elapsed_s
            >= float(self.cfg.spring_run_viability_min_elapsed_s)
        ) & window_ready
        topology_ok = (
            (mean_coherence >= float(self.cfg.spring_run_viability_tripod_coherence_min))
            & (
                mean_alternation + 1.0e-6
                >= float(self.cfg.spring_run_viability_tripod_alternation_min)
            )
        )
        balance_ok = (
            (motion_effective >= float(self.cfg.spring_run_viability_motion_effective_min))
            & (
                impulse_effective
                >= float(self.cfg.spring_run_viability_impulse_effective_min)
            )
            & (motor_effective >= float(self.cfg.spring_run_viability_energy_effective_min))
            & torch.all(
                motion_share >= float(self.cfg.spring_run_viability_min_leg_motion_share),
                dim=1,
            )
            & torch.all(
                impulse_share >= float(self.cfg.spring_run_viability_min_leg_impulse_share),
                dim=1,
            )
            & torch.all(
                impulse_share <= float(self.cfg.spring_run_viability_max_leg_impulse_share),
                dim=1,
            )
        )
        viable = viability["viable"] & elapsed_ok & topology_ok & balance_ok
        viability_score = torch.amin(
            torch.stack(
                (
                    motion_effective
                    / float(self.cfg.spring_run_viability_motion_effective_min),
                    impulse_effective
                    / float(self.cfg.spring_run_viability_impulse_effective_min),
                    motor_effective
                    / float(self.cfg.spring_run_viability_energy_effective_min),
                    mean_coherence
                    / float(self.cfg.spring_run_viability_tripod_coherence_min),
                    mean_alternation
                    / float(self.cfg.spring_run_viability_tripod_alternation_min),
                    viability["active_leg_count"].float() / 6.0,
                    window_ready.float(),
                ),
                dim=1,
            ),
            dim=1,
        ).clamp(0.0, 1.0)
        specific_resistance = speed_gated_specific_resistance(
            self._spring_run_episode_energy_j,
            self._spring_run_episode_distance_m,
            speed_tracking,
            viable,
            torch.full_like(
                speed_tracking, float(self.cfg.spring_run_robot_mass_kg)
            ),
            minimum_speed_tracking_score=float(
                self.cfg.spring_run_viability_speed_tracking_min
            ),
            distance_epsilon_m=float(self.cfg.spring_run_energy_distance_epsilon_m),
            maximum_specific_resistance=float(
                self.cfg.spring_run_specific_resistance_max
            ),
            gravity_m_s2=float(self.cfg.spring_run_gravity_m_s2),
        )
        potential = specific_resistance_potential_step(
            self._spring_run_v2_previous_specific_resistance,
            specific_resistance,
            first_step,
            maximum_specific_resistance=float(
                self.cfg.spring_run_specific_resistance_max
            ),
        )
        self._spring_run_v2_previous_specific_resistance = specific_resistance
        self._spring_run_v2_current_specific_resistance = specific_resistance
        self._spring_run_v2_viable = viable
        self._spring_run_v2_viability_score = viability_score
        self._spring_run_v2_motion_effective = motion_effective
        self._spring_run_v2_impulse_effective = impulse_effective
        self._spring_run_v2_motor_effective = motor_effective
        return {
            "potential": potential,
            "specific_resistance": specific_resistance,
            "viable": viable.float(),
            "viability_score": viability_score,
            "motion_effective": motion_effective,
            "impulse_effective": impulse_effective,
            "motor_effective": motor_effective,
            "viability_window_ready": window_ready.float(),
            "tripod_coherence": mean_coherence,
            "tripod_alternation": mean_alternation,
            "episode_mean_speed_tracking": episode_mean_speed_tracking,
            "combined_speed_tracking": speed_tracking,
            "training_speed_tracking": training_speed_tracking,
            "cycle_mean_speed_m_s": self._spring_run_v2_cycle_mean_speed_m_s,
            "cycle_speed_tracking": cycle_speed_tracking,
            "cycle_speed_window_ready": self._spring_run_v2_cycle_speed_window_ready.float(),
        }

    def _finalize_v2_physics_accounting(self) -> None:
        """Capture the final completed substep exactly once before dones/reward."""

        completed = int(self._spring_run_completed_physics_substeps)
        expected = int(self.cfg.decimation)
        if completed == expected - 1:
            self._sample_completed_physics_substep()
        elif completed != expected:
            raise RuntimeError(
                "SpringRun v2 physics accounting count is invalid: "
                f"{completed} != {expected - 1} or {expected}"
            )

    def _get_dones(self) -> tuple[torch.Tensor, torch.Tensor]:
        self._finalize_v2_physics_accounting()
        return super()._get_dones()

    def _get_rewards(self) -> torch.Tensor:
        self.joint_pos = torch.nan_to_num(self.robot.data.joint_pos.clone())
        self.joint_vel = torch.nan_to_num(self.robot.data.joint_vel.clone())
        self.base_lin_vel, self.base_ang_vel, self.projected_gravity = (
            self._current_body_state()
        )
        self._update_measured_contacts()
        scales = self.cfg.spring_run_reward_scales
        accounting = self._advance_v2_accounting()
        tracking = accounting["training_speed_tracking"]
        tracking_reward = viability_shaped_speed_reward(
            tracking,
            accounting["viability_score"],
            reward_scale=float(scales["velocity_tracking"]),
            step_dt_s=float(self.step_dt),
            viability_floor=float(self.cfg.spring_run_training_viability_floor),
        )
        energy_phase_scale = float(
            self._phase_value(self.cfg.spring_run_phase_energy_scale)
        )
        efficiency_reward = (
            accounting["potential"]
            * float(scales["constrained_specific_resistance"])
            * energy_phase_scale
        )
        viability_reward = -(
            1.0 - accounting["viability_score"]
        ) * float(scales["locomotion_viability"]) * float(self.step_dt)
        residual_cost = phase_coherent_residual_cost(
            self.actions,
            common_mode_weight=float(
                self._phase_value(
                    self.cfg.spring_run_phase_residual_common_mode_weight
                )
            ),
        )
        residual_reward = -residual_cost * float(
            self._phase_value(
                self.cfg.spring_run_phase_residual_regularization_scale
            )
        ) * float(self.step_dt)
        residual_common_mode = torch.mean(self.actions, dim=1)
        residual_imbalance = torch.mean(
            torch.square(self.actions - residual_common_mode.unsqueeze(1)), dim=1
        )
        action_saturation_fraction = torch.mean(
            (torch.abs(self.actions) >= 0.999).float(), dim=1
        )

        alignment = torch.sum(
            self.projected_gravity * self.reference_projected_gravity, dim=1
        ).clamp(-1.0, 1.0)
        tilt = torch.acos(alignment)
        height = self.robot.data.root_pos_w[:, 2]
        self._body_tilt = tilt
        self._body_contact = (
            self._spring_run_body_contact
            | (height < float(self.cfg.body_contact_height_threshold))
            | (tilt > float(self.cfg.body_contact_tilt_threshold))
        )
        safety = -(
            torch.abs(self.base_lin_vel[:, 1])
            * float(scales["lateral_velocity_safety"])
            + torch.abs(self.base_ang_vel[:, 2]) * float(scales["yaw_velocity_safety"])
            + torch.square(tilt) * float(scales["tilt_safety"])
            + torch.relu(
                torch.abs(self.base_lin_vel[:, 2])
                - float(self.cfg.spring_run_excess_vertical_speed_m_s)
            )
            * float(scales["excess_vertical_speed_safety"])
        ) * float(self.step_dt)
        unhealthy = self._body_contact | self._spring_run_invalid_evidence
        fall = unhealthy.float() * float(scales["fall"])
        healthy = (~unhealthy).float()
        tracking_reward *= healthy
        efficiency_reward *= healthy
        viability_reward *= healthy
        residual_reward *= healthy
        total = (
            tracking_reward
            + efficiency_reward
            + viability_reward
            + residual_reward
            + safety
            + fall
        )
        total = torch.clamp(torch.nan_to_num(total), min=-50.0, max=50.0)

        self.episode_sums["rew_tracking"] += tracking_reward
        self.episode_sums["rew_energy_per_distance"] += efficiency_reward
        self.episode_sums["rew_fall"] += fall
        self.episode_sums["rew_spring_run_v2_tracking"] += tracking_reward
        self.episode_sums["rew_spring_run_v2_efficiency"] += efficiency_reward
        self.episode_sums["rew_spring_run_v2_viability"] += viability_reward
        self.episode_sums["rew_spring_run_v2_residual"] += residual_reward
        self.episode_sums["diag_spring_run_v2_specific_resistance"] += accounting[
            "specific_resistance"
        ]
        self.episode_sums["diag_spring_run_v2_viable"] += accounting["viable"]
        self.episode_sums["diag_spring_run_v2_motion_effective"] += accounting[
            "motion_effective"
        ]
        self.episode_sums["diag_spring_run_v2_impulse_effective"] += accounting[
            "impulse_effective"
        ]
        self.episode_sums["diag_spring_run_v2_motor_effective"] += accounting[
            "motor_effective"
        ]
        self.episode_sums["diag_spring_run_v2_tripod_coherence"] += accounting[
            "tripod_coherence"
        ]
        self.episode_sums["diag_spring_run_v2_tripod_alternation"] += accounting[
            "tripod_alternation"
        ]
        self.episode_sums[
            "diag_spring_run_v2_episode_mean_speed_tracking"
        ] += accounting["episode_mean_speed_tracking"]
        self.episode_sums[
            "diag_spring_run_v2_combined_speed_tracking"
        ] += accounting["combined_speed_tracking"]
        self.episode_sums[
            "diag_spring_run_v2_training_speed_tracking"
        ] += accounting["training_speed_tracking"]
        self.episode_sums["diag_spring_run_v2_cycle_mean_speed"] += accounting[
            "cycle_mean_speed_m_s"
        ]
        self.episode_sums["diag_spring_run_v2_cycle_speed_tracking"] += accounting[
            "cycle_speed_tracking"
        ]
        self.episode_sums["diag_spring_run_v2_residual_imbalance"] += (
            residual_imbalance
        )
        self.episode_sums["diag_spring_run_v2_residual_common_mode"] += torch.abs(
            residual_common_mode
        )
        self.episode_sums[
            "diag_spring_run_v2_action_saturation_fraction"
        ] += action_saturation_fraction
        self.episode_sums["diag_spring_run_v2_spring_store_j"] += (
            self._spring_run_v2_control_spring_store_j.sum(dim=1)
        )
        self.episode_sums["diag_spring_run_v2_spring_release_j"] += (
            self._spring_run_v2_control_spring_release_j.sum(dim=1)
        )
        self.episode_sums["diag_spring_run_v2_spring_damping_loss_j"] += (
            self._spring_run_v2_control_spring_damping_loss_j.sum(dim=1)
        )
        self.episode_sums["diag_spring_run_v2_phase_sync_events"] += (
            self._spring_run_v2_phase_sync_events_step
        )
        for leg_index in range(self.num_main_drive_joints):
            self.episode_sums[f"diag_spring_run_v2_leg_motion_{leg_index}"] += (
                self._spring_run_v2_control_angular_travel_rad[:, leg_index]
            )
            self.episode_sums[f"diag_spring_run_v2_leg_impulse_{leg_index}"] += (
                self._spring_run_v2_control_normal_impulse_n_s[:, leg_index]
            )
            self.episode_sums[f"diag_spring_run_v2_leg_motor_energy_{leg_index}"] += (
                self._spring_run_v2_control_motor_energy_per_leg_j[:, leg_index]
            )
        self.episode_sums["diag_forward_vel"] += self.base_lin_vel[:, 0]
        self.episode_sums["diag_lateral_vel"] += self.base_lin_vel[:, 1]
        self.episode_sums["diag_cmd_vx"] += self.commands[:, 0]
        self.episode_sums["diag_vel_error"] += torch.abs(
            self.commands[:, 0] - self.base_lin_vel[:, 0]
        )
        self.episode_sums["diag_base_height"] += height
        self.episode_sums["diag_tilt"] += tilt
        self.episode_sums["diag_contact_count"] += self._contact_count
        self.episode_sums["diag_airborne_count"] += self._spring_run_airborne.float()
        self.episode_sums["diag_energy_cost"] += self._spring_run_control_energy_j
        self.episode_sums["diag_progress_distance"] += self._spring_run_control_distance_m
        self.last_main_drive_vel = self.joint_vel[:, self._main_drive_indices].clone()
        return total

    def _reset_idx(self, env_ids: Sequence[int] | None) -> None:
        ids = self.robot._ALL_INDICES if env_ids is None else self._as_env_id_tensor(env_ids)
        assert ids is not None
        final_specific_resistance = self._spring_run_v2_current_specific_resistance[
            ids
        ].clone()
        final_viable = self._spring_run_v2_viable[ids].float().clone()
        final_motion = self._spring_run_v2_motion_effective[ids].clone()
        final_impulse = self._spring_run_v2_impulse_effective[ids].clone()
        final_motor = self._spring_run_v2_motor_effective[ids].clone()
        final_store = self._spring_run_v2_episode_spring_store_j[ids].sum(dim=1).clone()
        final_release = self._spring_run_v2_episode_spring_release_j[ids].sum(dim=1).clone()
        final_damping_loss = self._spring_run_v2_episode_spring_damping_loss_j[
            ids
        ].sum(dim=1).clone()
        super()._reset_idx(env_ids)

        transition_steps = int(
            self._phase_value(self.cfg.spring_run_phase_duty_transition_steps)
        )
        self._spring_run_v2_transition_progress[ids] = (
            1.0 if transition_steps <= 0 else 0.0
        )
        self._spring_run_v2_decoder_seed_authority[ids] = (
            self._phase_transition_value(
                self.cfg.spring_run_phase_seed_authority,
                self.cfg.spring_run_phase_start_seed_authority,
            )[ids]
        )
        self._spring_run_v2_decoder_residual_fraction[ids] = (
            self._phase_transition_value(
                self.cfg.spring_run_phase_residual_fraction,
                self.cfg.spring_run_phase_start_residual_fraction,
            )[ids]
        )
        self._spring_run_v2_decoder_minimum_fraction[ids] = (
            self._phase_transition_value(
                self.cfg.spring_run_phase_minimum_reference_fraction,
                self.cfg.spring_run_phase_start_minimum_reference_fraction,
            )[ids]
        )

        initial_clock = self._initial_gait_clock_s(ids)
        self._spring_run_v2_clock_s[ids] = initial_clock
        initial_stance_duration_s = torch.full_like(
            initial_clock,
            self._gait_period_s()
            * float(
                self._phase_value(
                    self.cfg.spring_run_phase_start_duty_factor
                )
            ),
        )
        phase, velocity = time_warped_alternating_tripod_seed(
            self._spring_run_v2_clock_s[ids],
            cycle_period_s=self._gait_period_s(),
            stance_duration_s=initial_stance_duration_s,
            stance_sweep_rad=float(self.cfg.spring_run_stance_sweep_rad),
        )
        desired = torch.remainder(
            phase
            + float(self.cfg.spring_run_touchdown_angle_rad)
            + self._spring_run_v2_asset_phase_offset_rad[ids]
            + math.pi,
            2.0 * math.pi,
        ) - math.pi
        joint_pos = self.robot.data.joint_pos[ids].clone()
        joint_vel = self.robot.data.joint_vel[ids].clone()
        joint_pos[:, self._main_drive_indices] = desired * self._direction_multiplier
        initial_effective_position = desired
        if (
            getattr(self, "_spring_run_v2_dev_scenarios", None) is None
            and self._spring_run_v2_training_reset_jitter_kind()
            == "initial_main_joint_phase"
        ):
            phase_jitter = self._spring_run_v2_sample_training_reset_jitter(
                ids,
                range_name=(
                    "spring_run_training_main_joint_phase_error_range_rad"
                ),
                dtype=joint_pos.dtype,
            )
            joint_pos[:, self._main_drive_indices] += (
                phase_jitter.unsqueeze(1) * self._direction_multiplier
            )
            initial_effective_position = (
                joint_pos[:, self._main_drive_indices] * self._direction_multiplier
            )
        joint_vel[:, self._main_drive_indices] = 0.0
        self.robot.write_joint_state_to_sim(joint_pos, joint_vel, None, ids)
        self.joint_pos[ids] = joint_pos
        self.joint_vel[ids] = joint_vel
        self._spring_run_v2_reference_phase[ids] = torch.remainder(
            phase
            + float(self.cfg.spring_run_touchdown_angle_rad)
            + self._spring_run_v2_asset_phase_offset_rad[ids],
            2.0 * math.pi,
        )
        initial_warmup = self._reference_warmup_scale()[ids]
        initial_command_clock_scale = command_conditioned_clock_scale(
            self.commands[ids, 0],
            cycle_period_s=self._gait_period_s(),
            stance_duration_s=self._stance_duration_s(),
            stance_sweep_rad=float(self.cfg.spring_run_stance_sweep_rad),
            effective_stride_m_per_revolution=float(
                self.cfg.spring_run_effective_stride_m_per_leg_revolution
            ),
            velocity_limit_rad_s=float(
                self.cfg.spring_run_reference_velocity_limit_rad_s
            ),
        )
        self._spring_run_v2_reference_velocity[ids] = (
            velocity
            * initial_warmup.unsqueeze(1)
            * initial_command_clock_scale.unsqueeze(1)
        )
        self._spring_run_v2_clock_governor_scale[ids] = 1.0
        self._spring_run_v2_command_clock_scale[ids] = initial_command_clock_scale
        self._spring_run_v2_max_positive_phase_lag_rad[ids] = 0.0
        self._action_warmup_scale[ids] = (
            initial_warmup * initial_command_clock_scale
        )
        self._spring_run_v2_previous_effective_position[ids] = (
            initial_effective_position
        )
        self._spring_run_v2_previous_tripod_contact[ids] = False
        self._spring_run_v2_normal_force_n[ids] = 0.0
        for buffer in (
            self._spring_run_v2_control_motor_energy_per_leg_j,
            self._spring_run_v2_episode_motor_energy_per_leg_j,
            self._spring_run_v2_episode_angular_travel_rad,
            self._spring_run_v2_episode_normal_impulse_n_s,
            self._spring_run_v2_episode_spring_store_j,
            self._spring_run_v2_episode_spring_release_j,
            self._spring_run_v2_episode_spring_damping_loss_j,
            self._spring_run_v2_control_angular_travel_rad,
            self._spring_run_v2_control_normal_impulse_n_s,
            self._spring_run_v2_control_spring_store_j,
            self._spring_run_v2_control_spring_release_j,
            self._spring_run_v2_control_spring_damping_loss_j,
        ):
            buffer[ids] = 0.0
        for window in (
            self._spring_run_v2_window_motor_energy_per_leg_j,
            self._spring_run_v2_window_angular_travel_rad,
            self._spring_run_v2_window_normal_impulse_n_s,
            self._spring_run_v2_window_spring_damping_loss_per_leg_j,
        ):
            window[:, ids, :] = 0.0
        self._spring_run_v2_window_forward_distance_m[:, ids] = 0.0
        for rolling_sum in (
            self._spring_run_v2_window_motor_energy_sum_j,
            self._spring_run_v2_window_angular_travel_sum_rad,
            self._spring_run_v2_window_normal_impulse_sum_n_s,
            self._spring_run_v2_window_spring_damping_loss_sum_j,
        ):
            rolling_sum[ids] = 0.0
        self._spring_run_v2_window_valid[:, ids] = False
        self._spring_run_v2_window_sample_count[ids] = 0
        self._spring_run_v2_cycle_mean_speed_m_s[ids] = 0.0
        self._spring_run_v2_cycle_speed_tracking[ids] = 0.0
        self._spring_run_v2_cycle_speed_window_ready[ids] = False
        self._spring_run_v2_cycle_speed_window_steps[ids] = 0
        self._spring_run_v2_post_transition_sample_count[ids] = 0
        self._spring_run_v2_episode_elapsed_s[ids] = 0.0
        self._spring_run_v2_tripod_coherence_sum[ids] = 0.0
        self._spring_run_v2_tripod_alternation_sum[ids] = 0.0
        self._spring_run_v2_tripod_samples[ids] = 0
        self._spring_run_v2_tripod_a_dominant_samples[ids] = 0.0
        self._spring_run_v2_tripod_b_dominant_samples[ids] = 0.0
        self._spring_run_v2_tripod_switch_count[ids] = 0.0
        self._spring_run_v2_tripod_a_to_b_switch_count[ids] = 0.0
        self._spring_run_v2_tripod_b_to_a_switch_count[ids] = 0.0
        self._spring_run_v2_tripod_dwell_score_sum[ids] = 0.0
        self._spring_run_v2_last_tripod_transition_time_s[ids] = 0.0
        self._spring_run_v2_previous_tripod_dominance[ids] = 0.0
        self._spring_run_v2_previous_specific_resistance[ids] = float(
            self.cfg.spring_run_specific_resistance_max
        )
        self._spring_run_v2_current_specific_resistance[ids] = float(
            self.cfg.spring_run_specific_resistance_max
        )
        self._spring_run_v2_viable[ids] = False
        self._spring_run_v2_viability_score[ids] = 0.0
        self._spring_run_v2_motion_effective[ids] = 0.0
        self._spring_run_v2_impulse_effective[ids] = 0.0
        self._spring_run_v2_motor_effective[ids] = 0.0
        self._spring_run_v2_phase_sync_events[ids] = 0.0
        self._spring_run_v2_phase_sync_events_step[ids] = 0.0
        self._spring_run_v2_history_step[ids] = -1
        self._spring_run_last_contact_update_step = -1

        self.extras.setdefault("log", {})
        self.extras["log"]["SpringRunV2/final_specific_resistance"] = float(
            final_specific_resistance.mean().item()
        )
        self.extras["log"]["SpringRunV2/final_viable_ratio"] = float(
            final_viable.mean().item()
        )
        self.extras["log"]["SpringRunV2/final_motion_effective"] = float(
            final_motion.mean().item()
        )
        self.extras["log"]["SpringRunV2/final_impulse_effective"] = float(
            final_impulse.mean().item()
        )
        self.extras["log"]["SpringRunV2/final_motor_effective"] = float(
            final_motor.mean().item()
        )
        self.extras["log"]["SpringRunV2/final_spring_store_j"] = float(
            final_store.mean().item()
        )
        self.extras["log"]["SpringRunV2/final_spring_release_j"] = float(
            final_release.mean().item()
        )
        self.extras["log"]["SpringRunV2/final_spring_damping_loss_j"] = float(
            final_damping_loss.mean().item()
        )
        self._apply_spring_run_v2_dev_reset(ids)


assert tuple(CLASSIC_TRIPOD_A) == (1, 2, 4)
assert tuple(CLASSIC_TRIPOD_B) == (0, 3, 5)
assert set(EXPECTED_FOOT_BODY_NAMES) == {
    "right_feet_1",
    "right_feet_2",
    "right_feet_3",
    "left_feet_1",
    "left_feet_2",
    "left_feet_3",
}
assert len(EXPECTED_BODY_CONTACT_NAMES) == 19
