"""CPU-testable objective helpers for the isolated SpringRun V2 contract.

This module intentionally has no Isaac Lab imports.  It owns only the pure
mathematics needed to seed an alternating-tripod limit cycle, reject
few-leg locomotion, and score energy efficiency after speed and locomotion
viability have both been established.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence

import torch

from tools.sim2real.spring_run_v2_contract import CURRENT_CONTRACT_ID


SPRING_RUN_V2_CONTRACT_ID = CURRENT_CONTRACT_ID

# The imported USD's actuator/terminal-foot order is not front-to-rear:
# [right-middle, right-front, right-rear,
#  left-rear, left-middle, left-front].  Keep this physical binding explicit;
# relabelling the vector as [RF, RM, RR, LF, LM, LR] silently creates two
# non-supporting pseudo-tripods and was the root cause of the original D0 fall.
ACTUATOR_LEG_ORDER = ("RM", "RF", "RR", "LR", "LM", "LF")
CLASSIC_TRIPOD_A = (1, 2, 4)  # RF, RR, LM
CLASSIC_TRIPOD_B = (0, 3, 5)  # RM, LR, LF

SPRING_RUN_V2_SEED_CYCLE_PERIOD_S = 0.45
SPRING_RUN_V2_SEED_STANCE_DURATION_S = 0.17
SPRING_RUN_V2_SEED_STANCE_SWEEP_RAD = math.radians(51.0)
STANDARD_GRAVITY_M_S2 = 9.80665
NUM_LEGS = 6


def motor_safe_buehler_command_limit_m_s(
    *,
    cycle_period_s: float,
    stance_duration_s: float,
    stance_sweep_rad: float,
    effective_stride_m_per_revolution: float,
    velocity_limit_rad_s: float,
) -> float:
    """Return the largest command whose stance and swing rates fit the motor."""

    period = _require_positive_finite(cycle_period_s, name="cycle_period_s")
    stance_duration = _require_positive_finite(
        stance_duration_s, name="stance_duration_s"
    )
    stance_sweep = _require_positive_finite(
        stance_sweep_rad, name="stance_sweep_rad"
    )
    stride = _require_positive_finite(
        effective_stride_m_per_revolution,
        name="effective_stride_m_per_revolution",
    )
    velocity_limit = _require_positive_finite(
        velocity_limit_rad_s, name="velocity_limit_rad_s"
    )
    if stance_duration >= period:
        raise ValueError("stance_duration_s must be shorter than cycle_period_s")
    if stance_sweep >= 2.0 * math.pi:
        raise ValueError("stance_sweep_rad must be smaller than one revolution")
    base_peak_velocity = max(
        stance_sweep / stance_duration,
        (2.0 * math.pi - stance_sweep) / (period - stance_duration),
    )
    return velocity_limit * stride / (period * base_peak_velocity)


def command_conditioned_clock_scale(
    forward_command_m_s: torch.Tensor,
    *,
    cycle_period_s: float,
    stance_duration_s: float,
    stance_sweep_rad: float,
    effective_stride_m_per_revolution: float,
    velocity_limit_rad_s: float,
) -> torch.Tensor:
    """Map forward speed to a dimensionless Buehler-clock rate.

    One effective leg revolution advances the body by the calibrated stride,
    so the requested cadence is ``v / stride``.  The unscaled Buehler clock
    runs at ``1 / period``; multiplying it by ``v * period / stride`` makes
    both its phase derivative and its motor-velocity reference respond to the
    command.  This prevents a fixed-cadence teacher from presenting different
    speed labels for the same physical trajectory.
    """

    _require_float_vector(forward_command_m_s, name="forward_command_m_s")
    if not torch.isfinite(forward_command_m_s).all():
        raise ValueError("forward_command_m_s must be finite")
    if torch.any(forward_command_m_s < 0.0):
        raise ValueError("forward_command_m_s must be non-negative")
    period = _require_positive_finite(cycle_period_s, name="cycle_period_s")
    stride = _require_positive_finite(
        effective_stride_m_per_revolution,
        name="effective_stride_m_per_revolution",
    )
    maximum_command = motor_safe_buehler_command_limit_m_s(
        cycle_period_s=period,
        stance_duration_s=stance_duration_s,
        stance_sweep_rad=stance_sweep_rad,
        effective_stride_m_per_revolution=stride,
        velocity_limit_rad_s=velocity_limit_rad_s,
    )
    tolerance = 16.0 * torch.finfo(forward_command_m_s.dtype).eps
    if torch.any(forward_command_m_s > maximum_command + tolerance):
        raise ValueError(
            "forward_command_m_s exceeds the motor-safe Buehler waveform limit "
            f"of {maximum_command:.6f} m/s"
        )
    return forward_command_m_s * (period / stride)


def bounded_buehler_residual_velocity(
    neutral_velocity_rad_s: torch.Tensor,
    actions: torch.Tensor,
    phase_error_rad: torch.Tensor,
    *,
    residual_fraction: float | torch.Tensor,
    phase_lock_gain_s: float,
    phase_lock_authority: float | torch.Tensor,
    minimum_reference_fraction: float | torch.Tensor,
    velocity_limit_rad_s: float,
) -> torch.Tensor:
    """Decode every stage around the same command-conditioned neutral gait.

    Zero action always contributes zero learned residual and leaves the
    phase-specific, command-conditioned Buehler neutral unchanged.  Teacher
    phase locking remains an additive D1/D2 scaffold.  Later stages gain more
    residual range, including the ability to stop an individual leg, without
    reinterpreting zero as a half-speed direct-motor command.
    """

    for name, value in (
        ("neutral_velocity_rad_s", neutral_velocity_rad_s),
        ("actions", actions),
        ("phase_error_rad", phase_error_rad),
    ):
        _require_leg_matrix(value, name=name)
    if not (
        neutral_velocity_rad_s.shape == actions.shape == phase_error_rad.shape
    ):
        raise ValueError("Buehler decoder matrices must have identical shapes")
    if not (
        neutral_velocity_rad_s.device == actions.device == phase_error_rad.device
    ):
        raise ValueError("Buehler decoder matrices must use the same device")
    if not (
        neutral_velocity_rad_s.dtype == actions.dtype == phase_error_rad.dtype
    ):
        raise ValueError("Buehler decoder matrices must use the same dtype")
    if not (
        torch.isfinite(neutral_velocity_rad_s).all()
        and torch.isfinite(actions).all()
        and torch.isfinite(phase_error_rad).all()
        and torch.all(neutral_velocity_rad_s >= 0.0)
    ):
        raise ValueError(
            "Buehler decoder inputs must be finite and neutral velocity non-negative"
        )

    def _unit_interval_parameter(
        value: float | torch.Tensor, *, name: str
    ) -> float | torch.Tensor:
        if isinstance(value, torch.Tensor):
            _require_float_vector(value, name=name)
            if (
                value.shape[0] != neutral_velocity_rad_s.shape[0]
                or value.device != neutral_velocity_rad_s.device
                or value.dtype != neutral_velocity_rad_s.dtype
            ):
                raise ValueError(
                    f"tensor {name} must match the decoder batch, device, and dtype"
                )
            if not torch.isfinite(value).all() or torch.any(
                (value < 0.0) | (value > 1.0)
            ):
                raise ValueError(f"{name} must be finite and in [0, 1]")
            return value.unsqueeze(1)
        scalar = float(value)
        if not math.isfinite(scalar) or not 0.0 <= scalar <= 1.0:
            raise ValueError(f"{name} must be finite and in [0, 1]")
        return scalar

    residual = _unit_interval_parameter(
        residual_fraction, name="residual_fraction"
    )
    gain = float(phase_lock_gain_s)
    authority = _unit_interval_parameter(
        phase_lock_authority, name="phase_lock_authority"
    )
    minimum_fraction = _unit_interval_parameter(
        minimum_reference_fraction, name="minimum_reference_fraction"
    )
    velocity_limit = _require_positive_finite(
        velocity_limit_rad_s, name="velocity_limit_rad_s"
    )
    if not math.isfinite(gain) or gain < 0.0:
        raise ValueError("phase_lock_gain_s must be non-negative and finite")

    multiplier = torch.clamp(
        1.0 + residual * torch.clamp(actions, min=-1.0, max=1.0),
        min=0.0,
    )
    requested = (
        neutral_velocity_rad_s * multiplier
        + gain * authority * phase_error_rad
    )
    minimum = neutral_velocity_rad_s * minimum_fraction
    return torch.clamp(torch.maximum(requested, minimum), 0.0, velocity_limit)


def phase_coherent_residual_cost(
    actions: torch.Tensor,
    *,
    common_mode_weight: float,
) -> torch.Tensor:
    """Penalize inter-leg distortion separately from shared cadence control."""

    _require_leg_matrix(actions, name="actions")
    weight = float(common_mode_weight)
    if not math.isfinite(weight) or weight < 0.0:
        raise ValueError("common_mode_weight must be non-negative and finite")
    if not torch.isfinite(actions).all():
        raise ValueError("actions must be finite")
    common_mode = torch.mean(actions, dim=1, keepdim=True)
    imbalance = torch.mean(torch.square(actions - common_mode), dim=1)
    return imbalance + weight * torch.square(common_mode.squeeze(1))


def tripod_coherent_residual_actions(actions: torch.Tensor) -> torch.Tensor:
    """Project six policy outputs onto the two physical tripod residuals.

    A RHex alternating-tripod gait has two virtual legs. Averaging each
    classic tripod keeps phase-specific authority while making it impossible
    for one motor to detach from the other two legs in its support group.
    """

    _require_leg_matrix(actions, name="actions")
    if not torch.isfinite(actions).all():
        raise ValueError("actions must be finite")
    tripod_a_mean = torch.mean(actions[:, list(CLASSIC_TRIPOD_A)], dim=1)
    tripod_b_mean = torch.mean(actions[:, list(CLASSIC_TRIPOD_B)], dim=1)
    # USD motor order is RM, RF, RR, LR, LM, LF. Construct the whole result
    # in one contiguous operation; do not expose a partially initialized
    # advanced-index scatter tensor to the simulator control path.
    return torch.stack(
        (
            tripod_b_mean,
            tripod_a_mean,
            tripod_a_mean,
            tripod_b_mean,
            tripod_a_mean,
            tripod_b_mean,
        ),
        dim=1,
    )


def startup_dense_speed_tracking(
    cycle_tracking_score: torch.Tensor,
    episode_tracking_score: torch.Tensor,
    cycle_window_ready: torch.Tensor,
) -> torch.Tensor:
    """Return causal dense tracking until strict dual-horizon evidence is ready.

    A complete post-transition gait cycle is deliberately required by formal
    acceptance and energy accounting. PPO still needs a speed signal before
    that cycle exists, so training uses signed episode-mean tracking during
    warm-up and switches exactly to the strict cycle-times-episode score once
    the causal cycle window is ready.
    """

    _require_float_vector(cycle_tracking_score, name="cycle_tracking_score")
    _require_float_vector(episode_tracking_score, name="episode_tracking_score")
    if episode_tracking_score.shape != cycle_tracking_score.shape:
        raise ValueError("episode_tracking_score must have the cycle tracking shape")
    if episode_tracking_score.dtype != cycle_tracking_score.dtype:
        raise ValueError("tracking scores must use the same dtype")
    if episode_tracking_score.device != cycle_tracking_score.device:
        raise ValueError("tracking scores must use the same device")
    if cycle_window_ready.shape != cycle_tracking_score.shape:
        raise ValueError("cycle_window_ready must have the tracking shape")
    if cycle_window_ready.dtype != torch.bool:
        raise ValueError("cycle_window_ready must be boolean")
    if cycle_window_ready.device != cycle_tracking_score.device:
        raise ValueError("cycle_window_ready must use the tracking device")
    valid = (
        torch.isfinite(cycle_tracking_score)
        & torch.isfinite(episode_tracking_score)
        & (cycle_tracking_score >= 0.0)
        & (cycle_tracking_score <= 1.0)
        & (episode_tracking_score >= 0.0)
        & (episode_tracking_score <= 1.0)
    )
    strict_tracking = cycle_tracking_score * episode_tracking_score
    dense_tracking = torch.where(
        cycle_window_ready,
        strict_tracking,
        episode_tracking_score,
    )
    return torch.where(valid, dense_tracking, torch.zeros_like(dense_tracking))


def phase_lag_clock_governor(
    reference_phase_rad: torch.Tensor,
    actual_phase_rad: torch.Tensor,
    *,
    soft_lag_rad: float,
    stop_lag_rad: float,
) -> torch.Tensor:
    """Return a fail-closed clock scale from the worst positive leg lag.

    The gait clock must not lap a torque-limited physical leg. Ahead legs do
    not slow the clock; one lagging or non-finite leg is sufficient to slow or
    stop its environment's shared clock.
    """

    if reference_phase_rad.ndim != 2 or reference_phase_rad.shape[-1] != NUM_LEGS:
        raise ValueError("reference_phase_rad must have shape [N, 6]")
    if actual_phase_rad.shape != reference_phase_rad.shape:
        raise ValueError("actual_phase_rad must match reference_phase_rad")
    if (
        not math.isfinite(soft_lag_rad)
        or not math.isfinite(stop_lag_rad)
        or soft_lag_rad < 0.0
        or stop_lag_rad <= soft_lag_rad
        or stop_lag_rad >= math.pi
    ):
        raise ValueError("phase-lag thresholds must satisfy 0 <= soft < stop < pi")

    finite = torch.isfinite(reference_phase_rad).all(dim=1) & torch.isfinite(
        actual_phase_rad
    ).all(dim=1)
    safe_reference = torch.nan_to_num(reference_phase_rad)
    safe_actual = torch.nan_to_num(actual_phase_rad)
    wrapped_error = torch.atan2(
        torch.sin(safe_reference - safe_actual),
        torch.cos(safe_reference - safe_actual),
    )
    maximum_positive_lag = torch.relu(wrapped_error).amax(dim=1)
    scale = 1.0 - torch.clamp(
        (maximum_positive_lag - soft_lag_rad) / (stop_lag_rad - soft_lag_rad),
        min=0.0,
        max=1.0,
    )
    return torch.where(finite, scale, torch.zeros_like(scale))


def _plain_config_value(value: object) -> object:
    if isinstance(value, Mapping):
        return {str(key): _plain_config_value(item) for key, item in value.items()}
    if isinstance(value, Sequence) and not isinstance(value, (str, bytes, bytearray)):
        return [_plain_config_value(item) for item in value]
    return value


def _nested_config_value(value: object, *path: str) -> object:
    current = value
    for name in path:
        if isinstance(current, Mapping):
            current = current.get(name)
        else:
            current = getattr(current, name, None)
    return _plain_config_value(current)


def spring_run_v2_config_contract_violations(
    cfg: object, *, method_contract: object | None = None
) -> tuple[str, ...]:
    """Return critical plant, observation, gait, and objective drift."""

    expected = {
        "spring_run_contract_id": SPRING_RUN_V2_CONTRACT_ID,
        "spring_run_simulation_only": True,
        "physics_hz": 240,
        "control_hz": 60,
        "decimation": 4,
        "command_resample_on_timer": False,
        "spring_backend": "native",
        "action_space": 6,
        "observation_space": 50,
        "policy_history_length": 9,
        "history_observation_space": 400,
        "critic_privileged_observation_space": 80,
        "teacher_observation_space": 530,
        "state_space": 80,
        "tripod_a_leg_indices": list(CLASSIC_TRIPOD_A),
        "tripod_b_leg_indices": list(CLASSIC_TRIPOD_B),
        "tripod_phase_offset": math.pi,
        "spring_run_gait_period_s": SPRING_RUN_V2_SEED_CYCLE_PERIOD_S,
        "spring_run_stance_duration_s": SPRING_RUN_V2_SEED_STANCE_DURATION_S,
        "spring_run_stance_sweep_rad": SPRING_RUN_V2_SEED_STANCE_SWEEP_RAD,
        "spring_run_asset_phase_offset_rad": math.radians(-45.0),
        "spring_run_phase_gait_period_s": {
            "teacher_bootstrap": 0.70,
            "teacher_spring": 0.65,
            "teacher_efficiency": 0.45,
            "student_distillation": 0.45,
        },
        "spring_run_phase_stance_duration_s": {
            "teacher_bootstrap": 0.4305,
            "teacher_spring": 0.40,
            "teacher_efficiency": 0.17,
            "student_distillation": 0.17,
        },
        "spring_run_phase_start_duty_factor": {
            "teacher_bootstrap": 0.65,
            "teacher_spring": 0.65,
            "teacher_efficiency": 0.59,
            "student_distillation": 0.59,
        },
        "spring_run_phase_duty_transition_steps": {
            "teacher_bootstrap": 90,
            "teacher_spring": 90,
            "teacher_efficiency": 120,
            "student_distillation": 120,
        },
        "spring_run_phase_reference_warmup_steps": {
            "teacher_bootstrap": 90,
            "teacher_spring": 90,
            "teacher_efficiency": 90,
            "student_distillation": 90,
        },
        "spring_run_phase_reference_warmup_floor": {
            "teacher_bootstrap": 0.05,
            "teacher_spring": 0.05,
            "teacher_efficiency": 0.05,
            "student_distillation": 0.05,
        },
        "spring_run_reference_velocity_limit_rad_s": 22.5,
        "spring_run_effective_stride_m_per_leg_revolution": 0.1285,
        "spring_run_phase_lock_gain_s": 3.0,
        "spring_run_phase_seed_authority": {
            "teacher_bootstrap": 1.0,
            "teacher_spring": 1.0,
            "teacher_efficiency": 1.0,
            "student_distillation": 1.0,
        },
        "spring_run_phase_start_seed_authority": {
            "teacher_bootstrap": 1.0,
            "teacher_spring": 1.0,
            "teacher_efficiency": 0.9,
            "student_distillation": 1.0,
        },
        "spring_run_phase_residual_fraction": {
            "teacher_bootstrap": 0.15,
            "teacher_spring": 0.15,
            "teacher_efficiency": 0.6,
            "student_distillation": 0.6,
        },
        "spring_run_phase_start_residual_fraction": {
            "teacher_bootstrap": 0.05,
            "teacher_spring": 0.05,
            "teacher_efficiency": 0.2,
            "student_distillation": 0.6,
        },
        "spring_run_phase_minimum_reference_fraction": {
            "teacher_bootstrap": 0.65,
            "teacher_spring": 0.65,
            "teacher_efficiency": 0.25,
            "student_distillation": 0.25,
        },
        "spring_run_phase_start_minimum_reference_fraction": {
            "teacher_bootstrap": 0.65,
            "teacher_spring": 0.65,
            "teacher_efficiency": 0.6,
            "student_distillation": 0.25,
        },
        "spring_run_clock_lag_governor_soft_rad": 0.35,
        "spring_run_clock_lag_governor_stop_rad": 0.90,
        "spring_stiffness_nm_per_rad": [60.0] * 6,
        "spring_damping_nm_s_per_rad": [0.25] * 6,
        "spring_calibrated": False,
        "spring_run_contact_force_threshold_n": 2.0,
        "spring_run_contact_debounce_physics_frames": 2,
        "enable_ground_filtered_foot_contact_sensors": True,
        "ground_filtered_foot_contact_prim_paths": [
            "{ENV_REGEX_NS}/Robot/test_7/right_feet_1",
            "{ENV_REGEX_NS}/Robot/test_7/right_feet_2",
            "{ENV_REGEX_NS}/Robot/test_7/right_feet_3",
            "{ENV_REGEX_NS}/Robot/test_7/left_feet_3",
            "{ENV_REGEX_NS}/Robot/test_7/left_feet_2",
            "{ENV_REGEX_NS}/Robot/test_7/left_feet_1",
        ],
        "ground_contact_filter_prim_path": (
            "/World/ground/terrain/GroundPlane/CollisionPlane"
        ),
        "ground_filtered_contact_max_data_count_per_prim": 16,
        "spring_run_phase_command_ladders": {
            "teacher_bootstrap": [
                [0.11, 0.0, 0.0],
                [0.14, 0.0, 0.0],
                [0.17, 0.0, 0.0],
            ],
            "teacher_spring": [
                [0.14, 0.0, 0.0],
                [0.17, 0.0, 0.0],
                [0.18, 0.0, 0.0],
            ],
            "teacher_efficiency": [
                [0.18, 0.0, 0.0],
                [0.20, 0.0, 0.0],
                [0.21, 0.0, 0.0],
            ],
            "student_distillation": [
                [0.18, 0.0, 0.0],
                [0.20, 0.0, 0.0],
                [0.21, 0.0, 0.0],
            ],
        },
        "spring_run_training_reset_jitter_kind": "none",
        "spring_run_training_clock_offset_range_s": [-0.02, 0.02],
        "spring_run_training_main_joint_phase_error_range_rad": [-0.02, 0.02],
        "spring_run_reward_scales": {
            "velocity_tracking": 8.0,
            "velocity_tracking_sigma_m_s": 0.08,
            "constrained_specific_resistance": 3.0,
            "locomotion_viability": 4.0,
            "lateral_velocity_safety": 1.5,
            "yaw_velocity_safety": 0.75,
            "tilt_safety": 1.5,
            "excess_vertical_speed_safety": 0.25,
            "fall": -10.0,
        },
        "spring_run_training_velocity_tracking_sigma_m_s": 0.04,
        "spring_run_training_viability_floor": 0.25,
        "spring_run_phase_energy_scale": {
            "teacher_bootstrap": 0.0,
            "teacher_spring": 0.0,
            "teacher_efficiency": 1.0,
            "student_distillation": 1.0,
        },
        "spring_run_phase_residual_regularization_scale": {
            "teacher_bootstrap": 0.5,
            "teacher_spring": 1.0,
            "teacher_efficiency": 0.05,
            "student_distillation": 0.0,
        },
        "spring_run_phase_residual_common_mode_weight": {
            "teacher_bootstrap": 0.05,
            "teacher_spring": 0.05,
            "teacher_efficiency": 1.0,
            "student_distillation": 1.0,
        },
        "spring_run_robot_mass_kg": 12.0,
        "spring_run_gravity_m_s2": 9.81,
        "robot_mass_kg": 12.0,
        "robot_leg_module_mass_kg": 0.858,
        "spring_run_specific_resistance_max": 5.0,
        "spring_run_viability_min_elapsed_s": 0.9,
        "spring_run_viability_window_s": 1.4,
        "spring_run_d0_seed_speed_tracking_min": 0.2,
        "spring_run_viability_speed_tracking_min": 0.8,
        "spring_run_viability_min_leg_angular_travel_rad": 3.0,
        "spring_run_viability_min_leg_normal_impulse_n_s": 1.0,
        "spring_run_viability_min_leg_motor_energy_j": 0.01,
        "spring_run_viability_motion_effective_min": 0.82,
        "spring_run_viability_impulse_effective_min": 0.72,
        "spring_run_viability_energy_effective_min": 0.55,
        "spring_run_viability_min_leg_motion_share": 0.07,
        "spring_run_viability_min_leg_impulse_share": 0.04,
        "spring_run_viability_max_leg_impulse_share": 0.3,
        "spring_run_viability_tripod_coherence_min": 0.6,
        "spring_run_viability_tripod_dominance_separation_min": 2.0 / 3.0,
        "spring_run_viability_tripod_transition_age_half_periods_max": 1.5,
        "spring_run_viability_tripod_alternation_min": 0.5,
        "spring_run_spring_uncertainty_enable": True,
        "spring_run_spring_stiffness_scale_range": [0.85, 1.15],
        "spring_run_spring_damping_scale_range": [0.75, 1.25],
        "domain_randomization_enable": False,
        "dr_push_enable": False,
        "add_noise": False,
        "terrain_curriculum_enable": False,
    }
    if method_contract is not None:
        from tools.sim2real.spring_run_v2_method import (
            environment_contract_overrides,
        )

        expected.update(environment_contract_overrides(method_contract))
    violations = []
    for name, expected_value in expected.items():
        if _plain_config_value(getattr(cfg, name, None)) != expected_value:
            violations.append(name)
    try:
        phase_periods = getattr(cfg, "spring_run_phase_gait_period_s")
        phase_stances = getattr(cfg, "spring_run_phase_stance_duration_s")
        phase_start_duties = getattr(cfg, "spring_run_phase_start_duty_factor")
        phase_ladders = getattr(cfg, "spring_run_phase_command_ladders")
        for phase in (
            "teacher_bootstrap",
            "teacher_spring",
            "teacher_efficiency",
            "student_distillation",
        ):
            speeds = torch.tensor(
                [float(row[0]) for row in phase_ladders[phase]],
                dtype=torch.float64,
            )
            command_conditioned_clock_scale(
                speeds,
                cycle_period_s=float(phase_periods[phase]),
                stance_duration_s=float(phase_stances[phase]),
                stance_sweep_rad=float(cfg.spring_run_stance_sweep_rad),
                effective_stride_m_per_revolution=float(
                    cfg.spring_run_effective_stride_m_per_leg_revolution
                ),
                velocity_limit_rad_s=float(
                    cfg.spring_run_reference_velocity_limit_rad_s
                ),
            )
            start_stance_s = float(phase_periods[phase]) * float(
                phase_start_duties[phase]
            )
            command_conditioned_clock_scale(
                speeds,
                cycle_period_s=float(phase_periods[phase]),
                stance_duration_s=start_stance_s,
                stance_sweep_rad=float(cfg.spring_run_stance_sweep_rad),
                effective_stride_m_per_revolution=float(
                    cfg.spring_run_effective_stride_m_per_leg_revolution
                ),
                velocity_limit_rad_s=float(
                    cfg.spring_run_reference_velocity_limit_rad_s
                ),
            )
    except (AttributeError, KeyError, TypeError, ValueError):
        violations.append("spring_run_phase_command_ladders.motor_envelope")
    nested_expected = {
        "terrain.terrain_type": (("terrain", "terrain_type"), "plane"),
        "terrain.prim_path": (("terrain", "prim_path"), "/World/ground"),
        "sim.dt": (("sim", "dt"), 1.0 / 240.0),
        "sim.gravity": (("sim", "gravity"), [0.0, 0.0, -9.81]),
        "sim.physics_material.static_friction": (
            ("sim", "physics_material", "static_friction"),
            1.2,
        ),
        "sim.physics_material.dynamic_friction": (
            ("sim", "physics_material", "dynamic_friction"),
            1.0,
        ),
        "sim.physics_material.friction_combine_mode": (
            ("sim", "physics_material", "friction_combine_mode"),
            "max",
        ),
        "sim.physics_material.restitution": (
            ("sim", "physics_material", "restitution"),
            0.0,
        ),
        "sim.physx.friction_offset_threshold": (
            ("sim", "physx", "friction_offset_threshold"),
            0.01,
        ),
        "sim.physx.friction_correlation_distance": (
            ("sim", "physx", "friction_correlation_distance"),
            0.005,
        ),
        "robot_cfg.spawn.collision_props.contact_offset": (
            ("robot_cfg", "spawn", "collision_props", "contact_offset"),
            0.002,
        ),
        "robot_cfg.spawn.collision_props.rest_offset": (
            ("robot_cfg", "spawn", "collision_props", "rest_offset"),
            0.0,
        ),
        "robot_cfg.spawn.articulation_props.enabled_self_collisions": (
            ("robot_cfg", "spawn", "articulation_props", "enabled_self_collisions"),
            True,
        ),
        "robot_cfg.actuators.main_drive.effort_limit": (
            ("robot_cfg", "actuators", "main_drive", "effort_limit"),
            1.76,
        ),
        "robot_cfg.actuators.main_drive.saturation_effort": (
            ("robot_cfg", "actuators", "main_drive", "saturation_effort"),
            2.54,
        ),
        "robot_cfg.actuators.main_drive.effort_limit_sim": (
            ("robot_cfg", "actuators", "main_drive", "effort_limit_sim"),
            1.76,
        ),
        "robot_cfg.actuators.main_drive.velocity_limit": (
            ("robot_cfg", "actuators", "main_drive", "velocity_limit"),
            23.4,
        ),
        "robot_cfg.actuators.abad.effort_limit_sim": (
            ("robot_cfg", "actuators", "abad", "effort_limit_sim"),
            4.413,
        ),
    }
    for label, (path, expected_value) in nested_expected.items():
        if _nested_config_value(cfg, *path) != expected_value:
            violations.append(label)
    phases = tuple(getattr(cfg, "spring_run_training_phases", ()))
    selected = getattr(cfg, "spring_run_training_phase", None)
    if phases != (
        "teacher_bootstrap",
        "teacher_spring",
        "teacher_efficiency",
        "student_distillation",
    ):
        violations.append("spring_run_training_phases")
    if selected not in phases:
        violations.append("spring_run_training_phase")
    return tuple(violations)


def spring_run_v2_agent_contract_violations(
    agent_cfg: object,
    *,
    method_contract: object | None = None,
    phase: str | None = None,
) -> tuple[str, ...]:
    """Return drift from the three allowlisted SpringRun v2 runner routes."""

    route = (
        getattr(agent_cfg, "class_name", None),
        getattr(agent_cfg, "experiment_name", None),
    )
    routes = {
        ("OnPolicyRunner", "redrhex_spring_run_v2"): {
            "obs_groups": {"policy": ["policy", "history"], "critic": ["teacher"]},
            "noise": 0.12,
            "algorithm": "PPO",
        },
        ("OnPolicyRunner", "redrhex_spring_run_v2_teacher"): {
            "obs_groups": {"policy": ["teacher"], "critic": ["teacher"]},
            "noise": 0.12,
            "algorithm": "PPO",
        },
        ("DistillationRunner", "redrhex_spring_run_v2_distill"): {
            "obs_groups": {"policy": ["policy", "history"], "teacher": ["teacher"]},
            "noise": 0.10,
            "algorithm": "Distillation",
        },
    }
    expected = routes.get(route)
    if expected is None:
        return ("agent.class_name", "agent.experiment_name")
    violations = []
    common = {
        "num_steps_per_env": 32,
        "save_interval": 50,
        "clip_actions": 1.0,
        "logger": "tensorboard",
        "obs_groups": expected["obs_groups"],
    }
    for name, value in common.items():
        if _plain_config_value(getattr(agent_cfg, name, None)) != value:
            violations.append(f"agent.{name}")
    policy = getattr(agent_cfg, "policy", None)
    if getattr(policy, "init_noise_std", None) != expected["noise"]:
        violations.append("agent.policy.init_noise_std")
    algorithm = getattr(agent_cfg, "algorithm", None)
    if getattr(algorithm, "class_name", None) != expected["algorithm"]:
        violations.append("agent.algorithm.class_name")
    if expected["algorithm"] == "PPO":
        desired_kl = 0.008
        if method_contract is not None:
            from tools.sim2real.spring_run_v2_method import agent_contract_overrides

            if phase is None:
                violations.append("agent.method_phase")
            else:
                desired_kl = float(
                    agent_contract_overrides(method_contract, phase=phase)[
                        "desired_kl"
                    ]
                )
        if getattr(algorithm, "desired_kl", None) != desired_kl:
            violations.append("agent.algorithm.desired_kl")
    return tuple(violations)


def _require_float_vector(value: torch.Tensor, *, name: str) -> None:
    if not isinstance(value, torch.Tensor):
        raise TypeError(f"{name} must be a torch.Tensor")
    if value.ndim != 1:
        raise ValueError(f"{name} must have shape (N,)")
    if not torch.is_floating_point(value):
        raise TypeError(f"{name} must use a floating-point dtype")


def _require_leg_matrix(value: torch.Tensor, *, name: str) -> None:
    if not isinstance(value, torch.Tensor):
        raise TypeError(f"{name} must be a torch.Tensor")
    if value.ndim != 2 or value.shape[1] != NUM_LEGS:
        raise ValueError(f"{name} must have shape (N, {NUM_LEGS})")
    if not torch.is_floating_point(value):
        raise TypeError(f"{name} must use a floating-point dtype")


def _require_positive_finite(value: float, *, name: str) -> float:
    result = float(value)
    if not math.isfinite(result) or result <= 0.0:
        raise ValueError(f"{name} must be positive and finite")
    return result


def causal_command_cycle_speed(
    signed_distance_window_m: torch.Tensor,
    valid_window: torch.Tensor,
    commanded_forward_m_s: torch.Tensor,
    *,
    next_write_index: int,
    effective_stride_m_per_revolution: float,
    step_dt_s: float,
) -> dict[str, torch.Tensor]:
    """Measure signed speed over one requested gait cycle, causally.

    ``signed_distance_window_m`` is a circular buffer with shape ``(W, N)``.
    The newest completed control sample is immediately before
    ``next_write_index``.  Each environment uses
    ``ceil((stride / command) / dt)`` recent samples.  The oldest sample is
    fractionally weighted so the denominator is the exact requested cycle,
    rather than a discretized, slightly-too-long interval.  Invalid commands
    or a window that is too short fail closed through ``request_valid`` and
    ``ready``.
    """

    if not isinstance(signed_distance_window_m, torch.Tensor):
        raise TypeError("signed_distance_window_m must be a torch.Tensor")
    if signed_distance_window_m.ndim != 2 or not torch.is_floating_point(
        signed_distance_window_m
    ):
        raise ValueError("signed_distance_window_m must have floating shape (W, N)")
    if not isinstance(valid_window, torch.Tensor):
        raise TypeError("valid_window must be a torch.Tensor")
    if valid_window.shape != signed_distance_window_m.shape or valid_window.dtype != torch.bool:
        raise ValueError("valid_window must be boolean with the same shape as distance")
    if valid_window.device != signed_distance_window_m.device:
        raise ValueError("valid_window must use the distance device")
    _require_float_vector(commanded_forward_m_s, name="commanded_forward_m_s")
    if (
        commanded_forward_m_s.shape[0] != signed_distance_window_m.shape[1]
        or commanded_forward_m_s.device != signed_distance_window_m.device
        or commanded_forward_m_s.dtype != signed_distance_window_m.dtype
    ):
        raise ValueError("commanded_forward_m_s must match the window batch")
    window_steps = int(signed_distance_window_m.shape[0])
    if window_steps <= 0:
        raise ValueError("signed_distance_window_m must contain at least one sample")
    if isinstance(next_write_index, bool) or not isinstance(next_write_index, int):
        raise TypeError("next_write_index must be an integer")
    if next_write_index < 0 or next_write_index >= window_steps:
        raise ValueError("next_write_index is outside the circular buffer")
    stride = _require_positive_finite(
        effective_stride_m_per_revolution,
        name="effective_stride_m_per_revolution",
    )
    step_dt = _require_positive_finite(step_dt_s, name="step_dt_s")

    command_valid = torch.isfinite(commanded_forward_m_s) & (
        commanded_forward_m_s > 0.0
    )
    safe_command = torch.where(
        command_valid,
        commanded_forward_m_s,
        torch.ones_like(commanded_forward_m_s),
    )
    requested_duration_s = stride / safe_command
    requested_sample_span = requested_duration_s / step_dt
    raw_required_steps = torch.ceil(requested_sample_span).to(torch.long)
    request_valid = (
        command_valid
        & (raw_required_steps >= 1)
        & (raw_required_steps <= window_steps)
    )
    required_steps = raw_required_steps.clamp(min=1, max=window_steps)

    ages = torch.arange(
        window_steps,
        device=signed_distance_window_m.device,
        dtype=torch.long,
    )
    newest_first_indices = torch.remainder(
        next_write_index - 1 - ages,
        window_steps,
    )
    newest_first_distance = signed_distance_window_m[newest_first_indices]
    newest_first_valid = valid_window[newest_first_indices]
    sample_weights = torch.clamp(
        requested_sample_span.unsqueeze(0)
        - ages.to(signed_distance_window_m.dtype).unsqueeze(1),
        min=0.0,
        max=1.0,
    )
    requested = ages.unsqueeze(1) < required_steps.unsqueeze(0)
    included = newest_first_valid & requested
    sample_count = included.sum(dim=0)
    ready = request_valid & (sample_count == required_steps)
    distance_sum = torch.sum(
        torch.where(
            included,
            newest_first_distance * sample_weights,
            torch.zeros_like(newest_first_distance),
        ),
        dim=0,
    )
    duration_s = torch.sum(
        torch.where(
            included,
            sample_weights,
            torch.zeros_like(sample_weights),
        ),
        dim=0,
    ) * step_dt
    mean_speed = torch.where(
        ready,
        distance_sum / torch.clamp(duration_s, min=step_dt),
        torch.zeros_like(distance_sum),
    )
    finite_result = torch.isfinite(mean_speed) & torch.isfinite(distance_sum)
    ready &= finite_result
    mean_speed = torch.where(ready, mean_speed, torch.zeros_like(mean_speed))
    return {
        "mean_speed_m_s": mean_speed,
        "signed_distance_m": torch.where(
            ready, distance_sum, torch.zeros_like(distance_sum)
        ),
        "duration_s": torch.where(ready, duration_s, torch.zeros_like(duration_s)),
        "required_steps": required_steps,
        "sample_count": sample_count,
        "request_valid": request_valid,
        "ready": ready,
    }


def post_transition_cycle_readiness(
    base_ready: torch.Tensor,
    transition_progress: torch.Tensor,
    previous_post_transition_samples: torch.Tensor,
    required_cycle_steps: torch.Tensor,
) -> dict[str, torch.Tensor]:
    """Keep cycle evidence pure by flushing one full cycle after transition."""

    for name, value in (
        ("base_ready", base_ready),
        ("transition_progress", transition_progress),
        ("previous_post_transition_samples", previous_post_transition_samples),
        ("required_cycle_steps", required_cycle_steps),
    ):
        if not isinstance(value, torch.Tensor) or value.ndim != 1:
            raise ValueError(f"{name} must be a vector tensor")
    if not (
        base_ready.shape
        == transition_progress.shape
        == previous_post_transition_samples.shape
        == required_cycle_steps.shape
    ):
        raise ValueError("post-transition readiness tensors must share one shape")
    if base_ready.dtype != torch.bool:
        raise ValueError("base_ready must be boolean")
    if not torch.is_floating_point(transition_progress):
        raise ValueError("transition_progress must be floating point")
    if (
        previous_post_transition_samples.dtype != torch.long
        or required_cycle_steps.dtype != torch.long
    ):
        raise ValueError("post-transition sample counts must use torch.long")
    if not (
        base_ready.device
        == transition_progress.device
        == previous_post_transition_samples.device
        == required_cycle_steps.device
    ):
        raise ValueError("post-transition readiness tensors must share one device")
    finite_progress = torch.isfinite(transition_progress)
    transition_complete = finite_progress & (
        transition_progress >= 1.0 - 1.0e-6
    )
    next_samples = torch.where(
        transition_complete,
        previous_post_transition_samples + 1,
        torch.zeros_like(previous_post_transition_samples),
    )
    valid_requirement = required_cycle_steps >= 1
    ready = (
        base_ready
        & transition_complete
        & valid_requirement
        & (next_samples >= required_cycle_steps)
    )
    return {
        "ready": ready,
        "post_transition_sample_count": next_samples,
        "transition_complete": transition_complete,
        "requirement_valid": valid_requirement,
    }


def spring_energy_accounting_step(
    position_rad: torch.Tensor,
    velocity_rad_s: torch.Tensor,
    rest_position_rad: torch.Tensor,
    stiffness_nm_per_rad: torch.Tensor,
    damping_nm_s_per_rad: torch.Tensor,
    *,
    dt_s: float,
) -> dict[str, torch.Tensor]:
    """Separate conservative spring work from non-recoverable viscous loss."""

    values = (
        ("position_rad", position_rad),
        ("velocity_rad_s", velocity_rad_s),
        ("rest_position_rad", rest_position_rad),
        ("stiffness_nm_per_rad", stiffness_nm_per_rad),
        ("damping_nm_s_per_rad", damping_nm_s_per_rad),
    )
    for name, value in values:
        _require_leg_matrix(value, name=name)
    if any(value.shape != position_rad.shape for _, value in values[1:]):
        raise ValueError("spring accounting matrices must have identical shapes")
    if any(value.device != position_rad.device for _, value in values[1:]):
        raise ValueError("spring accounting matrices must use the same device")
    if any(value.dtype != position_rad.dtype for _, value in values[1:]):
        raise ValueError("spring accounting matrices must use the same dtype")
    dt = _require_positive_finite(dt_s, name="dt_s")

    deflection = position_rad - rest_position_rad
    elastic_torque = -stiffness_nm_per_rad * deflection
    elastic_power = elastic_torque * velocity_rad_s
    return {
        "elastic_store_j": torch.relu(-elastic_power) * dt,
        "elastic_release_j": torch.relu(elastic_power) * dt,
        "viscous_damping_loss_j": torch.clamp(
            damping_nm_s_per_rad * torch.square(velocity_rad_s) * dt,
            min=0.0,
        ),
    }


def time_warped_alternating_tripod_seed(
    clock_s: torch.Tensor,
    *,
    cycle_period_s: float = SPRING_RUN_V2_SEED_CYCLE_PERIOD_S,
    stance_duration_s: float | torch.Tensor = SPRING_RUN_V2_SEED_STANCE_DURATION_S,
    stance_sweep_rad: float = SPRING_RUN_V2_SEED_STANCE_SWEEP_RAD,
) -> tuple[torch.Tensor, torch.Tensor]:
    """Return effective desired leg phase and velocity for a running seed.

    The stance arc and the remainder of the revolution are traversed in their
    separately configured durations.  Tripod B follows the identical warped
    trajectory half a cycle after tripod A.  Returned phases are wrapped to
    ``[0, 2*pi)`` and have shape ``(N, 6)``; velocities use rad/s in the same
    effective-forward convention.  This is a teacher initialization target,
    not a permanent action bias or a final gait reward.
    """

    _require_float_vector(clock_s, name="clock_s")
    if not torch.isfinite(clock_s).all():
        raise ValueError("clock_s must be finite")
    period = _require_positive_finite(cycle_period_s, name="cycle_period_s")
    if isinstance(stance_duration_s, torch.Tensor):
        _require_float_vector(stance_duration_s, name="stance_duration_s")
        if (
            stance_duration_s.shape != clock_s.shape
            or stance_duration_s.device != clock_s.device
            or stance_duration_s.dtype != clock_s.dtype
        ):
            raise ValueError(
                "tensor stance_duration_s must match clock_s shape, device, and dtype"
            )
        if not torch.isfinite(stance_duration_s).all() or torch.any(
            stance_duration_s <= 0.0
        ):
            raise ValueError("stance_duration_s must be positive and finite")
        stance_duration: float | torch.Tensor = stance_duration_s
    else:
        stance_duration = _require_positive_finite(
            stance_duration_s, name="stance_duration_s"
        )
    sweep = _require_positive_finite(stance_sweep_rad, name="stance_sweep_rad")
    if isinstance(stance_duration, torch.Tensor):
        if torch.any(stance_duration >= period):
            raise ValueError("stance_duration_s must be shorter than cycle_period_s")
    elif stance_duration >= period:
        raise ValueError("stance_duration_s must be shorter than cycle_period_s")
    if sweep >= 2.0 * math.pi:
        raise ValueError("stance_sweep_rad must be smaller than one revolution")

    swing_duration = period - stance_duration
    swing_sweep = 2.0 * math.pi - sweep

    def _warped(local_clock_s: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
        local = torch.remainder(local_clock_s, period)
        in_stance = local < stance_duration
        stance_phase = local * (sweep / stance_duration)
        swing_phase = sweep + (local - stance_duration) * (
            swing_sweep / swing_duration
        )
        phase = torch.where(in_stance, stance_phase, swing_phase)
        stance_velocity = torch.ones_like(local) * (sweep / stance_duration)
        swing_velocity = torch.ones_like(local) * (swing_sweep / swing_duration)
        return phase, torch.where(in_stance, stance_velocity, swing_velocity)

    phase_a, velocity_a = _warped(clock_s)
    phase_b, velocity_b = _warped(clock_s + 0.5 * period)
    desired_phase = torch.empty(
        clock_s.shape[0], NUM_LEGS, dtype=clock_s.dtype, device=clock_s.device
    )
    desired_velocity = torch.empty_like(desired_phase)
    desired_phase[:, CLASSIC_TRIPOD_A] = phase_a.unsqueeze(1)
    desired_phase[:, CLASSIC_TRIPOD_B] = phase_b.unsqueeze(1)
    desired_velocity[:, CLASSIC_TRIPOD_A] = velocity_a.unsqueeze(1)
    desired_velocity[:, CLASSIC_TRIPOD_B] = velocity_b.unsqueeze(1)
    return desired_phase, desired_velocity


def temporal_alternating_tripod_metrics(
    tripod_a_dominant_samples: torch.Tensor,
    tripod_b_dominant_samples: torch.Tensor,
    a_to_b_switch_count: torch.Tensor,
    b_to_a_switch_count: torch.Tensor,
    dwell_score_sum: torch.Tensor,
    current_transition_age_s: torch.Tensor,
    eligible_sample_count: torch.Tensor,
    eligible_elapsed_s: torch.Tensor,
    *,
    cycle_period_s: float | torch.Tensor,
    maximum_transition_age_half_periods: float = 1.5,
) -> dict[str, torch.Tensor]:
    """Score balanced A/B occupancy and the expected temporal switch cadence.

    Instantaneous ``abs(contact_A - contact_B)`` cannot distinguish a real
    alternating gait from holding the same tripod on the ground forever.  This
    metric is called only with coherent, strongly dominant contact samples after
    the startup grace.  It requires dominance coverage, balanced A/B occupancy,
    both switch directions, a two-per-cycle cadence, and regular half-cycle
    dwell times.  The current transition must also be fresh, so a controller
    cannot alternate early and then coast on one held tripod while cumulative
    episode statistics remain acceptable.  Ties, one-foot flicker, clustered
    transitions, and a tripod held forever therefore fail closed.
    """

    values = (
        ("tripod_a_dominant_samples", tripod_a_dominant_samples),
        ("tripod_b_dominant_samples", tripod_b_dominant_samples),
        ("a_to_b_switch_count", a_to_b_switch_count),
        ("b_to_a_switch_count", b_to_a_switch_count),
        ("dwell_score_sum", dwell_score_sum),
        ("current_transition_age_s", current_transition_age_s),
        ("eligible_sample_count", eligible_sample_count),
        ("eligible_elapsed_s", eligible_elapsed_s),
    )
    for name, value in values:
        _require_float_vector(value, name=name)
    reference = tripod_a_dominant_samples
    if any(value.shape != reference.shape for _, value in values[1:]):
        raise ValueError("temporal tripod evidence vectors must have identical shapes")
    if any(value.device != reference.device for _, value in values[1:]):
        raise ValueError("temporal tripod evidence vectors must use the same device")
    if any(value.dtype != reference.dtype for _, value in values[1:]):
        raise ValueError("temporal tripod evidence vectors must use the same dtype")
    if isinstance(cycle_period_s, torch.Tensor):
        _require_float_vector(cycle_period_s, name="cycle_period_s")
        if (
            cycle_period_s.shape != reference.shape
            or cycle_period_s.device != reference.device
            or cycle_period_s.dtype != reference.dtype
        ):
            raise ValueError(
                "tensor cycle_period_s must match evidence shape, device, and dtype"
            )
        if not torch.isfinite(cycle_period_s).all() or torch.any(
            cycle_period_s <= 0.0
        ):
            raise ValueError("cycle_period_s must be positive and finite")
        period: float | torch.Tensor = cycle_period_s
    else:
        period = _require_positive_finite(cycle_period_s, name="cycle_period_s")
    maximum_transition_age_half_periods = _require_positive_finite(
        maximum_transition_age_half_periods,
        name="maximum_transition_age_half_periods",
    )

    valid = torch.ones_like(reference, dtype=torch.bool)
    for _, value in values:
        valid &= torch.isfinite(value) & (value >= 0.0)
    dominant_samples = tripod_a_dominant_samples + tripod_b_dominant_samples
    switch_count = a_to_b_switch_count + b_to_a_switch_count
    valid &= (
        (dominant_samples > 0.0)
        & (eligible_sample_count > 0.0)
        & (eligible_elapsed_s > 0.0)
        & (dominant_samples <= eligible_sample_count)
        & (dwell_score_sum <= switch_count + 1.0e-6)
    )
    safe_dominant = torch.where(
        valid, dominant_samples, torch.ones_like(dominant_samples)
    )
    safe_eligible_samples = torch.where(
        valid, eligible_sample_count, torch.ones_like(eligible_sample_count)
    )
    occupancy_balance = 1.0 - torch.abs(
        tripod_a_dominant_samples - tripod_b_dominant_samples
    ) / safe_dominant
    dominance_coverage = dominant_samples / safe_eligible_samples

    expected_switches = 2.0 * eligible_elapsed_s / period
    valid &= expected_switches > 0.0
    safe_expected = torch.where(
        valid, expected_switches, torch.ones_like(expected_switches)
    )
    switch_ratio = switch_count / safe_expected
    positive_ratio = valid & (switch_ratio > 0.0)
    safe_ratio = torch.where(
        positive_ratio, switch_ratio, torch.ones_like(switch_ratio)
    )
    cadence_score = torch.minimum(safe_ratio, torch.reciprocal(safe_ratio))
    safe_switch_count = torch.where(
        positive_ratio, switch_count, torch.ones_like(switch_count)
    )
    direction_balance = 1.0 - torch.abs(
        a_to_b_switch_count - b_to_a_switch_count
    ) / safe_switch_count
    dwell_regularity = dwell_score_sum / safe_switch_count
    maximum_transition_age_s = (
        0.5 * period * maximum_transition_age_half_periods
    )
    transition_freshness = (
        current_transition_age_s <= maximum_transition_age_s
    ).to(reference.dtype)

    zero = torch.zeros_like(reference)
    occupancy_balance = torch.where(valid, occupancy_balance, zero).clamp(0.0, 1.0)
    dominance_coverage = torch.where(valid, dominance_coverage, zero).clamp(0.0, 1.0)
    cadence_score = torch.where(positive_ratio, cadence_score, zero).clamp(0.0, 1.0)
    direction_balance = torch.where(
        positive_ratio, direction_balance, zero
    ).clamp(0.0, 1.0)
    dwell_regularity = torch.where(
        positive_ratio, dwell_regularity, zero
    ).clamp(0.0, 1.0)
    transition_freshness = torch.where(
        positive_ratio, transition_freshness, zero
    ).clamp(0.0, 1.0)
    score = torch.amin(
        torch.stack(
            (
                occupancy_balance,
                dominance_coverage,
                cadence_score,
                direction_balance,
                dwell_regularity,
                transition_freshness,
            ),
            dim=1,
        ),
        dim=1,
    )
    return {
        "score": score,
        "occupancy_balance": occupancy_balance,
        "dominance_coverage": dominance_coverage,
        "cadence_score": cadence_score,
        "direction_balance": direction_balance,
        "dwell_regularity": dwell_regularity,
        "transition_freshness": transition_freshness,
        "switch_count": torch.where(valid, switch_count, zero),
        "expected_switch_count": torch.where(valid, expected_switches, zero),
    }


def viability_shaped_speed_reward(
    tracking_score: torch.Tensor,
    viability_score: torch.Tensor,
    *,
    reward_scale: float,
    step_dt_s: float,
    viability_floor: float,
) -> torch.Tensor:
    """Shape speed reward continuously by six-leg locomotion viability.

    Formal energy accounting and rollout acceptance keep their strict boolean
    viability gates.  This training-only reward deliberately stays continuous
    so a policy that drifts just below one gate still receives a recovery
    gradient toward the known-valid analytical gait.
    """

    _require_float_vector(tracking_score, name="tracking_score")
    _require_float_vector(viability_score, name="viability_score")
    if viability_score.shape != tracking_score.shape:
        raise ValueError("viability_score must have the tracking shape")
    if viability_score.dtype != tracking_score.dtype:
        raise ValueError("viability_score must use the tracking dtype")
    if viability_score.device != tracking_score.device:
        raise ValueError("viability_score must use the tracking device")
    scale = _require_positive_finite(reward_scale, name="reward_scale")
    step_dt = _require_positive_finite(step_dt_s, name="step_dt_s")
    floor = float(viability_floor)
    if not math.isfinite(floor) or not 0.0 <= floor < 1.0:
        raise ValueError("viability_floor must be finite and in [0, 1)")
    valid = (
        torch.isfinite(tracking_score)
        & torch.isfinite(viability_score)
        & (tracking_score >= 0.0)
        & (tracking_score <= 1.0)
        & (viability_score >= 0.0)
        & (viability_score <= 1.0)
    )
    return torch.where(
        valid,
        tracking_score
        * (floor + (1.0 - floor) * viability_score)
        * scale
        * step_dt,
        torch.zeros_like(tracking_score),
    )


def _normalized_shares(participation: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
    """Normalize non-negative rows without overflowing their row sum."""

    row_valid = torch.isfinite(participation).all(dim=1) & torch.all(
        participation >= 0.0, dim=1
    )
    safe = torch.where(row_valid.unsqueeze(1), participation, torch.zeros_like(participation))
    row_maximum = torch.amax(safe, dim=1, keepdim=True)
    scaled = torch.where(
        row_maximum > 0.0,
        safe / torch.clamp(row_maximum, min=torch.finfo(safe.dtype).tiny),
        torch.zeros_like(safe),
    )
    scaled_sum = torch.sum(scaled, dim=1, keepdim=True)
    shares = torch.where(
        scaled_sum > 0.0,
        scaled / torch.clamp(scaled_sum, min=torch.finfo(safe.dtype).tiny),
        torch.zeros_like(scaled),
    )
    return shares, row_valid & (row_maximum.squeeze(1) > 0.0)


def normalized_effective_participation(participation: torch.Tensor) -> torch.Tensor:
    """Return ``1 / (6 * sum(p_i**2))`` for normalized per-leg shares.

    Equal participation is 1, three equal active legs are 1/2, and one active
    leg is 1/6.  Zero, negative, or non-finite rows fail closed to zero.
    """

    _require_leg_matrix(participation, name="participation")
    shares, valid = _normalized_shares(participation)
    denominator = NUM_LEGS * torch.sum(torch.square(shares), dim=1)
    score = torch.where(
        valid,
        torch.reciprocal(torch.clamp(denominator, min=1.0)),
        torch.zeros_like(denominator),
    )
    return torch.clamp(score, min=0.0, max=1.0)


def locomotion_viability(
    angular_travel_rad: torch.Tensor,
    normal_impulse_n_s: torch.Tensor,
    motor_energy_j: torch.Tensor,
    *,
    minimum_angular_travel_rad: float,
    minimum_normal_impulse_n_s: float,
    minimum_motor_energy_j: float,
    minimum_effective_participation: float = 0.75,
) -> dict[str, torch.Tensor]:
    """Fuse per-leg motion, loading, and actuation into a viability gate.

    A leg is active only when all three physical channels clear their floors in
    the same measurement window.  All six legs must be active, and neither an
    individual channel nor their geometric fusion may be concentrated into too
    few legs.  The floors are deliberately caller-owned because they must be
    calibrated to the rollout window and reference-physics evidence.
    """

    for name, value in (
        ("angular_travel_rad", angular_travel_rad),
        ("normal_impulse_n_s", normal_impulse_n_s),
        ("motor_energy_j", motor_energy_j),
    ):
        _require_leg_matrix(value, name=name)
    if not (
        angular_travel_rad.shape == normal_impulse_n_s.shape == motor_energy_j.shape
    ):
        raise ValueError("locomotion evidence matrices must have identical shapes")
    if not (
        angular_travel_rad.device
        == normal_impulse_n_s.device
        == motor_energy_j.device
    ):
        raise ValueError("locomotion evidence matrices must use the same device")
    if not (
        angular_travel_rad.dtype
        == normal_impulse_n_s.dtype
        == motor_energy_j.dtype
    ):
        raise ValueError("locomotion evidence matrices must use the same dtype")

    travel_floor = _require_positive_finite(
        minimum_angular_travel_rad, name="minimum_angular_travel_rad"
    )
    impulse_floor = _require_positive_finite(
        minimum_normal_impulse_n_s, name="minimum_normal_impulse_n_s"
    )
    energy_floor = _require_positive_finite(
        minimum_motor_energy_j, name="minimum_motor_energy_j"
    )
    balance_floor = float(minimum_effective_participation)
    if not math.isfinite(balance_floor) or not 0.0 < balance_floor <= 1.0:
        raise ValueError("minimum_effective_participation must be in (0, 1]")

    row_valid = (
        torch.isfinite(angular_travel_rad).all(dim=1)
        & torch.isfinite(normal_impulse_n_s).all(dim=1)
        & torch.isfinite(motor_energy_j).all(dim=1)
        & torch.all(angular_travel_rad >= 0.0, dim=1)
        & torch.all(normal_impulse_n_s >= 0.0, dim=1)
        & torch.all(motor_energy_j >= 0.0, dim=1)
    )
    active_leg_mask = (
        (angular_travel_rad >= travel_floor)
        & (normal_impulse_n_s >= impulse_floor)
        & (motor_energy_j >= energy_floor)
        & row_valid.unsqueeze(1)
    )
    active_leg_count = active_leg_mask.sum(dim=1)

    travel_shares, _ = _normalized_shares(angular_travel_rad)
    impulse_shares, _ = _normalized_shares(normal_impulse_n_s)
    energy_shares, _ = _normalized_shares(motor_energy_j)
    fused_participation = torch.pow(
        travel_shares * impulse_shares * energy_shares,
        1.0 / 3.0,
    )
    channel_scores = torch.stack(
        (
            normalized_effective_participation(angular_travel_rad),
            normalized_effective_participation(normal_impulse_n_s),
            normalized_effective_participation(motor_energy_j),
            normalized_effective_participation(fused_participation),
        ),
        dim=1,
    )
    effective_participation = torch.amin(channel_scores, dim=1)
    effective_participation = torch.where(
        row_valid, effective_participation, torch.zeros_like(effective_participation)
    )
    viable = (
        row_valid
        & (active_leg_count == NUM_LEGS)
        & (effective_participation >= balance_floor)
    )
    return {
        "viable": viable,
        "row_valid": row_valid,
        "active_leg_mask": active_leg_mask,
        "active_leg_count": active_leg_count,
        "fused_participation": fused_participation,
        "normalized_effective_participation": effective_participation,
    }


def speed_gated_specific_resistance(
    energy_sum_j: torch.Tensor,
    progress_sum_m: torch.Tensor,
    speed_tracking_score: torch.Tensor,
    locomotion_is_viable: torch.Tensor,
    mass_kg: torch.Tensor,
    *,
    minimum_speed_tracking_score: float,
    distance_epsilon_m: float,
    maximum_specific_resistance: float,
    gravity_m_s2: float = STANDARD_GRAVITY_M_S2,
) -> torch.Tensor:
    """Return speed/viability-gated ``energy / (mass * gravity * distance)``.

    The result is the configured maximum whenever progress is insufficient,
    speed tracking misses its gate, locomotion is not viable, or any evidence
    row is invalid.  Thus a low-energy one-leg trace cannot appear efficient.
    """

    for name, value in (
        ("energy_sum_j", energy_sum_j),
        ("progress_sum_m", progress_sum_m),
        ("speed_tracking_score", speed_tracking_score),
        ("mass_kg", mass_kg),
    ):
        _require_float_vector(value, name=name)
    expected_shape = energy_sum_j.shape
    if not (
        progress_sum_m.shape
        == speed_tracking_score.shape
        == mass_kg.shape
        == expected_shape
    ):
        raise ValueError("specific-resistance evidence vectors must have identical shapes")
    if not (
        progress_sum_m.device
        == speed_tracking_score.device
        == mass_kg.device
        == energy_sum_j.device
    ):
        raise ValueError("specific-resistance evidence vectors must use the same device")
    if not (
        progress_sum_m.dtype
        == speed_tracking_score.dtype
        == mass_kg.dtype
        == energy_sum_j.dtype
    ):
        raise ValueError("specific-resistance evidence vectors must use the same dtype")
    if not isinstance(locomotion_is_viable, torch.Tensor):
        raise TypeError("locomotion_is_viable must be a torch.Tensor")
    if locomotion_is_viable.shape != expected_shape or locomotion_is_viable.dtype != torch.bool:
        raise ValueError("locomotion_is_viable must be a boolean tensor with shape (N,)")
    if locomotion_is_viable.device != energy_sum_j.device:
        raise ValueError("locomotion_is_viable must use the evidence device")

    tracking_floor = float(minimum_speed_tracking_score)
    if not math.isfinite(tracking_floor) or not 0.0 <= tracking_floor <= 1.0:
        raise ValueError("minimum_speed_tracking_score must be in [0, 1]")
    distance_epsilon = _require_positive_finite(
        distance_epsilon_m, name="distance_epsilon_m"
    )
    maximum = _require_positive_finite(
        maximum_specific_resistance, name="maximum_specific_resistance"
    )
    gravity = _require_positive_finite(gravity_m_s2, name="gravity_m_s2")

    valid = (
        torch.isfinite(energy_sum_j)
        & torch.isfinite(progress_sum_m)
        & torch.isfinite(speed_tracking_score)
        & torch.isfinite(mass_kg)
        & (energy_sum_j >= 0.0)
        & (progress_sum_m > distance_epsilon)
        & (speed_tracking_score >= 0.0)
        & (speed_tracking_score <= 1.0)
        & (speed_tracking_score >= tracking_floor)
        & (mass_kg > 0.0)
        & locomotion_is_viable
    )
    safe_energy = torch.where(valid, energy_sum_j, torch.zeros_like(energy_sum_j))
    safe_progress = torch.where(valid, progress_sum_m, torch.ones_like(progress_sum_m))
    safe_mass = torch.where(valid, mass_kg, torch.ones_like(mass_kg))
    value = safe_energy / (safe_mass * gravity * safe_progress)
    valid &= torch.isfinite(value)
    value = torch.where(valid, value, torch.full_like(value, maximum))
    return torch.clamp(value, min=0.0, max=maximum)


def specific_resistance_potential_step(
    previous_specific_resistance: torch.Tensor,
    current_specific_resistance: torch.Tensor,
    first_step: torch.Tensor,
    *,
    maximum_specific_resistance: float,
) -> torch.Tensor:
    """Return a fail-closed potential whose episode sum is the negative final cost."""

    _require_float_vector(
        previous_specific_resistance, name="previous_specific_resistance"
    )
    _require_float_vector(current_specific_resistance, name="current_specific_resistance")
    if previous_specific_resistance.shape != current_specific_resistance.shape:
        raise ValueError("previous and current specific resistance must have identical shapes")
    if previous_specific_resistance.device != current_specific_resistance.device:
        raise ValueError("previous and current specific resistance must use the same device")
    if previous_specific_resistance.dtype != current_specific_resistance.dtype:
        raise ValueError("previous and current specific resistance must use the same dtype")
    if not isinstance(first_step, torch.Tensor):
        raise TypeError("first_step must be a torch.Tensor")
    if first_step.shape != current_specific_resistance.shape or first_step.dtype != torch.bool:
        raise ValueError("first_step must be a boolean tensor with shape (N,)")
    if first_step.device != current_specific_resistance.device:
        raise ValueError("first_step must use the specific-resistance device")
    maximum = _require_positive_finite(
        maximum_specific_resistance, name="maximum_specific_resistance"
    )

    valid = (
        torch.isfinite(previous_specific_resistance)
        & torch.isfinite(current_specific_resistance)
        & (previous_specific_resistance >= 0.0)
        & (previous_specific_resistance <= maximum)
        & (current_specific_resistance >= 0.0)
        & (current_specific_resistance <= maximum)
    )
    safe_previous = torch.where(
        valid,
        previous_specific_resistance,
        torch.full_like(previous_specific_resistance, maximum),
    )
    safe_current = torch.where(
        valid,
        current_specific_resistance,
        torch.full_like(current_specific_resistance, maximum),
    )
    shaped = safe_previous - safe_current
    shaped -= first_step.to(dtype=shaped.dtype) * maximum
    return torch.where(valid, shaped, torch.full_like(shaped, -maximum))
