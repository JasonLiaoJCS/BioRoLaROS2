---
id: v13-student-onnx-handoff
title: V13 student ONNX handoff to Orin
lang: en
audience: operator
type: reference
status: active
owner: deployment
last_reviewed: 2026-09-14
---

<a id="scope"></a>
## What this package provides

`student_D4_2531.onnx` is the final student from `energy_contact_12h_20260913_r01`: 2531 student updates, approximately three hours of distillation. It includes the frozen observation normalizer, deterministic actor, action clipping, and the original two-tripod velocity decoder. It does not contain a state estimator, gait-clock adapter, motor transport, or safety controller.

This is an integration handoff, not a hardware-qualified policy. The final student crossed the 8 cm root-height threshold in all 16 reused simulation scenarios, although no body-ground contact was detected during their 20-second evaluations. No hardware test has been performed. The manifest retains `hardware_ready: false` and the original research/nonpromotable status. The existing 56/280-input, 12-action controller and the sensor V2 60×36-input, 12-action controller are incompatible with this graph.

<a id="quick-start"></a>
## First action on Orin

Extract the complete bundle. Use a Python environment with NumPy and a compatible ONNX Runtime CPU build, then run:

```bash
python preview.py --bundle . --self-test
```

This checks the model hash, exact tensor interface, numerical parity vectors, and causal history without publishing motor commands. Use named outputs. Do not bypass a controller dimension/readiness rejection. The Orin agent should first identify the actual controller, sensor topics, encoder calibration, and motor bridge; then implement a dedicated V13 adapter.

<a id="tensor-interface"></a>
## Tensor interface and timing

| Item | Contract |
| --- | --- |
| Policy loop | 60 Hz; one inference per 16.667 ms |
| Input | `observation`, float32 `[1,450]` |
| Input packing | current 50 values, followed by the previous eight 50-value frames, newest first |
| Output 1 | `actions`, float32 `[1,6]`, clipped to `[-1,1]`; store for the next observation |
| Output 2 | `drive_velocity_rad_s`, float32 `[1,6]`, signed drive-joint speed targets; decoder already included |
| Normalization | Embedded `(x - mean)/(std + 0.01)`; do not normalize again |
| Numeric format | FP32, ONNX opset 17; CPU parity must be repeated on Orin before changing precision/provider |
| Trained command | `[0.50,0,0]` m/s, m/s, rad/s; other commands have not been validated |

Use previous **clipped network actions**, not motor speeds, in each frame. Initialize previous actions and all eight previous frames to zero on a deliberate reset. Infer using current plus prior frames, then shift history and save the new actions exactly once. Do not duplicate the current frame in history or advance it twice when logging.

<a id="frame-layout"></a>
## Current-frame layout: zero-based, end-exclusive slices

All six-joint arrays use the same order: **RM, RF, RR, LR, LM, LF** (right middle/front/rear, left rear/middle/front).

| Slice | Values | Unit / scaling |
| --- | --- | --- |
| `0:3` | estimated base linear velocity, native body frame | m/s, clip each to `[-10,10]` |
| `3:6` | base angular velocity, native body frame | rad/s, clip each to `[-10,10]` |
| `6:9` | world gravity direction expressed in native body frame | unit vector; upright approximately `[0,-1,0]` |
| `9:15` | sine of six drive-joint positions | calibrated simulator-coordinate radians |
| `15:21` | cosine of the same positions | same angles |
| `21:27` | six drive-joint velocities | rad/s divided by **23.4** |
| `27:33` | six ABAD angles relative to rest | radians divided by **π/6**; rest is zero here |
| `33:39` | six ABAD velocities | rad/s, no extra scale |
| `39:42` | requested command | `[0.50,0,0]` |
| `42:44` | sine/cosine of the feedback-corrected gait clock | see clock requirements below |
| `44:50` | previous clipped six network actions | `[-1,1]`, before tripod averaging |

Reject missing or nonfinite hardware readings; do not silently substitute zero. Clip the assembled finite frame to `[-100,100]`. The package's `pack_frame` and `StudentPreview` demonstrate this packing and history. They expect already calibrated sensor values and an externally verified clock pair.

For a correctly calibrated conventional FLU body frame (forward, left, up), the simulator's native frame is `[x,y,z]_native = [x,z,-y]_FLU`. Apply this to linear velocity, angular velocity, and projected gravity, after checking the real IMU mounting. The asset's initial quaternion is approximately `[0.7071068,0.7071068,0,0]` in **w,x,y,z** order. Never treat raw IMU acceleration as velocity or as a unit gravity vector. No linear-velocity estimator is included in the model.

<a id="motor-interface"></a>
## Motor order and output meaning

| Index | Leg | Drive joint | ABAD joint | Simulator forward sign |
| --- | --- | --- | --- | --- |
| 0 | RM | Revolute_15 | Revolute_14 | −1 |
| 1 | RF | Revolute_7 | Revolute_6 | −1 |
| 2 | RR | Revolute_12 | Revolute_11 | −1 |
| 3 | LR | Revolute_18 | Revolute_17 | +1 |
| 4 | LM | Revolute_23 | Revolute_22 | +1 |
| 5 | LF | Revolute_24 | Revolute_21 | +1 |

Let `a` be clipped network actions, `A = mean(a[1,2,4])`, `B = mean(a[0,3,5])`, and `s = [-1,-1,-1,+1,+1,+1]`. The graph returns:

```text
drive_velocity_rad_s = s * 11.25 * (1 + [B,A,A,B,A,B])
```

The output already includes the simulator direction signs; do not apply them twice. Map simulator joint coordinates to the actual motor IDs, encoder zeros, gearing, and hardware signs separately. The six outputs contain only **two independent tripod speeds**, not six independent corrections. ABAD is held at its calibrated zero/rest pose outside the graph. These are joint speed targets, not current, torque, PWM, or raw rotor RPM; if the drive expects RPM, first account for gearing and then use `rpm = rad/s × 60/(2π)`.

**A zero network action requests 11.25 rad/s forward magnitude; it is not a stop command.** Stop/E-stop must override the motor command independently. The trained 22.5 rad/s joint limit is not proof that the physical motors can safely use that limit. Actual current/torque limits belong to the calibrated low-level controller.

<a id="clock-and-sensors"></a>
## Clock and sensor requirements for the Orin agent

The `42:44` pair is **not** a free-running `sin/cos(2πt/0.45)`. Even with teacher-reference blending removed, this student still observes the original feedback-corrected clock. Port and validate the following source logic from `source_reference/redrhex_spring_run_v2_env.py` and `spring_run_v2_objective.py`:

1. `_initial_gait_clock_s`, the clock/reference initialization in `_reset_idx`, and the startup transition state. The nominal period is 0.45 s, initial duty factor 0.59, nominal initial clock 0.02025 s before scenario/reset offsets, and the reference asset phase offset is −π/4.
2. `_touchdown_phase_sync`: a rising two-of-three contact event in either tripod can nudge phase; gain 0.15, acceptance window 0.45 rad. Simulator foot contact uses ground-normal force above 2 N. A motor-current or kinematic contact estimate needs its own validation; it is not automatically equivalent.
3. `_pre_physics_step`: clock progression uses startup warmup, main-joint phase-lag governor (soft 0.35 rad, stop 0.9 rad), command-conditioned scale, and the time-warped tripod reference. Preserve update ordering and governor-gated transition progress. The target stance duration is 0.1701 s, transition length 120 control steps, warmup floor 0.05, sweep 0.8901179185 rad, touchdown angle −0.4450589593 rad, and effective stride 0.1285 m/revolution.
4. `_get_observations`: provide the clock from that state, alongside the matching previous action/history. Do not substitute a constant clock, infer phase directly from one motor angle, or invent contact data without a separately tested policy change.

The policy directly needs base linear velocity, IMU angular velocity/gravity, six drive encoders/velocities, and six ABAD encoders/velocities. Separate spring deformation and foot-angle measurements are **not direct entries** in these 50 values. Contact estimation is nevertheless needed by the external clock. A mechanically fixed ABAD may use calibrated fixed angles and zero speed only after confirming the real mechanism and its deflection.

If Orin lacks a faithful speed estimate or clock/contact inputs, the next work is an estimator/adapter or a newly distilled policy with a genuinely available sensor interface. A valid ONNX cannot fill those missing signals. This run had observation noise and domain randomization disabled; hardware robustness has not been established.

<a id="validation-and-handoff"></a>
## Evidence and handoff checklist

The export was checked against the original RSL-RL student actor and original velocity decoder. CPU ONNX Runtime passed **323 synthetic/normalizer-distribution inputs**; maximum absolute error was approximately **1.28×10⁻⁵** in clipped actions and **4.82×10⁻⁵ rad/s** in decoded speeds. History/reset/invalid-input checks also passed. Exact recorded policy inputs were not saved in the prior replay, so this is not recorded-trajectory parity or a hardware validation.

The bundle contains `manifest.json`, `onnx_validation.json`, `parity_vectors.npz`, `resolved_config.json`, the source references, and `preview.py`. Read the source binding and model SHA-256 from the manifest. For a repository checkout, the exporter is `tools/sim2real/export_v13_student_handoff.py`; the preview source is `tools/sim2real/v13_student_preview.py`.

Ask the Orin agent to return: tensor self-test results, sensor/topic-to-field mapping with units and timestamps, calibrated motor/encoder mapping, clock equivalence evidence, and the controller readiness result. Start with inference and logging without motor output. Preserve the project's existing staged bring-up: physical E-stop and current limit, one bridge publisher, watchdog/heartbeat, both startup enables false, then lifted single-joint checks after readiness is satisfied. These checks have not been completed by this export.
