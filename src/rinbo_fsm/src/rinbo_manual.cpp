#include "acquisition_clock.hpp"
#include "motion_effort.hpp"
#include "control_velocity.hpp"
#include "wiring_trial.hpp"
#include "r3_sweep.hpp"
#include "rinbo_msgs/msg/controller_debug_stamped.hpp"
#include "robot_config.hpp"
#include "disabled_legs.hpp"
#include "latest_state_qos.hpp"
#include "motor_arbiter_handshake.hpp"
#include "rinbo_power_guard.hpp"
#include "ros_input_guard.hpp"
#include "bridge_input_discovery.hpp"
#include "rinbo_msgs/msg/motor_cmd_stamped.hpp"
#include "rinbo_msgs/msg/motor_state_stamped.hpp"
#include "std_msgs/msg/string.hpp"
#include <algorithm>
#include <csignal>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <memory>
#include <thread>

namespace {
using Clock = std::chrono::steady_clock;
double seconds(Clock::time_point a, Clock::time_point b) {
    return std::chrono::duration<double>(a-b).count();
}
volatile std::sig_atomic_t interrupted = 0;
void signal_handler(int) { interrupted = 1; }
}

class ManualController : public rclcpp::Node {
    friend struct ManualOfflineTestAccess;
public:
    ManualController(rinbo_config::MotionSession& session, const rinbo_manual::Plan& plan,
                     std::optional<rinbo_manual::WiringTrial> trial = {})
        // Independent site control settings; shared Standing power/communication
        // contract and mask. The validated plan can further reduce the PWM cap.
        : Node("rinbo_manual", session.config().node_options("rinbo_manual")),
          session_(session), plan_(plan), trial_(trial), disabled_(rinbo_fsm::DisabledLegs::load(*this)) {
#ifndef RINBO_FSM_OFFLINE_TEST
        rinbo_fsm::wait_for_bridge_inputs(*this, [] { return interrupted != 0; });
#endif
        rinbo_manual::validate_mask(plan_, disabled_.mask());
        cap_ = std::min(plan_.max_pwm, declare_parameter<double>("max_pwm", 80.0));
        effort_ = rinbo_fsm::load_motion_effort(*this);
        velocity_filter_s_ = declare_parameter<double>("velocity_filter_time_constant_s", 0.02);
        if (!std::isfinite(velocity_filter_s_) || velocity_filter_s_ < 0.0)
            throw std::invalid_argument("velocity_filter_time_constant_s must be finite and >= 0");
        state_timeout_ = declare_parameter<double>("safety.motor_state_timeout_s", 0.25);
        required_after_ = declare_parameter<double>("safety.motor_state_required_after_s", 2.0);
        rinbo_fsm::validate_pwm(cap_, "Manual");
        rinbo_fsm::validate_motor_state_watchdog(state_timeout_, required_after_, "Manual");
        start_ros_ = now().seconds();
        previous_ros_ = start_ros_;
        power_ = std::make_unique<rinbo_fsm::RinboPowerGuard>(*this, disabled_.mask());
        motor_input_ = std::make_unique<rinbo_fsm::RosInputGuard>(*this, "/motor/state");
        power_input_ = std::make_unique<rinbo_fsm::RosInputGuard>(*this, "/power/state");
        command_ = create_publisher<rinbo_msgs::msg::MotorCmdStamped>("/motor/command", 10);
        if (sweep()) debug_ = create_publisher<Debug>("/rinbo/controller_debug", 10);
        status_ = create_publisher<std_msgs::msg::String>("/rinbo/manual/status", 1);
        handshake_ = std::make_unique<rinbo_fsm::MotorArbiterHandshake>(*this);
        motor_sub_ = create_subscription<rinbo_msgs::msg::MotorStateStamped>(
            "/motor/state", rinbo_fsm::latest_state_qos(),
            [this](rinbo_msgs::msg::MotorStateStamped::SharedPtr m, const rclcpp::MessageInfo& info) {
                motor_callback(*m, info);
            });
        power_sub_ = create_subscription<rinbo_msgs::msg::PowerStateStamped>(
            "/power/state", rinbo_fsm::latest_state_qos(),
            [this](rinbo_msgs::msg::PowerStateStamped::SharedPtr m, const rclcpp::MessageInfo& info) {
                const auto input = power_input_->accept(m->header, info);
                if (input.pending_startup) return;
                if (input.violation) { stop(*input.violation, true); return; }
                if (trial_ && trial_->servo()) {
                    const std::array<double,8> currents{m->i_0,m->i_1,m->i_2,m->i_3,m->i_4,m->i_5,m->i_6,m->i_7};
                    const auto& channels = rinbo_fsm::kLegCurrentChannels;
                    if (!m->digital || !m->signal || !m->power || !std::isfinite(m->v_7) ||
                        m->v_7 < 18 || m->v_7 > 30 || std::any_of(channels.begin(), channels.end(),
                        [&currents](int channel) {
                            const double a = currents[channel];
                            return !std::isfinite(a) || std::abs(a) > 3;
                        })) {
                        stop("ABAD probe requires relay feedback, 18..30 V and <=3 A", true); return;
                    }
                }
                power_received_ = true;
                power_->update(*m, input.observed_ns / 1e9);
                if (const auto why = power_->violation(input.validated_ns / 1e9, start_ros_)) stop(*why, true);
            });
        estop_sub_ = create_subscription<std_msgs::msg::Bool>("/estop", 10,
            [this](std_msgs::msg::Bool::SharedPtr m) { if (m->data) stop("/estop asserted", true); });
        timer_ = create_wall_timer(std::chrono::milliseconds(10), [this]() { tick(); });
        RCLCPP_INFO(get_logger(), "WAIT: manual plan loaded; PWM cap %.1f; servo mode 0. Waiting for Bridge and fresh feedback.", cap_);
        RCLCPP_INFO(get_logger(), "Control damping: velocity filter %.1fms; PWM slew %.0f/s; raw feedback retained for stop checks.", velocity_filter_s_ * 1000.0, rinbo_fsm::kHardMaxPwmSlewRatePerS);
        RCLCPP_INFO(get_logger(), "Motion effort: kp=%.4f kd=%.4f k_ff=%.4f friction_pwm=%.1f fade_counts_s=%.1f",
                    effort_.kp, effort_.kd, effort_.k_ff, effort_.friction_pwm, effort_.friction_velocity_counts_s);
        last_tick_ = Clock::now();
    }
    bool finished() const { return stopping_ && seconds(Clock::now(), stop_at_) >= 0.3; }
    bool failed() const { return failed_; }
    void stop(const std::string& reason, bool fault) {
        if (!stopping_) {
            stopping_ = true;
            failed_ = fault;
            stop_at_ = Clock::now();
            reason_ = reason;
            // A failed publication must not skip receipt invalidation.
            try { publish_disabled(); }
            catch (const std::exception& e) { RCLCPP_ERROR(get_logger(), "Disable publication failed: %s", e.what()); }
            if (fault) {
                RCLCPP_ERROR(get_logger(), "MANUAL SAFETY STOP: %s", reason.c_str());
                try { session_.invalidate(); }
                catch (const std::exception& e) { RCLCPP_ERROR(get_logger(), "Cannot invalidate receipts: %s", e.what()); }
            } else RCLCPP_INFO(get_logger(), "STOP: %s; disabling all main drives", reason.c_str());
        }
        publish_disabled();
    }
private:
    using Debug = rinbo_msgs::msg::ControllerDebugStamped;
    rclcpp::Publisher<Debug>::SharedPtr debug_;
    rinbo_manual::R3Monitor monitor_;
    bool sweep() const { return trial_ && trial_->kind == rinbo_manual::WiringTrial::R3Sweep; }

    uint32_t publish(rinbo_msgs::msg::MotorCmdStamped cmd, const std::string& frame = "") {
        if (stopping_ || !handshake_->ready_for_output())
            cmd = rinbo_msgs::msg::MotorCmdStamped{};
        rinbo_fsm::enforce_disabled_leg_commands(cmd, disabled_);
        const bool active = cmd.servo_control_mode != 0 || cmd.l1.enable || cmd.l2.enable || cmd.l3.enable ||
                            cmd.r1.enable || cmd.r2.enable || cmd.r3.enable;
        // Graph queries can block. Recheck age at the actual output boundary,
        // rather than extending feedback freshness by time spent validating it.
        const auto at_output = Clock::now();
        if (active && sweep() && (seconds(at_output, last_feedback_) > 0.030 ||
                seconds(at_output, last_tick_) > 0.030 || cmd.servo_control_mode ||
                cmd.l1.enable || cmd.l2.enable || cmd.l3.enable || cmd.r1.enable || cmd.r2.enable ||
                !cmd.r3.enable || cmd.r3.voltage > 80 || !std::isfinite(cmd.r3.voltage))) {
            stop("R3 診斷輸出或時間檢查失敗", true);
            return seq_;
        }
        if (active && (seconds(at_output, last_feedback_) > state_timeout_ ||
                       seconds(at_output, last_tick_) > 0.1 ||
                       !power_->ready_for_output(now().seconds()))) {
            stop("feedback/power/control timing expired before publication", true);
            return seq_;
        }
        const auto stamp = std::max(now().nanoseconds(), last_stamp_ + 1);
        last_stamp_ = stamp;
        cmd.header.stamp.sec = static_cast<int32_t>(stamp / 1000000000LL);
        cmd.header.stamp.nanosec = static_cast<uint32_t>(stamp % 1000000000LL);
        cmd.header.seq = ++seq_;
        cmd.header.frame_id = frame.empty() ? handshake_->command_frame_id() : frame;
        command_->publish(cmd);
        return seq_;
    }
    uint32_t publish_disabled(const std::string& frame = "") {
        return publish(rinbo_msgs::msg::MotorCmdStamped{}, frame);
    }
    void motor_callback(const rinbo_msgs::msg::MotorStateStamped& msg, const rclcpp::MessageInfo& info) {
        const auto received = Clock::now();
        const auto input = motor_input_->accept(msg.header, info);
        if (input.pending_startup) return;
        if (input.violation) { stop(*input.violation, true); return; }
        if (!session_.accept_sensor(msg.header.frame_id)) {
            stop("sensor feedback unavailable or session changed; repeat Calibration and Standing", true);
            return;
        }
        if (!input.fresh_at_validation(state_timeout_)) { stop("motor feedback stale during validation", true); return; }
        const std::array<double, 6> raw{msg.l1.position, msg.l2.position, msg.l3.position,
                                      msg.r1.position, msg.r2.position, msg.r3.position};
        if (trial_) {
            servo_now_ = {msg.sl1.position_encoder, msg.sl2.position_encoder, msg.sl3.position_encoder,
                          msg.sr1.position_encoder, msg.sr2.position_encoder, msg.sr3.position_encoder};
            if (!wire_started_) {
                // A channel can report 0 for a sample after sensor power-up
                // (SR3 seen 0 -> 991). Count consecutive unchanged samples so
                // the baseline is never taken from a channel still coming up.
                bool steady = servo_seen_;
                for (size_t i = 0; i < 6 && servo_seen_; ++i)
                    if (std::abs(int64_t(servo_now_[i]) - int64_t(servo_prev_[i])) > 2) { steady = false; servo_unsettled_ = i; }
                servo_steady_ = steady ? servo_steady_ + 1 : 0;
                servo_prev_ = servo_now_;
                servo_seen_ = true;
            }
            for (size_t i = 0; i < 6; ++i) {
                if (!std::isfinite(raw[i])) { stop("invalid main encoder during wiring trial", true); return; }
                wire_now_[i] = rinbo_manual::encoder_degrees(i, raw[i]);
                if (!wire_started_) continue;
                double main_delta = wire_now_[i] - wire_start_[i];
                double servo_delta = double(servo_now_[i]) - servo_start_[i];
                if (((trial_->servo() || i != trial_->leg) && std::abs(main_delta) > 2.0) ||
                    ((!trial_->servo() || i != trial_->leg) && std::abs(servo_delta) > 2.0)) {
                    stop(std::string("unexpected encoder movement: ") + rinbo_manual::names[i] +
                         " main_deg=" + std::to_string(main_delta) + " ABAD_counts=" + std::to_string(servo_delta), true);
                    return;
                }
                if (!trial_->servo() && i == trial_->leg && main_delta * (trial_->value > 0 ? 1 : -1) < -2.0) {
                    stop("selected main encoder moved in opposite direction", true); return;
                }
                if (trial_->servo() && i == trial_->leg &&
                    (servo_delta * (servo_target_ > int(servo_start_[i]) ? 1 : -1) < -2.0 ||
                     std::abs(servo_delta) > std::abs(servo_target_ - int(servo_start_[i])) + 2)) {
                    stop("selected ABAD encoder outside trial travel", true); return;
                }
            }
        }
        const double dt = seconds(received, last_feedback_);
        // Time between the encoder reads on the sbRIO. Arrival times bunch up
        // after a delay, so they cannot tell real overspeed from late delivery.
        double sample_dt = 0.0;
        if (!acquisition_.advance(msg.header.frame_id, state_timeout_, sample_dt)) {
            stop("invalid motor acquisition clock or sample gap", true); return;
        }
        if (sweep() && wire_started_) {
            if (const auto reason = monitor_.observe(wire_start_[5]-wire_now_[5], dt)) {
                stop(reason, true);
                return;
            }
        }
        for (size_t i = 0; i < 6; ++i) {
            if (disabled_.contains(i) || plan_.legs[i].mode == rinbo_manual::Mode::Off) continue;
            if (!std::isfinite(raw[i])) { stop(std::string("invalid encoder: ") + rinbo_manual::names[i], true); return; }
            const double q = rinbo_manual::encoder_degrees(i, raw[i]);
            if (motor_received_) {
                if (dt <= 0 || dt > state_timeout_ || sample_dt <= 0) { stop("motor feedback gap", true); return; }
                const double v = (q - position_[i]) / dt;
                // Covers unexpected reset/jump and gross overspeed on selected motors.
                // Only this check uses sample_dt; control keeps the arrival-time velocity.
                if (plan_.legs[i].mode != rinbo_manual::Mode::Off &&
                    std::abs(q - position_[i]) / sample_dt > 360.0) {
                    stop(std::string("encoder jump/overspeed: ") + rinbo_manual::names[i], true); return;
                }
                velocity_[i] = v;
                control_velocity_[i] = velocity_filter_[i].update(v, dt, velocity_filter_s_);
            }
            position_[i] = q;
            if (trajectory_) {
                motion_min_[i] = std::min(motion_min_[i], q);
                motion_max_[i] = std::max(motion_max_[i], q);
            }
        }
        have_velocity_ = motor_received_;
        motor_received_ = true;
        last_feedback_ = received;
    }
    std::string tracking_failure(size_t i, const rinbo_manual::Sample& target) const {
        std::ostringstream out;
        out << (target.done ? "final pose not reached: " : "alignment not reached: ")
            << rinbo_manual::names[i] << std::fixed << std::setprecision(2)
            << "; target_deg=" << target.position[i] << " actual_deg=" << position_[i]
            << " velocity_deg_s=" << velocity_[i] << " pwm=" << last_pwm_[i]
            << " cap=" << cap_ << " encoder_span_deg=" << motion_max_[i]-motion_min_[i]
            << " peak_pwm=" << peak_pwm_[i];
        return out.str();
    }
    void report(double elapsed, const rinbo_manual::Sample& target) {
        if (seconds(Clock::now(), last_report_) < 0.5) return;
        last_report_ = Clock::now();
        std::ostringstream out;
        out << std::fixed << std::setprecision(1) << "t=" << elapsed << "s";
        for (size_t i = 0; i < 6; ++i) {
            out << " | " << rinbo_manual::names[i] << ": ";
            if (disabled_.contains(i)) out << "MASKED";
            else if (plan_.legs[i].mode == rinbo_manual::Mode::Off) out << "OFF";
            else out << "實際=" << position_[i] << "deg " << velocity_[i] << "deg/s"
                     << " 目標=" << target.position[i] << "deg " << target.velocity[i] << "deg/s"
                     << " PWM命令=" << last_pwm_[i] << "/" << cap_;
        }
        std_msgs::msg::String msg; msg.data = out.str(); status_->publish(msg);
        RCLCPP_INFO(get_logger(), "%s", msg.data.c_str());
    }
    void tick() {
        const auto t = Clock::now();
        const double dt = seconds(t, last_tick_);
        last_tick_ = t;
        if (stopping_) { publish_disabled(); return; }
        if (interrupted) { stop("Ctrl+C / termination requested", false); return; }
        if (sweep() && dt > 0.030) { stop("R3 控制週期超過 30 ms", true); return; }
        if (dt <= 0 || dt > 0.1) { stop("control loop delayed >100ms", true); return; }
        const double ros_now = now().seconds();
        if (ros_now < previous_ros_) { stop("ROS clock moved backward", true); return; }
        previous_ros_ = ros_now;
        if (const auto why = handshake_->violation()) { stop(*why, true); return; }
        if (motor_received_) {
            if (const auto why = motor_input_->publisher_violation()) { stop(*why, true); return; }
        }
        if (power_received_) {
            if (const auto why = power_input_->publisher_violation()) { stop(*why, true); return; }
        }
        if ((motor_received_ && seconds(t, last_feedback_) > state_timeout_) ||
            (!motor_received_ && seconds(t, started_) > required_after_)) {
            stop("missing/stale /motor/state", true); return;
        }
        if (const auto why = power_->violation(ros_now, start_ros_)) { stop(*why, true); return; }
        if (!handshake_->ready_for_output()) {
            if (handshake_->mark_rearm_command_about_to_publish()) {
                const auto seq = publish_disabled(handshake_->rearm_frame_id());
                if (!handshake_->record_rearm_command_published(seq)) stop("cannot record rearm ACK request", true);
            }
            return;
        }
        if (!power_->ready_for_output(ros_now) || !have_velocity_) {
            publish_disabled();
            if (trajectory_ || wire_started_) stop("power/feedback readiness lost during motion", true);
            else if (seconds(t, started_) > 30.0) stop("power/feedback readiness timeout (30s)", true);
            return;
        }
        if (trial_ && !wire_started_) {
            const bool any_abad = std::any_of(servo_now_.begin(), servo_now_.end(), [](uint32_t v) { return v != 0; });
            if (servo_steady_ < baseline_samples_ || !any_abad) {
                // Motors stay disabled while waiting; nothing moves.
                publish_disabled();
                if (!settle_since_) settle_since_ = t;
                else if (seconds(t, *settle_since_) > 5.0) {
                    const auto i = servo_unsettled_;
                    stop(std::string("ABAD encoder readings did not settle before wiring trial: S") +
                         rinbo_manual::names[i] + "=" + std::to_string(servo_now_[i]) +
                         (any_abad ? "" : " (all ABAD channels read 0)"), true);
                }
                return;
            }
            wire_start_ = wire_now_;
            servo_start_ = servo_now_;
            if (trial_->servo()) servo_target_ = trial_->servo_target(servo_start_);
            wire_started_ = true;
        }
        if (!handshake_->active_output_confirmed()) {
            // Bridge requires an active payload. Probe the requested output at
            // zero displacement: zero main PWM, or the six sampled servo positions.
            rinbo_msgs::msg::MotorCmdStamped probe;
            if (trial_ && trial_->servo())
                probe = trial_->servo_command<decltype(probe)>(servo_start_, servo_start_[trial_->leg]);
            else rinbo_manual::set_outputs(probe, plan_, disabled_.mask(), {}, cap_, true);
            const auto seq = publish(probe, handshake_->active_probe_frame_id());
            if (!handshake_->mark_active_command_published(seq)) stop("cannot record active probe", true);
            return;
        }
        if (trial_ && trial_->servo()) {
            servo_tick(t);
            return;
        }
        if (!trajectory_) {
            for (size_t i = 0; i < 6; ++i)
                if (plan_.legs[i].mode != rinbo_manual::Mode::Off && std::abs(velocity_[i]) > 5.0) {
                    stop("selected motors must be stationary before starting", true); return;
                }
            if (trial_ && !sweep()) wire_start_[trial_->leg] = position_[trial_->leg];
            trajectory_ = std::make_unique<rinbo_manual::Trajectory>(plan_, position_);
            motion_min_ = motion_max_ = position_;
            motion_start_ = t;
            if (sweep()) RCLCPP_INFO(get_logger(), "R3 單軸 90 度，3 次減速再加速，16 秒運行、1 秒到位");
            else RCLCPP_INFO(get_logger(), "RUN: align %.2fs, total %.2fs including speed ramps and settling", trajectory_->alignment_seconds(), trajectory_->total_seconds());
        }
        const double elapsed = seconds(t, motion_start_);
        const auto target = sweep() ? rinbo_manual::r3_sweep(elapsed, wire_start_[5]) : trajectory_->sample(elapsed);
        if (sweep() && std::abs(target.position[5]-position_[5]) > 2) {
            stop("R3 目標與回讀差距超過 2 度", true);
            return;
        }
        if ((!sweep() && !alignment_checked_ && elapsed >= trajectory_->alignment_seconds()) || target.done) {
            for (size_t i = 0; i < 6; ++i) {
                if (plan_.legs[i].mode == rinbo_manual::Mode::Off) continue;
                if (std::abs(target.position[i]-position_[i]) > 2.0 || std::abs(velocity_[i]) > 5.0) {
                    stop(tracking_failure(i, target), true); return;
                }
            }
            alignment_checked_ = true;
        }
        if (target.done) {
            if (trial_) record_wire(position_[trial_->leg], wire_start_[trial_->leg] + trial_->value);
            stop("plan completed", false); return;
        }
        std::array<double, 6> pwm{};
        std::array<double, 6> requested_pwm{};
        for (size_t i = 0; i < 6; ++i) {
            if (plan_.legs[i].mode == rinbo_manual::Mode::Off || disabled_.contains(i)) continue;
            const double error = (target.position[i] - position_[i]) * rinbo_manual::counts_per_degree;
            if (!std::isfinite(error) || std::abs(error) > rinbo_fsm::kHardMaxPositionErrorCounts) {
                stop(std::string("tracking error: ") + rinbo_manual::names[i] +
                    " target_counts=" + std::to_string(target.position[i] * rinbo_manual::counts_per_degree) +
                    " actual_counts=" + std::to_string(position_[i] * rinbo_manual::counts_per_degree) +
                    " error_counts=" + std::to_string(error) +
                    " limit_counts=" + std::to_string(rinbo_fsm::kHardMaxPositionErrorCounts), true); return;
            }
            // The shared site profile uses counts and counts/s, NOT degrees.
            const double raw = effort_.command(error,
                target.velocity[i]*rinbo_manual::counts_per_degree,
                control_velocity_[i]*rinbo_manual::counts_per_degree);
            requested_pwm[i] = raw;
            const double limited = std::clamp(raw, -cap_, cap_);
            pwm[i] = std::clamp(limited, last_pwm_[i]-rinbo_fsm::kHardMaxPwmSlewRatePerS*dt,
                                last_pwm_[i]+rinbo_fsm::kHardMaxPwmSlewRatePerS*dt);
        }
        rinbo_msgs::msg::MotorCmdStamped cmd;
        rinbo_manual::set_outputs(cmd, plan_, disabled_.mask(), pwm, cap_, true);
        publish(cmd);
        if (stopping_) return;
        if (sweep()) {
            // Same stamp and sequence as the command for an exact recorder join.
            // Positions and velocities use raw R3 encoder counts and counts/s.
            Debug d{};
            d.header.seq = seq_;
            d.header.stamp.sec = static_cast<int32_t>(last_stamp_/1000000000LL);
            d.header.stamp.nanosec = static_cast<uint32_t>(last_stamp_%1000000000LL);
            d.controller_state = "R3_SWEEP";
            d.tau = elapsed;
            constexpr auto scale = rinbo_manual::counts_per_degree;
            d.target_position[5] = target.position[5]*scale;
            d.actual_position[5] = position_[5]*scale;
            d.position_error[5] = (target.position[5]-position_[5])*scale;
            d.target_velocity[5] = target.velocity[5]*scale;
            d.actual_velocity[5] = control_velocity_[5]*scale;
            d.raw_pwm[5] = requested_pwm[5];
            d.limited_pwm[5] = pwm[5];
            debug_->publish(d);
        }
        last_pwm_ = pwm;
        for (size_t i = 0; i < 6; ++i) peak_pwm_[i] = std::max(peak_pwm_[i], std::abs(pwm[i]));
        // 20 Hz file trace captures stop/start cycles hidden by the 2 Hz UI.
        // It records commands, never represents them as measured torque.
        if (seconds(t, last_trace_) >= 0.05) {
            last_trace_ = t;
            for (size_t i = 0; i < 6; ++i) {
                if (plan_.legs[i].mode == rinbo_manual::Mode::Off || disabled_.contains(i)) continue;
                RCLCPP_INFO(get_logger(),
                    "MANUAL TRACE time_s=%.3f leg=%s position_deg=%.3f target_deg=%.3f raw_velocity_deg_s=%.3f control_velocity_deg_s=%.3f target_velocity_deg_s=%.3f requested_pwm=%.3f output_pwm=%.3f cap=%.1f",
                    elapsed, rinbo_manual::names[i], position_[i], target.position[i], velocity_[i],
                    control_velocity_[i], target.velocity[i], requested_pwm[i], pwm[i], cap_);
            }
        }
        report(elapsed, target);
    }
    void record_wire(double actual, double target) {
        const size_t i = trial_->leg;
        const double start = trial_->servo() ? double(servo_start_[i]) : wire_start_[i];
        std::cout << std::setprecision(12) << "WIRE_RESULT " << start << " " << target << " " << actual << std::endl;
    }
    void servo_tick(Clock::time_point t) {
        const size_t i = trial_->leg;
        if (!servo_running_) { motion_start_ = t; servo_running_ = true; }
        double elapsed = seconds(t, motion_start_);
        const int start = static_cast<int>(servo_start_[i]);
        // One second to move, half a second at target, same profile back.
        if (elapsed >= 1.5 && !servo_checked_) {
            if (std::abs(double(servo_now_[i]) - servo_target_) > 2) {
                stop("ABAD target not reached: target=" + std::to_string(servo_target_) +
                     " actual=" + std::to_string(servo_now_[i]), true); return;
            }
            servo_at_target_ = servo_now_[i];
            servo_checked_ = true;
        }
        if (elapsed >= 3.0) {
            if (std::abs(double(servo_now_[i]) - start) > 2) {
                stop("ABAD did not return to start", true); return;
            }
            record_wire(servo_at_target_, servo_target_);
            stop("ABAD trial completed", false); return;
        }
        double fraction = elapsed < 1.5 ? std::min(elapsed, 1.0) : std::max(2.5-elapsed, 0.0);
        int command = start + static_cast<int>(std::lround((servo_target_-start)*fraction));
        publish(trial_->servo_command<rinbo_msgs::msg::MotorCmdStamped>(servo_start_, command));
    }
    rinbo_config::MotionSession& session_;
    rinbo_manual::Plan plan_;
    std::optional<rinbo_manual::WiringTrial> trial_;
    std::array<double,6> wire_now_{}, wire_start_{};
    std::array<uint32_t,6> servo_now_{}, servo_start_{};
    int servo_target_ = 0;
    uint32_t servo_at_target_ = 0;
    bool wire_started_ = false, servo_running_ = false, servo_checked_ = false;
    // Baseline waits for this many consecutive unchanged ABAD samples.
    static constexpr int baseline_samples_ = 5;
    std::array<uint32_t,6> servo_prev_{};
    bool servo_seen_ = false;
    int servo_steady_ = 0;
    size_t servo_unsettled_ = 0;
    std::optional<Clock::time_point> settle_since_;
    double velocity_filter_s_ = 0.02;
    rinbo_fsm::MotionEffort effort_;
    rinbo_fsm::DisabledLegs disabled_;
    double cap_, state_timeout_, required_after_, start_ros_, previous_ros_;
    bool motor_received_ = false, power_received_ = false, have_velocity_ = false;
    bool stopping_ = false, failed_ = false;
    bool alignment_checked_ = false;
    uint32_t seq_ = 0;
    int64_t last_stamp_ = 0;
    std::string reason_;
    std::array<double, 6> position_{}, velocity_{}, last_pwm_{};
    std::array<double, 6> control_velocity_{};
    std::array<rinbo_fsm::ControlVelocity, 6> velocity_filter_{};
    rinbo_fsm::AcquisitionClock acquisition_{};
    Clock::time_point last_trace_{};
    std::array<double, 6> motion_min_{}, motion_max_{}, peak_pwm_{};
    Clock::time_point started_ = Clock::now(), last_tick_ = started_, last_feedback_ = started_;
    Clock::time_point motion_start_{}, stop_at_{}, last_report_{};
    std::unique_ptr<rinbo_manual::Trajectory> trajectory_;
    std::unique_ptr<rinbo_fsm::RinboPowerGuard> power_;
    std::unique_ptr<rinbo_fsm::RosInputGuard> motor_input_, power_input_;
    std::unique_ptr<rinbo_fsm::MotorArbiterHandshake> handshake_;
    rclcpp::Publisher<rinbo_msgs::msg::MotorCmdStamped>::SharedPtr command_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
    rclcpp::Subscription<rinbo_msgs::msg::MotorStateStamped>::SharedPtr motor_sub_;
    rclcpp::Subscription<rinbo_msgs::msg::PowerStateStamped>::SharedPtr power_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

#ifndef RINBO_FSM_OFFLINE_TEST
int main(int argc, char** argv) {
    if(argc==2 && std::string(argv[1])=="--version") {
        std::puts("native-observer-v2-20260911 unique-bridge+passive-recorder");return 0;
    }
    try {
        std::string path, preview, wire_hash;
        std::optional<rinbo_manual::WiringTrial> trial;
        bool execute = false, check_ready = false;
        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            if (arg == "--help") {
                std::cout << "rinbo_manual --plan FILE [--preview CSV | --check-ready | --execute]\n"
                    "rinbo_manual --wire LEG main|delta|target INTEGER SITE_HASH [--execute]\n"
                    "Default: validate only, without ROS. --preview assumes all initial angles are zero.\n"
                    "--check-ready: also check calibration receipt, without ROS or changing any receipt.\n"
                    "--execute: suspended robot, calibrated motors, existing Bridge/power required.\n";
                return 0;
            }
            if (arg == "--wire" && !trial && i+4 < argc) {
                trial = rinbo_manual::WiringTrial::parse(argv[i+1], argv[i+2], argv[i+3]);
                wire_hash = argv[i+4]; i += 4;
            }
            else if (arg == "--plan" && path.empty() && i+1 < argc) path = argv[++i];
            else if (arg == "--preview" && preview.empty() && i+1 < argc) preview = argv[++i];
            else if (arg == "--execute" && !execute) execute = true;
            else if (arg == "--check-ready" && !check_ready) check_ready = true;
            else throw std::runtime_error("Unknown/repeated argument: " + arg);
        }
        if ((trial ? !path.empty() || check_ready || !preview.empty() : path.empty()) || (int(execute) + int(check_ready) + int(!preview.empty()) > 1))
            throw std::runtime_error("Use --plan FILE [--preview CSV | --check-ready | --execute]");
        const auto plan = trial ? trial->plan() : rinbo_manual::load(path);
        const auto config = rinbo_config::RobotConfig::load();
        rinbo_manual::validate_mask(plan, rinbo_fsm::DisabledLegs::from_names(config.disabled_legs()).mask());
        if (trial && (wire_hash != config.hash() || (trial->servo() && !config.disabled_legs().empty())))
            throw std::runtime_error("Wiring configuration changed or shared ABAD outputs include a masked leg");
        if (trial && !execute) { std::cout << "WIRE CHECK ONLY\n"; return 0; }
        config.print_status(std::cout);
        std::cout << "Valid plan: " << path << "; cruise/hold duration " << plan.duration << "s.\n"
                  << "Control parameters: site rinbo_manual (legacy files inherit Standing); power/communication guards shared with Standing; PWM cap=min(plan,site).\n";
        if (!execute) {
            if (check_ready) {
                rinbo_config::check_manual_readiness(config, rinbo_manual::selected_legs(plan));
                std::cout << "CALIBRATION READY: receipt matches current configuration and boot.\n";
            }
            if (!preview.empty()) {
                if (std::filesystem::exists(preview)) throw std::runtime_error("Preview path already exists; choose a new file");
                std::ofstream csv(preview);
                if (!csv) throw std::runtime_error("Cannot create preview CSV");
                rinbo_manual::Trajectory trajectory(plan, {});
                csv << "time_s";
                for (auto name : rinbo_manual::names) csv << ',' << name << "_deg," << name << "_deg_s";
                csv << '\n';
                for (double t = 0; t <= trajectory.total_seconds()+0.02; t += 0.02) {
                    const auto q = trajectory.sample(t);
                    csv << t;
                    for (size_t i = 0; i < 6; ++i) csv << ',' << q.position[i] << ',' << q.velocity[i];
                    csv << '\n';
                }
                csv.close();
                if (!csv) throw std::runtime_error("Cannot finish preview CSV");
                std::cout << "Preview saved: " << preview << " (reference only; assumes zero initial angles).\n";
            }
            std::cout << "CHECK ONLY: no ROS initialized, no motor/power commands sent.\n";
            return 0;
        }
        rinbo_config::MotionSession session(trial ? rinbo_config::Stage::Wiring : rinbo_config::Stage::Manual,
            rinbo_config::kConfigPath, rinbo_manual::selected_legs(plan));
        rinbo_manual::validate_mask(plan, rinbo_fsm::DisabledLegs::from_names(session.config().disabled_legs()).mask());
        if (trial && session.config().hash() != wire_hash) throw std::runtime_error("Wiring configuration changed");
        rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
        std::signal(SIGINT, signal_handler);
        std::signal(SIGTERM, signal_handler);
        auto node = std::make_shared<ManualController>(session, plan, trial);
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(node);
        try {
            while (rclcpp::ok() && !node->finished()) {
                executor.spin_some(std::chrono::milliseconds(5));
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        } catch (const std::exception& e) {
            node->stop(std::string("unhandled controller error: ") + e.what(), true);
            // Keep the ROS context alive for disabled packets to reach Bridge.
            for (int i = 0; i < 15; ++i) {
                node->stop("exception", true);
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
            throw;
        }
        const bool failed = node->failed();
        rclcpp::shutdown();
        return failed ? 1 : 0;
    } catch (const std::exception& e) {
        std::cerr << "[FATAL] Manual: " << e.what() << '\n';
        if (rclcpp::ok()) rclcpp::shutdown();
        return 1;
    }
}
#endif
