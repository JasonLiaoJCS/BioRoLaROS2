#include "acquisition_clock.hpp"
#include "reverse_feedback.hpp"
#include "file_cycle.hpp"
#include "motion_effort.hpp"
#include "tripod_reference.hpp"
#include "latest_progress.hpp"
#include <iomanip>
#include "control_velocity.hpp"
#include "rclcpp/rclcpp.hpp"
#include "disabled_legs.hpp"
#include "robot_config.hpp"
#include <iostream>
#include <cstdio>
#include "latest_state_qos.hpp"
#include "motor_arbiter_handshake.hpp"
#include "safety_recording.hpp"
#include "ros_input_guard.hpp"
#include "bridge_input_discovery.hpp"
#include "safety_invariants.hpp"
#include "tripod_power_policy.hpp"
#include "rinbo_msgs/msg/controller_debug_stamped.hpp"
#include "rinbo_msgs/msg/motor_cmd_stamped.hpp"
#include "rinbo_msgs/msg/motor_state_stamped.hpp"
#include "rinbo_msgs/msg/power_state_stamped.hpp"
#include "rinbo_msgs/msg/safety_event_stamped.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/bool.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <csignal>
#include <cmath>
#include <chrono>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

std::atomic<bool> g_shutdown_requested{false};

void signal_handler(int signum) {
    (void)signum;
    g_shutdown_requested = true;
}

class PIDController : public rclcpp::Node {
    friend struct TripodOfflineTestAccess;
public:
    explicit PIDController(rinbo_config::MotionSession& session, const std::string& leg="",
                           rinbo_fsm::FileCycle cycle={})
        : Node("rinbo_tripod_rslip", session.config().node_options("rinbo_tripod_rslip")),
          motion_session_(session), file_cycle_(std::move(cycle)) {
        disabled_legs_ = rinbo_fsm::DisabledLegs::load(*this);
        if (!file_cycle_.rows.empty()) {
            for (const auto& parameter : session.config().parameters("rinbo_standing")) {
                if (parameter.get_name() == "safety.position_tolerance_counts")
                    file_alignment_tolerance_ = parameter.as_double();
                if (parameter.get_name() == "safety.rotate_timeout_s")
                    file_alignment_timeout_ = parameter.as_double();
            }
            if (!(file_alignment_tolerance_ > 0 && file_alignment_timeout_ > 0))
                throw std::runtime_error("Missing Standing alignment criteria");
        }
        if (!leg.empty()) {
            auto selected = rinbo_fsm::DisabledLegs::from_names({leg});
            std::vector<std::string> inactive;
            for (int i=0;i<6;++i) {
                if (selected.contains(i) && disabled_legs_.contains(i))
                    throw std::runtime_error("Selected main drive is disabled at this site");
                if (!selected.contains(i)) inactive.push_back(disabled_legs_.kLegNames[i]);
            }
            single_main_ = true;
            disabled_legs_ = rinbo_fsm::DisabledLegs::from_names(inactive);
        }
        if (disabled_legs_.healthy_count() == 0)
            throw std::runtime_error("没有可測試腿: all six main drives are disabled");
        effort_ = rinbo_fsm::load_motion_effort(*this, {0.38, 0.003, 0.005});
        velocity_filter_time_constant_s_ = declare_parameter<double>(
            "velocity_filter_time_constant_s", 0.005);
        if (!std::isfinite(velocity_filter_time_constant_s_) || velocity_filter_time_constant_s_ < 0)
            throw std::invalid_argument("velocity_filter_time_constant_s must be finite and >= 0");
        RCLCPP_INFO(get_logger(), "Tripod velocity feedback: time_constant=%.6fs (0=raw); home_reference=actual_at_startup_and_group_b",
                    velocity_filter_time_constant_s_);
        
        RCLCPP_INFO(get_logger(), "Motion effort: kp=%.4f kd=%.4f k_ff=%.4f friction_pwm=%.1f fade_counts_s=%.1f",
                    effort_.kp, effort_.kd, effort_.k_ff, effort_.friction_pwm, effort_.friction_velocity_counts_s);
        poly_matlab_ = {499226.851105064, -124169.690772846, 2572.43821028774, 
                        -2180.08626086051, 1013.75966324102, -48.7991629707687};
        poly_.assign(poly_matlab_.rbegin(), poly_matlab_.rend());
        
        t_stance_ = 0.175887413151118;
        t_flight_ = 0.227629442432964;
        period_ = t_stance_ + t_flight_;
        
        phase_offset_B_ = period_ / 2.0;
        
        br_ = 0.3;
        
        // 找到 poly(t) = 0 的時間點（Stance 中心 = Standing）
        t_center_ = find_poly_zero();
        
        theta_LO_ = eval_poly_rad(t_stance_);
        theta_dot_LO_ = eval_poly_derivative_rad(t_stance_);
        
        // Standing 位置對應 poly = 0
        theta_start_rslip_ = 0.0;  // Standing 時 poly = 0
        
        // TD 點 = Standing + 2π（一圈後回到 TD）
        theta_TD_ = eval_poly_rad(0.0) + 2.0 * M_PI;  // TD 位置 + 2π
        theta_dot_TD_ = eval_poly_derivative_rad(0.0);
        
        // Standing 時的速度
        theta_dot_center_ = eval_poly_derivative_rad(t_center_);
        
        compute_trapezoid_params();
        
        rad_to_counts_ = rinbo_fsm::tripod::kCountsPerRevolution / (2.0 * M_PI);
        
        theta_home_ = 2 * M_PI;
        
        // 啟動階段時間
        startup_duration_ = this->declare_parameter<double>("startup_duration", 8.0);
        
        servo_targets_[0] = 740; 
        servo_targets_[1] = 2565; 
        servo_targets_[2] = 3283;
        servo_targets_[3] = 1944; 
        servo_targets_[4] = 2071; 
        servo_targets_[5] = 989;
        
        max_pwm_ = static_cast<float>(this->declare_parameter<double>("max_pwm", 3300.0));
        
        initialized_ = false;
        cycle_count_ = 0;
        
        tau_ = 0.0;
        startup_time_ = 0.0;
        
        start_ratio_ = this->declare_parameter<double>("start_ratio", 8.0);
        current_ratio_ = start_ratio_;
        target_ratio_ = this->declare_parameter<double>("target_ratio", 1.0);
        ratio_step_ = this->declare_parameter<double>("ratio_step", -0.0002);
        slowdown_step_ = this->declare_parameter<double>("slowdown_step", 0.002);
        shutdown_slowdown_duration_s_ =
            this->declare_parameter<double>("shutdown.slowdown_duration_s", 2.0);
        shutdown_timeout_s_ =
            this->declare_parameter<double>("shutdown.timeout_s", 5.0);
        stop_servo_control_mode_ = this->declare_parameter<int>("stop_servo_control_mode", 0);
        if (stop_servo_control_mode_ != 0 && stop_servo_control_mode_ != 2) {
            throw std::invalid_argument("stop_servo_control_mode must be 0 or 2");
        }
        rinbo_fsm::validate_tripod_pwm(max_pwm_);
        if (!std::isfinite(shutdown_slowdown_duration_s_) ||
            !std::isfinite(shutdown_timeout_s_) ||
            shutdown_slowdown_duration_s_ <= 0.0 ||
            shutdown_timeout_s_ < shutdown_slowdown_duration_s_ ||
            shutdown_timeout_s_ > 5.0) {
            throw std::invalid_argument(
                "Tripod shutdown must satisfy 0 < slowdown_duration <= timeout <= 5s");
        }
        load_safety_parameters();
        report_reference_budget();
#ifndef RINBO_FSM_OFFLINE_TEST
        rinbo_fsm::wait_for_bridge_inputs(*this, [] { return g_shutdown_requested != 0; });
#endif

        power_policy_ = std::make_unique<rinbo_fsm::TripodPowerPolicy>(
            rinbo_fsm::TripodPowerPolicyConfig {
                safety_.enabled,
                safety_.stop_on_voltage_sag,
                safety_.stop_on_over_voltage,
                safety_.stop_on_current_limit,
                safety_.stop_on_bus_current_limit,
                safety_.require_power_relay,
                safety_.stop_on_power_stale,
                safety_.min_bus_voltage,
                safety_.max_bus_voltage,
                safety_.max_current,
                safety_.max_bus_current,
                safety_.power_stale_seconds,
                safety_.power_required_after_seconds,
                safety_.power_bus_voltage_channel,
                safety_.voltage_trip_samples,
                safety_.current_trip_samples});
        motor_state_guard_ = std::make_unique<rinbo_fsm::RosInputGuard>(
            *this, "/motor/state");
        safety_recording_ = std::make_unique<rinbo_fsm::SafetyRecording>(*this, disabled_legs_.mask(), false);
        power_state_guard_ = std::make_unique<rinbo_fsm::RosInputGuard>(
            *this, "/power/state");
        
        state_ = State::STARTUP;
        group_b_started_ = false;
        fully_stopped_ = false;
        
        for (int i = 0; i < 6; i++) {
            prev_positions_[i] = 0.0f;
            initial_positions_[i] = 0.0f;
            home_offsets_[i] = 0.0f;
            prev_command_pwms_[i] = 0.0f;
        }

        cmd_pub_ = this->create_publisher<rinbo_msgs::msg::MotorCmdStamped>(
            "/motor/command", 10);
        motor_handshake_ =
            std::make_unique<rinbo_fsm::MotorArbiterHandshake>(*this);
        
        pid_data_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>(
            "/pid/data", 10);

        controller_debug_pub_ = this->create_publisher<rinbo_msgs::msg::ControllerDebugStamped>(
            "/rinbo/controller_debug", 10);

        safety_event_pub_ = this->create_publisher<rinbo_msgs::msg::SafetyEventStamped>(
            "/rinbo/safety_event", 10);
        
        state_sub_ = this->create_subscription<rinbo_msgs::msg::MotorStateStamped>(
            "/motor/state", rinbo_fsm::latest_state_qos(),
            std::bind(
                &PIDController::state_callback, this,
                std::placeholders::_1, std::placeholders::_2));

        power_state_sub_ = this->create_subscription<rinbo_msgs::msg::PowerStateStamped>(
            "/power/state", rinbo_fsm::latest_state_qos(),
            std::bind(
                &PIDController::power_state_callback, this,
                std::placeholders::_1, std::placeholders::_2));
        estop_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/estop", 10,
            std::bind(&PIDController::estop_callback, this, std::placeholders::_1));

        node_start_time_ = this->now();
        last_motor_state_time_ = node_start_time_;
        watchdog_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(50), std::bind(&PIDController::watchdog_callback, this));
        handshake_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(20),
            std::bind(&PIDController::handshake_timer_callback, this));
        
        RCLCPP_INFO(this->get_logger(), "=== RSLIP Tripod Controller (%d healthy legs) ===",
                    disabled_legs_.healthy_count());
        for (int i = 0; i < 6; ++i)
            if (disabled_legs_.contains(i))
                RCLCPP_INFO(this->get_logger(), "%s: SKIPPED (main drive disabled)", leg_name(i));
        RCLCPP_INFO(this->get_logger(), "Startup: Move to %.1f deg in %.1f s", 
                    theta_home_ * 180.0 / M_PI, startup_duration_);
        RCLCPP_INFO(this->get_logger(), "t_center (Standing): %.6f s", t_center_);
        RCLCPP_INFO(this->get_logger(), "theta_dot at Standing: %.2f rad/s", theta_dot_center_);
        RCLCPP_INFO(this->get_logger(), "Group A (phase 0): R1, L2, R3");
        RCLCPP_INFO(this->get_logger(), "Group B (phase %.4f): L1, R2, L3", phase_offset_B_);
        RCLCPP_INFO(this->get_logger(), "t_stance: %.4f s, t_flight: %.4f s, period: %.4f s", 
                    t_stance_, t_flight_, period_);
        RCLCPP_INFO(this->get_logger(), "w_top: %.2f rad/s", w_top_);
        RCLCPP_INFO(this->get_logger(),
                    "Safety limits | max_pwm=%.0f start_ratio=%.2f target_ratio=%.2f | bus=ch%d range=[%.1f,%.1f]V samples=%d | leg_current=%s %.1fA samples=%d | position=%s %.0f counts samples=%d | pwm_slew=%s %.0f/s",
                    max_pwm_, start_ratio_, target_ratio_,
                    safety_.power_bus_voltage_channel, safety_.min_bus_voltage, safety_.max_bus_voltage,
                    safety_.voltage_trip_samples,
                    safety_.stop_on_current_limit ? "ON" : "OFF", safety_.max_current,
                    safety_.current_trip_samples,
                    safety_.stop_on_position_error ? "STOP" : "WARN", safety_.max_position_error_counts,
                    safety_.position_error_trip_samples,
                    safety_.enable_pwm_slew_limit ? "ON" : "OFF", safety_.pwm_slew_rate_per_sec);
        RCLCPP_WARN(get_logger(),
            "TRIPOD_POSITION_POLICY mode=%s finite_error_action=%s invalid_feedback_action=stop",
            safety_.stop_on_position_error ? "stop" : "warn_only",
            safety_.stop_on_position_error ? "stop" : "warn_and_continue");
        if (disabled_legs_.enabled()) {
            RCLCPP_WARN(this->get_logger(),
                        "supported_leg_test: hardware.disabled_legs=[%s]. Remaining legs follow their existing independent phase references; robot support/suspension is required, with no ground stability guarantee. Mask disables main drives only; global servo control still commands every connected servo, requiring physical isolation where needed.",
                        disabled_legs_.summary().c_str());
        }
    }

    void fail_closed(const std::string& reason) { trigger_safety_stop(reason); }
    bool failed() const { return state_ == State::SAFETY_STOP; }

private:
    enum class State {
        STARTUP,
        RUNNING,
        STOPPING,
        SAFETY_STOP
    };

    struct SafetyConfig {
        bool enabled = true;
        bool stop_on_voltage_sag = false;
        bool stop_on_over_voltage = false;
        bool stop_on_current_limit = false;
        bool stop_on_bus_current_limit = false;
        bool require_power_relay = true;
        bool stop_on_power_stale = true;
        bool stop_on_position_error = true;
        bool enable_pwm_slew_limit = false;
        float min_bus_voltage = 18.0f;
        float max_bus_voltage = 42.0f;
        float max_current = 5.0f;
        float max_bus_current = 30.0f;
        float max_position_error_counts = 9000.0f;
        double position_error_trip_seconds = 0.5;
        float pwm_slew_rate_per_sec = 250.0f;
        double power_stale_seconds = 0.5;
        double power_required_after_seconds = 2.0;
        double motor_state_stale_seconds = 0.25;
        double motor_state_required_after_seconds = 2.0;
        int power_bus_voltage_channel = 7;
        std::array<int, 6> leg_current_channels = rinbo_fsm::kLegCurrentChannels;
        int voltage_trip_samples = 5;
        int current_trip_samples = 25;
        int position_error_trip_samples = 10;
    };

    std::string first_fault_phase_;
    struct PowerSnapshot {
        bool received = false;
        bool relay_power_on = false;
        rclcpp::Time stamp;
        std::array<float, 8> voltages {};
        std::array<float, 8> currents {};
        bool valid = false;
        float bus_voltage = 0.0f;
        float max_current = 0.0f;
        float bus_current = 0.0f;
    };

    double eval_poly_deg(double t) {
        double result = 0.0;
        double t_pow = 1.0;
        for (size_t i = 0; i < poly_.size(); i++) {
            result += poly_[i] * t_pow;
            t_pow *= t;
        }
        return result;
    }
    
    double eval_poly_rad(double t) {
        return eval_poly_deg(t) * M_PI / 180.0;
    }
    
    double eval_poly_derivative_deg(double t) {
        double result = 0.0;
        double t_pow = 1.0;
        for (size_t i = 1; i < poly_.size(); i++) {
            result += i * poly_[i] * t_pow;
            t_pow *= t;
        }
        return result;
    }
    
    double eval_poly_derivative_rad(double t) {
        return eval_poly_derivative_deg(t) * M_PI / 180.0;
    }
    
    // 用牛頓法找 poly(t) = 0 的點
    double find_poly_zero() {
        double t = t_stance_ / 2.0;  // 初始猜測：Stance 中間
        
        for (int i = 0; i < 20; i++) {
            double f = eval_poly_deg(t);
            double df = eval_poly_derivative_deg(t);
            
            if (std::fabs(df) < 1e-10) break;
            
            double t_new = t - f / df;
            
            // 確保在 [0, t_stance] 範圍內
            t_new = std::clamp(t_new, 0.0, t_stance_);
            
            if (std::fabs(t_new - t) < 1e-10) break;
            t = t_new;
        }
        
        return t;
    }
    
    void compute_trapezoid_params() {
        double area = theta_TD_ - theta_LO_; 
        
        w_top_ = (area - (theta_dot_LO_ + theta_dot_TD_) * br_ * t_flight_ / 2.0) 
                 / ((1.0 - br_) * t_flight_);
        a1_ = (w_top_ - theta_dot_LO_) / (br_ * t_flight_);
        a2_ = (theta_dot_TD_ - w_top_) / (br_ * t_flight_);
    }
    
    void eval_trapezoid(double t, double& theta, double& theta_dot) {
        double t_f = t_flight_;
        double t_br = br_ * t_f;
        double t_1_br = (1.0 - br_) * t_f;
        
        if (t <= t_br) {
            theta = theta_LO_ + theta_dot_LO_ * t + 0.5 * a1_ * t * t;
            theta_dot = theta_dot_LO_ + a1_ * t;
        } else if (t <= t_1_br) {
            double theta_at_br = theta_LO_ + theta_dot_LO_ * t_br + 0.5 * a1_ * t_br * t_br;
            theta = theta_at_br + w_top_ * (t - t_br);
            theta_dot = w_top_;
        } else {
            double theta_at_br = theta_LO_ + theta_dot_LO_ * t_br + 0.5 * a1_ * t_br * t_br;
            double theta_at_1_br = theta_at_br + w_top_ * (t_1_br - t_br);
            double dt = t - t_1_br;
            theta = theta_at_1_br + w_top_ * dt + 0.5 * a2_ * dt * dt;
            theta_dot = w_top_ + a2_ * dt;
        }
    }
    
    void compute_group_reference(double phase, double& position, double& velocity) {
        const auto launch = rinbo_fsm::tripod::launch_phase(
            phase - t_center_, period_ / 4.0);
        bool stance;
        compute_trajectory(t_center_ + launch.position, position, velocity, stance);
        // Anchor to the numerical polynomial root, not a measured/rebased zero.
        position -= eval_poly_rad(t_center_);
        velocity *= launch.velocity;
    }

    // Advisory only: these feedforward gains have not been identified as a
    // hardware model. Show clipping/slew conflicts without adding an interlock
    // or changing the operator's gains, PWM limits, duration or ratios.
    void report_reference_budget() {
        double peak_pwm = 0, peak_slew = 0;
        auto sample = [&](auto velocity, double duration) {
            constexpr int samples = 20000;
            double previous = effort_.feedforward(velocity(0));
            for (int k = 0; k <= samples; ++k) {
                const double ff = effort_.feedforward(velocity(duration*k/samples));
                peak_pwm = std::max(peak_pwm, std::fabs(ff));
                if (k) peak_slew = std::max(peak_slew,
                    std::fabs(ff-previous)*samples/duration);
                previous = ff;
            }
        };
        sample([&](double t) {
            return rinbo_fsm::tripod::startup(t, startup_duration_, 0,
                theta_home_*rad_to_counts_).velocity;
        }, startup_duration_);
        const double saved_ratio = current_ratio_;
        current_ratio_ = target_ratio_; // fastest configured phase rate
        sample([&](double t) {
            double p, v;
            compute_group_reference(t_center_ + t/current_ratio_, p, v);
            return v*rad_to_counts_;
        }, (period_ + period_/4)*current_ratio_);
        current_ratio_ = saved_ratio;
        reference_peak_pwm_ = peak_pwm;
        reference_peak_slew_ = peak_slew;
        if (!std::isfinite(peak_pwm) || !std::isfinite(peak_slew) ||
            peak_pwm >= max_pwm_ || (safety_.enable_pwm_slew_limit &&
                                    peak_slew >= safety_.pwm_slew_rate_per_sec)) {
            std::ostringstream reason;
            reason << "TRIPOD_REFERENCE_WARNING nominal_feedforward_peak=" << peak_pwm
                   << " pwm_limit=" << max_pwm_ << " nominal_feedforward_slew=" << peak_slew
                   << " slew_enabled=" << safety_.enable_pwm_slew_limit
                   << " slew_limit=" << safety_.pwm_slew_rate_per_sec
                   << "; nominal effort will clip/lag; review a slower trajectory (advisory only)";
            RCLCPP_WARN(get_logger(), "%s", reason.str().c_str());
        }
        RCLCPP_INFO(get_logger(),
            "TRIPOD_REFERENCE_BUDGET startup=%.3fs ratios=%.3f->%.3f ff_peak=%.3f/%.3f ff_slew=%.3f/%.3f slew_enabled=%s (model only)",
            startup_duration_, start_ratio_, target_ratio_, peak_pwm, max_pwm_,
            peak_slew, safety_.pwm_slew_rate_per_sec,
            safety_.enable_pwm_slew_limit ? "true" : "false");
    }

    void compute_trajectory(double tau_local, double& target_rad, double& target_vel_rad, bool& stance_phase) {
        // Use one quotient for both parts. At e.g. 17 * period the division
        // can round up while fmod returns almost a full cycle. Combining
        // those independent answers would add a spurious revolution.
        double n = std::floor(tau_local / period_);
        double t_local = std::fma(-n, period_, tau_local);
        if (t_local < 0) {
            --n;
            t_local += period_;
        }
        
        if (t_local < t_stance_) {
            stance_phase = true;
            target_rad = eval_poly_rad(t_local);
            target_vel_rad = eval_poly_derivative_rad(t_local);
        } else {
            stance_phase = false;
            double t_in_flight = t_local - t_stance_;
            eval_trapezoid(t_in_flight, target_rad, target_vel_rad);
        }
        
        target_rad += n * 2.0 * M_PI;
        target_vel_rad /= current_ratio_;
    }
    
    void load_safety_parameters() {
        safety_.enabled = this->declare_parameter<bool>("safety.enabled", true);
        safety_.stop_on_voltage_sag = this->declare_parameter<bool>("safety.stop_on_voltage_sag", false);
        safety_.stop_on_over_voltage = this->declare_parameter<bool>("safety.stop_on_over_voltage", false);
        safety_.stop_on_current_limit = this->declare_parameter<bool>("safety.stop_on_current_limit", false);
        safety_.stop_on_bus_current_limit = this->declare_parameter<bool>("safety.stop_on_bus_current_limit", false);
        rinbo_fsm::validate_bus_current_source(safety_.stop_on_bus_current_limit);
        safety_.require_power_relay = this->declare_parameter<bool>("safety.require_power_relay", true);
        safety_.stop_on_power_stale = this->declare_parameter<bool>("safety.stop_on_power_stale", true);
        safety_.stop_on_position_error = this->declare_parameter<bool>("safety.stop_on_position_error", true);
        safety_.enable_pwm_slew_limit = this->declare_parameter<bool>("safety.enable_pwm_slew_limit", false);
        safety_.min_bus_voltage = static_cast<float>(this->declare_parameter<double>("safety.min_bus_voltage", 18.0));
        safety_.max_bus_voltage = static_cast<float>(this->declare_parameter<double>("safety.max_bus_voltage", 42.0));
        safety_.max_current = static_cast<float>(this->declare_parameter<double>("safety.max_current", 5.0));
        safety_.max_bus_current = static_cast<float>(this->declare_parameter<double>("safety.max_bus_current", 30.0));
        safety_.max_position_error_counts = static_cast<float>(this->declare_parameter<double>("safety.max_position_error_counts", 9000.0));
        safety_.pwm_slew_rate_per_sec = static_cast<float>(this->declare_parameter<double>("safety.pwm_slew_rate_per_sec", 250.0));
        safety_.power_stale_seconds = this->declare_parameter<double>("safety.power_stale_seconds", 0.5);
        safety_.power_required_after_seconds = this->declare_parameter<double>("safety.power_required_after_seconds", 2.0);
        safety_.motor_state_stale_seconds = this->declare_parameter<double>("safety.motor_state_stale_seconds", 0.25);
        safety_.motor_state_required_after_seconds = this->declare_parameter<double>("safety.motor_state_required_after_seconds", 2.0);
        safety_.power_bus_voltage_channel = this->declare_parameter<int>("safety.power_bus_voltage_channel", 7);
        const auto current_channels = this->declare_parameter<std::vector<int64_t>>(
            "safety.leg_current_channels", rinbo_fsm::main_current_channels());
        if (current_channels.size() != 6) {
            throw std::invalid_argument("safety.leg_current_channels must contain six channel indices");
        }
        for (std::size_t i = 0; i < current_channels.size(); ++i) {
            if (current_channels[i] < 0 || current_channels[i] > 7) {
                throw std::invalid_argument("safety.leg_current_channels entries must be in [0, 7]");
            }
            for (std::size_t j = 0; j < i; ++j) {
                if (current_channels[i] == current_channels[j]) {
                    throw std::invalid_argument("safety.leg_current_channels entries must be unique");
                }
            }
            safety_.leg_current_channels[i] = static_cast<int>(current_channels[i]);
        }
        safety_.voltage_trip_samples = this->declare_parameter<int>("safety.voltage_trip_samples", 5);
        safety_.current_trip_samples = this->declare_parameter<int>("safety.current_trip_samples", 25);
        safety_.position_error_trip_samples = this->declare_parameter<int>("safety.position_error_trip_samples", 10);

        safety_.position_error_trip_seconds = this->declare_parameter<double>(
            "safety.position_error_trip_seconds", 0.5);

        const rinbo_fsm::PowerSafetyContract power_contract {
            safety_.enabled,
            safety_.stop_on_power_stale,
            safety_.stop_on_voltage_sag,
            safety_.stop_on_over_voltage,
            safety_.stop_on_current_limit,
            safety_.require_power_relay,
            safety_.power_bus_voltage_channel,
            safety_.leg_current_channels,
            safety_.min_bus_voltage,
            safety_.max_bus_voltage,
            safety_.max_current,
            safety_.max_bus_current,
            safety_.power_stale_seconds,
            safety_.power_required_after_seconds,
            safety_.voltage_trip_samples,
            safety_.current_trip_samples};
        rinbo_fsm::validate_power_safety_contract(power_contract, "Tripod");

        const rinbo_fsm::TripodMotionSafetyContract motion_contract {
            safety_.stop_on_position_error,
            safety_.enable_pwm_slew_limit,
            safety_.max_position_error_counts,
            safety_.pwm_slew_rate_per_sec,
            safety_.motor_state_stale_seconds,
            safety_.motor_state_required_after_seconds,
            safety_.position_error_trip_samples, safety_.position_error_trip_seconds};
        rinbo_fsm::validate_tripod_motion_safety_contract(motion_contract);
    }

    void power_state_callback(
        const rinbo_msgs::msg::PowerStateStamped::SharedPtr msg,
        const rclcpp::MessageInfo& message_info) {
        const auto input = power_state_guard_->accept(msg->header, message_info);
        if (input.pending_startup) return;
        if (input.violation) {
            trigger_safety_stop(*input.violation);
            return;
        }
        const auto clock_type = this->get_clock()->get_clock_type();
        const rclcpp::Time arrival_time(input.observed_ns, clock_type);
        const rclcpp::Time validated_time(input.validated_ns, clock_type);
        safety_recording_->observe(*msg);
        power_snapshot_.received = true;
        power_snapshot_.relay_power_on = msg->power;
        power_snapshot_.stamp = arrival_time;
        power_snapshot_.voltages = {
            static_cast<float>(msg->v_0), static_cast<float>(msg->v_1),
            static_cast<float>(msg->v_2), static_cast<float>(msg->v_3),
            static_cast<float>(msg->v_4), static_cast<float>(msg->v_5),
            static_cast<float>(msg->v_6), static_cast<float>(msg->v_7)
        };
        power_snapshot_.currents = {
            static_cast<float>(msg->i_0), static_cast<float>(msg->i_1),
            static_cast<float>(msg->i_2), static_cast<float>(msg->i_3),
            static_cast<float>(msg->i_4), static_cast<float>(msg->i_5),
            static_cast<float>(msg->i_6), static_cast<float>(msg->i_7)
        };

        power_snapshot_.valid = std::isfinite(
            power_snapshot_.voltages[safety_.power_bus_voltage_channel]);
        for (std::size_t leg = 0; leg < safety_.leg_current_channels.size(); ++leg) {
            if (disabled_legs_.contains(static_cast<int>(leg))) continue;
            const int channel = safety_.leg_current_channels[leg];
            power_snapshot_.valid = power_snapshot_.valid &&
                std::isfinite(power_snapshot_.currents[channel]);
        }
        power_snapshot_.bus_voltage = power_snapshot_.voltages[safety_.power_bus_voltage_channel];
        power_snapshot_.bus_current = std::numeric_limits<double>::quiet_NaN();
        power_snapshot_.max_current = 0.0f;
        for (std::size_t leg = 0; leg < safety_.leg_current_channels.size(); ++leg) {
            if (disabled_legs_.contains(static_cast<int>(leg))) continue;
            const int channel = safety_.leg_current_channels[leg];
            power_snapshot_.max_current = std::max(
                power_snapshot_.max_current, std::fabs(power_snapshot_.currents[channel]));
        }

        power_policy_->observe(rinbo_fsm::TripodPowerObservation {
            input.observed_ns,
            power_snapshot_.relay_power_on,
            power_snapshot_.valid,
            power_snapshot_.bus_voltage,
            power_snapshot_.max_current,
            power_snapshot_.bus_current});

        if (state_ != State::SAFETY_STOP) {
            check_power_safety(validated_time);
        }
    }

    static const char* state_name(State state) {
        switch (state) {
            case State::STARTUP: return "STARTUP";
            case State::RUNNING: return "RUNNING";
            case State::STOPPING: return "STOPPING";
            case State::SAFETY_STOP: return "SAFETY_STOP";
        }
        return "UNKNOWN";
    }

    static const char* leg_name(int index) {
        static constexpr std::array<const char*, 6> names = {"L1", "L2", "L3", "R1", "R2", "R3"};
        return names[std::clamp(index, 0, 5)];
    }

    std::string format_float_array(const std::array<float, 6>& values, int precision = 0) const {
        std::ostringstream out;
        out.setf(std::ios::fixed);
        out.precision(precision);
        out << "[";
        for (std::size_t i = 0; i < values.size(); ++i) {
            if (i > 0) out << " ";
            out << values[i];
        }
        out << "]";
        return out.str();
    }

    uint32_t publish_motor_command(
        rinbo_msgs::msg::MotorCmdStamped& cmd,
        const std::string& frame_id = std::string()) {
        if (state_ == State::SAFETY_STOP || !motor_handshake_->ready_for_output()) {
            const std::array<rinbo_msgs::msg::LegCmd *, 6> legs = {
                &cmd.l1, &cmd.l2, &cmd.l3, &cmd.r1, &cmd.r2, &cmd.r3};
            for (auto *leg : legs) {
                leg->enable = false;
                leg->direction = false;
                leg->voltage = 0.0f;
                leg->state = 0;
                leg->reset_position = false;
            }
            cmd.servo_control_mode = 0;
        }
        rinbo_fsm::enforce_disabled_leg_commands(cmd, disabled_legs_);
        if (single_main_ && cmd.servo_control_mode == 2 && motor_handshake_->active_output_confirmed())
            cmd.servo_control_mode = 0;
        int64_t stamp_ns = this->now().nanoseconds();
        if (stamp_ns <= last_motor_command_stamp_ns_) {
            stamp_ns = last_motor_command_stamp_ns_ + 1;
        }
        last_motor_command_stamp_ns_ = stamp_ns;
        cmd.header.stamp.sec = static_cast<int32_t>(stamp_ns / 1000000000LL);
        cmd.header.stamp.nanosec = static_cast<uint32_t>(stamp_ns % 1000000000LL);
        cmd.header.frame_id = frame_id.empty()
            ? motor_handshake_->command_frame_id() : frame_id;
        cmd.header.seq = ++motor_command_seq_;
        cmd_pub_->publish(cmd);
        return cmd.header.seq;
    }

    uint32_t publish_stop_command(const std::string& frame_id = std::string()) {
#ifdef RINBO_FSM_OFFLINE_TEST
        if (simulate_stop_publication_failure_)
            throw std::runtime_error("injected stop publication failure");
#endif
        auto cmd = rinbo_msgs::msg::MotorCmdStamped();
        // A safety/rearm stop must never interpret zero-initialized servo
        // targets as actionable position commands.
        cmd.servo_control_mode = 0;
        const uint32_t sequence = publish_motor_command(cmd, frame_id);
        prev_command_pwms_.fill(0.0f);
        return sequence;
    }

    void fill_header(rinbo_msgs::msg::Header& header, rclcpp::Time stamp, uint32_t seq) {
        const int64_t nanoseconds = stamp.nanoseconds();
        header.stamp.sec = static_cast<int32_t>(nanoseconds / 1000000000LL);
        header.stamp.nanosec = static_cast<uint32_t>(nanoseconds % 1000000000LL);
        header.frame_id = "rinbo_tripod_rslip";
        header.seq = seq;
    }

    void publish_safety_event(rclcpp::Time now_time, const std::string& reason,
                              bool warning = false) {
#ifdef RINBO_FSM_OFFLINE_TEST
        if (simulate_event_publication_failure_)
            throw std::runtime_error("injected safety event publication failure");
#endif
        auto event = rinbo_msgs::msg::SafetyEventStamped();
        fill_header(event.header, now_time, safety_event_seq_++);
        event.source = "rinbo_tripod_rslip";
        event.severity = warning ? "WARN" : "ERROR";
        event.reason = reason;
        event.min_bus_voltage = power_snapshot_.received ? power_snapshot_.bus_voltage : 0.0f;
        event.max_current = power_snapshot_.received ? power_snapshot_.max_current : 0.0f;
        event.position_error = last_position_errors_;
        event.tau = tau_;
        event.ratio = current_ratio_;
        event.cycle_count = static_cast<uint32_t>(std::max(cycle_count_, 0));
        if(!warning && safety_recording_) safety_recording_->emit(reason, first_fault_phase_, tau_, current_ratio_, event.cycle_count, event.header.seq);
        safety_event_pub_->publish(event);
    }

    // Only observe after the motion command has been sent. Keep advisory
    // events distinct from ERROR, the stop latch and the fault snapshot.
    void observe_reverse_feedback(rclcpp::Time now) noexcept {
        for (int i=0; i<6; ++i) {
            auto& watch = reverse_feedback_[i];
            const auto& d = trace_debug_;
            if (disabled_legs_.contains(i) || (d.group_b_leg[i] && !d.group_b_active)) {
                watch = {};
                continue;
            }
            if (!watch.update(acquisition_.ns, d.actual_position[i], d.target_position[i],
                              d.target_velocity[i], d.limited_pwm[i])) continue;
            try {
                std::ostringstream out;
                out << std::setprecision(12)
                    << (file_cycle_.rows.empty() ? "TRIPOD_REVERSE_WARNING" : "CYCLE_REVERSE_WARNING")
                    << " leg=" << leg_name(i)
                    << " back=" << watch.peak-d.actual_position[i]
                    << " ms=" << (watch.last_ns-watch.peak_ns)*1e-6
                    << " ratio=" << d.ratio << " advance=" << d.target_position[i]-watch.peak_goal
                    << " actual=" << d.actual_position[i] << " pwm=" << d.limited_pwm[i]
                    << " source_seq=" << trace_source_.seq << " source_clock=" << trace_source_.frame_id
                    << " mode=warn_only";
                const auto reason=out.str();
                RCLCPP_WARN(get_logger(), "%s", reason.c_str());
                publish_safety_event(now, reason, true);
            } catch (...) {
                std::fprintf(stderr,"TRIPOD_REVERSE_LOG_FAILED leg=%s\n",leg_name(i));
            }
        }
    }

    void capture_stopping_reference() {
        stopping_positions_ = trace_ready_ ? trace_debug_.target_position : prev_positions_;
        stopping_velocities_ = trace_ready_ ? trace_debug_.target_velocity : std::array<float, 6>{};
        stopping_group_b_active_ = trace_ready_ && trace_debug_.group_b_active;
    }

    void prepare_trace(const rinbo_msgs::msg::MotorStateStamped& msg,
        rclcpp::Time now_time, State phase,
        const std::array<float, 6>& actual, const std::array<float, 6>& target,
        const std::array<float, 6>& target_velocity, const std::array<float, 6>& actual_velocity,
        const std::array<float, 6>& error, const std::array<float, 6>& raw_pwm,
        const std::array<float, 6>& capped_pwm, const std::array<float, 6>& slew_pwm,
        bool group_b_active, const std::array<bool, 6>& group_b_leg) {
        trace_ready_ = true;
        trace_state_ = phase;
        trace_source_ = msg.header;
        trace_raw_counts_ = {msg.l1.position, msg.l2.position, msg.l3.position,
                            msg.r1.position, msg.r2.position, msg.r3.position};
        trace_capped_pwm_ = capped_pwm;
        trace_candidate_pwm_ = slew_pwm;
        auto& d = trace_debug_;
        fill_header(d.header, now_time, controller_debug_seq_);
        d.controller_state = state_name(phase);
        d.tau = tau_; d.ratio = current_ratio_; d.cycle_count = cycle_count_;
        d.group_b_active = group_b_active; d.group_b_leg = group_b_leg;
        d.actual_position = actual; d.target_position = target;
        d.target_velocity = target_velocity; d.actual_velocity = actual_velocity;
        d.position_error = error; d.raw_pwm = raw_pwm; d.limited_pwm = slew_pwm;
        d.min_bus_voltage = power_snapshot_.received ? power_snapshot_.bus_voltage : 0;
        d.max_current = power_snapshot_.received ? power_snapshot_.max_current : 0;
    }

    // Formatting happens on another thread. The snapshot owns every value,
    // including the origin and error counters that can change on the next tick.
    struct TraceSample {
        rinbo_msgs::msg::ControllerDebugStamped debug{};
        builtin_interfaces::msg::Time source_stamp{};
        uint32_t source_seq;
        State trace_state;
        double startup_time, startup_duration, arrival, period, t_center, phase_offset_B;
        bool file, single_main;
        std::array<bool, 6> mask;
        SafetyConfig safety;
        rinbo_fsm::MotionEffort effort;
        std::array<float, 6> trace_raw_counts, initial_positions, home_offsets,
            control_velocity, trace_capped_pwm, trace_candidate_pwm;
        std::array<double, 6> saturation_seconds, slew_limited_seconds;
        std::array<int, 6> position_error_trip_counts;
        std::array<double, 6> position_error_since_s;
    };

    TraceSample trace_sample() const {
        return {trace_debug_, trace_source_.stamp, trace_source_.seq, trace_state_,
            startup_time_, startup_duration_, last_motor_state_time_.seconds(),
            file_cycle_.period, t_center_, phase_offset_B_, !file_cycle_.rows.empty(),
            single_main_, disabled_legs_.mask(), safety_, effort_, trace_raw_counts_,
            initial_positions_, home_offsets_, control_velocity_, trace_capped_pwm_,
            trace_candidate_pwm_, saturation_seconds_, slew_limited_seconds_,
            position_error_trip_counts_, position_error_since_s_};
    }

    std::string format_trace() const { return format_trace(trace_sample()); }

    static std::string format_trace(const TraceSample& f) {
        const auto& d = f.debug;
        std::ostringstream out;
        out << std::setprecision(12);
        const double frame_s = d.header.stamp.sec + d.header.stamp.nanosec*1e-9;
        const double source_s = f.source_stamp.sec + f.source_stamp.nanosec*1e-9;
        out << "frame_s=" << frame_s << " phase=" << state_name(f.trace_state)
            << " startup_s=" << f.startup_time << " tau=" << d.tau << " ratio=" << d.ratio
            << " group_b_active=" << d.group_b_active;
        if (f.file) {
            out << " trajectory=file cycle=" << d.cycle_count
                << " file_time_s=" << d.tau << " period_s=" << f.period;
        } else {
            out << " trajectory=" << (f.single_main ? "single" : "tripod")
                << " phase_A=" << d.tau-f.t_center << " phase_B=" << d.tau-f.t_center-f.phase_offset_B;
        }
        out << " source_seq=" << f.source_seq << " source_s=" << source_s
            << " arrival_s=" << f.arrival
            << " source_age_s=" << frame_s-source_s
            << " position_policy=" << (f.safety.stop_on_position_error ? "stop" : "warn_only")
            << " soft=" << f.safety.max_position_error_counts
            << " samples_required=" << f.safety.position_error_trip_samples
            << " seconds_required=" << f.safety.position_error_trip_seconds
            << " hard=" << rinbo_fsm::tripod::kHardPositionError;
        for (int i = 0; i < 6; ++i) {
            out << " | " << leg_name(i) << " group=" << (f.file ? 'F' : (d.group_b_leg[i] ? 'B' : 'A'))
                << " masked=" << f.mask[i]
                << " raw_counts=" << f.trace_raw_counts[i]
                << " origin_counts=" << f.initial_positions[i]
                << " home_counts=" << f.home_offsets[i]
                << " target_raw_counts=" << rinbo_fsm::tripod::position(i, d.target_position[i])
                << " target_counts=" << d.target_position[i]
                << " actual_counts=" << d.actual_position[i]
                << " signed_error=" << d.position_error[i]
                << " target_v=" << d.target_velocity[i] << " actual_v=" << d.actual_velocity[i]
                << " filtered_v=" << f.control_velocity[i]
                << " ff_pwm=" << f.effort.feedforward(d.target_velocity[i])
                << " pwm_raw=" << d.raw_pwm[i] << " pwm_capped=" << f.trace_capped_pwm[i]
                << " pwm_slew_candidate=" << f.trace_candidate_pwm[i]
                << " pwm_output=" << d.limited_pwm[i]
                << " command_dir=" << rinbo_fsm::tripod::direction(i, d.limited_pwm[i])
                << " saturation_s=" << f.saturation_seconds[i]
                << " slew_limited_s=" << f.slew_limited_seconds[i]
                << " guard_count=" << f.position_error_trip_counts[i]
                << " guard_s=" << (f.position_error_trip_counts[i] ?
                    frame_s-f.position_error_since_s[i] : 0);
        }
        return out.str();
    }

    // Only the background writer touches its cycle counter and the log sink.
    static void print_progress(const rclcpp::Logger& logger, const TraceSample& f,
                               uint64_t skipped, uint32_t& last_cycle) {
        const auto& d = f.debug;
        const auto& u = d.limited_pwm;
        if (f.trace_state == State::STARTUP) {
            RCLCPP_INFO(logger, "[STARTUP] %.2f/%.2f s | PWM: [%.0f, %.0f, %.0f, %.0f, %.0f, %.0f]",
                f.startup_time, f.startup_duration, u[0], u[1], u[2], u[3], u[4], u[5]);
        } else if (f.trace_state == State::RUNNING && !f.file) {
            if (d.cycle_count != last_cycle) {
                last_cycle = d.cycle_count;
                RCLCPP_INFO(logger, "=== New cycle: %u (ratio: %.2f) ===", last_cycle, d.ratio);
            }
            RCLCPP_INFO(logger, "tau: %.3f | ratio: %.2f | A: [%.0f, %.0f, %.0f] | B: [%.0f, %.0f, %.0f]%s",
                d.tau, d.ratio, u[3], u[1], u[5], u[0], u[4], u[2], d.group_b_active ? "" : " [B:wait]");
        } else if (f.trace_state == State::STOPPING) {
            RCLCPP_INFO(logger, "[STOPPING] ratio: %.2f | A: [%.0f, %.0f, %.0f] | B: [%.0f, %.0f, %.0f]",
                d.ratio, u[3], u[1], u[5], u[0], u[4], u[2]);
        }
        const auto entry = format_trace(f);
        RCLCPP_INFO(logger, "TRIPOD_TRACE %s display_skipped=%llu", entry.c_str(),
            static_cast<unsigned long long>(skipped));
    }

    void record_trace(bool fault) {
        if (!trace_ready_) {
            if (fault) std::fprintf(stderr, "TRIPOD_FAULT_FRAME unavailable: no calculated motion sample\n");
            return;
        }
        const double now_s = trace_debug_.header.stamp.sec + trace_debug_.header.stamp.nanosec*1e-9;
        if (fault) {
            for (size_t i = 0; i < history_size_; ++i) {
                const auto index = (history_next_ + trace_history_.size() - history_size_ + i) % trace_history_.size();
                const auto entry = format_trace(trace_history_[index]);
                std::fprintf(stderr, "TRIPOD_PREFAULT %s\n", entry.c_str());
            }
            const auto entry = format_trace();
            std::fprintf(stderr, "TRIPOD_FAULT_FRAME reason=%s observation_s=%.9f %s\n",
                safety_stop_reason_.c_str(), this->now().seconds(), entry.c_str());
            std::fflush(stderr);
        } else if (last_trace_sample_s_ < 0 || now_s-last_trace_sample_s_ >= .02) {
            auto& sample = trace_history_[history_next_];
            sample = trace_sample();
            history_next_ = (history_next_ + 1) % trace_history_.size();
            history_size_ = std::min(history_size_ + 1, trace_history_.size());
            last_trace_sample_s_ = now_s;
            if (last_trace_log_s_ < 0 || now_s-last_trace_log_s_ >= .1) {
                progress_.offer(sample);
                last_trace_log_s_ = now_s;
            }
        }
    }

    bool trigger_safety_stop(const std::string& reason) {
        const bool first_failure = state_ != State::SAFETY_STOP;
        if (first_failure) {
            progress_.cancel();
            first_fault_phase_=state_name(state_);
            for (auto& filter : velocity_filter_) filter.reset();
            acquisition_ = {};
            measurement_dt_ = 0;
        }
        state_ = State::SAFETY_STOP;
        if (first_failure) safety_stop_reason_ = reason;
        // ROS may already be shutting down. Publication failure must not skip
        // invalidating a previously completed calibration/standing receipt.
        try {
            publish_stop_command();
        } catch (const std::exception& error) {
            std::fprintf(stderr, "[FATAL] stop command publication failed: %s\n", error.what());
        } catch (...) {
            std::fprintf(stderr, "[FATAL] stop command publication failed\n");
        }
        if (first_failure) {
            // The triggering sample is prepared BEFORE guards. Stop is already
            // sent; the debug frame keeps requested effort but reports zero output.
            if (trace_ready_) {
                trace_debug_.safety_stopped = true;
                trace_debug_.safety_reason = safety_stop_reason_;
                trace_debug_.controller_state = "SAFETY_STOP";
                trace_debug_.limited_pwm.fill(0);
            }
            std::fprintf(stderr, "TRIPOD SAFETY STOP: %s\n", safety_stop_reason_.c_str());
            try {
                motion_session_.invalidate();
            } catch (const std::exception& error) {
                std::fprintf(stderr, "[FATAL] cannot invalidate stage receipts: %s\n", error.what());
            } catch (...) {
                std::fprintf(stderr, "[FATAL] cannot invalidate stage receipts\n");
            }
            try {
                record_trace(true);
                if (trace_ready_) controller_debug_pub_->publish(trace_debug_);
            } catch (const std::exception& error) {
                std::fprintf(stderr, "[FATAL] fault diagnostic publication failed: %s\n", error.what());
            } catch (...) {
                std::fprintf(stderr, "[FATAL] fault diagnostic publication failed\n");
            }
            try {
                publish_safety_event(this->now(), safety_stop_reason_);
            } catch (const std::exception& error) {
                std::fprintf(stderr, "[FATAL] safety event publication failed: %s\n", error.what());
            } catch (...) {
                std::fprintf(stderr, "[FATAL] safety event publication failed\n");
            }
        }
        return true;
    }

    bool check_power_safety(rclcpp::Time now_time) {
        if (const auto reason = power_policy_->violation(
                now_time.nanoseconds(), node_start_time_.nanoseconds())) {
            return trigger_safety_stop(*reason);
        }
        return false;
    }

    bool power_ready_for_output(rclcpp::Time now_time) {
        return power_policy_->ready_for_output(now_time.nanoseconds());
    }

    bool check_position_error_safety(const std::array<float, 6>& pos_errors, double now_s) {
        // Invalid values always stop, including attended warning-only mode.
        int warning_idx = -1;
        float warning_error = 0.0f;
        int worst_idx = -1;
        float worst_abs_error = 0.0f;
        for (int i = 0; i < 6; ++i) {
            if (disabled_legs_.contains(i)) {
                position_error_trip_counts_[i] = 0;
                continue;
            }
            const float error = std::fabs(pos_errors[i]);
            // Nonfinite feedback is never a finite tracking-error warning.
            // The historical finite hard limit is advisory in warning-only mode.
            if (!std::isfinite(error) || (safety_.stop_on_position_error &&
                error > rinbo_fsm::tripod::kHardPositionError)) {
                return trigger_safety_stop(std::string("hard position error: ") + leg_name(i) +
                    " counts=" + std::to_string(error) + " hard_limit=18000");
            }
            if (error > safety_.max_position_error_counts) {
                if (error > warning_error) { warning_idx = i; warning_error = error; }
                if (position_error_trip_counts_[i] == 0) position_error_since_s_[i] = now_s;
                position_error_trip_counts_[i] = std::min(
                    position_error_trip_counts_[i] + 1, safety_.position_error_trip_samples);
            } else {
                position_error_trip_counts_[i] = 0;
            }
            if (position_error_trip_counts_[i] >= safety_.position_error_trip_samples &&
                now_s - position_error_since_s_[i] >= safety_.position_error_trip_seconds &&
                error > worst_abs_error) {
                worst_abs_error = error;
                worst_idx = i;
            }
        }

        if (!safety_.stop_on_position_error) {
            if (warning_idx >= 0) {
                if (!position_warning_active_ || now_s - last_position_warning_s_ >= 1.0) {
                    RCLCPP_WARN(get_logger(),
                        "TRIPOD_POSITION_WARNING leg=%s signed_error=%.6f abs_error=%.6f warning_threshold=%.0f historical_hard=%.0f mode=warn_only action=continue",
                        leg_name(warning_idx), pos_errors[warning_idx], warning_error,
                        safety_.max_position_error_counts, rinbo_fsm::tripod::kHardPositionError);
                    last_position_warning_s_ = now_s;
                }
                position_warning_active_ = true;
            } else if (position_warning_active_) {
                RCLCPP_INFO(get_logger(), "TRIPOD_POSITION_RECOVERED mode=warn_only");
                position_warning_active_ = false;
            }
            return false;
        }

        if (worst_idx >= 0) {
            std::ostringstream reason;
            reason << "position error " << leg_name(worst_idx) << "=" << worst_abs_error
                   << " counts threshold=" << safety_.max_position_error_counts
                   << " duration=" << now_s - position_error_since_s_[worst_idx]
                   << "s required=" << safety_.position_error_trip_seconds
                   << "s errors=" << format_float_array(pos_errors);
            return trigger_safety_stop(reason.str());
        }

        return false;
    }

    void apply_pwm_slew_limit(std::array<float, 6>& pwms, double dt) {
        for (int i = 0; i < 6; ++i) {
            if (disabled_legs_.contains(i)) {
                pwms[i] = 0.0f;
                prev_command_pwms_[i] = 0.0f;
            }
        }
        if (!safety_.enabled || !safety_.enable_pwm_slew_limit) {
            prev_command_pwms_ = pwms;
            return;
        }

        const float step = safety_.pwm_slew_rate_per_sec * static_cast<float>(dt);
        for (int i = 0; i < 6; ++i) {
            if (disabled_legs_.contains(i)) {
                pwms[i] = 0.0f;
                prev_command_pwms_[i] = 0.0f;
                continue;
            }
            const float delta = pwms[i] - prev_command_pwms_[i];
            if (std::fabs(delta) > step) {
                pwms[i] = prev_command_pwms_[i] + std::copysign(step, delta);
            }
        }
        prev_command_pwms_ = pwms;
    }

    void update_previous_samples(const std::array<float, 6>& positions, rclcpp::Time now_time) {
        if (state_ == State::SAFETY_STOP) return;
        for (int i = 0; i < 6; i++) {
            prev_positions_[i] = positions[i];
        }
        prev_time_ = now_time;
    }

    bool accept_acquisition(const std::string& frame_id,rclcpp::Time now_time) {
        if (state_ == State::SAFETY_STOP) return false;
        if (!acquisition_.advance(frame_id, safety_.motor_state_stale_seconds, measurement_dt_) ||
            (initialized_ && (now_time-prev_time_).seconds()>safety_.motor_state_stale_seconds)) {
            trigger_safety_stop("invalid motor acquisition clock or stale motion sample");
            return false;
        }
        return true;
    }

    void state_callback(
        const rinbo_msgs::msg::MotorStateStamped::SharedPtr msg,
        const rclcpp::MessageInfo& message_info) {
        const auto input = motor_state_guard_->accept(msg->header, message_info);
        if (input.pending_startup) return;
        if (input.violation) {
            trigger_safety_stop(*input.violation);
            return;
        }
        const auto clock_type = this->get_clock()->get_clock_type();
        const rclcpp::Time arrival_time(input.observed_ns, clock_type);
        const rclcpp::Time now_time(input.validated_ns, clock_type);
        if (!motion_session_.accept_sensor(msg->header.frame_id)) {
            trigger_safety_stop("sensor feedback unavailable or session changed; repeat Calibration and Standing");
            return;
        }
        if (!input.fresh_at_validation(safety_.motor_state_stale_seconds)) {
            trigger_safety_stop(
                "/motor/state became stale during publisher validation");
            return;
        }
        // Enforce the existing watchdog even when a queued sample runs
        // before the delayed 50 ms timer. Never integrate across that hole.
        if (state_ == State::SAFETY_STOP) {
            publish_stop_command();
            return;
        }
        if (motor_state_received_ && (arrival_time < last_motor_state_time_ ||
                (arrival_time-last_motor_state_time_).seconds() > safety_.motor_state_stale_seconds)) {
            trigger_safety_stop("/motor/state stale or clock rollback before next callback");
            return;
        }
        last_motor_state_time_ = arrival_time;
        motor_state_received_ = true;
        
        // 檢查 shutdown 信號
        if (g_shutdown_requested && state_ != State::STOPPING && state_ != State::SAFETY_STOP) {
            capture_stopping_reference();
            state_ = State::STOPPING;
            stopping_start_time_ = now_time;
            stopping_start_ratio_ = current_ratio_;
            stopping_started_ = true;
            RCLCPP_INFO(this->get_logger(), "=== Shutdown requested, slowing down... ===");
        }
        
        if (fully_stopped_) {
            rclcpp::shutdown();
            return;
        }
        
        // 6 隻腳的 encoder
        std::array<float, 6> positions = {
            static_cast<float>(rinbo_fsm::tripod::position(0, msg->l1.position)),
            static_cast<float>(rinbo_fsm::tripod::position(1, msg->l2.position)),
            static_cast<float>(rinbo_fsm::tripod::position(2, msg->l3.position)),
            static_cast<float>(rinbo_fsm::tripod::position(3, msg->r1.position)),
            static_cast<float>(rinbo_fsm::tripod::position(4, msg->r2.position)),
            static_cast<float>(rinbo_fsm::tripod::position(5, msg->r3.position))
        };
        
        for (int i = 0; i < 6; ++i) {
            if (!disabled_legs_.contains(i) && !std::isfinite(positions[i])) {
                trigger_safety_stop(std::string("invalid motor position: ") + leg_name(i));
                return;
            }
        }

        if (const auto reason = motor_handshake_->violation()) {
            trigger_safety_stop(*reason);
            update_previous_samples(positions, now_time);
            return;
        }
        if (!motor_handshake_->ready_for_output()) {
            const auto reason = motor_handshake_->waiting_reason();
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *this->get_clock(), 1000,
                "Motor output remains disabled: %s", reason.c_str());
            update_previous_samples(positions, now_time);
            return;
        }

        if (check_power_safety(now_time)) {
            update_previous_samples(positions, now_time);
            return;
        }

        if (!power_ready_for_output(now_time)) {
            publish_stop_command();
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "Waiting for valid in-range /power/state; output remains disabled");
            update_previous_samples(positions, now_time);
            return;
        }

        if (!motor_handshake_->active_output_confirmed()) {
            auto probe = rinbo_msgs::msg::MotorCmdStamped();
            set_servo_hold_targets(probe, *msg);
            probe.servo_control_mode = 2;
            const uint32_t probe_sequence = publish_motor_command(
                probe, motor_handshake_->active_probe_frame_id());
            if (!motor_handshake_->mark_active_command_published(probe_sequence)) {
                trigger_safety_stop("motor arbiter refused the first active hold command");
                update_previous_samples(positions, now_time);
                return;
            }
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *this->get_clock(), 1000,
                "Motion remains paused: waiting for correlated /rinbo/motor_active_ack");
            update_previous_samples(positions, now_time);
            return;
        }
        
        if (!accept_acquisition(msg->header.frame_id,now_time)) return;
        if (!initialized_) {
            start_time_ = now_time;
            prev_time_ = now_time;
            cycle_count_ = 0;
            tau_ = 0.0;
            startup_time_ = 0.0;
            
            for (int i = 0; i < 6; i++) {
                prev_positions_[i] = positions[i];
                initial_positions_[i] = positions[i];
            }
            
            initialized_ = true;
            RCLCPP_INFO(this->get_logger(), "Initialized!");
            RCLCPP_INFO(this->get_logger(), "  L1-L3: [%.0f, %.0f, %.0f]", 
                        positions[0], positions[1], positions[2]);
            RCLCPP_INFO(this->get_logger(), "  R1-R3: [%.0f, %.0f, %.0f]", 
                        positions[3], positions[4], positions[5]);
            return;
        }
        
        handle_motion_sample(msg, positions, now_time);
    }

    // Called only after production input and arbiter guards pass. Tests invoke
    // this body directly with samples in an isolated localhost ROS domain.
    void handle_motion_sample(const rinbo_msgs::msg::MotorStateStamped::SharedPtr& msg,
                              const std::array<float, 6>& positions,
                              rclcpp::Time now_time) {
        const bool grouped = !single_main_ && file_cycle_.rows.empty();
        const std::array<bool, 6> is_group_b = {grouped, false, grouped, false, grouped, false};
        double dt = (now_time - prev_time_).seconds();
        if (!std::isfinite(dt) || dt <= 0) {
            trigger_safety_stop("non-positive motion sample interval");
            return;
        }
        const State sample_state = state_;
        // The gait keeps its original clock. Only the derivative uses acquisition time.
        const double sample_dt = measurement_dt_ > 0 ? measurement_dt_ : dt;

        std::array<float, 6> actual_velocities {};
        for (int i = 0; i < 6; i++) {
            actual_velocities[i] = (positions[i] - prev_positions_[i]) / sample_dt;
            if (disabled_legs_.contains(i)) actual_velocities[i] = 0.0f;
            control_velocity_[i] = velocity_filter_[i].update(
                actual_velocities[i], sample_dt, velocity_filter_time_constant_s_);
        }
        
        std::array<float, 6> pwms {};
        std::array<float, 6> raw_pwms {};
        std::array<float, 6> target_positions = positions;
        std::array<float, 6> target_velocities {};
        std::array<float, 6> pos_errors {};
        bool group_b_active = true;
        bool startup_completed = false;
        
        switch (state_) {
            case State::STARTUP: {
                startup_time_ += dt;
                
                for (int i = 0; i < 6; i++) {
                    if (disabled_legs_.contains(i)) {
                        target_positions[i] = positions[i];
                        target_velocities[i] = 0.0f;
                        pos_errors[i] = 0.0f;
                        pwms[i] = 0.0f;
                        continue;
                    }
                    const auto reference = rinbo_fsm::tripod::startup(
                        startup_time_, startup_duration_, initial_positions_[i],
                        file_cycle_.rows.empty()?theta_home_*rad_to_counts_:file_cycle_.alignment(i));
                    const double target_pos = reference.position;
                    const double target_vel = reference.velocity;

                    float pos_error = target_pos - positions[i];

                    target_positions[i] = static_cast<float>(target_pos);
                    target_velocities[i] = static_cast<float>(target_vel);
                    pos_errors[i] = pos_error;
                    
                    float pwm = effort_.command(pos_error, target_vel, control_velocity_[i]);
                    raw_pwms[i] = pwm;
                    pwms[i] = std::clamp(pwm, -max_pwm_, max_pwm_);
                }
                
                // 啟動完成，進入 RUNNING
                bool startup_aligned = true;
                for (int i = 0; i < 6; ++i) {
                    if (disabled_legs_.contains(i)) continue;
                    if (!file_cycle_.rows.empty() && std::fabs(pos_errors[i]) > file_alignment_tolerance_) {
                        startup_aligned = false;
                        if (startup_time_ >= startup_duration_ + file_alignment_timeout_) {
                            trigger_safety_stop(std::string("mixed606 alignment timeout: ") + leg_name(i));
                            update_previous_samples(positions, now_time);
                            return;
                        }
                    }
                    startup_aligned = startup_aligned && std::isfinite(pos_errors[i]) &&
                        (!safety_.stop_on_position_error ||
                         std::fabs(pos_errors[i]) <= safety_.max_position_error_counts);
                }
                // Warning-only position errors must not become a hidden
                // STARTUP interlock. Invalid references still fail below.
                // The endpoint is at rest. As in GitHub ddcbce9, the gait
                // origin is the measured position, without resetting encoders
                // or wrapping away whole revolutions. The boundary trace still
                // contains the startup target/error for diagnosis and guards.
                if (startup_time_ >= startup_duration_ && startup_aligned) {
                    state_ = State::RUNNING;
                    startup_completed = true;
                    tau_ = file_cycle_.rows.empty() ? t_center_ : 0.;
                    current_ratio_ = start_ratio_;
                    
                    for (int i = 0; i < 6; i++) {
                        if (disabled_legs_.contains(i)) continue;
                        rebase_gait_home(i, positions[i], target_positions[i], "STARTUP_TO_RUNNING");
                    }
                    
                }
                
                break;
            }
            
            case State::RUNNING: {
                if (!file_cycle_.rows.empty()) {
                    playback_elapsed_ += dt;
                    // Linear rate ramp after rest-to-rest Standing alignment.
                    const double ramp = startup_duration_;
                    const double t = playback_elapsed_;
                    const double rate = file_cycle_.speed * std::min(1., t/ramp);
                    tau_ = file_cycle_.speed * (t<ramp ? t*t/(2*ramp) : t-ramp/2);
                    current_ratio_ = 1./rate;
                    cycle_count_ = static_cast<int>(std::min(std::floor(tau_ / file_cycle_.period),
                        static_cast<double>(std::numeric_limits<int>::max())));
                    group_b_started_ = group_b_active = true;
                    for (int i=0;i<6;++i) {
                        if (disabled_legs_.contains(i)) continue;
                        const auto ref=file_cycle_.sample(i,tau_,rate,initial_positions_[i]);
                        target_positions[i]=ref.position;
                        target_velocities[i]=ref.velocity;
                        pos_errors[i]=target_positions[i]-positions[i];
                        raw_pwms[i]=effort_.command(pos_errors[i],ref.velocity,control_velocity_[i]);
                        pwms[i]=std::clamp(raw_pwms[i],-max_pwm_,max_pwm_);
                    }
                    break;
                }
                // ratio_step retains its historic nominal 1 kHz units, but
                // scheduling jitter must not change the acceleration rate.
                current_ratio_ = std::max(target_ratio_,
                    current_ratio_ + ratio_step_ * dt / 0.001);

                double d_tau = dt / current_ratio_;
                tau_ += d_tau;
                
                int n = static_cast<int>(std::floor(tau_ / period_));
                
                // Group B 啟動
                group_b_active = single_main_ || (tau_ >= t_center_ + phase_offset_B_);
                
                if (group_b_active && !group_b_started_) {
                    // Waiting Group B is disabled and may have moved. Restore
                    // the original one-time measured-position origin at launch.
                    for (int i = 0; i < 6; ++i)
                        if (is_group_b[i] && !disabled_legs_.contains(i))
                            rebase_gait_home(i, positions[i], home_offsets_[i], "GROUP_B_START");
                    group_b_started_ = true;
                    RCLCPP_INFO(this->get_logger(), "=== Group B started! ===");
                }
                
                if (n > cycle_count_) {
                    cycle_count_ = n;
                }
                
                // 計算 PWM
                for (int i = 0; i < 6; i++) {
                    if (disabled_legs_.contains(i)) {
                        pwms[i] = 0.0f;
                        target_positions[i] = positions[i];
                        target_velocities[i] = 0.0f;
                        pos_errors[i] = 0.0f;
                        continue;
                    }
                    if (is_group_b[i] && !group_b_active) {
                        pwms[i] = 0.0f;
                        target_positions[i] = home_offsets_[i];
                        target_velocities[i] = 0.0f;
                        pos_errors[i] = home_offsets_[i] - positions[i];
                        prev_command_pwms_[i] = 0.0f;
                        continue;
                    }
                    
                    double tau_for_calc = is_group_b[i] ? (tau_ - phase_offset_B_) : tau_;
                    
                    double target_rad, target_vel_rad;
                    compute_group_reference(tau_for_calc, target_rad, target_vel_rad);
                    
                    float target = home_offsets_[i] + target_rad * rad_to_counts_;
                    float target_vel = target_vel_rad * rad_to_counts_;
                    target_positions[i] = target;
                    target_velocities[i] = target_vel;
                    float pos_error = target - positions[i];

                    pos_errors[i] = pos_error;
                    
                    float pwm = effort_.command(pos_error, target_vel, control_velocity_[i]);
                    raw_pwms[i] = pwm;
                    pwms[i] = std::clamp(pwm, -max_pwm_, max_pwm_);
                }
                auto pid_msg = std_msgs::msg::Float32MultiArray();
                pid_msg.data.resize(20);
                
                pid_msg.data[0] = static_cast<float>(tau_);
                pid_msg.data[1] = static_cast<float>(current_ratio_);
                
                for (int i = 0; i < 6; i++) {
                    if (disabled_legs_.contains(i)) {
                        pwms[i] = 0.0f;
                        target_positions[i] = positions[i];
                        target_velocities[i] = 0.0f;
                        pos_errors[i] = 0.0f;
                        continue;
                    }
                    pid_msg.data[2 + i] = target_positions[i];
                    pid_msg.data[8 + i] = target_velocities[i];
                    pid_msg.data[14 + i] = pwms[i];
                }
                
                pid_data_pub_->publish(pid_msg);
                
                break;
            }
            
            case State::STOPPING: {
                if (!stopping_started_) {
                    capture_stopping_reference();
                    stopping_start_time_ = now_time;
                    stopping_start_ratio_ = current_ratio_;
                    stopping_started_ = true;
                }
                const double stop_elapsed =
                    (now_time - stopping_start_time_).seconds();
                if (stop_elapsed > shutdown_timeout_s_) {
                    trigger_safety_stop("controlled shutdown timeout");
                    update_previous_samples(positions, now_time);
                    return;
                }

                if (stop_elapsed >= shutdown_slowdown_duration_s_) {
                    
                    auto cmd = rinbo_msgs::msg::MotorCmdStamped();
                    cmd.l1.enable = false;
                    cmd.l2.enable = false;
                    cmd.l3.enable = false;
                    cmd.r1.enable = false;
                    cmd.r2.enable = false;
                    cmd.r3.enable = false;
                    cmd.servo_control_mode =
                        static_cast<uint32_t>(stop_servo_control_mode_);
                    if (cmd.servo_control_mode == 2U) {
                        set_servo_hold_targets(cmd, *msg);
                    }
                    publish_motor_command(cmd);
                    prev_command_pwms_.fill(0.0f);
                    
                    fully_stopped_ = true;
                    RCLCPP_INFO(this->get_logger(), "=== Fully stopped ===");
                    rclcpp::shutdown();
                    return;
                }

                group_b_active = stopping_group_b_active_;
                for (int i = 0; i < 6; ++i) {
                    if (disabled_legs_.contains(i)) continue;
                    const auto reference = rinbo_fsm::tripod::brake(stop_elapsed,
                        shutdown_slowdown_duration_s_,
                        {stopping_positions_[i], stopping_velocities_[i]});
                    target_positions[i] = reference.position;
                    target_velocities[i] = reference.velocity;
                    pos_errors[i] = target_positions[i] - positions[i];
                    if (is_group_b[i] && !group_b_active) continue;
                    raw_pwms[i] = effort_.command(pos_errors[i], reference.velocity,
                                                 control_velocity_[i]);
                    pwms[i] = std::clamp(raw_pwms[i], -max_pwm_, max_pwm_);
                }

                break;
            }

            case State::SAFETY_STOP: {
                publish_stop_command();
                update_previous_samples(positions, now_time);
                return;
            }
        }

        last_position_errors_ = pos_errors;
        const auto capped_pwms = pwms;
        apply_pwm_slew_limit(pwms, dt);
        // Disabled waiting legs must not accumulate a hidden slew command.
        for (int i = 0; i < 6; ++i) {
            if (disabled_legs_.contains(i) ||
                (sample_state != State::STARTUP && is_group_b[i] && !group_b_active)) {
                pwms[i] = 0; prev_command_pwms_[i] = 0;
            }
            saturation_seconds_[i] = std::fabs(raw_pwms[i]) >= max_pwm_
                ? saturation_seconds_[i] + dt : 0;
            slew_limited_seconds_[i] = std::fabs(capped_pwms[i] - pwms[i]) > 1e-5f
                ? slew_limited_seconds_[i] + dt : 0;
        }
        prepare_trace(*msg, now_time, sample_state, positions, target_positions,
            target_velocities, actual_velocities, pos_errors, raw_pwms, capped_pwms,
            pwms, group_b_active, is_group_b);
        if (check_position_error_safety(pos_errors, now_time.seconds())) {
            update_previous_samples(positions, now_time);
            return;
        }
        for (int i = 0; i < 6; ++i) {
            if (disabled_legs_.contains(i)) continue;
            if (!std::isfinite(raw_pwms[i]) || !std::isfinite(actual_velocities[i]) ||
                !std::isfinite(target_positions[i]) || !std::isfinite(target_velocities[i])) {
                trigger_safety_stop(std::string("invalid trajectory or velocity: ") + leg_name(i));
                update_previous_samples(positions, now_time);
                return;
            }
        }
        // The final startup sample can already have changed state_. Record
        // the phase that produced the command, just like the fault trace.
        controller_debug_pub_->publish(trace_debug_);
        ++controller_debug_seq_;
        record_trace(false);

        // 發送命令
        auto cmd = rinbo_msgs::msg::MotorCmdStamped();
        
        bool all_enabled = (state_ == State::STARTUP);
        
        cmd.l1.enable = all_enabled || group_b_active;
        cmd.l1.direction = rinbo_fsm::tripod::direction(0, pwms[0]);
        cmd.l1.voltage = std::fabs(pwms[0]);
        cmd.l1.state = 1;
        cmd.l1.reset_position = false;
        
        cmd.l2.enable = true;
        cmd.l2.direction = rinbo_fsm::tripod::direction(1, pwms[1]);
        cmd.l2.voltage = std::fabs(pwms[1]);
        cmd.l2.state = 1;
        cmd.l2.reset_position = false;
        
        cmd.l3.enable = all_enabled || group_b_active;
        cmd.l3.direction = rinbo_fsm::tripod::direction(2, pwms[2]);
        cmd.l3.voltage = std::fabs(pwms[2]);
        cmd.l3.state = 1;
        cmd.l3.reset_position = false;
        
        cmd.r1.enable = true;
        cmd.r1.direction = rinbo_fsm::tripod::direction(3, pwms[3]);
        cmd.r1.voltage = std::fabs(pwms[3]);
        cmd.r1.state = 1;
        cmd.r1.reset_position = false;
        
        cmd.r2.enable = all_enabled || group_b_active;
        cmd.r2.direction = rinbo_fsm::tripod::direction(4, pwms[4]);
        cmd.r2.voltage = std::fabs(pwms[4]);
        cmd.r2.state = 1;
        cmd.r2.reset_position = false;
        
        cmd.r3.enable = true;
        cmd.r3.direction = rinbo_fsm::tripod::direction(5, pwms[5]);
        cmd.r3.voltage = std::fabs(pwms[5]);
        cmd.r3.state = 1;
        cmd.r3.reset_position = false;
        
        set_servos(cmd, *msg);
        cmd.servo_control_mode = 2;
        
        publish_motor_command(cmd);
        if (sample_state == State::RUNNING)
            observe_reverse_feedback(now_time);
        if (startup_completed) {
            RCLCPP_INFO(this->get_logger(), "=== Startup done, entering RUNNING ===");
            RCLCPP_INFO(this->get_logger(), "Starting from tau = %.6f (Standing)", tau_);
        }
        
        update_previous_samples(positions, now_time);
    }

    void rebase_gait_home(int leg, float actual, float previous_target, const char* transition) {
        home_offsets_[leg] = actual - theta_start_rslip_ * rad_to_counts_;
        RCLCPP_INFO(get_logger(),
            "TRIPOD_REBASE transition=%s leg=%s actual_counts=%.9g previous_target_counts=%.9g residual_counts=%.9g new_home_counts=%.9g tau=%.12g ratio=%.12g",
            transition, leg_name(leg), static_cast<double>(actual),
            static_cast<double>(previous_target), static_cast<double>(previous_target-actual),
            static_cast<double>(home_offsets_[leg]), tau_, current_ratio_);
    }

    void set_servos(rinbo_msgs::msg::MotorCmdStamped& cmd,
                    const rinbo_msgs::msg::MotorStateStamped& state) {
        (void)state;
        const auto target = [&](int index) {
            return servo_targets_[index];
        };
        cmd.sl1.position_encoder = target(0);
        cmd.sl2.position_encoder = target(1);
        cmd.sl3.position_encoder = target(2);
        cmd.sr1.position_encoder = target(3);
        cmd.sr2.position_encoder = target(4);
        cmd.sr3.position_encoder = target(5);
    }

    void set_servo_hold_targets(
        rinbo_msgs::msg::MotorCmdStamped& cmd,
        const rinbo_msgs::msg::MotorStateStamped& state) {
        const std::array<uint32_t, 6> current_positions = {
            state.sl1.position_encoder, state.sl2.position_encoder,
            state.sl3.position_encoder, state.sr1.position_encoder,
            state.sr2.position_encoder, state.sr3.position_encoder};
        const auto target = [&](int index) {
            // A disconnected encoder can report UINT32 sentinels. This valid
            // neutral target is still actionable on a connected servo: the
            // protocol has no per-servo disable. Isolation must be physical.
            return !single_main_ && disabled_legs_.contains(index)
                ? servo_targets_[index] : current_positions[index];
        };
        cmd.sl1.position_encoder = target(0);
        cmd.sl2.position_encoder = target(1);
        cmd.sl3.position_encoder = target(2);
        cmd.sr1.position_encoder = target(3);
        cmd.sr2.position_encoder = target(4);
        cmd.sr3.position_encoder = target(5);
    }

    void handshake_timer_callback() {
        if (fully_stopped_ || state_ == State::SAFETY_STOP) return;
        if (const auto reason = motor_handshake_->violation()) {
            trigger_safety_stop(*reason);
            return;
        }
        if (motor_handshake_->mark_rearm_command_about_to_publish()) {
            const uint32_t sequence = publish_stop_command(
                motor_handshake_->rearm_frame_id());
            if (!motor_handshake_->record_rearm_command_published(sequence)) {
                trigger_safety_stop("failed to record disabled rearm command sequence");
            }
        }
    }

    void watchdog_callback() {
        if (fully_stopped_) {
            publish_stop_command();
            rclcpp::shutdown();
            return;
        }
        if (state_ == State::SAFETY_STOP) {
            publish_stop_command();
            if (g_shutdown_requested) {
                // A failed action stays failed, but must honor the operator's
                // exit request. No motor-state callback is needed to exit.
                fully_stopped_ = true;
                RCLCPP_INFO(this->get_logger(), "Safety-stopped Tripod: shutdown requested, exiting failed action");
                rclcpp::shutdown();
            }
            return;
        }
        if (const auto reason = motor_handshake_->violation()) {
            trigger_safety_stop(*reason);
            return;
        }
        const auto now_time = this->now();
        if (!motor_handshake_->ready_for_output()) {
            if (g_shutdown_requested) {
                publish_stop_command();
                fully_stopped_ = true;
                rclcpp::shutdown();
            }
            return;
        }
        if (motor_state_received_) {
            if (const auto reason = motor_state_guard_->publisher_violation()) {
                trigger_safety_stop(*reason);
                return;
            }
        }
        if (power_snapshot_.received) {
            if (const auto reason = power_state_guard_->publisher_violation()) {
                trigger_safety_stop(*reason);
                return;
            }
        }
        if (g_shutdown_requested && state_ != State::STOPPING) {
            capture_stopping_reference();
            state_ = State::STOPPING;
            stopping_start_time_ = now_time;
            stopping_start_ratio_ = current_ratio_;
            stopping_started_ = true;
            RCLCPP_INFO(this->get_logger(), "=== Shutdown requested, slowing down... ===");
        }
        if (state_ == State::STOPPING && stopping_started_ &&
            (now_time - stopping_start_time_).seconds() > shutdown_timeout_s_) {
            trigger_safety_stop("controlled shutdown timeout");
            return;
        }
        if (motor_state_clock_rollback_detected_ || now_time < node_start_time_ ||
            (motor_state_received_ && now_time < last_motor_state_time_)) {
            trigger_safety_stop("motor-state safety clock moved backward");
            return;
        }
        if (check_power_safety(now_time)) {
            return;
        }
        if (!motor_state_received_) {
            if ((now_time - node_start_time_).seconds() > safety_.motor_state_required_after_seconds) {
                trigger_safety_stop("no /motor/state received");
            }
            return;
        }
        const double age = (now_time - last_motor_state_time_).seconds();
        if (age > safety_.motor_state_stale_seconds) {
            trigger_safety_stop("/motor/state stale for " + std::to_string(age) + "s");
        }
    }

    void estop_callback(const std_msgs::msg::Bool::SharedPtr msg) {
        if (msg->data) {
            trigger_safety_stop("software /estop asserted");
        }
    }

    bool position_warning_active_ = false;
    double last_position_warning_s_ = -1;
    double reference_peak_pwm_ = 0, reference_peak_slew_ = 0;
    std::array<float, 6> stopping_positions_{}, stopping_velocities_{};
    bool stopping_group_b_active_ = false;
    std::array<double, 6> saturation_seconds_{}, slew_limited_seconds_{};
    rinbo_msgs::msg::ControllerDebugStamped trace_debug_{};
    std::array<float, 6> trace_raw_counts_{}, trace_capped_pwm_{}, trace_candidate_pwm_{};
    rinbo_msgs::msg::Header trace_source_{};
    State trace_state_ = State::STARTUP;
    bool trace_ready_ = false;
    double last_trace_sample_s_ = -1, last_trace_log_s_ = -1;
    std::array<TraceSample, 100> trace_history_{};
    size_t history_next_ = 0, history_size_ = 0;
    rinbo_fsm::LatestProgress<TraceSample> progress_{
        [logger = get_logger(), cycle = uint32_t{0}](const TraceSample& sample, uint64_t skipped) mutable {
            print_progress(logger, sample, skipped, cycle);
        }};

    std::array<rinbo_fsm::ControlVelocity, 6> velocity_filter_{};
    double velocity_filter_time_constant_s_ = 0.005;
    std::array<float, 6> control_velocity_{};
    rinbo_fsm::MotionEffort effort_;
    float max_pwm_;
    
    std::vector<double> poly_matlab_;  
    std::vector<double> poly_; 
    
    double t_stance_;
    double t_flight_;
    double period_;
    double phase_offset_B_;
    double br_;
    double rad_to_counts_;
    
    double t_center_;  // poly(t) = 0 的時間點
    double theta_dot_center_;  // Standing 時的速度
    
    double theta_LO_, theta_TD_;
    double theta_dot_LO_, theta_dot_TD_;
    double w_top_, a1_, a2_;
    
    double theta_start_rslip_;
    double theta_home_;
    double startup_duration_;
    double startup_time_;
    
    std::array<uint32_t, 6> servo_targets_;
    
    double tau_;
    double current_ratio_;
    double target_ratio_;
    double ratio_step_;
    double slowdown_step_;
    double shutdown_slowdown_duration_s_;
    double shutdown_timeout_s_;
    double stopping_start_ratio_ = 0.0;
    double start_ratio_;
    int stop_servo_control_mode_;
    
    State state_;
    bool group_b_started_;
    bool fully_stopped_;
    bool stopping_started_ = false;
    
    std::array<float, 6> initial_positions_;
    std::array<float, 6> home_offsets_;
    std::array<float, 6> prev_positions_;
    std::array<float, 6> prev_command_pwms_;
    SafetyConfig safety_;
    PowerSnapshot power_snapshot_;
    std::unique_ptr<rinbo_fsm::TripodPowerPolicy> power_policy_;
    std::array<int, 6> position_error_trip_counts_ {};
    std::array<double, 6> position_error_since_s_ {};
    rinbo_config::MotionSession& motion_session_;
    rinbo_fsm::DisabledLegs disabled_legs_;
    rinbo_fsm::FileCycle file_cycle_;
    double file_alignment_tolerance_ = 0;
    double file_alignment_timeout_ = 0;
    bool single_main_=false;
    double playback_elapsed_=0;
    std::string safety_stop_reason_;
#ifdef RINBO_FSM_OFFLINE_TEST
    bool simulate_stop_publication_failure_ = false;
    bool simulate_event_publication_failure_ = false;
#endif
    int cycle_count_;
    rclcpp::Time start_time_;
    std::array<rinbo_fsm::tripod::ReverseFeedback,6> reverse_feedback_{};
    rinbo_fsm::AcquisitionClock acquisition_;
    double measurement_dt_ = 0;
    rclcpp::Time prev_time_;
    rclcpp::Time node_start_time_;
    rclcpp::Time last_motor_state_time_;
    rclcpp::Time stopping_start_time_;
    bool motor_state_received_ = false;
    bool motor_state_clock_rollback_detected_ = false;
    uint32_t motor_command_seq_ = 0;
    int64_t last_motor_command_stamp_ns_ = 0;
    
    bool initialized_;
    
    rclcpp::Publisher<rinbo_msgs::msg::MotorCmdStamped>::SharedPtr cmd_pub_;
    std::unique_ptr<rinbo_fsm::MotorArbiterHandshake> motor_handshake_;
    std::unique_ptr<rinbo_fsm::RosInputGuard> motor_state_guard_;
    std::unique_ptr<rinbo_fsm::SafetyRecording> safety_recording_;
    std::unique_ptr<rinbo_fsm::RosInputGuard> power_state_guard_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr pid_data_pub_;
    rclcpp::Publisher<rinbo_msgs::msg::ControllerDebugStamped>::SharedPtr controller_debug_pub_;
    rclcpp::Publisher<rinbo_msgs::msg::SafetyEventStamped>::SharedPtr safety_event_pub_;
    rclcpp::Subscription<rinbo_msgs::msg::MotorStateStamped>::SharedPtr state_sub_;
    rclcpp::Subscription<rinbo_msgs::msg::PowerStateStamped>::SharedPtr power_state_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
    rclcpp::TimerBase::SharedPtr watchdog_timer_;
    rclcpp::TimerBase::SharedPtr handshake_timer_;
    std::array<float, 6> last_position_errors_ {};
    uint32_t controller_debug_seq_ = 0;
    uint32_t safety_event_seq_ = 0;
};

#ifndef RINBO_FSM_OFFLINE_TEST
int main(int argc, char* argv[]) {
    if(argc==2 && std::string(argv[1])=="--version") {
        std::puts("native-observer-v2-20260911 unique-bridge+passive-recorder safety-detail-v1");
        return 0;
    }
    try {
        std::string leg, plan;
        if (argc==3 && std::string(argv[1])=="--single-leg") { leg=argv[2]; if (leg.empty()) throw std::invalid_argument("Missing leg"); argc=1; }
        else if (argc==3 && std::string(argv[1])=="--cycle-plan") { plan=argv[2]; if (plan.empty()) throw std::invalid_argument("Missing cycle plan"); argc=1; }
        if (rinbo_config::check_config_cli(argc, argv, "rinbo_tripod_rslip")) return 0;
        rinbo_config::MotionSession session(rinbo_config::Stage::Tripod, argc, argv);
        session.config().print_status(std::cout, "rinbo_tripod_rslip");
        rclcpp::init(argc, argv);
        signal(SIGINT, signal_handler);
        auto cycle=plan.empty()?rinbo_fsm::FileCycle{}:rinbo_fsm::FileCycle::load(plan,session.config().hash());
        auto node = std::make_shared<PIDController>(session,leg,std::move(cycle));
        try {
            rclcpp::spin(node);
        } catch (const std::exception& error) {
            node->fail_closed(std::string("unhandled controller error: ") + error.what());
            throw;
        }
        const bool failed = node->failed();
        rclcpp::shutdown();
        return failed ? 2 : 0;
    } catch (const std::exception& error) {
        std::cerr << "[FATAL] Tripod: " << error.what() << std::endl;
        if (rclcpp::ok()) rclcpp::shutdown();
        return 1;
    }
}
#endif
