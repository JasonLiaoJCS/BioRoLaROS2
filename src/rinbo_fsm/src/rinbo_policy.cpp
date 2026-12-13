#include "main_encoder.hpp"
#include "motion_effort.hpp"
#include "control_velocity.hpp"
#include "policy_target.hpp"
#include "policy_worker.hpp"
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
#include <csignal>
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

class PolicyController : public rclcpp::Node {
    friend struct PolicyOfflineTestAccess;
public:
    PolicyController(rinbo_config::MotionSession& session, PolicyWorker& worker, const std::string& session_id,
                     const std::string& status_dir=policy_state_dir())
        : Node("rinbo_policy", policy_options(session.config())),
          session_(session), worker_(worker), session_id_(session_id), status_dir_(status_dir),
          disabled_(rinbo_fsm::DisabledLegs::load(*this)) {
        config_stamp_=std::filesystem::last_write_time(session.config().path());
        if(rinbo_config::RobotConfig::load(session.config().path()).hash()!=session.config().hash())
            throw std::runtime_error("configuration changed during policy construction");
#ifndef RINBO_FSM_OFFLINE_TEST
        rinbo_fsm::wait_for_bridge_inputs(*this, [] { return interrupted != 0; });
#endif
        cap_ = declare_parameter<double>("max_pwm", 3300.0);
        effort_ = rinbo_fsm::load_motion_effort(*this, {0.38,0.003,0.005});
        startup_s_ = declare_parameter<double>("startup_duration",8.0);
        brake_s_ = declare_parameter<double>("shutdown.slowdown_duration_s",2.0);
        slew_ = declare_parameter<bool>("safety.enable_pwm_slew_limit",false);
        slew_rate_ = declare_parameter<double>("safety.pwm_slew_rate_per_sec",250.0);
        stop_on_error_ = declare_parameter<bool>("safety.stop_on_position_error",true);
        error_limit_ = declare_parameter<double>("safety.max_position_error_counts",9000.0);
        error_samples_ = declare_parameter<int>("safety.position_error_trip_samples",10);
        error_duration_ = declare_parameter<double>("safety.position_error_trip_seconds",.5);
        velocity_filter_s_ = declare_parameter<double>("velocity_filter_time_constant_s", 0.005);
        if (!std::isfinite(velocity_filter_s_) || velocity_filter_s_ < 0.0)
            throw std::invalid_argument("velocity_filter_time_constant_s must be finite and >= 0");
        state_timeout_ = declare_parameter<double>("safety.motor_state_stale_seconds", 0.25);
        required_after_ = declare_parameter<double>("safety.motor_state_required_after_seconds", 2.0);
        rinbo_fsm::validate_tripod_pwm(cap_);
        rinbo_fsm::validate_motor_state_watchdog(state_timeout_, required_after_, "Policy");
        start_ros_ = now().seconds();
        previous_ros_ = start_ros_;
        power_ = std::make_unique<rinbo_fsm::RinboPowerGuard>(*this, disabled_.mask());
        motor_input_ = std::make_unique<rinbo_fsm::RosInputGuard>(*this, "/motor/state");
        power_input_ = std::make_unique<rinbo_fsm::RosInputGuard>(*this, "/power/state");
        command_ = create_publisher<rinbo_msgs::msg::MotorCmdStamped>("/motor/command", 10);
        status_ = create_publisher<std_msgs::msg::String>("/rinbo/policy/status", 1);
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
                power_received_ = true;
                power_->update(*m, input.observed_ns / 1e9);
                if (const auto why = power_->violation(input.validated_ns / 1e9, start_ros_)) stop(*why, true);
            });
        estop_sub_ = create_subscription<std_msgs::msg::Bool>("/estop", 10,
            [this](std_msgs::msg::Bool::SharedPtr m) { if (m->data) stop("/estop asserted", true); });
        timer_ = create_wall_timer(std::chrono::milliseconds(8), [this]() { tick(); });
        RCLCPP_WARN(get_logger(), "RIG ONLY: fixed negative-Y attitude; ABAD assumed fixed at Standing; relative main joint origin. No measured IMU/ABAD angle or ground qualification.");
        RCLCPP_INFO(get_logger(), "Native policy envelope: kp=%.4f kd=%.4f ff=%.4f PWM=%.0f filter=%.4fs startup=%.1fs; revision=%ld hash=%s", effort_.kp,effort_.kd,effort_.k_ff,cap_,velocity_filter_s_,startup_s_,session.config().revision(),session.config().hash().c_str());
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
                RCLCPP_ERROR(get_logger(), "POLICY SAFETY STOP: %s", reason.c_str());
                try { session_.invalidate(); }
                catch (const std::exception& e) { RCLCPP_ERROR(get_logger(), "Cannot invalidate receipts: %s", e.what()); }
            } else RCLCPP_INFO(get_logger(), "STOP: %s; disabling all main drives", reason.c_str());
        }
        publish_disabled();
        write_status();
    }
private:
    uint32_t publish(rinbo_msgs::msg::MotorCmdStamped cmd, const std::string& frame = "") {
        if (stopping_ || !handshake_->ready_for_output())
            cmd = rinbo_msgs::msg::MotorCmdStamped{};
        rinbo_fsm::enforce_disabled_leg_commands(cmd, disabled_);
        const bool active = cmd.l1.enable || cmd.l2.enable || cmd.l3.enable ||
                            cmd.r1.enable || cmd.r2.enable || cmd.r3.enable;
        // Graph queries can block. Recheck age at the actual output boundary,
        // rather than extending feedback freshness by time spent validating it.
        const auto at_output = Clock::now();
        if(active && std::filesystem::last_write_time(session_.config().path())!=config_stamp_) {
            stop("native configuration changed during RL",true);return seq_;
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
        const double dt = seconds(received, last_feedback_);
        servo_counts_={msg.sl1.position_encoder,msg.sl2.position_encoder,msg.sl3.position_encoder,
                       msg.sr1.position_encoder,msg.sr2.position_encoder,msg.sr3.position_encoder};
        for (size_t i = 0; i < 6; ++i) {
            if (!std::isfinite(raw[i])) { stop("nonfinite main encoder", true); return; }
            if (motor_received_) {
                if (dt <= 0 || dt > state_timeout_) { stop("motor feedback gap", true); return; }
                if(!disabled_.contains(i) && std::abs(raw[i]-position_[i]) >= rinbo_fsm::tripod::kCountsPerRevolution/2) {
                    stop("encoder reset/wrap or ambiguous half-turn sample jump",true);return;
                }
                const double v = (raw[i] - position_[i]) / dt;
                if (!std::isfinite(v)) { stop("invalid encoder velocity",true);return; }
                velocity_[i] = v;
                control_velocity_[i] = velocity_filter_[i].update(v, dt, velocity_filter_s_);
            }
            position_[i] = raw[i];
        }
        have_velocity_ = motor_received_;
        motor_received_ = true;
        last_feedback_ = received;
    }
    void write_status() {
        std::ostringstream out;
        const auto at=Clock::now();
        out << "{\"session\":\"" << session_id_ << "\",\"profile\":\"legacy56-rig-relative\","
            << "\"updated_s\":" << std::setprecision(17) << monotonic_s()
            << ",\"state\":\"" << (stopping_ ? (failed_ ? "fault" : "stopped") : braking_ ? "stopping" : moving_ ? "forward" : announced_ ? "ready" : "arming")
            << "\",\"policy_computing\":" << (!stopping_ && received_target_ && monotonic_s()-target_[1]<.1 ? "true" : "false")
            << ",\"motor_authority\":" << (!stopping_ && handshake_->active_output_confirmed() ? "true" : "false")
            << ",\"vx\":" << (stopping_ || braking_ ? 0 : target_[3])
            << ",\"command_age_s\":" << (target_[2]>0 ? monotonic_s()-target_[2] : -1)
            << ",\"clip_fraction\":" << target_[10] << ",\"max_pwm\":" << cap_;
        std::string value=out.str();
        value += ",\"first_fault\":\"";
        for(char c : (failed_ ? reason_ : std::string{})) {
            if(c=='\"' || c=='\\') value+='\\';
            if(static_cast<unsigned char>(c)>=32) value+=c;
        }
        value += "\"}";
        value.pop_back();value+=",\"abad_raw_counts\":[";
        for(int i=0;i<6;++i)value+=(i?",":"")+std::to_string(servo_counts_[i]);
        value+="]}";
        value.pop_back();
        const auto add_array=[&](const char* key,const std::array<double,6>& values) {
            value+=std::string(",\"")+key+"\":[";
            for(int i=0;i<6;++i)value+=(i?",":"")+std::to_string(values[i]);
            value+="]";
        };
        add_array("main_raw_counts",position_);add_array("target_counts",servo_.position);
        add_array("target_counts_s",servo_.velocity);add_array("pwm",stopping_ ? std::array<double,6>{}:servo_.pwm);
        add_array("policy_origin_raw_counts",origin_counts_);
        value+="}";
        const auto base=status_dir_+"/"+session_id_+".status.json";
        std::ofstream file(base+".tmp"); file<<value<<"\n";file.close();
        if(!file || std::rename((base+".tmp").c_str(),base.c_str()))
            throw std::runtime_error("cannot persist RL status");
        std_msgs::msg::String msg;msg.data=value;status_->publish(msg);
        RCLCPP_INFO(get_logger(),"POLICY TRACE %s",value.c_str());
        last_report_=at;
    }
    rinbo_msgs::msg::MotorCmdStamped output(const std::array<double,6>& pwm, bool servos) {
        rinbo_msgs::msg::MotorCmdStamped cmd;
        std::array<rinbo_msgs::msg::LegCmd*,6> legs{&cmd.l1,&cmd.l2,&cmd.l3,&cmd.r1,&cmd.r2,&cmd.r3};
        for(int i=0;i<6;++i) {
            legs[i]->enable=!disabled_.contains(i);
            // Both raw encoders have positive-count PWM direction=true. Native
            // Tripod's right-coordinate inversion cancels its PWM inversion.
            legs[i]->direction=pwm[i]>=0;
            legs[i]->voltage=std::abs(pwm[i]);
        }
        if(servos) {
            cmd.servo_control_mode=2;
            cmd.sl1.position_encoder=740;cmd.sl2.position_encoder=2565;cmd.sl3.position_encoder=3283;
            cmd.sr1.position_encoder=1944;cmd.sr2.position_encoder=2071;cmd.sr3.position_encoder=989;
        }
        rinbo_fsm::enforce_disabled_leg_commands(cmd,disabled_);
        return cmd;
    }
    void tick() {
        const auto t = Clock::now();
        const double dt = seconds(t, last_tick_);
        last_tick_ = t;
        if (stopping_) { publish_disabled(); return; }
        if (worker_.failed()) { stop("policy worker exited",true);return; }
        if (interrupted && !braking_) {
            if (!moving_) { stop("normal stop before forward",false);return; }
            braking_=true; brake_at_=t; brake_velocity_=servo_.velocity;
            RCLCPP_INFO(get_logger(),"POLICY STOPPING: native %.2fs braking, then disabled",brake_s_);
        }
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
            if (announced_) stop("power/feedback readiness lost during motion", true);
            else if (seconds(t, started_) > 30.0) stop("power/feedback readiness timeout (30s)", true);
            return;
        }
        if(!braking_) {
            // A bounded, nonblocking local channel. Validate echo against the
            // exact sequence AND source time this native owner actually sent.
            rinbo_fsm::policy::Target candidate;
            for(int n=0;n<16 && worker_.receive(candidate);++n) {
                rinbo_fsm::policy::validate(candidate,monotonic_s(),sent_);
                const auto seq=static_cast<uint64_t>(candidate[0]);
                if(candidate[0]<=target_[0] || sent_-seq>=sent_stamps_.size() ||
                    sent_stamps_[seq%sent_stamps_.size()]!=candidate[1])
                    throw std::runtime_error("policy sequence/source echo mismatch");
                target_=candidate;received_target_=true;
            }
            if(received_target_ && monotonic_s()-target_[1]>=.1) {stop("policy inference timeout",true);return;}
            rinbo_fsm::policy::Observation obs{};
            obs[0]=sent_+1;obs[1]=monotonic_s();
            std::copy(position_.begin(),position_.end(),obs.begin()+2);
            std::copy(control_velocity_.begin(),control_velocity_.end(),obs.begin()+8);
            if(worker_.send(obs)) {
                if(sent_==0)origin_counts_=position_;
                ++sent_;sent_stamps_[sent_%sent_stamps_.size()]=obs[1];
            }
            if(!received_target_) {
                publish_disabled();
                if(seconds(t,started_)>30)stop("policy startup timeout",true);
                return;
            }
            rinbo_fsm::policy::validate(target_,monotonic_s(),sent_);
        }
        if (!handshake_->active_output_confirmed()) {
            const auto seq = publish(output({},false), handshake_->active_probe_frame_id());
            if (!handshake_->mark_active_command_published(seq)) stop("cannot record active probe", true);
            return;
        }
        if (!announced_) {
            // Receipts alone do not prove the robot still occupies Standing.
            // Check actual native Standing coordinates before anchoring RL.
            const auto params=session_.config().parameters("rinbo_standing");
            double tolerance=1000;
            for(const auto& p:params) if(p.get_name()=="safety.position_tolerance_counts") tolerance=p.as_double();
            for(int i=0;i<6;++i) if(!disabled_.contains(i)) {
                const double standing_counts=(i<3?-1:1)*position_[i];
                if(std::abs(standing_counts-rinbo_fsm::kMainCountsPerTurn/2)>tolerance) {
                    stop("Standing pose no longer matches fresh feedback",true);return;
                }
            }
            servo_.reset(position_);announced_=true;
            RCLCPP_INFO(get_logger(),"POLICY READY: active output ACK confirmed; waiting for explicit forward command");
        }
        if (!braking_ && target_[3]==0) {
            if(moving_) { stop("explicit zero command",false);return; }
            servo_.reset(position_);publish(output({},false));
            if(seconds(t,last_report_)>=.1)write_status();
            return;
        }
        if(!moving_) {moving_=true;motion_start_=t;servo_.reset(position_);}
        std::array<double,6> velocity{};
        if(braking_) {
            const auto elapsed=seconds(t,brake_at_);
            if(elapsed>=brake_s_) {stop("normal RL stop completed",false);return;}
            for(int i=0;i<6;++i) velocity[i]=brake_velocity_[i]*(1-elapsed/brake_s_);
        } else {
            const double x=std::clamp(seconds(t,motion_start_)/startup_s_,0.,1.);
            const double ramp=x*x*x*(10+x*(-15+6*x));
            for(int i=0;i<6;++i) velocity[i]=target_[i+4]*ramp;
        }
        auto pwm=servo_.step(position_,control_velocity_,velocity,disabled_.mask(),effort_,cap_,dt,true,slew_,slew_rate_);
        for(int i=0;i<6;++i) if(!disabled_.contains(i)) {
            const double error=std::abs(servo_.position[i]-position_[i]);
            if(error>error_limit_) {
                if(error_counts_[i]++==0)error_since_[i]=t;
                if(stop_on_error_ && (error>rinbo_fsm::tripod::kHardPositionError ||
                    (error_counts_[i]>=error_samples_ && seconds(t,error_since_[i])>=error_duration_))) {
                    stop("policy tracking error",true);return;
                }
                if(!stop_on_error_ && seconds(t,last_warning_)>=1) {
                    RCLCPP_WARN(get_logger(),"POLICY_POSITION_WARNING native_leg=%d error=%.0f mode=warn_only",i,error);
                    last_warning_=t;
                }
            } else error_counts_[i]=0;
        }
        // Command/inference deadlines are checked again after all computation.
        if(!braking_)rinbo_fsm::policy::validate(target_,monotonic_s(),sent_);
        publish(output(pwm,true));
        if(seconds(t,last_report_)>=.1)write_status();
    }
    rinbo_config::MotionSession& session_;
    PolicyWorker& worker_;
    std::string session_id_,status_dir_;
    std::filesystem::file_time_type config_stamp_;
    std::array<uint32_t,6> servo_counts_{};
    double velocity_filter_s_=.005;
    rinbo_fsm::MotionEffort effort_;
    rinbo_fsm::DisabledLegs disabled_;
    double cap_,state_timeout_,required_after_,start_ros_,previous_ros_;
    double startup_s_=8,brake_s_=2,slew_rate_=250,error_limit_=9000,error_duration_=.5;
    int error_samples_=10;
    bool slew_=false,stop_on_error_=true;
    bool motor_received_=false,power_received_=false,have_velocity_=false;
    bool stopping_=false,failed_=false,braking_=false,moving_=false,announced_=false,received_target_=false;
    uint32_t seq_=0;int64_t last_stamp_=0;uint64_t sent_=0;
    std::string reason_;
    std::array<double,6> position_{},velocity_{},control_velocity_{},brake_velocity_{},origin_counts_{};
    std::array<rinbo_fsm::ControlVelocity,6> velocity_filter_{};
    std::array<double,32> sent_stamps_{};
    std::array<int,6> error_counts_{};
    std::array<Clock::time_point,6> error_since_{};
    rinbo_fsm::policy::Servo servo_;
    rinbo_fsm::policy::Target target_{};
    Clock::time_point started_=Clock::now(),last_tick_=started_,last_feedback_=started_;
    Clock::time_point motion_start_{},stop_at_{},last_report_{},brake_at_{},last_warning_{};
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
int main(int argc,char** argv) {
    try {
        if(argc==2 && std::string(argv[1])=="--version") {
            std::cout<<"native-policy-v1-20260911\n";return 0;
        }
        if(argc==2 && std::string(argv[1])=="--check-config") {
            rinbo_config::RobotConfig::load().print_status(std::cout,"rinbo_tripod_rslip");return 0;
        }
        if(argc!=3 || std::string(argv[1])!="--session" || !valid_policy_session(argv[2]))
            throw std::runtime_error("rinbo_policy --session 32_HEX_NATIVE_SESSION; use panel RLStart");
        rinbo_config::MotionSession session(rinbo_config::Stage::Policy);
        for(const auto& leg:session.config().disabled_legs())if(leg!="L3")
            throw std::runtime_error("masked ABAD physical isolation not established for "+leg);
        PolicyWorker worker(argv[2]);
        rclcpp::init(0,nullptr,rclcpp::InitOptions(),rclcpp::SignalHandlerOptions::None);
        std::signal(SIGINT,signal_handler);std::signal(SIGTERM,signal_handler);
        auto node=std::make_shared<PolicyController>(session,worker,argv[2]);
        rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(node);
        try {
            while(rclcpp::ok() && !node->finished()) {
                executor.spin_some(std::chrono::milliseconds(5));
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        } catch(const std::exception& e) {
            // Keep the native writer alive briefly to send disabled packets.
            for(int i=0;i<15;++i) {
                try{node->stop(e.what(),true);}catch(...){}
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
            throw;
        }
        const bool failed=node->failed();rclcpp::shutdown();return failed?1:0;
    } catch(const std::exception& e) {
        std::cerr<<"[FATAL] Policy: "<<e.what()<<'\n';
        if(rclcpp::ok())rclcpp::shutdown();return 1;
    }
}
#endif
