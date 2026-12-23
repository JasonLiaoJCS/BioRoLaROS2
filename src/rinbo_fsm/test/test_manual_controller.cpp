#define RINBO_FSM_OFFLINE_TEST
#include "rinbo_manual.cpp"
#include <gtest/gtest.h>
#include <limits>
#include <unistd.h>

struct ManualOfflineTestAccess {
    static double cap(const ManualController& node) { return node.cap_; }
    static rinbo_fsm::MotionEffort effort(const ManualController& node) { return node.effort_; }
    static void tick(ManualController& node) { node.tick(); }
    static void expire_feedback(ManualController& node) {
        node.motor_received_ = true;
        node.last_feedback_ = Clock::now()-std::chrono::seconds(1);
    }
    static void expire_startup(ManualController& node) {
        node.started_ = Clock::now()-std::chrono::seconds(3);
    }
    static bool stopped(const ManualController& node) { return node.stopping_; }
    static bool running(const ManualController& node) { return bool(node.trajectory_); }
    static std::string reason(const ManualController& node) { return node.reason_; }
    static std::array<double,6> ideal_feedback(const ManualController& node, Clock::time_point at) {
        return node.trajectory_ ? node.trajectory_->sample(std::max(0.0,seconds(at,node.motion_start_))).position
                                : std::array<double,6>{};
    }
};

class ManualControllerTest : public ::testing::Test {
protected:
    std::filesystem::path dir, path;
    void SetUp() override {
        ASSERT_STREQ(std::getenv("ROS_DOMAIN_ID"), "231");
        ASSERT_STREQ(std::getenv("ROS_LOCALHOST_ONLY"), "1");
        if (!rclcpp::ok()) rclcpp::init(0,nullptr);
        char pattern[] = "/tmp/rinbo-manual-test-XXXXXX";
        dir = mkdtemp(pattern); path = dir/"robot.yaml";
        std::filesystem::copy_file(std::filesystem::path(RINBO_FSM_SOURCE_DIR)/"test/fixtures/robot_test.yaml", path);
        rinbo_config::MotionSession c(rinbo_config::Stage::Calibration,path);
        c.complete(); // isolated prerequisite fixture; never the live site
    }
    void TearDown() override { std::filesystem::remove_all(dir); rclcpp::shutdown(); }
    rinbo_manual::Plan plan() { return rinbo_manual::parse("duration_s: 3\nmax_pwm: 20\nlegs: {L2: {mode: position, angle_deg: 5}}\n"); }
};
TEST_F(ManualControllerTest, MissingFeedbackStopsAndInvalidatesCalibration) {
    {
        rinbo_config::MotionSession session(rinbo_config::Stage::Manual,path);
        ManualController node(session,plan());
        ManualOfflineTestAccess::expire_startup(node);
        ManualOfflineTestAccess::tick(node);
        EXPECT_TRUE(node.failed());
        EXPECT_TRUE(ManualOfflineTestAccess::stopped(node));
    }
    EXPECT_THROW(rinbo_config::MotionSession(rinbo_config::Stage::Manual,path),std::exception);
}
TEST_F(ManualControllerTest, UsesAuthoritativeStandingEffortProfile) {
    const rinbo_fsm::MotionEffort tuned{.08,.006,.005,40,153.6};
    ASSERT_TRUE(rinbo_config::update_motion_effort(path,tuned));
    { rinbo_config::MotionSession c(rinbo_config::Stage::Calibration,path); c.complete(); }
    rinbo_config::MotionSession session(rinbo_config::Stage::Manual,path);
    ManualController node(session,plan());
    const auto actual=ManualOfflineTestAccess::effort(node);
    EXPECT_DOUBLE_EQ(actual.kp,tuned.kp);
    EXPECT_DOUBLE_EQ(actual.kd,tuned.kd);
    EXPECT_DOUBLE_EQ(actual.k_ff,tuned.k_ff);
    EXPECT_DOUBLE_EQ(actual.friction_pwm,tuned.friction_pwm);
    EXPECT_DOUBLE_EQ(actual.friction_velocity_counts_s,tuned.friction_velocity_counts_s);
}
TEST_F(ManualControllerTest, StopIsLatchedAndNormalStopPreservesCalibration) {
    {
        rinbo_config::MotionSession session(rinbo_config::Stage::Manual,path);
        ManualController node(session,plan());
        node.stop("operator stop",false);
        ManualOfflineTestAccess::tick(node);
        EXPECT_TRUE(ManualOfflineTestAccess::stopped(node));
        EXPECT_FALSE(node.failed());
    }
    EXPECT_NO_THROW(rinbo_config::MotionSession(rinbo_config::Stage::Manual,path));
}

// A ROS-only mock implements the actual Bridge rule: active ACKs require an
// enabled main drive (or servo mode). No gRPC, power tool, or hardware is used.
enum class Fault { None, MotorStale, PowerStale, Estop, Epoch, Heartbeat, Nan, Overspeed, Stuck, StuckVelocity, Abad, AbadSwapped, AbadStuck, AbadNoReturn, MainJog, AbadLate, AbadDead, Burst, FastBetweenSamples };
class ManualWireTest : public ManualControllerTest, public ::testing::WithParamInterface<Fault> {};
TEST_P(ManualWireTest, RealRosHandshakeMotionAndFailClosedOutput) {
    const bool servo = GetParam()==Fault::Abad || GetParam()==Fault::AbadSwapped ||
                      GetParam()==Fault::AbadStuck || GetParam()==Fault::AbadNoReturn;
    std::optional<rinbo_manual::WiringTrial> trial;
    if (servo || GetParam() == Fault::MainJog || GetParam() == Fault::AbadLate ||
        GetParam() == Fault::AbadDead)
        trial = rinbo_manual::WiringTrial::parse("L2", servo ? "delta" : "main", servo ? "20" : "5");
    rinbo_config::MotionSession session(trial ? rinbo_config::Stage::Wiring : rinbo_config::Stage::Manual,path,{"L2"});
    auto p = trial ? trial->plan() : plan(); p.duration = 1.0;
    if (GetParam() == Fault::StuckVelocity) {
        p.legs[1].mode = rinbo_manual::Mode::Velocity;
        p.legs[1].speed = 5.0;
    }
    if (GetParam() == Fault::Burst || GetParam() == Fault::FastBetweenSamples) {
        p.legs[1].mode = rinbo_manual::Mode::Velocity;
        p.max_speed = p.acceleration = p.legs[1].speed = 90.0;
    }
    auto node = std::make_shared<ManualController>(session,p,trial);
    auto bridge = std::make_shared<rclcpp::Node>("rinbo_ros2_bridge");
    const auto durable = rclcpp::QoS(1).reliable().transient_local();
    auto ready = bridge->create_publisher<std_msgs::msg::Bool>("/rinbo/motor_arbiter_ready",durable);
    auto epoch = bridge->create_publisher<rinbo_msgs::msg::Header>("/rinbo/motor_arbiter_epoch",durable);
    auto rearm = bridge->create_publisher<rinbo_msgs::msg::Header>("/rinbo/motor_rearm_ack",durable);
    auto active = bridge->create_publisher<rinbo_msgs::msg::Header>("/rinbo/motor_active_ack",durable);
    auto heartbeat = bridge->create_publisher<std_msgs::msg::Empty>("/rinbo/motor_arbiter_heartbeat",rclcpp::QoS(1).best_effort());
    auto motors = bridge->create_publisher<rinbo_msgs::msg::MotorStateStamped>("/motor/state",1);
    auto power = bridge->create_publisher<rinbo_msgs::msg::PowerStateStamped>("/power/state",1);
    auto estop = bridge->create_publisher<std_msgs::msg::Bool>("/estop",10);
    rinbo_msgs::msg::MotorCmdStamped last;
    uint32_t selected_servo = 2000, peak = 2000;
    bool saw_probe = false, saw_pwm = false, command_seen = false, rearmed = false;
    int late_samples = 0;
    std::string last_report;
    auto reports = bridge->create_subscription<std_msgs::msg::String>("/rinbo/manual/status",1,
        [&](std_msgs::msg::String::SharedPtr msg) { last_report = msg->data; });
    auto commands = bridge->create_subscription<rinbo_msgs::msg::MotorCmdStamped>("/motor/command",1,
        [&](rinbo_msgs::msg::MotorCmdStamped::SharedPtr cmd) {
            last = *cmd; command_seen = true;
            EXPECT_FALSE(cmd->l1.enable); EXPECT_FALSE(cmd->l3.enable);
            EXPECT_FALSE(cmd->r1.enable); EXPECT_FALSE(cmd->r2.enable); EXPECT_FALSE(cmd->r3.enable);
            EXPECT_FALSE(cmd->l2.reset_position);
            if (servo) {
                EXPECT_FALSE(cmd->l2.enable);
                if (cmd->servo_control_mode == 2) {
                    selected_servo = cmd->sl2.position_encoder;
                    EXPECT_GE(selected_servo,2000u); EXPECT_LE(selected_servo,2020u);
                    for (auto pos : {cmd->sl1,cmd->sl3,cmd->sr1,cmd->sr2,cmd->sr3})
                        EXPECT_EQ(pos.position_encoder,2000u);
                    saw_pwm = saw_pwm || selected_servo != 2000;
                }
            } else {
                EXPECT_EQ(cmd->servo_control_mode,0U);
                EXPECT_LE(cmd->l2.voltage,p.max_pwm);
            }
            const auto& frame = cmd->header.frame_id;
            auto acknowledgement = cmd->header;
            acknowledgement.frame_id += "|bridge=test-boot|latch=1";
            if (frame.find("/rearm") != std::string::npos) {
                EXPECT_FALSE(cmd->l2.enable);
                rearm->publish(acknowledgement);
                rearmed = true;
            }
            if ((cmd->l2.enable || cmd->servo_control_mode == 2) && frame.find("/active-probe") != std::string::npos) {
                saw_probe = true; EXPECT_EQ(cmd->l2.voltage,0);
                active->publish(acknowledgement);
            }
            saw_pwm = saw_pwm || cmd->l2.voltage > 0;
        });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(bridge); executor.add_node(node);
    auto start = Clock::now();
    auto next = start;
    uint32_t seq = 0;
    bool injected = false;
    std::optional<rinbo_msgs::msg::MotorStateStamped> held;
    while (!node->finished() && seconds(Clock::now(),start) < 9.0) {
        if (Clock::now() >= next) {
            next = Clock::now()+std::chrono::milliseconds(10);
            ++seq;
            injected = injected || (saw_pwm && ManualOfflineTestAccess::running(*node));
            const auto fault = injected ? GetParam() : Fault::None;
            if (fault != Fault::Heartbeat) heartbeat->publish(std_msgs::msg::Empty{});
            std_msgs::msg::Bool r; r.data = true; ready->publish(r);
            rinbo_msgs::msg::Header h; h.stamp=bridge->now(); h.seq=1;
            h.frame_id = fault == Fault::Epoch ? "other-boot" : "test-boot"; epoch->publish(h);
            if (fault != Fault::MotorStale) {
                rinbo_msgs::msg::MotorStateStamped m;
                m.header.stamp=bridge->now(); m.header.seq=seq;
                const auto sampled = Clock::now();
                auto acquired = std::chrono::duration_cast<std::chrono::nanoseconds>(sampled.time_since_epoch()).count();
                // Same arrival pace, but the driver read these only 0.1 ms apart:
                // 90 deg/s of travel per 10 ms is then really far above 360 deg/s.
                static int64_t squeezed = 0;
                if (fault == Fault::FastBetweenSamples) acquired = squeezed += 100000;
                else squeezed = acquired;
                m.header.frame_id="acq:77:"+std::to_string(acquired)+":1";
                const auto q = (fault == Fault::Stuck || fault == Fault::StuckVelocity)
                    ? std::array<double,6>{} : ManualOfflineTestAccess::ideal_feedback(*node,sampled);
                m.l2.position = -q[1]*rinbo_manual::counts_per_degree;
                if (fault == Fault::Overspeed) m.l2.position -= 20000;
                if (fault == Fault::Nan) m.l2.position = std::numeric_limits<float>::quiet_NaN();
                if (trial) {
                    // Sensors are powered for every wiring trial: ABAD reads real counts.
                    for (auto channel : {&m.sl1,&m.sl2,&m.sl3,&m.sr1,&m.sr2,&m.sr3})
                        channel->position_encoder = 2000;
                }
                if (GetParam() == Fault::AbadDead)
                    for (auto channel : {&m.sl1,&m.sl2,&m.sl3,&m.sr1,&m.sr2,&m.sr3})
                        channel->position_encoder = 0;
                if (GetParam() == Fault::AbadLate) {
                    // Field case 2026-12-10: all ABAD 0 until sensor power-up, then
                    // SR3 reports 0 a few samples after the others before its 991.
                    if (!rearmed) {
                        for (auto channel : {&m.sl1,&m.sl2,&m.sl3,&m.sr1,&m.sr2,&m.sr3})
                            channel->position_encoder = 0;
                    } else m.sr3.position_encoder = ++late_samples <= 3 ? 0 : 991;
                }
                if (servo) {
                    if (GetParam() == Fault::AbadSwapped) m.sr1.position_encoder = selected_servo;
                    else if (GetParam() != Fault::AbadStuck) m.sl2.position_encoder = selected_servo;
                    if (GetParam() == Fault::AbadNoReturn) {
                        peak = std::max(peak, selected_servo);
                        m.sl2.position_encoder = peak;
                    }
                }
                if (fault == Fault::Burst) {
                    // Field case 2026-12-23: a delayed sample is handled just before
                    // the next one, so 30 ms of travel arrives within a few ms.
                    if (seq % 4 == 1) held = m;
                    if (seq % 4 == 0 && held) {
                        motors->publish(*held); held.reset();
                        for (int k = 0; k < 3; ++k) {
                            std::this_thread::sleep_for(std::chrono::milliseconds(1));
                            executor.spin_some();
                        }
                        motors->publish(m);
                    }
                } else motors->publish(m);
            }
            if (fault != Fault::PowerStale) {
                rinbo_msgs::msg::PowerStateStamped s;
                s.header.stamp=bridge->now(); s.header.seq=seq; s.power=true; s.digital=s.signal=true; s.v_7=24;
                power->publish(s);
            }
            if (fault == Fault::Estop) estop->publish(r);
        }
        executor.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    if (GetParam() == Fault::AbadDead) {
        // Never powered ABAD sensors: no baseline, no active output, clear reason.
        EXPECT_TRUE(node->finished()); EXPECT_TRUE(node->failed());
        EXPECT_FALSE(saw_probe); EXPECT_FALSE(saw_pwm);
        EXPECT_NE(ManualOfflineTestAccess::reason(*node).find("did not settle"),std::string::npos);
        return;
    }
    EXPECT_TRUE(command_seen); EXPECT_TRUE(saw_probe); EXPECT_TRUE(saw_pwm);
    EXPECT_TRUE(node->finished());
    EXPECT_EQ(node->failed(),GetParam()!=Fault::None && GetParam()!=Fault::Abad && GetParam()!=Fault::MainJog &&
                             GetParam()!=Fault::AbadLate && GetParam()!=Fault::Burst) << ManualOfflineTestAccess::reason(*node);
    EXPECT_EQ(last.servo_control_mode,0u);
    if (trial) {
        session.complete();
        EXPECT_THROW(rinbo_config::check_manual_readiness(session.config(), {"L2"}), std::exception);
    }
    if (GetParam()==Fault::Overspeed || GetParam()==Fault::FastBetweenSamples)
        EXPECT_NE(ManualOfflineTestAccess::reason(*node).find("encoder jump/overspeed: L2"),std::string::npos)
            << ManualOfflineTestAccess::reason(*node);
    if (GetParam()==Fault::AbadSwapped) EXPECT_NE(ManualOfflineTestAccess::reason(*node).find("R1"),std::string::npos);
    if (GetParam()==Fault::AbadNoReturn) EXPECT_NE(ManualOfflineTestAccess::reason(*node).find("return"),std::string::npos);
    if (GetParam()==Fault::AbadStuck) EXPECT_NE(ManualOfflineTestAccess::reason(*node).find("target not reached"),std::string::npos);
    EXPECT_FALSE(last.l2.enable); EXPECT_EQ(last.l2.voltage,0);
    if (GetParam() == Fault::Stuck || GetParam() == Fault::StuckVelocity) {
        const auto reason = ManualOfflineTestAccess::reason(*node);
        EXPECT_NE(reason.find(GetParam() == Fault::StuckVelocity
            ? "final pose not reached: L2" : "alignment not reached: L2"),std::string::npos);
        EXPECT_NE(reason.find("actual_deg=0.00"),std::string::npos);
        EXPECT_NE(reason.find("cap=20.00 encoder_span_deg=0.00 peak_pwm=20.00"),std::string::npos);
        EXPECT_NE(last_report.find("實際="),std::string::npos);
        EXPECT_NE(last_report.find("目標="),std::string::npos);
        EXPECT_NE(last_report.find("PWM命令=20.0/20.0"),std::string::npos);
    }
}
INSTANTIATE_TEST_SUITE_P(IsolatedDomain,ManualWireTest,::testing::Values(
    Fault::None,Fault::MotorStale,Fault::PowerStale,Fault::Estop,
    Fault::Epoch,Fault::Heartbeat,Fault::Nan,Fault::Overspeed,Fault::Stuck,Fault::StuckVelocity,
    Fault::Abad,Fault::AbadSwapped,Fault::AbadStuck,Fault::AbadNoReturn,Fault::MainJog,Fault::AbadLate,Fault::AbadDead,Fault::Burst,Fault::FastBetweenSamples));

TEST_F(ManualControllerTest, ExplicitManualProfileOverridesStandingAndKeepsPlanCap) {
    std::filesystem::copy_file(std::filesystem::path(RINBO_FSM_SOURCE_DIR)/"test/fixtures/robot_restore_choices.yaml",path,std::filesystem::copy_options::overwrite_existing);
    auto doc=YAML::LoadFile(path);
    doc["parameters"]["rinbo_standing"]["kp"]=.12;
    {std::ofstream out(path);out<<doc;}
    {rinbo_config::MotionSession calibration(rinbo_config::Stage::Calibration,path);calibration.complete();}
    rinbo_config::MotionSession session(rinbo_config::Stage::Manual,path);
    ManualController node(session,plan());
    EXPECT_DOUBLE_EQ(ManualOfflineTestAccess::effort(node).kp,.35);
    EXPECT_DOUBLE_EQ(node.get_parameter("max_pwm").as_double(),500.);
    EXPECT_DOUBLE_EQ(ManualOfflineTestAccess::cap(node),20.);
    EXPECT_DOUBLE_EQ(node.get_parameter("velocity_filter_time_constant_s").as_double(),.005);
    EXPECT_DOUBLE_EQ(node.get_parameter("safety.max_current").as_double(),5.);
    EXPECT_FALSE(ManualOfflineTestAccess::running(node));
}
