#define RINBO_FSM_OFFLINE_TEST
#define RINBO_POLICY_WORKER "/unused/offline/worker.py"
#include "rinbo_policy.cpp"
#include <gtest/gtest.h>

struct PolicyOfflineTestAccess {
    static bool armed(const PolicyController& n){return n.announced_;}
    static std::array<double,6> feedback(const PolicyController& n) {
        return n.servo_.initialized ? n.servo_.position : std::array<double,6>{-rinbo_fsm::kMainCountsPerTurn/2,-rinbo_fsm::kMainCountsPerTurn/2,-rinbo_fsm::kMainCountsPerTurn/2,rinbo_fsm::kMainCountsPerTurn/2,rinbo_fsm::kMainCountsPerTurn/2,rinbo_fsm::kMainCountsPerTurn/2};
    }
    static std::string reason(const PolicyController& n){return n.reason_;}
};
enum class PolicyFault { None, Deadman, TargetStale, Nan, MotorStale, PowerStale, Estop, Epoch, Heartbeat, SecondWriter, ConfigChange };
class PolicyWireTest:public ::testing::TestWithParam<PolicyFault> {
protected:
    std::filesystem::path dir,path;
    void SetUp()override {
        ASSERT_STREQ(std::getenv("ROS_DOMAIN_ID"),"231");
        ASSERT_STREQ(std::getenv("ROS_LOCALHOST_ONLY"),"1");
        interrupted=0;rclcpp::init(0,nullptr);
        char name[]="/tmp/rinbo-policy-test-XXXXXX";dir=mkdtemp(name);path=dir/"robot.yaml";
        auto doc=YAML::LoadFile(std::string(RINBO_FSM_SOURCE_DIR)+"/test/fixtures/robot_restore_choices.yaml");
        doc["disabled_legs"]=std::vector<std::string>{"L3"};
        {std::ofstream f(path);f<<doc;}
        {rinbo_config::MotionSession c(rinbo_config::Stage::Calibration,path);c.complete();}
        {rinbo_config::MotionSession s(rinbo_config::Stage::Standing,path);s.complete();}
    }
    void TearDown()override {rclcpp::shutdown();std::filesystem::remove_all(dir);}
};
TEST_P(PolicyWireTest, AckForwardMaskAndStopsUseActualNativeWriter) {
    int sockets[2];ASSERT_EQ(socketpair(AF_UNIX,SOCK_SEQPACKET,0,sockets),0);
    PolicyWorker worker(sockets[0]);
    rinbo_config::MotionSession session(rinbo_config::Stage::Policy,path);
    auto node=std::make_shared<PolicyController>(session,worker,std::string(32,'a'),dir);
    EXPECT_DOUBLE_EQ(node->get_parameter("kp").as_double(),.38);
    EXPECT_DOUBLE_EQ(node->get_parameter("max_pwm").as_double(),3300);
    EXPECT_DOUBLE_EQ(node->get_parameter("velocity_filter_time_constant_s").as_double(),.005);
    auto bridge=std::make_shared<rclcpp::Node>("rinbo_ros2_bridge");
    auto durable=rclcpp::QoS(1).reliable().transient_local();
    auto ready=bridge->create_publisher<std_msgs::msg::Bool>("/rinbo/motor_arbiter_ready",durable);
    auto epoch=bridge->create_publisher<rinbo_msgs::msg::Header>("/rinbo/motor_arbiter_epoch",durable);
    auto rearm=bridge->create_publisher<rinbo_msgs::msg::Header>("/rinbo/motor_rearm_ack",durable);
    auto active=bridge->create_publisher<rinbo_msgs::msg::Header>("/rinbo/motor_active_ack",durable);
    auto heartbeat=bridge->create_publisher<std_msgs::msg::Empty>("/rinbo/motor_arbiter_heartbeat",rclcpp::QoS(1).best_effort());
    auto motors=bridge->create_publisher<rinbo_msgs::msg::MotorStateStamped>("/motor/state",1);
    auto power=bridge->create_publisher<rinbo_msgs::msg::PowerStateStamped>("/power/state",1);
    auto estop=bridge->create_publisher<std_msgs::msg::Bool>("/estop",10);
    std::shared_ptr<rclcpp::Node> other;
    rclcpp::Publisher<rinbo_msgs::msg::MotorCmdStamped>::SharedPtr other_writer;
    rinbo_msgs::msg::MotorCmdStamped last;bool probe=false,pwm=false,seen=false;
    auto commands=bridge->create_subscription<rinbo_msgs::msg::MotorCmdStamped>("/motor/command",10,
        [&](rinbo_msgs::msg::MotorCmdStamped::SharedPtr m) {
            last=*m;seen=true;
            EXPECT_FALSE(m->l3.enable);EXPECT_EQ(m->l3.voltage,0);
            EXPECT_FALSE(m->l3.reset_position);EXPECT_LE(m->l2.voltage,3300);
            auto ack=m->header;ack.frame_id+="|bridge=test-boot|latch=1";
            if(m->header.frame_id.find("/rearm")!=std::string::npos)rearm->publish(ack);
            if(m->l2.enable && m->header.frame_id.find("/active-probe")!=std::string::npos) {
                probe=true;EXPECT_EQ(m->l2.voltage,0);EXPECT_EQ(m->servo_control_mode,0);active->publish(ack);
            }
            pwm=pwm || m->l2.voltage>0;
        });
    rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(bridge);executor.add_node(node);
    auto start=Clock::now(),next=start;uint32_t seq=0;bool injected=false;double command_stamp=0;
    while(!node->finished() && seconds(Clock::now(),start)<5) {
        auto at=Clock::now();
        if(pwm && !injected) {
            injected=true;command_stamp=monotonic_s();
            if(GetParam()==PolicyFault::None)interrupted=1;
            if(GetParam()==PolicyFault::SecondWriter) {
                other=std::make_shared<rclcpp::Node>("rogue_controller");
                other_writer=other->create_publisher<rinbo_msgs::msg::MotorCmdStamped>("/motor/command",10);
            }
            if(GetParam()==PolicyFault::ConfigChange) {std::ofstream f(path,std::ios::app);f<<"\n# external edit\n";}
        }
        auto fault=injected ? GetParam():PolicyFault::None;
        if(at>=next) {
            next=at+std::chrono::milliseconds(8);++seq;
            if(fault!=PolicyFault::Heartbeat)heartbeat->publish(std_msgs::msg::Empty{});
            std_msgs::msg::Bool yes;yes.data=true;ready->publish(yes);
            rinbo_msgs::msg::Header h;h.stamp=bridge->now();h.seq=1;h.frame_id=fault==PolicyFault::Epoch?"other-boot":"test-boot";epoch->publish(h);
            if(fault!=PolicyFault::MotorStale) {
                rinbo_msgs::msg::MotorStateStamped m;m.header.stamp=bridge->now();m.header.seq=seq;
                m.header.frame_id="acq:77:"+std::to_string(seq+1)+":1";
                auto q=PolicyOfflineTestAccess::feedback(*node);
                m.l1.position=q[0];m.l2.position=q[1];m.l3.position=q[2];m.r1.position=q[3];m.r2.position=q[4];m.r3.position=q[5];motors->publish(m);
            }
            if(fault!=PolicyFault::PowerStale) {
                rinbo_msgs::msg::PowerStateStamped p;p.header.stamp=bridge->now();p.header.seq=seq;p.power=true;p.v_7=24;power->publish(p);
            }
            if(fault==PolicyFault::Estop)estop->publish(yes);
        }
        rinbo_fsm::policy::Observation obs{};
        while(recv(sockets[1],obs.data(),sizeof(obs),MSG_DONTWAIT)==sizeof(obs)) {
            if(fault==PolicyFault::TargetStale)continue;
            double stamp=PolicyOfflineTestAccess::armed(*node)?monotonic_s():0;
            if(fault==PolicyFault::Deadman)stamp=command_stamp;
            rinbo_fsm::policy::Target t{obs[0],obs[1],stamp,stamp?.2:0,-1000,-1000,-1000,1000,1000,1000,1};
            if(fault==PolicyFault::Nan)t[4]=NAN;
            ASSERT_EQ(send(sockets[1],t.data(),sizeof(t),MSG_NOSIGNAL),sizeof(t));
        }
        try{executor.spin_some();}catch(const std::exception& e){node->stop(e.what(),true);}
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    EXPECT_TRUE(seen);EXPECT_TRUE(probe);EXPECT_TRUE(pwm);
    EXPECT_TRUE(node->finished())<<PolicyOfflineTestAccess::reason(*node);
    EXPECT_EQ(node->failed(),GetParam()!=PolicyFault::None)<<PolicyOfflineTestAccess::reason(*node);
    EXPECT_FALSE(last.l2.enable);EXPECT_EQ(last.l2.voltage,0);EXPECT_EQ(last.servo_control_mode,0);
    close(sockets[1]);
}
INSTANTIATE_TEST_SUITE_P(IsolatedDomain,PolicyWireTest,::testing::Values(
    PolicyFault::None,PolicyFault::Deadman,PolicyFault::TargetStale,PolicyFault::Nan,
    PolicyFault::MotorStale,PolicyFault::PowerStale,PolicyFault::Estop,PolicyFault::Epoch,
    PolicyFault::Heartbeat,PolicyFault::SecondWriter,PolicyFault::ConfigChange));
