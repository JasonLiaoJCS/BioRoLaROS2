// Production callbacks with no Core, network, hardware or ROS endpoints.
#define main unused_bridge_main
#include "../src/rinbo_ros_bridge.cpp"
#undef main
#include <cassert>
int main(int argc,char** argv) {
    if (!std::getenv("ROS_DOMAIN_ID") || std::string(std::getenv("ROS_DOMAIN_ID"))!="232" ||
        !std::getenv("ROS_LOCALHOST_ONLY") || std::string(std::getenv("ROS_LOCALHOST_ONLY"))!="1") return 90;
    rclcpp::init(argc,argv,rclcpp::InitOptions(),rclcpp::SignalHandlerOptions::None);
    bridge_node=std::make_shared<rclcpp::Node>("test_driver_timeout");
    auto state=[](int seq,const char *tag) {
        motor_msg::MotorStateStamped msg;
        msg.mutable_header()->set_frameid(tag);
        msg.mutable_header()->set_seq(seq);
        msg.mutable_header()->mutable_stamp()->set_sec(seq);
        grpc_motor_state_cb(msg);
    };
    state(1,"acq:123:500:25");
    assert(sensor_ready && !driver_command_locked.load());
    auto cmd=make_all_disabled_command_locked();
    cmd.header.seq=42;
    publish_motor_command_to_grpc_locked(cmd);
    auto id=grpc_motor_cmd.header().frameid();
    assert(id.find(":42:500")==id.size()-7);
    motor_safety_latched=false;
    state(2,"wd3:123:600:0");
    assert(driver_command_locked.load() && motor_safety_latched && !sensor_ready);
    state(3,"acq:123:700:25");
    assert(!sensor_ready);
    state(4,"wd4:123:800:0");
    assert(!sensor_ready && driver_command_locked.load());
    auto off=std::make_shared<rinbo_msgs::msg::PowerCmdStamped>();
    ros_power_cmd_cb(off,rclcpp::MessageInfo());
    assert(!grpc_power_cmd.power() && !grpc_power_cmd.digital() && !grpc_power_cmd.signal());
    assert(driver_command_locked.load());
    bridge_node.reset();
    rclcpp::shutdown();
}
