#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <iostream>
int main(int argc, char** argv) {
  if (!std::getenv("ROS_LOCALHOST_ONLY") || std::strcmp(std::getenv("ROS_LOCALHOST_ONLY"),"1") ||
      !std::getenv("ROS_DOMAIN_ID") || std::strcmp(std::getenv("ROS_DOMAIN_ID"),"232")) return 2;
  rclcpp::init(argc,argv);
  auto n=std::make_shared<rclcpp::Node>("offline_executor_benchmark");
  constexpr int iterations=10000;
  for (int trial=0;trial<3;++trial) for (bool retained : {false,true}) {
    auto start=std::chrono::steady_clock::now(); auto cpu=std::clock();
    if (retained) {
      rclcpp::executors::SingleThreadedExecutor executor;
      executor.add_node(n);
      for(int i=0;i<iterations;++i)executor.spin_some();
      executor.remove_node(n);
    } else for(int i=0;i<iterations;++i)rclcpp::spin_some(n);
    std::cout << "{\"trial\":" << trial << ",\"retained\":" << (retained?"true":"false")
      << ",\"iterations\":" << iterations << ",\"wall_ms\":"
      << std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count()
      << ",\"cpu_ms\":" << 1000.*(std::clock()-cpu)/CLOCKS_PER_SEC << "}\n";
  }
  n.reset();rclcpp::shutdown();
}
