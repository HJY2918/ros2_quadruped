#include "rclcpp/rclcpp.hpp"
#include "local_planner/local_planner.hpp"

// int main(int argc, char ** argv)
// {
//   rclcpp::init(argc, argv);
//   rclcpp::spin(std::make_shared<LocalPlanner>());
//   rclcpp::shutdown();
//   return 0;
// }

#include "rclcpp/rclcpp.hpp"
#include "local_planner/local_planner.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  // 创建 ROS2 节点
  auto node = std::make_shared<rclcpp::Node>("local_planner");

  // 创建 LocalPlanner 对象，并将 Node 共享指针传递给它
  LocalPlanner local_planner(node);

  // 运行节点
  local_planner.spin();

  rclcpp::shutdown();
  return 0;
}
