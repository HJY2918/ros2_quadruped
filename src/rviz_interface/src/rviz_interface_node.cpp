#include <rviz_interface/rviz_interface.hpp>
#include <rclcpp/rclcpp.hpp>

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  // 创建 ROS2 节点
  auto node = std::make_shared<rclcpp::Node>("rviz_interface_node");

  RVizInterface rvizinterface(node);

//   // 运行节点
  rvizinterface.spin();
//   rclcpp::spin(node);

  rclcpp::shutdown();
  return 0;
}