// Copyright (c) 2025, hjy
// Copyright (c) 2025, Stogl Robotics Consulting UG (haftungsbeschränkt) (template)
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef LEG_CONTROLLER__LEGCONTROLLER_HPP_
#define LEG_CONTROLLER__LEGCONTROLLER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "controller_interface/chainable_controller_interface.hpp"
#include "leg_controller/LegController_parameters.hpp" // 自动生成
#include "leg_controller/visibility_control.h"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "std_srvs/srv/set_bool.hpp"

#include <quad_msgs/msg/inputs.hpp>    // 引入用户输入消息
#include <quad_msgs/msg/grf_array.hpp> // 引入地面反作用力数组消息
#include <quad_msgs/msg/leg_command.hpp> // 引入腿部命令消息
#include <quad_msgs/msg/leg_command_array.hpp> // 引入腿部命令数组消息
#include <quad_msgs/msg/motor_command.hpp> // 引入电机命令消息
#include <quad_msgs/msg/multi_foot_plan_continuous.hpp> // 引入多足连续规划消息
#include <quad_msgs/msg/robot_plan.hpp> // 引入机器人规划消息
#include <quad_msgs/msg/robot_state.hpp> // 引入机器人状态消息

#include <quad_utils/quadrobot/quad_kd.hpp>

#include <std_msgs/msg/string.hpp>

#include <cmath>
#include <eigen3/Eigen/Eigen>

#define MATH_PI 3.141592

namespace leg_controller
{
// TODO(anyone: example setup for control mode (usually you will use some enums defined in messages)
enum class FSMStateName
{
    INVALID
};

class LegController : public controller_interface::ChainableControllerInterface
{
public:
  LEG_CONTROLLER__VISIBILITY_PUBLIC
  LegController();

  LEG_CONTROLLER__VISIBILITY_PUBLIC
  controller_interface::CallbackReturn on_init() override;

  LEG_CONTROLLER__VISIBILITY_PUBLIC
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;

  LEG_CONTROLLER__VISIBILITY_PUBLIC
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  LEG_CONTROLLER__VISIBILITY_PUBLIC
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  LEG_CONTROLLER__VISIBILITY_PUBLIC
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  LEG_CONTROLLER__VISIBILITY_PUBLIC
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  LEG_CONTROLLER__VISIBILITY_PUBLIC
  controller_interface::return_type update_reference_from_subscribers() override;

  LEG_CONTROLLER__VISIBILITY_PUBLIC
  controller_interface::return_type update_and_write_commands(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  // TODO(anyone): replace the state and command message types
  // using ControllerReferenceMsg = control_msgs::msg::JointJog;
  // using ControllerModeSrvType = std_srvs::srv::SetBool;
  // using ControllerStateMsg = control_msgs::msg::JointControllerState;

protected:
  std::shared_ptr<::LegController::ParamListener> param_listener_;
  ::LegController::Params params_;

  // std::vector<std::string> state_joints_;

  // // Command subscribers and Controller State publisher
  // rclcpp::Subscription<ControllerReferenceMsg>::SharedPtr ref_subscriber_ = nullptr;
  // realtime_tools::RealtimeBuffer<std::shared_ptr<ControllerReferenceMsg>> input_ref_;

  // rclcpp::Service<ControllerModeSrvType>::SharedPtr set_slow_control_mode_service_;
  // realtime_tools::RealtimeBuffer<control_mode_type> control_mode_;

  // using ControllerStatePublisher = realtime_tools::RealtimePublisher<ControllerStateMsg>;

  // rclcpp::Publisher<ControllerStateMsg>::SharedPtr s_publisher_;
  // std::unique_ptr<ControllerStatePublisher> state_publisher_;


  // 机器人描述订阅者，用于接收机器人描述信息
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr robot_description_subscription_;
  // 机器人模型  std::shared_ptr 智能指针，指向quad_utils::QUADKD对象
  std::shared_ptr<quad_utils::QUADKD> robot_model_; 
  

  // 命令订阅者，用于接收控制输入
  rclcpp::Subscription<quad_msgs::msg::Inputs>::SharedPtr control_input_subscription_;
  // 用户控制输入消息
  quad_msgs::msg::Inputs control_inputs_;

  // // 地面反作用力数组订阅者，用于接收地面反作用力数据
  // rclcpp::Subscription<quad_msgs::msg::GRFArray>::SharedPtr grf_array_subscription_;
  // // 地面反作用力数组消息
  // quad_msgs::msg::GRFArray grf_array_msg_;

  // // 腿部命令发布者，用于发布腿部命令
  // rclcpp::Publisher<quad_msgs::msg::LegCommandArray>::SharedPtr leg_command_array_publisher_;
  // // 腿部命令数组消息
  // quad_msgs::msg::LegCommandArray leg_command_array_msg_;
  // // 电机命令发布者，用于发布电机命令
  // rclcpp::Publisher<quad_msgs::msg::MotorCommand>::SharedPtr motor_command_publisher_;
  // // 电机命令消息
  // quad_msgs::msg::MotorCommand motor_command_msg_;


  // 机器人状态发布者，用于发布机器人状态(滤波之后的机器人实际状态RobotState：位置/速度，姿态/角速度，关节位置/速度，足端的位置/速度/加速度/接触状态)
  rclcpp::Publisher<quad_msgs::msg::RobotState>::SharedPtr robot_state_publisher_;
  // 机器人状态消息
  quad_msgs::msg::RobotState robot_state_msg_;

  // 机器人规划订阅者，用于订阅机器人的规划消息（包括：RobotState, GRF）
  rclcpp::Subscription<quad_msgs::msg::RobotPlan>::SharedPtr robot_plan_subscription_;
  // 机器人规划消息
  quad_msgs::msg::RobotPlan robot_plan_msg_;


  // 命令接口，写入命令
  std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface> >
  joint_torque_command_interface_; // 力矩接口
  std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface> >
  joint_position_command_interface_; // 位置接口
  std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface> >
  joint_velocity_command_interface_; // 速度接口
  std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface> >
  joint_kp_command_interface_; // 位置增益接口
  std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface> >
  joint_kd_command_interface_; // 速度增益接口

  // 状态接口，可以读取
  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface> >
  joint_effort_state_interface_; // 力矩状态接口
  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface> >
  joint_position_state_interface_; // 位置状态接口
  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface> >
  joint_velocity_state_interface_; // 速度状态接口

  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface> >
  imu_state_interface_; // IMU状态接口

  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface> >
  foot_state_interface_; // 足端作用力状态接口

  // 控制器命令接口映射，用于将命令接口与命令类型关联
  std::unordered_map<std::string, std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>>*>
      command_interface_map_ = { { "effort", &joint_torque_command_interface_ },
                                 { "position", &joint_position_command_interface_ },
                                 { "velocity", &joint_velocity_command_interface_ },
                                 { "kp", &joint_kp_command_interface_ },
                                 { "kd", &joint_kd_command_interface_ } };

  //  状态接口映射，用于将状态接口与状态类型关联
  std::unordered_map<std::string, std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>>*>
      state_interface_map_ = { { "position", &joint_position_state_interface_ },
                               { "effort", &joint_effort_state_interface_ },
                               { "velocity", &joint_velocity_state_interface_ } };

  // double update_frequency_;

  // override methods from ChainableControllerInterface
  std::vector<hardware_interface::CommandInterface> on_export_reference_interfaces() override;

  bool on_set_chained_mode(bool chained_mode) override;

  // void update_state_from_state_interface_() override;

// private:
//   // callback for topic interface
//   LEG_CONTROLLER__VISIBILITY_LOCAL
//   void reference_callback(const std::shared_ptr<ControllerReferenceMsg> msg);
};

}  // namespace leg_controller

#endif  // LEG_CONTROLLER__LEGCONTROLLER_HPP_
