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

// #include "controller_interface/chainable_controller_interface.hpp"
#include "controller_interface/controller_interface.hpp"
#include "leg_controller/LegController_parameters.hpp" // 自动生成
#include "leg_controller/visibility_control.h"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "std_srvs/srv/set_bool.hpp"

#include <quad_msgs/msg/inputs.hpp>    // 引入用户输入消息
#include <quad_msgs/msg/grf_array.hpp> // 引入地面反作用力数组消息
#include <quad_msgs/msg/leg_command_array.hpp> // 引入腿部命令数组消息
// #include <quad_msgs/msg/multi_foot_plan_continuous.hpp> // 引入多足连续规划消息
#include <quad_msgs/msg/robot_plan.hpp> // 引入机器人规划消息
#include <quad_msgs/msg/robot_state.hpp> // 引入机器人状态消息

#include <sensor_msgs/msg/imu.hpp> // 引入IMU消息
#include <quad_msgs/msg/contact_mode.hpp> // 引入接触模式消息
// #include <quad_msgs/msg/leg_contact_mode.hpp> // 引入腿部接触模式消息

#include <quad_utils/quadrobot/quad_kd.hpp>
#include "leg_controller/estimators/filter_estimator.hpp"
#include "leg_controller/legcontrollers/legcontroller_base.hpp" // 引入腿部控制器基类
#include "leg_controller/legcontrollers/inverse_dynamics_controller.hpp" // 引入逆动力学控制器
// #include <xacro/xacro.hpp>
#include <std_msgs/msg/string.hpp>
#include <mutex>
#include <cmath>
#include <eigen3/Eigen/Eigen>

#include <quad_utils/functiontimer/function_timer.hpp>

#define MATH_PI 3.141592

namespace leg_controller
{
enum class ControlMode
{
    INVALID,          // 控制模态0：无效，电机指令为0
    FIXSTAND,         // 控制模态1：固定站立，这种情况下才能进入后续local_planner的步态控制模式
    FIXDOWN,          // 控制模态2：固定坐下
    READY             // 控制模式3：步态
};

class LegController : public controller_interface::ControllerInterface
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
  controller_interface::return_type update(const rclcpp::Time& time, const rclcpp::Duration& period) override;

  // controller_interface::return_type update_reference_from_subscribers() override;

  // LEG_CONTROLLER__VISIBILITY_PUBLIC
  // controller_interface::return_type update_and_write_commands(
  //   const rclcpp::Time & time, const rclcpp::Duration & period) override;

protected:
  rclcpp::Clock clock = rclcpp::Clock(RCL_ROS_TIME); // 时钟
  std::shared_ptr<::LegController::ParamListener> param_listener_;
  ::LegController::Params params_;

  //----------------------------------订阅消息-------------------------------------------------
  rclcpp::Subscription<quad_msgs::msg::Inputs>::SharedPtr control_input_subscription_ = nullptr;          // 订阅用户控制输入，只用于模式切换
  quad_msgs::msg::Inputs control_inputs_;                                                                 // 用户控制输入消息
  // rclcpp::Subscription<std_msgs::msg::String>::SharedPtr robot_description_subscription_ = nullptr;       // 订阅机器人描述信息 .urdf / .xml               
  ControlMode control_mode_;
                                             
  sensor_msgs::msg::JointState last_joint_state_msg_;                                           // 最新传感器关节数据
  sensor_msgs::msg::Imu last_imu_msg_;                                                          // 最新传感器IMU数据
  quad_msgs::msg::ContactMode last_contact_msg_;                                                // 最新足端传感器数据

  rclcpp::Subscription<quad_msgs::msg::RobotPlan>::SharedPtr robot_plan_subscription_ = nullptr;          // 订阅机器人的规划消息（包括：RobotState, GRF）
  std::shared_ptr<quad_msgs::msg::RobotPlan> last_local_plan_msg_;                                               // 机器人规划消息
  // realtime_tools::RealtimeBuffer<std::shared_ptr<quad_msgs::msg::RobotPlan>> last_local_plan_msg_;   // 机器人规划消息, 实时和非实时线程之间共享数据
  // realtime_tools::RealtimeBuffer<const std::shared_ptr<quad_msgs::msg::GRFArray>> last_grf_array_msg_; // 地面反作用力数组消息, 实时和非实时线程之间共享数据
  
  //------------------------------------------------------------------------------------------


  //---------------------------------发布消息--------------------------------------------------
  // using RobotStatePublisher = realtime_tools::RealtimePublisher<quad_msgs::msg::RobotState>;
  // std::shared_ptr<RobotStatePublisher> robot_state_publisher_;                                  // 机器人状态发布者，用于实时发布机器人状态
  // std::shared_ptr<rclcpp::Publisher<quad_msgs::msg::RobotState>> robot_s_publisher_;                               
  rclcpp::Publisher<quad_msgs::msg::RobotState>::SharedPtr robot_state_publisher_;              // 机器人状态发布者，用于发布机器人状态
  quad_msgs::msg::RobotState last_robot_state_msg_;                                             // 机器人状态消息
  
  std::shared_ptr<rclcpp::Publisher<quad_msgs::msg::RobotState>> trajectry_robot_state_pub_; 
  quad_msgs::msg::RobotState ref_state_msg_;                                                    // 机器人参考状态消息

  quad_msgs::msg::LegCommandArray leg_command_array_msg_;                                      // 腿部命令数组消息
  quad_msgs::msg::GRFArray grf_array_msg_;                                                    // 地面反作用力数组消息
  std::shared_ptr<rclcpp::Publisher<quad_msgs::msg::GRFArray>> grf_array_pub_;

  //------------------------------------------------------------------------------------------
  // std::shared_ptr<quad_utils::QUADKD> robot_model_;                                             // 机器人模型  std::shared_ptr 智能指针，指向quad_utils::QUADKD对象
  std::shared_ptr<FilterEstimator> filter_estimator_;                                           // 机器人状态滤波器
  // std::thread filter_thread_;         // 滤波处理线程                  
  // bool filter_thread_running_;        // 线程运行标志
  // std::mutex data_mutex_;             // 用于线程安全地访问滤波数据

  std::shared_ptr<LegControllerBase> leg_controller_;
  // std::string last_robot_description = "";

  // // 地面反作用力数组订阅者，用于接收地面反作用力数据
  // rclcpp::Subscription<quad_msgs::msg::GRFArray>::SharedPtr grf_array_subscription_;
  // // 地面反作用力数组消息
  // quad_msgs::msg::GRFArray grf_array_msg_;

  // // 腿部命令发布者，用于发布腿部命令
  // rclcpp::Publisher<quad_msgs::msg::LegCommandArray>::SharedPtr leg_command_array_publisher_;
  // // 腿部命令数组消息
  // quad_msgs::msg::LegCommandArray leg_command_array_msg_;


  double stand_pos[12] = {
    -0.00571868, 0.608813, -1.21763, // FL_hip, FL_thigh, FL_calf
    0.00571868, 0.608813, -1.21763, // FR_hip, FR_thigh, FR_calf
    -0.00571868, 0.608813, -1.21763, // RL_hip, RL_thigh, RL_calf
    0.00571868, 0.608813, -1.21763  // RR_hip, RR_thigh, RR_calf
  }; // 起立位置

  double down_pos[12] = {
    -0.0473455, 1.22187, -2.44375, // FL_hip, FL_thigh, FL_calf
    0.0473455, 1.22187, -2.44375, // FR_hip, FR_thigh, FR_calf
    -0.0473455, 1.22187, -2.44375, // RL_hip, RL_thigh, RL_calf
    0.0473455, 1.22187, -2.44375  // RR_hip, RR_thigh, RR_calf
  };


 double percent_ = 0.0;
 double phase = 0.0;
//  bool is_nmpc = false;

  //-------------------------------------------------------命令接口------------------------------------------------------------------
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

  // 控制器命令接口映射，用于将命令接口与命令类型关联
  std::unordered_map<std::string, std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>>*>
      command_interface_map_ = { { "effort", &joint_torque_command_interface_ },
                                 { "position", &joint_position_command_interface_ },
                                 { "velocity", &joint_velocity_command_interface_ },
                                 { "kp", &joint_kp_command_interface_ },
                                 { "kd", &joint_kd_command_interface_ } };
  //-----------------------------------------------------------------------------------------------------------------------------


  //-------------------------------------------------------状态接口------------------------------------------------------------------
  // 状态接口，可以读取
  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface> >
  joint_effort_state_interface_; // 力矩状态接口
  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface> >
  joint_position_state_interface_; // 位置状态接口
  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface> >
  joint_velocity_state_interface_; // 速度状态接口

  //  状态接口映射，用于将状态接口与状态类型关联
  std::unordered_map<std::string, std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>>*>
      state_interface_map_ = { { "effort", &joint_effort_state_interface_ },
                               { "position", &joint_position_state_interface_ },
                               { "velocity", &joint_velocity_state_interface_ } };
  
  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface> >
  imu_state_interface_; // IMU状态接口
  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface> >
  foot_state_interface_; // 足端作用力状态接口
  //-----------------------------------------------------------------------------------------------------------------------------

  // double update_frequency_;

  // override methods from ChainableControllerInterface
  // std::vector<hardware_interface::CommandInterface> on_export_reference_interfaces() override;

  // bool on_set_chained_mode(bool chained_mode) override;

  void recv_sensor_msg(sensor_msgs::msg::JointState& joint_state_msg,
                    sensor_msgs::msg::Imu& imu_msg,
                    quad_msgs::msg::ContactMode& contact_msg_);

  void processStateAndFiltering();  // 该线程用于接受传感器并滤波处理       
  
  void write_command_msg(quad_msgs::msg::LegCommandArray& leg_command_array_msg_);

  void write_motor_command_msg(double* pos_setpoint, double* vel_setpoint, double* ff,
                         double* kp, double* kd);

  void controlModeCallback(const quad_msgs::msg::Inputs::SharedPtr msg);

  bool safetycheck(sensor_msgs::msg::Imu imu_msg); // 检验机器人是否摔倒


// private:
//   // callback for topic interface
//   LEG_CONTROLLER__VISIBILITY_LOCAL
//   void reference_callback(const std::shared_ptr<ControllerReferenceMsg> msg);
};

}  // namespace leg_controller

#endif  // LEG_CONTROLLER__LEGCONTROLLER_HPP_
