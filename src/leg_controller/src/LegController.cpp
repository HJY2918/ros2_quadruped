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

#include "leg_controller/LegController.hpp"

#include <limits>
#include <memory>
#include <string>
#include <vector>

// #include "controller_interface/helpers.hpp"

// namespace
// {  // utility

//   // 仅支持create_service，不支持create_subscription
// static constexpr rmw_qos_profile_t qos_keep_last_1_transient_local = {
//   RMW_QOS_POLICY_HISTORY_KEEP_LAST,
//   1,
//   RMW_QOS_POLICY_RELIABILITY_RELIABLE,
//   RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL,  // 瞬态本地（Transient local）：发布者负责为“后续加入”的订阅者保留数据
//   RMW_QOS_DEADLINE_DEFAULT,
//   RMW_QOS_LIFESPAN_DEFAULT,
//   RMW_QOS_POLICY_LIVELINESS_SYSTEM_DEFAULT,
//   RMW_QOS_LIVELINESS_LEASE_DURATION_DEFAULT,
//   false
// };

// using ControllerReferenceMsg = leg_controller::LegController::ControllerReferenceMsg;

// // called from RT control loop
// void reset_controller_reference_msg(
//   const std::shared_ptr<ControllerReferenceMsg> & msg, const std::vector<std::string> & joint_names)
// {
//   msg->joint_names = joint_names;
//   msg->displacements.resize(joint_names.size(), std::numeric_limits<double>::quiet_NaN());
//   msg->velocities.resize(joint_names.size(), std::numeric_limits<double>::quiet_NaN());
//   msg->duration = std::numeric_limits<double>::quiet_NaN();
// }

// }  // namespace

namespace leg_controller
{
LegController::LegController() : controller_interface::ControllerInterface() {}

controller_interface::CallbackReturn LegController::on_init()
{
  // control_mode_.initRT(control_mode_type::FAST);
  RCLCPP_INFO(get_node()->get_logger(), "on_init called.");
  try
  {
    param_listener_ = std::make_shared<::LegController::ParamListener>(get_node());
    RCLCPP_INFO(get_node()->get_logger(), "Controller Manager Update Rate: %ld Hz", param_listener_->get_params().update_rate);
    params_ = param_listener_->get_params();
    // // 输出 update_rate
    // RCLCPP_INFO(get_node()->get_logger(), "Update rate: %ld", params_.update_rate);
    
    // // 输出 joints
    // RCLCPP_INFO(get_node()->get_logger(), "Joints: ");
    // for (const auto& joint : params_.joints) {
    //     RCLCPP_INFO(get_node()->get_logger(), "- %s", joint.c_str());
    // }

    // // 输出 stand_pos
    // RCLCPP_INFO(get_node()->get_logger(), "Stand position: ");
    // for (const auto& pos : params_.stand_pos) {
    //     RCLCPP_INFO(get_node()->get_logger(), "- %f", pos);
    // }

    // // 输出 down_pos
    // RCLCPP_INFO(get_node()->get_logger(), "Down position: ");
    // for (const auto& pos : params_.down_pos) {
    //     RCLCPP_INFO(get_node()->get_logger(), "- %f", pos);
    // }

    // // 输出 command_interfaces
    // RCLCPP_INFO(get_node()->get_logger(), "Command interfaces: ");
    // for (const auto& cmd_interface : params_.command_interfaces) {
    //     RCLCPP_INFO(get_node()->get_logger(), "- %s", cmd_interface.c_str());
    // }

    // // 输出 state_interfaces
    // RCLCPP_INFO(get_node()->get_logger(), "State interfaces: ");
    // for (const auto& state_interface : params_.state_interfaces) {
    //     RCLCPP_INFO(get_node()->get_logger(), "- %s", state_interface.c_str());
    // }

    // // 输出 feet_names
    // RCLCPP_INFO(get_node()->get_logger(), "Feet names: ");
    // for (const auto& foot_name : params_.feet_names) {
    //     RCLCPP_INFO(get_node()->get_logger(), "- %s", foot_name.c_str());
    // }

    // // 输出 foot_force_name
    // RCLCPP_INFO(get_node()->get_logger(), "Foot force name: %s", params_.foot_force_name.c_str());

    // // 输出 foot_force_interfaces
    // RCLCPP_INFO(get_node()->get_logger(), "Foot force interfaces: ");
    // for (const auto& foot_force_interface : params_.foot_force_interfaces) {
    //     RCLCPP_INFO(get_node()->get_logger(), "- %s", foot_force_interface.c_str());
    // }

    // // 输出 imu_name
    // RCLCPP_INFO(get_node()->get_logger(), "IMU name: %s", params_.imu_name.c_str());

    // // 输出 base_name
    // RCLCPP_INFO(get_node()->get_logger(), "Base name: %s", params_.base_name.c_str());

    // // 输出 imu_interfaces
    // RCLCPP_INFO(get_node()->get_logger(), "IMU interfaces: ");
    // for (const auto& imu_interface : params_.imu_interfaces) {
    //     RCLCPP_INFO(get_node()->get_logger(), "- %s", imu_interface.c_str());
    // }
    
  }
  catch (const std::exception & e)
  {
    fprintf(stderr, "Exception thrown during controller's init with message: %s \n", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration LegController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration command_interfaces_config;
  command_interfaces_config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  command_interfaces_config.names.reserve(params_.joints.size() * params_.command_interfaces.size());
  for (const auto & joint : params_.joints)
  {
    for (const auto & interface : params_.command_interfaces)
    {
      command_interfaces_config.names.push_back(joint + "/" + interface);
    }
  }

  return command_interfaces_config;
}

controller_interface::InterfaceConfiguration LegController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration state_interfaces_config;
  state_interfaces_config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  state_interfaces_config.names.reserve(params_.joints.size() * params_.state_interfaces.size());
  for (const auto & joint : params_.joints)
  {
    for (const auto & interface : params_.state_interfaces)
    {
      state_interfaces_config.names.push_back(joint + "/" + interface);
    }
  }

  for (const auto& interface_type : params_.imu_interfaces)
  {
    state_interfaces_config.names.push_back(params_.imu_name + "/" += interface_type);
  }

  for (const auto& foot_interface_type : params_.foot_force_interfaces)
  {
    state_interfaces_config.names.push_back(params_.foot_force_name + "/" += foot_interface_type);
  }

  return state_interfaces_config;
}

void LegController::controlModeCallback(const quad_msgs::msg::Inputs::SharedPtr msg)
{
  control_inputs_.command = msg->command; // 用于控制模式切换
  if (control_inputs_.command == 1) // 只要输入1，直接进入无效状态
  {
    control_mode_ = ControlMode::INVALID;
  } else if (control_mode_ == ControlMode::INVALID && control_inputs_.command == 2) // 无效状态，输入2，进入固定站立状态
  {
    control_mode_ = ControlMode::FIXDOWN;
  } else if (control_mode_ == ControlMode::FIXDOWN && control_inputs_.command == 2) 
  {
    control_mode_ = ControlMode::FIXSTAND;
  } else if (control_mode_ == ControlMode::FIXSTAND && control_inputs_.command == 2)
  {
    control_mode_ = ControlMode::FIXDOWN;
  } 
  // 其他不做任何改变
}

controller_interface::CallbackReturn LegController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // 初始化
  last_joint_state_msg_.name.resize(12);
  last_joint_state_msg_.position.resize(12);
  last_joint_state_msg_.velocity.resize(12);
  last_joint_state_msg_.effort.resize(12);
  last_contact_msg_.leg_contacts.resize(4);
  last_robot_state_msg_.feet.feet.resize(4);
  last_robot_state_msg_.header.stamp = rclcpp::Clock(RCL_ROS_TIME).now();

  leg_command_array_msg_.leg_commands.resize(4);
  leg_command_array_msg_.leg_commands[0].motor_commands.resize(3);
  leg_command_array_msg_.leg_commands[1].motor_commands.resize(3);
  leg_command_array_msg_.leg_commands[2].motor_commands.resize(3);
  leg_command_array_msg_.leg_commands[3].motor_commands.resize(3);

  // 初始化控制模式
  control_mode_ = ControlMode::INVALID;
  // Reference Subscriber, 回调函数用于ControlMode切换
  control_input_subscription_ = get_node()->create_subscription<quad_msgs::msg::Inputs>(
      "/control_input", 1, std::bind(&LegController::controlModeCallback, this, std::placeholders::_1));
  // robot_model_ = std::make_shared<quad_utils::QUADKD>();
  filter_estimator_ = std::make_shared<FilterEstimator>(get_node());         // 初始化滤波器
  // 启动滤波处理线程
  // filter_thread_ = std::thread(&LegController::processStateAndFiltering, this);

  leg_controller_ = std::make_shared<InverseDynamicsController>(get_node()); // 初始化腿控制器
  
  // topics QoS 实时性要求高的消息用这个QoS
  auto qos = rclcpp::QoS(10)
  .reliable()
  .keep_last(1)
  .deadline(std::chrono::milliseconds(10))
  .liveliness(rclcpp::LivelinessPolicy::Automatic)
  .liveliness_lease_duration(std::chrono::milliseconds(100));

  robot_plan_subscription_ = get_node()->create_subscription<quad_msgs::msg::RobotPlan>(
    "/local_planner/robot_plan", qos,
    [this](const quad_msgs::msg::RobotPlan::SharedPtr msg) {
      // 将数据非实时写入RealtimeBuffer中，方便后续readFromRT获取
      // if (msg->states.size() != 0)
      // {
        // last_local_plan_msg_.writeFromNonRT(msg);
        // rclcpp::Time now = msg->header.stamp;
        // RCLCPP_INFO(get_node()->get_logger(), "Current time: %f", now.seconds());
      // }
      // else{
      //   RCLCPP_ERROR(get_node()->get_logger(), "Received an empty RobotPlan message. Ignoring.");
      // }
      last_local_plan_msg_ = msg;
      leg_controller_->updateLocalPlanMsg(last_local_plan_msg_, rclcpp::Clock(RCL_ROS_TIME).now());
      control_mode_ = ControlMode::READY; // 接收到轨迹后，进入READY状态
      
    });
  // 创建一个发布者
  robot_state_publisher_ = get_node()->create_publisher<quad_msgs::msg::RobotState>("~/robot_state_topic", qos);

  // // ---------------------------------------------------------服务-----------------------------------
  // auto set_slow_mode_service_callback =
  //   [&](
  //     const std::shared_ptr<ControllerModeSrvType::Request> request,
  //     std::shared_ptr<ControllerModeSrvType::Response> response)
  // {
  //   if (request->data)
  //   {
  //     control_mode_.writeFromNonRT(control_mode_type::SLOW);
  //   }
  //   else
  //   {
  //     control_mode_.writeFromNonRT(control_mode_type::FAST);
  //   }
  //   response->success = true;
  // };

  // set_slow_control_mode_service_ = get_node()->create_service<ControllerModeSrvType>(
  //   "~/set_slow_control_mode", set_slow_mode_service_callback,
  //   rmw_qos_profile_services_hist_keep_all);
  // // ------------------------------------------------------------------------------------------------

  // 发布者用于发布参考轨迹进行绘图
  trajectry_robot_state_pub_ = get_node()->create_publisher<quad_msgs::msg::RobotState>("~/trajectry_robot_state", 1);
  grf_array_pub_ = get_node()->create_publisher<quad_msgs::msg::GRFArray>("~/grf_array", 1); 

  // try
  // {
  //   // State publisher
  //   // robot_state_publisher_ = get_node()->create_publisher<quad_msgs::msg::RobotState>("robot_state_topic", 10);
  //   // 创建一个实时发布者
  //   // robot_s_publisher_ = get_node()->create_publisher<quad_msgs::msg::RobotState>("~/robot_state_topic", rclcpp::SystemDefaultsQoS());
  //   // robot_state_publisher_ = std::make_unique<RobotStatePublisher>(robot_s_publisher_);
  // }
  // catch (const std::exception & e)
  // {
  //   fprintf(
  //     stderr, "Exception thrown during publisher creation at configure stage with message : %s \n",
  //     e.what());
  //   return controller_interface::CallbackReturn::ERROR;
  // }

  // RCLCPP_INFO(get_node()->get_logger(), "configure successful");
  return controller_interface::CallbackReturn::SUCCESS;
}

// void LegController::reference_callback(const std::shared_ptr<ControllerReferenceMsg> msg)
// {
//   if (msg->joint_names.size() == params_.joints.size())
//   {
//     input_ref_.writeFromNonRT(msg);
//   }
//   else
//   {
//     RCLCPP_ERROR(
//       get_node()->get_logger(),
//       "Received %zu , but expected %zu joints in command. Ignoring message.",
//       msg->joint_names.size(), params_.joints.size());
//   }
// }

controller_interface::CallbackReturn LegController::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // clear out vectors in case of restart
  joint_torque_command_interface_.clear();
  joint_position_command_interface_.clear();
  joint_velocity_command_interface_.clear();
  joint_kd_command_interface_.clear();
  joint_kp_command_interface_.clear();

  joint_effort_state_interface_.clear();
  joint_position_state_interface_.clear();
  joint_velocity_state_interface_.clear();

  imu_state_interface_.clear();
  foot_state_interface_.clear();
  // filter_thread_running_ = true; // start the filter thread
  // assign command interfaces
  for (auto& interface : command_interfaces_)
  {
    std::string interface_name = interface.get_interface_name();
    if (const size_t pos = interface_name.find('/'); pos != std::string::npos)
    {
      command_interface_map_[interface_name.substr(pos + 1)]->push_back(interface);
    }
    else
    {
      command_interface_map_[interface_name]->push_back(interface);
    }
  }

  // assign state interfaces
  for (auto& interface : state_interfaces_)
  {
    if (interface.get_prefix_name() == params_.imu_name)
    {
      imu_state_interface_.emplace_back(interface);
    }
    else if (interface.get_prefix_name() == params_.foot_force_name)
    {
      foot_state_interface_.emplace_back(interface);
    }
    else
    {
      state_interface_map_[interface.get_interface_name()]->push_back(interface);
    }
  }

  return controller_interface::CallbackReturn::SUCCESS;
}




// controller_interface::return_type LegController::update_reference_from_subscribers()
// {
//   if (/*robot_model_ == nullptr ||*/filter_estimator_ == nullptr)
//   {
//     return controller_interface::return_type::OK;
//   }
  
//   // 接收传感器数据：last_joint_state_msg_, last_imu_msg_, last_contact_msg_
//   recv_sensor_msg(last_joint_state_msg_, last_imu_msg_, last_contact_msg_);
//   // 更新RobotState消息：last_robot_state_msg_
//   filter_estimator_->update(last_robot_state_msg_, last_joint_state_msg_, last_imu_msg_, last_contact_msg_);
//   // 发送RobotState消息
//   // if (robot_state_publisher_ && robot_state_publisher_->trylock())
//   // {
//   //   robot_state_publisher_->msg_ = last_robot_state_msg_;
//   //   robot_state_publisher_->unlockAndPublish(); // 解锁并发布消息
//   // }
//   robot_state_publisher_->publish(last_robot_state_msg_);


//   // 传入last_local_plan_msg_指针，并在腿控制器中更新局部规划消息: last_local_plan_msg_
//   // 检查消息是否为空
//   if (last_local_plan_msg_ != nullptr) {
//       // 如果消息不为空，更新局部规划消息
//       // leg_controller_->updateLocalPlanMsg(*last_local_plan_msg, rclcpp::Clock(RCL_ROS_TIME).now());
//       try {
//         // 更新局部规划消息
//         leg_controller_->updateLocalPlanMsg(last_local_plan_msg_, rclcpp::Clock(RCL_ROS_TIME).now());
//         // RCLCPP_INFO(get_node()->get_logger(), "Successfully updated RobotPlan message.");
//       } catch (const std::exception& e) {
//         RCLCPP_ERROR(get_node()->get_logger(), "Error updating RobotPlan message: %s", e.what());
//       }
//   } else {
//       // RCLCPP_WARN(get_node()->get_logger(), "Received empty RobotPlan message, skipping update.");
//       // 可以选择在此处抛出异常、跳过更新等
//   }

//   // auto current_ref = input_ref_.readFromRT();

//   // // TODO(anyone): depending on number of interfaces, use definitions, e.g., `CMD_MY_ITFS`,
//   // // instead of a loop
//   // for (size_t i = 0; i < reference_interfaces_.size(); ++i)
//   // {
//   //   if (!std::isnan((*current_ref)->displacements[i]))
//   //   {
//   //     reference_interfaces_[i] = (*current_ref)->displacements[i];

//   //     (*current_ref)->displacements[i] = std::numeric_limits<double>::quiet_NaN();
//   //   }
//   // }
//   // RCLCPP_INFO(get_node()->000get_logger(), "update_reference_from_subscribers successful");

//   return controller_interface::return_type::OK;
// }

// controller_interface::return_type LegController::update_and_write_commands(
//   const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
// {
//   if (/*robot_model_ == nullptr ||*/filter_estimator_ == nullptr)
//   {
//     return controller_interface::return_type::OK;
//   }

//   if (control_mode_ == ControlMode::INVALID)
//   { // 阻尼模式
//     percent_ = 0;
//     // is_nmpc = false;
//     for (int i = 0; i < params_.joints.size(); ++i)
//     {
//       joint_position_command_interface_[i].get().set_value(0);
//       joint_velocity_command_interface_[i].get().set_value(0);
//       joint_torque_command_interface_[i].get().set_value(0);
//       joint_kp_command_interface_[i].get().set_value(0);
//       joint_kd_command_interface_[i].get().set_value(1);
//     }
//   } 
//   else if (control_mode_ == ControlMode::FIXSTAND)
//   {
//     // legcontroller 更新：leg_command_array_msg_，grf_array_msg_
//     if (leg_controller_->computeLegCommandArray(last_robot_state_msg_, 
//           leg_command_array_msg_, grf_array_msg_) == false)
//     {
//       percent_ += 1.0 / 200.0;
//       phase = std::tanh(percent_);
//       for (int i = 0; i < params_.joints.size(); ++i)
//       {
//         joint_position_command_interface_[i].get().set_value(phase * stand_pos[i] + (1 - phase) * last_robot_state_msg_.joints.position[i]);
//         joint_velocity_command_interface_[i].get().set_value(0);
//         joint_torque_command_interface_[i].get().set_value(0);
//         joint_kp_command_interface_[i].get().set_value(phase * 60.0 + (1 - phase) * 20.0);
//         joint_kd_command_interface_[i].get().set_value(3.5);
//       }
//       // RCLCPP_INFO(get_node()->get_logger(), "computeLegCommandArray failed");
//     } 
//     else
//     {
//         percent_ = 0;
//         // is_nmpc = true;
//         // 写入local_planner的电机指令
//         write_command_msg(leg_command_array_msg_);
//         if (InverseDynamicsController *p = dynamic_cast<InverseDynamicsController *>(leg_controller_.get())) 
//         {
//           // 发送参考轨迹状态：
//           // 如果消息为空，记录日志或者采取其他错误处理措施
//           ref_state_msg_ = p->getReferenceState();
//           trajectry_robot_state_pub_->publish(ref_state_msg_);
//           grf_array_pub_->publish(grf_array_msg_);
//         }
//         // RCLCPP_INFO(get_node()->get_logger(), "computeLegCommandArray successful");
//     }
//   }
//   else if (control_mode_ == ControlMode::FIXDOWN)
//   {
//     percent_ = 0;
//     // is_nmpc = false;
//     for (int i = 0; i < params_.joints.size(); ++i)
//     {
//       joint_position_command_interface_[i].get().set_value(down_pos[i]);
//       joint_velocity_command_interface_[i].get().set_value(0);
//       joint_torque_command_interface_[i].get().set_value(0);
//       joint_kp_command_interface_[i].get().set_value(5);
//       joint_kd_command_interface_[i].get().set_value(1.5);
//     }
//   } else
//   {
//     RCLCPP_ERROR(get_node()->get_logger(), "Invalid control model");
//   }




//   // // Todo: legcontroller 更新：leg_command_array_msg_，grf_array_msg_
//   // if (last_robot_state_msg_.header.stamp.nanosec != 0 ) {
//   //   // 如果时间戳有效（非零），认为消息有效，调用 computeLegCommandArray
//   //   leg_controller_->computeLegCommandArray(
//   //       last_robot_state_msg_, leg_command_array_msg_, grf_array_msg_);
//   //   // 写入电机指令
//   //   write_command_msg(leg_command_array_msg_);
//   // } else {
//   //     RCLCPP_WARN(get_node()->get_logger(), "Received empty RobotState message, skipping computeLegCommandArray.");
//   // }
  
  
//   // RCLCPP_INFO(get_node()->get_logger(), "update_and_write_commands successful");
//   return controller_interface::return_type::OK;
// }



controller_interface::return_type LegController::update(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // if (/*robot_model_ == nullptr ||*/filter_estimator_ == nullptr)
  // {
  //   return controller_interface::return_type::OK;
  // }
  // std::lock_guard<std::mutex> lock(data_mutex_);
  // auto start = std::chrono::high_resolution_clock::now();
  
  // // 接收传感器数据：last_joint_state_msg_, last_imu_msg_, last_contact_msg_
  recv_sensor_msg(last_joint_state_msg_, last_imu_msg_, last_contact_msg_);
  // 更新RobotState消息：last_robot_state_msg_
  filter_estimator_->update(last_robot_state_msg_, last_joint_state_msg_, last_imu_msg_, last_contact_msg_);
  // Publish state
  robot_state_publisher_->publish(last_robot_state_msg_);

  // 更新控制量并发布
  switch (control_mode_)
  {
    case ControlMode::INVALID: // 阻尼模式
    {
      percent_ = 0;
      // is_nmpc = false;
      for (int i = 0; i < params_.joints.size(); ++i)
      {
        joint_position_command_interface_[i].get().set_value(0);
        joint_velocity_command_interface_[i].get().set_value(0);
        joint_torque_command_interface_[i].get().set_value(0);
        joint_kp_command_interface_[i].get().set_value(0);
        joint_kd_command_interface_[i].get().set_value(1);
      }
      break;
    }
    case ControlMode::FIXSTAND: // 固定站立模式
    {
      percent_ += 1.0 / 600.0;
      phase = std::tanh(percent_);
      for (int i = 0; i < params_.joints.size(); ++i)
      {
        joint_position_command_interface_[i].get().set_value(phase * stand_pos[i] + (1 - phase) * down_pos[i]);
        joint_velocity_command_interface_[i].get().set_value(0);
        joint_torque_command_interface_[i].get().set_value(0);
        joint_kp_command_interface_[i].get().set_value(phase * 60.0 + (1 - phase) * 20.0);
        joint_kd_command_interface_[i].get().set_value(3.5);
      }
      break;
    }
    case ControlMode::FIXDOWN: // 固定下蹲模式
    {
      percent_ = 0;
      // is_nmpc = false;
      for (int i = 0; i < params_.joints.size(); ++i)
      {
        joint_position_command_interface_[i].get().set_value(down_pos[i]);
        joint_velocity_command_interface_[i].get().set_value(0);
        joint_torque_command_interface_[i].get().set_value(0);
        joint_kp_command_interface_[i].get().set_value(5);
        joint_kd_command_interface_[i].get().set_value(1.5);
      }
      break;
    }
    case ControlMode::READY:
    {
      // legcontroller 更新：leg_command_array_msg_，grf_array_msg_
      if (leg_controller_->computeLegCommandArray(last_robot_state_msg_, leg_command_array_msg_, grf_array_msg_) == true)
      {
        percent_ = 0;
        // is_nmpc = true;
        if (InverseDynamicsController *p = dynamic_cast<InverseDynamicsController *>(leg_controller_.get())) 
        {
          // 发送参考轨迹状态：
          // 如果消息为空，记录日志或者采取其他错误处理措施
          ref_state_msg_ = p->getReferenceState();
          trajectry_robot_state_pub_->publish(ref_state_msg_);
          grf_array_pub_->publish(grf_array_msg_);
        }
        // 写入local_planner的电机指令
        write_command_msg(leg_command_array_msg_);
      }
      break;
    }
    default:
      RCLCPP_ERROR(get_node()->get_logger(), "Invalid control model");
      break;
  }

  // // 检验是否超出更新频率
  // auto end = std::chrono::high_resolution_clock::now();
  // double duration_ms = std::chrono::duration<double, std::milli>(end - start).count();

  // if (duration_ms > (1.0/params_.update_rate)) { // 实际update的更新时间
  //   RCLCPP_WARN(get_node()->get_logger(), "Update loop overran: %.2f ms", duration_ms);
  // }
  return controller_interface::return_type::OK;
}

// std::vector<hardware_interface::CommandInterface> LegController::on_export_reference_interfaces()
// {
//   reference_interfaces_.resize(params_.joints.size() * params_.command_interfaces.size(), std::numeric_limits<double>::quiet_NaN());

//   std::vector<hardware_interface::CommandInterface> reference_interfaces;
//   reference_interfaces.reserve(reference_interfaces_.size());

//   size_t i = 0;
//   for (const auto & joint : params_.joints)
//   {
//     for (const auto & command_interface : params_.command_interfaces)
//     {
//       reference_interfaces.push_back(hardware_interface::CommandInterface(
//       get_node()->get_name(), joint + "/" + command_interface,
//       &reference_interfaces_[i]));
//       ++i;
//     }
//   }

//   return reference_interfaces;
// }

// bool LegController::on_set_chained_mode(bool chained_mode)
// {
//   // Always accept switch to/from chained mode
//   return true || chained_mode;
// }

void LegController::recv_sensor_msg(sensor_msgs::msg::JointState& joint_state_msg,
                    sensor_msgs::msg::Imu& imu_msg,
                    quad_msgs::msg::ContactMode& contact_msg_)
{
  // if (!joint_state_msg.position.empty()) {
        rclcpp::Time now = rclcpp::Clock(RCL_ROS_TIME).now();
        joint_state_msg.header.stamp = now;
        imu_msg.header.stamp = now;
        contact_msg_.header.stamp = now;
        // 读取机器人的状态
        for (int i = 0; i < 12; i++) {
            joint_state_msg.name[i] = params_.joints[i];
            joint_state_msg.position[i] = joint_position_state_interface_[i].get().get_value();
            joint_state_msg.velocity[i] = joint_velocity_state_interface_[i].get().get_value();
            joint_state_msg.effort[i] = joint_effort_state_interface_[i].get().get_value();
        }
        // RCLCPP_INFO(get_node()->get_logger(), "Update joint state successfully!");  

        imu_msg.orientation.w = imu_state_interface_[0].get().get_value(); // 实数部分
        imu_msg.orientation.x = imu_state_interface_[1].get().get_value();  
        imu_msg.orientation.y = imu_state_interface_[2].get().get_value();
        imu_msg.orientation.z = imu_state_interface_[3].get().get_value();
        imu_msg.angular_velocity.x = imu_state_interface_[4].get().get_value();
        imu_msg.angular_velocity.y = imu_state_interface_[5].get().get_value();
        imu_msg.angular_velocity.z = imu_state_interface_[6].get().get_value();
        imu_msg.linear_acceleration.x = imu_state_interface_[7].get().get_value();
        imu_msg.linear_acceleration.y = imu_state_interface_[8].get().get_value();
        imu_msg.linear_acceleration.z = imu_state_interface_[9].get().get_value();
        
        double footforce;
        for (int i = 0; i < 4; i++) // Fl Fr Rl Rr
        {
          footforce = foot_state_interface_[i].get().get_value();
          // RCLCPP_INFO(get_node()->get_logger(), "foot force %d: %f", i, footforce);
          contact_msg_.leg_contacts[i].header.stamp = now;
          contact_msg_.leg_contacts[i].contact_forces = footforce;
          double contact_offset    = 5.0;   // 举例：小于等于 5N 时认为 0
          double contact_threshold = 35.0;  // 举例：大于等于 35N 时认为 1
          if (footforce <= contact_offset)
          {
            contact_msg_.leg_contacts[i].contact_state = false;
            contact_msg_.leg_contacts[i].contact_prob = 0.0;
          } else if (footforce >= contact_threshold) 
          {
            contact_msg_.leg_contacts[i].contact_state = true; // 足端接触
            contact_msg_.leg_contacts[i].contact_prob = 1.0;
          } else
          {
            contact_msg_.leg_contacts[i].contact_state = true; // 足端接触
            contact_msg_.leg_contacts[i].contact_prob = (footforce - contact_offset) / (contact_threshold - contact_offset);
          }
          // if (footforce > 0) // 根据宇树传感器读数确定为16
          // {
          //   contact_msg_.leg_contacts[i].contact_state = true; // 足端接触
          //   contact_msg_.leg_contacts[i].contact_prob = 1.0;  // Todo:待修改，根据波形计算
          // }
          // else
          // {
          //   contact_msg_.leg_contacts[i].contact_state = false; // 足端未接触
          //   contact_msg_.leg_contacts[i].contact_prob = 0.0;  // Todo:待修改
          // }
        }
  
}

// void LegController::processStateAndFiltering()
// {
//   // while (filter_thread_running_) {
//   //   // 这里进行滤波处理
//   //   // 接收传感器数据：last_joint_state_msg_, last_imu_msg_, last_contact_msg_
//   //   std::lock_guard<std::mutex> lock(data_mutex_);
//   //   recv_sensor_msg(last_joint_state_msg_, last_imu_msg_, last_contact_msg_);
//   //   // 更新RobotState消息：last_robot_state_msg_
//   //   filter_estimator_->update(last_robot_state_msg_, last_joint_state_msg_, last_imu_msg_, last_contact_msg_);
//   //   std::this_thread::sleep_for(std::chrono::milliseconds(8));  // 每次处理等待 2 毫秒，达到 500Hz

//   // }
// }


void LegController::write_motor_command_msg(double* pos_setpoint, double* vel_setpoint, double* ff,
                         double* kp, double* kd)
{
  for (int i = 0; i < 12; i++)
  {
    joint_torque_command_interface_[i].get().set_value(ff[i]);
    joint_position_command_interface_[i].get().set_value(pos_setpoint[i]);
    joint_velocity_command_interface_[i].get().set_value(vel_setpoint[i]);
    joint_kp_command_interface_[i].get().set_value(kp[i]);
    joint_kd_command_interface_[i].get().set_value(kd[i]);
  }
}

void LegController::write_command_msg(quad_msgs::msg::LegCommandArray& leg_command_array_msg_)
{
  // if (!leg_command_array_msg_.leg_commands.empty()) {
    // 写入电机指令：tau = tau_ff + kp * (pos_setpoint - pos) + kd * (vel_setpoint - vel)
    for (int i = 0; i < 4; i++) {
      for (int j = 0; j < 3; j++) {
        joint_torque_command_interface_[i * 3 + j].get().set_value(leg_command_array_msg_.leg_commands.at(i).motor_commands.at(j).torque_ff);
        joint_position_command_interface_[i * 3 + j].get().set_value(leg_command_array_msg_.leg_commands.at(i).motor_commands.at(j).pos_setpoint);
        joint_velocity_command_interface_[i * 3 + j].get().set_value(leg_command_array_msg_.leg_commands.at(i).motor_commands.at(j).vel_setpoint);
        joint_kp_command_interface_[i * 3 + j].get().set_value(leg_command_array_msg_.leg_commands.at(i).motor_commands.at(j).kp);
        joint_kd_command_interface_[i * 3 + j].get().set_value(leg_command_array_msg_.leg_commands.at(i).motor_commands.at(j).kd);
      }
    }
  // } else {
  //     RCLCPP_WARN(get_node()->get_logger(), "Command messages are empty.");
  //     return;
  // }
}



controller_interface::CallbackReturn LegController::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  release_interfaces();
  // // 停止滤波线程
  // filter_thread_running_ = false;
  // if (filter_thread_.joinable()) {
  //     filter_thread_.join(); // 等待滤波线程结束
  // }
  return controller_interface::CallbackReturn::SUCCESS;
}

}  // namespace leg_controller

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(leg_controller::LegController, controller_interface::ControllerInterface)
