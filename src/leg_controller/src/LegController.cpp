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

namespace
{  // utility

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

}  // namespace

namespace leg_controller
{
LegController::LegController() : controller_interface::ChainableControllerInterface() {}

controller_interface::CallbackReturn LegController::on_init()
{
  // control_mode_.initRT(control_mode_type::FAST);
  RCLCPP_INFO(get_node()->get_logger(), "on_init called.");
  try
  {
    param_listener_ = std::make_shared<::LegController::ParamListener>(get_node());
    RCLCPP_INFO(get_node()->get_logger(), "Controller Manager Update Rate: %ld Hz", param_listener_->get_params().update_rate);
  }
  catch (const std::exception & e)
  {
    fprintf(stderr, "Exception thrown during controller's init with message: %s \n", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn LegController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{

  // Reference Subscriber
  control_input_subscription_ = get_node()->create_subscription<quad_msgs::msg::Inputs>(
      "/control_input", 10, [this](const quad_msgs::msg::Inputs::SharedPtr msg) {
        // Handle message
        control_inputs_.command = msg->command;
        control_inputs_.lx = msg->lx;
        control_inputs_.ly = msg->ly;
        control_inputs_.rx = msg->rx;
        control_inputs_.ry = msg->ry;
        control_inputs_.roll = msg->roll;
        control_inputs_.pitch = msg->pitch;
      });

  robot_description_subscription_ = get_node()->create_subscription<std_msgs::msg::String>(
      "/robot_description", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local(),
      [this](const std_msgs::msg::String::SharedPtr msg) {
        // 回调内容
        robot_model_  = std::make_shared<quad_utils::QUADKD>(msg->data, params_.feet_names, params_.base_name);
      });

  params_ = param_listener_->get_params();

  // state_joints_ = params_.joints;

  // topics QoS
  auto subscribers_qos = rclcpp::SystemDefaultsQoS();
  subscribers_qos.keep_last(1);
  subscribers_qos.best_effort();

  // // Reference Subscriber
  // ref_subscriber_ = get_node()->create_subscription<ControllerReferenceMsg>(
  //   "~/reference", subscribers_qos,
  //   std::bind(&LegController::reference_callback, this, std::placeholders::_1));

  // std::shared_ptr<ControllerReferenceMsg> msg = std::make_shared<ControllerReferenceMsg>();
  // reset_controller_reference_msg(msg, params_.joints);
  // input_ref_.writeFromNonRT(msg);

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

  // try
  // {
  //   // State publisher
  //   s_publisher_ =
  //     get_node()->create_publisher<ControllerStateMsg>("~/state", rclcpp::SystemDefaultsQoS());
  //   state_publisher_ = std::make_unique<ControllerStatePublisher>(s_publisher_);
  // }
  // catch (const std::exception & e)
  // {
  //   fprintf(
  //     stderr, "Exception thrown during publisher creation at configure stage with message : %s \n",
  //     e.what());
  //   return controller_interface::CallbackReturn::ERROR;
  // }

  // // TODO(anyone): Reserve memory in state publisher depending on the message type
  // state_publisher_->lock();
  // state_publisher_->msg_.header.frame_id = params_.joints[0];
  // state_publisher_->unlock();

  RCLCPP_INFO(get_node()->get_logger(), "configure successful");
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

std::vector<hardware_interface::CommandInterface> LegController::on_export_reference_interfaces()
{
  reference_interfaces_.resize(params_.joints.size() * params_.command_interfaces.size(), std::numeric_limits<double>::quiet_NaN());

  std::vector<hardware_interface::CommandInterface> reference_interfaces;
  reference_interfaces.reserve(reference_interfaces_.size());

  size_t i = 0;
  for (const auto & joint : params_.joints)
  {
    for (const auto & command_interface : params_.command_interfaces)
    {
      reference_interfaces.push_back(hardware_interface::CommandInterface(
      get_node()->get_name(), joint + "/" + command_interface,
      &reference_interfaces_[i]));
      ++i;
    }
  }

  return reference_interfaces;
}

bool LegController::on_set_chained_mode(bool chained_mode)
{
  // Always accept switch to/from chained mode
  return true || chained_mode;
}

controller_interface::CallbackReturn LegController::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // Set default value in command
  // reset_controller_reference_msg(*(input_ref_.readFromRT()), state_joints_);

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

controller_interface::CallbackReturn LegController::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  release_interfaces();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type LegController::update_reference_from_subscribers()
{

  if (robot_model_ == nullptr || robot_model_.mass_ == 0)
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Robot model is not initialized. Cannot update reference.");
    return controller_interface::return_type::OK;
  }
  
  // 读取机器人的状态
  





  // auto current_ref = input_ref_.readFromRT();

  // // TODO(anyone): depending on number of interfaces, use definitions, e.g., `CMD_MY_ITFS`,
  // // instead of a loop
  // for (size_t i = 0; i < reference_interfaces_.size(); ++i)
  // {
  //   if (!std::isnan((*current_ref)->displacements[i]))
  //   {
  //     reference_interfaces_[i] = (*current_ref)->displacements[i];

  //     (*current_ref)->displacements[i] = std::numeric_limits<double>::quiet_NaN();
  //   }
  // }
  RCLCPP_INFO(get_node()->get_logger(), "update_reference_from_subscribers successful");

  return controller_interface::return_type::OK;
}

controller_interface::return_type LegController::update_and_write_commands(
  const rclcpp::Time & time, const rclcpp::Duration & /*period*/)
{
  // TODO(anyone): depending on number of interfaces, use definitions, e.g., `CMD_MY_ITFS`,
  // instead of a loop
  // for (size_t i = 0; i < command_interfaces_.size(); ++i)
  // {
  //   if (!std::isnan(reference_interfaces_[i]))
  //   {
  //     if (*(control_mode_.readFromRT()) == control_mode_type::SLOW)
  //     {
  //       reference_interfaces_[i] /= 2;
  //     }
  //     command_interfaces_[i].set_value(reference_interfaces_[i]);

  //     reference_interfaces_[i] = std::numeric_limits<double>::quiet_NaN();
  //   }
  // }

  // if (state_publisher_ && state_publisher_->trylock())
  // {
  //   state_publisher_->msg_.header.stamp = time;
  //   state_publisher_->msg_.set_point = command_interfaces_[CMD_MY_ITFS].get_value();

  //   state_publisher_->unlockAndPublish();
  // }
  RCLCPP_INFO(get_node()->get_logger(), "update_and_write_commands successful");
  return controller_interface::return_type::OK;
}

}  // namespace leg_controller

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  leg_controller::LegController, controller_interface::ChainableControllerInterface)
