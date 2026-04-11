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
  } else if (control_mode_ == ControlMode::FIXSTAND && control_inputs_.command == 3) // 步态
  {
    control_mode_ = ControlMode::READY; // FIXSTAND状态，输入3，进入READY状态
  } else if (control_mode_ == ControlMode::READY && control_inputs_.command == 2)
  {
    control_mode_ = ControlMode::FIXSTAND; // READY状态，输入2，回到FIXSTAND状态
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
  last_robot_state_msg_.header.stamp = clock.now();

  grf_array_msg_.vectors.resize(4);
  grf_array_msg_.points.resize(4);
  grf_array_msg_.contact_states.resize(4);
  grf_array_msg_.header.frame_id = "map";

  leg_command_array_msg_.leg_commands.resize(4);
  leg_command_array_msg_.leg_commands[0].motor_commands.resize(3);
  leg_command_array_msg_.leg_commands[1].motor_commands.resize(3);
  leg_command_array_msg_.leg_commands[2].motor_commands.resize(3);
  leg_command_array_msg_.leg_commands[3].motor_commands.resize(3);

  quad_utils::loadLifecycleParam(get_node(), "torque_limit", torque_limits_);
  // RCLCPP_INFO(get_node()->get_logger(), "torque_limits: %f, %f, %f", torque_limits_[0], torque_limits_[1], torque_limits_[2]);

  // 初始化控制模式
  control_mode_ = ControlMode::INVALID;
  // Reference Subscriber, 回调函数用于ControlMode切换
  control_input_subscription_ = get_node()->create_subscription<quad_msgs::msg::Inputs>(
      "/control_input", 1, std::bind(&LegController::controlModeCallback, this, std::placeholders::_1));
  // filter_estimator_ = std::make_shared<FilterEstimator>(get_node());         // 初始化滤波器
  filter_estimator_ = std::make_shared<Go2BasicKF>(get_node());         // 初始化滤波器

  leg_controller_ = std::make_shared<InverseDynamicsController>(get_node()); // 初始化腿控制器

  // leg_controller_ = std::make_shared<GrfPdController>(get_node()); // 初始化腿控制器
  robot_plan_subscription_ = get_node()->create_subscription<quad_msgs::msg::RobotPlan>(
    "/local_planner/robot_plan", rclcpp::QoS(1).best_effort().reliable().keep_last(1),
    [this](const quad_msgs::msg::RobotPlan::SharedPtr msg) {
      last_local_plan_msg_ = msg;
      rclcpp::Time t_now = clock.now();
      leg_controller_->updateLocalPlanMsg(last_local_plan_msg_, t_now);
      // if (control_mode_ == ControlMode::FIXSTAND)
      // {
      //   control_mode_ = ControlMode::READY; // 接收到轨迹后，进入READY状态
      // }
    });
  // 创建一个发布者
  robot_state_publisher_ = get_node()->create_publisher<quad_msgs::msg::RobotState>("~/robot_state_topic", 1);

  contact_msg_publisher_ = get_node()->create_publisher<quad_msgs::msg::ContactMode>("~/contact_msg_topic", 1);
  // // ------------------------------------------------------------------------------------------------
  // 发布者用于发布参考轨迹进行绘图
  trajectry_robot_state_pub_ = get_node()->create_publisher<quad_msgs::msg::RobotState>("~/trajectry_robot_state", 1);
  grf_array_pub_ = get_node()->create_publisher<quad_msgs::msg::GRFArray>("~/grf_array", 1); 
  leg_command_pub_ = get_node()->create_publisher<quad_msgs::msg::LegCommandArray>("~/leg_command_array", 1);

  // RCLCPP_INFO(get_node()->get_logger(), "configure successful");
  return controller_interface::CallbackReturn::SUCCESS;
}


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


controller_interface::return_type LegController::update(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // // Start the timer 开始计时，update耗时为0.07ms-0.13ms
  // quad_utils::FunctionTimer timer(__FUNCTION__);
  
  // // 接收传感器数据：last_joint_state_msg_, last_imu_msg_, last_contact_msg_
  recv_sensor_msg(last_joint_state_msg_, last_imu_msg_, last_contact_msg_);

  // 更新RobotState消息：last_robot_state_msg_
  // filter_estimator_->update(last_robot_state_msg_, last_joint_state_msg_, last_imu_msg_, last_contact_msg_);
  // state estimation
  if (!filter_estimator_->is_inited()) {
      filter_estimator_->init_state(last_joint_state_msg_);
  } else {
      filter_estimator_->update(last_robot_state_msg_, last_joint_state_msg_, last_imu_msg_, last_contact_msg_);
  }

  // Compute the leg command and publish if updateControl success
  if (updateControl())
  {
    sendControl();
    // 新增：把包含力矩指令的消息发布出去录 bag
    leg_command_pub_->publish(leg_command_array_msg_);
  }

  // Publish state
  robot_state_publisher_->publish(last_robot_state_msg_);
  // double compute_time_ = 1000.0 * timer.reportSilent();
  // RCLCPP_WARN(rclcpp::get_logger("estimation"), "Update : %.2f ms", compute_time_);

  return controller_interface::return_type::OK;
}


bool LegController::safetycheck(sensor_msgs::msg::Imu imu_msg)
{
  // 判断四足机器人是否摔倒，摔倒返回false, 否则返回true
  // 参数可调
  const double tilt_fallen_deg  = 70.0; // 倾角大于该值 => 可能摔倒
  const double g = 9.80665;

  // 1. 从四元数提取机体"Z轴向上"与世界Z轴的夹角
  double qw = imu_msg.orientation.w;
  double qx = imu_msg.orientation.x;
  double qy = imu_msg.orientation.y;
  double qz = imu_msg.orientation.z;

  // 机体Z轴在世界坐标中的方向（旋转矩阵第三列）
  double R33 = qw*qw - qx*qx - qy*qy + qz*qz;
  R33 = std::clamp(R33, -1.0, 1.0);
  double tilt_rad = std::acos(R33); // 与世界Z轴夹角
  double tilt_deg = tilt_rad * 180.0 / M_PI;

  // 3. 倾角判定
  bool fallen;
  // 进入摔倒状态条件
  if (tilt_deg > tilt_fallen_deg) {
      fallen = true;
  } else {
      fallen = false;
  }
  // 返回true表示安全，false表示摔倒
  return !fallen;
}

void LegController::recv_sensor_msg(sensor_msgs::msg::JointState& joint_state_msg,
                    sensor_msgs::msg::Imu& imu_msg,
                    quad_msgs::msg::ContactMode& contact_msg_)
{
  // if (!joint_state_msg.position.empty()) {
        rclcpp::Time now = clock.now();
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
        
        for (int i = 0; i < 4; i++) // Fl Fr Rl Rr
        {
          contact_msg_.leg_contacts[i].header.stamp = now;
          contact_msg_.leg_contacts[i].contact_forces = foot_state_interface_[i].get().get_value();
          // RCLCPP_INFO(get_node()->get_logger(), "Foot contact forces [%d]: %.2f", i, contact_msg_.leg_contacts[i].contact_forces);
          contact_msg_.leg_contacts[i].contact_prob = std::min(std::max((last_contact_msg_.leg_contacts[i].contact_forces) / (30.0 - 0.0), 0.0), 1.0); 
          if (control_mode_ == ControlMode::READY || control_mode_ == ControlMode::FIXSTAND)
          {
            if (contact_msg_.leg_contacts[i].contact_prob < 0.5) {
                last_robot_state_msg_.feet.feet[i].contact = false; // 不接触
            } else {
                last_robot_state_msg_.feet.feet[i].contact = true;  // 接触
            }
          } else
          {
            contact_msg_.leg_contacts[i].contact_state = true; // 足端接触
            contact_msg_.leg_contacts[i].contact_prob = 1.0;
          }
        }
        // 发布足端接触模式消息
        contact_msg_publisher_->publish(contact_msg_);
}



void LegController::loadMotorCommandMsg(double pos_setpoint, double vel_setpoint, double ff,
                         double kp, double kd, quad_msgs::msg::MotorCommand &msg)
{
  // Load commands
  msg.pos_setpoint = pos_setpoint;
  msg.vel_setpoint = vel_setpoint;
  msg.torque_ff = ff;
  msg.kp = kp;
  msg.kd = kd;
}

bool LegController::updateControl()
{
  // Check if state machine should be skipped
  bool valid_cmd = true;

  // 安全检验
  if (!safetycheck(last_imu_msg_))
  {
    control_mode_ = ControlMode::INVALID;
  }

  if (last_robot_state_msg_.joints.position.empty()) {
    return false;
  }

  // 更新leg_command_array_msg_
  switch (control_mode_)
  {
    case ControlMode::INVALID: // 阻尼模式
    {
      percent_ = 0;
      for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 3; j++) {
          loadMotorCommandMsg(0, 0, 0, 0, 1, leg_command_array_msg_.leg_commands.at(i).motor_commands.at(j));
        }
      }
      break;
    }
    case ControlMode::FIXSTAND: // 固定站立模式
    {
      percent_ += 1.0 / 600.0;
      phase = std::tanh(percent_);
      for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 3; j++) {
          int joint_idx = 3 * i + j;
          double pos_setpoint = phase * stand_pos[joint_idx] + (1 - phase) * down_pos[joint_idx];
          double kp_stand = phase * 60.0 + (1 - phase) * 20.0;
          loadMotorCommandMsg(pos_setpoint, 0, 0, kp_stand, 3.5, leg_command_array_msg_.leg_commands.at(i).motor_commands.at(j));
        }
      }
      break;
    }
    case ControlMode::FIXDOWN: // 固定下蹲模式
    {
      percent_ = 0;
      for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 3; j++) {
          int joint_idx = 3 * i + j;
          loadMotorCommandMsg(down_pos[joint_idx], 0, 0, 5, 1.5, leg_command_array_msg_.leg_commands.at(i).motor_commands.at(j));
        }
      }
      break;
    }
    case ControlMode::READY:
    {
      percent_ = 0;
      // legcontroller 更新：leg_command_array_msg_，grf_array_msg_
      if (leg_controller_->computeLegCommandArray(last_robot_state_msg_, leg_command_array_msg_, grf_array_msg_) == true)
      {
        if (InverseDynamicsController *p = dynamic_cast<InverseDynamicsController *>(leg_controller_.get())) 
        {
          // 发送参考轨迹状态：
          // 如果消息为空，记录日志或者采取其他错误处理措施
          ref_state_msg_ = p->getReferenceState();
          trajectry_robot_state_pub_->publish(ref_state_msg_);
          grf_array_pub_->publish(grf_array_msg_);
        }
      } else // stand
      {
        for (int i = 0; i < 4; i++) {
          for (int j = 0; j < 3; j++) {
            int joint_idx = 3 * i + j;
            loadMotorCommandMsg(stand_pos[joint_idx], 0, 0, 10, 1, leg_command_array_msg_.leg_commands.at(i).motor_commands.at(j));
          }
        }
      }
      break;
    }
    default:
      RCLCPP_ERROR(get_node()->get_logger(), "Invalid control model");
      return false;
  }

  // 添加leg_command_array_msg_约束
  const int knee_idx = 2;
  const int knee_soft_ub = -0.84; // 膝关节上限
  const int knee_soft_ub_kd = 50.0;
  // Define vectors for joint positions and velocities
  Eigen::VectorXd joint_positions(12),
      joint_velocities(12), body_state(12);

  joint_positions.setZero();
  joint_velocities.setZero();
  quad_utils::vectorToEigen(last_robot_state_msg_.joints.position,
                            joint_positions);
  quad_utils::vectorToEigen(last_robot_state_msg_.joints.velocity,
                            joint_velocities);
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 3; ++j) {
      int joint_idx = 3 * i + j;
      // Add soft joint limit for knees
      if (j == knee_idx && joint_positions(joint_idx) > knee_soft_ub) {
        RCLCPP_INFO(get_node()->get_logger(), "Leg %d motor %d: position = %5.3f Nm exceeds soft upper limit of %5.3f Nm",
            i, j, joint_positions(joint_idx), knee_soft_ub);
        leg_command_array_msg_.leg_commands.at(i)
            .motor_commands.at(j)
            .torque_ff = std::max(
            leg_command_array_msg_.leg_commands.at(i)
                    .motor_commands.at(j)
                    .torque_ff -
                knee_soft_ub_kd * (joint_positions(joint_idx) - knee_soft_ub),
            -torque_limits_[j]);
      }
      quad_msgs::msg::MotorCommand cmd =
          leg_command_array_msg_.leg_commands.at(i).motor_commands.at(j);
      
      double pos_component =
          cmd.kp * (cmd.pos_setpoint - joint_positions[joint_idx]);
      double vel_component =
          cmd.kd * (cmd.vel_setpoint - joint_velocities[joint_idx]);    

      double fb_component = pos_component + vel_component;
      double effort = fb_component + cmd.torque_ff;
      double fb_ratio =
          abs(fb_component) / (abs(fb_component) + abs(cmd.torque_ff));
      if (abs(cmd.torque_ff) >= torque_limits_[j]) {
        RCLCPP_WARN(get_node()->get_logger(),
            "Leg %d motor %d: ff effort = %5.3f Nm exceeds threshold of %5.3f Nm,"
            "protection activated",
            i, j, cmd.torque_ff, torque_limits_[j]);
        control_mode_ = ControlMode::INVALID;
        return false;
      }

      // if (abs(effort) >= torque_limits_[j]) {
      //   RCLCPP_WARN(get_node()->get_logger(),
      //       "Leg %d motor %d: total effort = %5.3f Nm exceeds threshold of "
      //       "%5.3f Nm, protection activated",
      //       i, j, effort, torque_limits_[j]);
      //   effort =
      //       std::min(std::max(effort, -torque_limits_[j]), torque_limits_[j]);
      //   control_mode_ = ControlMode::INVALID;
      //   return false;
      // }
      leg_command_array_msg_.leg_commands.at(i)
          .motor_commands.at(j)
          .pos_component = pos_component;

      leg_command_array_msg_.leg_commands.at(i)
          .motor_commands.at(j)
          .vel_component = vel_component;
      leg_command_array_msg_.leg_commands.at(i)
          .motor_commands.at(j)
          .fb_component = fb_component;
      leg_command_array_msg_.leg_commands.at(i).motor_commands.at(j).effort =
          effort;
      leg_command_array_msg_.leg_commands.at(i).motor_commands.at(j).fb_ratio =
          fb_ratio;
    }
  }

  return valid_cmd;
}


void LegController::sendControl()
{
  // Send command to the robot
  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 3; j++) {
      quad_msgs::msg::LegCommand leg_command = leg_command_array_msg_.leg_commands.at(i);
      joint_torque_command_interface_[i * 3 + j].get().set_value(leg_command.motor_commands.at(j).torque_ff);
      joint_position_command_interface_[i * 3 + j].get().set_value(leg_command.motor_commands.at(j).pos_setpoint);
      joint_velocity_command_interface_[i * 3 + j].get().set_value(leg_command.motor_commands.at(j).vel_setpoint);
      joint_kp_command_interface_[i * 3 + j].get().set_value(leg_command.motor_commands.at(j).kp);
      joint_kd_command_interface_[i * 3 + j].get().set_value(leg_command.motor_commands.at(j).kd);
    }
  }
}



controller_interface::CallbackReturn LegController::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  release_interfaces();
  return controller_interface::CallbackReturn::SUCCESS;
}

}  // namespace leg_controller

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(leg_controller::LegController, controller_interface::ControllerInterface)
