#include "leg_controller/legcontrollers/inverse_dynamics_controller.hpp"

InverseDynamicsController::InverseDynamicsController(rclcpp_lifecycle::LifecycleNode::SharedPtr node_) : LegControllerBase(node_) {}

bool InverseDynamicsController::computeLegCommandArray(
    const quad_msgs::msg::RobotState &robot_state_msg,
    quad_msgs::msg::LegCommandArray &leg_command_array_msg,
    quad_msgs::msg::GRFArray &grf_array_msg) {
    rclcpp::Duration time_diff =  rclcpp::Clock(RCL_ROS_TIME).now() - last_local_plan_msg_->header.stamp;
    if ((last_local_plan_msg_ == NULL) || (time_diff.seconds() >= 0.1)) 
    {
        // RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "ID node didn't receive a valid local plan message, or the message is too old!");
        return false; // 没收到规划消息或者规划消息太久远，都返回false
    } 
    else 
    {
        leg_command_array_msg.leg_commands.resize(num_feet_);

        // Define vectors for joint positions and velocities
        Eigen::VectorXd joint_positions(3 * num_feet_), joint_velocities(3 * num_feet_), 
                        foot_positions(3 * num_feet_), foot_velocities(3 * num_feet_);
        
        quad_utils::vectorToEigen(robot_state_msg.joints.position, joint_positions);
        quad_utils::vectorToEigen(robot_state_msg.joints.velocity, joint_velocities);
        quad_utils::multiFootStateMsgToEigen(robot_state_msg.feet, foot_positions,
                                            foot_velocities);

        VecM<double, 37> x; // Pinocchio state vector
        x = quad_utils::RobotStateMsgToPinocchioState(robot_state_msg);

        // Initialize variables for ff and fb
        Eigen::VectorXd tau_array(3 * num_feet_),
            tau_swing_leg_array(3 * num_feet_);

        rclcpp::Time state_timestamp(last_local_plan_msg_->state_timestamp);
        rclcpp::Time controlnow = rclcpp::Clock(RCL_ROS_TIME).now();
        time_diff =  controlnow - state_timestamp;
        double t_now = time_diff.seconds();  // Use time of state - RECOMMENDED

        rclcpp::Time t_begin = last_local_plan_msg_->states.front().header.stamp;

        RCLCPP_INFO(rclcpp::get_logger("legcontroller"), "now() =%f, state_timestamp = %f, t_begin = %f, t_now = %f", controlnow, state_timestamp, t_begin, t_now);
        RCLCPP_INFO(rclcpp::get_logger("legcontroller"), "now() =%f", rclcpp::Clock(RCL_ROS_TIME).now());
        
        rclcpp::Time t_end = last_local_plan_msg_->states.back().header.stamp;
        time_diff =  t_end - t_begin;
        if ((t_now < 0.0) ||
            (t_now > time_diff.seconds())) 
        {
            RCLCPP_ERROR(rclcpp::get_logger("leg_command_compute"), "ID node couldn't find the correct ref state!");  
            // return false; // 没找到合适的状态
        }

        // Interpolate the local plan to get the reference state and ff GRF
        rclcpp::Time t_state1, t_state2;
        rclcpp::Duration diff1 = rclcpp::Duration::from_seconds(0);
        rclcpp::Duration diff2 = rclcpp::Duration::from_seconds(0); 
        rclcpp::Duration diff21 = rclcpp::Duration::from_seconds(0);
        for (int i = 0; i < last_local_plan_msg_->states.size() - 1; i++) 
        {
            
            t_state1 = last_local_plan_msg_->states[i].header.stamp;
            t_state2 = last_local_plan_msg_->states[i + 1].header.stamp;
            diff1 = t_state1 - t_begin;
            diff2 = t_state2 - t_begin;
            if ((t_now >= diff1.seconds()) && (t_now < diff2.seconds())) 
            {
                diff21 = t_state2 - t_state1;
                double t_interp = (t_now - diff1.seconds()) / 
                                  (diff21.seconds());
                // Linearly interpolate between states, ref_state_msg_为插值后的状态
                quad_utils::interpRobotState(last_local_plan_msg_->states[i],
                                            last_local_plan_msg_->states[i + 1],
                                            t_interp, ref_state_msg_);
                RCLCPP_INFO(rclcpp::get_logger("legcontroller"), " i = %d, t_interp = %f", i, t_interp);
                // ZOH on GRFs
                grf_array_msg = last_local_plan_msg_->grfs[i];
                break;
            }
        }
        // quad_utils::interpRobotState(last_local_plan_msg_->states[0],
        //                             last_local_plan_msg_->states[1],
        //                             0, ref_state_msg_);

        // grf_array_msg = last_local_plan_msg_->grfs[0];
        // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Interpolated reference state and GRF array.");

        // Declare plan and state data as Eigen vectors
        Eigen::VectorXd ref_body_state(12), grf_array(3 * num_feet_),
            ref_foot_positions(3 * num_feet_), ref_foot_velocities(3 * num_feet_),
            ref_foot_acceleration(3 * num_feet_);  // 加速度

        // Load plan and state data from messages
        quad_utils::multiFootStateMsgToEigen(
            ref_state_msg_.feet, ref_foot_positions, ref_foot_velocities,
            ref_foot_acceleration);
        // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Loaded reference foot positions, velocities, and accelerations.");
        grf_array = quad_utils::grfArrayMsgToEigen(grf_array_msg);
        // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Loaded reference GRF array.");
        if (last_grf_array_.norm() >= 1e-3) {
        grf_array = grf_exp_filter_const_ * grf_array.array() +
                    (1 - grf_exp_filter_const_) * last_grf_array_.array();
        quad_utils::eigenToGRFArrayMsg(grf_array, ref_state_msg_.feet,
                                        grf_array_msg);
        }

        // Load contact mode
        std::vector<int> contact_mode(num_feet_);
        for (int i = 0; i < num_feet_; i++) {
            contact_mode[i] = ref_state_msg_.feet.feet[i].contact;
        }
        // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Loaded contact mode.");

        // ------------------------------------------------------------------------
        // Compute joint torquesm， 输出tau_array
        
        Eigen::VectorXd swing_kp_cart_eig, swing_kd_cart_eig,
            swing_cart_fb(3 * num_feet_);
        // Convert gains to eigen vectors for easier math
        quad_utils::vectorToEigen(swing_kp_cart_, swing_kp_cart_eig);
        quad_utils::vectorToEigen(swing_kd_cart_, swing_kd_cart_eig);

        // Compute PD feedback in cartesian space
        swing_cart_fb = swing_kp_cart_eig.replicate<4, 1>().asDiagonal() * (
                            ref_foot_positions - foot_positions) +
                        swing_kd_cart_eig.replicate<4, 1>().asDiagonal() * (
                            ref_foot_velocities - foot_velocities);

        for (int i = 0; i < num_feet_; ++i) {
            if (contact_mode[i] == 0) {
                grf_array(3 * i) = - swing_cart_fb(3 * i);
                grf_array(3 * i + 1) = - swing_cart_fb(3 * i + 1);
                grf_array(3 * i + 2) = - swing_cart_fb(3 * i + 2);
            }
        }

        // // Transform PD into joint space
        // // Compute jacobians
        // DMat<double> jacobian(12, 18); // nu = 12 rows for 4 feet, nq = 18 columns for full state
        // quadKD_->get_footJacobiansBodyAngVel(jacobian, x.head<19>());
        // swing_cart_fb = -jacobian.block(0, 6, 3 * num_feet_, 3 * num_feet_).transpose() * swing_cart_fb;


        // quadKD_->computeInverseDynamics(x, ref_foot_acceleration, grf_array,
        //                                 contact_mode, tau_array); // 待修改
        quadKD_->computeTorque(x, grf_array, tau_array);

        // // 输出grf_array
        std::ostringstream oss;
        oss << "grf_array: [";
        for (int i = 0; i < grf_array.size(); ++i) {
            oss << grf_array(i);
            if (i < grf_array.size() - 1) oss << ", ";
        }
        oss << "]";
        RCLCPP_INFO(rclcpp::get_logger("leg_controller"), "%s", oss.str().c_str());

        // // 输出contact_mode
        oss.str("");
        oss << "contact_mode: [";
        for (int i = 0; i < contact_mode.size(); ++i) {
            oss << contact_mode[i];
            if (i < contact_mode.size() - 1) oss << ", ";
        }
        oss << "]";
        RCLCPP_INFO(rclcpp::get_logger("leg_controller"), "%s", oss.str().c_str());

        // 输出tau_array
        // oss.str("");
        // oss << "tau_array: [";
        // for (int sss = 0; sss < tau_array.size(); ++sss) {
        //     oss << tau_array(sss);
        //     if (sss < tau_array.size() - 1) oss << ", ";
        // }
        // oss << "]";
        // RCLCPP_INFO(rclcpp::get_logger("leg_controller"), "%s", oss.str().c_str());

        // // 输出当前joint_positions
        // oss.str("");
        // oss << "current joint_positions: [";
        // for (int i = 0; i < joint_positions.size(); ++i) {
        //     oss << joint_positions(i);
        //     if (i < joint_positions.size() - 1) oss << ", ";
        // }
        // oss << "]";
        // RCLCPP_INFO(rclcpp::get_logger("leg_controller"), "%s", oss.str().c_str());

        // 输出ref_state_msg_.joints.position
        // oss.str("");
        // oss << "ref_joints_position: [";
        // for (int i = 0; i < ref_state_msg_.joints.position.size(); ++i) {
        //     oss << ref_state_msg_.joints.position[i];
        //     if (i < ref_state_msg_.joints.position.size() - 1) oss << ", ";
        // }
        // oss << "]";
        // RCLCPP_INFO(rclcpp::get_logger("leg_controller"), "%s", oss.str().c_str());

        // 输出ref_foot_positions
        // oss.str("");
        // oss << "ref_foot_positions: [";
        // for (int i = 0; i < ref_foot_positions.size(); ++i) {
        //     oss << ref_foot_positions(i);
        //     if (i < ref_foot_positions.size() - 1) oss << ", ";
        // }
        // oss << "]";
        // RCLCPP_INFO(rclcpp::get_logger("leg_controller"), "%s", oss.str().c_str());
        
        
        for (int i = 0; i < num_feet_; ++i) {
            leg_command_array_msg.leg_commands.at(i).motor_commands.resize(3);
            for (int j = 0; j < 3; ++j) {
                int joint_idx = 3 * i + j;  // Hip, Thigh, Calf
                
                // 站立和摆动脚的前馈力矩
                leg_command_array_msg.leg_commands.at(i)
                    .motor_commands.at(j)
                    .pos_setpoint = ref_state_msg_.joints.position.at(joint_idx);
                leg_command_array_msg.leg_commands.at(i)
                    .motor_commands.at(j)
                    .vel_setpoint = ref_state_msg_.joints.velocity.at(joint_idx);
                leg_command_array_msg.leg_commands.at(i)
                    .motor_commands.at(j)
                    .torque_ff = tau_array(joint_idx); 
                
                // 站立脚的PD参数
                if (contact_mode[i]) {
                leg_command_array_msg.leg_commands.at(i).motor_commands.at(j).kp =
                    stance_kp_.at(j);
                leg_command_array_msg.leg_commands.at(i).motor_commands.at(j).kd =
                    stance_kd_.at(j);
                } else { // 摆动脚的PD参数
                // leg_command_array_msg.leg_commands.at(i)
                //     .motor_commands.at(j)
                //     .torque_ff += swing_cart_fb(joint_idx);
                leg_command_array_msg.leg_commands.at(i).motor_commands.at(j).kp =
                    swing_kp_.at(j);
                leg_command_array_msg.leg_commands.at(i).motor_commands.at(j).kd =
                    swing_kd_.at(j);
                }
            }
        }

        last_grf_array_ = grf_array;
        return true;
  }
}