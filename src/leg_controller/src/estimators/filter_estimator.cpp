#include "leg_controller/estimators/filter_estimator.hpp"

FilterEstimator::FilterEstimator(rclcpp_lifecycle::LifecycleNode::SharedPtr node_, std::shared_ptr<quad_utils::QUADKD>& robotmodel): quadKD_(robotmodel)
{
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "FilterEstimator object created.");
    g_ << 0, 0, -9.81;
    quad_utils::loadLifecycleParam(node_, "update_rate", update_rate);
    dt_ = 1.0 / update_rate;

    large_variance_ = 100;
    for (int i(0); i < Qdig.rows(); ++i) {
        Qdig(i) = i < 6 ? 0.0003 : 0.01;
    }

    x_hat_.setZero();
    u_.setZero();

    A.setZero();
    A.block(0, 0, 3, 3) = I3;
    A.block(0, 3, 3, 3) = I3 * dt_;
    A.block(3, 3, 3, 3) = I3;
    A.block(6, 6, 12, 12) = I12;

    B.setZero();
    B.block(3, 0, 3, 3) = I3 * dt_;

    C.setZero();
    C.block(0, 0, 3, 3) = -I3;
    C.block(3, 0, 3, 3) = -I3;
    C.block(6, 0, 3, 3) = -I3;
    C.block(9, 0, 3, 3) = -I3;
    C.block(12, 3, 3, 3) = -I3;
    C.block(15, 3, 3, 3) = -I3;
    C.block(18, 3, 3, 3) = -I3;
    C.block(21, 3, 3, 3) = -I3;
    C.block(0, 6, 12, 12) = I12;
    C(24, 8) = 1;
    C(25, 11) = 1;
    C(26, 14) = 1;
    C(27, 17) = 1;

    P.setIdentity();
    P = large_variance_ * P;

    RInit_ << 0.008, 0.012, -0.000, -0.009, 0.012, 0.000, 0.009, -0.009, -0.000,
            -0.009, -0.009, 0.000, -0.000, 0.000, -0.000, 0.000, -0.000, -0.001,
            -0.002, 0.000, -0.000, -0.003, -0.000, -0.001, 0.000, 0.000, 0.000, 0.000,
            0.012, 0.019, -0.001, -0.014, 0.018, -0.000, 0.014, -0.013, -0.000,
            -0.014, -0.014, 0.001, -0.001, 0.001, -0.001, 0.000, 0.000, -0.001,
            -0.003, 0.000, -0.001, -0.004, -0.000, -0.001, 0.000, 0.000, 0.000, 0.000,
            -0.000, -0.001, 0.001, 0.001, -0.001, 0.000, -0.000, 0.000, -0.000, 0.001,
            0.000, -0.000, 0.000, -0.000, 0.000, 0.000, -0.000, -0.000, 0.000, -0.000,
            -0.000, -0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, -0.009, -0.014,
            0.001, 0.010, -0.013, 0.000, -0.010, 0.010, 0.000, 0.010, 0.010, -0.000,
            0.001, 0.000, 0.000, 0.001, -0.000, 0.001, 0.002, -0.000, 0.000, 0.003,
            0.000, 0.001, 0.000, 0.000, 0.000, 0.000, 0.012, 0.018, -0.001, -0.013,
            0.018, -0.000, 0.013, -0.013, -0.000, -0.013, -0.013, 0.001, -0.001,
            0.000, -0.001, 0.000, 0.001, -0.001, -0.003, 0.000, -0.001, -0.004,
            -0.000, -0.001, 0.000, 0.000, 0.000, 0.000, 0.000, -0.000, 0.000, 0.000,
            -0.000, 0.001, 0.000, 0.000, -0.000, 0.000, 0.000, -0.000, -0.000, 0.000,
            -0.000, 0.000, 0.000, 0.000, -0.000, -0.000, -0.000, -0.000, 0.000, 0.000,
            0.000, 0.000, 0.000, 0.000, 0.009, 0.014, -0.000, -0.010, 0.013, 0.000,
            0.010, -0.010, -0.000, -0.010, -0.010, 0.000, -0.001, 0.000, -0.001,
            0.000, -0.000, -0.001, -0.001, 0.000, -0.000, -0.003, -0.000, -0.001,
            0.000, 0.000, 0.000, 0.000, -0.009, -0.013, 0.000, 0.010, -0.013, 0.000,
            -0.010, 0.009, 0.000, 0.010, 0.010, -0.000, 0.001, -0.000, 0.000, -0.000,
            0.000, 0.001, 0.002, 0.000, 0.000, 0.003, 0.000, 0.001, 0.000, 0.000,
            0.000, 0.000, -0.000, -0.000, -0.000, 0.000, -0.000, -0.000, -0.000,
            0.000, 0.001, 0.000, 0.000, 0.000, 0.000, -0.000, 0.000, -0.000, 0.000,
            -0.000, 0.000, -0.000, 0.000, 0.000, -0.000, -0.000, 0.000, 0.000, 0.000,
            0.000, -0.009, -0.014, 0.001, 0.010, -0.013, 0.000, -0.010, 0.010, 0.000,
            0.010, 0.010, -0.000, 0.001, 0.000, 0.000, -0.000, -0.000, 0.001, 0.002,
            -0.000, 0.000, 0.003, 0.000, 0.001, 0.000, 0.000, 0.000, 0.000, -0.009,
            -0.014, 0.000, 0.010, -0.013, 0.000, -0.010, 0.010, 0.000, 0.010, 0.010,
            -0.000, 0.001, -0.000, 0.000, -0.000, 0.000, 0.001, 0.002, -0.000, 0.000,
            0.003, 0.001, 0.001, 0.000, 0.000, 0.000, 0.000, 0.000, 0.001, -0.000,
            -0.000, 0.001, -0.000, 0.000, -0.000, 0.000, -0.000, -0.000, 0.001, 0.000,
            -0.000, -0.000, -0.000, 0.000, 0.000, -0.000, 0.000, 0.000, 0.000, 0.000,
            0.000, 0.000, 0.000, 0.000, 0.000, -0.000, -0.001, 0.000, 0.001, -0.001,
            -0.000, -0.001, 0.001, 0.000, 0.001, 0.001, 0.000, 1.708, 0.048, 0.784,
            0.062, 0.042, 0.053, 0.077, 0.001, -0.061, 0.046, -0.019, -0.029, 0.000,
            0.000, 0.000, 0.000, 0.000, 0.001, -0.000, 0.000, 0.000, 0.000, 0.000,
            -0.000, -0.000, 0.000, -0.000, -0.000, 0.048, 5.001, -1.631, -0.036,
            0.144, 0.040, 0.036, 0.016, -0.051, -0.067, -0.024, -0.005, 0.000, 0.000,
            0.000, 0.000, -0.000, -0.001, 0.000, 0.000, -0.001, -0.000, -0.001, 0.000,
            0.000, 0.000, 0.000, -0.000, 0.784, -1.631, 1.242, 0.057, -0.037, 0.018,
            0.034, -0.017, -0.015, 0.058, -0.021, -0.029, 0.000, 0.000, 0.000, 0.000,
            0.000, 0.000, 0.000, 0.001, 0.000, 0.000, 0.000, -0.000, -0.000, -0.000,
            -0.000, -0.000, 0.062, -0.036, 0.057, 6.228, -0.014, 0.932, 0.059, 0.053,
            -0.069, 0.148, 0.015, -0.031, 0.000, 0.000, 0.000, 0.000, -0.000, 0.000,
            -0.000, -0.000, 0.001, 0.000, -0.000, 0.000, 0.000, -0.000, 0.000, 0.000,
            0.042, 0.144, -0.037, -0.014, 3.011, 0.986, 0.076, 0.030, -0.052, -0.027,
            0.057, 0.051, 0.000, 0.000, 0.000, 0.000, -0.001, -0.001, -0.000, 0.001,
            -0.001, 0.000, -0.001, 0.001, -0.000, 0.001, 0.001, 0.000, 0.053, 0.040,
            0.018, 0.932, 0.986, 0.885, 0.090, 0.044, -0.055, 0.057, 0.051, -0.003,
            0.000, 0.000, 0.000, 0.000, -0.002, -0.003, 0.000, 0.002, -0.003, -0.000,
            -0.001, 0.002, 0.000, 0.002, 0.002, -0.000, 0.077, 0.036, 0.034, 0.059,
            0.076, 0.090, 6.230, 0.139, 0.763, 0.013, -0.019, -0.024, 0.000, 0.000,
            0.000, 0.000, 0.000, 0.000, -0.000, -0.000, 0.000, -0.000, 0.000, 0.000,
            -0.000, -0.000, -0.000, 0.000, 0.001, 0.016, -0.017, 0.053, 0.030, 0.044,
            0.139, 3.130, -1.128, -0.010, 0.131, 0.018, 0.000, 0.000, 0.000, 0.000,
            -0.000, -0.001, -0.000, 0.000, -0.001, -0.000, -0.000, 0.000, 0.000,
            0.000, 0.000, 0.000, -0.061, -0.051, -0.015, -0.069, -0.052, -0.055,
            0.763, -1.128, 0.866, -0.022, -0.053, 0.007, 0.000, 0.000, 0.000, 0.000,
            -0.003, -0.004, -0.000, 0.003, -0.004, -0.000, -0.003, 0.003, 0.000,
            0.003, 0.003, 0.000, 0.046, -0.067, 0.058, 0.148, -0.027, 0.057, 0.013,
            -0.010, -0.022, 2.437, -0.102, 0.938, 0.000, 0.000, 0.000, 0.000, -0.000,
            -0.000, 0.000, 0.000, -0.000, 0.000, -0.000, 0.000, -0.000, 0.000, 0.001,
            0.000, -0.019, -0.024, -0.021, 0.015, 0.057, 0.051, -0.019, 0.131, -0.053,
            -0.102, 4.944, 1.724, 0.000, 0.000, 0.000, 0.000, -0.001, -0.001, 0.000,
            0.001, -0.001, 0.000, -0.001, 0.001, -0.000, 0.001, 0.001, 0.000, -0.029,
            -0.005, -0.029, -0.031, 0.051, -0.003, -0.024, 0.018, 0.007, 0.938, 1.724,
            1.569, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000,
            0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000,
            0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 1.0, 0.000,
            0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000,
            0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000,
            0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 1.0, 0.000, 0.000, 0.000,
            0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000,
            0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000,
            0.000, 0.000, 0.000, 0.000, 0.000, 1.0, 0.000, 0.000, 0.000, 0.000, 0.000,
            0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000,
            0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000, 0.000,
            0.000, 0.000, 0.000, 1.0;

    Cu << 268.573, -43.819, -147.211, -43.819, 92.949, 58.082, -147.211, 58.082,
            302.120;

    QInit_ = Qdig.asDiagonal();
    QInit_ += B * Cu * B.transpose();


    // 初始化滤波器参数
    quad_utils::loadLifecycleParam(node_, "low_pass_a", low_pass_a_);
    quad_utils::loadLifecycleParam(node_, "low_pass_b", low_pass_b_);
    quad_utils::loadLifecycleParam(node_, "low_pass_c", low_pass_c_);
    quad_utils::loadLifecycleParam(node_, "low_pass_d", low_pass_d_);
    

    // quad_utils::loadLifecycleParam(node_, "high_pass_a", high_pass_a_);
    // // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "high_pass_a_: %f, %f, %f, %f", high_pass_a_[0], high_pass_a_[1], high_pass_a_[2], high_pass_a_[3]);
    // quad_utils::loadLifecycleParam(node_, "high_pass_b", high_pass_b_);
    // quad_utils::loadLifecycleParam(node_, "high_pass_c", high_pass_c_);
    // quad_utils::loadLifecycleParam(node_, "high_pass_d", high_pass_d_);
    // high_pass_filter.A =
    //     Eigen::Map<Eigen::Matrix<double, 2, 2> >(high_pass_a_.data()).transpose();
    // high_pass_filter.B =
    //     Eigen::Map<Eigen::Matrix<double, 1, 2> >(high_pass_b_.data()).transpose();
    // high_pass_filter.C =
    //     Eigen::Map<Eigen::Matrix<double, 2, 1> >(high_pass_c_.data()).transpose();
    // high_pass_filter.D =
    //     Eigen::Map<Eigen::Matrix<double, 1, 1> >(high_pass_d_.data()).transpose();
    // high_pass_filter.x.resize(3);
    // high_pass_filter.init = false;

    low_pass_filter.A =
        Eigen::Map<Eigen::Matrix<double, 2, 2> >(low_pass_a_.data()).transpose();
    low_pass_filter.B =
        Eigen::Map<Eigen::Matrix<double, 1, 2> >(low_pass_b_.data()).transpose();
    low_pass_filter.C =
        Eigen::Map<Eigen::Matrix<double, 2, 1> >(low_pass_c_.data()).transpose();
    low_pass_filter.D =
        Eigen::Map<Eigen::Matrix<double, 1, 1> >(low_pass_d_.data()).transpose();
    low_pass_filter.x.resize(3);
    low_pass_filter.init = false;
}

void FilterEstimator::update(quad_msgs::msg::RobotState& last_robot_state_msg_, 
    sensor_msgs::msg::JointState& last_joint_state_msg_, 
    sensor_msgs::msg::Imu& last_imu_msg_, 
    quad_msgs::msg::ContactMode& last_contact_msg_)
{

    // 获取当前时间
    rclcpp::Time state_timestamp = rclcpp::Clock().now();
    // -------------------------------更新RobotState------------------------------------------
    last_robot_state_msg_.body.pose.orientation = last_imu_msg_.orientation;   // 更新姿态
    last_robot_state_msg_.body.twist.angular = last_imu_msg_.angular_velocity; // 更新角速度
    last_robot_state_msg_.joints = last_joint_state_msg_;                      // 更新关节状态
    //------------------------TO DO: 位置、线速度在KF滤波之后获取-------------------------------

    //--------------------------------更新最新数据的时间戳-------------------------------------
    last_joint_state_msg_.header.stamp = state_timestamp;                      // 更新时间戳
    last_imu_msg_.header.stamp = state_timestamp;
    last_contact_msg_.header.stamp = state_timestamp;
    for (int i = 0; i < 4; i++) // FR FL RR RL
    {
        last_contact_msg_.leg_contacts[i].header.stamp = state_timestamp;
    }
    // ---------------------------------------------------------------------------------------

    //-------------------------------------更新滤波器--------------------------------------
    Q = QInit_;
    R = RInit_;

    // IMU is in body frame
    acceleration_ << last_imu_msg_.linear_acceleration.x, 
           last_imu_msg_.linear_acceleration.y, 
           last_imu_msg_.linear_acceleration.z;

    gyro_ << last_imu_msg_.angular_velocity.x,
         last_imu_msg_.angular_velocity.y,
         last_imu_msg_.angular_velocity.z;

    Vec4<double> quat;
    Vec3<double> rpy;
    quat << last_imu_msg_.orientation.w,
         last_imu_msg_.orientation.x,
         last_imu_msg_.orientation.y,
         last_imu_msg_.orientation.z;
    rotation_ = math::quadToRotMat(quat);
    rpy = math::rotMatToRPY(rotation_); // 回跳变

    u_ = rotation_ * acceleration_ + g_;
    
    VecM<double, 37> x;
    x << 0, 0, 0, 1, 0, 0, 0, 
     last_joint_state_msg_.position[0], last_joint_state_msg_.position[1], last_joint_state_msg_.position[2], last_joint_state_msg_.position[3], 
     last_joint_state_msg_.position[4], last_joint_state_msg_.position[5], 
     last_joint_state_msg_.position[6], last_joint_state_msg_.position[7], 
     last_joint_state_msg_.position[8], last_joint_state_msg_.position[9], 
     last_joint_state_msg_.position[10], last_joint_state_msg_.position[11], 
     0, 0, 0, 0, 0, 0, 
     last_joint_state_msg_.velocity[0], last_joint_state_msg_.velocity[1], last_joint_state_msg_.velocity[2], last_joint_state_msg_.velocity[3], 
     last_joint_state_msg_.velocity[4], last_joint_state_msg_.velocity[5], 
     last_joint_state_msg_.velocity[6], last_joint_state_msg_.velocity[7], 
     last_joint_state_msg_.velocity[8], last_joint_state_msg_.velocity[9], 
     last_joint_state_msg_.velocity[10], last_joint_state_msg_.velocity[11];

    VecM<double, 3> EE_pos[4];
    VecM<double, 3> EE_vel[4];

    quadKD_->get_foot2BPositions(EE_pos, x);
    quadKD_->get_foot2BVelocities(EE_vel, x);
    feet_h_.setZero();

    // Adjust the covariance based on foot contact and phase. 根据脚部接触和相位（contact_prob）调整协方差
    for (int i(0); i < 4; ++i) {
        if (last_contact_msg_.leg_contacts[i].contact_state == false) {
            // foot not contact
            Q.block(6 + 3 * i, 6 + 3 * i, 3, 3) = large_variance_ * I3;
            R.block(12 + 3 * i, 12 + 3 * i, 3, 3) = large_variance_ * I3;
            R(24 + i, 24 + i) = large_variance_;
        } else {
            // foot contact
            const double trust = last_contact_msg_.leg_contacts[i].contact_prob;
            Q.block(6 + 3 * i, 6 + 3 * i, 3, 3) =
                    (1 + (1 - trust) * large_variance_) *
                    QInit_.block(6 + 3 * i, 6 + 3 * i, 3, 3);
            R.block(12 + 3 * i, 12 + 3 * i, 3, 3) =
                    (1 + (1 - trust) * large_variance_) *
                    RInit_.block(12 + 3 * i, 12 + 3 * i, 3, 3);
            R(24 + i, 24 + i) =
                    (1 + (1 - trust) * large_variance_) * RInit_(24 + i, 24 + i);
        }
        feet_pos_body_.segment(3 * i, 3) = EE_pos[i];
        feet_vel_body_.segment(3 * i, 3) = EE_vel[i];
    }

    // ------------------------------------------------------------------------------------


    //----------------------------------- KF Filter ------------------------------------------
    x_hat_ = A * x_hat_ + B * u_;
    y_hat_ = C * x_hat_;

    // Update the measurement value，更新测量值
    y_ << feet_pos_body_, feet_vel_body_, feet_h_;

    // Update the covariance matrix，更新协方差矩阵
    Ppriori = A * P * A.transpose() + Q;
    S = R + C * Ppriori * C.transpose();                 // S = R + C * Ppriori * C^T
    Slu = S.lu();                                        // S的LU分解, 用于高效求解线性方程组
    Sy = Slu.solve(y_ - y_hat_);                         // 求解线性方程组 Sy = S^{-1} * (y_ - y_hat_)
    Sc = Slu.solve(C);                                   // 求解线性方程组 Sc = S^{-1} *  C
    SR = Slu.solve(R);                                   // 求解线性方程组 SR = S^{-1} * R
    STC = S.transpose().lu().solve(C);                   // 求解线性方程组 STC = (S^T)^{-1} * C
    IKC = Eigen::MatrixXd::Identity(18, 18) - Ppriori * C.transpose() * Sc; // I - K C

    // Update the state and covariance matrix
    x_hat_ += Ppriori * C.transpose() * Sy; // 最优估计
    P = IKC * Ppriori * IKC.transpose() +
        Ppriori * C.transpose() * SR * STC * Ppriori.transpose();
    
    // ----------------------------------------------------------------------------------------------

    // Using low pass filter to smooth the velocity
    Vec3<double> vel_hat_;
    vel_hat_ << x_hat_(3), x_hat_(4), x_hat_(5);
    // Apply low pass filter
    if (!low_pass_filter.init) {
        // Init filter, we want to make sure that if the input is zero, the
        // output velocity is zero and the state remains the same
        // 只滤波了速度部分
        for (size_t i = 0; i < 3; i++) {
            low_pass_filter.x.at(i) << 0, 0;
        }
        low_pass_filter.init = true;
    }
    // Apply filter
    for (size_t i = 0; i < 3; i++) {
        // Compute outputs
        vel_hat_(i) = (low_pass_filter.C * low_pass_filter.x.at(i) +
                                low_pass_filter.D * vel_hat_(i))(0, 0);

        // Compute states
        //
        low_pass_filter.x.at(i) = low_pass_filter.A * low_pass_filter.x.at(i) +
                                low_pass_filter.B * vel_hat_(i);
    }
    x_hat_(3) = vel_hat_(0);
    x_hat_(4) = vel_hat_(1);
    x_hat_(5) = vel_hat_(2);

    // -------------------------------根据KF更新RobotState的位置和线速度------------------------------------------
    last_robot_state_msg_.body.pose.position.x = x_hat_(0);
    last_robot_state_msg_.body.pose.position.y = x_hat_(1);
    last_robot_state_msg_.body.pose.position.z = x_hat_(2);
    last_robot_state_msg_.body.twist.linear.x = x_hat_(3);
    last_robot_state_msg_.body.twist.linear.y = x_hat_(4);
    last_robot_state_msg_.body.twist.linear.z = x_hat_(5);
    //-------------------------------------------------------------------------------------------------------
    last_robot_state_msg_.header.stamp = state_timestamp; // 更新时间戳
    // 暂时没用，注释掉
    // last_robot_state_msg_.header.frame_id = "map"; // 更新坐标系
    // last_robot_state_msg_.header.seq = 0;
    // last_robot_state_msg_.traj_index = 0;
    // last_robot_state_msg_.feet.traj_index = 0;
    // for (int i = 0; i < 4; i++) {
    //     last_robot_state_msg_.feet.feet[i].traj_index = 0;
    // }

    // ---------------------------------前向运动学，更新足端状态，并更新RobotState--------------------------------------------
    last_robot_state_msg_.feet.header.stamp = state_timestamp;
    x << last_robot_state_msg_.body.pose.position.x,  last_robot_state_msg_.body.pose.position.y, last_robot_state_msg_.body.pose.position.z,
    last_robot_state_msg_.body.pose.orientation.w, last_robot_state_msg_.body.pose.orientation.x, last_robot_state_msg_.body.pose.orientation.y, last_robot_state_msg_.body.pose.orientation.z,
     last_joint_state_msg_.position[0], last_joint_state_msg_.position[1], last_joint_state_msg_.position[2], last_joint_state_msg_.position[3], 
     last_joint_state_msg_.position[4], last_joint_state_msg_.position[5], 
     last_joint_state_msg_.position[6], last_joint_state_msg_.position[7], 
     last_joint_state_msg_.position[8], last_joint_state_msg_.position[9], 
     last_joint_state_msg_.position[10], last_joint_state_msg_.position[11], 
     last_robot_state_msg_.body.twist.linear.x, last_robot_state_msg_.body.twist.linear.y, last_robot_state_msg_.body.twist.linear.z,
     last_robot_state_msg_.body.twist.angular.x, last_robot_state_msg_.body.twist.angular.y, last_robot_state_msg_.body.twist.angular.z,
     last_joint_state_msg_.velocity[0], last_joint_state_msg_.velocity[1], last_joint_state_msg_.velocity[2], last_joint_state_msg_.velocity[3], 
     last_joint_state_msg_.velocity[4], last_joint_state_msg_.velocity[5], 
     last_joint_state_msg_.velocity[6], last_joint_state_msg_.velocity[7], 
     last_joint_state_msg_.velocity[8], last_joint_state_msg_.velocity[9], 
     last_joint_state_msg_.velocity[10], last_joint_state_msg_.velocity[11];
    
    quadKD_->get_footPositions(EE_pos, x);
    quadKD_->get_footVelocities(EE_vel, x);

    for (int i(0); i < 4; ++i)
    {
        last_robot_state_msg_.feet.feet[i].position.x = EE_pos[i][0];
        last_robot_state_msg_.feet.feet[i].position.y = EE_pos[i][1];
        last_robot_state_msg_.feet.feet[i].position.z = EE_pos[i][2];
        last_robot_state_msg_.feet.feet[i].velocity.x = EE_vel[i][0];
        last_robot_state_msg_.feet.feet[i].velocity.y = EE_vel[i][1];
        last_robot_state_msg_.feet.feet[i].velocity.z = EE_vel[i][2];
    }
    
    // ---------------------------------------------------------------------------------------------------------------------------


}

