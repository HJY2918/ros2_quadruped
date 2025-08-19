#include "leg_controller/estimators/Go2BasicKF.hpp"

Go2BasicKF::Go2BasicKF(rclcpp_lifecycle::LifecycleNode::SharedPtr node_) {
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "FilterEstimator object created.");
    quad_utils::loadLifecycleParam(node_, "update_rate", update_rate);
    dt_ = 1.0 / update_rate;

    // C is fixed
    C.setZero();
    for (int i=0; i<NUM_LEG; ++i) {
        C.block<3,3>(i*3,0) = -I3;  //-pos
        C.block<3,3>(i*3,6+i*3) = I3;  //foot pos
        C.block<3,3>(NUM_LEG*3+i*3,3) = I3;  // vel
        C(NUM_LEG*6+i,6+i*3+2) = 1;  // height z of foot
    }

    // Q R are fixed
    Q.setIdentity();
    Q.block<3,3>(0,0) = PROCESS_NOISE_PIMU*I3;               // position transition
    Q.block<3,3>(3,3) = PROCESS_NOISE_VIMU*I3;               // velocity transition
    for (int i=0; i<NUM_LEG; ++i) {
        Q.block<3,3>(6+i*3,6+i*3) = PROCESS_NOISE_PFOOT*I3;  // foot position transition
    }

    R.setIdentity();
    for (int i=0; i<NUM_LEG; ++i) {
        R.block<3,3>(i*3,i*3) = SENSOR_NOISE_PIMU_REL_FOOT*I3;                        // fk estimation
        R.block<3,3>(NUM_LEG*3+i*3,NUM_LEG*3+i*3) = SENSOR_NOISE_VIMU_REL_FOOT*I3;      // vel estimation
        R(NUM_LEG*6+i,NUM_LEG*6+i) = SENSOR_NOISE_ZFOOT;                               // height z estimation
    }

    // set A 
    A.setIdentity();
    A.block<3, 3>(0, 3) = I3 * dt_;

    // set B 
    B.setZero();
    B.block<3, 3>(3, 0) = I3 * dt_;

    assume_flat_ground = true;

    quadKD_ = std::make_shared<quad_utils::QUADKD>();

    // low_pass_filters_.resize(3);
    // low_pass_filters_[0] = std::make_shared<LowPassFilter>(dt_, 3.0);
    // low_pass_filters_[1] = std::make_shared<LowPassFilter>(dt_, 3.0);
    // low_pass_filters_[2] = std::make_shared<LowPassFilter>(dt_, 3.0);

    // // constructor
    // if (ssume_flat_ground == false)
    // {
    //     // change R according to this flag, if we do not assume the robot moves on flat ground,
    //     // then we cannot infer height z using this way
    //     if (assume_flat_ground == false) {
    //         for (int i=0; i<NUM_LEG; ++i) {
    //             R(NUM_LEG*6+i,NUM_LEG*6+i) = 1e5;   // height z estimation not reliable
    //         }
    //     }
    // }
    
}

void Go2BasicKF::init_state(sensor_msgs::msg::JointState& last_joint_state_msg_) {

    filter_initialized = true;
    P.setIdentity();
    P = P * 3;

    // set initial value of x
    x.setZero();
    x.segment<3>(0) = Eigen::Vector3d(0, 0, 0.09);

    VecM<double, 3> EE_pos[4];
    VecM<double, 37> state;
    state << 0, 0, 0.09, 0, 0, 0, 1, 
        Eigen::Map<Eigen::VectorXd>(last_joint_state_msg_.position.data(), 12),  // 映射 position 数组
        Eigen::VectorXd::Zero(6),  // 填充 6 个零值
        Eigen::Map<Eigen::VectorXd>(last_joint_state_msg_.velocity.data(), 12); // 映射 velocity 数组

    quadKD_->get_foot2BPositions(EE_pos, state);

    for (int i = 0; i < NUM_LEG; ++i) {
        Eigen::Vector3d fk_pos = EE_pos[i];
        x.segment<3>(6 + i * 3) = fk_pos  + x.segment<3>(0);
    }
}

void Go2BasicKF::update(quad_msgs::msg::RobotState& last_robot_state_msg_, 
    sensor_msgs::msg::JointState& last_joint_state_msg_, 
    sensor_msgs::msg::Imu& last_imu_msg_, 
    quad_msgs::msg::ContactMode& last_contact_msg_)
{
    // 获取当前时间
    rclcpp::Time state_timestamp = rclcpp::Clock(RCL_ROS_TIME).now();
    // -------------------------------更新RobotState------------------------------------------
    last_robot_state_msg_.body.pose.orientation = last_imu_msg_.orientation;   // 更新姿态
    last_robot_state_msg_.body.twist.angular = last_imu_msg_.angular_velocity; // 更新角速度
    last_robot_state_msg_.joints = last_joint_state_msg_;                      // 更新关节状态
    //------------------------TO DO: 位置、线速度在KF滤波之后获取-------------------------------

    //--------------------------------更新最新数据的时间戳-------------------------------------
    last_joint_state_msg_.header.stamp = state_timestamp;                      // 更新时间戳
    last_imu_msg_.header.stamp = state_timestamp;
    last_contact_msg_.header.stamp = state_timestamp;
    for (int i = 0; i < 4; i++) // Fl Fr Rl Rr
    {
        last_contact_msg_.leg_contacts[i].header.stamp = state_timestamp;
    }
    // ---------------------------------------------------------------------------------------

    // IMU is in body frame
    Vec3<double> acceleration_, gyro_;
    acceleration_ << last_imu_msg_.linear_acceleration.x, 
           last_imu_msg_.linear_acceleration.y, 
           last_imu_msg_.linear_acceleration.z;

    gyro_ << last_imu_msg_.angular_velocity.x,
         last_imu_msg_.angular_velocity.y,
         last_imu_msg_.angular_velocity.z;

    Vec4<double> quat;
    // Vec3<double> rpy;
    quat << last_imu_msg_.orientation.w,
         last_imu_msg_.orientation.x,
         last_imu_msg_.orientation.y,
         last_imu_msg_.orientation.z;
    RotMat<double> rotation_ = math::quadToRotMat(quat);

    //----------------------------------- KF Filter ------------------------------------------
    // control input u is Ra + ag
    Eigen::Vector3d u = rotation_ * acceleration_ + Eigen::Vector3d(0, 0, -9.81);

    // contact estimation, do something very simple first
    for (int i = 0; i < NUM_LEG; ++i) 
    {
        estimated_contacts[i] = last_contact_msg_.leg_contacts[i].contact_prob;
    }
    // RCLCPP_INFO(rclcpp::get_logger("Estimation"), "estimated_contacts: %f, %f, %f, %f", estimated_contacts[0], estimated_contacts[1], estimated_contacts[2], estimated_contacts[3]);

    // update Q
    Q.block<3, 3>(0, 0) = PROCESS_NOISE_PIMU * dt_ / 20.0 * I3;
    Q.block<3, 3>(3, 3) = PROCESS_NOISE_VIMU * dt_ * 9.8 / 20.0 * I3;
    // update Q R for legs not in contact
    for (int i = 0; i < NUM_LEG; ++i) {
        Q.block<3, 3>(6 + i * 3, 6 + i * 3)
                =
                (1 + (1 - estimated_contacts[i]) * 1e3) * dt_ * PROCESS_NOISE_PFOOT * I3;  // foot position transition

        R.block<3, 3>(i * 3, i * 3)
                = (1 + (1 - estimated_contacts[i]) * 1e3) * SENSOR_NOISE_PIMU_REL_FOOT *
                  I3;                       // fk estimation
        R.block<3, 3>(NUM_LEG * 3 + i * 3, NUM_LEG * 3 + i * 3)
                = (1 + (1 - estimated_contacts[i]) * 1e3) * SENSOR_NOISE_VIMU_REL_FOOT * I3;      // vel estimation
        if (assume_flat_ground) {
            R(NUM_LEG * 6 + i, NUM_LEG * 6 + i)
                    = (1 + (1 - estimated_contacts[i]) * 1e3) * SENSOR_NOISE_ZFOOT;       // height z estimation
        }
    }

    // process update
    xbar = A*x + B*u ;
    Pbar = A * P * A.transpose() + Q;

    // measurement construction
    yhat = C*xbar;

    VecM<double, 37> statex;
    statex = quad_utils::RobotStateMsgToPinocchioState(last_robot_state_msg_);

    VecM<double, 3> EE_pos[4];
    VecM<double, 3> EE_vel[4];

    quadKD_->get_foot2BPositions(EE_pos, statex);
    quadKD_->get_foot2BVelocities(EE_vel, statex);

    // actual measurement
    for (int i=0; i<NUM_LEG; ++i) {
        y.block<3,1>(i*3,0) = rotation_ * EE_pos[i];   // fk estimation
        y.block<3,1>(NUM_LEG*3+i*3,0) =
                (1.0-estimated_contacts[i])*x.segment<3>(3) +  estimated_contacts[i]* (-rotation_ * ( math::skew(gyro_)*EE_pos[i]+ EE_vel[i]));      // vel estimation

        y(NUM_LEG*6+i) =
                (1.0-estimated_contacts[i])*(x(2)+EE_pos[i](2)) + estimated_contacts[i]*0;                               // height z estimation
    }

    S = C * Pbar *C.transpose() + R;
    S = 0.5*(S+S.transpose());

    error_y = y - yhat;
    Serror_y = S.fullPivHouseholderQr().solve(error_y);

    x = xbar + Pbar * C.transpose() * Serror_y;

    SC = S.fullPivHouseholderQr().solve(C);
    P = Pbar - Pbar * C.transpose() * SC * Pbar;
    P = 0.5 * (P + P.transpose());

    // reduce position drift
    if (P.block<2, 2>(0, 0).determinant() > 1e-6) {
        P.block<2, 16>(0, 2).setZero();
        P.block<16, 2>(2, 0).setZero();
        P.block<2, 2>(0, 0) /= 10.0;
    }

    // ---------------------------------------------low filter--------------------------------
    // // Using low pass filter to smooth the velocity
    // low_pass_filters_[0]->addValue(x(3));
    // low_pass_filters_[1]->addValue(x(4));
    // low_pass_filters_[2]->addValue(x(5));
    // x(3) = low_pass_filters_[0]->getValue();
    // x(4) = low_pass_filters_[1]->getValue();
    // x(5) = low_pass_filters_[2]->getValue();

    // final step
    // put estimated values back to Go2 State
    for (int i = 0; i < NUM_LEG; ++i) {
        if (estimated_contacts[i] < 0.5) {
            last_robot_state_msg_.feet.feet[i].contact = false;
        } else {
            last_robot_state_msg_.feet.feet[i].contact = true;
        }
    }
    

    // -------------------------------根据KF更新RobotState的位置和线速度------------------------------------------
    last_robot_state_msg_.body.pose.position.x = x(0);
    last_robot_state_msg_.body.pose.position.y = x(1);
    last_robot_state_msg_.body.pose.position.z = x(2);
    last_robot_state_msg_.body.twist.linear.x = x(3);
    last_robot_state_msg_.body.twist.linear.y = x(4);
    last_robot_state_msg_.body.twist.linear.z = x(5);

    // RCLCPP_INFO(rclcpp::get_logger("Estimation"), "postion: %f, %f, %f", x(0), x(1), x(2));
    // RCLCPP_INFO(rclcpp::get_logger("Estimation"), "velocity: %f, %f, %f", x(3), x(4), x(5));
    //-------------------------------------------------------------------------------------------------------
    
    // ---------------------------------前向运动学，更新足端状态，并更新RobotState--------------------------------------------
    quad_utils::fkRobotState(*quadKD_, last_robot_state_msg_);
    quad_utils::updateStateHeaders(last_robot_state_msg_, state_timestamp, "map", 0);
    // ---------------------------------------------------------------------------------------------------------------------------
    

}
