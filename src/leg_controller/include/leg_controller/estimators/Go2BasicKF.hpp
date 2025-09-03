#ifndef GO2_CPP_A1BASICKF_HPP_
#define GO2_CPP_A1BASICKF_HPP_

#include <rclcpp/rclcpp.hpp>

#include <quad_utils/mathtools/math_types.hpp>
#include <quad_utils/ros2tools/ros2_utils.hpp>
#include <quad_utils/mathtools/matrix_utils.hpp>
#include <quad_utils/quadrobot/quad_kd.hpp>

#include <sensor_msgs/msg/imu.hpp> // 引入IMU消息
#include <quad_msgs/msg/robot_state.hpp>
#include <quad_msgs/msg/contact_mode.hpp> // 引入接触模式消息
#include <quad_utils/functiontimer/function_timer.hpp>

#include "leg_controller/estimators/LowPassFilter.hpp"


// state estimator parameters
#define STATE_SIZE 18
#define MEAS_SIZE 28
#define PROCESS_NOISE_PIMU 0.01 // 过程噪声协方差，位置部分
#define PROCESS_NOISE_VIMU 0.01  // 过程噪声协方差，速度部分
#define PROCESS_NOISE_PFOOT 0.01 // 过程噪声协方差，足部位置部分；基于足端始终接触的假设，腾空时不可靠，需要增大
#define SENSOR_NOISE_PIMU_REL_FOOT 0.001 // 测量噪声协方差，足端到IMU的位置
#define SENSOR_NOISE_VIMU_REL_FOOT 0.1 // 测量噪声协方差，足端到IMU的速度；基于足端始终接触的假设，腾空时不可靠，需要增大
#define SENSOR_NOISE_ZFOOT 0.001 // 测量噪声协方差，足端到IMU的高度；基于足端始终接触的假设，腾空时不可靠，需要增大

// Go2 Para
#define NUM_LEG 4

// implement a basic error state KF to estimate robot pose
// assume orientation is known from a IMU (state.root_rot_mat)
class Go2BasicKF {
public:
    Go2BasicKF(rclcpp_lifecycle::LifecycleNode::SharedPtr node_);
    Go2BasicKF (bool assume_flat_ground_);

    void init_state(sensor_msgs::msg::JointState& last_joint_state_msg_);
    void update(quad_msgs::msg::RobotState& last_robot_state_msg_, 
        sensor_msgs::msg::JointState& last_joint_state_msg_, 
        sensor_msgs::msg::Imu& last_imu_msg_, 
        quad_msgs::msg::ContactMode& last_contact_msg_);

    bool is_inited() {return filter_initialized;}

protected:
    /// Last state estimate
    quad_msgs::msg::RobotState state_est_;

    std::shared_ptr<quad_utils::QUADKD> quadKD_;   

    /// Most recent IMU data
    sensor_msgs::msg::Imu last_imu_msg_;

    /// Most recent joint data
    sensor_msgs::msg::JointState last_joint_state_msg_;

private:
    bool filter_initialized = false;
    // state
    // 0 1 2 pos 3 4 5 vel 6 7 8 foot pos FL 9 10 11 foot pos FR 12 13 14 foot pos RL 15 16 17 foot pos RR
    Eigen::Matrix<double, STATE_SIZE, 1> x; // estimation state
    Eigen::Matrix<double, STATE_SIZE, 1> xbar; // estimation state after process update
    Eigen::Matrix<double, STATE_SIZE, STATE_SIZE> P; // estimation state covariance
    Eigen::Matrix<double, STATE_SIZE, STATE_SIZE> Pbar; // estimation state covariance after process update
    Eigen::Matrix<double, STATE_SIZE, STATE_SIZE> A; // estimation state transition
    Eigen::Matrix<double, STATE_SIZE, 3> B; // estimation state transition
    Eigen::Matrix<double, STATE_SIZE, STATE_SIZE> Q; // estimation state transition noise

    // observation
    // 0 1 2   FL pos residual
    // 3 4 5   FR pos residual
    // 6 7 8   RL pos residual
    // 9 10 11 RR pos residual
    // 12 13 14 vel residual from FL
    // 15 16 17 vel residual from FR
    // 18 19 20 vel residual from RL
    // 21 22 23 vel residual from RR
    // 24 25 26 27 foot height
    Eigen::Matrix<double, MEAS_SIZE, 1> y; //  observation
    Eigen::Matrix<double, MEAS_SIZE, 1> yhat; // estimated observation
    Eigen::Matrix<double, MEAS_SIZE, 1> error_y; // estimated observation
    Eigen::Matrix<double, MEAS_SIZE, 1> Serror_y; // S^-1*error_y
    Eigen::Matrix<double, MEAS_SIZE, STATE_SIZE> C; // estimation state observation
    Eigen::Matrix<double, MEAS_SIZE, STATE_SIZE> SC; // S^-1*C
    Eigen::Matrix<double, MEAS_SIZE, MEAS_SIZE> R; // estimation state observation noise
    // helper matrices
    Eigen::Matrix<double, MEAS_SIZE, MEAS_SIZE> S; // Innovation (or pre-fit residual) covariance
    Eigen::Matrix<double, STATE_SIZE, MEAS_SIZE> K; // kalman gain


    bool assume_flat_ground = false;
    double dt_;
    int update_rate;

    // variables to process foot force
    double smooth_foot_force[4];
    double estimated_contacts[4];

    std::vector<std::shared_ptr<LowPassFilter> > low_pass_filters_; // 封装为一个低通滤波器的vector，用于对每个vector分量进行滤波

};


#endif //GO2_CPP_A1BASICKF_HPP_
