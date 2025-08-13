#ifndef FILTER_ESTIMATOR_HPP
#define FILTER_ESTIMATOR_HPP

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

class FilterEstimator
{
public:
    FilterEstimator(rclcpp_lifecycle::LifecycleNode::SharedPtr node_);


    ~FilterEstimator();

    /**
     * @brief Perform CF update once
     * @param[out] last_robot_state_msg
    */
    void update(quad_msgs::msg::RobotState& last_robot_state_msg_, 
        sensor_msgs::msg::JointState& last_joint_state_msg_, 
        sensor_msgs::msg::Imu& last_imu_msg_, 
        quad_msgs::msg::ContactMode& last_contact_msg_);

    double windowFunc(const double x, const double windowRatio, const double xRange = 1.0,
             const double yRange = 1.0);

protected:
    /// Last state estimate
    quad_msgs::msg::RobotState state_est_;

    std::shared_ptr<quad_utils::QUADKD> quadKD_;
    
    // /// Last mocap data
    // geometry_msgs::PoseStamped::ConstPtr last_mocap_msg_;

    /// Most recent IMU data
    sensor_msgs::msg::Imu last_imu_msg_;

    /// Most recent joint data
    sensor_msgs::msg::JointState last_joint_state_msg_;

private:
  //   /// Struct of second-order low/high pass filter with derivative/intergral
  //   struct Filter {
  //       // State-space model
  //       Mat2<double> A;
  //       Vec2<double> B;
  //       Eigen::Matrix<double, 1, 2> C;
  //       Eigen::Matrix<double, 1, 1> D;

  //       // Filter states
  //       std::vector<Vec2<double> > x;

  //       // Filter initialization indicator
  //       bool init;
  // };
  // /// Low pass filter
  // Filter low_pass_filter;

  /// High pass filter
//   Filter high_pass_filter;

  /// High Pass States
//   std::vector<double> high_pass_a_;
//   std::vector<double> high_pass_b_;
//   std::vector<double> high_pass_c_;
//   std::vector<double> high_pass_d_;

  // /// Low Pass States
  // std::vector<double> low_pass_a_;
  // std::vector<double> low_pass_b_;
  // std::vector<double> low_pass_c_;
  // std::vector<double> low_pass_d_;

  /// Best estimate of velocity
  Vec3<double> vel_estimate_;

  /// Best estimate of imu velocity
  Vec3<double> imu_vel_estimate_;


private:
    Eigen::Matrix<double, 18, 1> x_hat_; // The state of estimator, position(3)+velocity(3)+feet position(3x4)

    Eigen::Matrix<double, 3, 1> u_; // The input of estimator

    Eigen::Matrix<double, 28, 1> y_; // The measurement value of output y
    Eigen::Matrix<double, 28, 1> y_hat_; // The prediction of output y
    Eigen::Matrix<double, 18, 18> A; // The transtion matrix of estimator
    Eigen::Matrix<double, 18, 3> B; // The input matrix
    Eigen::Matrix<double, 28, 18> C; // The output matrix

    // Covariance Matrix
    Eigen::Matrix<double, 18, 18> P; // Prediction covariance
    Eigen::Matrix<double, 18, 18> Ppriori; // Priori prediction covariance
    Eigen::Matrix<double, 18, 18> Q; // Dynamic simulation covariance
    Eigen::Matrix<double, 28, 28> R; // Measurement covariance
    Eigen::Matrix<double, 18, 18> QInit_; // Initial value of Dynamic simulation covariance
    Eigen::Matrix<double, 28, 28> RInit_; // Initial value of Measurement covariance
    Eigen::Matrix<double, 18, 1> Qdig; // adjustable process noise covariance
    Eigen::Matrix<double, 3, 3> Cu; // The covariance of system input u

    // Output Measurement
    Eigen::Matrix<double, 12, 1> feet_pos_body_; // The feet positions to body, in the global coordinate
    Eigen::Matrix<double, 12, 1> feet_vel_body_; // The feet velocity to body, in the global coordinate
    Eigen::Matrix<double, 4, 1> feet_h_; // The Height of each foot, in the global coordinate

    Eigen::Matrix<double, 28, 28> S; // _S = C*P*C.T + R
    Eigen::PartialPivLU<Eigen::Matrix<double, 28, 28> > Slu; // _S.lu()
    Eigen::Matrix<double, 28, 1> Sy; // _Sy = _S.inv() * (y - yhat)
    Eigen::Matrix<double, 28, 18> Sc; // _Sc = _S.inv() * C
    Eigen::Matrix<double, 28, 28> SR; // _SR = _S.inv() * R
    Eigen::Matrix<double, 28, 18> STC; // _STC = (_S.transpose()).inv() * C
    Eigen::Matrix<double, 18, 18> IKC; // _IKC = I - KC

    Vec3<double> g_;
    double dt_;
    int update_rate;

    RotMat<double> rotation_;
    Vec3<double> acceleration_;
    Vec3<double> gyro_;

    std::vector<std::shared_ptr<LowPassFilter> > low_pass_filters_; // 封装为一个低通滤波器的vector，用于对每个vector分量进行滤波
    // std::vector<KDL::Frame> foot_poses_;
    // std::vector<KDL::Vector> foot_vels_;

    double large_variance_;

};





#endif // MATH_TYPES_HPP