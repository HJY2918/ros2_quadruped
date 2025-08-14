#ifndef GRF_PD_CONTROLLER_HPP
#define GRF_PD_CONTROLLER_HPP

#include <leg_controller/legcontrollers/legcontroller_base.hpp>

class GrfPdController : public LegControllerBase {
public:
  GrfPdController(rclcpp_lifecycle::LifecycleNode::SharedPtr node_);

  bool computeLegCommandArray(const quad_msgs::msg::RobotState &robot_state_msg,
                                quad_msgs::msg::LegCommandArray &leg_command_array_msg,
                                quad_msgs::msg::GRFArray &grf_array_msg);

    /**
     * @brief Return the reference state used for current tracking
     * @return Reference state
     */
    inline quad_msgs::msg::RobotState getReferenceState() { return ref_state_msg_; }

private:
  /// Prior grf_array
  Eigen::VectorXd last_grf_array_;

  /// Reference state for tracking
  quad_msgs::msg::RobotState ref_state_msg_;

  /// GRF exponential filter constant
  const double grf_exp_filter_const_ = 1.0;  // 1.0 = no filtering

};

#endif  // GRF_PD_CONTROLLER_HPP