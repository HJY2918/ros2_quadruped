#ifndef LEGCONTROLLER_BASE_HPP
#define LEGCONTROLLER_BASE_HPP

#include <quad_msgs/msg/robot_plan.hpp>
#include <quad_msgs/msg/leg_command_array.hpp> // 引入腿部命令数组消息
#include <quad_msgs/msg/grf_array.hpp> // 引入地面反作用力数组消息
#include <quad_msgs/msg/robot_state.hpp> // 引入机器人状态消息
#include <quad_utils/quadrobot/quad_kd.hpp> 
#include "realtime_tools/realtime_buffer.hpp"
#include <quad_utils/mathtools/math_utils.hpp>
#include <quad_utils/mathtools/math_types.hpp>
#include <quad_utils/ros2tools/ros2_utils.hpp>
#include <cmath>

#define MATH_PI 3.141592

// base class of leg controllers

class LegControllerBase {
public:
    LegControllerBase(rclcpp_lifecycle::LifecycleNode::SharedPtr node_);

    virtual ~LegControllerBase() = default;

    // /**
    //  * @brief Set the desired proportional and derivative gains for all legs
    //  * @param[in] kp Proportional gains
    //  * @param[in] kd Derivative gains
    //  */
    // virtual void init(double kp, double kd);

    // /**
    //  * @brief Set the desired proportional and derivative gains for each leg
    //  * @param[in] kp Proportional gains
    //  * @param[in] kd Derivative gains
    //  */
    // virtual void init(const std::vector<double> &kp,
    //                 const std::vector<double> &kd);

    // /**
    //  * @brief Set the desired stance and swing proportional and derivative gains
    //  * @param[in] stance_kp Stance phase proportional gains
    //  * @param[in] stance_kd Stance phase derivative gains
    //  * @param[in] swing_kp Swing phase proportional gains
    //  * @param[in] swing_kd Swing phase derivative gains
    //  * @param[in] swing_kp_cart Cartesian Swing phase proportional gains
    //  * @param[in] swing_kd_cart Cartesian Swing phase derivative gains
    // */
    // virtual void init(const std::vector<double> &stance_kp,
    //                 const std::vector<double> &stance_kd,
    //                 const std::vector<double> &swing_kp,
    //                 const std::vector<double> &swing_kd,
    //                 const std::vector<double> &swing_kp_cart,
    //                 const std::vector<double> &swing_kd_cart);

    /**
     * @brief Compute the leg command array message for a given current state and
     * reference plan
     * @param[in] local_plan_msg Message of the local referance plan
     */
    void updateLocalPlanMsg(std::shared_ptr<const quad_msgs::msg::RobotPlan> msg,
                          const rclcpp::Time &t_msg);

    /**
     * @brief Compute the leg command array message
     */
    virtual bool computeLegCommandArray(
        const quad_msgs::msg::RobotState &robot_state_msg,
        quad_msgs::msg::LegCommandArray &leg_command_array_msg,
        quad_msgs::msg::GRFArray &grf_array_msg) = 0;

    inline bool overrideStateMachine() { return override_state_machine_; }

protected:
    /// Number of feet
    const int num_feet_ = 4;
    rclcpp::Clock clock = rclcpp::Clock(RCL_ROS_TIME); // 时钟

    /// QUADKD class
    std::shared_ptr<quad_utils::QUADKD> quadKD_;
    // std::shared_ptr<quad_utils::QUADKD> &quadKD_;
    /// PD gain when foot is in stance
    std::vector<double> stance_kp_;
    std::vector<double> stance_kd_;

    /// PD gain when foot is in swing
    std::vector<double> swing_kp_;
    std::vector<double> swing_kd_;

    /// PD gain when foot is in swing (Cartesian)
    std::vector<double> swing_kp_cart_;
    std::vector<double> swing_kd_cart_;

    /// Last local plan message
    std::shared_ptr<const quad_msgs::msg::RobotPlan> last_local_plan_msg_;

    /// Time of last local plan message
    rclcpp::Time last_local_plan_time_;

    /// Bool for whether to override the state machine
    bool override_state_machine_;
};



#endif // LEGCONTROLLER_BASE_HPP