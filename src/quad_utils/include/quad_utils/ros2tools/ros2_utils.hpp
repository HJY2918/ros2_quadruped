#ifndef ROS2_UTILS_HPP
#define ROS2_UTILS_HPP

#include "rclcpp/rclcpp.hpp"
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp/logger.hpp>
#include <quad_utils/mathtools/math_utils.hpp>
#include <quad_utils/mathtools/math_types.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <quad_msgs/msg/robot_plan.hpp>
#include <quad_msgs/msg/robot_state.hpp>
#include <quad_msgs/msg/multi_foot_plan_continuous.hpp>
#include <quad_msgs/msg/multi_foot_state.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "rclcpp/time.hpp"
#include <Eigen/Dense>

#include <quad_utils/quadrobot/quad_kd.hpp>
/*
常用的ros消息类型处理函数
*/

namespace quad_utils {

// -----------------------读取ROS节点参数--------------------------------------------
/**
 * @brief Load ros2 parameter into class variable
 * @param[in] node ROS2 node
 * @param[in] paramName string storing key of param in rosparam server
 * @param[in] varName address of variable to store loaded param
 * @return boolean success
 */

 // 将 std::vector<double> 转换为字符串
inline std::string vectorToString(const std::vector<double>& vec) {
    std::stringstream ss;
    ss << "[";
    for (size_t i = 0; i < vec.size(); ++i) {
        ss << vec[i];
        if (i != vec.size() - 1) {
            ss << ", ";  // 在元素之间加上逗号
        }
    }
    ss << "]";
    return ss.str();
}

template <class ParamType>
inline bool loadROS2Param(const rclcpp::Node::SharedPtr &node,
                         const std::string &paramName, ParamType &varName) {
    // 列出所有参数并输出到日志
    // auto all_params = node->get_parameters({});
    // RCLCPP_INFO(node->get_logger(), "Parameters in this node:");
    // for (const auto &param : all_params) {
    //     RCLCPP_INFO(node->get_logger(), "- %s", param.get_name().c_str());
    // }
    if (!node->has_parameter(paramName)) {
        node->declare_parameter(paramName, ParamType()); // ROS2必须声明参数，默认值为空构造ParamType()
        // RCLCPP_ERROR(node->get_logger(), "Can't find param %s from parameter server, declare it automatically.", paramName.c_str());
    }

    // // Get the parameter value
    // varName = node->get_parameter(paramName).get_value<ParamType>();
    //  // 使用自定义的 vector 转换函数
    // if constexpr (std::is_same<ParamType, std::string>::value) {
    //     RCLCPP_INFO(node->get_logger(), "Load param %s: %s", paramName.c_str(), varName.c_str());
    // } else if constexpr (std::is_same<ParamType, std::vector<double>>::value) {
    //     RCLCPP_INFO(node->get_logger(), "Load param %s: %s", paramName.c_str(), vectorToString(varName).c_str());
    // } else {
    //     RCLCPP_INFO(node->get_logger(), "Load param %s: %s", paramName.c_str(), std::to_string(varName).c_str());
    // }
     // Retrieve the parameter value
    try {
        varName = node->get_parameter(paramName).get_value<ParamType>();
        
        // Log based on parameter type
        if constexpr (std::is_same<ParamType, std::string>::value) {
            RCLCPP_INFO(node->get_logger(), "Loaded param %s: %s", paramName.c_str(), varName.c_str());
        } else if constexpr (std::is_same<ParamType, std::vector<double>>::value) {
            RCLCPP_INFO(node->get_logger(), "Loaded param %s: %s", paramName.c_str(), vectorToString(varName).c_str());
        } else {
            RCLCPP_INFO(node->get_logger(), "Loaded param %s: %s", paramName.c_str(), std::to_string(varName).c_str());
        }
    } catch (const std::exception &e) {
        RCLCPP_ERROR(node->get_logger(), "Error loading param %s: %s", paramName.c_str(), e.what());
        return false; // Return false if there was an error
    }
    return true;
}



/**
 * @brief Load ros2 parameter into class variable
 * @param[in] node ROS2 node
 * @param[in] paramName string storing key of param in rosparam server
 * @param[in] varName address of variable to store loaded param
 * @param[in] defaultVal default value to use if rosparam server doesn't contain
 * key
 * @return boolean (true if found rosparam, false if loaded default)
 */
template <class ParamType>
inline bool loadROS2ParamDefault(const rclcpp::Node::SharedPtr &node,
                                const std::string &paramName,
                                ParamType &varName, const ParamType &defaultVal) {
    if (!node->has_parameter(paramName)) {
        node->declare_parameter(paramName, defaultVal);
        varName = defaultVal;
        RCLCPP_INFO(node->get_logger(),
                    "Can't find param %s on parameter server, loading default value.",
                    paramName.c_str());
        return false;
    }

    // Get the parameter value
    varName = node->get_parameter(paramName).get_value<ParamType>();
    return true;
}


template <typename ParamType>
inline bool loadLifecycleParam(const rclcpp_lifecycle::LifecycleNode::SharedPtr& node,
    const std::string& param_name,
    ParamType& output) 
{
  // 1. 声明参数（幂等操作，不会覆盖已声明的参数）
  if (!node->has_parameter(param_name)) {
     RCLCPP_ERROR(node->get_logger(), "Can't find param %s from parameter server", param_name.c_str());
     return false;
  }
    // 2. 安全获取参数值
    output = node->get_parameter(param_name).get_value<ParamType>();
    return true;
}

// /**
//  * @brief 专为LifecycleNode设计的参数加载器，需确保节点已进入configured状态
//  * @tparam ParamType 参数类型
//  * @param node lifecycle节点共享指针
//  * @param param_name 参数名 (支持命名空间)
//  * @param default_val 默认值 (参数不存在时使用)
//  * @param log_error 是否打印错误日志
//  */
// template <typename ParamType>
// bool loadLifecycleParamDefault(const rclcpp_lifecycle::LifecycleNode::SharedPtr& node,
//     const std::string& param_name,
//     ParamType& output,
//     const ParamType& default_val = ParamType(),
//     bool log_error = true) 
// {
//   // 0. 验证节点状态至少为configured
//   if (node->get_current_state().id() != 
//       lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE &&
//       node->get_current_state().id() != 
//       lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) 
//   {
//     RCLCPP_ERROR(node->get_logger(), 
//         "Node must be in INACTIVE or ACTIVE state to read parameters");
//     output = default_val;
//     return false;
//   }
//   // 1. 声明参数（幂等操作，不会覆盖已声明的参数）
//   if (!node->has_parameter(param_name)) {
//     node->declare_parameter(param_name, default_val);
//   }
//   // 2. 安全获取参数值
//   try {
//     output = node->get_parameter(param_name).get_value<ParamType>();
//     return true;
//   } catch (const rclcpp::ParameterTypeException& e) {
//     if (log_error) {
//       RCLCPP_ERROR_STREAM(node->get_logger(), 
//           "Type mismatch for param '" << param_name 
//           << "': " << e.what());
//     }
//     output = default_val;
//     return false;
//   } catch (const rclcpp::exceptions::ParameterNotDeclaredException& e) {
//     if (log_error) {
//       RCLCPP_ERROR_STREAM(node->get_logger(), 
//           "Param '" << param_name << "' not declared: " << e.what());
//     }
//     output = default_val;
//     return false;
//   }
// }

// ------------------------------时间戳处理------------------------------------------
/**
 * @brief 获取自plan_start到目前位置的相对时间，单位s
 * @param[in] plan_start ROS2 Time to to compare to
 * @return Time in plan (compared to ros::Time::now())
 */
inline double getDurationSinceTime(const rclcpp::Time &plan_start) {
    return (rclcpp::Clock(RCL_ROS_TIME).now() - plan_start).seconds();
}

/**
 * @brief 获取与给定时间相关的索引
 * @param[out] index Index in plan (compared to rclcpp::Clock().now())
 * @param[out] first_element_duration Time duration to next index in plan
 * (compared to rclcpp::Clock().now())
 * @param[in] plan_start ROS2 Time to to compare to
 * @param[in] dt Timestep used to discretize the plan
 */
inline void getPlanIndex(const rclcpp::Time &plan_start, double dt, int &index,
                         double &first_element_duration) {
    double duration = getDurationSinceTime(plan_start);
    index = std::floor(duration / dt);
    first_element_duration = (index + 1) * dt - duration;
}






// ------------------------------------Eigen消息和vector消息的转换---------------------------------------
/**
 * @brief Convert eigen vector to stl vector
 * @param[in] eigen_vec Eigen vector with data
 * @param[out] vec stl vector
 */
void eigenToVector(const Eigen::VectorXd &eigen_vec, std::vector<double> &vec);

/**
 * @brief Convert stl vector to eigen vector
 * @param[in] vec stl vector
 * @param[out] eigen_vec Eigen vector with data
 */
void vectorToEigen(const std::vector<double> &vec, Eigen::VectorXd &eigen_vec);

/**
 * @brief Convert eigen vector to geometry_msgs::Vector3
 * @param[in] vec Eigen vector
 * @param[out] eigen_vec msg vector
 */

/**
 * @brief Convert eigen vector to geometry_msgs::Vector3
 * @param[in] vec Eigen vector
 * @param[out] eigen_vec msg vector
 */
void Eigen3ToVector3Msg(const Eigen::Vector3d &eigen_vec,
                        geometry_msgs::msg::Vector3 &vec);

/**
 * @brief Convert geometry_msgs::Vector3 vector to eigen vector
 * @param[in] vec msg vector
 * @param[out] eigen_vec Eigen vector
 */
void vector3MsgToEigen(const geometry_msgs::msg::Vector3 &vec,
                       Eigen::Vector3d &eigen_vec);

/**
 * @brief Convert eigen vector to geometry_msgs::Point
 * @param[in] vec Eigen vector
 * @param[out] eigen_vec msg point
 */
void Eigen3ToPointMsg(const Eigen::Vector3d &eigen_vec,
                      geometry_msgs::msg::Point &vec);

/**
 * @brief Convert geometry_msgs::Point vector to eigen vector
 * @param[in] vec msg point
 * @param[out] eigen_vec Eigen vector
 */
void pointMsgToEigen(const geometry_msgs::msg::Point &vec,
                     Eigen::Vector3d &eigen_vec);


// ----------------------------------机器人消息和Eigen之间的转换------------------------------------------
/**
 * @brief Perform IK to compute a joint state message corresponding to body and
 * foot messages
 * @param[in] kinematics Pointer to kinematics object
 * @param[in] body_state message of body state
 * @param[in] multi_foot_state message of state of each foot
 * @param[out] joint_state message of the corresponding joint state
 */
void ikRobotState(quad_utils::QUADKD &kinematics,
                  const quad_msgs::msg::BodyState &body_state,
                  const quad_msgs::msg::MultiFootState &multi_foot_state,
                  sensor_msgs::msg::JointState &joint_state);

/**
 * @brief Perform IK and save to the state.joint field
 * @param[in] kinematics Pointer to kinematics object
 * @param[out] state RobotState message to which to add joint data
 */
void ikRobotState(quad_utils::QUADKD &kinematics,
                  quad_msgs::msg::RobotState &state);


/**
 * @brief Perform FK to compute a foot state message corresponding to body and
 * joint messages
 * @param[in] kinematics Pointer to kinematics object
 * @param[in] body_state message of body state
 * @param[in] joint_state message of the corresponding joint state
 * @param[out] multi_foot_state message of state of each foot
 */
void fkRobotState(quad_utils::QUADKD &kinematics,
                  const quad_msgs::msg::BodyState &body_state,
                  const sensor_msgs::msg::JointState &joint_state,
                  quad_msgs::msg::MultiFootState &multi_foot_state);

/**
 * @brief Perform FK and save to the state.feet field
 * @param[in] kinematics Pointer to kinematics object
 * @param[out] state RobotState message to which to add joint data
 */
void fkRobotState(quad_utils::QUADKD &kinematics,
                  quad_msgs::msg::RobotState &state);

// Eigen::VectorXd RobotStateMsgToPinocchioState_q(const quad_msgs::msg::RobotState &state_msg);
// /**
//  * @brief Convert robot state message to Eigen
//  * @param[in] state_msg robot state msg
//  * @return pinocchio robot state eigen data
//  */

Eigen::VectorXd RobotStateMsgToPinocchioState(const quad_msgs::msg::RobotState &state_msg);


/**
 * @brief Convert robot state message to Eigen
 * @param[in] state Eigen vector with body state data
 * @return Odometry msg with body state data
 */
quad_msgs::msg::BodyState eigenToBodyStateMsg(const Eigen::VectorXd &state);

/**
 * @brief Convert robot state message to Eigen
 * @param[in] body Odometry msg with body state data
 * @return Eigen vector with body state data
 */
Eigen::VectorXd bodyStateMsgToEigen(const quad_msgs::msg::BodyState &body);

/**
 * @brief Convert Eigen vector of GRFs to GRFArray msg
 * @param[in] grf_array Eigen vector with grf data in leg order
 * @param[in] multi_foot_state_msg MultiFootState msg containing foot position
 * information
 * @param[out] grf_msg GRFArray msg containing GRF data
 */
void eigenToGRFArrayMsg(const Eigen::VectorXd &grf_array,
                        const quad_msgs::msg::MultiFootState &multi_foot_state_msg,
                        quad_msgs::msg::GRFArray &grf_msg);

/**
 * @brief Convert GRFArray msg to Eigen vector of GRFs
 * @param[in] grf_array_msg_ GRFArray msg with grf data
 * @return grf_array Eigen vector with grf data in leg order
 */
Eigen::VectorXd grfArrayMsgToEigen(const quad_msgs::msg::GRFArray &grf_array_msg_);

/**
 * @brief Convert robot foot state message to Eigen
 * @param[in] foot_state_msg MultiFootState msg containing foot position
 * information
 * @param[out] foot_position Eigen vector with foot position
 */
void footStateMsgToEigen(const quad_msgs::msg::FootState &foot_state_msg,
                         Eigen::Vector3d &foot_position);

/**
 * @brief Convert robot multi foot state message to Eigen
 * @param[in] multi_foot_state_msg MultiFootState msg containing foot position
 * information
 * @param[out] foot_positions Eigen vector with foot state data
 */
void multiFootStateMsgToEigen(
    const quad_msgs::msg::MultiFootState &multi_foot_state_msg,
    Eigen::VectorXd &foot_positions);

/**
 * @brief Convert robot multi foot state message to Eigen
 * @param[in] multi_foot_state_msg MultiFootState msg containing foot position
 * information
 * @param[out] foot_positions Eigen vector with foot position data
 * @param[out] foot_velocities Eigen vector with foot velocity data
 */
void multiFootStateMsgToEigen(
    const quad_msgs::msg::MultiFootState &multi_foot_state_msg,
    Eigen::VectorXd &foot_positions, Eigen::VectorXd &foot_velocities);

/**
 * @brief Convert robot multi foot state message to Eigen
 * @param[in] multi_foot_state_msg MultiFootState msg containing foot position
 * information
 * @param[out] foot_positions Eigen vector with foot position data
 * @param[out] foot_velocities Eigen vector with foot velocity data
 * @param[out] foot_acceleration Eigen vector with foot acceleration data
 */
void multiFootStateMsgToEigen(
    const quad_msgs::msg::MultiFootState &multi_foot_state_msg,
    Eigen::VectorXd &foot_positions, Eigen::VectorXd &foot_velocities,
    Eigen::VectorXd &foot_acceleration);

/**
 * @brief Convert eigen vectors to foot state messages
 * @param[in] foot_position Eigen vector with foot position data
 * @param[in] foot_velocity Eigen vector with foot velocity data
 * @param[out] foot_state_msg FootState msg containing foot position and
 * velocity data
 */
void eigenToFootStateMsg(const Eigen::VectorXd &foot_position,
                         const Eigen::VectorXd &foot_velocity,
                         quad_msgs::msg::FootState &foot_state_msg);

/**
 * @brief Convert eigen vectors to foot state messages
 * @param[in] foot_position Eigen vector with foot position data
 * @param[in] foot_velocity Eigen vector with foot velocity data
 * @param[in] foot_acceleration Eigen vector with foot acceleration data
 * @param[out] foot_state_msg FootState msg containing foot position and
 * velocity data
 */
void eigenToFootStateMsg(const Eigen::VectorXd &foot_position,
                         const Eigen::VectorXd &foot_velocity,
                         const Eigen::VectorXd &foot_acceleration,
                         quad_msgs::msg::FootState &foot_state_msg);


// ----------------------------------插值函数---------------------------------------------
/**
 * @brief Interpolate two headers
 * @param[out] msg State message to popluate
 * @param[in] stamp Timestamp for the state message
 * @param[in] frame Frame_id for the state message
 * @param[in] traj_index Trajectory index of this state message
 */
void updateStateHeaders(quad_msgs::msg::RobotState &msg, const rclcpp::Time &stamp,
                        const std::string &frame, int traj_index);

/**
 * @brief Interpolate two headers
 * @param[in] header_1 First header message
 * @param[in] header_2 Second header message
 * @param[in] t_interp Fraction of time between the messages [0,1]
 * @param[out] interp_state Interpolated header
 */
void interpHeader(const std_msgs::msg::Header &header_1,
                  const std_msgs::msg::Header &header_2, double t_interp,
                  std_msgs::msg::Header &interp_header);

/**
 * @brief Interpolate data between two Odometry messages.
 * @param[in] state_1 First Odometry message
 * @param[in] state_2 Second Odometry message
 * @param[in] t_interp Fraction of time between the messages [0,1]
 * @param[out] interp_state Interpolated Odometry message
 */
void interpOdometry(const quad_msgs::msg::BodyState &state_1,
                    const quad_msgs::msg::BodyState &state_2, double t_interp,
                    quad_msgs::msg::BodyState &interp_state);

/**
 * @brief Interpolate data between two JointState messages.
 * @param[in] state_1 First JointState message
 * @param[in] state_2 Second JointState message
 * @param[in] t_interp Fraction of time between the messages [0,1]
 * @param[out] interp_state Interpolated JointState message
 */
void interpJointState(const sensor_msgs::msg::JointState &state_1,
                      const sensor_msgs::msg::JointState &state_2, double t_interp,
                      sensor_msgs::msg::JointState &interp_state);

/**
 * @brief Interpolate data between two FootState messages.
 * @param[in] state_1 First FootState message
 * @param[in] state_2 Second FootState message
 * @param[in] t_interp Fraction of time between the messages [0,1]
 * @param[out] interp_state Interpolated FootState message
 */
void interpMultiFootState(const quad_msgs::msg::MultiFootState &state_1,
                          const quad_msgs::msg::MultiFootState &state_2,
                          double t_interp,
                          quad_msgs::msg::MultiFootState &interp_state);

/**
 * @brief Interpolate data between two GRFArray messages.
 * @param[in] state_1 First GRFArray message
 * @param[in] state_2 Second GRFArray message
 * @param[in] t_interp Fraction of time between the messages [0,1]
 * @param[out] interp_state Interpolated GRFArray message
 */
void interpGRFArray(const quad_msgs::msg::GRFArray &state_1,
                    const quad_msgs::msg::GRFArray &state_2, double t_interp,
                    quad_msgs::msg::GRFArray &interp_state);

/**
 * @brief Interpolate data between two RobotState messages.
 * @param[in] state_1 First RobotState message
 * @param[in] state_2 Second RobotState message
 * @param[in] t_interp Fraction of time between the messages [0,1]
 * @param[out] interp_state Interpolated RobotState message
 */
void interpRobotState(const quad_msgs::msg::RobotState &state_1,
                      const quad_msgs::msg::RobotState &state_2, double t_interp,
                      quad_msgs::msg::RobotState &interp_state);

/**
 * @brief Interpolate data from a BodyPlan message.
 * @param[in] msg BodyPlan message
 * @param[in] t Time since beginning of trajectory (will return last state if
 * too large)
 * @param[out] interp_state Interpolated Odometry message
 * @param[out] interp_primitive_id Interpolated primitive id
 * @param[out] interp_grf Interpolated GRF array
 */
void interpRobotPlan(const quad_msgs::msg::RobotPlan &msg, double t,
                     quad_msgs::msg::RobotState &interp_state,
                     int &interp_primitive_id, quad_msgs::msg::GRFArray &interp_grf);

/**
 * @brief Interpolate data from a MultiFootPlanContinuous message.
 * @param[in] msg MultiFootPlanContinuous message
 * @param[in] t Time since beginning of trajectory (will return last state if
 * too large)
 * @return MultiFootState message
 */
quad_msgs::msg::MultiFootState interpMultiFootPlanContinuous(
    const quad_msgs::msg::MultiFootPlanContinuous &msg, double t);

}
#endif // ROS2_UTILS_HPP