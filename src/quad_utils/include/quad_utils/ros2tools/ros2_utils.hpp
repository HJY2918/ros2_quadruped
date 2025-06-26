#ifndef ROS2_UTILS_HPP
#define ROS2_UTILS_HPP

#include "rclcpp/rclcpp.hpp"
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp/logger.hpp>

namespace quad_utils {
/**
 * @brief Load ros2 parameter into class variable
 * @param[in] node ROS2 node
 * @param[in] paramName string storing key of param in rosparam server
 * @param[in] varName address of variable to store loaded param
 * @return boolean success
 */
template <class ParamType>
inline bool loadROS2Param(const rclcpp::Node::SharedPtr &node,
                         const std::string &paramName, ParamType &varName) {
    if (!node->has_parameter(paramName)) {
        RCLCPP_ERROR(node->get_logger(), "Can't find param %s from parameter server", paramName.c_str());
        return false;
    }

    // Get the parameter value
    varName = node->get_parameter(paramName).get_value<ParamType>();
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
bool loadLifecycleParam(const rclcpp_lifecycle::LifecycleNode::SharedPtr& node,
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


}
#endif // ROS2_UTILS_HPP