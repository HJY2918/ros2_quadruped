#include "rclcpp/rclcpp.hpp"
#include "quad_msgs/msg/robot_plan.hpp"
#include "std_msgs/msg/string.hpp"

class RobotPlanPublisher : public rclcpp::Node
{
public:
    RobotPlanPublisher() : Node("local_planner")
    {
        // 创建发布器，发布到 /robot_plan 主题
        publisher_ = this->create_publisher<quad_msgs::msg::RobotPlan>("~/robot_plan", rclcpp::QoS(rclcpp::KeepLast(10)));

        // 设置定时器，定期发布消息
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(1),
            std::bind(&RobotPlanPublisher::publish_robot_plan, this)
        );
    }

private:
    // 创建并填充消息
    quad_msgs::msg::RobotPlan plan_msg;
    void publish_robot_plan()
    {
        plan_msg.header.stamp = rclcpp::Clock(RCL_ROS_TIME).now(); // 获取当前时间戳
        rclcpp::Time now = plan_msg.header.stamp;
        // RCLCPP_INFO(this->get_logger(), "Current time: %f", now.seconds());
        
        // 这里根据需求填充 msg 中的字段，比如 states 和其他数据
        // 例如：
        quad_msgs::msg::RobotState robot_state_msg;
        robot_state_msg.header.stamp = plan_msg.header.stamp;
        robot_state_msg.body.header.stamp = plan_msg.header.stamp;
        robot_state_msg.body.pose.position.x = 0.0; // 示例数据
        robot_state_msg.body.pose.position.y = 0.0; // 示例数据
        robot_state_msg.body.pose.position.z = 0.0; // 示例数据
        robot_state_msg.body.pose.orientation.x = 0.0; // 示例数据
        robot_state_msg.body.pose.orientation.y = 0.0; // 示例数据
        robot_state_msg.body.pose.orientation.z = 0.0; // 示例数据
        robot_state_msg.body.pose.orientation.w = 1.0; // 示例数据
        robot_state_msg.body.twist.linear.x = 0.0; // 示例数据
        robot_state_msg.body.twist.linear.y = 0.0; // 示例数据
        robot_state_msg.body.twist.linear.z = 0.0; // 示例数据
        robot_state_msg.body.twist.angular.x = 0.0; // 示例数据
        robot_state_msg.body.twist.angular.y = 0.0; // 示例数据
        robot_state_msg.body.twist.angular.z = 0.0; // 示例数据

        robot_state_msg.joints.name.resize(12);
        robot_state_msg.joints.name = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7", "joint8", "joint9", "joint10", "joint11", "joint12"};
        robot_state_msg.joints.position.resize(12); // 假设有12个关节
        robot_state_msg.joints.velocity.resize(12); // 假设有12个关
        robot_state_msg.joints.effort.resize(12); // 假设有12个关节
        robot_state_msg.joints.position.assign(12, 0.0); // 示例数据
        robot_state_msg.joints.velocity.assign(12, 0.0); // 示例数据
        robot_state_msg.joints.effort.assign(12, 0.0); // 示例数据
        
        robot_state_msg.feet.header.stamp = plan_msg.header.stamp;
        robot_state_msg.feet.traj_index = 0; // 示例数据
        robot_state_msg.feet.feet.resize(4); // 假设有4个
        for (int i = 0; i < robot_state_msg.feet.feet.size(); i++) {
            robot_state_msg.feet.feet[i].position.x = 0.0; // 示例数据
            robot_state_msg.feet.feet[i].position.y = 0.0; // 示例数据
            robot_state_msg.feet.feet[i].position.z = 0.0; // 示例数据
            robot_state_msg.feet.feet[i].velocity.x = 0.0; // 示例数据
            robot_state_msg.feet.feet[i].velocity.y = 0.0; // 示例数据
            robot_state_msg.feet.feet[i].velocity.z = 0.0; // 示例数据
            robot_state_msg.feet.feet[i].acceleration.x = 0.0; // 示例数据
            robot_state_msg.feet.feet[i].acceleration.y = 0.0;
            robot_state_msg.feet.feet[i].acceleration.z = 0.0;
            robot_state_msg.feet.feet[i].contact = false; // 示例数据
            robot_state_msg.feet.feet[i].header.stamp = plan_msg.header.stamp;
        }


        quad_msgs::msg::GRFArray grf_array_msg;
        grf_array_msg.header.stamp = plan_msg.header.stamp;
        grf_array_msg.vectors.resize(4); // 假设有4个GRF向量, 且都为0
        for (int i = 0; i < grf_array_msg.vectors.size(); i++) {
            grf_array_msg.vectors[i].x = 0.0;
            grf_array_msg.vectors[i].y = 0.0;
            grf_array_msg.vectors[i].z = 0.0;
        }



        plan_msg.states.push_back(robot_state_msg);
        plan_msg.grfs.push_back(grf_array_msg);
        plan_msg.state_timestamp = now; // 设置状态时间戳
        // msg.plan_indices.push_back(current_plan_index_ + i);
        // msg.primitive_ids.push_back(ref_primitive_plan_(i));



        // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "plan_msg effort size after resize: %zu", plan_msg.states[0].joints.effort.size());
        // 发布消息
        // RCLCPP_INFO(this->get_logger(), "Publishing RobotPlan message");
        publisher_->publish(plan_msg);
        
    }

    // 创建发布器和定时器
    rclcpp::Publisher<quad_msgs::msg::RobotPlan>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
    // 初始化 ROS 2 客户端
    rclcpp::init(argc, argv);
    // 创建节点对象并开始发布
    rclcpp::spin(std::make_shared<RobotPlanPublisher>());
    // 关闭 ROS 2 客户端
    rclcpp::shutdown();
    return 0;
}
