#ifndef MPCBASE_HPP
#define MPCBASE_HPP
#include "quad_utils/quadrobot/quad_kd.hpp"
#include "quad_utils/ros2tools/ros2_utils.hpp"
#include "quad_utils/mathtools/matrix_utils.hpp"
#include "quad_utils/functiontimer/function_timer.hpp"

#include <grid_map_core/grid_map_core.hpp>

#include <math.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Dense>
#include <quad_msgs/msg/grf_array.hpp>
#include <quad_msgs/msg/leg_command.hpp>
#include <quad_msgs/msg/robot_plan.hpp>
#include <quad_msgs/msg/robot_state.hpp>
#include <quad_msgs/msg/multi_foot_plan_discrete.hpp>
#include <quad_msgs/msg/robot_plan_diagnostics.hpp> // 存储诊断diagnostics信息



// 存储robotplan_diagnostics诊断信息的结构体
struct MPCDiagnostics {
    double compute_time;
    double lineartime = 0.0;
    double qpconstrution_time = 0.0;
    double qpsolving_time = 0.0;
    void loadDiagnosticsMsg(quad_msgs::msg::RobotPlanDiagnostics &msg) {
        msg.compute_time = compute_time;
    }
};

class MPCBase {
public:
    MPCBase(rclcpp::Node::SharedPtr node) {
        node_ = node;
        // 初始化参数
        quad_utils::loadROS2Param(node_, "horizon_length", N_);  // 默认值 26
        quad_utils::loadROS2Param(node_, "timestep", dt_);      // 默认值 0.03
        // quad_utils::loadROS2Param(node_, "mass", mass_);
        // quad_utils::loadROS2Param(node_, "interia", interia_);

        quadKD_ = std::make_shared<quad_utils::QUADKD>();


        mass_ = quadKD_->mass_;
        g_ << 0, 0, -9.81;
        Ib_ = Vec3<double>(0.0792, 0.2085, 0.2265).asDiagonal(); // 机器人惯性矩阵
        // Ib_ = Vec3<double>(interia_[0], interia_[1], interia_[2]).asDiagonal();

    };

    virtual ~MPCBase() = default;

    /**
     * @brief Update the contact and dynamic matrices, solve, and return the
     * output
     * @param[in] initial_state Vector with initial state
     * @param[in] ref_traj Matrix holding desired reference trajectory
     * @param[in] contact_schedule Matrix holding the contact schedule
     * @param[in] foot_positions Matrix holding foot positions
     * @param[in] foot_velocities Matrix holding foot velocities
     * @param[in] first_element_duration Time duration to the next plan index
     * @param[in] plan_index_diff If the current solving is duplicated in the same
     * index
     * @param[out] state_traj Optimized state trajectory output         
     * @param[out] control_traj Optimized control trajectory output
     * @return good_solve
     */
    virtual bool computePlan(const Eigen::VectorXd &initial_state,
                   const Eigen::MatrixXd &ref_traj,
                   const std::vector<std::vector<bool>> &contact_schedule,
                   Eigen::MatrixXd &foot_positions,
                   Eigen::MatrixXd &foot_velocities,
                   Eigen::MatrixXd &state_traj, Eigen::MatrixXd &control_traj) = 0;

    /**
     * @brief Interface to Local Planner to update the contact and dynamic
     * matrices, solve, and return the output
     * @param initial_state Vector with initial state
     * @param ref_traj Matrix holding desired reference trajectory
     * @param foot_positions_body Matrix holding foot positions in body frame
     * @param foot_positions_world Matrix holding foot positions in world frame
     * @param foot_velocities Matrix holding foot velocities
     * @param contact_schedule A vector of sequence of contact
     * @param ref_ground_height  Matrix holding ground height at reference
     * footholds
     * @param first_element_duration Time duration to the next plan index
     * @param plan_index_diff Plan index difference of the last solve and the
     * current solve
     * @param[out] state_traj Matrix holding output state trajectory
     * @param[out] control_traj Matrix holding output control trajectory
     * @return whether solve successfully
     */
    virtual bool computeLegPlan(const Eigen::VectorXd &initial_state,
                        const Eigen::MatrixXd &ref_traj,
                        const Eigen::MatrixXd &foot_positions_body,
                        Eigen::MatrixXd &foot_positions_world,
                        Eigen::MatrixXd &foot_velocities,
                        const std::vector<std::vector<bool>> &contact_schedule,
                        const Eigen::VectorXd &ref_ground_height,
                        const double &first_element_duration, int plan_index_diff,
                        const grid_map::GridMap &terrain,
                        Eigen::MatrixXd &state_traj,
                        Eigen::MatrixXd &control_traj) = 0;

    /**
     * @brief Return the NLP diagnostics
     * @return NLP diagnostics with most recent meta-data
     */
    inline MPCDiagnostics getNLPDiagnostics() const { return diagnostics_; }

protected:
    rclcpp::Node::SharedPtr node_;

    /// Diagnostics struct for gathering metadata
    MPCDiagnostics diagnostics_;

    /// Pointer to robot kinematics
    std::shared_ptr<quad_utils::QUADKD> quadKD_;

    /// Update rate for sending and receiving data;
    double update_rate_;

    /// Time resolution
    double dt_;

    /// Horizon length, maximal horizon length, minimal horizon length
    int N_;

    Mat3<double> Ib_;
    // std::vector<double> interia_;
    Vec3<double> g_;
    double mass_;




};



#endif // MPCBASE_HPP