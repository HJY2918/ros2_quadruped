#ifndef BALANCE_CONTROLLER_HPP_
#define BALANCE_CONTROLLER_HPP_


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
#include "quad_msgs/msg/robot_plan_diagnostics.hpp" // 存储诊断diagnostics信息



// 存储robotplan_diagnostics诊断信息的结构体
struct BalanceDiagnostics {
    // double compute_time, cost;
    // int iterations, horizon_length;
    // Eigen::VectorXi complexity_schedule;
    // Eigen::VectorXd element_times;
    double compute_time;

    void loadDiagnosticsMsg(quad_msgs::msg::RobotPlanDiagnostics &msg) {
        msg.compute_time = compute_time;
        // msg.cost = cost;
        // msg.iterations = iterations;
        // msg.horizon_length = horizon_length;

        // msg.complexity_schedule.resize(complexity_schedule.size());
        // msg.element_times.resize(element_times.size());
        // for (int i = 0; i < complexity_schedule.size(); i++) {
        // msg.complexity_schedule.at(i) = complexity_schedule[i];
        // msg.element_times.at(i) = element_times[i];
        // }
    }
};
class BalanceController
{
public:
    BalanceController(rclcpp::Node::SharedPtr node);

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
    bool computePlan(const Eigen::VectorXd &initial_state,
                   const Eigen::MatrixXd &ref_traj,
                   const std::vector<std::vector<bool>> &contact_schedule,
                   Eigen::MatrixXd &foot_positions,
                   Eigen::MatrixXd &foot_velocities,
                   Eigen::MatrixXd &state_traj, Eigen::MatrixXd &control_traj);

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
    bool computeLegPlan(const Eigen::VectorXd &initial_state,
                        const Eigen::MatrixXd &ref_traj,
                        const Eigen::MatrixXd &foot_positions_body,
                        Eigen::MatrixXd &foot_positions_world,
                        Eigen::MatrixXd &foot_velocities,
                        const std::vector<std::vector<bool>> &contact_schedule,
                        const Eigen::VectorXd &ref_ground_height,
                        const double &first_element_duration, int plan_index_diff,
                        const grid_map::GridMap &terrain,
                        Eigen::MatrixXd &state_traj,
                        Eigen::MatrixXd &control_traj);

    /** Method to update the prediction horizon length */
    void updateHorizonLength();

    /**
     * @brief Return the NLP diagnostics
     * @return NLP diagnostics with most recent meta-data
     */
    inline BalanceDiagnostics getNLPDiagnostics() const { return diagnostics_; }

private:

    rclcpp::Node::SharedPtr node_;
    
    /// Diagnostics struct for gathering metadata
    BalanceDiagnostics diagnostics_;
    
    /// Pointer to robot kinematics
    std::shared_ptr<quad_utils::QUADKD> quadKD_;

    /// Update rate for sending and receiving data;
    double update_rate_;

    /// Whether enable variable horizon
    bool enable_variable_horizon_ = false;

    /// Horizon length, maximal horizon length, minimal horizon length
    int N_, N_max_, N_min_;

    /// Time resolution
    double dt_;

    /// Whether warm start is needed
    bool require_init_;

    void calMatrixA(const MatMN<double,3,4> &feet_pos_2_body, const RotMat<double> &rotM);

    void calVectorBd(const Vec3<double> &ddPcd, const Vec3<double> &dWbd, const RotMat<double> &rotM);

    void calConstraints(const Vec4<int> &contact);

    void solveQP();

    MatMN<double,12,12> G_, W_, U_;
    MatMN<double,6,6> S_;
    Mat3<double> Ib_;
    VecM<double,6> bd_;
    Vec3<double> g_, pcb_;
    VecM<double,12> F_, F_prev_, g0T_;
    double mass_, alpha_, beta_, friction_ratio_;
    Eigen::MatrixXd CE_, CI_;
    Eigen::VectorXd ce0_, ci0_;
    Eigen::Matrix<double, 6, 12> A_;
    Eigen::Matrix<double, 5, 3> friction_mat_;
};


#endif // BALANCE_CONTROLLER_HPP_