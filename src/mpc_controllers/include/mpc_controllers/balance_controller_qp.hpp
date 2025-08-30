#ifndef BALANCE_CONTROLLER_QP_HPP_
#define BALANCE_CONTROLLER_QP_HPP_

#include "mpc_controllers/mpcbase.hpp"
#include "mpc_controllers/quadProgpp/QuadProg++.hh"
class BalanceControllerQP: public MPCBase
{
public:
    explicit BalanceControllerQP(rclcpp::Node::SharedPtr node);

     
    bool computePlan(const Eigen::VectorXd &initial_state,
                   const Eigen::MatrixXd &ref_traj,
                   const std::vector<std::vector<bool>> &contact_schedule,
                   Eigen::MatrixXd &foot_positions,
                   Eigen::MatrixXd &foot_velocities,
                   Eigen::MatrixXd &state_traj, Eigen::MatrixXd &control_traj) override;

    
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
                        Eigen::MatrixXd &control_traj) override;

    /** Method to update the prediction horizon length */
    void updateHorizonLength();


private:
    /// Whether enable variable horizon
    bool enable_variable_horizon_ = false;

    /// Horizon length, maximal horizon length, minimal horizon length
    int N_max_, N_min_;

    /// Whether warm start is needed
    bool require_init_;

    void get_A_b(const Eigen::VectorXd &foot_positions_body_vec, 
      const Vec3<double> &ddPcd, const Vec3<double> &dWbd, const RotMat<double> &rotM);
      
    void calConstraints(const Vec4<int> &contact);

    void solveQP();

    Mat3<double> Kp_p_;
    Mat3<double> Kd_p_;
    Mat3<double> Kp_w_;
    Mat3<double> Kd_w_;

    MatMN<double,12,12> G_, W_, U_;
    MatMN<double,6,6> S_;
    VecM<double,6> b_;
    VecM<double,12> F_, F_prev_, g0T_;
    double alpha_, beta_, friction_ratio_;
    Eigen::MatrixXd CE_, CI_;
    Eigen::VectorXd ce0_, ci0_;
    Eigen::Matrix<double, 6, 12> A_;
    Eigen::Matrix<double, 5, 3> friction_mat_;
};


#endif // BALANCE_CONTROLLER_QP_HPP_