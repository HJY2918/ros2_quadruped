#ifndef BALANCE_CONTROLLER_HPP_
#define BALANCE_CONTROLLER_HPP_

#include "mpc_controllers/mpcbase.hpp"
// #include "mpc_controllers/quadProgpp/QuadProg++.hh"
#include <OsqpEigen/OsqpEigen.h>

#define STATE_DIM 12
#define CONTROL_DIM 12
#define CONTRAINT_DIM 5
#define NUM_LEG 4
class BalanceController: public MPCBase
{
public:
    explicit BalanceController(rclcpp::Node::SharedPtr node);

     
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



private:
    void get_A_b(const Eigen::VectorXd &foot_positions_body_vec, 
      const Vec3<double> &ddPcd, const Vec3<double> &dWbd, const RotMat<double> &rotM);

    Eigen::DiagonalMatrix<double, 6> S_;
    Eigen::DiagonalMatrix<double, 12> W_;
    Eigen::DiagonalMatrix<double, 12> U_;
    VecM<double,12> F_, F_prev_;
    double alpha_, beta_, mu_;
    Eigen::Matrix<double, 6, 12> A_;
    VecM<double,6> b_;

    double fz_max = 180.0;

    Mat3<double> Kp_p_;
    Mat3<double> Kd_p_;
    Mat3<double> Kp_w_;
    Mat3<double> Kd_w_;

    OsqpEigen::Solver ud_solver;
    // allocate QP problem matrices and vectors
    Eigen::SparseMatrix<double> ud_hessian;
    Eigen::VectorXd ud_gradient;
    Eigen::SparseMatrix<double> ud_linearMatrix;
    Eigen::VectorXd ud_lowerBound;
    Eigen::VectorXd ud_upperBound;
};


#endif // BALANCE_CONTROLLER_HPP_