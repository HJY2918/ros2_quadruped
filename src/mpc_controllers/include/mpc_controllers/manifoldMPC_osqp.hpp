#ifndef MANIFOLD_MPC_OSQP_HPP
#define MANIFOLD_MPC_OSQP_HPP

#include "mpc_controllers/mpcbase.hpp"
// osqp-eigen
#include <OsqpEigen/OsqpEigen.h>
#include "mpc_controllers/quadProgpp/QuadProg++.hh"

#define STATE_DIM 12
#define CONTROL_DIM 12
#define CONTRAINT_DIM 5
#define NUM_LEG 4

class ManifoldMPCOSQP : public MPCBase
{
public:
  explicit ManifoldMPCOSQP(rclcpp::Node::SharedPtr node);

  // ~ManifoldMPC();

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
    void update_grf_ref(const std::vector<std::vector<bool>> &contact_schedule);

    void update_grf_ref2(const std::vector<std::vector<bool>> &contact_schedule);

    void update_grf_ref3(const Eigen::VectorXd &initial_state, const Eigen::MatrixXd &ref_traj,
      const std::vector<std::vector<bool>> &contact_schedule, const Eigen::MatrixXd &foot_positions_body);
    // Private member variables and methods
    void get_FxFu(const Eigen::VectorXd &initial_state, const Eigen::MatrixXd &ref_traj, 
                  Eigen::MatrixXd &foot_positions_world); // Compute the Fx and Fu matrices

    void get_QP_matrices(); // Compute the QP problem's Hessian and gradient, and the inequality and equality constraint matrix

    bool solve_QP_OSQP(const Eigen::VectorXd &initial_state,
                   const Eigen::MatrixXd &ref_traj,
                   Eigen::MatrixXd &foot_positions,
                   Eigen::MatrixXd &state_traj, Eigen::MatrixXd &control_traj);

    // instantiate the solver
    OsqpEigen::Solver solver;
    // allocate QP problem matrices and vectors
    Eigen::SparseMatrix<double> hessian;
    Eigen::VectorXd gradient;
    Eigen::SparseMatrix<double> linearMatrix;
    Eigen::VectorXd lowerBound;
    Eigen::VectorXd upperBound;

    // linearized error system
    // MatMN<double, CONTRAINT_DIM, 3> Aineq_unit_;
    MatMN<double, STATE_DIM, STATE_DIM> Fx_;
    MatMN<double, STATE_DIM, CONTROL_DIM> Fu_;
    VecM<double, STATE_DIM> dx0_;

    double mu_; // 摩擦系数
    Mat3<double> inv_Ib_;
    double decayRate_; // 衰减系数
    std::vector<double> Q_weight_;
    std::vector<double> Qf_weight_;
    std::vector<double> R_weight_;


    // 期望地面反作用力
    DMat<double> grf_ref;
    bool first_grf = true;

private:
    // balance controller weignt
    // Eigen::DiagonalMatrix<double, 6> S_;
    // Eigen::DiagonalMatrix<double, 12> W_;
    // Eigen::DiagonalMatrix<double, 12> U_;
    MatMN<double,12,12> G_, W_, U_;
    MatMN<double,6,6> S_;
    // OsqpEigen::Solver ud_solver;
    // // allocate QP problem matrices and vectors
    // Eigen::SparseMatrix<double> ud_hessian;
    // Eigen::VectorXd ud_gradient;
    // Eigen::SparseMatrix<double> ud_linearMatrix;
    // Eigen::VectorXd ud_lowerBound;
    // Eigen::VectorXd ud_upperBound;
    // Balance controller matrices
    MatMN<double, 6, CONTROL_DIM> A_;
    VecM<double, 6> b_;
    // double fz_max = 180;
    VecM<double,12> F_, F_prev_, g0T_;
    // VecM<double,12> F_prev_;
    Eigen::Matrix<double, 5, 3> friction_mat_;
    Eigen::MatrixXd CE_, CI_;
    Eigen::VectorXd ce0_, ci0_;
    double alpha_, beta_;

    Mat3<double> Kp_p_;
    Mat3<double> Kd_p_;
    Mat3<double> Kp_w_;
    Mat3<double> Kd_w_;

    void calConstraints(const Vec4<int> &contact);
    void solveQP();

    void get_A_b(const Eigen::VectorXd &foot_positions_body_vec, 
      const Vec3<double> &ddPcd, const Vec3<double> &dWbd, const RotMat<double> &rotM);




private:
    inline Eigen::VectorXd get_control_var_from_QPSolver(const Eigen::VectorXd &solution, int idx){
      return solution.segment<CONTROL_DIM>(STATE_DIM * (N_ + 1) + CONTROL_DIM * idx);
    }

    inline Eigen::VectorXd get_state_var_from_QPSolver(const Eigen::VectorXd &solution, int idx){
      return solution.segment<STATE_DIM>(STATE_DIM * idx);
    }

    inline Eigen::VectorXd get_state_pos_from_QPSolver(const Eigen::VectorXd &solution, int idx) {
      return solution.segment<3>(STATE_DIM * idx);
    }

    inline Eigen::VectorXd get_state_vel_from_QPSolver(const Eigen::VectorXd &solution, int idx) {
      return solution.segment<3>(STATE_DIM * idx + 3);
    }

    inline Eigen::VectorXd get_state_ori_from_QPSolver(const Eigen::VectorXd &solution, int idx) {
      return solution.segment<3>(STATE_DIM * idx + 6);
    }

    inline Eigen::VectorXd get_state_angvel_from_QPSolver(const Eigen::VectorXd &solution, int idx) {
      return solution.segment<3>(STATE_DIM * idx + 9);
    }

};



#endif // MANIFOLD_MPC_OSQP_HPP