#ifndef MANIFOLD_MPC_HPP
#define MANIFOLD_MPC_HPP

#include "mpc_controllers/mpcbase.hpp"
#include "qpSWIFT.h"

#define STATE_DIM 12
#define CONTROL_DIM 12
#define CONTRAINT_DIM 6
#define NUM_LEG 4

class ManifoldMPC : public MPCBase
{
public:
  explicit ManifoldMPC(rclcpp::Node::SharedPtr node);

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

    void update_grf_ref2(const Eigen::VectorXd &initial_state, const Eigen::MatrixXd &ref_traj,
      const std::vector<std::vector<bool>> &contact_schedule, const Eigen::MatrixXd &foot_positions_body);
    // Private member variables and methods
    void get_FxFu(const Eigen::VectorXd &initial_state, const Eigen::MatrixXd &ref_traj, 
                  Eigen::MatrixXd &foot_positions_world); // Compute the Fx and Fu matrices

    void get_QP_matrices(); // Compute the QP problem's Hessian and gradient, and the inequality and equality constraint matrix

    bool solve_QP_qpSWIFT(const Eigen::VectorXd &initial_state,
                   const Eigen::MatrixXd &ref_traj,
                   Eigen::MatrixXd &foot_positions,
                   Eigen::MatrixXd &state_traj, Eigen::MatrixXd &control_traj);
  

    // QP Matrix interface to qpSWIFT
    DMat<double> Hessian_;
    DVec<double> gradient_;
    DMat<double> Aeq_;
    DVec<double> beq_;
    DMat<double> Aineq_;
    DVec<double> bineq_;
    MatMN<double, CONTRAINT_DIM, 3> Aineq_unit_;

    // linearized error system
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

    MatMN<double, 6, CONTROL_DIM> A_;
    VecM<double, 6> b_;
    VecM<double,12> F_, F_prev_;
    
    void get_A_b(const Eigen::VectorXd &foot_positions_body_vec, 
      const Vec3<double> &ddPcd, const Vec3<double> &dWbd, const RotMat<double> &rotM);
    void calConstraints(const std::vector<bool> &contact);

    Eigen::MatrixXd Ceq_, Cineq_;
    Eigen::VectorXd ceq_, cineq_;
    MatMN<double, 12, 12> Hessianqp_;
    VecM<double, 12> gradientqp_;

    MatMN<double,12,12> W_, U_;
    MatMN<double,6,6> S_;
    Eigen::Matrix<double, 5, 3> friction_mat_;

    double alpha_, beta_;
    Mat3<double> Kp_p_;
    Mat3<double> Kd_p_;
    Mat3<double> Kp_w_;
    Mat3<double> Kd_w_;

    

private:
    inline Eigen::VectorXd get_control_var_from_QPSolver(const double* array, int idx){
      int startIdx = idx * (CONTROL_DIM + STATE_DIM);
      Eigen::VectorXd result(CONTROL_DIM);
      for (int i = 0; i < CONTROL_DIM; ++i) {
          result(i) = array[startIdx + i];  // 从数组中提取数据
      }
      return result;
    }

    inline Eigen::VectorXd get_state_var_from_QPSolver(const double* array, int idx){
      int startIdx = idx * (CONTROL_DIM + STATE_DIM) + CONTROL_DIM;
      Eigen::VectorXd result(STATE_DIM);
      for (int i = 0; i < STATE_DIM; ++i) {
          result(i) = array[startIdx + i];  // 从数组中提取数据
      }
      return result;
    }

    inline Eigen::VectorXd get_state_pos_from_QPSolver(const double* array, int idx) {
      int startIdx = idx * (CONTROL_DIM + STATE_DIM) + CONTROL_DIM;
      Eigen::VectorXd result(3);
      for (int i = 0; i < 3; ++i) {
          result(i) = array[startIdx + i];  // 从数组中提取数据
      }
      return result;
    }

    inline Eigen::VectorXd get_state_vel_from_QPSolver(const double* array, int idx) {
      int startIdx = idx * (CONTROL_DIM + STATE_DIM) + CONTROL_DIM + 3;
      Eigen::VectorXd result(3);
      for (int i = 0; i < 3; ++i) {
          result(i) = array[startIdx + i];  // 从数组中提取数据
      }
      return result;
    }

    inline Eigen::VectorXd get_state_ori_from_QPSolver(const double* array, int idx) {
      int startIdx = idx * (CONTROL_DIM + STATE_DIM) + CONTROL_DIM + 6;
      Eigen::VectorXd result(3);
      for (int i = 0; i < 3; ++i) {
          result(i) = array[startIdx + i];  // 从数组中提取数据
      }
      return result;
    }

    inline Eigen::VectorXd get_state_angvel_from_QPSolver(const double* array, int idx) {
      int startIdx = idx * (CONTROL_DIM + STATE_DIM) + CONTROL_DIM + 9;
      Eigen::VectorXd result(3);
      for (int i = 0; i < 3; ++i) {
          result(i) = array[startIdx + i];  // 从数组中提取数据
      }
      return result;
    }

};



#endif // MANIFOLD_MPC_HPP