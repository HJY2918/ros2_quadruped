#ifndef CMPC_HPP_
#define CMPC_HPP_

#include "mpc_controllers/mpcbase.hpp"
#include <qpOASES.hpp>

// mpc
#define MPC_STATE_DIM 13
#define MPC_CONSTRAINT_DIM 20

class CMPC : public MPCBase
{
public:
    explicit CMPC(rclcpp::Node::SharedPtr node);

     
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
    bool calF(const Eigen::VectorXd &initial_state, const Eigen::MatrixXd &ref_traj, 
                const Eigen::MatrixXd &foot_positions_body, const std::vector<std::vector<bool>> &contact_schedule,
                const double &first_element_duration, int plan_index_diff);

    void calMatrixAcBc(const MatMN<double,3,4> &feet_pos_2_body, const RotMat<double> &R_yaw, const RotMat<double> &rot_matrix);

    void Continuous2Discrete(); // 离散化

    void calAqpBqp(const std::vector<std::vector<bool>> &contact_schedule);

    void solveQP();

    
    std::vector<double> Q_weights_;
    std::vector<double> R_weights_;
    Eigen::Matrix<double, 13, 1> Qi_;
    Eigen::Matrix<double, 12, 1> Ri_;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Q_;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> R_;
    // Vec6 bd_;
    VecM<double, 12> F_, F_prev_;
    double alpha_, beta_, mu_;
    double fz_min;
    double fz_max;

    Eigen::Matrix<double, 13, 13> Ac_; // 单刚体连续动力学Ac矩阵，状态为：3角度，3位置，3角速度，3速度，1重力加速度g
    Eigen::Matrix<double, 13, 12> Bc_; // 单刚体连续动力学Bc矩阵
    Eigen::Matrix<double, 13, 13> Ad_; // 单刚体离散动力学Ad矩阵
    Eigen::Matrix<double, 13, 12> Bd_; // 单刚体离散动力学Bd矩阵
    Eigen::Matrix<double, Eigen::Dynamic, 13> Aqp_;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Bqp_;

    // standard QP formulation
    // minimize 1/2 * x' * P * x + q' * x
    // subject to lb <= Ac * x <= ub
    Eigen::Matrix<double, -1, -1> H_qpoases;
    Eigen::VectorXd g_qpoases;
    Eigen::SparseMatrix<double> linear_constraints; // Ac
    Eigen::Matrix<double, Eigen::Dynamic, 1> lb_;
    Eigen::Matrix<double, Eigen::Dynamic, 1> ub_;
    Eigen::VectorXd X_solve;

};

#endif // CMPC_HPP_