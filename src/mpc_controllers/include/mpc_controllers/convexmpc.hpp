#ifndef CONVEXMPC_HPP_
#define CONVEXMPC_HPP_

#include "mpc_controllers/mpcbase.hpp"

class ConvexMPC : public MPCBase
{
public:
    explicit ConvexMPC(rclcpp::Node::SharedPtr node);

     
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


    void calConstraints(const std::vector<std::vector<bool>> &contact_schedule);

    void Continuous2Discrete(); // 离散化

    void calAqpBqp();

    void solveQP();


    Eigen::Matrix<double, -1, -1> H_qpoases;
    Eigen::VectorXd fT_qpoases;
    std::vector<double> Q_weights_;
    std::vector<double> R_weights_;
    Eigen::Matrix<double, 13, 1> Qi_;
    Eigen::Matrix<double, 12, 1> Ri_;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Q_;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> R_;
    Mat3<double> Ib_;
    // Vec6 bd_;
    Vec3<double> g_, pcb_;
    VecM<double, 12> F_, F_prev_;
    double mass_, alpha_, beta_, friction_ratio_;
    Eigen::MatrixXd CE_, CI_; // QP约束矩阵
    Eigen::VectorXd ce0_, ci0_; // QP约束向量
    // Eigen::Matrix<double, 6, 12> A_;    
    Eigen::Matrix<double, 5, 3> friction_mat_; // 摩擦系数矩阵

    Eigen::Matrix<double, 13, 13> Ac_; // 单刚体连续动力学Ac矩阵，状态为：3角度，3位置，3角速度，3速度，1重力加速度g
    Eigen::Matrix<double, 13, 12> Bc_; // 单刚体连续动力学Bc矩阵
    Eigen::Matrix<double, 13, 13> Ad_; // 单刚体离散动力学Ad矩阵
    Eigen::Matrix<double, 13, 12> Bd_; // 单刚体离散动力学Bd矩阵
    Eigen::Matrix<double, Eigen::Dynamic, 13> Aqp_;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Bqp_;
    quadprogpp::Vector<double> x; // QP优化结果

};

#endif // CONVEXMPC_HPP_