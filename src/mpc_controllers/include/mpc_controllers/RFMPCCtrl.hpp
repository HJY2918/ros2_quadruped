#ifndef RFMPCCtrl_hpp
#define RFMPCCtrl_hpp

#include "mpc_controllers/mpcbase.hpp"
#include "qpSWIFT.h"

class RFMPCCtrl : public MPCBase {
public:
    explicit RFMPCCtrl(rclcpp::Node::SharedPtr node);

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
    
    void get_ABD_eta();

    // 计算常数矩阵 Cx_x, Cx_v, Cv_v, Cv_u, Cv_c
    void eta_co_xv();

    // 计算常数矩阵 CE_eta, CE_w, CE_c
    void eta_co_R();

    // 计算常数矩阵 Cw_x, Cw_eta, Cw_w, Cw_u, Cw_c
    void eta_co_w();

    void get_QP_sparse_form_eta(const Eigen::MatrixXd &ref_traj);

    Eigen::MatrixXd kron_skew(const Vec3<double> &v);

    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> H_qpoases;
    Eigen::VectorXd fT_qpoases;
    Eigen::Matrix<double, 12, 12> Q_;
    Eigen::Matrix<double, 12, 12> Qf_;
    Eigen::Matrix<double, 12, 12> R_;

    VecM<double,12> F_, F_prev_;
    double decayRate_, mu_;
    Eigen::MatrixXd H, Aeq_, Aineq_; // QP矩阵, QP约束矩阵
    Eigen::VectorXd f, beq_, bineq_; // QP向量, QP约束向量

    Eigen::Matrix<double, 6, 3> friction_mat_; // 摩擦系数矩阵

    Eigen::Matrix<double, 12, 12> Ad_; // 单刚体离散动力学Ad矩阵
    Eigen::Matrix<double, 12, 12> Bd_; // 单刚体离散动力学Bd矩阵
    Eigen::Matrix<double, 12, 1> d_;

    Eigen::Matrix<double, 9, 3> kronN_;
    Eigen::Matrix<double, 3, 9> invkronN_;

    Eigen::Matrix3d Cx_x, Cx_v, Cv_v, CE_eta, CE_w, CE_c, Cw_x, Cw_eta, Cw_w;
    Eigen::MatrixXd Cv_u, Cw_u;
    Eigen::Vector3d Cv_c, Cw_c;
    Vec3<double> r1_, r2_, r3_, r4_;

    Eigen::MatrixXd grf_ref_; // 期望地面反作用力
    Vec3<double> xop, vop, wop;
    RotMat<double> Rop;


};

#endif // RFMPCCtrl_hpp