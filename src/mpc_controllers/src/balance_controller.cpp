#include "mpc_controllers/balance_controller.hpp"



BalanceController::BalanceController(rclcpp::Node::SharedPtr node): MPCBase(node)
{
    // node_ = node;

    // // 初始化参数
    // quad_utils::loadROS2Param(node_, "horizon_length", N_);  // 默认值 26
    // quad_utils::loadROS2Param(node_, "timestep", dt_);      // 默认值 0.03
    // quadKD_ = std::make_shared<quad_utils::QUADKD>();
    std::vector<double> s,u,w;
    quad_utils::loadROS2Param(node_, "balancecontroller.mu", friction_ratio_);
    quad_utils::loadROS2Param(node_, "balancecontroller.alpha", alpha_);
    quad_utils::loadROS2Param(node_, "balancecontroller.beta", beta_);
    quad_utils::loadROS2Param(node_, "balancecontroller.S", s);
    quad_utils::loadROS2Param(node_, "balancecontroller.U", u);
    quad_utils::loadROS2Param(node_, "balancecontroller.W", w);

    // alpha_ = 0.001;     
    // beta_ = 0.1;
    // friction_ratio_ = 0.4; // 摩擦系数mu
    friction_mat_ << 1, 0, friction_ratio_, -1, 0, friction_ratio_, 0, 1, friction_ratio_, 0, -1,
            friction_ratio_, 0, 0, 1;   // 摩擦系数矩阵
    // VecM<double,6> s;
    // VecM<double,12> w, u;
    // w << 10, 10, 4, 10, 10, 4, 10, 10, 4, 10, 10, 4; 
    // u << 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3;
    // s << 20, 20, 50, 450, 450, 450;
    S_.setZero();
    W_.setZero();
    U_.setZero();
    for (int i = 0; i < s.size(); i++)
    {
        S_(i, i) = s[i];
    }
    for (int i = 0; i < w.size(); i++)
    {
        W_(i, i) = w[i];
    }
    for (int i = 0; i < u.size(); i++)
    {
        U_(i, i) = u[i];
    }

    // S_ = s.asDiagonal();    // 权重矩阵
    // W_ = w.asDiagonal();    
    // U_ = u.asDiagonal();

    F_prev_.setZero();


    RCLCPP_INFO(node_->get_logger(), "Blance Controller initialized");
}

bool BalanceController::computeLegPlan(
    const Eigen::VectorXd &initial_state, const Eigen::MatrixXd &ref_traj,
    const Eigen::MatrixXd &foot_positions_body,
    Eigen::MatrixXd &foot_positions_world,
    Eigen::MatrixXd &foot_velocities_world,
    const std::vector<std::vector<bool>> &contact_schedule,
    const Eigen::VectorXd &ref_ground_height,
    const double &first_element_duration, int plan_index_diff,
    const grid_map::GridMap &terrain,
     Eigen::MatrixXd &state_traj,
    Eigen::MatrixXd &control_traj) 
{ 

    // 更新求解器

    // 求解
    bool success = this->computePlan(initial_state, ref_traj, contact_schedule,
                                   foot_positions_world, foot_velocities_world,
                                   state_traj, control_traj);

    if (enable_variable_horizon_) updateHorizonLength();

    return true;
}

bool BalanceController::computePlan(const Eigen::VectorXd &initial_state, const Eigen::MatrixXd &ref_traj,
    const std::vector<std::vector<bool>> &contact_schedule,
    Eigen::MatrixXd &foot_positions, Eigen::MatrixXd &foot_velocities,
    Eigen::MatrixXd &state_traj, Eigen::MatrixXd &control_traj)
{
    quad_utils::FunctionTimer timer("balance_solver");


    state_traj = Eigen::MatrixXd::Zero(N_, 12);
    control_traj = Eigen::MatrixXd::Zero(N_ - 1, 12);
    VecM<double,12> initial_state_vec = initial_state.segment(0, 12);
    // VecM<double,12> initial_state_vec = ref_traj.row(0).transpose();

    state_traj.row(0) = initial_state_vec.transpose();

    // TODO  : 求解
    MatMN<double,3,4> feet_pos_2_body;
    RotMat<double> rot_matrix;
    RotMat<double> rotd_matrix;
    Vec3<double> ddPcd;
    Vec3<double> dWbd;
    Vec4<int> contact;

    

    for (int j = 0; j < N_ - 1; ++j)
    {
        for (int i = 0; i < 4; ++i) {
            feet_pos_2_body.col(i) = foot_positions.row(j).segment<3>(3 * i) - ref_traj.row(j).segment<3>(0);
        }

        Vec3<double> ref_rpy = ref_traj.block(j, 3, 1, 3).transpose();
        rotd_matrix = math::rpyToRotMat(ref_rpy);
        Vec3<double> rpy = initial_state_vec.segment<3>(3);
        rot_matrix = math::rpyToRotMat(rpy);

        // 1 行、3 列的 block，然后转成 3×1
        Vec3<double> ref_p = ref_traj.block(j, 0, 1, 3).transpose();
        Vec3<double> ref_v = ref_traj.block(j, 6, 1, 3).transpose();
        Vec3<double> ref_w = ref_traj.block(j, 9, 1, 3).transpose();
        Vec3<double> pos = initial_state_vec.segment<3>(0);
        Vec3<double> vel = initial_state_vec.segment<3>(6);
        Vec3<double> omega = initial_state_vec.segment<3>(9);

        Mat3<double> Kp_p_ = Vec3<double>(150, 150, 150).asDiagonal();
        Mat3<double> Kd_p_ = Vec3<double>(50, 50, 50).asDiagonal();

        double kp_w_ = 400;
        Mat3<double> Kd_w_ = Vec3<double>(60, 60, 60).asDiagonal();
        // expected body acceleration
        ddPcd = Kp_p_ * (ref_p - pos) + Kd_p_ * (ref_v - vel);
        dWbd =  kp_w_ * math::rotMatToExp(rotd_matrix * rot_matrix.transpose()) + 
                Kd_w_ * (Vec3<double>(0, 0, 0) - omega);


        // contact = Vec4<int>(1, 1, 1, 1);
        for (int i = 0; i < 4; ++i) {
            if (contact_schedule.at(j).at(i) == 1) {
                contact[i] = 1;
            }
            else {
                contact[i] = 0;
            }
        }


        calMatrixA(feet_pos_2_body, rot_matrix); // 计算矩阵A
        calVectorBd(ddPcd, dWbd, rot_matrix);   // 计算向量bd
        calConstraints(contact);    // 计算约束矩阵CI_,CE_,ci_,ce_

        G_ = A_.transpose() * S_ * A_ + alpha_ * W_ + beta_ * U_;
        g0T_ = -bd_.transpose() * S_ * A_ - beta_ * F_prev_.transpose() * U_;

        solveQP();  //  求解二次规划问题

        F_prev_ = F_;

        // 输出：求解得到的优化的状态(x)state_traj，和控制输入(u)control_traj
        // 这里的initial_state_vec没有意义，因为平衡控制器没法迭代求解后续状态
        initial_state_vec = ref_traj.row(j+1).transpose();
        state_traj.row(j+1) = initial_state_vec;
        control_traj.row(j) = F_.transpose();

    }
    



    // diagnostics_ = ;
    diagnostics_.compute_time = timer.reportSilent();


    return true;
}


void BalanceController::updateHorizonLength() {
  if (diagnostics_.compute_time > dt_) {
    N_ =
        std::max(N_ - (int)std::floor(diagnostics_.compute_time / dt_), N_min_);
  } else {
    N_ = std::min(N_ + 1, N_max_);
  }

  N_ = std::max(std::min(N_, N_max_), N_min_);
//   std::cout << "N_ = " << N_ << std::endl;
}


void BalanceController::calMatrixA(const MatMN<double,3,4> &feet_pos_2_body, const RotMat<double> &rotM) {
    /*
        A_ = [    I3       I3       I3         I3   ]
             [(p1-pc)x  (p2-pc)x  (p3-pc)x  (p4-pc)x]
    */
    for (int i = 0; i < 4; ++i) {
        A_.block(0, 3 * i, 3, 3) = I3;
        A_.block(3, 3 * i, 3, 3) = math::skew(Vec3<double>(feet_pos_2_body.col(i)));
    }
}

void BalanceController::calVectorBd(const Vec3<double> &ddPcd, const Vec3<double> &dWbd, const RotMat<double> &rotM) {
    /*
        bd_ = [mass*(ddPc_d-g_)]
              [    IG*dWb_d    ]
    */
    bd_.head(3) = mass_ * (ddPcd - g_);
    bd_.tail(3) = rotM * Ib_ * rotM.transpose() * dWbd;
}

void BalanceController::calConstraints(const Vec4<int> &contact) {
    int contactLegNum = 0;
    for (int i(0); i < 4; ++i) {
        if (contact[i] == 1) {
            contactLegNum += 1;
        }
    }

     // 触地足摩擦约束， 每个触地足有5个约束， 12为接触力的维度
    CI_.resize(5 * contactLegNum, 12);
    ci0_.resize(5 * contactLegNum);
    // 非接触足支撑约束 [fx fy fz] = 0， 每个非接触足有3个约束
    CE_.resize(3 * (4 - contactLegNum), 12);
    ce0_.resize(3 * (4 - contactLegNum));

    CI_.setZero();
    ci0_.setZero(); // 右边的0向量
    CE_.setZero();
    ce0_.setZero(); // 右边的0向量

    int ceID = 0;
    int ciID = 0;
    for (int i(0); i < 4; ++i) {
        if (contact[i] == 1) { // 接触足
            CI_.block(5 * ciID, 3 * i, 5, 3) = friction_mat_;
            ++ciID;
        } else {    // 非接触足
            CE_.block(3 * ceID, 3 * i, 3, 3) = I3;
            ++ceID;
        }
    }
}

void BalanceController::solveQP() {
    const long n = F_.size();       // 决策变量维度
    const long m = ce0_.size();     // 等式约束维度
    const long p = ci0_.size();     // 不等式约束维度

    /*
        solve_quadprog的求解二次规划问题：
        min 1/2 * x^T * G * x + g0^T * x
        s.t. CE^T * x  = ce0
             CI^T * x  >= ci0
    */

    quadprogpp::Matrix<double> G, CE, CI;
    quadprogpp::Vector<double> g0, ce0, ci0, x;

    G.resize(n, n);
    CE.resize(n, m);
    CI.resize(n, p);
    g0.resize(n);
    ce0.resize(m);
    ci0.resize(p);
    x.resize(n); // qp求解得到的决策变量

    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < n; ++j) {
            G[i][j] = G_(i, j);
        }
    }

    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < m; ++j) {
            CE[i][j] = CE_.transpose()(i, j); // 不加负号？
        }
    }

    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < p; ++j) {
            CI[i][j] = CI_.transpose()(i, j);
        }
    }

    for (int i = 0; i < n; ++i) {
        g0[i] = g0T_[i];
    }

    for (int i = 0; i < m; ++i) {
        ce0[i] = ce0_[i];
    }

    for (int i = 0; i < p; ++i) {
        ci0[i] = ci0_[i];
    }

    solve_quadprog(G, g0, CE, ce0, CI, ci0, x);

    for (int i = 0; i < n; ++i) {
        F_[i] = x[i];
    }
}