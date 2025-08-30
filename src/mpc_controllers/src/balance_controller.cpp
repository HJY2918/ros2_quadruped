#include "mpc_controllers/balance_controller.hpp"



BalanceController::BalanceController(rclcpp::Node::SharedPtr node): MPCBase(node)
{
    std::vector<double> s,u,w,Kp,Kd,KR,Kw;
    quad_utils::loadROS2Param(node_, "balancecontroller.mu", mu_);
    quad_utils::loadROS2Param(node_, "balancecontroller.alpha", alpha_);
    quad_utils::loadROS2Param(node_, "balancecontroller.beta", beta_);
    quad_utils::loadROS2Param(node_, "balancecontroller.S", s);
    quad_utils::loadROS2Param(node_, "balancecontroller.U", u);
    quad_utils::loadROS2Param(node_, "balancecontroller.W", w);
    quad_utils::loadROS2Param(node_, "balancecontroller.Kp", Kp);
    quad_utils::loadROS2Param(node_, "balancecontroller.Kd", Kd);
    quad_utils::loadROS2Param(node_, "balancecontroller.KR", KR);
    quad_utils::loadROS2Param(node_, "balancecontroller.Kw", Kw);

    for (int i = 0; i < s.size(); i++)
    {
        S_.diagonal()(i) = s[i];
    }
    for (int i = 0; i < w.size(); i++)
    {
        W_.diagonal()(i) = w[i];
    }
    for (int i = 0; i < u.size(); i++)
    {
        U_.diagonal()(i) = u[i];
    }

    F_prev_.setZero();
    for (int i = 0; i < 12; i++)
    {
        F_prev_(i) = mass_ * 9.81 / 4;
    }

    Kp_p_ = Vec3<double>(Kp[0], Kp[1], Kp[2]).asDiagonal();
    Kd_p_ = Vec3<double>(Kd[0], Kd[1], Kd[2]).asDiagonal();
    Kp_w_ = Vec3<double>(KR[0], KR[1], KR[2]).asDiagonal();
    Kd_w_ = Vec3<double>(Kw[0], Kw[1], Kw[2]).asDiagonal();

    ud_hessian.resize(CONTROL_DIM, CONTROL_DIM);
    ud_gradient.resize(CONTROL_DIM);
    ud_gradient.setZero();
    ud_linearMatrix.resize(CONTRAINT_DIM * 4, CONTROL_DIM);
    ud_lowerBound.resize(CONTRAINT_DIM * 4);
    ud_lowerBound.setZero();
    ud_upperBound.resize(CONTRAINT_DIM * 4);
    ud_upperBound.setZero();

    for (int i = 0; i < NUM_LEG; ++i) {
        ud_linearMatrix.insert(CONTRAINT_DIM * i + 0, 3 * i) = 1;
        ud_linearMatrix.insert(CONTRAINT_DIM * i + 1, 3 * i) = 1;
        ud_linearMatrix.insert(CONTRAINT_DIM * i + 2, 3 * i + 1) = 1;
        ud_linearMatrix.insert(CONTRAINT_DIM * i + 3, 3 * i + 1) = 1;
        ud_linearMatrix.insert(CONTRAINT_DIM * i + 4, 3 * i + 2) = 1;

        ud_linearMatrix.insert(CONTRAINT_DIM * i + 0, 3 * i + 2) = -mu_;
        ud_linearMatrix.insert(CONTRAINT_DIM * i + 1, 3 * i + 2) = mu_;
        ud_linearMatrix.insert(CONTRAINT_DIM * i + 2, 3 * i + 2) = -mu_;
        ud_linearMatrix.insert(CONTRAINT_DIM * i + 3, 3 * i + 2) = mu_;
    }
    ud_linearMatrix.makeCompressed();


    // balancer controller qp setting
    ud_solver.settings()->setVerbosity(false); // output
    ud_solver.settings()->setAlpha(1.6);               // 过松弛
    ud_solver.settings()->setAdaptiveRho(true);        // 自适应 rho
    ud_solver.settings()->setPolish(true);             // 开启精修
    ud_solver.settings()->setWarmStart(true);
    ud_solver.settings()->setAbsoluteTolerance(1e-4);
    ud_solver.settings()->setRelativeTolerance(1e-4);
    ud_solver.settings()->setMaxIteration(500);
    // ud_solver.settings()->setTimeLimit(0.005);  // 秒级上限
    ud_solver.data()->setNumberOfVariables(CONTROL_DIM);
    ud_solver.data()->setNumberOfConstraints(CONTRAINT_DIM * 4);

    // ud_solver.data()->setHessianMatrix(ud_hessian);
    // ud_solver.data()->setGradient(ud_gradient);
    // ud_solver.data()->setLinearConstraintsMatrix(ud_linearMatrix);
    // ud_solver.data()->setLowerBound(ud_lowerBound);
    // ud_solver.data()->setUpperBound(ud_upperBound);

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
    Eigen::MatrixXd foot_positions_body_2 = foot_positions_body;

    // 求解
    bool success = this->computePlan(initial_state, ref_traj, contact_schedule,
                                   foot_positions_body_2, foot_velocities_world,
                                   state_traj, control_traj);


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

    state_traj.row(0) = initial_state.segment<12>(0).transpose();

    // TODO  : 求解
    RotMat<double> rotd_matrix;
    Vec3<double> ddPcd;
    Vec3<double> dWbd;
    Vec4<int> contact;

    Vec3<double> pos = initial_state.segment<3>(0);
    Vec3<double> rpy = initial_state.segment<3>(3);
    RotMat<double> rot_matrix = math::rpyToRotMat(rpy);
    Vec3<double> vel = initial_state.segment<3>(6);
    Vec3<double> omega = initial_state.segment<3>(9);

    for (int i = 0; i < N_ - 1; ++i)
    {
        Vec3<double> ref_p = ref_traj.block(i, 0, 1, 3).transpose();
        Vec3<double> ref_rpy = ref_traj.block(i, 3, 1, 3).transpose();
        rotd_matrix = math::rpyToRotMat(ref_rpy);
        Vec3<double> ref_v = ref_traj.block(i, 6, 1, 3).transpose();
        Vec3<double> ref_w = ref_traj.block(i, 9, 1, 3).transpose();
        // expected body acceleration
        ddPcd = Kp_p_ * (ref_p - pos) + Kd_p_ * (ref_v - vel);
        dWbd =  Kp_w_ * math::rotMatToExp(rotd_matrix * rot_matrix.transpose()) + 
                Kd_w_ * (Vec3<double>(0, 0, 0) - omega);

        get_A_b(foot_positions.row(i).transpose(), ddPcd, dWbd, rot_matrix);
        Eigen::Matrix<double, CONTROL_DIM, CONTROL_DIM> dense_ud_hessian;
        dense_ud_hessian.setZero();
        dense_ud_hessian = A_.transpose() * S_ * A_ + alpha_ * W_.toDenseMatrix() + beta_ * U_.toDenseMatrix();
        ud_hessian = dense_ud_hessian.sparseView();
        // ud_gradient = -b_.transpose() * S_ * A_ - beta_ * F_prev_.transpose() * U_;
        ud_gradient = -(A_.transpose() * S_ * b_) - beta_ * (U_.toDenseMatrix() * F_prev_);
        for (int j = 0; j < NUM_LEG; ++j) {
            ud_lowerBound.segment<CONTRAINT_DIM>(CONTRAINT_DIM * j) << 
                -OsqpEigen::INFTY,
                0,
                -OsqpEigen::INFTY,
                0,
                0;
            ud_upperBound.segment<CONTRAINT_DIM>(CONTRAINT_DIM * j) <<
                0,
                OsqpEigen::INFTY,
                0,
                OsqpEigen::INFTY,
                fz_max * (contact_schedule.at(i).at(j) ? 1 : 0);
        }
        if (!ud_solver.isInitialized()) {
            ud_solver.data()->setHessianMatrix(ud_hessian);
            ud_solver.data()->setGradient(ud_gradient);
            ud_solver.data()->setLinearConstraintsMatrix(ud_linearMatrix);
            ud_solver.data()->setLowerBound(ud_lowerBound);
            ud_solver.data()->setUpperBound(ud_upperBound);
            ud_solver.initSolver();
        } else
        {
            ud_solver.updateHessianMatrix(ud_hessian);
            ud_solver.updateGradient(ud_gradient);
            ud_solver.updateBounds(ud_lowerBound, ud_upperBound);
        }
        if(ud_solver.solveProblem() != OsqpEigen::ErrorExitFlag::NoError) {
            std::cerr << "ud OSQP solve failed" << "\n";
            return false;
        }
        // Update the solution
        Eigen::VectorXd ud_solution = ud_solver.getSolution();
        for (int j = 0; j < NUM_LEG; ++j) {
            if (!contact_schedule.at(i).at(j) || ud_solution(3 * j + 2) < 0) {
                RCLCPP_WARN(rclcpp::get_logger("balance_controller"), "Leg %d is not in contact or has negative vertical force", j);
            }
        }
        // if (i == 0)
        // {
            F_prev_ = ud_solution;
        // }
        // 输出：求解得到的优化的状态(x)state_traj，和控制输入(u)control_traj
        // 这里的initial_state没有意义，因为平衡控制器没法迭代求解后续状态
        state_traj.row(i+1) = ref_traj.row(i+1);
        control_traj.row(i) = ud_solution.transpose();
    }
    
    // diagnostics_ = ;
    diagnostics_.compute_time = timer.reportSilent();

    return true;
}

void BalanceController::get_A_b(const Eigen::VectorXd &foot_positions_body_vec,
    const Vec3<double> &ddPcd, const Vec3<double> &dWbd, const RotMat<double> &rotM)
{
    /*
        A_ = [    I3       I3       I3         I3   ]
             [  (r1d)x   (r2d)x    (r3d)x    (r4d)x ]
    */
    /*
        bd_ = [mass*(ddPc_d-g_)]
              [    IG*dWb_d    ]
    */
   for (int i = 0; i < 4; ++i) {
        A_.block<3, 3>(0, 3 * i) = Eigen::MatrixXd::Identity(3, 3);
        A_.block<3, 3>(3, 3 * i) = math::skew(foot_positions_body_vec.segment<3>(3 * i));
    }
    b_.head(3) = mass_ * (ddPcd - g_);
    b_.tail(3) = rotM * Ib_ * rotM.transpose() * dWbd;
}
