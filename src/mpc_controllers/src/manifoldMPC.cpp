#include <mpc_controllers/manifoldMPC.hpp>

ManifoldMPC::ManifoldMPC(rclcpp::Node::SharedPtr node) : MPCBase(node)
{
    quad_utils::loadROS2Param(node_, "manifoldmpc.mu", mu_);
    quad_utils::loadROS2Param(node_, "manifoldmpc.decay_rate", decayRate_);
    quad_utils::loadROS2Param(node_, "manifoldmpc.Q_weight", Q_weight_);
    quad_utils::loadROS2Param(node_, "manifoldmpc.Qf_weight", Qf_weight_);
    quad_utils::loadROS2Param(node_, "manifoldmpc.R_weight", R_weight_);

    std::vector<double> s,u,w,Kp,Kd,KR,Kw;
    quad_utils::loadROS2Param(node_, "balancecontroller.alpha", alpha_);
    quad_utils::loadROS2Param(node_, "balancecontroller.beta", beta_);
    quad_utils::loadROS2Param(node_, "balancecontroller.S", s);
    quad_utils::loadROS2Param(node_, "balancecontroller.U", u);
    quad_utils::loadROS2Param(node_, "balancecontroller.W", w);
    quad_utils::loadROS2Param(node_, "balancecontroller.Kp", Kp);
    quad_utils::loadROS2Param(node_, "balancecontroller.Kd", Kd);
    quad_utils::loadROS2Param(node_, "balancecontroller.KR", KR);
    quad_utils::loadROS2Param(node_, "balancecontroller.Kw", Kw);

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
    Kp_p_ = Vec3<double>(Kp[0], Kp[1], Kp[2]).asDiagonal();
    Kd_p_ = Vec3<double>(Kd[0], Kd[1], Kd[2]).asDiagonal();
    Kp_w_ = Vec3<double>(KR[0], KR[1], KR[2]).asDiagonal();
    Kd_w_ = Vec3<double>(Kw[0], Kw[1], Kw[2]).asDiagonal();
    friction_mat_ << -1, 0, -mu_, 1, 0, -mu_, 0, -1, -mu_, 0, 1,
            -mu_, 0, 0, -1;

    Hessian_.resize((STATE_DIM + CONTROL_DIM) * N_, (STATE_DIM + CONTROL_DIM) * N_);
    Hessian_.setZero();
    gradient_.resize((STATE_DIM + CONTROL_DIM) * N_);
    gradient_.setZero();
    Aeq_.resize(STATE_DIM  * N_, (STATE_DIM + CONTROL_DIM) * N_);
    Aeq_.setZero();
    beq_.resize(STATE_DIM  * N_);
    beq_.setZero();
    Aineq_.resize(4 * CONTRAINT_DIM * N_, (STATE_DIM + CONTROL_DIM) * N_);
    Aineq_.setZero();
    bineq_.resize(4 * CONTRAINT_DIM * N_);
    bineq_.setZero();

    inv_Ib_ = Ib_.inverse();

    Aineq_unit_.setZero();
    Aineq_unit_ << 1, 0, -mu_,
                   -1, 0, -mu_,
                   0, 1, -mu_,
                   0, -1, -mu_,
                   0, 0, 1,
                   0, 0, -1;


    //  计算Hessian_, gradient_， Aineq_， 后面不变
    for (int ihor = 0; ihor < N_; ihor++) 
    {
        double decay = std::pow(decayRate_, ihor);
        for (int j = 0; j < NUM_LEG; j++)
        {
            Aineq_.block<CONTRAINT_DIM, 3>(ihor * 4 * CONTRAINT_DIM + j * CONTRAINT_DIM, ihor * (CONTROL_DIM + STATE_DIM) + j * 3) = Aineq_unit_;
        }
        for (int j = 0; j < CONTROL_DIM; ++j) {
            Hessian_((ihor * (STATE_DIM + CONTROL_DIM) + j), (ihor * (STATE_DIM + CONTROL_DIM) + j)) = decay * R_weight_[j];
        }
        for (int j = 0; j < STATE_DIM; ++j) {
            if (ihor == N_ - 1)
            {
                Hessian_((ihor * (STATE_DIM + CONTROL_DIM) + CONTROL_DIM + j), (ihor * (STATE_DIM + CONTROL_DIM) + CONTROL_DIM + j)) = decay * Qf_weight_[j];
            } else
            {
                Hessian_((ihor * (STATE_DIM + CONTROL_DIM) + CONTROL_DIM + j), (ihor * (STATE_DIM + CONTROL_DIM) + CONTROL_DIM + j)) = decay * Q_weight_[j];
            }
        }
    }

    // // 输出Aineq_, Hessian_
    // std::stringstream Aineq_ss, Hessian_ss;
    // Aineq_ss << Aineq_;
    // Hessian_ss << Hessian_;
    // RCLCPP_INFO(node_->get_logger(), "Aineq_: %s", Aineq_ss.str().c_str());
    // RCLCPP_INFO(node_->get_logger(), "Hessian_: %s", Hessian_ss.str().c_str());

    grf_ref.resize(N_, 12);
    // grf_ref.setZero();
    // for (int i = 0; i < NUM_LEG; i++) {
    //     grf_ref.col(3 * i + 2).fill(mass_ * 9.81 / 4); 
    // }
    // RCLCPP_INFO(node_->get_logger(), "Initial successfully");
    F_prev_.setZero();
    for (int i = 0; i < 4; i++)
    {
        F_prev_(3 * i + 2) = mass_ * 9.81 / 4;
    }
}

bool ManifoldMPC::computeLegPlan(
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
    // update_grf_ref(contact_schedule);
    update_grf_ref2(initial_state, ref_traj, contact_schedule, foot_positions_body);

    // 求解
    bool success = this->computePlan(initial_state, ref_traj, contact_schedule,
                                   foot_positions_world, foot_velocities_world,
                                   state_traj, control_traj);

    return success;

}

bool ManifoldMPC::computePlan(const Eigen::VectorXd &initial_state, const Eigen::MatrixXd &ref_traj,
    const std::vector<std::vector<bool>> &contact_schedule,
    Eigen::MatrixXd &foot_positions, Eigen::MatrixXd &foot_velocities, 
    Eigen::MatrixXd &state_traj, Eigen::MatrixXd &control_traj)
{
    // 1. 线性化计时
    quad_utils::FunctionTimer timer_linear("manifold_linearization");
    get_FxFu(initial_state, ref_traj, foot_positions); // calculate Fx_ and Fu_
    diagnostics_.lineartime = 1000.0 * timer_linear.reportSilent();

    // 输出Fx_, Fu_
    // std::stringstream Fx_ss, Fu_ss;
    // Fx_ss << Fx_;
    // Fu_ss << Fu_;
    // RCLCPP_INFO(node_->get_logger(), "Fx_: %s", Fx_ss.str().c_str());
    // RCLCPP_INFO(node_->get_logger(), "Fu_: %s", Fu_ss.str().c_str());

    // 2. QP问题构建计时
    quad_utils::FunctionTimer timer_qp_cons("manifold_qp_construction");
    get_QP_matrices(); // calculate Aeq_, beq_, bineq_
    diagnostics_.qpconstrution_time = 1000.0 * timer_qp_cons.reportSilent();

    // 输出Hessian_， Aeq_, beq_, bineq_
    // std::stringstream Hessian_ss, Aeq_ss, beq_ss, bineq_ss;
    // // Hessian_ss << Hessian_;
    // // Aeq_ss << Aeq_;
    // // beq_ss << beq_;
    // // bineq_ss << bineq_;
    // RCLCPP_INFO(node_->get_logger(), "Hessian_: %s", Hessian_ss.str().c_str());
    // RCLCPP_INFO(node_->get_logger(), "Aeq_: %s", Aeq_ss.str().c_str());
    // RCLCPP_INFO(node_->get_logger(), "beq_: %s", beq_ss.str().c_str());
    // RCLCPP_INFO(node_->get_logger(), "bineq_: %s", bineq_ss.str().c_str());

    
    // 3. QP求解计时
    quad_utils::FunctionTimer timer_qp_solve("manifold_qp_solving");
    bool success = solve_QP_qpSWIFT(initial_state, ref_traj, foot_positions, state_traj, control_traj);
    diagnostics_.qpsolving_time = 1000.0 * timer_qp_solve.reportSilent();

    return success;

}

bool ManifoldMPC::solve_QP_qpSWIFT(const Eigen::VectorXd &initial_state,
                   const Eigen::MatrixXd &ref_traj,
                   Eigen::MatrixXd &foot_positions,
                   Eigen::MatrixXd &state_traj, Eigen::MatrixXd &control_traj)
{
    /*
    min 0.5 * x^T * P * x + c^T * x
    s.t. A * x = b
         G * x <= h
    x = [du0,x1,du1,x2,...,duN-1,xN]
    */
    // solve QP with qpSWIFT
    QP *myQP = nullptr;
    // qp_real *P = Hessian_.data();
    // qp_real *c = gradient_.data();
    // qp_real *A = Aeq_.data();
    // qp_real *b = beq_.data();
    // qp_real *G = Aineq_.data();
    // qp_real *h = bineq_.data();

    // qp_int n = Hessian_.rows(); /*! Number of Decision Variables */
    // qp_int n_eq = Aeq_.rows(); /*! Number of equality Constraints */
    // qp_int n_ineq = Aineq_.rows(); /*! Number of Inequality Constraints */

    // /*! Setup Function Dense Format */
    // myQP = QP_SETUP_dense(n, n_ineq, n_eq, P, A, G, c, h, b, NULL, COLUMN_MAJOR_ORDERING);

    /*! Setup Function Dense Format */
    // if (myQP == nullptr)
    // {
        myQP = QP_SETUP_dense(Hessian_.rows(), Aineq_.rows(), Aeq_.rows(), Hessian_.data(), Aeq_.data(), Aineq_.data(), gradient_.data(), bineq_.data(), beq_.data(), NULL, COLUMN_MAJOR_ORDERING);
    // } else
    // {
    //     // 只需要改变数值，不需要重新构建QP
    //     // 只有Aeq_,beq_,bineq_需要更新
    //     densetosparse(myQP->p, myQP->n, Aeq_.data(), myQP->A); // 更新myQP->A
    //     myQP->b = beq_.data(); // 更新myQP->b
    //     myQP->h = bineq_.data(); // 更新myQP->h

    //     // 更新
    //     // 重新计算 KKT 矩阵，基于新的数据
    //     qp_int kkt_nnz, kkt_m;
    //     if (myQP->A) {
    //         kkt_nnz = myQP->P->nnz + (2 * myQP->G->nnz) + myQP->G->m + (2 * myQP->A->nnz);
    //         kkt_m = myQP->P->n + myQP->A->m + myQP->G->m;
    //     } else {
    //         kkt_nnz = myQP->P->nnz + (2 * myQP->G->nnz) + myQP->G->m;
    //         kkt_m = myQP->P->n + myQP->G->m;
    //     }

    //     SparseMatrixSetup(kkt_m, kkt_m, kkt_nnz, myQP->kkt_->kktmatrix->jc, myQP->kkt_->kktmatrix->ir, myQP->kkt_->kktmatrix->pr, myQP->kkt_->kktmatrix);
    //     formkktmatrix_full(myQP->P, myQP->G, myQP->A, myQP->Gt, myQP->At, myQP->kkt_->kktmatrix);

    // }
    /*!***************************************
	* 
	*	After this, you can change the solver settings like this
	*	myQP->options->maxit  = 30   (to change the maximum number of iterations to 30; default is 100)
	*	myQP->options->reltol = 1e-3 (to change the Relative tolerance to 1e-3; default is 1e-6)
	*	myQP->options->abstol  = 1e-3 (to change the Absolute tolerance to 1e-3; default is 1e-6)
	*	myQP->options->SIGMA  = 50 (to change the SIGMA to 50; default is 100; recommended not to change this)
	*	myQP->options->VERBOSE  = 0 (displays no output when set to 0; default is 1 which corresponds to complete verbose mode)
	*
	******************************************/
    qp_int ExitCode = QP_SOLVE(myQP);
    // if (myQP == NULL)
    // {
    //     RCLCPP_ERROR(node_->get_logger(), "QP Setup Failed");
    //     return false;
    // } else
    // {
    //     RCLCPP_INFO(node_->get_logger(), "Setup Time     : %f ms", myQP->stats_->tsetup * 1000.0);
    // }
	// if (ExitCode == QP_OPTIMAL)
	// {
	// 	RCLCPP_INFO(node_->get_logger(), "Solve Time     : %f ms", (myQP->stats_->tsolve + myQP->stats_->tsetup) * 1000.0);
	// 	RCLCPP_INFO(node_->get_logger(), "KKT_Solve Time : %f ms", myQP->stats_->kkt_time * 1000.0);
	// 	RCLCPP_INFO(node_->get_logger(), "LDL Time       : %f ms", myQP->stats_->ldl_numeric * 1000.0);
	// 	RCLCPP_INFO(node_->get_logger(), "Diff	       : %f ms", (myQP->stats_->kkt_time - myQP->stats_->ldl_numeric) * 1000.0);
	// 	RCLCPP_INFO(node_->get_logger(), "Iterations     : %ld", myQP->stats_->IterationCount);
    //     RCLCPP_INFO(node_->get_logger(), "Optimal Solution Found");
	// }
	// if (ExitCode == QP_MAXIT)
	// {
	// 	RCLCPP_INFO(node_->get_logger(), "Solve Time     : %f ms", myQP->stats_->tsolve * 1000.0);
	// 	RCLCPP_INFO(node_->get_logger(), "KKT_Solve Time : %f ms", myQP->stats_->kkt_time * 1000.0);
	// 	RCLCPP_INFO(node_->get_logger(), "LDL Time       : %f ms", myQP->stats_->ldl_numeric * 1000.0);
	// 	RCLCPP_INFO(node_->get_logger(), "Diff	       : %f ms", (myQP->stats_->kkt_time - myQP->stats_->ldl_numeric) * 1000.0);
	// 	RCLCPP_INFO(node_->get_logger(), "Iterations     : %ld", myQP->stats_->IterationCount);
	// 	RCLCPP_INFO(node_->get_logger(), "Maximum Iterations reached");
	// }

	// if (ExitCode == QP_FATAL)
	// {
	// 	RCLCPP_ERROR(node_->get_logger(), "Unknown Error Detected");
    //     return false;
	// }

	// if (ExitCode == QP_KKTFAIL)
	// {
	// 	RCLCPP_ERROR(node_->get_logger(), "LDL Factorization fail");
    //     return false;
	// }

    // update state_traj and control_traj
    /*! The Solution can be found as real pointer in myQP->x;It is an array of Dimension n*/
    // x : du0, dx1, du1, dx2,..., duN-1, dxN
    for (int ihor = 0; ihor < N_ - 1; ihor++) {
        control_traj.row(ihor) = grf_ref.row(ihor) + get_control_var_from_QPSolver(myQP->x, ihor).transpose();
        state_traj.block<1, 3>(ihor + 1, 0) = ref_traj.block<1, 3>(ihor + 1, 0) + get_state_pos_from_QPSolver(myQP->x, ihor).transpose(); // position
        state_traj.block<1, 3>(ihor + 1, 6) = ref_traj.block<1, 3>(ihor + 1, 6) + get_state_vel_from_QPSolver(myQP->x, ihor).transpose(); // vel
        RotMat<double> Rotd = math::rpyToRotMat(ref_traj.block<1, 3>(ihor + 1, 3));
        Vec3<double> delta_theta = get_state_ori_from_QPSolver(myQP->x, ihor);
        RotMat<double> Rot = Rotd * math::Exp(delta_theta);
        Vec3<double> rpy_qp = math::rotMatToRPY(Rot);
        state_traj.block<1, 3>(ihor + 1, 3) = rpy_qp.transpose(); // orientation
        Vec3<double> delta_omega = get_state_angvel_from_QPSolver(myQP->x, ihor);
        Vec3<double> omega_d = ref_traj.block<1, 3>(ihor + 1, 9).transpose();
        state_traj.block<1, 3>(ihor + 1, 9) = (Rot.transpose() * Rotd * omega_d + delta_omega).transpose(); // angular velocity
    }

    
    // // 逐行输出
    // for (int i = 0; i < control_traj.rows(); ++i) {
    //     // 输出control_traj 和 state_traj
    //     std::stringstream control_traj_ss,state_traj_ss, grf_ref_ss, ref_traj_ss,control_var_ss, state_var_ss;
    //     control_traj_ss << control_traj.row(i);
    //     grf_ref_ss << grf_ref.row(i);
    //     control_var_ss << get_control_var_from_QPSolver(myQP->x, i).transpose();
    //     RCLCPP_INFO(node_->get_logger(), "control_traj[%d]: %s", i, control_traj_ss.str().c_str());
    //     RCLCPP_INFO(node_->get_logger(), "grf_ref[%d]: %s", i, grf_ref_ss.str().c_str());
    //     RCLCPP_INFO(node_->get_logger(), "control_qp[%d]: %s", i, control_var_ss.str().c_str());
    //     state_traj_ss << state_traj.row(i+1);
    //     ref_traj_ss << ref_traj.row(i+1);
    //     state_var_ss << get_state_var_from_QPSolver(myQP->x, i).transpose();
    //     RCLCPP_INFO(node_->get_logger(), "state_traj[%d]: %s", i+1, state_traj_ss.str().c_str());
    //     RCLCPP_INFO(node_->get_logger(), "ref_traj[%d]: %s", i+1, ref_traj_ss.str().c_str());
    //     RCLCPP_INFO(node_->get_logger(), "state_qp[%d]: %s", i+1, state_var_ss.str().c_str());
    // }

    QP_CLEANUP_dense(myQP);

    return true;
}


void ManifoldMPC::update_grf_ref(const std::vector<std::vector<bool>> &contact_schedule)
{
    grf_ref.setZero();
    double contact_count;
    double grf_ref_z_;
    for (int i = 0; i < N_; i++) {
        contact_count = 0.0;
        for (int j = 0; j < NUM_LEG; j++) {
            if (contact_schedule.at(i).at(j)) contact_count += 1.0;
        }
        if (contact_count == 0.0) {
            grf_ref_z_ = 0.0;
            RCLCPP_INFO(node_->get_logger(), "No contact detected");
        } else {
            grf_ref_z_ = mass_ * 9.81 / contact_count; 
        }
        for (int j = 0; j < NUM_LEG; j++) {
            if (contact_schedule.at(i).at(j)) {
                grf_ref(i, 3 * j + 2) = grf_ref_z_;
            }
        }
    }
    // // 输出contact_schedule 和 grf_ref
    // for (int i = 0; i < N_; i++) {
    //     std::stringstream grf_ref_ss;
    //     grf_ref_ss << grf_ref.row(i);
    //     // RCLCPP_INFO(node_->get_logger(), "contact: %f, %f, %f, %f", contact_schedule.at(i).at(0), contact_schedule.at(i).at(1), contact_schedule.at(i).at(2), contact_schedule.at(i).at(3));
    //     RCLCPP_INFO(node_->get_logger(), "grf_ref[%d]: %s", i, grf_ref_ss.str().c_str());
    // }
}

void ManifoldMPC::update_grf_ref2(const Eigen::VectorXd &initial_state, const Eigen::MatrixXd &ref_traj,
      const std::vector<std::vector<bool>> &contact_schedule, const Eigen::MatrixXd &foot_positions_body)
{
    grf_ref.setZero();
    Vec3<double> pos = initial_state.segment<3>(0);
    Vec3<double> rpy = initial_state.segment<3>(3);
    RotMat<double> rot_matrix = math::rpyToRotMat(rpy);
    Vec3<double> vel = initial_state.segment<3>(6);
    Vec3<double> omega = initial_state.segment<3>(9);
    Vec3<double> ref_p = ref_traj.block(1, 0, 1, 3).transpose();
    Vec3<double> ref_rpy = ref_traj.block(1, 3, 1, 3).transpose();
    RotMat<double> rotd_matrix = math::rpyToRotMat(ref_rpy);
    Vec3<double> ref_v = ref_traj.block(1, 6, 1, 3).transpose();
    Vec3<double> ref_w = ref_traj.block(1, 9, 1, 3).transpose();
    // expected body acceleration
    Vec3<double> ddPcd = Kp_p_ * (ref_p - pos) + Kd_p_ * (ref_v - vel);
    Vec3<double> dWbd =  Kp_w_ * math::rotMatToExp(rotd_matrix * rot_matrix.transpose()) +
                        Kd_w_ * (ref_w - omega);
    QP *balanceQP = nullptr;
    for (int j = 0; j < 3; j++)
    {
        get_A_b(foot_positions_body.row(j).transpose(), ddPcd, dWbd, rot_matrix);
        calConstraints(contact_schedule.at(j));
        Hessianqp_ = A_.transpose() * S_ * A_ + alpha_ * W_ + beta_ * U_;
        gradientqp_ = -A_.transpose() * S_ * b_ - beta_ * U_.transpose() * F_prev_;
        balanceQP = QP_SETUP_dense(Hessianqp_.rows(), Cineq_.rows(), Ceq_.rows(), Hessianqp_.data(), Ceq_.data(), Cineq_.data(), gradientqp_.data(), cineq_.data(), ceq_.data(), NULL, COLUMN_MAJOR_ORDERING);
        qp_int ExitCode = QP_SOLVE(balanceQP);
        F_ = get_control_var_from_QPSolver(balanceQP->x, 0);
        for (int i = 0; i < NUM_LEG; ++i) {
            if (!contact_schedule.at(j).at(i) || F_(3 * i + 2) < 1e-8) {
                F_(3 * i) = 0.0;
                F_(3 * i + 1) = 0.0;
                F_(3 * i + 2) = 0.0;
            }
        }
        F_prev_ = F_;
        // std::stringstream F_ss;
        // F_ss << F_.transpose();
        // RCLCPP_INFO(node_->get_logger(), "F_: %s", F_ss.str().c_str());
        grf_ref.row(j) = F_.transpose();
        QP_CLEANUP_dense(balanceQP);
        balanceQP = nullptr;
    }
    double contact_count;
    double grf_ref_z_;
    for (int i = 3; i < N_; i++) {
        contact_count = 0.0;
        for (int j = 0; j < NUM_LEG; j++) {
            if (contact_schedule.at(i).at(j)) contact_count += 1.0;
        }
        if (contact_count == 0.0) {
            grf_ref_z_ = 0.0;
            RCLCPP_INFO(node_->get_logger(), "No contact detected");
        } else {
            grf_ref_z_ = mass_ * 9.81 / contact_count; 
        }
        for (int j = 0; j < NUM_LEG; j++) {
            if (contact_schedule.at(i).at(j)) {
                grf_ref(i, 3 * j + 2) = grf_ref_z_;
            }
        }
    }
}

void ManifoldMPC::calConstraints(const std::vector<bool> &contact)
{
    int contactLegNum = 0;
    for (int i(0); i < contact.size(); ++i) {
        if (contact.at(i)) {
            contactLegNum += 1;
        }
    }
    // 触地足摩擦约束， 每个触地足有5个约束， 12为接触力的维度
    Cineq_.resize(5 * contactLegNum, 12);
    cineq_.resize(5 * contactLegNum);
    // 非接触足支撑约束 [fx fy fz] = 0， 每个非接触足有3个约束
    Ceq_.resize(3 * (4 - contactLegNum), 12);
    ceq_.resize(3 * (4 - contactLegNum));

    Cineq_.setZero();
    cineq_.setZero(); // 右边的0向量
    Ceq_.setZero();
    ceq_.setZero(); // 右边的0向量

    int ceID = 0;
    int ciID = 0;
    for (int i(0); i < 4; ++i) {
        if (contact[i] == 1) { // 接触足
            Cineq_.block(5 * ciID, 3 * i, 5, 3) = friction_mat_;
            ++ciID;
        } else {    // 非接触足
            Ceq_.block(3 * ceID, 3 * i, 3, 3) = I3;
            ++ceID;
        }
    }

}

void ManifoldMPC::get_A_b(const Eigen::VectorXd &foot_positions_body_vec, 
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


void ManifoldMPC::get_FxFu(const Eigen::VectorXd &initial_state, const Eigen::MatrixXd &ref_traj, 
    Eigen::MatrixXd &foot_positions_world)
{
    // 计算Fx_和Fu_
    Fx_.setZero();
    Fu_.setZero();

    // unpack
    Vec3<double> xd = ref_traj.row(0).segment<3>(0); // desired position
    Vec3<double> vd = ref_traj.row(0).segment<3>(6); // desired velocity
    Vec3<double> rpyd = ref_traj.row(0).segment<3>(3); // desired roll/pitch/yaw
    // 转换为旋转矩阵
    RotMat<double> Rd = math::rpyToRotMat(rpyd);
    Vec3<double> omega_bodyd = ref_traj.row(0).segment<3>(9); // desired angular velocity in body frame

    Vec3<double> xop = initial_state.segment<3>(0); // current position
    Vec3<double> vop = initial_state.segment<3>(6); // current velocity
    Vec3<double> rpyop = initial_state.segment<3>(3); // current roll/pitch/yaw
    RotMat<double> Rop = math::rpyToRotMat(rpyop);
    Vec3<double> omega_bodyop = initial_state.segment<3>(9); // current angular velocity in body frame

    Vec3<double> foot_pos1 = foot_positions_world.row(0).segment<3>(0); // foot 1 position in world frame
    Vec3<double> foot_pos2 = foot_positions_world.row(0).segment<3>(3); // foot 2 position in world frame
    Vec3<double> foot_pos3 = foot_positions_world.row(0).segment<3>(6); // foot 3 position in world frame
    Vec3<double> foot_pos4 = foot_positions_world.row(0).segment<3>(9); // foot 4 position in world frame

    Vec3<double> dx = xop - xd;
    Vec3<double> dv = vop - vd;
    Vec3<double> dtheta = math::Log(Rd.transpose() * Rop);
    Vec3<double> domega_body = omega_bodyop - Rop.transpose() * Rd * omega_bodyd;
    dx0_ << dx, dv, dtheta, domega_body;

    MatMN<double, STATE_DIM, STATE_DIM> Gx;
    Gx.setZero();
    Gx.block<3, 3>(0, 0) = I3;
    Gx.block<3, 3>(3, 3) = I3;
    Gx.block<3, 3>(6, 6) = math::Exp(-dt_ * omega_bodyd);
    Gx.block<3, 3>(9, 9) = I3;
    MatMN<double, STATE_DIM, CONTROL_DIM> Gf;
    Gf.setZero();
    Gf.block<3, 3>(0, 0) = I3;
    Gf.block<3, 3>(3, 3) = I3;
    Gf.block<3, 3>(6, 6) = math::rightJacobianofSO3(dt_ * omega_bodyd);
    Gf.block<3, 3>(9, 9) = I3;

    MatMN<double, STATE_DIM, STATE_DIM> df_dx_;
    df_dx_.setZero();
    MatMN<double, STATE_DIM, CONTROL_DIM> df_du_;
    df_du_.setZero();

    // 计算df_dx_
    Mat3<double> E_dtheta = math::Exp(dtheta);
    Mat3<double> sumhat = math::skew(grf_ref.row(0).segment<3>(0)) + 
                           math::skew(grf_ref.row(0).segment<3>(3)) +
                           math::skew(grf_ref.row(0).segment<3>(6)) +
                           math::skew(grf_ref.row(0).segment<3>(9));
    Mat3<double> dfxw_dp = inv_Ib_ * (E_dtheta.transpose() * Rd.transpose() * sumhat);

    Mat3<double> dfxR_dtheta = E_dtheta.transpose() * math::skew(omega_bodyd) * (math::rightJacobianofSO3(dtheta)).transpose();
    Vec3<double> fxR = E_dtheta * omega_bodyd + domega_body;

    Vec3<double> r1 = foot_pos1 - xop;
    Vec3<double> r2 = foot_pos2 - xop;
    Vec3<double> r3 = foot_pos3 - xop;
    Vec3<double> r4 = foot_pos4 - xop;

    MatMN<double, 3, 12> hatr;
    hatr << math::skew(r1), math::skew(r2), math::skew(r3), math::skew(r4);
    Vec3<double> taup = hatr * grf_ref.row(0).transpose();

    Mat3<double> dfxw_dtheta = inv_Ib_ * (E_dtheta.transpose() * math::skew(Rd.transpose() * taup) * (math::rightJacobianofSO3(dtheta)).transpose()
                                - math::skew(fxR) * Ib_ * dfxR_dtheta
                                + math::skew(Ib_ * fxR) * dfxR_dtheta);
    Mat3<double> dfxw_domega = inv_Ib_ * (-math::skew(fxR) * Ib_ + math::skew(Ib_ * fxR));

    df_dx_.block<3, 3>(0, 3) = I3;
    df_dx_.block<3, 3>(6, 6) = dfxR_dtheta;
    df_dx_.block<3, 3>(6, 9) = I3;
    df_dx_.block<3, 3>(9, 0) = dfxw_dp;
    df_dx_.block<3, 3>(9, 6) = dfxw_dtheta;
    df_dx_.block<3, 3>(9, 9) = dfxw_domega;

    Vec3<double> r1d = foot_pos1 - xd;
    Vec3<double> r2d = foot_pos2 - xd;
    Vec3<double> r3d = foot_pos3 - xd;
    Vec3<double> r4d = foot_pos4 - xd;

    df_du_.block<3, 3>(3, 0) = (1.0 / mass_) * I3;
    df_du_.block<3, 3>(3, 3) = (1.0 / mass_) * I3;
    df_du_.block<3, 3>(3, 6) = (1.0 / mass_) * I3;
    df_du_.block<3, 3>(3, 9) = (1.0 / mass_) * I3;
    MatMN<double, 3, 12> hatrd;
    hatrd << math::skew(r1d), math::skew(r2d), math::skew(r3d), math::skew(r4d);
    df_du_.block<3, 12>(9, 0) = inv_Ib_ * (Rd.transpose() * hatrd);

    Fx_ = Gx + dt_ * Gf * df_dx_;
    Fu_ = dt_ * Gf * df_du_;
}

void ManifoldMPC::get_QP_matrices()
{
    // lb_ <= Fz <= ub_
    Eigen::MatrixXd Fzd_;
    Fzd_.resize(N_, 4);
    Fzd_.col(0) = grf_ref.col(2);
    Fzd_.col(1) = grf_ref.col(5);
    Fzd_.col(2) = grf_ref.col(8);
    Fzd_.col(3) = grf_ref.col(11);
    Eigen::MatrixXd lowFz_;
    lowFz_.resize(N_, 4);
    lowFz_ = Fzd_ * (0.0);
    Eigen::MatrixXd upFz_;
    upFz_.resize(N_, 4);
    upFz_ = Fzd_ * (3.0);

    // // 输出lb_, ub_
    // std::stringstream lb_ss, ub_ss;
    // lb_ss << lowFz_;
    // ub_ss << upFz_;
    // RCLCPP_INFO(node_->get_logger(), "lb_: %s", lb_ss.str().c_str());
    // RCLCPP_INFO(node_->get_logger(), "ub_: %s", ub_ss.str().c_str());

    for (int ihor = 0; ihor < N_; ihor++)
    {
        // Equality constraints
        if (ihor == 0){
            Aeq_.block<STATE_DIM, CONTROL_DIM + STATE_DIM>(0, 0) << 
                - Fu_, Eigen::MatrixXd::Identity(STATE_DIM, STATE_DIM);
            beq_.segment<STATE_DIM>(0) = Fx_ * dx0_;
        } else {
            Aeq_.block<STATE_DIM, CONTROL_DIM + 2 * STATE_DIM>(ihor * STATE_DIM, 
                CONTROL_DIM + (ihor - 1) * (CONTROL_DIM + STATE_DIM)) <<  
                -Fx_, -Fu_, Eigen::MatrixXd::Identity(STATE_DIM, STATE_DIM);
        }

        // Friction Constraint
        VecM<double, NUM_LEG * CONTRAINT_DIM> fricvec;
        for (int i = 0; i < NUM_LEG; i++) {
            fricvec.segment<CONTRAINT_DIM>(i * CONTRAINT_DIM) << mu_ * grf_ref(ihor, i * 3 + 2) - grf_ref(ihor, i * 3),
                                                                 mu_ * grf_ref(ihor, i * 3 + 2) + grf_ref(ihor, i * 3),
                                                                 mu_ * grf_ref(ihor, i * 3 + 2) - grf_ref(ihor, i * 3 + 1),
                                                                 mu_ * grf_ref(ihor, i * 3 + 2) + grf_ref(ihor, i * 3 + 1),
                                                                 upFz_(ihor, i) - grf_ref(ihor, i * 3 + 2),
                                                                 -lowFz_(ihor, i) + grf_ref(ihor, i * 3 + 2);
        }
        // // 输出fricvec
        // std::stringstream fricvec_ss;
        // fricvec_ss << fricvec.transpose();
        // RCLCPP_INFO(node_->get_logger(), "fricvec: %s", fricvec_ss.str().c_str());
        bineq_.segment<NUM_LEG * CONTRAINT_DIM>(ihor * NUM_LEG * CONTRAINT_DIM) = fricvec;
    }

}
