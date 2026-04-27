#include <mpc_controllers/RFMPCCtrl.hpp>

RFMPCCtrl::RFMPCCtrl(rclcpp::Node::SharedPtr node) : MPCBase(node) {

    quad_utils::loadROS2Param(node_, "rfmpc.decay_rate", decayRate_);
    quad_utils::loadROS2Param(node_, "rfmpc.mu", mu_);
    std::vector<double> Q_weights_, R_weights_, Qf_weights_;
    quad_utils::loadROS2Param(node_, "rfmpc.Q_weight", Q_weights_);
    quad_utils::loadROS2Param(node_, "rfmpc.Qf_weight", Qf_weights_);
    quad_utils::loadROS2Param(node_, "rfmpc.R_weight", R_weights_);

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

    kronN_.setZero();
    invkronN_.setZero();
    kronN_ << 0,0,0,
              0,0,1,
              0,-1,0,
              0,0,-1,
              0,0,0,
              1,0,0,
              0,1,0,
              -1,0,0,
              0,0,0; // N矩阵
    invkronN_ = kronN_.completeOrthogonalDecomposition().pseudoInverse();
    
    // invkronN_ << 0,0,0,0,0,0.5,0,-0.5,0,
    //              0,0,-0.5,0,0,0,0.5,0,0,
    //              0,0.5,0,-0.5,0,0,0,0,0;

    friction_mat_ << 1, 0, -mu_,
                    -1, 0, -mu_, 
                    0, 1, -mu_, 
                    0, -1, -mu_, 
                    0, 0, 1, 
                    0, 0, -1;  // 摩擦系数矩阵
    
    friction_balance_mat_ << -1, 0, -mu_, 1, 0, -mu_, 0, -1, -mu_, 0, 1,
            -mu_, 0, 0, -1;
    
    Q_.setZero();
    Qf_.setZero();
    R_.setZero();
    // Q_ = Eigen::Map<const Eigen::VectorXd>(Q_weights_.data(), Q_weights_.size()).asDiagonal();
    // Qf_ = Eigen::Map<const Eigen::VectorXd>(Qf_weights_.data(), Qf_weights_.size()).asDiagonal();
    const Eigen::Map<const Eigen::VectorXd> Qw(Q_weights_.data(),  Q_weights_.size());
    const Eigen::Map<const Eigen::VectorXd> Qfw(Qf_weights_.data(), Qf_weights_.size());
    Q_.block<3,3>(0,0)   = Qw.segment<3>(0).asDiagonal();
    Q_.block<3,3>(3,3)   = Qw.segment<3>(6).asDiagonal();
    Q_.block<3,3>(6,6)   = Qw.segment<3>(3).asDiagonal();
    Q_.block<3,3>(9,9)   = Qw.segment<3>(9).asDiagonal();

    Qf_.block<3,3>(0,0)  = Qfw.segment<3>(0).asDiagonal();
    Qf_.block<3,3>(3,3)  = Qfw.segment<3>(6).asDiagonal();
    Qf_.block<3,3>(6,6)  = Qfw.segment<3>(3).asDiagonal();
    Qf_.block<3,3>(9,9)  = Qfw.segment<3>(9).asDiagonal();
    R_ = Eigen::Map<const Eigen::VectorXd>(R_weights_.data(), R_weights_.size()).asDiagonal();
    

    CE_eta.setZero();
    CE_w.setZero();
    CE_c.setZero();
    Cv_u.resize(3,12);
    Cv_u.setZero();
    Cw_u.resize(3,12);
    Cw_u.setZero();

    grf_ref.resize(N_, 12);
    F_prev_.setZero();
    F_balance.setZero();
    F_.setZero();
    for (int i = 0; i < 4; i++) {
        F_prev_(3 * i + 2) = mass_ * 9.81 / 4; // 默认值 15.097 * 9.81 / num_feet_，15.097为Go2理想总重量
        F_balance_prev_(3 * i + 2) = mass_ * 9.81 / 4;
    }

}

bool RFMPCCtrl::computeLegPlan(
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

    // -----------更新求解器---------------
    r1_ = foot_positions_body.block<1, 3>(0, 0).transpose();
    r2_ = foot_positions_body.block<1, 3>(0, 3).transpose();
    r3_ = foot_positions_body.block<1, 3>(0, 6).transpose();
    r4_ = foot_positions_body.block<1, 3>(0, 9).transpose();

    // 提取位置向量 (索引 0–2)
    xop = initial_state.segment<3>(0);
    // 提取姿态向量 (索引 3–5)
    Vec3<double> rpy = initial_state.segment<3>(3);
    Rop = math::rpyToRotMat(rpy);
    // 提取速度向量 (索引 6–8)
    vop = initial_state.segment<3>(6);
    // 提取角速度向量 (索引 9–11)
    wop = initial_state.segment<3>(9); // IMU读取的为局部坐标系下的角速度

    // 求解
    bool success = this->computePlan(initial_state, ref_traj, contact_schedule,
                                   foot_positions_world, foot_velocities_world,
                                   state_traj, control_traj);
    return success;

}

bool RFMPCCtrl::computePlan(const Eigen::VectorXd &initial_state, const Eigen::MatrixXd &ref_traj,
    const std::vector<std::vector<bool>> &contact_schedule,
    Eigen::MatrixXd &foot_positions, Eigen::MatrixXd &foot_velocities, 
    Eigen::MatrixXd &state_traj, Eigen::MatrixXd &control_traj)
{
    get_QP_sparse_form_eta(ref_traj); // 获取QP稀疏形式

    // 3. QP求解计时
    quad_utils::FunctionTimer timer_qp_solve("rfmpc_qp_solving");

    // 设置 QP 问题
    /*
    min 0.5 * x^T * H * x + c^T * x
    s.t. A * x = b
         G * x <= h
    x = [du0,x1,du1,x2,...,duN-1,xN]
    */
    qp_real *P = H.data();
    qp_real *c = f.data();
    qp_real *A = Aeq_.data();
    qp_real *b = beq_.data();
    qp_real *G = Aineq_.data();
    qp_real *h = bineq_.data();


    qp_int n = H.cols(); // 状态和输入维数
    qp_int m_eq = Aeq_.rows(); // 等式约束的数量
    qp_int m_ineq = Aineq_.rows(); // 不等式约束的数量

    for (int i = 0; i < n; ++i) {
        H(i, i) += 1e-6; // 必须添加极小的正则化，防止 qpSWIFT KKT 矩阵分解崩溃
    }

    // 设置 QP 问题
    QP *myQP;

    myQP = QP_SETUP_dense(n, m_ineq, m_eq, P, A, G, c, h, b, NULL, COLUMN_MAJOR_ORDERING);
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
    if (ExitCode == QP_OPTIMAL || ExitCode == QP_MAXIT) {
        F_ = F_prev_ + get_control_var_from_QPSolver(myQP->x, 0);
        // update state_traj and control_traj
        state_traj.row(0) = initial_state.transpose();
        for (int ihor = 0; ihor < N_ - 1; ihor++) { // 修复：必须是 N_ - 1，否则最后一次迭代时 ihor+1 会引发致命越界！
            if (ihor == 0) {
                control_traj.row(ihor) = F_.transpose();
            } else {
                control_traj.row(ihor) = F_prev_.transpose() + get_control_var_from_QPSolver(myQP->x, ihor).transpose();
            }
            state_traj.block<1, 3>(ihor + 1, 0) = get_state_pos_from_QPSolver(myQP->x, ihor).transpose();
            state_traj.block<1, 3>(ihor + 1, 6) = get_state_vel_from_QPSolver(myQP->x, ihor).transpose();
            Vec3<double> delta_theta = get_state_ori_from_QPSolver(myQP->x, ihor);
            RotMat<double> Rot = Rop * math::Exp(delta_theta);
            state_traj.block<1, 3>(ihor + 1, 3) = math::rotMatToRPY(Rot).transpose(); // orientation
            state_traj.block<1, 3>(ihor + 1, 9) = get_state_angvel_from_QPSolver(myQP->x, ihor).transpose();
        }
        F_prev_ = F_; // 保存上一次真实的受力 F
    } else {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 500, "qpSWIFT failed! Using fallback control.");
        for (int ihor = 0; ihor < N_ - 1; ihor++) {
            control_traj.row(ihor) = grf_ref.row(ihor);
        }
    }

	QP_CLEANUP_dense(myQP);

    diagnostics_.qpsolving_time = 1000.0 * timer_qp_solve.reportSilent();

    return true;

}

void RFMPCCtrl::update_grf_ref(const std::vector<std::vector<bool>> &contact_schedule)
{
    grf_ref.setZero();
    double contact_count;
    double grf_ref_z_;
    for (int i = 0; i < N_; i++) {
        contact_count = 0.0;
        for (int j = 0; j < 4; j++) {
            if (contact_schedule.at(i).at(j)) contact_count += 1.0;
        }
        if (contact_count == 0.0) {
            grf_ref_z_ = 0.0;
            RCLCPP_INFO(node_->get_logger(), "No contact detected");
        } else {
            grf_ref_z_ = mass_ * 9.81 / contact_count; 
        }
        for (int j = 0; j < 4; j++) {
            if (contact_schedule.at(i).at(j)) {
                grf_ref(i, 3 * j + 2) = grf_ref_z_;
            }
        }
    }

}

void RFMPCCtrl::update_grf_ref2(const Eigen::VectorXd &initial_state, const Eigen::MatrixXd &ref_traj,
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
        gradientqp_ = -A_.transpose() * S_ * b_ - beta_ * U_.transpose() * F_balance_prev_;
        balanceQP = QP_SETUP_dense(Hessianqp_.rows(), Cineq_.rows(), Ceq_.rows(), Hessianqp_.data(), Ceq_.data(), Cineq_.data(), gradientqp_.data(), cineq_.data(), ceq_.data(), NULL, COLUMN_MAJOR_ORDERING);
        qp_int ExitCode = QP_SOLVE(balanceQP);
        F_balance = get_control_var_from_QPSolver(balanceQP->x, 0);
        for (int i = 0; i < NUM_LEG; ++i) {
            if (!contact_schedule.at(j).at(i) || F_balance(3 * i + 2) < 1e-8) {
                F_balance(3 * i) = 0.0;
                F_balance(3 * i + 1) = 0.0;
                F_balance(3 * i + 2) = 0.0;
            }
        }
        F_balance_prev_ = F_balance;
        grf_ref.row(j) = F_balance.transpose();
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

void RFMPCCtrl::calConstraints(const std::vector<bool> &contact)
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
            Cineq_.block(5 * ciID, 3 * i, 5, 3) = friction_balance_mat_;
            ++ciID;
        } else {    // 非接触足
            Ceq_.block(3 * ceID, 3 * i, 3, 3) = I3;
            ++ceID;
        }
    }

}

void RFMPCCtrl::get_A_b(const Eigen::VectorXd &foot_positions_body_vec, 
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



void RFMPCCtrl::get_QP_sparse_form_eta(const Eigen::MatrixXd &ref_traj)
{
    // 1. 线性化计时
    quad_utils::FunctionTimer timer_linear("rfmpc_linearization");

    int nX = 12;
    int nU = 12;

    Eigen::Matrix3d Qx = Q_.block<3, 3>(0, 0);
    Eigen::Matrix3d Qv = Q_.block<3, 3>(3, 3);
    Eigen::Matrix3d Qeta = Q_.block<3, 3>(6, 6);
    Eigen::Matrix3d Qw = Q_.block<3, 3>(9, 9);

    Eigen::Matrix3d Qxf = Qf_.block<3, 3>(0, 0);
    Eigen::Matrix3d Qvf = Qf_.block<3, 3>(3, 3);
    Eigen::Matrix3d Qetaf = Qf_.block<3, 3>(6, 6);
    Eigen::Matrix3d Qwf = Qf_.block<3, 3>(9, 9);

    Eigen::VectorXd qt_(12);
    qt_ << xop, vop, Eigen::Vector3d::Zero(), wop;

    get_ABD_eta(); // 获取Ad_,Bd_,b_矩阵

    diagnostics_.lineartime = 1000.0 * timer_linear.reportSilent();

    // 2. QP问题构建计时
    quad_utils::FunctionTimer timer_qp_cons("rfmpc_qp_construction");

    // lb <= Fz <= ub
    Eigen::MatrixXd Fzd_ = Eigen::MatrixXd::Zero(4, N_);
    Fzd_.row(0) = grf_ref.col(2).transpose();
    Fzd_.row(1) = grf_ref.col(5).transpose();
    Fzd_.row(2) = grf_ref.col(8).transpose();
    Fzd_.row(3) = grf_ref.col(11).transpose();
    Eigen::MatrixXd lb_ = Eigen::MatrixXd::Zero(4, N_);
    lb_ = Fzd_ * (-1.0);
    Eigen::MatrixXd ub_ = Eigen::MatrixXd::Zero(4, N_);
    ub_ = Fzd_ * (2.0);

    // 初始化 H, f, Aineq, bineq, Aeq, beq
    H = Eigen::MatrixXd::Zero((nX + nU) * N_, (nX + nU) * N_);
    f = Eigen::VectorXd::Zero(H.rows());

    Aeq_ = Eigen::MatrixXd::Zero(nX * N_, (nX + nU) * N_);
    beq_ = Eigen::VectorXd::Zero(Aeq_.rows());

    int nAineq_unit = friction_mat_.rows();
    Aineq_ = Eigen::MatrixXd::Zero(4 * nAineq_unit * N_, (nX + nU) * N_);
    bineq_ = Eigen::VectorXd::Zero(Aineq_.rows());

    Vec3<double> rpyd;
    for (int i_hor = 0; i_hor < N_; i_hor++)
    {
        Eigen::Vector3d xd = ref_traj.block<1,3>(i_hor,0).transpose();
        Eigen::Vector3d vd = ref_traj.block<1,3>(i_hor,6).transpose();
        rpyd = ref_traj.block<1,3>(i_hor,3).transpose();
        RotMat<double> Rd = math::rpyToRotMat(rpyd);
        Eigen::Vector3d wd = ref_traj.block<1,3>(i_hor,9).transpose();

        // Objective function
        size_t idx_u = i_hor * (nX + nU);
        size_t idx_x = i_hor * (nX + nU) + nU;

        if (i_hor == N_ - 1)
        {
            H.block<12, 12>(idx_x, idx_x) = Qf_ *  std::pow(decayRate_, i_hor);
            f.segment(idx_x,3) = -Qxf * xd * std::pow(decayRate_, i_hor);
            f.segment(idx_x + 3,3) = -Qvf * vd * std::pow(decayRate_, i_hor);
            f.segment(idx_x + 6,3) = Qetaf * math::Log(Rd.transpose() * Rop) * std::pow(decayRate_, i_hor);
            f.segment(idx_x + 9,3) = -Qwf * wd * std::pow(decayRate_, i_hor);
        }
        else
        {
            H.block<12, 12>(idx_x, idx_x) = Q_ * std::pow(decayRate_, i_hor);
            f.segment(idx_x,3) = -Qx * xd * std::pow(decayRate_, i_hor);
            f.segment(idx_x + 3,3) = -Qv * vd * std::pow(decayRate_, i_hor);
            f.segment(idx_x + 6,3) = Qeta * math::Log(Rd.transpose() * Rop) * std::pow(decayRate_, i_hor);
            f.segment(idx_x + 9,3) = -Qw * wd * std::pow(decayRate_, i_hor);
        }
        H.block<12, 12>(idx_u, idx_u) = R_ * std::pow(decayRate_, i_hor);
        f.segment(idx_u, 12) = R_.transpose() * (F_prev_-grf_ref.row(i_hor).transpose()) * std::pow(decayRate_, i_hor);

        if (i_hor == 0)
        {
            // Aeq_.block<12, 24>(0, 0) << -Bd_, Eigen::MatrixXd::Identity(nX, nX);
            Aeq_.block(0, 0, nX, nU) = -Bd_;
            Aeq_.block(0, nU, nX, nX) = Eigen::MatrixXd::Identity(nX, nX);
            beq_.segment<12>(0) << Ad_ * qt_ + d_;
        }
        else
        {
            // Aeq_.block<12, 36>(i_hor * 12, (i_hor - 1) * 24 + 12) << -Ad_, -Bd_, Eigen::MatrixXd::Identity(nX, nX);
            // beq_.segment<12>(i_hor * 12) <<  d_;
            int rowAeq = i_hor * nX;
            int colAeq = (i_hor - 1) * (nX + nU) + nU;   // 指向 x_i
            Aeq_.block(rowAeq, colAeq, nX, nX) = -Ad_;
            Aeq_.block(rowAeq, colAeq + nX, nX, nU) = -Bd_;
            Aeq_.block(rowAeq, colAeq + nX + nU, nX, nX) = Eigen::MatrixXd::Identity(nX,nX);
            beq_.segment(rowAeq, nX) = d_;
        }

        // Inequality constraints
        Eigen::MatrixXd Fi = Eigen::MatrixXd::Zero(4 * nAineq_unit, 12);
        Eigen::VectorXd hi = Eigen::VectorXd::Zero(Fi.rows());
        for (size_t i_leg = 0; i_leg < 4; i_leg++)
        {
            size_t idx_F = i_leg * nAineq_unit;
            size_t idx_h = i_leg * 3;
            Fi.block(idx_F, idx_h, nAineq_unit, 3) = friction_mat_;
            Eigen::VectorXd friction_vec_(6);
            friction_vec_ << mu_*F_prev_(idx_h + 2)- F_prev_(idx_h),
                             mu_*F_prev_(idx_h + 2)+ F_prev_(idx_h),
                             mu_*F_prev_(idx_h + 2)- F_prev_(idx_h + 1),
                             mu_*F_prev_(idx_h + 2)+ F_prev_(idx_h + 1),
                             ub_(i_leg, i_hor) - F_prev_(idx_h + 2) + grf_ref(i_hor, idx_h + 2),
                             -lb_(i_leg, i_hor) + F_prev_(idx_h + 2) - grf_ref(i_hor, idx_h + 2);
            hi.segment(idx_F, friction_vec_.size()) = friction_vec_;
        }
        int idx_A = i_hor * 4 * nAineq_unit;
        int idx_z = i_hor * (nX + nU);
        Aineq_.block(idx_A, idx_z, Fi.rows(), Fi.cols()) = Fi;
        bineq_.segment(idx_A, hi.size()) = hi;
    }

    diagnostics_.qpconstrution_time = 1000.0 * timer_qp_cons.reportSilent();
}


void RFMPCCtrl::get_ABD_eta() {
    // 计算 Cx_x, Cx_v, Cv_v, Cv_u, Cv_c
    eta_co_xv();
    // 计算 CE_eta, CE_w, CE_c
    eta_co_R();
    // 计算Cw_x, Cw_eta, Cw_w, Cw_u, Cw_c
    eta_co_w();

    // Assemble matrices Ad_, Bd_, d_
    Ad_ <<  Cx_x, Cx_v, Eigen::MatrixXd::Zero(3, 6),
            Eigen::MatrixXd::Zero(3, 3), Cv_v, Eigen::MatrixXd::Zero(3, 6),
            Eigen::MatrixXd::Zero(3, 6), CE_eta, CE_w,
            Cw_x, Eigen::MatrixXd::Zero(3, 3), Cw_eta, Cw_w;

    Bd_ << Eigen::MatrixXd::Zero(3, 12),
         Cv_u,
         Eigen::MatrixXd::Zero(3, 12),
         Cw_u;

    d_ << Eigen::MatrixXd::Zero(3, 1),
         Cv_c,
         CE_c,
         Cw_c;

}

void RFMPCCtrl::eta_co_xv() {
    // 计算 Cx_x, Cx_v, Cv_v, Cv_u, Cv_c
    Cx_x = I3;
    Cx_v = I3 * dt_;

    Cv_v = I3;

    Eigen::MatrixXd Eye4(3,12);
    Eye4 << I3, I3, I3, I3;

    Cv_u = dt_ / mass_ * Eye4;

    Cv_c = Cv_u * F_prev_ + g_ * dt_;
}

void RFMPCCtrl::eta_co_R() {
    // 计算 CE_eta, CE_w, CE_c
    Eigen::Matrix<double, 9, 3> C_eta = math::kron(I3, Rop * math::skew(wop)) * kronN_ + math::kron(I3, Rop) * kron_skew(wop);
    Eigen::Matrix<double, 9, 3> C_w = math::kron(I3, Rop) * kronN_;
    Eigen::Matrix<double, 3, 3> RWW = Rop * math::skew(wop);
    Eigen::Matrix<double, 9, 1> vecRWW = Eigen::Map<const Eigen::Matrix<double, 9, 1>>(RWW.data());
    Eigen::Matrix<double, 9, 1> C_c = vecRWW - math::kron(I3, Rop) * kronN_ * wop;

    
    CE_eta = I3 + invkronN_ * dt_ * math::kron(I3, Rop.transpose()) * C_eta; 
    CE_w = invkronN_ * dt_ * math::kron(I3, Rop.transpose()) * C_w; 
    CE_c = invkronN_ * dt_ * math::kron(I3, Rop.transpose()) * C_c;
}


void RFMPCCtrl::eta_co_w() {
    // 计算 Cw_x, Cw_eta, Cw_w, Cw_u, Cw_c
    Eigen::MatrixXd hatr(3,12);
    Eigen::MatrixXd Eye4(3,12);

    Eye4 << I3, I3, I3, I3;
    hatr << math::skew(r1_), math::skew(r2_), math::skew(r3_), math::skew(r4_);
    Vec3<double> Mop = hatr * F_prev_;

    Eigen::Matrix3d temp_J_w = math::skew(Ib_ * wop) - math::skew(wop) * Ib_;
    Eigen::Vector3d sum_fop = Eye4 * F_prev_;

    Eigen::Matrix3d Cx = Rop.transpose() * math::skew(sum_fop);

    // ================== 核心物理陷阱修复（和官方不同！！） ==================
    // 在 LTI-MPC 行走中，必须假设足端相对 CoM 的位置保持不变。
    // 如果不清零 Cx，CoM 的前移会产生极大的虚假力矩，导致瞬间发散！
    Cx.setZero();
    // ====================================================

    Eigen::Matrix3d Ceta = math::kron(I3, (Rop.transpose() * Mop).transpose()) * kronN_ - temp_J_w * math::skew(wop);
    Eigen::Matrix3d Cw = temp_J_w;
    Eigen::MatrixXd Cu(3,12);
    Cu.setZero();
    Cu = Rop.transpose() * hatr;
    Eigen::Vector3d Cc = -math::skew(wop) * Ib_ * wop + Rop.transpose() * Mop - temp_J_w * wop - Cx * xop;

    Eigen::Matrix3d inv_Ib_ = Ib_.inverse();

    Cw_x =  dt_ * (inv_Ib_ * Cx);
    Cw_eta = dt_ * (inv_Ib_ * Ceta);
    Cw_w = dt_ * (inv_Ib_ * Cw) + I3;

    Cw_u = dt_ * (inv_Ib_ * Cu);
    Cw_c = dt_ * (inv_Ib_ * Cc); 
}

Eigen::MatrixXd RFMPCCtrl::kron_skew(const Vec3<double> &v) {
    Eigen::MatrixXd N(9,3);
    N.setZero();
    double d = v(0), e = v(1), f = v(2);
    N << 0, 0, 0, 
        e, -d, 0, 
        f, 0, -d,
        -e, d, 0,
        0, 0, 0,
        0, f, -e,
        -f, 0, d,
        0, -f, e,
        0, 0, 0;

    return N;
}