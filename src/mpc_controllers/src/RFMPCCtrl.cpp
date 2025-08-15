#include <mpc_controllers/RFMPCCtrl.hpp>

RFMPCCtrl::RFMPCCtrl(rclcpp::Node::SharedPtr node) : MPCBase(node) {
    decayRate_ = 1.0;

    quad_utils::loadROS2Param(node_, "rfmpc.mu", mu_);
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

    friction_mat_ << 1, 0, -mu_,
                    -1, 0, -mu_, 
                    0, 1, -mu_, 
                    0, -1, -mu_, 
                    0, 0, 1, 
                    0, 0, -1;  // 摩擦系数矩阵
    
    std::vector<double> Q_weights_, R_weights_, Qf_weights_;
    quad_utils::loadROS2Param(node_, "rfmpc.Q_weight", Q_weights_);
    quad_utils::loadROS2Param(node_, "rfmpc.Qf_weight", Qf_weights_);
    quad_utils::loadROS2Param(node_, "rfmpc.R_weight", R_weights_);

    Q_.setZero();
    Qf_.setZero();
    R_.setZero();
    Q_ = Eigen::Map<const Eigen::VectorXd>(Q_weights_.data(), Q_weights_.size()).asDiagonal();
    Qf_ = Eigen::Map<const Eigen::VectorXd>(Qf_weights_.data(), Qf_weights_.size()).asDiagonal();
    R_ = Eigen::Map<const Eigen::VectorXd>(R_weights_.data(), R_weights_.size()).asDiagonal();

    CE_eta.setZero();
    CE_w.setZero();
    CE_c.setZero();
    Cv_u.resize(3,12);
    Cv_u.setZero();
    Cw_u.resize(3,12);
    Cw_u.setZero();

    F_prev_.setZero();
    for (int i = 0; i < 4; i++) {
        F_prev_(3 * i + 2) = mass_ * 9.81 / 4; // 默认值 15.097 * 9.81 / num_feet_，15.097为Go2理想总重量
    }

    grf_ref_ = Eigen::MatrixXd::Zero(N_, 12);
    for (int i = 0; i < 4; i++) {
        grf_ref_.col(3 * i + 2).fill(mass_ * 9.81 / 4); 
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

    // 根据接触状态更新grf_ref_
    grf_ref_.setZero();
    int contact_count;
    double grf_ref_z_;
    for (int i = 0; i < N_; i++) {
        contact_count = 0;
        for (int j = 0; j < 4; j++) {
            if (contact_schedule[i][j]) {
                contact_count++;
            }
        }
        grf_ref_z_ = mass_ * 9.81 / contact_count;
        for (int j = 0; j < 4; j++) {
            if (contact_schedule[i][j]) {
                grf_ref_(i, 3 * j + 2) = grf_ref_z_;
            }
        }
    }
    //-----------------------------------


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

    // qp_int ExitCode = QP_SOLVE(myQP);
    QP_SOLVE(myQP);

    // if (myQP != NULL)
	// 	printf("Setup Time     : %f ms\n", myQP->stats_->tsetup * 1000.0);
	// if (ExitCode == QP_OPTIMAL)
	// {
	// 	printf("Solve Time     : %f ms\n", (myQP->stats_->tsolve + myQP->stats_->tsetup) * 1000.0);
	// 	printf("KKT_Solve Time : %f ms\n", myQP->stats_->kkt_time * 1000.0);
	// 	printf("LDL Time       : %f ms\n", myQP->stats_->ldl_numeric * 1000.0);
	// 	printf("Diff	       : %f ms\n", (myQP->stats_->kkt_time - myQP->stats_->ldl_numeric) * 1000.0);
	// 	printf("Iterations     : %ld\n", myQP->stats_->IterationCount);
	// 	printf("Optimal Solution Found\n");
	// }
	// if (ExitCode == QP_MAXIT)
	// {
	// 	printf("Solve Time     : %f ms\n", myQP->stats_->tsolve * 1000.0);
	// 	printf("KKT_Solve Time : %f ms\n", myQP->stats_->kkt_time * 1000.0);
	// 	printf("LDL Time       : %f ms\n", myQP->stats_->ldl_numeric * 1000.0);
	// 	printf("Diff	       : %f ms\n", (myQP->stats_->kkt_time - myQP->stats_->ldl_numeric) * 1000.0);
	// 	printf("Iterations     : %ld\n", myQP->stats_->IterationCount);
	// 	printf("Maximum Iterations reached\n");
	// }

	// if (ExitCode == QP_FATAL)
	// {
	// 	printf("Unknown Error Detected\n");
	// }

	// if (ExitCode == QP_KKTFAIL)
	// {
	// 	printf("LDL Factorization fail\n");
	// }

	/*! The Solution can be found as real pointer in myQP->x;It is an array of Dimension n*/
	// std::cout << "Solution" << std::endl;

	// for (int i = 0; i < n; ++i)
	// {
	// 	std::cout << "x[" << i << "]: " << myQP->x[i] << std::endl;
	// }

    for (int i = 0; i < 12; ++i)
	{
		F_(i) = F_prev_(i) +  myQP->x[i] ;
	}
    // 输出x[0]到x[11]
    RCLCPP_INFO(rclcpp::get_logger("RFMPCCtrl"), "x: [%f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f]",
        myQP->x[0], myQP->x[1], myQP->x[2], myQP->x[3], myQP->x[4], myQP->x[5], myQP->x[6], myQP->x[7], myQP->x[8], myQP->x[9], myQP->x[10], myQP->x[11]);

    RCLCPP_INFO(rclcpp::get_logger("RFMPCCtrl"), "F: [%f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f, %f]",
        F_(0), F_(1), F_(2), F_(3), F_(4), F_(5), F_(6), F_(7), F_(8), F_(9), F_(10), F_(11));
    F_prev_ = F_; // 保存上一次的F

    // 更新state_traj 和 control_traj
    control_traj = Eigen::MatrixXd::Zero(N_ - 1, 12);
    for (int i = 0; i < N_ - 1; ++i) {
        control_traj.block(i, 0, 1, 12) = F_.transpose();
    }

   

	QP_CLEANUP_dense(myQP);

    return true;

}

void RFMPCCtrl::get_QP_sparse_form_eta(const Eigen::MatrixXd &ref_traj)
{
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

    // lb <= Fz <= ub
    Eigen::MatrixXd Fzd_ = Eigen::MatrixXd::Zero(4, N_);
    Fzd_.row(0) = grf_ref_.col(2).transpose();
    Fzd_.row(1) = grf_ref_.col(5).transpose();
    Fzd_.row(2) = grf_ref_.col(8).transpose();
    Fzd_.row(3) = grf_ref_.col(11).transpose();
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
        f.segment(idx_u, 12) = R_.transpose() * (F_prev_-grf_ref_.row(i_hor).transpose()) * std::pow(decayRate_, i_hor);

        if (i_hor == 0)
        {
            Aeq_.block<12, 24>(0, 0) << -Bd_, Eigen::MatrixXd::Identity(nX, nX);
            beq_.segment<12>(0) << Ad_ * qt_ + d_;
        }
        else
        {
            Aeq_.block<12, 36>(i_hor * 12, (i_hor - 1) * 24 + 12) << -Ad_, -Bd_, Eigen::MatrixXd::Identity(nX, nX);
            beq_.segment<12>(i_hor * 12) <<  d_;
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
                             ub_(i_leg, i_hor) - F_prev_(idx_h + 2) + grf_ref_(i_hor, idx_h + 2),
                             -lb_(i_leg, i_hor) + F_prev_(idx_h + 2) - grf_ref_(i_hor, idx_h + 2);
            hi.segment(idx_F, friction_vec_.size()) = friction_vec_;
        }
        int idx_A = i_hor * 4 * nAineq_unit;
        int idx_z = i_hor * (nX + nU);
        Aineq_.block(idx_A, idx_z, Fi.rows(), Fi.cols()) = Fi;
        bineq_.segment(idx_A, hi.size()) = hi;
    }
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

    // 调试，输出Ad_, Bd_, d_
    // std::stringstream Ass,Bss,dss;
    // Ass << Ad_;
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Ad_: \n%s", Ass.str().c_str());
    // Bss << Bd_;
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Bd_: \n%s", Bss.str().c_str());
    // dss << d_;
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "d_: \n%s", dss.str().c_str());
    // std::exit(0);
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
    Eigen::Matrix<double, 9, 1> C_c = Eigen::Map<const Eigen::VectorXd>(RWW.data(), RWW.size()) - math::kron(I3, Rop) * kronN_ * wop;

    
    CE_eta = I3 + invkronN_ * dt_ * math::kron(I3, Rop.transpose()) * C_eta; 
    CE_w = invkronN_ * dt_ * math::kron(I3, Rop.transpose()) * C_w;  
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

    Eigen::Matrix3d Ceta = math::kron(I3, (Rop.transpose() * Mop).transpose()) * kronN_ - temp_J_w * math::skew(wop);
    Eigen::Matrix3d Cw = temp_J_w;
    Eigen::MatrixXd Cu(3,12);
    Cu.setZero();
    Cu = Rop.transpose() * hatr;
    Eigen::Vector3d Cc = -math::skew(wop) * Ib_ * wop + Rop.transpose() * Mop - temp_J_w * wop - Cx * xop;

    Eigen::Matrix3d inv_Ib_ = Ib_.inverse();
    // std::stringstream Ib, invIb;
    // Ib << Ib_;
    // RCLCPP_INFO(rclcpp::get_logger("RFMPCCtrl"), "Ib_: \n%s", Ib.str().c_str());
    // invIb << inv_Ib_;
    // RCLCPP_INFO(rclcpp::get_logger("RFMPCCtrl"), "inv_Ib_: \n%s", invIb.str().c_str());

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