#include <mpc_controllers/manifoldMPC_osqp.hpp>

ManifoldMPCOSQP::ManifoldMPCOSQP(rclcpp::Node::SharedPtr node) : MPCBase(node)
{
    quad_utils::loadROS2Param(node_, "manifoldmpcosqp.mu", mu_);
    quad_utils::loadROS2Param(node_, "manifoldmpcosqp.decay_rate", decayRate_);
    quad_utils::loadROS2Param(node_, "manifoldmpcosqp.Q_weight", Q_weight_);
    quad_utils::loadROS2Param(node_, "manifoldmpcosqp.R_weight", R_weight_);
    inv_Ib_ = Ib_.inverse();

    // X : dx0,dx1,...,dxN-z,dxN, du0, du1,...,duN-1
    hessian.resize(STATE_DIM * (N_ + 1) + CONTROL_DIM * N_, STATE_DIM * (N_ + 1) + CONTROL_DIM * N_);
    for (int i = 0; i < STATE_DIM * (N_ + 1) + CONTROL_DIM * N_; ++i) {
        if (i < STATE_DIM * (N_ + 1))
        {
            int posQ = i % STATE_DIM;
            int ihor = i / STATE_DIM;
            double decay = std::pow(decayRate_, ihor);
            hessian.insert(i, i) = decay * Q_weight_[posQ];
        } else
        {
            int posR = (i - STATE_DIM * (N_ + 1)) % CONTROL_DIM;
            int ihor = (i - STATE_DIM * (N_ + 1)) / CONTROL_DIM;
            double decay = std::pow(decayRate_, ihor);
            hessian.insert(i, i) = decay * R_weight_[posR];
        }
    }
    hessian.makeCompressed();

    gradient.resize(STATE_DIM * (N_ + 1) + CONTROL_DIM * N_);
    gradient.setZero();

    linearMatrix.resize(STATE_DIM * (N_ + 1) + 4 * CONTRAINT_DIM * N_, STATE_DIM * (N_ + 1) + CONTROL_DIM * N_);
    // populate linear constraint matrix
    for (int i = 0; i < STATE_DIM * (N_ + 1); i++)
    {
        linearMatrix.insert(i, i) = -1;
    }

    for (int i = 0; i < NUM_LEG * N_; ++i) {
        linearMatrix.insert(STATE_DIM * (N_ + 1) + CONTRAINT_DIM * i, STATE_DIM * (N_ + 1) + 3 * i) = 1;
        linearMatrix.insert(STATE_DIM * (N_ + 1) + CONTRAINT_DIM * i + 1, STATE_DIM * (N_ + 1) + 3 * i) = 1;
        linearMatrix.insert(STATE_DIM * (N_ + 1) + CONTRAINT_DIM * i + 2, STATE_DIM * (N_ + 1) + 3 * i + 1) = 1;
        linearMatrix.insert(STATE_DIM * (N_ + 1) + CONTRAINT_DIM * i + 3, STATE_DIM * (N_ + 1) + 3 * i + 1) = 1;
        linearMatrix.insert(STATE_DIM * (N_ + 1) + CONTRAINT_DIM * i + 4, STATE_DIM * (N_ + 1) + 3 * i + 2) = 1;

        linearMatrix.insert(STATE_DIM * (N_ + 1) + CONTRAINT_DIM * i, STATE_DIM * (N_ + 1) + 3 * i + 2) = -mu_;
        linearMatrix.insert(STATE_DIM * (N_ + 1) + CONTRAINT_DIM * i + 1, STATE_DIM * (N_ + 1) + 3 * i + 2) = mu_;
        linearMatrix.insert(STATE_DIM * (N_ + 1) + CONTRAINT_DIM * i + 2, STATE_DIM * (N_ + 1) + 3 * i + 2) = -mu_;
        linearMatrix.insert(STATE_DIM * (N_ + 1) + CONTRAINT_DIM * i + 3, STATE_DIM * (N_ + 1) + 3 * i + 2) = mu_;
    }
    for (int i = 0; i < N_; i++)
        for (int j = 0; j < STATE_DIM; j++)
            for (int k = 0; k < STATE_DIM; k++)
            {
                linearMatrix.insert(STATE_DIM * (i + 1) + j, STATE_DIM * i + k) = 0; 
            }

    for (int i = 0; i < N_; i++)
        for (int j = 0; j < STATE_DIM; j++)
            for (int k = 0; k < CONTROL_DIM; k++)
            {
                linearMatrix.insert(STATE_DIM * (i + 1) + j, CONTROL_DIM * i + k + STATE_DIM * (N_ + 1))
                    = 0;
            }
    linearMatrix.makeCompressed(); 

    lowerBound.resize(STATE_DIM * (N_ + 1) + 4 * CONTRAINT_DIM * N_);
    lowerBound.setZero();
    upperBound.resize(STATE_DIM * (N_ + 1) + 4 * CONTRAINT_DIM * N_);
    upperBound.setZero();

    grf_ref.resize(N_, 12);

    // settings
    solver.settings()->setVerbosity(false); // output
    solver.settings()->setWarmStart(true);
    solver.settings()->setAbsoluteTolerance(1e-4);
    solver.settings()->setRelativeTolerance(1e-4);
    solver.settings()->setMaxIteration(200);
    solver.data()->setNumberOfVariables(STATE_DIM * (N_ + 1) + CONTROL_DIM * N_);
    solver.data()->setNumberOfConstraints(STATE_DIM * (N_ + 1) + 4 * CONTRAINT_DIM * N_);

    if (!solver.data()->setHessianMatrix(hessian))
    {
        RCLCPP_ERROR(node_->get_logger(), "Failed to set Hessian matrix");
        std::exit(0);
    }
        
    if (!solver.data()->setGradient(gradient))
    {
        RCLCPP_ERROR(node_->get_logger(), "Failed to set Gradient");
        std::exit(0);
    }
    if (!solver.data()->setLinearConstraintsMatrix(linearMatrix))
    {
        RCLCPP_ERROR(node_->get_logger(), "Failed to set Linear Constraints Matrix");
        std::exit(0);
    }
    if (!solver.data()->setLowerBound(lowerBound))
    {
        RCLCPP_ERROR(node_->get_logger(), "Failed to set Lower Bound");
        std::exit(0);
    }
    if (!solver.data()->setUpperBound(upperBound))
    {
        RCLCPP_ERROR(node_->get_logger(), "Failed to set Upper Bound");
        std::exit(0);
    }

    // instantiate the solver
    if (!solver.initSolver())
    {
        RCLCPP_ERROR(node_->get_logger(), "Failed to initialize solver");
        std::exit(0);
    }

    // --------------------------------------------------------------------------
    // ud_hessian.resize(CONTROL_DIM, CONTROL_DIM);
    // ud_gradient.resize(CONTROL_DIM);
    // ud_gradient.setZero();
    // ud_linearMatrix.resize(CONTRAINT_DIM * 4, CONTROL_DIM);
    // ud_lowerBound.resize(CONTRAINT_DIM * 4);
    // ud_lowerBound.setZero();
    // ud_upperBound.resize(CONTRAINT_DIM * 4);
    // ud_upperBound.setZero();

    // S_.diagonal() << 20, 20, 50, 450, 450, 450;
    // W_.diagonal() << 0.01, 0.01, 0.004, 0.01, 0.01, 0.004, 0.01, 0.01, 0.004, 0.01, 0.01, 0.004;
    // U_.diagonal() << 0.3, 0.3, 0.3, 0.3, 0.3, 0.3, 0.3, 0.3, 0.3, 0.3, 0.3, 0.3;

    alpha_ = 0.001;     
    beta_ = 0.1;
    friction_mat_ << 1, 0, mu_, -1, 0, mu_, 0, 1, mu_, 0, -1,
            mu_, 0, 0, 1;   // 摩擦系数矩阵
    VecM<double,6> s;
    VecM<double,12> w, u;
    w << 10, 10, 4, 10, 10, 4, 10, 10, 4, 10, 10, 4; 
    u << 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3;
    s << 20, 20, 50, 450, 450, 450;

    S_ = s.asDiagonal();    // 权重矩阵
    W_ = w.asDiagonal();    
    U_ = u.asDiagonal();
    F_prev_.setZero();

    Kp_p_ = Vec3<double>(150, 150, 150).asDiagonal();
    Kd_p_ = Vec3<double>(25, 25, 25).asDiagonal();
    Kp_w_ = Vec3<double>(200, 200, 200).asDiagonal();
    Kd_w_ = Vec3<double>(30, 30, 30).asDiagonal();

    A_.setZero();
    b_.setZero();

    // for (int i = 0; i < NUM_LEG; ++i) {
    //     ud_linearMatrix.insert(CONTRAINT_DIM * i + 0, 3 * i) = 1;
    //     ud_linearMatrix.insert(CONTRAINT_DIM * i + 1, 3 * i) = 1;
    //     ud_linearMatrix.insert(CONTRAINT_DIM * i + 2, 3 * i + 1) = 1;
    //     ud_linearMatrix.insert(CONTRAINT_DIM * i + 3, 3 * i + 1) = 1;
    //     ud_linearMatrix.insert(CONTRAINT_DIM * i + 4, 3 * i + 2) = 1;

    //     ud_linearMatrix.insert(CONTRAINT_DIM * i + 0, 3 * i + 2) = -mu_;
    //     ud_linearMatrix.insert(CONTRAINT_DIM * i + 1, 3 * i + 2) = mu_;
    //     ud_linearMatrix.insert(CONTRAINT_DIM * i + 2, 3 * i + 2) = -mu_;
    //     ud_linearMatrix.insert(CONTRAINT_DIM * i + 3, 3 * i + 2) = mu_;
    // }
    // ud_linearMatrix.makeCompressed();


    // // balancer controller qp setting
    // ud_solver.settings()->setVerbosity(false); // output
    // ud_solver.settings()->setWarmStart(true);
    // ud_solver.settings()->setAbsoluteTolerance(1e-3);
    // ud_solver.settings()->setRelativeTolerance(1e-3);
    // ud_solver.settings()->setMaxIteration(100);
    // ud_solver.data()->setNumberOfVariables(CONTROL_DIM);
    // ud_solver.data()->setNumberOfConstraints(CONTRAINT_DIM * 4);
    // // ud_solver.data()->setHessianMatrix(ud_hessian);
    // // ud_solver.data()->setGradient(ud_gradient);
    // // ud_solver.data()->setLinearConstraintsMatrix(ud_linearMatrix);
    // // ud_solver.data()->setLowerBound(ud_lowerBound);
    // // ud_solver.data()->setUpperBound(ud_upperBound);

}

bool ManifoldMPCOSQP::computeLegPlan(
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
    // update_grf_ref2(contact_schedule);
    update_grf_ref3(initial_state, ref_traj, contact_schedule, foot_positions_body);

    // 求解
    bool success = this->computePlan(initial_state, ref_traj, contact_schedule,
                                   foot_positions_world, foot_velocities_world,
                                   state_traj, control_traj);

    return success;

}

bool ManifoldMPCOSQP::computePlan(const Eigen::VectorXd &initial_state, const Eigen::MatrixXd &ref_traj,
    const std::vector<std::vector<bool>> &contact_schedule,
    Eigen::MatrixXd &foot_positions, Eigen::MatrixXd &foot_velocities, 
    Eigen::MatrixXd &state_traj, Eigen::MatrixXd &control_traj)
{
    get_FxFu(initial_state, ref_traj, foot_positions); // calculate Fx_ and Fu_

    get_QP_matrices(); // calculate Aeq_, beq_, bineq_

    bool success = solve_QP_OSQP(initial_state, ref_traj, foot_positions, state_traj, control_traj);

    return success;

}

bool ManifoldMPCOSQP::solve_QP_OSQP(const Eigen::VectorXd &initial_state,
                   const Eigen::MatrixXd &ref_traj,
                   Eigen::MatrixXd &foot_positions,
                   Eigen::MatrixXd &state_traj, Eigen::MatrixXd &control_traj)
{
    // update
    // auto t0 = std::chrono::high_resolution_clock::now();
    if (!solver.updateBounds(lowerBound, upperBound))
        return false;
    if (!solver.updateLinearConstraintsMatrix(linearMatrix))
        return false;

    // auto t1 = std::chrono::high_resolution_clock::now();
    if(solver.solveProblem() != OsqpEigen::ErrorExitFlag::NoError) {
      std::cerr << "OSQP solve failed" << "\n";
      return false;
    }
    // auto t2 = std::chrono::high_resolution_clock::now();

    // std::chrono::duration<double, std::milli> ms_double_1 = t1 - t0;
    // std::chrono::duration<double, std::milli> ms_double_2 = t2 - t1;

    // std::cout << "update time: " << ms_double_1.count() << "ms, solve time: " << ms_double_2.count() << "ms" << std::endl;

    Eigen::VectorXd QPSolution = solver.getSolution();

    // update state and control trajectories
    for (int ihor = 0; ihor < N_ - 1; ihor++) {
        control_traj.row(ihor) = grf_ref.row(ihor) + get_control_var_from_QPSolver(QPSolution, ihor).transpose();
        state_traj.block<1, 3>(ihor + 1, 0) = ref_traj.block<1, 3>(ihor + 1, 0) + get_state_pos_from_QPSolver(QPSolution, ihor + 1).transpose(); // position
        state_traj.block<1, 3>(ihor + 1, 6) = ref_traj.block<1, 3>(ihor + 1, 6) + get_state_vel_from_QPSolver(QPSolution, ihor + 1).transpose(); // vel
        RotMat<double> Rotd = math::rpyToRotMat(ref_traj.block<1, 3>(ihor + 1, 3));
        Vec3<double> delta_theta = get_state_ori_from_QPSolver(QPSolution, ihor + 1);
        RotMat<double> Rot = Rotd * math::Exp(delta_theta);
        Vec3<double> rpy_qp = math::rotMatToRPY(Rot);
        state_traj.block<1, 3>(ihor + 1, 3) = rpy_qp.transpose(); // orientation
        Vec3<double> delta_omega = get_state_angvel_from_QPSolver(QPSolution, ihor + 1);
        Vec3<double> omega_d = ref_traj.block<1, 3>(ihor + 1, 9).transpose();
        state_traj.block<1, 3>(ihor + 1, 9) = (Rot.transpose() * Rotd * omega_d + delta_omega).transpose(); // angular velocity
    }

    return true;
}


void ManifoldMPCOSQP::update_grf_ref(const std::vector<std::vector<bool>> &contact_schedule)
{
    if (first_grf)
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
    } else {
        grf_ref.topRows(N_ - 1) = grf_ref.bottomRows(N_ - 1);
        for (int i = 0; i < N_; i++) {
            for (int j = 0; j < NUM_LEG; j++) {
                if (!contact_schedule.at(i).at(j)) {
                    grf_ref(i, 3 * j) = 0.0;
                    grf_ref(i, 3 * j + 1) = 0.0;
                    grf_ref(i, 3 * j + 2) = 0.0;
                }
            }
        }
    }
    
}

void ManifoldMPCOSQP::update_grf_ref2(const std::vector<std::vector<bool>> &contact_schedule)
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
}

void ManifoldMPCOSQP::update_grf_ref3(const Eigen::VectorXd &initial_state, const Eigen::MatrixXd &ref_traj,
    const std::vector<std::vector<bool>> &contact_schedule,
    const Eigen::MatrixXd &foot_positions_body)
{
    grf_ref.setZero();
    Vec3<double> pos = initial_state.segment<3>(0);
    Vec3<double> rpy = initial_state.segment<3>(3);
    RotMat<double> rot_matrix = math::rpyToRotMat(rpy);
    Vec3<double> vel = initial_state.segment<3>(6);
    Vec3<double> omega = initial_state.segment<3>(9);
    for (int j = 0; j < 3; j++)
    {
        Vec3<double> ref_p = ref_traj.block(j, 0, 1, 3).transpose();
        Vec3<double> ref_rpy = ref_traj.block(j, 3, 1, 3).transpose();
        RotMat<double> rotd_matrix = math::rpyToRotMat(ref_rpy);
        Vec3<double> ref_v = ref_traj.block(j, 6, 1, 3).transpose();
        Vec3<double> ref_w = ref_traj.block(j, 9, 1, 3).transpose();
        // expected body acceleration
        Vec3<double> ddPcd = Kp_p_ * (ref_p - pos) + Kd_p_ * (ref_v - vel);
        Vec3<double> dWbd =  Kp_w_ * math::rotMatToExp(rotd_matrix * rot_matrix.transpose()) +
                Kd_w_ * (ref_w - omega);
        get_A_b(foot_positions_body.row(j).transpose(), ddPcd, dWbd, rot_matrix);
        Vec4<int> contact;
        for (int i = 0; i < 4; ++i) {
            if (contact_schedule.at(j).at(i) == 1) {
                contact[i] = 1;
            }
            else {
                contact[i] = 0;
            }
        }
        calConstraints(contact);
        G_ = A_.transpose() * S_ * A_ + alpha_ * W_ + beta_ * U_;
        g0T_ = -b_.transpose() * S_ * A_ - beta_ * F_prev_.transpose() * U_;
        solveQP();  //  求解二次规划问题
        for (int i = 0; i < NUM_LEG; ++i) {
            if (!contact_schedule.at(j).at(i) || F_(3 * i + 2) < 0) {
                F_(3 * i) = 0.0;
                F_(3 * i + 1) = 0.0;
                F_(3 * i + 2) = 0.0;
            }
        }
        F_prev_ = F_;
        grf_ref.row(j) = F_.transpose();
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



    
    // std::stringstream ddPcd_ss, dWbd_ss;
    // ddPcd_ss << "ddPcd: " << ddPcd.transpose();
    // dWbd_ss << "dWbd: " << dWbd.transpose();
    // RCLCPP_INFO(node_->get_logger(), "%s, %s", ddPcd_ss.str().c_str(), dWbd_ss.str().c_str());

//     Vec3<double> pos = initial_state.segment<3>(0);
//     Vec3<double> rpy = initial_state.segment<3>(3);
//     RotMat<double> rot_matrix = math::rpyToRotMat(rpy);
//     Vec3<double> vel = initial_state.segment<3>(6);
//     Vec3<double> omega = initial_state.segment<3>(9);
//     Vec3<double> ref_p = ref_traj.block(0, 0, 1, 3).transpose();
//     Vec3<double> ref_rpy = ref_traj.block(0, 3, 1, 3).transpose();
//     RotMat<double> rotd_matrix = math::rpyToRotMat(ref_rpy);
//     Vec3<double> ref_v = ref_traj.block(0, 6, 1, 3).transpose();
//     Vec3<double> ref_w = ref_traj.block(0, 9, 1, 3).transpose();
//     // expected body acceleration
//     Vec3<double> ddPcd = Kp_p_ * (ref_p - pos) + Kd_p_ * (ref_v - vel);
//     Vec3<double> dWbd =  Kp_w_ * math::rotMatToExp(rotd_matrix * rot_matrix.transpose()) +
//             Kd_w_ * (ref_w - omega);
//    for (int i = 0; i < N_; ++i) {
//         get_A_b(foot_positions_body.row(i).transpose(), ddPcd, dWbd, rot_matrix);
//         Eigen::Matrix<double, CONTROL_DIM, CONTROL_DIM> dense_ud_hessian;
//         dense_ud_hessian.setZero();
//         dense_ud_hessian = A_.transpose() * S_ * A_ + W_.toDenseMatrix() + U_.toDenseMatrix();
//         ud_hessian = dense_ud_hessian.sparseView();
//         ud_gradient = -b_.transpose() * S_ * A_ - F_prev_.transpose() * U_;
//         for (int j = 0; j < NUM_LEG; ++j) {
//             ud_lowerBound.segment<CONTRAINT_DIM>(CONTRAINT_DIM * j) << 
//                 -OsqpEigen::INFTY,
//                 0,
//                 -OsqpEigen::INFTY,
//                 0,
//                 0;
//             ud_upperBound.segment<CONTRAINT_DIM>(CONTRAINT_DIM * j) <<
//                 0,
//                 OsqpEigen::INFTY,
//                 0,
//                 OsqpEigen::INFTY,
//                 fz_max * (contact_schedule.at(i).at(j) ? 1 : 0);
//         }
//         if (!ud_solver.isInitialized()) {
//             ud_solver.data()->setHessianMatrix(ud_hessian);
//             ud_solver.data()->setGradient(ud_gradient);
//             ud_solver.data()->setLinearConstraintsMatrix(ud_linearMatrix);
//             ud_solver.data()->setLowerBound(ud_lowerBound);
//             ud_solver.data()->setUpperBound(ud_upperBound);
//             ud_solver.initSolver();
//         } else
//         {
//             ud_solver.updateHessianMatrix(ud_hessian);
//             ud_solver.updateGradient(ud_gradient);
//             ud_solver.updateBounds(ud_lowerBound, ud_upperBound);
//         }
//         if(ud_solver.solveProblem() != OsqpEigen::ErrorExitFlag::NoError) {
//             std::cerr << "ud OSQP solve failed" << "\n";
//             return;
//         }
//         // Update the solution
//         Eigen::VectorXd ud_solution = ud_solver.getSolution();
//         for (int j = 0; j < NUM_LEG; ++j) {
//             if (!contact_schedule.at(i).at(j) || ud_solution(3 * j + 2) < 0) {
//                 ud_solution(3 * j) = 0.0;
//                 ud_solution(3 * j + 1) = 0.0;
//                 ud_solution(3 * j + 2) = 0.0;
//             }
//         }
//         F_prev_ = ud_solution;
//         grf_ref.row(i) = ud_solution.transpose();
//         // std::stringstream ss;
//         // ss << "ud_solution: " << grf_ref.row(i);
//         // RCLCPP_INFO(node_->get_logger(), "i = %d, ud = %s", i, ss.str().c_str());
//    }
}

void ManifoldMPCOSQP::get_A_b(const Eigen::VectorXd &foot_positions_body_vec,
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

void ManifoldMPCOSQP::calConstraints(const Vec4<int> &contact) {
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

void ManifoldMPCOSQP::solveQP() {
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


void ManifoldMPCOSQP::get_FxFu(const Eigen::VectorXd &initial_state, const Eigen::MatrixXd &ref_traj, 
    Eigen::MatrixXd &foot_positions_world)
{
    // 计算Fx_和Fu_
    Fx_.setZero();
    Fu_.setZero();

    // unpack
    Vec3<double> xd = ref_traj.row(1).segment<3>(0); // desired position
    Vec3<double> vd = ref_traj.row(1).segment<3>(6); // desired velocity
    Vec3<double> rpyd = ref_traj.row(1).segment<3>(3); // desired roll/pitch/yaw
    // 转换为旋转矩阵
    RotMat<double> Rd = math::rpyToRotMat(rpyd);
    Vec3<double> omega_bodyd = ref_traj.row(1).segment<3>(9); // desired angular velocity in body frame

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
    // std::stringstream ss;
    // ss << "dx0_: " << dx0_.transpose();
    // RCLCPP_INFO(node_->get_logger(), "%s", ss.str().c_str());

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

void ManifoldMPCOSQP::get_QP_matrices()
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

    // update bounds
    lowerBound.segment<STATE_DIM>(0) = -dx0_;
    upperBound.segment<STATE_DIM>(0) = -dx0_;

    // evaluate the lower and the upper inequality vectors
    Eigen::VectorXd lowerInequality
        = Eigen::VectorXd::Zero(NUM_LEG * CONTRAINT_DIM * N_);
    Eigen::VectorXd upperInequality
        = Eigen::VectorXd::Zero(NUM_LEG * CONTRAINT_DIM * N_);

    for (int i = 0; i < N_; i++)
    {
        for (int j = 0; j < NUM_LEG; j++)
        {
            const int blk =  j * CONTRAINT_DIM + i * NUM_LEG * CONTRAINT_DIM;
            lowerInequality.segment<CONTRAINT_DIM>(blk) <<
                -OsqpEigen::INFTY,
                -mu_ * grf_ref(i, j * 3 + 2) - grf_ref(i, j * 3),
                -OsqpEigen::INFTY,
                -mu_ * grf_ref(i, j * 3 + 2) - grf_ref(i, j * 3 + 1),
                lowFz_(i, j) - grf_ref(i, j * 3 + 2);
            upperInequality.segment<CONTRAINT_DIM>(blk) <<
                mu_ * grf_ref(i, j * 3 + 2) - grf_ref(i, j * 3),
                OsqpEigen::INFTY,
                mu_ * grf_ref(i, j * 3 + 2) - grf_ref(i, j * 3 + 1),
                OsqpEigen::INFTY,
                upFz_(i, j) - grf_ref(i, j * 3 + 2);
        }
    }

    lowerBound.segment(STATE_DIM * (N_ + 1), NUM_LEG * CONTRAINT_DIM * N_) = lowerInequality;
    upperBound.segment(STATE_DIM * (N_ + 1), NUM_LEG * CONTRAINT_DIM * N_) = upperInequality;

    for (int i = 0; i < N_; i++)
        for (int j = 0; j < STATE_DIM; j++) {
            for (int k = 0; k < STATE_DIM; k++)
            {
                // float value = Fx_(j, k);
                // if (value != 0)
                // {
                //     linearMatrix.insert(STATE_DIM * (i + 1) + j, STATE_DIM * i + k) = value;
                // }
                linearMatrix.coeffRef(STATE_DIM*(i+1)+j, STATE_DIM*i+k) = Fx_(j,k);
            }
            for (int k = 0; k < CONTROL_DIM; ++k)
                linearMatrix.coeffRef(STATE_DIM * (i + 1) + j, CONTROL_DIM * i + k + STATE_DIM * (N_ + 1)) = Fu_(j, k);
        }
            

    // for (int i = 0; i < N_; i++)
    //     for (int j = 0; j < STATE_DIM; j++)
    //         for (int k = 0; k < CONTROL_DIM; k++)
    //         {
    //             float value = Fu_(j, k);
    //             if (value != 0)
    //             {
    //                 linearMatrix.insert(STATE_DIM * (i + 1) + j, CONTROL_DIM * i + k + STATE_DIM * (N_ + 1))
    //                     = value;
    //             }
    //         }

}
