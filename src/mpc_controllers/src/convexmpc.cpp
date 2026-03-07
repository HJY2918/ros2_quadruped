#include "mpc_controllers/convexmpc.hpp"

ConvexMPC::ConvexMPC(rclcpp::Node::SharedPtr node): MPCBase(node)
{
    quad_utils::loadROS2Param(node_, "convexmpc.alpha", alpha_);
    quad_utils::loadROS2Param(node_, "convexmpc.beta", beta_);

    // Load system parameters
    quad_utils::loadROS2Param(node_, "convexmpc.friction_ratio", friction_ratio_);

    /*
    对于每只接触足，约束条件为：
    [ 1   0   mu]       [0]
    [-1   0   mu] [fx]  [0]
    [ 0   1   mu]*[fy]>=[0]
    [ 0  -1   mu] [fz]  [0]
    [ 0   0   1 ]       [0]
    */
    friction_mat_ << 1, 0, friction_ratio_, -1, 0, friction_ratio_, 0, 1, friction_ratio_, 0, -1, friction_ratio_, 0, 0,
        1;  // 摩擦系数矩阵

    quad_utils::loadROS2Param(node_, "convexmpc.Q_weight", Q_weights_);
    quad_utils::loadROS2Param(node_, "convexmpc.R_weight", R_weights_);
    // Qi_ << 80.0, 80.0, 1.0, 0.0, 0.0, 270.0, 1.0, 1.0, 20.0, 20.0, 20.0, 20.0, 0.0;
    // Ri_ << 10.0, 10.0, 1.0, 10.0, 10.0, 1.0, 10.0, 10.0, 1.0, 10.0, 10.0, 1.0;
    // Qi_ << 0.25, 0.25, 10.0, 2.0, 2.0, 50.0, 0.1, 0.1, 0.3, 0.2, 0.2, 0.1, 0.0;
    // Ri_ << 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3;
    // Qi_ << 800.0, 800.0, 10.0, 5.0, 5.0, 500.0, 1.0, 1.0, 20.0, 20.0, 20.0, 20.0, 0.0;
    // Ri_ << 10.0, 10.0, 1.0, 10.0, 10.0, 1.0, 10.0, 10.0, 1.0, 10.0, 10.0, 1.0;
    // Qi_ << 300.0, 300.0, 80.0, 40.0, 40.0, 500.0, 1.0, 1.0, 20.0, 20.0, 20.0, 20.0, 0.0;
    // Ri_ << 10.0, 10.0, 1.0, 10.0, 10.0, 1.0, 10.0, 10.0, 1.0, 10.0, 10.0, 1.0;
    Qi_ = Eigen::Map<const Eigen::VectorXd>(Q_weights_.data(), Q_weights_.size());
    Ri_ = Eigen::Map<const Eigen::VectorXd>(R_weights_.data(), R_weights_.size());

    Qi_ = Qi_*alpha_;  // 权重矩阵
    Ri_ = Ri_*beta_;

    Q_.resize(13 * N_, 13 * N_); 
    Q_.setZero();  
    R_.resize(12 * N_, 12 * N_);
    R_.setZero();
    Q_.diagonal() = Qi_.replicate(N_,1); // A.replicate(p, q) 会将 A 复制 p 次行和 q 次列，生成一个新的大矩阵,赋值给Q的对角阵
    R_.diagonal() = Ri_.replicate(N_,1);

    // //输出Q_ ,R_
    // std::string row_str = "Q_: ";
    // for (int i = 0; i < Q_.rows(); ++i)
    // {
    //     row_str += std::to_string(Q_(i, i)) + " ";
    // }
    // RCLCPP_INFO(rclcpp::get_logger("mpc_controllers"), "%s", row_str.c_str());

    // row_str = "R_: ";
    // for (int i = 0; i < R_.rows(); ++i)
    // {
    //     row_str += std::to_string(R_(i, i)) + " ";
    // }
    // RCLCPP_INFO(rclcpp::get_logger("mpc_controllers"), "%s", row_str.c_str());
    // std::exit(0);

    F_prev_ << 0, 0, mass_*9.81/4, 0, 0, mass_*9.81/4, 0, 0, mass_*9.81/4, 0, 0, mass_*9.81/4;

    RCLCPP_INFO(node_->get_logger(), "Blance Controller initialized");
}


bool ConvexMPC::computeLegPlan(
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
    quad_utils::FunctionTimer timer("convexmpc_solver");
    // 求解MPC
    bool success;
    success = calF(initial_state, ref_traj, foot_positions_body, contact_schedule, first_element_duration, plan_index_diff); // 求解得到的接触力为F_
    if (!success)
    {
        return false;
    }
    // RCLCPP_INFO(rclcpp::get_logger("mpc_controllers"), "mass: %f", mass_);

    
    
    // // 输出接触状态和计算的力F_
    // std::string row_str = "Contact :";
    // for (int j = 0; j < contact_schedule[0].size(); ++j)
    // {
    //     row_str += (contact_schedule[0][j] ? "1 " : "0 ");
    // }
    // RCLCPP_INFO(rclcpp::get_logger("mpc_controllers"), "%s", row_str.c_str());

    // row_str = "F[" + std::to_string(0) + "]: ";
    // for (int i = 0; i < F_.size(); ++i)
    // {
    //     row_str += std::to_string(F_[i]) + " ";
    // }
    // RCLCPP_INFO(rclcpp::get_logger("mpc_controllers"), "%s", row_str.c_str());

    // 更新body_plan_(state_traj)和grf_plan_(control_traj)
    if (success)
    {
      success = computePlan(initial_state, ref_traj, contact_schedule,
                foot_positions_world, foot_velocities_world,
                state_traj, control_traj);
    }
    diagnostics_.compute_time = timer.reportSilent();
    return success;
}

bool ConvexMPC::computePlan(const Eigen::VectorXd &initial_state, const Eigen::MatrixXd &ref_traj,
    const std::vector<std::vector<bool>> &contact_schedule,
    Eigen::MatrixXd &foot_positions, Eigen::MatrixXd &foot_velocities, 
    Eigen::MatrixXd &state_traj, Eigen::MatrixXd &control_traj)
{
    // std::string row_str;
    // state_traj = Eigen::MatrixXd::Zero(N_, 12);
    control_traj = Eigen::MatrixXd::Zero(N_ - 1, 12);

    state_traj.row(0) = initial_state.segment(0, 12).transpose();
    // state_traj.row(0) = ref_traj.row(0);
    VecM<double, 13> x_next;
    x_next.segment<3>(0) = initial_state.segment<3>(3);
    x_next.segment<3>(3) = initial_state.segment<3>(0);
    x_next.segment<3>(6) = initial_state.segment<3>(9);
    x_next.segment<3>(9) = initial_state.segment<3>(6);
    x_next[12] = -9.81;
    for (int i = 0; i < N_ - 1; ++i) {
      x_next = Ad_ * x_next + Bd_ * F_;
      // 期望rpy = 0
      state_traj.block(i + 1, 0, 1, 3) = x_next.segment<3>(3).transpose(); // xyz
      state_traj.block(i + 1, 3, 1, 3) = x_next.segment<3>(0).transpose(); // rpy
      state_traj.block(i + 1, 6, 1, 3) = x_next.segment<3>(9).transpose(); // 线速度
      state_traj.block(i + 1, 9, 1, 3) = x_next.segment<3>(6).transpose(); // 角速度
      control_traj.block(i, 0, 1, 12) = F_.transpose(); // 为什么第一个力不正确？？
      for (int j = 0; j < 12; ++j) {
        F_[j] = x[12 * (i+1) + j]; 
      }
    //   // control_traj.block(i, 0, 1, 12) = F_.transpose();
    //   // 输出F_
    //   row_str = "F[" + std::to_string(i+1) + "]: ";
    //   for (int j = 0; j < 12; ++j) {
    //       row_str += std::to_string(F_[j]) + " ";
    //   }
    //   RCLCPP_INFO(rclcpp::get_logger("mpc_controllers"), "%s", row_str.c_str());
    }

    // // 逐行输出ref_traj
    // for (int i = 0; i < ref_traj.rows(); ++i)
    // {
    //     row_str = "refRow " + std::to_string(i) + ": ";
    //     for (int j = 0; j < ref_traj.cols(); ++j)
    //     {
    //         row_str += std::to_string(ref_traj(i, j)) + " ";
    //     }
    //     RCLCPP_INFO(rclcpp::get_logger("mpc_controllers"), "%s", row_str.c_str());
    // }
    // // 逐行输出 state_traj
    //     for (int i = 0; i < state_traj.rows(); ++i)
    //     {
    //         row_str = "mpcRow " + std::to_string(i) + ": ";
    //         for (int j = 0; j < state_traj.cols(); ++j)
    //         {
    //             row_str += std::to_string(state_traj(i, j)) + " ";
    //         }
    //         RCLCPP_INFO(rclcpp::get_logger("mpc_controllers"), "%s", row_str.c_str());
    //     }
    return true;
}

bool ConvexMPC::calF(const Eigen::VectorXd &initial_state, const Eigen::MatrixXd &ref_traj, 
                    const Eigen::MatrixXd &foot_positions_body, const std::vector<std::vector<bool>> &contact_schedule, 
                    const double &first_element_duration, int plan_index_diff)
{
    /*
    QP优化问题：
    U* = min 1/2 U^T*H*U + f^T*U
    st.
        CE_*U >= ce_
        CI_*U = ci_

        H = 2(Bqp_^T*Q*Bqp_ + R_))
        f = 2(Aqp_*x0-X_ref)^T*Q*Bqp_
    */

    // if (plan_index_diff > 0) // 新的规划才需要计算MPC， 更新F
    // {
        VecM<double,13> initial_state_vec;
        // initial_state_vec.segment<2>(0) = initial_state_vec.segment<2>(0) - initial_state_vec.segment<2>(5) * (dt_ -  first_element_duration);
        initial_state_vec.segment<3>(0) = initial_state.segment<3>(3); // rpy
        initial_state_vec.segment<3>(3) = initial_state.segment<3>(0); // xyz
        initial_state_vec.segment<3>(6) = initial_state.segment<3>(9); // ang vel
        initial_state_vec.segment<3>(9) = initial_state.segment<3>(6); // lin vel
        initial_state_vec[12] = -9.81;


        // Eigen::Vector3d hip_position_midstance;
        // for (int j=0;j<4;j++)
        // {
        //     quadKD_->worldToNominalHipFKWorldFrame(
        //             j, initial_state_vec.segment(3, 3),
        //             initial_state_vec.segment(0, 3), hip_position_midstance);
        //     RCLCPP_INFO(rclcpp::get_logger("mpc_controllers"), "Hip[%d]: %f,%f,%f", j, hip_position_midstance(0), hip_position_midstance(1), hip_position_midstance(2));
        // }
        // // [0.1934, 0.142, 0]
        // // 输出initial_state_vec.segment(0, 3) 和 initial_state_vec.segment(3, 3)
        // RCLCPP_INFO(rclcpp::get_logger("mpc_controllers"), "Initial state: rpy: %f, %f, %f, xyz: %f, %f, %f", 
        //     initial_state_vec(0), initial_state_vec(1), initial_state_vec(2), 
        //     initial_state_vec(3), initial_state_vec(4), initial_state_vec(5));
        

        // TODO  : 求解
        MatMN<double,3,4> feet_pos_2_body;
        RotMat<double> rot_matrix;
        RotMat<double> R_yaw;

        for (int i = 0; i < 4; ++i) {
            feet_pos_2_body.col(i) = foot_positions_body.block(0, 3*i, 1, 3).transpose();
        }
        Vec3<double> rpy = initial_state_vec.segment<3>(0);
        rot_matrix = math::rpyToRotMat(rpy);
        R_yaw = math::rpyToRotMat(Vec3<double>(0, 0, rpy(2)));
        calMatrixAcBc(feet_pos_2_body, R_yaw, rot_matrix);  // 计算矩阵Ac,Bc
        Continuous2Discrete();                    // 计算离散化矩阵
        calAqpBqp();
        DVec<double> X_ref;
        X_ref.resize(13 * N_);
        X_ref.setZero();
        for (int i = 0; i < N_; ++i) {
            X_ref.segment<3>(i*13) = ref_traj.block(i, 3, 1, 3).transpose(); // 期望的rpy
            X_ref.segment<3>(i*13 + 3) = ref_traj.block(i, 0, 1, 3).transpose(); // 期望的xyz
            X_ref.segment<3>(i*13 + 6) = ref_traj.block(i, 9, 1, 3).transpose(); // 期望角速度
            X_ref.segment<3>(i*13 + 9) = ref_traj.block(i, 6, 1, 3).transpose(); // 期望线速度
            X_ref[i*13 + 12] = -9.81;
        }

        calConstraints(contact_schedule); 

        H_qpoases.resize(12 * N_, 12 * N_);
        H_qpoases.setZero();
        fT_qpoases.resize(12 * N_);
        fT_qpoases.setZero();

        H_qpoases = 2*(Bqp_.transpose()*Q_*Bqp_ + R_);
        fT_qpoases = 2*(Aqp_*initial_state_vec - X_ref).transpose()*Q_*Bqp_;
        // std::stringstream Aqpss,Bqpss;
        // Aqpss << Aqp_;
        // Bqpss << Bqp_;
        // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Aqp: \n%s", Aqpss.str().c_str());
        // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Bqp: \n%s", Bqpss.str().c_str());
        // std::exit(0);

        // 输出H和f
        // std::string row_str;
        // for (int i = 0; i < H_qpoases.rows(); ++i) {
        //     row_str = "H_qpoases Row " + std::to_string(i) + ": ";
        //     for (int j = 0; j < H_qpoases.cols(); ++j) {
        //         row_str += std::to_string(H_qpoases(i, j)) + " ";
        //     }
        //     RCLCPP_INFO(rclcpp::get_logger("mpc_controllers"), "%s", row_str.c_str());
        // }

        // 输出 fT_qpoases 向量
        // row_str = "fT_qpoases: ";
        // for (int i = 0; i < fT_qpoases.size(); ++i) {
        //     row_str += std::to_string(fT_qpoases(i)) + " ";
        // }
        // RCLCPP_INFO(rclcpp::get_logger("mpc_controllers"), "%s", row_str.c_str());
       

        // // 输出 initial_state_vec, 逐行输出X_ref
        // std::string str;
        // for (int i = 0; i < initial_state_vec.size(); ++i)
        // {
        //     str += std::to_string(initial_state_vec(i)) + " ";
        // }
        // RCLCPP_INFO(rclcpp::get_logger("RFMPCCtrl"), "init: %s", str.c_str());

        // // 按窗口输出X_ref
        // for (int i = 0; i < N_; ++i)
        // {
        //     str = "X_ref " + std::to_string(i) + ": ";
        //     for (int j = 0; j < 13; ++j)
        //     {
        //         str += std::to_string(X_ref(i * 13 + j)) + " ";
        //     }
        //     RCLCPP_INFO(rclcpp::get_logger("RFMPCCtrl"), "%s", str.c_str());
        // }

        solveQP();  //  求解二次规划问题

        F_prev_ = F_; // 保存上一次的接触力

        return true;
    // } 
    // else
    // {
    //     return false;
    // }
    
}


void ConvexMPC::calMatrixAcBc(const MatMN<double, 3, 4>& feet_pos_2_body, const RotMat<double>& R_yaw, const RotMat<double> &rot_matrix)
{
  /*
       [03 03 Rz(yaw) 03   0]
       [03 03   03    I3   0]   // MIT代码这里还加了补偿
  Ac = [03 03   03    03   0]
       [03 03   03    03   [0;0;1]]
       [0. 0.   0.    0.   0]  // 重力部分
  */
  Ac_.setZero();
  Ac_.block(0, 6, 3, 3) = R_yaw;  // 为什么代码里是R_yaw.transpose()?
  Ac_.block(3, 9, 3, 3) = I3;
  Ac_(11, 12) = 1.0;

  /*
       全局坐标系下的转动惯量Ibg = Rz*Ib_*Rz^T, 逆矩阵为 Ibg_inv =  (Rz*Ib_*Rz^T)^{-1}
        [          03              03                      03              03             ]
        [          03              03                      03              03             ]
   Bc = [ Ibg_inv*(p1-pc)x     Ibg_inv*(p2-pc)x    Ibg_inv*(p3-pc)x    Ibg_inv*(p4-pc)x   ]
        [        I3/mass_          I3/mass_              I3/mass_          I3/mass_       ]
        [          0.              0.                      0.              0.             ] // 重力部分
   */
  Mat3<double> Ibg_inv = (R_yaw * Ib_ * R_yaw.transpose()).inverse();
  Bc_.setZero();
  for (int16_t i = 0; i < 4; ++i)
  {
    Bc_.block(6, 3 * i, 3, 3) = Ibg_inv * math::skew(Vec3<double>(feet_pos_2_body.col(i)));
    Bc_.block(9, 3 * i, 3, 3) = (1 / mass_) * I3;
  }
}

void ConvexMPC::Continuous2Discrete()
{
  // 设置离散系统的 A 和 B 矩阵
  Ad_ =  Eigen::Matrix<double, 13, 13>::Identity() + dt_ * Ac_;
  Bd_ = dt_ * Bc_;
  // 输出Ad_,Bd_;
  // std::stringstream Ads,Bds;
  // Ads << Ad_;
  // Bds << Bd_;
  // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Ad: \n%s", Ads.str().c_str());
  // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Bd: \n%s", Bds.str().c_str());
}

void ConvexMPC::calAqpBqp()
{
  if (N_ > 19)
  {
    throw std::runtime_error("horizon is too long!");
  }

  Eigen::Matrix<double,13, 13> powerMats[20];
  powerMats[0].setIdentity();
  for (int i = 1; i < N_ + 1; i++)
  {
    powerMats[i] = Ad_ * powerMats[i - 1];
  }

  Aqp_.resize(13 * N_, 13); // 动态调整行数
  Aqp_.setZero();                 // 初始化为零，确保未赋值部分不受影响
  Bqp_.resize(13 * N_, 12 * N_);
  Bqp_.setZero();

  for (int16_t r = 0; r < N_; r++)
  {
    Aqp_.block(13 * r, 0, 13, 13) = powerMats[r + 1];  // Ad_.pow(r+1);
    for (int16_t c = 0; c < N_; c++)
    {
      if (r >= c)
      {
        int16_t a_num = r - c;
        Bqp_.block(13 * r, 12 * c, 13, 12) = powerMats[a_num] /*Ad_.pow(a_num)*/ * Bd_;
      }
    }
  }
}


void ConvexMPC::calConstraints(const std::vector<std::vector<bool>> &contact_schedule)
{
  int contactLegNum = 0;
  for (int i(0); i < 4; ++i)
  {
    if (contact_schedule[0][i] == 1)
    {
      contactLegNum += 1;
    }
  }
//   RCLCPP_INFO(rclcpp::get_logger("mpc_controllers"), "contactLegNum: %d", contactLegNum);

  // 触地足摩擦约束， 每个触地足有5个约束， 12为接触力的维度
  Eigen::MatrixXd CE, CI; // QP约束矩阵
  Eigen::VectorXd ce0, ci0; // QP约束向量
  CI.resize(5 * contactLegNum, 12);
  ci0.resize(5 * contactLegNum);
  // 非接触足支撑约束 [fx fy fz] = 0， 每个非接触足有3个约束
  CE.resize(3 * (4 - contactLegNum), 12);
  ce0.resize(3 * (4 - contactLegNum));

  CI.setZero();
  ci0.setZero();  // 右边的0向量
  CE.setZero();
  ce0.setZero();  // 右边的0向量

  int ceID = 0;
  int ciID = 0;
  for (int i(0); i < 4; ++i)
  {
    if (contact_schedule[0][i] == 1)
    {  // 接触足,不等式约束
      CI.block(5 * ciID, 3 * i, 5, 3) = friction_mat_;
      ++ciID;
    }
    else
    {  // 非接触足，等式约束
      CE.block(3 * ceID, 3 * i, 3, 3) = I3;
      ++ceID;
    }
  }

  CI_.resize(5 * contactLegNum* N_, 12 * N_);  // 维数应该为 p x n
  CI_.setZero();
  ci0_.resize(5 * contactLegNum * N_);
  ci0_.setZero();
  CE_.resize(3 * (4 - contactLegNum)* N_, 12 * N_); // 维数应该为 m x n
  CE_.setZero();
  ce0_.resize(3 * (4 - contactLegNum) * N_);
  ce0_.setZero();

  for (int i = 0; i < N_; ++i)
  {
    CI_.block(5 * contactLegNum * i, 12 * i, 5 * contactLegNum, 12) = CI;
    ci0_.block(5 * contactLegNum * i, 0, 5 * contactLegNum, 1) = ci0;
    CE_.block(3 * (4 - contactLegNum) * i, 12 * i, 3 * (4 - contactLegNum), 12) = CE;
    ce0_.block(3 * (4 - contactLegNum) * i, 0, 3 * (4 - contactLegNum), 1) = ce0;
  }
}

void ConvexMPC::solveQP()
{
  const long n = F_.size()*N_;    // 决策变量维度
  const long m = ce0_.size();  // 等式约束维度
  const long p = ci0_.size();  // 不等式约束维度

  /*
      solve_quadprog的求解二次规划问题：
      min 1/2 * x^T * G * x + g0^T * x
      s.t. CE^T * x  = ce0
           CI^T * x  >= ci0
  */

  quadprogpp::Matrix<double> G, CE, CI;
  quadprogpp::Vector<double> g0, ce0, ci0;

  G.resize(n, n);
  CE.resize(n, m); // 等式约束的尺寸应为 n x m
  CI.resize(n, p); // 不等式约束的尺寸应为 n x p
  g0.resize(n);
  ce0.resize(m);
  ci0.resize(p);
  x.resize(n);  // qp求解得到的决策变量

  for (int i = 0; i < n; ++i)
  {
    for (int j = 0; j < n; ++j)
    {
      G[i][j] = H_qpoases(i, j);
    }
  }
  // Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> es(H_qpoases);
  // std::cout << "Eigenvalues of H_qpoases:\n" << es.eigenvalues() << std::endl;
  
  for (int i = 0; i < n; ++i)
  {
    for (int j = 0; j < m; ++j)
    {
      CE[i][j] = CE_.transpose()(i, j);
    }
  }

  for (int i = 0; i < n; ++i)
  {
    for (int j = 0; j < p; ++j)
    {
      CI[i][j] = CI_.transpose()(i, j);
    }
  }

  for (int i = 0; i < n; ++i)
  {
    g0[i] = fT_qpoases[i];
  }

  for (int i = 0; i < m; ++i)
  {
    ce0[i] = ce0_[i];
  }

  for (int i = 0; i < p; ++i)
  {
    ci0[i] = ci0_[i];
  }

  solve_quadprog(G, g0, CE, ce0, CI, ci0, x);

  // 取第一个解向量
  for (int i = 0; i < F_.size(); ++i)
  {
    F_[i] = x[i];
  }
}