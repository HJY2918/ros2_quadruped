#include "mpc_controllers/cmpc.hpp"

CMPC::CMPC(rclcpp::Node::SharedPtr node): MPCBase(node)
{
    quad_utils::loadROS2Param(node_, "convexmpc.alpha", alpha_);
    quad_utils::loadROS2Param(node_, "convexmpc.beta", beta_);

    // Load system parameters
    quad_utils::loadROS2Param(node_, "convexmpc.friction_ratio", mu_);
    quad_utils::loadROS2Param(node_, "convexmpc.Q_weight", Q_weights_);
    quad_utils::loadROS2Param(node_, "convexmpc.R_weight", R_weights_);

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

    X_solve.resize(12*N_);
    // 
    // [1 0 mu]
    // [1 0 -mu]   [fx]
    // [0 1 mu]  * [fy] 
    // [0 1 -mu]   [fz]
    // [0 0 1]
    linear_constraints.resize(20 * N_, 12 * N_);
    for (int i = 0; i < 4 * N_; ++i) {
        linear_constraints.insert(0 + 5 * i, 0 + 3 * i) = 1;
        linear_constraints.insert(1 + 5 * i, 0 + 3 * i) = 1;
        linear_constraints.insert(2 + 5 * i, 1 + 3 * i) = 1;
        linear_constraints.insert(3 + 5 * i, 1 + 3 * i) = 1;
        linear_constraints.insert(4 + 5 * i, 2 + 3 * i) = 1;

        linear_constraints.insert(0 + 5 * i, 2 + 3 * i) = mu_;
        linear_constraints.insert(1 + 5 * i, 2 + 3 * i) = -mu_;
        linear_constraints.insert(2 + 5 * i, 2 + 3 * i) = mu_;
        linear_constraints.insert(3 + 5 * i, 2 + 3 * i) = -mu_;
    } 

    fz_min = 0.0;
    fz_max = 180.0;

    lb_.resize(20*N_);
    lb_.setZero();  
    ub_.resize(20*N_);
    ub_.setZero();

    F_prev_ << 0, 0, mass_*9.81/4, 0, 0, mass_*9.81/4, 0, 0, mass_*9.81/4, 0, 0, mass_*9.81/4;

    RCLCPP_INFO(node_->get_logger(), "Blance Controller initialized");
}


bool CMPC::computeLegPlan(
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
    // 输出接触状态和计算的力F_
    std::string row_str = "Contact :";
    for (int j = 0; j < contact_schedule[0].size(); ++j)
    {
        row_str += (contact_schedule[0][j] ? "1 " : "0 ");
    }
    RCLCPP_INFO(rclcpp::get_logger("mpc_controllers"), "%s", row_str.c_str());

    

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

bool CMPC::computePlan(const Eigen::VectorXd &initial_state, const Eigen::MatrixXd &ref_traj,
    const std::vector<std::vector<bool>> &contact_schedule,
    Eigen::MatrixXd &foot_positions, Eigen::MatrixXd &foot_velocities, 
    Eigen::MatrixXd &state_traj, Eigen::MatrixXd &control_traj)
{
    std::string row_str;
    // state_traj = Eigen::MatrixXd::Zero(N_, 12);
    control_traj = Eigen::MatrixXd::Zero(N_ - 1, 12);

    F_ = X_solve.segment<12>(0);
    row_str = "F[" + std::to_string(0) + "]: ";
    for (int i = 0; i < F_.size(); ++i)
    {
        row_str += std::to_string(F_[i]) + " ";
    }
    RCLCPP_INFO(rclcpp::get_logger("mpc_controllers"), "%s", row_str.c_str());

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
      F_ = X_solve.segment<12>(12 * (i + 1));
      // control_traj.block(i, 0, 1, 12) = F_.transpose();
      // 输出F_
      row_str = "F[" + std::to_string(i+1) + "]: ";
      for (int j = 0; j < 12; ++j) {
          row_str += std::to_string(F_[j]) + " ";
      }
      RCLCPP_INFO(rclcpp::get_logger("mpc_controllers"), "%s", row_str.c_str());
    }

    // 逐行输出ref_traj
    for (int i = 0; i < ref_traj.rows(); ++i)
    {
        row_str = "refRow " + std::to_string(i) + ": ";
        for (int j = 0; j < ref_traj.cols(); ++j)
        {
            row_str += std::to_string(ref_traj(i, j)) + " ";
        }
        RCLCPP_INFO(rclcpp::get_logger("mpc_controllers"), "%s", row_str.c_str());
    }
    // 逐行输出 state_traj
        for (int i = 0; i < state_traj.rows(); ++i)
        {
            row_str = "mpcRow " + std::to_string(i) + ": ";
            for (int j = 0; j < state_traj.cols(); ++j)
            {
                row_str += std::to_string(state_traj(i, j)) + " ";
            }
            RCLCPP_INFO(rclcpp::get_logger("mpc_controllers"), "%s", row_str.c_str());
        }
    return true;
}

bool CMPC::calF(const Eigen::VectorXd &initial_state, const Eigen::MatrixXd &ref_traj, 
                    const Eigen::MatrixXd &foot_positions_body, const std::vector<std::vector<bool>> &contact_schedule, 
                    const double &first_element_duration, int plan_index_diff)
{

    if (plan_index_diff > 0) // 新的规划才需要计算MPC， 更新F
    {
        VecM<double,13> initial_state_vec;
        // initial_state_vec.segment<2>(0) = initial_state_vec.segment<2>(0) - initial_state_vec.segment<2>(5) * (dt_ -  first_element_duration);
        initial_state_vec.segment<3>(0) = initial_state.segment<3>(3); // rpy
        initial_state_vec.segment<3>(3) = initial_state.segment<3>(0); // xyz
        initial_state_vec.segment<3>(6) = initial_state.segment<3>(9); // ang vel
        initial_state_vec.segment<3>(9) = initial_state.segment<3>(6); // lin vel
        initial_state_vec[12] = -9.81;
        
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
        calAqpBqp(contact_schedule);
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

        // calConstraints(contact_schedule); 
        H_qpoases.resize(12 * N_, 12 * N_);
        H_qpoases.setZero();
        g_qpoases.resize(12 * N_);
        g_qpoases.setZero();

        H_qpoases = 2*(Bqp_.transpose()*Q_*Bqp_ + R_);
        g_qpoases = 2*Bqp_.transpose() * Q_ * (Aqp_*initial_state_vec - X_ref);


        // 输出 initial_state_vec, 逐行输出X_ref
        std::string str;
        for (int i = 0; i < initial_state_vec.size(); ++i)
        {
            str += std::to_string(initial_state_vec(i)) + " ";
        }
        RCLCPP_INFO(rclcpp::get_logger("RFMPCCtrl"), "init: %s", str.c_str());

        // 按窗口输出X_ref
        for (int i = 0; i < N_; ++i)
        {
            str = "X_ref " + std::to_string(i) + ": ";
            for (int j = 0; j < 13; ++j)
            {
                str += std::to_string(X_ref(i * 13 + j)) + " ";
            }
            RCLCPP_INFO(rclcpp::get_logger("RFMPCCtrl"), "%s", str.c_str());
        }

        solveQP();  //  求解二次规划问题

        F_prev_ = F_; // 保存上一次的接触力

        return true;
    } 
    else
    {
        return false;
    }
    
}


void CMPC::calMatrixAcBc(const MatMN<double, 3, 4>& feet_pos_2_body, const RotMat<double>& R_yaw, const RotMat<double> &rot_matrix)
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

void CMPC::Continuous2Discrete()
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

void CMPC::calAqpBqp(const std::vector<std::vector<bool>> &contact_schedule)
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

    Eigen::VectorXd lb_one_horizon(20);
    Eigen::VectorXd ub_one_horizon(20);
    for (int i = 0; i < 4; ++i) {
        const double c = contact_schedule[0][i] ? 1.0 : 0.0;

        lb_one_horizon.segment<5>(5*i) <<
            0.0,
            -qpOASES::INFTY,
            0.0,
            -qpOASES::INFTY,
            fz_min * c;

        ub_one_horizon.segment<5>(5*i) <<
            qpOASES::INFTY,
            0.0,
            qpOASES::INFTY,
            0.0,
            fz_max * c;
    }
    for (int i = 0; i < N_; ++i) {
        lb_.segment<20>(i * 20) = lb_one_horizon;
        ub_.segment<20>(i * 20) = ub_one_horizon;
    }

}


void CMPC::solveQP()
{
  using namespace qpOASES;

  const int nV = 12 * N_;
  const int nC = 20 * N_;

  // 1) 准备容器（列主序）
  std::vector<real_t> Hc(nV * nV);
  std::vector<real_t> gc(nV);
  std::vector<real_t> Ac(nC * nV);
  std::vector<real_t> lb(nV), ub(nV);       // 变量上下界
  std::vector<real_t> lbA(nC), ubA(nC);     // 线性约束上下界

  // 2) 填 H（列主序）
  for (int j = 0; j < nV; ++j)
    for (int i = 0; i < nV; ++i)
      Hc[j * nV + i] = static_cast<real_t>(H_qpoases(i, j));
  // 可选的小正则，提升稳定性
//   for (int i = 0; i < nV; ++i) Hc[i * nV + i] += (real_t)1e-9;

  // 3) g
  for (int i = 0; i < nV; ++i) gc[i] = static_cast<real_t>(g_qpoases(i));

  // 4) A（线性约束矩阵，列主序）——从稀疏矩阵 linear_constraints 打包
// 维度检查（可选）
if (linear_constraints.rows() != nC || linear_constraints.cols() != nV) {
  RCLCPP_ERROR(rclcpp::get_logger("CMPC"),
               "linear_constraints size mismatch: got %dx%d, need %dx%d",
               (int)linear_constraints.rows(), (int)linear_constraints.cols(), nC, nV);
  return;
}

// 确保压缩状态，遍历非零更快更稳
Eigen::SparseMatrix<double> A_sp = linear_constraints;
if (!A_sp.isCompressed()) A_sp.makeCompressed();

// 先全部清 0，再按非零填入（列主序：列块连续，索引是 j*nC + i）
Ac.assign(static_cast<size_t>(nC) * static_cast<size_t>(nV), (qpOASES::real_t)0);

for (int outer = 0; outer < A_sp.outerSize(); ++outer) {
  for (Eigen::SparseMatrix<double>::InnerIterator it(A_sp, outer); it; ++it) {
    const int i = it.row();   // 行
    const int j = it.col();   // 列
    Ac[static_cast<size_t>(j) * static_cast<size_t>(nC) + static_cast<size_t>(i)]
      = static_cast<qpOASES::real_t>(it.value());
  }
}

// // 把列主序的一维 Ac 映射成 nC×nV 的矩阵（ColMajor）
// Eigen::Map<
//     const Eigen::Matrix<qpOASES::real_t, Eigen::Dynamic, Eigen::Dynamic, Eigen::ColMajor>
// > Acol(Ac.data(), nC, nV);

// // 用字符串缓冲打印（适合 RCLCPP）
// std::ostringstream oss;
// oss.setf(std::ios::fixed);
// oss << std::setprecision(6);

// for (int i = 0; i < nC; ++i) {
//   for (int j = 0; j < nV; ++j) {
//     oss << std::setw(10) << static_cast<double>(Acol(i, j)) << ' ';
//   }
//   oss << '\n';
// }

// // 任选其一：ROS2 日志或 std::cout
// RCLCPP_INFO(rclcpp::get_logger("CMPC"), "\n%s", oss.str().c_str());

  // 5) 变量上下界（若没有就给 ±INFTY）
  for (int i = 0; i < nV; ++i) {
    lb[i] = -INFTY;
    ub[i] =  INFTY;
  }

  // 6) 线性约束上下界
  for (int i = 0; i < nC; ++i) {
    lbA[i] = static_cast<real_t>(lb_(i));  // 你之前的 20*N_ 维下界
    ubA[i] = static_cast<real_t>(ub_(i));  // 你之前的 20*N_ 维上界
  }

  // 7) 建求解器并求解
  QProblem qp(nV, nC);
  Options opt; opt.setToMPC(); opt.printLevel = PL_NONE;
  qp.setOptions(opt);

  int nWSR = 500;  // 预算可按规模调
  returnValue rv = qp.init(Hc.data(), gc.data(),
                           Ac.data(),
                           lb.data(), ub.data(),
                           lbA.data(), ubA.data(),
                           nWSR);
  if (rv != SUCCESSFUL_RETURN) {
    RCLCPP_ERROR(rclcpp::get_logger("CMPC"),
                 "qpOASES init failed, code=%d, nWSR=%d", int(rv), nWSR);
    return;
  }

  // 8) 取解
  std::vector<real_t> xOpt(static_cast<size_t>(nV));
  qp.getPrimalSolution(xOpt.data());

  // 9) 映射成 12 x N_（列优先）
  Eigen::Map<Eigen::Matrix<real_t, 12, Eigen::Dynamic>> X(xOpt.data(), 12, N_);

  // 建议转成 double 打印更一致
// Eigen::Matrix<double, 12, Eigen::Dynamic> Xd = X.template cast<double>();
//   // Xd 同上
// for (int k = 0; k < N_; ++k) {
//   std::ostringstream os;
//   os.setf(std::ios::fixed);
//   os << std::setprecision(6) << "U[" << k << "]: ";
//   for (int leg = 0; leg < 4; ++leg) {
//     int base = 3 * leg;
//     os << "[L" << leg
//        << " fx=" << Xd(base + 0, k)
//        << " fy=" << Xd(base + 1, k)
//        << " fz=" << Xd(base + 2, k) << "] ";
//   }
//   RCLCPP_INFO(rclcpp::get_logger("CMPC"), "%s", os.str().c_str());
// }

// 取解 → Eigen
Eigen::Map<const Eigen::Matrix<qpOASES::real_t, Eigen::Dynamic, 1>> x_real(xOpt.data(), nV);
Eigen::VectorXd x = x_real.cast<double>();

// 用你构造稀疏约束的同一矩阵检查 Ax
Eigen::VectorXd Ax = (linear_constraints * x).eval();

// 选一个 (t,leg) 检查，比如 t=0, leg=2（你那次负 fz）
int t = 0, leg = 2;
int r0 = 20*t + 5*leg;         // 该腿 5 行的起始行号
int c0 = 12*t + 3*leg;         // 该腿 (fx,fy,fz) 在变量中的起始列号

double fx = x(c0+0), fy = x(c0+1), fz = x(c0+2);
RCLCPP_INFO(rclcpp::get_logger("CMPC"),
  "CHECK t=%d leg=%d | fx=%.3f fy=%.3f fz=%.3f | "
  "Ax=[%.3f %.3f %.3f %.3f %.3f] | "
  "lbA=[%.3f %.3f %.3f %.3f %.3f] | "
  "ubA=[%.3f %.3f %.3f %.3f %.3f]",
  t, leg, fx, fy, fz,
  Ax(r0+0), Ax(r0+1), Ax(r0+2), Ax(r0+3), Ax(r0+4),
  lb_(r0+0), lb_(r0+1), lb_(r0+2), lb_(r0+3), lb_(r0+4),
  ub_(r0+0), ub_(r0+1), ub_(r0+2), ub_(r0+3), ub_(r0+4));


  // 拷贝并转换成 double（产生 12×N_ 的 double 矩阵）
  X_solve =
    Eigen::Map<const Eigen::Matrix<qpOASES::real_t, Eigen::Dynamic, 1>>(
        xOpt.data(), 12 * N_).cast<double>();

}
