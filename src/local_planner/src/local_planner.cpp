#include "local_planner/local_planner.hpp"


LocalPlanner::LocalPlanner(rclcpp::Node::SharedPtr nh)
: local_body_planner_nonlinear_(), local_footstep_planner_()
{
    node = nh;
    quad_utils::loadROS2Param(node, "update_rate", update_rate_);  // 默认值 333.0 Hz
    quad_utils::loadROS2Param(node, "timestep", dt_);               // 默认值 0.03 s
    quad_utils::loadROS2Param(node, "horizon_length", N_);            // 默认值 26
    quad_utils::loadROS2Param(node, "desired_height", z_des_);      // 默认值 0.27 m
    quad_utils::loadROS2Param(node, "toe_radius", toe_radius_);     // 默认值 0.02 m
    quad_utils::loadROS2Param(node, "cmd_vel_scale", cmd_vel_scale_); // 默认值 1.0
    quad_utils::loadROS2Param(node, "last_cmd_vel_msg_time_max", last_cmd_vel_msg_time_max_); // 默认值 2.0
    quad_utils::loadROS2Param(node, "cmd_vel_filter_const", cmd_vel_filter_const_);  // 默认值 0.10
    quad_utils::loadROS2Param(node, "stand_vel_threshold", stand_vel_threshold_);   // 默认值 0.1
    quad_utils::loadROS2Param(node, "stand_cmd_vel_threshold", stand_cmd_vel_threshold_); // 默认值 0.1
    quad_utils::loadROS2Param(node, "stand_pos_error_threshold", stand_pos_error_threshold_); // 默认值 0.05
    quad_utils::loadROS2Param(node, "use_twist_input", use_twist_input_); // 默认值 true
    quad_utils::loadROS2Param(node, "impact_experiment", impact_experiment_); // 默认值 true
    quad_utils::loadROS2Param(node, "controller_choose", controller_choose_); 

    // 设置订阅者和发布者
    // 订阅：地形消息
    // terrain_map_sub_ = node->create_subscription<grid_map_msgs::msg::GridMap>(
    //     "/terrain_map", 10, std::bind(&LocalPlanner::terrainMapCallback, this, std::placeholders::_1));
 
    // 订阅topic: /global_plan
    // body_plan_sub_ = node->create_subscription<quad_msgs::msg::RobotPlan>(
    //     "/global_plan", 10,
    //     std::bind(&LocalPlanner::robotPlanCallback, this, std::placeholders::_1));

    // 订阅机器人状态
    robot_state_sub_ = node->create_subscription<quad_msgs::msg::RobotState>(
        "/leg_controller/robot_state_topic", 10,
        std::bind(&LocalPlanner::robotStateCallback, this, std::placeholders::_1));

    // 遥控器输入
    control_input_sub_ = node->create_subscription<quad_msgs::msg::Inputs>(
      "/control_input", 10, std::bind(&LocalPlanner::cmdVelCallback, this, std::placeholders::_1));

    local_plan_pub_ = node->create_publisher<quad_msgs::msg::RobotPlan>(
        "/local_planner/robot_plan", 10);

    foot_plan_continuous_pub_ = node->create_publisher<quad_msgs::msg::MultiFootPlanContinuous>(
        "/local_planner/foot_plan_continuous", 10);

    foot_plan_discrete_pub_ = node->create_publisher<quad_msgs::msg::MultiFootPlanDiscrete>(
        "/local_planner/foot_plan_discrete", 10);

    reference_pub_ = node->create_publisher<quad_msgs::msg::RobotState>(
        "/local_planner/reference_state", 10);

    // Convert kinematics
    quadKD_ = std::make_shared<quad_utils::QUADKD>();

    RCLCPP_INFO(node->get_logger(), "Subscribers and publishers initialized successfully.");


    current_foot_positions_body_ = Eigen::VectorXd::Zero(num_feet_ * 3);
    current_foot_positions_world_ = Eigen::VectorXd::Zero(num_feet_ * 3);
    current_foot_velocities_world_ = Eigen::VectorXd::Zero(num_feet_ * 3);
    // Initialize body and foot position arrays 
    // (grf_plan horizon is one index shorter since control after last state is not in the horizon)
    ref_body_plan_ = Eigen::MatrixXd::Zero(N_, Nx_);
    ref_primitive_plan_ = Eigen::VectorXi::Zero(N_);
    ref_ground_height_ = Eigen::VectorXd::Zero(N_);

    foot_positions_world_ = Eigen::MatrixXd::Zero(N_, num_feet_ * 3);
    foot_velocities_world_ = Eigen::MatrixXd::Zero(N_, num_feet_ * 3);
    foot_accelerations_world_ = Eigen::MatrixXd::Zero(N_, num_feet_ * 3);
    foot_positions_body_ = Eigen::MatrixXd::Zero(N_, num_feet_ * 3);

    grf_plan_ = Eigen::MatrixXd::Zero(N_ - 1, 12);
    for (int i = 0; i < num_feet_; i++) {
        grf_plan_.col(3 * i + 2).fill(15.097 * 9.81 / num_feet_); // 默认值 15.097 * 9.81 / num_feet_，15.097为Go2理想总重量
    }

    // Initialize body and footstep planners
    initLocalBodyPlanner();     // 初始化NMPC
    initLocalFootstepPlanner(); // 初始化步态规划器

    // Initialize twist input variables
    cmd_vel_.resize(6);
    cmd_vel_.setZero();
    initial_timestamp_ = clock.now(); // 初始化时间戳
    first_plan_ = true;

    // Initialize stand pose
    stand_pose_.fill(std::numeric_limits<double>::max());
    control_mode_ = LocalPlannerMode::STAND;

    // Initialize the time duration to the next plan index
    first_element_duration_ = dt_;

    // Initialize the plan index diff
    plan_index_diff_ = 0;

    // Initialize the plan index
    current_plan_index_ = 0;

    // last_cmd_vel_msg_time_ = clock.now();
    last_cmd_vel_msg_time_ = rclcpp::Time(0, 0, clock.get_clock_type());

    RCLCPP_INFO(node->get_logger(), "Local planner initialized successfully.");

}


void LocalPlanner::spin() {
    rclcpp::Rate r(update_rate_); 

    while (rclcpp::ok()) {  // Check if ROS 2 is running
        rclcpp::spin_some(node);  

        // Wait until all required data has been received
        if ((body_plan_msg_ == NULL && !use_twist_input_) || 
            robot_state_msg_ == nullptr) {
            continue;
        }

        // Get the reference plan and robot state into the desired data structures
        // 获取body的参考轨迹和机器人状态
        getReference();

        // Compute the local plan and publish if it solved successfully,
        // otherwise just sleep
        if (computeLocalPlan()) {
            publishLocalPlan();
        }

        r.sleep();  // Sleep for the rate defined
    }
}

// TODO: 撰写NMPC控制器部分
void LocalPlanner::initLocalBodyPlanner() {
    // Create nmpc wrapper class
    
    switch (controller_choose_)  // 根据配置文件选择控制器
    {
    // case 1:
    //     local_body_planner_nonlinear_ = std::make_shared<BalanceController>(node);
    //     break;
    // case 2:
    //     local_body_planner_nonlinear_ = std::make_shared<ConvexMPC>(node);
    //     break;
    // case 3:
    //     local_body_planner_nonlinear_ = std::make_shared<CMPC>(node);
    //     break; 
    // case 4:
    //     local_body_planner_nonlinear_ = std::make_shared<RFMPCCtrl>(node);
    //     break;
    case 0:
        local_body_planner_nmpc_ = std::make_shared<NMPCController>(node);
        break;
    case 1:
        local_body_planner_nonlinear_ = std::make_shared<ManifoldMPC>(node);
        break;
    case 2:
        local_body_planner_nonlinear_ = std::make_shared<ManifoldMPCOSQP>(node);
        break;
    case 3:
        local_body_planner_nonlinear_ = std::make_shared<BalanceController>(node);
        break;
    case 4:
        local_body_planner_nonlinear_ = std::make_shared<BalanceControllerQP>(node);
        break;
    case 5:
        local_body_planner_nonlinear_ = std::make_shared<RFMPCCtrl>(node);
        break;
    case 6:
        local_body_planner_nonlinear_ = std::make_shared<ConvexMPC>(node);
        break;
    default:
        RCLCPP_INFO(node->get_logger(), "Invalid controller choice, defaulting to ConvexMPC");
        local_body_planner_nonlinear_ = std::make_shared<ManifoldMPC>(node);
        break;
    }
}

void LocalPlanner::initLocalFootstepPlanner() {
     // Load parameters from server
    double grf_weight, ground_clearance, hip_clearance,
        standing_error_threshold, period_d, foothold_search_radius,
        foothold_obj_threshold;
    std::string obj_fun_layer;
    int period;
    std::vector<double> duty_cycles, phase_offsets;

    quad_utils::loadROS2Param(node, "local_footstep_planner.grf_weight", grf_weight);
    quad_utils::loadROS2Param(node, "local_footstep_planner.ground_clearance", ground_clearance);
    quad_utils::loadROS2Param(node, "local_footstep_planner.hip_clearance", hip_clearance);
    quad_utils::loadROS2Param(node, "local_footstep_planner.standing_error_threshold", standing_error_threshold);
    quad_utils::loadROS2Param(node, "local_footstep_planner.foothold_search_radius", foothold_search_radius);
    quad_utils::loadROS2Param(node, "local_footstep_planner.foothold_obj_threshold", foothold_obj_threshold);
    quad_utils::loadROS2Param(node, "local_footstep_planner.obj_fun_layer", obj_fun_layer);
    quad_utils::loadROS2Param(node, "local_footstep_planner.period", period_d); // 0.54
    quad_utils::loadROS2Param(node, "local_footstep_planner.duty_cycles", duty_cycles);
    quad_utils::loadROS2Param(node, "local_footstep_planner.phase_offsets", phase_offsets);
    
    period = period_d / dt_; //0.54/0.03=18

    // Confirm grf weight is valid
    if (grf_weight > 1 || grf_weight < 0) {
        grf_weight = std::min(std::max(grf_weight, 0.0), 1.0);
        RCLCPP_WARN(node->get_logger(), "Invalid grf weight, clamping to %4.2f", grf_weight);
    }

    // Create footstep class, make sure we use the same dt as the local planner
    local_footstep_planner_ = std::make_shared<LocalFootstepPlanner>();
    local_footstep_planner_->setTemporalParams(dt_, period, N_, duty_cycles, phase_offsets); // 设置机器人步态规划中的时间相关参数
    local_footstep_planner_->setSpatialParams(                                               
        ground_clearance, hip_clearance, standing_error_threshold, grf_weight,
        quadKD_, foothold_search_radius, foothold_obj_threshold, obj_fun_layer,
        toe_radius_); // 设置空间中搜索落脚点的相关参数

    past_footholds_msg_.feet.resize(num_feet_);

}

void LocalPlanner::robotPlanCallback(
    const quad_msgs::msg::RobotPlan::SharedPtr msg) {
    body_plan_msg_ = msg;
}

void LocalPlanner::robotStateCallback(std::shared_ptr<const quad_msgs::msg::RobotState> msg) 
{
    // Make sure the data is actually populated
    if (msg->feet.feet.empty() || msg->joints.position.empty()) return;

    robot_state_msg_ = msg; // 获取估计器消息
}

void LocalPlanner::cmdVelCallback(
    const quad_msgs::msg::Inputs::SharedPtr msg) {
    // Update the command velocity
    // x方向线性速度
    cmd_vel_[0] = (1 - cmd_vel_filter_const_) * cmd_vel_[0] + 
                  cmd_vel_filter_const_ * cmd_vel_scale_ * msg->ly;
    // y方向线性速度
    cmd_vel_[1] = (1 - cmd_vel_filter_const_) * cmd_vel_[1] +
                  cmd_vel_filter_const_ * cmd_vel_scale_ * (-msg->lx);
    // z方向线性速度
    cmd_vel_[2] = 0.0; // 不处理z方向速度

    // roll角速度, 滚动
    cmd_vel_[3] = 0.0; // 不处理roll角速度
    // pitch角速度，俯仰
    // cmd_vel_[4] = (1 - cmd_vel_filter_const_) * cmd_vel_[4] +
    //               cmd_vel_filter_const_ * cmd_vel_scale_ * msg->ry;
    cmd_vel_[4] = 0.0;
    // yaw角速度，偏航
    cmd_vel_[5] = (1 - cmd_vel_filter_const_) * cmd_vel_[5] -
                  cmd_vel_filter_const_ * cmd_vel_scale_ * msg->rx;

    // Update the last command velocity message time
    last_cmd_vel_msg_time_ = clock.now();
    // RCLCPP_INFO(node->get_logger(), "cmd_vel: [%f, %f, %f, %f, %f, %f]",
    //             cmd_vel_[0], cmd_vel_[1], cmd_vel_[2], cmd_vel_[3], cmd_vel_[4], cmd_vel_[5]);
    // RCLCPP_INFO(node->get_logger(), "msglx: %f, msgly: %f, msgrx: %f, msgry: %f",
    //             msg->lx, msg->ly, msg->rx, msg->ry);
}

// -------------------------------获取body plan------------------------------------
void LocalPlanner::getReference()
{
    if (first_plan_) {
        first_plan_ = false;
        past_footholds_msg_ = robot_state_msg_->feet; // 获取当前足端位置
        past_footholds_msg_.traj_index = current_plan_index_;
        for (int i = 0; i < num_feet_; i++) {
            past_footholds_msg_.feet[i].header = past_footholds_msg_.header;
            past_footholds_msg_.feet[i].traj_index =
                past_footholds_msg_.traj_index;
        }

        // 当使用遥控器输入时，我们想从一个完整的周期开始
        if (use_twist_input_) {
            initial_timestamp_ = clock.now() - rclcpp::Duration::from_seconds(1e-6);
        }
        RCLCPP_INFO(node->get_logger(), "Initial Timestamp =  %f", initial_timestamp_.seconds());
    }
    // // Make sure we use the most recent global plan timestamp for reference
    if (!use_twist_input_) {
        initial_timestamp_ = body_plan_msg_->global_plan_timestamp;
    }

    // Tracking trajectory so enter run mode
    control_mode_ = LocalPlannerMode::STEP;

    // Get plan index, 与前一个进行比较，检查是否重复求解
    int previous_plan_index = current_plan_index_;
    // 返回当前规划索引current_plan_index_, 以及当前索引后，第一个规划的持续时间first_element_duration_, 
    quad_utils::getPlanIndex(initial_timestamp_, dt_, current_plan_index_,
                             first_element_duration_);
    plan_index_diff_ = current_plan_index_ - previous_plan_index; // 前一次规划到本次规划索引的差值
    if (plan_index_diff_ > 1) {
        RCLCPP_INFO(node->get_logger(), "Localplan update slow, plan_index_diff_: %d", plan_index_diff_);
    }

    // Get the current body and foot positions into Eigen
    current_state_ = quad_utils::bodyStateMsgToEigen(robot_state_msg_->body);
    if (impact_experiment_)
    {
        // current_state_[0] = 0.0; // x
        // current_state_[1] = 0.0; // y
        current_state_[3] = 0.0; // roll
        current_state_[4] = 0.0; // pitch
        current_state_[5] = 0.0; // yaw

    }
    current_state_timestamp_ = robot_state_msg_->header.stamp;
    quad_utils::multiFootStateMsgToEigen(robot_state_msg_->feet,
                                         current_foot_positions_world_,
                                         current_foot_velocities_world_);
    // 获取身体坐标系下的足端位置current_foot_positions_body_
    local_footstep_planner_->getFootPositionsBodyFrame(
        current_state_, current_foot_positions_world_,
        current_foot_positions_body_);

    // 从 body plan 中获取相应的状态 and convert to an Eigen matrix
    ref_body_plan_.setZero();      // 局部参考body plan
    ref_primitive_plan_.setZero(); // 用于全局规划，包含飞行等阶段的枚举

    if (use_twist_input_) {
        // Use twist planner
        // Check that we have recent twist data, otherwise set cmd_vel to zero
        rclcpp::Duration time_elapsed_since_msg = clock.now()  - last_cmd_vel_msg_time_;
        if (time_elapsed_since_msg.seconds() > last_cmd_vel_msg_time_max_) {
            cmd_vel_.setZero();
            RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 1000,
                "No recent cmd_vel message, setting cmd_vel to zero");
        }

        // 设置相对参考地面的高度，平面
        ref_ground_height_(0) = 0.0;
        // 如果没有初始化，设置为当前的位置
        if (stand_pose_(0) == std::numeric_limits<double>::max() &&
            stand_pose_(1) == std::numeric_limits<double>::max() &&
            stand_pose_(2) == std::numeric_limits<double>::max() &&
            stand_pose_(3) == std::numeric_limits<double>::max())
        {
            // 只设置了x, y , pitch, yaw
            stand_pose_ << current_state_[0], current_state_[1], current_state_[4],
                current_state_[5];
        }

        // 获取初始的支撑中心位置x,y
        Eigen::Vector2d support_center;
        support_center.setZero();
        for (int i = 0; i < num_feet_; i++) {
            support_center.x() +=
                robot_state_msg_->feet.feet[i].position.x / ((double)num_feet_);
            support_center.y() +=
                robot_state_msg_->feet.feet[i].position.y / ((double)num_feet_);
        }

        // 如果 (发出速度指令 || 当前速度超过阈 || 离支撑中心太远)，则迈步
        bool is_stepping =
            (cmd_vel_.norm() > stand_cmd_vel_threshold_ ||
             current_state_.segment(6, 2).norm() > stand_vel_threshold_ ||
             (support_center - current_state_.segment(0, 2)).norm() >
                 stand_pos_error_threshold_);
        
        if (is_stepping) {
            control_mode_ = LocalPlannerMode::STEP; // 进入步态模式
            stand_pose_ << current_state_[0], current_state_[1], 0,
                current_state_[5];
        } else {
             // 如果是站立，尽量稳定摇摆
            control_mode_ = LocalPlannerMode::STAND; // 进入站立模式
            VecM<double, 4> current_stand_pose;
            // current_stand_pose << support_center[0], support_center[1], current_state_[4],
            //     current_state_[5];
            current_stand_pose << support_center[0], support_center[1], 0,
                current_state_[5];
            stand_pose_ = stand_pose_ * (1 - 1 / update_rate_) +
                          current_stand_pose * 1 / update_rate_;
        }
        // // ==========================================================
        // // 【核心修改：键盘触发的绝对数学解析轨迹】
        // // ==========================================================
        // bool use_fixed_analytical_traj = true; // 设为true开启数学轨迹，false退回纯手动遥控积分
        
        // if (use_fixed_analytical_traj) {
        //     // 静态变量：用于记忆轨迹的起跑点和时间
        //     static int traj_start_index = -1;
        //     static bool traj_started = false;
        //     static Eigen::Vector4d trigger_pose;

        //     // 1. 触发逻辑：当接收到键盘的速度指令(is_stepping为true)时，触发轨迹起步
        //     if (is_stepping && !traj_started) {
        //         traj_started = true;
        //         control_mode_ = LocalPlannerMode::STEP;
        //         traj_start_index = current_plan_index_;
        //         trigger_pose = stand_pose_; // 锁定按下键盘瞬间的狗位置作为轨迹原点
        //         RCLCPP_INFO(node->get_logger(), ">>> Fixed Analytical Trajectory Triggered!");
        //     }

        //     // 计算轨迹运行的时间 t_start
        //     double t_start = 0.0;
        //     if (traj_started) {
        //         t_start = (current_plan_index_ - traj_start_index) * dt_;
        //     }

        //     const double T_PERIOD = 100.0;  // 走完一圈的周期 (秒)
        //     const double RADIUS = 10.0;    // 圆形轨迹半径 (米)

        //     // 2. 预测域赋值
        //     for (int i = 0; i < N_; i++) {
        //         double t = t_start + i * dt_; 

        //         // 如果还没触发，或者在触发后的前1秒（原地踏步热身准备）
        //         if (!traj_started || t < 1.0) {
        //             ref_body_plan_(i, 0) = stand_pose_[0];
        //             ref_body_plan_(i, 1) = stand_pose_[1];
        //             ref_body_plan_(i, 5) = stand_pose_[3]; // Yaw
                    
        //             ref_body_plan_(i, 6) = 0.0;  // vx
        //             ref_body_plan_(i, 7) = 0.0;  // vy
        //             ref_body_plan_(i, 11) = 0.0; // wz
        //         } else {
        //            // 1秒后，开始执行严格的旋转不变圆形轨迹
        //             double t_move = t - 1.0;
        //             double omega = 2.0 * M_PI / T_PERIOD; // 角速度
                    
        //             // 1. 当前期望的绝对偏航角 = 起步瞬间的真实偏航角 + 转过的角度
        //             double target_yaw = trigger_pose[3] + omega * t_move;
                    
        //             // 2. 解析位置 (对真实机头方向速度进行积分的严谨结果)
        //             // 保证狗不管起步时面朝哪里，都能完美向前走出一个圆
        //             ref_body_plan_(i, 0) = trigger_pose[0] + RADIUS * (sin(target_yaw) - sin(trigger_pose[3]));
        //             ref_body_plan_(i, 1) = trigger_pose[1] - RADIUS * (cos(target_yaw) - cos(trigger_pose[3]));
                    
        //             // 3. 解析速度 (世界坐标系下的绝对速度投影)
        //             ref_body_plan_(i, 6) = RADIUS * omega * cos(target_yaw);
        //             ref_body_plan_(i, 7) = RADIUS * omega * sin(target_yaw);
                    
        //             // 4. 解析姿态 (机头始终朝向运动轨迹的切线方向)
        //             ref_body_plan_(i, 5) = target_yaw;
                    
        //             // 5. 解析角速度 (绕 Z 轴旋转速度)
        //             ref_body_plan_(i, 11) = omega;
        //         }

        //         // 其他维度（高度、俯仰角等）锁定默认值
        //         ref_ground_height_(i) = 0.0;
        //         ref_body_plan_(i, 2) = z_des_ + ref_ground_height_(i); // pz
        //         ref_body_plan_(i, 3) = 0.0; // roll
        //         ref_body_plan_(i, 4) = 0.0; // pitch
        //         ref_body_plan_(i, 8) = 0.0; // vz
        //         ref_body_plan_(i, 9) = 0.0; // wx
        //         ref_body_plan_(i, 10) = 0.0;// wy
        //     }
        // } else {
        //     // ==========================================================
        //     // 原来的前向欧拉代码 (保留，当你把 use_fixed_analytical_traj 改为 false 时生效)
        //     // ==========================================================
        //     ref_body_plan_(0, 0) = stand_pose_[0];  
        //     ref_body_plan_(0, 1) = stand_pose_[1];  
        //     ref_body_plan_(0, 2) = z_des_ + ref_ground_height_(0);
        //     ref_body_plan_(0, 3) = 0;
        //     ref_body_plan_(0, 4) = 0;   
        //     ref_body_plan_(0, 5) = stand_pose_[3];  
        //     ref_body_plan_(0, 6) = cmd_vel_[0] * cos(current_state_[5]) - cmd_vel_[1] * sin(current_state_[5]);
        //     ref_body_plan_(0, 7) = cmd_vel_[0] * sin(current_state_[5]) + cmd_vel_[1] * cos(current_state_[5]);
        //     ref_body_plan_(0, 8) = cmd_vel_[2];
        //     ref_body_plan_(0, 9) = cmd_vel_[3];
        //     ref_body_plan_(0, 10) = cmd_vel_[4];
        //     ref_body_plan_(0, 11) = cmd_vel_[5];

        //     for (int i = 1; i < N_; i++) {
        //         Eigen::VectorXd current_cmd_vel = cmd_vel_;
        //         double yaw = ref_body_plan_(i - 1, 5);
        //         current_cmd_vel[0] = cmd_vel_[0] * cos(yaw) - cmd_vel_[1] * sin(yaw);
        //         current_cmd_vel[1] = cmd_vel_[0] * sin(yaw) + cmd_vel_[1] * cos(yaw);

        //         for (int j = 0; j < 6; j++) {
        //             if (i == 1) {
        //                 ref_body_plan_(i, j) = ref_body_plan_(i - 1, j) + current_cmd_vel[j] * first_element_duration_;
        //             } else {
        //                 ref_body_plan_(i, j) = ref_body_plan_(i - 1, j) + current_cmd_vel[j] * dt_;
        //             }
        //             ref_body_plan_(i, j + 6) = (current_cmd_vel[j]);
        //         }
        //         ref_ground_height_(i) = 0.0;
        //         ref_body_plan_(i, 2) = z_des_ + ref_ground_height_(i);
        //     }
        // }

        // 初始 body参考轨迹
        ref_body_plan_(0, 0) = stand_pose_[0];  // support_center.x();
        ref_body_plan_(0, 1) = stand_pose_[1];  // support_center.y();
        ref_body_plan_(0, 2) = z_des_ + ref_ground_height_(0);
        ref_body_plan_(0, 3) = 0;
        ref_body_plan_(0, 4) = 0;   // pitch
        // ref_body_plan_(0, 4) = stand_pose_[2];  // pitch
        ref_body_plan_(0, 5) = stand_pose_[3];  // yaw
        ref_body_plan_(0, 6) = cmd_vel_[0] * cos(current_state_[5]) -
                               cmd_vel_[1] * sin(current_state_[5]);
        ref_body_plan_(0, 7) = cmd_vel_[0] * sin(current_state_[5]) +
                               cmd_vel_[1] * cos(current_state_[5]);
        // ref_body_plan_(0, 6) = cmd_vel_[0];
        // ref_body_plan_(0, 7) = cmd_vel_[1];
        ref_body_plan_(0, 8) = cmd_vel_[2];
        ref_body_plan_(0, 9) = cmd_vel_[3];
        ref_body_plan_(0, 10) = cmd_vel_[4];
        ref_body_plan_(0, 11) = cmd_vel_[5];

        // // Adaptive roll and pitch
        // local_footstep_planner_->getTerrainSlope(
        //     ref_body_plan_(0, 0), ref_body_plan_(0, 1), ref_body_plan_(0, 5),
        //     ref_body_plan_(0, 3), ref_body_plan_(0, 4));

        // 前向欧拉，获得全部的body plan
        for (int i = 1; i < N_; i++) {
            Eigen::VectorXd current_cmd_vel = cmd_vel_;

            double yaw = ref_body_plan_(i - 1, 5);
            current_cmd_vel[0] =
                cmd_vel_[0] * cos(yaw) - cmd_vel_[1] * sin(yaw);
            current_cmd_vel[1] =
                cmd_vel_[0] * sin(yaw) + cmd_vel_[1] * cos(yaw);
            // current_cmd_vel[0] = cmd_vel_[0];
            // current_cmd_vel[1] = cmd_vel_[1];
            
            for (int j = 0; j < 6; j++) {
                if (i == 1) {
                    ref_body_plan_(i, j) =
                        ref_body_plan_(i - 1, j) +
                        current_cmd_vel[j] * first_element_duration_;
                } else {
                    ref_body_plan_(i, j) =
                        ref_body_plan_(i - 1, j) + current_cmd_vel[j] * dt_;
                }
                ref_body_plan_(i, j + 6) = (current_cmd_vel[j]);
            }

            // 只考虑平面
            ref_ground_height_(i) = 0.0;
            ref_body_plan_(i, 2) = z_des_ + ref_ground_height_(i);
        }
        // // Adaptive roll and pitch
        //     local_footstep_planner_->getTerrainSlope(
        //         ref_body_plan_(i, 0), ref_body_plan_(i, 1),
        //         ref_body_plan_(i, 5), ref_body_plan_(i, 3),
        //         ref_body_plan_(i, 4));

    } else {
        // Use global plan
        for (int i = 0; i < N_; i++) {
            // If the horizon extends past the reference trajectory, just hold the last state
            if (i + current_plan_index_ > body_plan_msg_->plan_indices.back()) {
                ref_body_plan_.row(i) = quad_utils::bodyStateMsgToEigen(
                    body_plan_msg_->states.back().body);
                if (i < N_) {
                    ref_primitive_plan_(i) =
                        body_plan_msg_->primitive_ids.back();
                }
            } else {
                ref_body_plan_.row(i) = quad_utils::bodyStateMsgToEigen(
                    body_plan_msg_->states[i + current_plan_index_].body);
                if (i < N_) {
                    ref_primitive_plan_(i) =
                        body_plan_msg_->primitive_ids[i + current_plan_index_];
                }
            }
            // ref_ground_height_(i) = local_footstep_planner_->getTerrainHeight(
            //     ref_body_plan_(i, 0), ref_body_plan_(i, 1));
            ref_ground_height_(i) = 0.0;
        }
        // ref_ground_height_(0) = local_footstep_planner_->getTerrainHeight(
        //     current_state_(0), current_state_(1));
        ref_ground_height_(0) = 0.0;

        // Stand if the plan has been tracked
        if ((current_state_ - ref_body_plan_.bottomRows(1).transpose())
                .norm() <= stand_pos_error_threshold_) {
            control_mode_ = LocalPlannerMode::STAND;
        }
    } // endif

    //--------------------------------------------------------------------
    // Update the body plan to use for foot planning
    // 更新body_plan_，用于足端规划
    int N_current_plan = body_plan_.rows();
    if (N_current_plan < N_) {
        // Cold start with reference plan 冷启动
        body_plan_.conservativeResize(N_, 12);

        // Initialize with the current foot positions
        // 使用当前的足位置进行初始化
        for (int i = N_current_plan; i < N_; i++) {
            body_plan_.row(i) = ref_body_plan_.row(i); // 使用参考轨迹进行初始化
            foot_positions_body_.row(i) = current_foot_positions_body_;
            foot_positions_world_.row(i) = current_foot_positions_world_;
        }
    } else {
        // Only shift the foot position if it's a solve for a new plan index
        // 仅在为新的规划索引求解时才移动足端位置
        if (plan_index_diff_ > 0) {
            body_plan_.topRows(N_ - 1) = body_plan_.bottomRows(N_ - 1);
            grf_plan_.topRows(N_ - 2) = grf_plan_.bottomRows(N_ - 2);

            foot_positions_body_.topRows(N_ - 1) =
                foot_positions_body_.bottomRows(N_ - 1);
            foot_positions_world_.topRows(N_ - 1) =
                foot_positions_world_.bottomRows(N_ - 1);
        }
    }

    // Unwrap yaw to avoid discontinuity at -pi to pi 
    // 避免偏航角 -pi 至 pi 处的不连续性
    // (requires NLP constraint bounds beyond [-pi, pi])
    unwrapYawReference();

    // Initialize with current foot and body positions
    body_plan_.row(0) = current_state_;
    foot_positions_body_.row(0) = current_foot_positions_body_;
    foot_positions_world_.row(0) = current_foot_positions_world_;

}


void LocalPlanner::unwrapYawReference(){
    static const int yaw_idx = 5;

    auto &&yaw_ref_traj = ref_body_plan_.col(yaw_idx); //  完美转发偏航角的参考轨迹

    // Update first element of yaw reference to be within PI of current state
    // 更新偏航参考的第一个元素，使其在当前状态的 [-PI,PI]范围内
    math_utils::wrapToTarget(yaw_ref_traj(0), current_state_(yaw_idx));

    // Unwrap remainder of yaw reference to remove discontinuities 
    // (filtering out differences > pi)
    math_utils::unwrapVector(yaw_ref_traj);

}

bool LocalPlanner::computeLocalPlan()
{
    if (body_plan_msg_ == NULL && !use_twist_input_ || robot_state_msg_ == NULL)
    {
        RCLCPP_WARN_STREAM(node->get_logger(),
                           "No body plan or robot state message received yet, "
                           "skipping local plan computation.");
        return false;
    }

    // Start the timer 开始计时
    quad_utils::FunctionTimer timer(__FUNCTION__);

    // Compute the contact schedule，没用到ref_primitive_plan_，计算contact_schedule_
    local_footstep_planner_->computeContactSchedule(
        current_plan_index_, body_plan_, ref_primitive_plan_, control_mode_,
        contact_schedule_);
    
    // Compute the new footholds if we have a valid existing plan (i.e. if grf_plan is filled)
    // [out]: past_footholds_msg_, foot_positions_world_, foot_velocities_world_, foot_accelerations_world_ 
    local_footstep_planner_->computeFootPlan(
        current_plan_index_, contact_schedule_, body_plan_, grf_plan_,
        ref_body_plan_, current_foot_positions_world_,
        current_foot_velocities_world_, first_element_duration_,
        past_footholds_msg_, foot_positions_world_, foot_velocities_world_,
        foot_accelerations_world_);

    // Transform the new foot positions into the body frame for body planning
    local_footstep_planner_->getFootPositionsBodyFrame(
        body_plan_, foot_positions_world_, foot_positions_body_);
    
    // Compute grf position considering the toe radius
    Eigen::MatrixXd grf_positions_body = foot_positions_body_;
    Eigen::MatrixXd grf_positions_world = foot_positions_world_;
    for (size_t i = 0; i < 4; i++) {
        grf_positions_body.col(3 * i + 2) =
            foot_positions_body_.col(3 * i + 2).array() - toe_radius_;
        grf_positions_world.col(3 * i + 2) =
            foot_positions_world_.col(3 * i + 2).array() - toe_radius_;
    }

    Eigen::VectorXd current_full_state(36), joint_pos(12), joint_vel(12);
    current_full_state.segment(0, 12) = current_state_;
    quad_utils::vectorToEigen(robot_state_msg_->joints.position, joint_pos);
    quad_utils::vectorToEigen(robot_state_msg_->joints.velocity, joint_vel);
    current_full_state.segment(12, 12) = joint_pos;
    current_full_state.segment(24, 12) = joint_vel;
    

    // TODO: NMPC控制器部分
    // Compute leg plan with MPC, return if solve fails
    // 输入： 
    // 输出：更新body_plan_, grf_plan_，这一部分一定要注意！！！！！！
    if (controller_choose_ == 0)
    {
        if (!local_body_planner_nmpc_->computeLegPlan(
            current_full_state, ref_body_plan_, grf_positions_body,
            grf_positions_world, foot_velocities_world_, contact_schedule_,
            ref_ground_height_, first_element_duration_, plan_index_diff_,
            terrain_grid_, body_plan_, grf_plan_))
        return false;
    }
    else
    {
        if (!local_body_planner_nonlinear_->computeLegPlan(
            current_full_state, ref_body_plan_, grf_positions_body,
            grf_positions_world, foot_velocities_world_, contact_schedule_,
            ref_ground_height_, first_element_duration_, plan_index_diff_,
            terrain_grid_, body_plan_, grf_plan_))
        return false;
    }

    
    
    N_current_ = body_plan_.rows();
    foot_positions_world_ = grf_positions_world;
    for (size_t i = 0; i < 4; i++) {
        foot_positions_world_.col(3 * i + 2) =
            foot_positions_world_.col(3 * i + 2).array() + toe_radius_;
    }



    // Record computation time and update exponential filter
    compute_time_ = 1000.0 * timer.reportSilent();
    mean_compute_time_ = (filter_smoothing_constant_)*mean_compute_time_ +
                         (1 - filter_smoothing_constant_) * compute_time_;

    // 使用RCLCPP_INFO_THROTTLE来输出节流日志
    RCLCPP_INFO_THROTTLE(
        node->get_logger(), *node->get_clock(), static_cast<rcutils_duration_value_t>(100),
        "Local planner computed local plan took %5.3f ms", compute_time_);


    return true;

}

void LocalPlanner::publishLocalPlan() {
    // Create messages to publish
    quad_msgs::msg::RobotPlan local_plan_msg;
    quad_msgs::msg::RobotPlan reference_plan_msg;
    quad_msgs::msg::MultiFootPlanDiscrete future_footholds_msg;
    quad_msgs::msg::MultiFootPlanContinuous foot_plan_msg;

    // Update the headers of all messages
    local_plan_msg.header.stamp = current_state_timestamp_;
    local_plan_msg.header.frame_id = "map";
    local_plan_msg.global_plan_timestamp = initial_timestamp_;
    local_plan_msg.compute_time = compute_time_;
    future_footholds_msg.header = local_plan_msg.header;
    foot_plan_msg.header = local_plan_msg.header;

    reference_plan_msg.header.stamp = current_state_timestamp_;
    reference_plan_msg.header.frame_id = "map";
    reference_plan_msg.global_plan_timestamp = initial_timestamp_;

    // TODO: 
    // Add NLP diagnostic information
    if (controller_choose_ == 0)
    {
        local_body_planner_nmpc_->getNLPDiagnostics().loadDiagnosticsMsg(
            local_plan_msg.diagnostics);
    } 
    else
    {
        // local_body_planner_nonlinear_->getNLPDiagnostics().loadDiagnosticsMsg(
        // local_plan_msg.diagnostics);
        auto diag = local_body_planner_nonlinear_->getNLPDiagnostics();
        diag.loadDiagnosticsMsg(local_plan_msg.diagnostics);
        local_plan_msg.lineartime = diag.lineartime;
        local_plan_msg.qpconstrution_time = diag.qpconstrution_time;
        local_plan_msg.qpsolving_time = diag.qpsolving_time;
    }
    

    // Compute the discrete and continuous foot plan messages
    local_footstep_planner_->loadFootPlanMsgs(
        contact_schedule_, current_plan_index_, first_element_duration_,
        foot_positions_world_, foot_velocities_world_,
        foot_accelerations_world_, future_footholds_msg, foot_plan_msg);
    
    // Add body, foot, joint, and grf data to the local plan message
    for (int i = 0; i < N_current_ - 1; i++) {
        // Add the state information
        quad_msgs::msg::RobotState robot_state_msg, reference_state_msg;
        robot_state_msg.body =
            quad_utils::eigenToBodyStateMsg(body_plan_.row(i));
        reference_state_msg.body =
            quad_utils::eigenToBodyStateMsg(ref_body_plan_.row(i));
        robot_state_msg.feet = foot_plan_msg.states[i];
        // 逆运动学更新robot_state_msg的关节joint消息
        quad_utils::ikRobotState(*quadKD_, robot_state_msg);

        // Add the GRF information
        quad_msgs::msg::GRFArray grf_array_msg;
        quad_utils::eigenToGRFArrayMsg(grf_plan_.row(i),
                                       foot_plan_msg.states[i], grf_array_msg);
        grf_array_msg.contact_states.resize(num_feet_);
        for (int j = 0; j < num_feet_; j++) {
            grf_array_msg.contact_states[j] = contact_schedule_[i][j];
        }

        // Update the headers and plan indices of the messages
        rclcpp::Time state_timestamp;
        state_timestamp = (i == 0)
                              ? current_state_timestamp_
                              : current_state_timestamp_ +
                                    rclcpp::Duration::from_seconds(first_element_duration_) +
                                    rclcpp::Duration::from_seconds((i - 1) * dt_);
        
        quad_utils::updateStateHeaders(robot_state_msg, state_timestamp,
                                       "map", current_plan_index_ + i);
        quad_utils::updateStateHeaders(reference_state_msg, state_timestamp,
                                       "map", current_plan_index_ + i);
        grf_array_msg.header = robot_state_msg.header;
        grf_array_msg.traj_index = robot_state_msg.traj_index;

        local_plan_msg.states.push_back(robot_state_msg);
        reference_plan_msg.states.push_back(reference_state_msg);
        local_plan_msg.grfs.push_back(grf_array_msg);
        local_plan_msg.plan_indices.push_back(current_plan_index_ + i);
        local_plan_msg.primitive_ids.push_back(ref_primitive_plan_(i));
    }

    // Update timestamps to reflect when these messages were published
    local_plan_msg.state_timestamp = current_state_timestamp_;
    reference_plan_msg.state_timestamp = current_state_timestamp_;
    auto t_publish = clock.now();
    local_plan_msg.header.stamp = t_publish;
    future_footholds_msg.header.stamp = t_publish;
    foot_plan_msg.header.stamp = t_publish;

    // -----------------------------发送用于绘图--------------------------------------------
    quad_msgs::msg::RobotState interp_ref_state_, state1, state2; // 发送的参考状态
    double t1, t2, t;
    rclcpp::Time msg_time;
    int index = 0;
    for (int i = 0; i < reference_plan_msg.states.size() - 1; i++) {
        index = i;
        msg_time = reference_plan_msg.states[i].header.stamp;
        if (msg_time <= t_publish &&
            t_publish < reference_plan_msg.states[i + 1].header.stamp) {
            break;
        }
    }
    state1 = reference_plan_msg.states[index];
    state2 = reference_plan_msg.states[index + 1];
    t = (t_publish - current_state_timestamp_).seconds();
    rclcpp::Time state_1_time = state1.header.stamp;
    t1 = (state_1_time - current_state_timestamp_).seconds();
    rclcpp::Time state_2_time = state2.header.stamp;
    t2 = (state_2_time - current_state_timestamp_).seconds();
    double t_interp = (t - t1) / (t2 - t1);
    quad_utils::interpRobotState(state1, state2, t_interp, interp_ref_state_);
    // --------------------------------------------------------------------------------

    // Publish
    local_plan_pub_->publish(local_plan_msg);
    foot_plan_discrete_pub_->publish(future_footholds_msg);
    foot_plan_continuous_pub_->publish(foot_plan_msg);

    reference_pub_->publish(interp_ref_state_);
}
