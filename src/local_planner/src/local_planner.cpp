#include "local_planner/local_planner.hpp"
#include <chrono>  // 加入这个头文件来使用时间字面量
LocalPlanner::LocalPlanner(rclcpp::Node::SharedPtr nh)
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

    // 设置订阅者和发布者
    // 订阅：地形消息
    // terrain_map_sub_ = node->create_subscription<grid_map_msgs::msg::GridMap>(
    //     "/terrain_map", 10, std::bind(&LocalPlanner::terrainMapCallback, this, std::placeholders::_1));
 

    // 订阅topic: /global_plan
    // body_plan_sub_ = node->create_subscription<quad_msgs::msg::RobotPlan>(
    //     "/global_plan", 10,
    //     std::bind(&LocalPlanner::robotPlanCallback, this, std::placeholders::_1));

    // topics QoS
    // auto qos = rclcpp::SystemDefaultsQoS();
    // qos.keep_last(1);
    // qos.best_effort();
    // qos.durability_volatile();
    auto qos = rclcpp::QoS(10)
    .reliable()
    .keep_last(1)
    .deadline(std::chrono::milliseconds(10))
    .liveliness(rclcpp::LivelinessPolicy::Automatic)
    .liveliness_lease_duration(std::chrono::milliseconds(100));

    // 订阅机器人状态
    robot_state_sub_ = node->create_subscription<quad_msgs::msg::RobotState>(
        "/leg_controller/robot_state_topic", qos,
        std::bind(&LocalPlanner::robotStateCallback, this, std::placeholders::_1));

    // 遥控器输入
    control_input_sub_ = node->create_subscription<quad_msgs::msg::Inputs>(
      "/control_input", 1, std::bind(&LocalPlanner::cmdVelCallback, this, std::placeholders::_1));

    local_plan_pub_ = node->create_publisher<quad_msgs::msg::RobotPlan>(
        "/local_planner/robot_plan", qos);

    foot_plan_continuous_pub_ = node->create_publisher<quad_msgs::msg::MultiFootPlanContinuous>(
        "/local_planner/foot_plan_continuous", rclcpp::QoS(1));
    
    foot_plan_discrete_pub_ = node->create_publisher<quad_msgs::msg::MultiFootPlanDiscrete>(
        "/local_planner/foot_plan_discrete", rclcpp::QoS(1));

    // Convert kinematics
    quadKD_ = std::make_shared<quad_utils::QUADKD>();

    RCLCPP_INFO(node->get_logger(), "Subscribers and publishers initialized successfully.");


    current_foot_positions_body_ = Eigen::VectorXd::Zero(num_feet_ * 3);
    current_foot_positions_world_ = Eigen::VectorXd::Zero(num_feet_ * 3);
    current_foot_velocities_world_ = Eigen::VectorXd::Zero(num_feet_ * 3);
    // Initialize body and foot position arrays (grf_plan horizon is one index shorter since control after last state is not in the horizon)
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
    initial_timestamp_ = rclcpp::Clock(RCL_ROS_TIME).now(); // 初始化时间戳
    first_plan_ = true;

    // Initialize stand pose
    stand_pose_.fill(std::numeric_limits<double>::max());
    control_mode_ = static_cast<int>(LocalPlannerMode::STAND);

    // Initialize the time duration to the next plan index
    first_element_duration_ = dt_;

    // Initialize the plan index diff
    plan_index_diff_ = 0;

    // Initialize the plan index
    current_plan_index_ = 0;
    last_cmd_vel_msg_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    RCLCPP_INFO(node->get_logger(), "Local planner initialized successfully.");

    // // 创建定时器，每隔一定的时间触发一次回调函数
    // timer_ = node->create_wall_timer(
    //     std::chrono::milliseconds(static_cast<int>(std::round(1000 / update_rate_))),  // 设置定时器的周期，单位为毫秒
    //     std::bind(&LocalPlanner::timer_callback, this)  // 定时器回调
    // // );

    // RCLCPP_INFO(node->get_logger(), "Local planner initialized successfully2.");

}


void LocalPlanner::spin() {
    rclcpp::Rate r(update_rate_);  // Equivalent to ros::Rate in ROS 2

    while (rclcpp::ok()) {  // Check if ROS 2 is running
        rclcpp::spin_some(node);  // Equivalent to ros::spinOnce()

        // Wait until all required data has been received
        if ((body_plan_msg_ == nullptr && !use_twist_input_) ||
            robot_state_msg_ == nullptr) {
            continue;
        }

        // Get the reference plan and robot state into the desired data structures
        // 获取body的参考轨迹和机器人状态
        getReference();
        // RCLCPP_INFO(node->get_logger(), "getReference successfully.");

        // Compute the local plan and publish if it solved successfully,
        // otherwise just sleep
        if (computeLocalPlan()) {
            publishLocalPlan();
            // RCLCPP_INFO(node->get_logger(), "publishLocalPlan successfully.");
        }

        r.sleep();  // Sleep for the rate defined
    }
}

// TODO: 撰写NMPC控制器部分
void LocalPlanner::initLocalBodyPlanner() {
    // Create nmpc wrapper class
    // local_body_planner_nonlinear_ = std::make_shared<NMPCController>(node);
    // local_body_planner_nonlinear_ = std::make_shared<BalanceController>(node);
    local_body_planner_nonlinear_ = std::make_shared<ConvexMPC>(node);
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

    // 下面没用到，地形才需要
    // 初始化terrain_grid_为35x30,高度为0的平面
    double length_x = 70.0;  // 35 meters
    double length_y = 60.0;  // 30 meters
    double resolution = 0.2; // 0.2 meters per grid cell
    // Set the grid map's geometry
    terrain_grid_.setFrameId("map");
    rclcpp::Time terrain_grid_timestamp = rclcpp::Clock(RCL_ROS_TIME).now();
    terrain_grid_.add("z_inpainted");
    terrain_grid_["z_inpainted"].setZero();  // 初始化为0，或者根据需求初始化为其他值
    terrain_grid_.add(obj_fun_layer);
    terrain_grid_[obj_fun_layer].setZero();  // 初始化为0，或者根据需求初始化为其他值
    terrain_grid_.setBasicLayers({"z", "nx", "ny", "nz", obj_fun_layer});
    // terrain_grid_.setTimestamp(terrain_grid_timestamp.toNSec());
    terrain_grid_.setGeometry(grid_map::Length(length_x, length_y), resolution,
                                grid_map::Position(-length_x / 2.0, -length_y / 2.0));
    for (grid_map::GridMapIterator it(terrain_grid_); !it.isPastEnd(); ++it) {
        grid_map::Position position;
        terrain_grid_.getPosition(*it, position);
        
        // 计算traversability值，这里只是一个示例，具体计算方式可以根据需求定制
        terrain_grid_.at(obj_fun_layer, *it) = 1.0;  // 将通行性值存入网格图
    }
    
    local_footstep_planner_->updateMap(terrain_grid_); // 更新规划器中的地形信息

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
    control_inputs_.command = msg->command; // 用于模式切换
    control_inputs_.lx = msg->lx;           // 左摇杆x轴, 用于左右平移
    control_inputs_.ly = msg->ly;           // 左摇杆y轴，用于前后平移
    control_inputs_.rx = msg->rx;           // 右摇杆x轴，用于yaw旋转
    control_inputs_.ry = msg->ry;           // 右摇杆y轴，用于俯仰pitch

    // x方向线性速度
    cmd_vel_[0] = (1 - cmd_vel_filter_const_) * cmd_vel_[0] + 
                  cmd_vel_filter_const_ * cmd_vel_scale_ * control_inputs_.ly;
    // y方向线性速度
    cmd_vel_[1] = (1 - cmd_vel_filter_const_) * cmd_vel_[1] +
                  cmd_vel_filter_const_ * cmd_vel_scale_ * control_inputs_.lx;
    // z方向线性速度
    cmd_vel_[2] = 0.0; // 不处理z方向速度

    // roll角速度, 滚动
    cmd_vel_[3] = 0.0; // 不处理roll角速度
    // pitch角速度，俯仰
    cmd_vel_[4] = (1 - cmd_vel_filter_const_) * cmd_vel_[4] +
                  cmd_vel_filter_const_ * cmd_vel_scale_ * control_inputs_.ry;
    // yaw角速度，偏航
    cmd_vel_[5] = (1 - cmd_vel_filter_const_) * cmd_vel_[5] +
                  cmd_vel_filter_const_ * cmd_vel_scale_ * control_inputs_.rx;


    // Update the last command velocity message time
    last_cmd_vel_msg_time_ = rclcpp::Clock(RCL_ROS_TIME).now();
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
            initial_timestamp_ = rclcpp::Clock(RCL_ROS_TIME).now() - rclcpp::Duration::from_seconds(1e-6);
        }
    }

    // Tracking trajectory so enter run mode
    control_mode_ = static_cast<int>(LocalPlannerMode::STAND);

    // Get plan index, 与前一个进行比较，检查是否重复求解
    int previous_plan_index = current_plan_index_;
    // 返回当前规划索引current_plan_index_, 以及当前索引后，第一个规划的持续时间first_element_duration_, 
    quad_utils::getPlanIndex(initial_timestamp_, dt_, current_plan_index_,
                             first_element_duration_);
    plan_index_diff_ = current_plan_index_ - previous_plan_index; // 前一次规划到本次规划索引的差值
    RCLCPP_INFO(node->get_logger(), "plan_index_diff_: %d", plan_index_diff_);

    // Get the current body and foot positions into Eigen
    current_state_ = quad_utils::bodyStateMsgToEigen(robot_state_msg_->body);
    current_state_timestamp_ = robot_state_msg_->header.stamp;
    quad_utils::multiFootStateMsgToEigen(robot_state_msg_->feet,
                                         current_foot_positions_world_,
                                         current_foot_velocities_world_);
    // 获取身体坐标系下的足端位置current_foot_positions_body_
    local_footstep_planner_->getFootPositionsBodyFrame(
        current_state_, current_foot_positions_world_,
        current_foot_positions_body_);

    // RCLCPP_INFO(node->get_logger(), "Waiting for full period to start3");
    // 从 body plan 中获取相应的状态 and convert to an Eigen matrix
    ref_body_plan_.setZero();      // 局部参考body plan
    ref_primitive_plan_.setZero(); // 用于全局规划，包含飞行等阶段的枚举

    if (use_twist_input_) {
        // Use twist planner
        // Check that we have recent twist data, otherwise set cmd_vel to zero
        rclcpp::Time time_now = rclcpp::Clock(RCL_ROS_TIME).now();
        rclcpp::Duration time_elapsed_since_msg = time_now  - last_cmd_vel_msg_time_;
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
            stand_pose_(2) == std::numeric_limits<double>::max())
        {
            // 只设置了x, y , yaw
            stand_pose_ << current_state_[0], current_state_[1],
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
            control_mode_ = static_cast<int>(LocalPlannerMode::STEP); // 进入步态模式
            stand_pose_ << current_state_[0], current_state_[1],
                current_state_[5];
        } else {
             // 如果是站立，尽量稳定摇摆
            control_mode_ = static_cast<int>(LocalPlannerMode::STAND); // 进入站立模式
            Eigen::Vector3d current_stand_pose;
            current_stand_pose << support_center[0], support_center[1],
                current_state_[5];
            stand_pose_ = stand_pose_ * (1 - 1 / update_rate_) +
                          current_stand_pose * 1 / update_rate_;
        }

        // 初始 body参考轨迹
        ref_body_plan_(0, 0) = stand_pose_[0];  // support_center.x();
        ref_body_plan_(0, 1) = stand_pose_[1];  // support_center.y();
        ref_body_plan_(0, 2) = z_des_ + ref_ground_height_(0);
        ref_body_plan_(0, 3) = 0;
        ref_body_plan_(0, 4) = 0;
        ref_body_plan_(0, 5) = stand_pose_[2];  // yaw
        ref_body_plan_(0, 6) = cmd_vel_[0] * cos(current_state_[5]) -
                               cmd_vel_[1] * sin(current_state_[5]);
        ref_body_plan_(0, 7) = cmd_vel_[0] * sin(current_state_[5]) +
                               cmd_vel_[1] * cos(current_state_[5]);
        ref_body_plan_(0, 8) = cmd_vel_[2];
        ref_body_plan_(0, 9) = cmd_vel_[3];
        ref_body_plan_(0, 10) = cmd_vel_[4];
        ref_body_plan_(0, 11) = cmd_vel_[5];

        // 前向欧拉，获得全部的body plan
        for (int i = 1; i < N_; i++) {
            Eigen::VectorXd current_cmd_vel = cmd_vel_;

            double yaw = ref_body_plan_(i - 1, 5);
            current_cmd_vel[0] =
                cmd_vel_[0] * cos(yaw) - cmd_vel_[1] * sin(yaw);
            current_cmd_vel[1] =
                cmd_vel_[0] * sin(yaw) + cmd_vel_[1] * cos(yaw);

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


    } 
    else { // 不使用遥控器的情况 Use global plan
        for (int i = 0; i < N_; i++) {
            // 如果水平线超过了参考轨迹，只需保持最后一个状态即可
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
            // 只考虑平面
            ref_ground_height_(i) = 0.0;
        }
        // ref_ground_height_(0) = local_footstep_planner_->getTerrainHeight(
        //     current_state_(0), current_state_(1));
        // 只考虑平面
        ref_ground_height_(0) = 0.0;
        // Stand if the plan has been tracked
        if ((current_state_ - ref_body_plan_.bottomRows(1).transpose())
                .norm() <= stand_pos_error_threshold_) {
            control_mode_ = static_cast<int>(LocalPlannerMode::STAND);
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
            body_plan_.topRows(N_ - 1) = body_plan_.bottomRows(N_ - 1); // 上移一个索引
            grf_plan_.topRows(N_ - 2) = grf_plan_.bottomRows(N_ - 2);   // 上移一个索引
            foot_positions_body_.topRows(N_ - 1) =
                foot_positions_body_.bottomRows(N_ - 1); // 上移一个索引
            foot_positions_world_.topRows(N_ - 1) =
                foot_positions_world_.bottomRows(N_ - 1); // 上移一个索引
            // body_plan_.topRows(N_ - plan_index_diff_) = body_plan_.bottomRows(N_ - plan_index_diff_); // 上移plan_index_diff_个索引
            // grf_plan_.topRows(N_ - plan_index_diff_ - 1) = grf_plan_.bottomRows(N_ - plan_index_diff_ - 1);   // 上移plan_index_diff_个索引
            // foot_positions_body_.topRows(N_ - plan_index_diff_) =
            //     foot_positions_body_.bottomRows(N_ - plan_index_diff_); // 上移plan_index_diff_个索引
            // foot_positions_world_.topRows(N_ - plan_index_diff_) =
            //     foot_positions_world_.bottomRows(N_ - plan_index_diff_); // 上移plan_index_diff_个索引   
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
    if ((body_plan_msg_ == NULL && !use_twist_input_) || robot_state_msg_ == NULL)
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
    // [out]: foot_positions_world_, foot_velocities_world_, foot_accelerations_world_ 
    local_footstep_planner_->computeFootPlan(
        current_plan_index_, contact_schedule_, body_plan_, grf_plan_,
        ref_body_plan_, current_foot_positions_world_,
        current_foot_velocities_world_, first_element_duration_,
        past_footholds_msg_, foot_positions_world_, foot_velocities_world_,
        foot_accelerations_world_);

    // // 保持足端位置不变，速度和加速度为0进行调试：
    // // 1) 定义一个行向量，存放 4 只足端的 (x,y,z)
    // Eigen::RowVectorXd stance_pos( num_feet_ * 3 );
    // stance_pos << 
    //     0.1934,  0.14, 0.0,   // 前右脚
    //     0.1934, -0.14, 0.0,   // 前左脚
    // -0.1934,  0.14, 0.0,   // 后右脚
    // -0.1934, -0.14, 0.0;   // 后左脚
    // // 3) 位置矩阵每一行都设为 stance_pos
    // foot_positions_world_.rowwise() = stance_pos;
    // // 4) 速度、加速度全 0
    // foot_velocities_world_.setZero();
    // foot_accelerations_world_.setZero();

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
    if (!local_body_planner_nonlinear_->computeLegPlan(
            current_full_state, ref_body_plan_, grf_positions_body,
            grf_positions_world, foot_velocities_world_, contact_schedule_,
            ref_ground_height_, first_element_duration_, plan_index_diff_,
            terrain_grid_, body_plan_, grf_plan_))
        return false;
    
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
        node->get_logger(), *node->get_clock(), 1.0,
        "Local planner computed local plan took %5.3f ms", compute_time_);


    return true;

}

void LocalPlanner::publishLocalPlan() {
    // Create messages to publish
    quad_msgs::msg::RobotPlan local_plan_msg;
    quad_msgs::msg::MultiFootPlanDiscrete future_footholds_msg;
    quad_msgs::msg::MultiFootPlanContinuous foot_plan_msg;

    // Update the headers of all messages
    local_plan_msg.header.stamp = current_state_timestamp_;
    local_plan_msg.header.frame_id = "map";
    local_plan_msg.global_plan_timestamp = initial_timestamp_;
    local_plan_msg.compute_time = compute_time_;
    future_footholds_msg.header = local_plan_msg.header;
    foot_plan_msg.header = local_plan_msg.header;

    // TODO: 
    // Add NLP diagnostic information
    // RCLCPP_INFO(node->get_logger(), "local_plan_msg.diagnostics");
    local_body_planner_nonlinear_->getNLPDiagnostics().loadDiagnosticsMsg(
        local_plan_msg.diagnostics);

    // Compute the discrete and continuous foot plan messages
    local_footstep_planner_->loadFootPlanMsgs(
        contact_schedule_, current_plan_index_, first_element_duration_,
        foot_positions_world_, foot_velocities_world_,
        foot_accelerations_world_, future_footholds_msg, foot_plan_msg);
    // RCLCPP_INFO(node->get_logger(), "foot_plan_msg.states");
    
    // Add body, foot, joint, and grf data to the local plan message
    for (int i = 0; i < N_current_ - 1; i++) {
        // Add the state information
        quad_msgs::msg::RobotState robot_state_msg;
        robot_state_msg.body =
            quad_utils::eigenToBodyStateMsg(body_plan_.row(i));
        robot_state_msg.feet = foot_plan_msg.states[i];

        // RCLCPP_INFO(node->get_logger(), "robot_state_msg.body");
        // --------------逆运动学更新robot_state_msg的关节joint消息------------
        quad_utils::ikRobotState(*quadKD_, robot_state_msg);
        // ------------------------------------------------------------------
        // RCLCPP_INFO(node->get_logger(), "Publishing robot state");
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

        // The first duration will vary
        rclcpp::Duration d1 = rclcpp::Duration::from_seconds(first_element_duration_);
        // RCLCPP_INFO(node->get_logger(), "d1: %.6f", d1.seconds());
        rclcpp::Duration d2 = rclcpp::Duration::from_seconds((i - 1) * dt_);
        // RCLCPP_INFO(node->get_logger(), "d2: %.6f", d2.seconds());
        rclcpp::Time base_time(current_state_timestamp_);
        // RCLCPP_INFO(node->get_logger(), "base_time: %.6f", base_time.seconds());
        rclcpp::Time new_time = base_time + d1 + d2;
        // RCLCPP_INFO(node->get_logger(), "new_time: %.6f", new_time.seconds());
        state_timestamp = (i == 0)
                              ? current_state_timestamp_
                              : new_time;
        // RCLCPP_INFO(node->get_logger(), "state_timestamp: %.6f", state_timestamp.seconds());
        
        quad_utils::updateStateHeaders(robot_state_msg, state_timestamp,
                                       "map", current_plan_index_ + i);
        grf_array_msg.header = robot_state_msg.header;
        grf_array_msg.traj_index = robot_state_msg.traj_index;

        local_plan_msg.states.push_back(robot_state_msg);
        local_plan_msg.grfs.push_back(grf_array_msg);
        local_plan_msg.plan_indices.push_back(current_plan_index_ + i);
        local_plan_msg.primitive_ids.push_back(ref_primitive_plan_(i));
    }

    // RCLCPP_INFO(node->get_logger(), "Publishing local plan");
    // Update timestamps to reflect when these messages were published
    local_plan_msg.state_timestamp = current_state_timestamp_;
    auto t_publish = rclcpp::Clock(RCL_ROS_TIME).now();
    local_plan_msg.header.stamp = t_publish;
    future_footholds_msg.header.stamp = t_publish;
    foot_plan_msg.header.stamp = t_publish;

    // Publish
    local_plan_pub_->publish(local_plan_msg);
    foot_plan_discrete_pub_->publish(future_footholds_msg);
    foot_plan_continuous_pub_->publish(foot_plan_msg);
}


// void LocalPlanner::terrainMapCallback(
//     const grid_map_msgs::msg::GridMap::SharedPtr msg) {
//     grid_map::GridMapRosConverter::fromMessage(*msg, terrain_grid_);

//     // Convert to FastTerrainMap structure for faster querying
//     terrain_.loadDataFromGridMap(terrain_grid_);
//     local_footstep_planner_->updateMap(terrain_);
//     local_footstep_planner_->updateMap(terrain_grid_);
// }

// // 全局参考轨迹global plan
// void LocalPlanner::robotPlanCallback(std::shared_ptr<const quad_msgs::msg::RobotPlan> msg) {
//     body_plan_msg_ = msg;
// }

// void LocalPlanner::getReference()
// {
//     if (first_plan_) {
//         first_plan_ = false;
//         past_footholds_msg_ = robot_state_msg_->feet; // 获取当前足端位置
//         past_footholds_msg_.traj_index = current_plan_index_;
//         for (int i = 0; i < num_feet_; i++) {
//             past_footholds_msg_.feet[i].header = past_footholds_msg_.header;
//             past_footholds_msg_.feet[i].traj_index =
//                 past_footholds_msg_.traj_index;
//         }

//         // 当使用遥控器输入时，我们想从一个完整的周期开始
//         if (use_twist_input_) {
//             initial_timestamp_ = rclcpp::Clock(RCL_ROS_TIME).now() - rclcpp::Duration::from_seconds(1e-6);
//         }
//     }

//     // 不使用遥控器输入时，使用body_plan_msg_的时间戳global_plan_timestamp
//     if (!use_twist_input_) {
//         initial_timestamp_ = body_plan_msg_->global_plan_timestamp;
//     }

//     // Tracking trajectory so enter run mode
//     control_mode_ = static_cast<int>(LocalPlannerMode::STAND);

//     // RCLCPP_INFO(node->get_logger(), "Waiting for full period to start2");
//     // Get plan index, 与前一个进行比较，检查是否重复求解
//     int previous_plan_index = current_plan_index_;
//     // 返回当前规划索引current_plan_index_, 第一个元素的持续时间first_element_duration_, 
//     quad_utils::getPlanIndex(initial_timestamp_, dt_, current_plan_index_,
//                              first_element_duration_);
//     plan_index_diff_ = current_plan_index_ - previous_plan_index;

//     // Get the current body and foot positions into Eigen
//     current_state_ = quad_utils::bodyStateMsgToEigen(robot_state_msg_->body);
//     current_state_timestamp_ = robot_state_msg_->header.stamp;
//     quad_utils::multiFootStateMsgToEigen(robot_state_msg_->feet,
//                                          current_foot_positions_world_,
//                                          current_foot_velocities_world_);
//     // 获取身体坐标系下的足端位置current_foot_positions_body_
//     local_footstep_planner_->getFootPositionsBodyFrame(
//         current_state_, current_foot_positions_world_,
//         current_foot_positions_body_);

//     // RCLCPP_INFO(node->get_logger(), "Waiting for full period to start3");
//     // 从 body plan 中获取相应的状态 and convert to an Eigen matrix
//     ref_body_plan_.setZero();      // 局部参考body plan
//     ref_primitive_plan_.setZero(); // 用于全局规划，包含飞行等阶段的枚举

//     if (use_twist_input_) {
//         // Use twist planner
//         // Check that we have recent twist data, otherwise set cmd_vel to zero
//         // RCLCPP_INFO(node->get_logger(), "Waiting for full period to start4");
//         // RCLCPP_INFO(node->get_logger(), "last_cmd_vel_msg_time_ = %f", last_cmd_vel_msg_time_.seconds());
//         rclcpp::Time time_now = rclcpp::Clock(RCL_ROS_TIME).now();
//         // RCLCPP_INFO(node->get_logger(), "time_now = %f", (time_now).seconds());
//         rclcpp::Duration time_elapsed_since_msg = time_now  - last_cmd_vel_msg_time_;
//         // RCLCPP_INFO(node->get_logger(), "Waiting for full period to start5");
//         if (time_elapsed_since_msg.seconds() > last_cmd_vel_msg_time_max_) {
//             cmd_vel_.setZero();
//             RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 1000,
//                 "No recent cmd_vel message, setting cmd_vel to zero");
//         }

//         // 设置相对参考地面的高度，平面
//         ref_ground_height_(0) = 0.0;

//         // 如果没有初始化，设置为当前的位置
//         if (stand_pose_(0) == std::numeric_limits<double>::max() &&
//             stand_pose_(1) == std::numeric_limits<double>::max() &&
//             stand_pose_(2) == std::numeric_limits<double>::max())
//         {
//             // 只设置了x, y , yaw
//             stand_pose_ << current_state_[0], current_state_[1],
//                 current_state_[5];
//         }

//         // 获取初始的支撑中心位置x,y
//         Eigen::Vector2d support_center;
//         support_center.setZero();
//         for (int i = 0; i < num_feet_; i++) {
//             support_center.x() +=
//                 robot_state_msg_->feet.feet[i].position.x / ((double)num_feet_);
//             support_center.y() +=
//                 robot_state_msg_->feet.feet[i].position.y / ((double)num_feet_);
//         }

//         // 如果 (发出速度指令 || 当前速度超过阈 || 离支撑中心太远)，则迈步
//         bool is_stepping =
//             (cmd_vel_.norm() > stand_cmd_vel_threshold_ ||
//              current_state_.segment(6, 2).norm() > stand_vel_threshold_ ||
//              (support_center - current_state_.segment(0, 2)).norm() >
//                  stand_pos_error_threshold_);
//         // bool is_stepping = false;

//         // RCLCPP_INFO(node->get_logger(), "is_stepping= %ld", is_stepping);
        
//         if (is_stepping) {
//             control_mode_ = static_cast<int>(LocalPlannerMode::STEP); // 进入步态模式
//             stand_pose_ << current_state_[0], current_state_[1],
//                 current_state_[5];
//         } else {
//              // 如果是站立，尽量稳定摇摆
//             control_mode_ = static_cast<int>(LocalPlannerMode::STAND); // 进入站立模式
//             Eigen::Vector3d current_stand_pose;
//             current_stand_pose << support_center[0], support_center[1],
//                 current_state_[5];
//             stand_pose_ = stand_pose_ * (1 - 1 / update_rate_) +
//                           current_stand_pose * 1 / update_rate_;
//         }

//         // 初始 body参考轨迹
//         ref_body_plan_(0, 0) = stand_pose_[0];  // support_center.x();
//         ref_body_plan_(0, 1) = stand_pose_[1];  // support_center.y();
//         ref_body_plan_(0, 2) = z_des_ + ref_ground_height_(0);
//         ref_body_plan_(0, 3) = 0;
//         ref_body_plan_(0, 4) = 0;
//         ref_body_plan_(0, 5) = stand_pose_[2];  // yaw
//         ref_body_plan_(0, 6) = cmd_vel_[0] * cos(current_state_[5]) -
//                                cmd_vel_[1] * sin(current_state_[5]);
//         ref_body_plan_(0, 7) = cmd_vel_[0] * sin(current_state_[5]) +
//                                cmd_vel_[1] * cos(current_state_[5]);
//         ref_body_plan_(0, 8) = cmd_vel_[2];
//         ref_body_plan_(0, 9) = cmd_vel_[3];
//         ref_body_plan_(0, 10) = cmd_vel_[4];
//         ref_body_plan_(0, 11) = cmd_vel_[5];

//         // Alternatively only adaptive pitch
//         // ref_body_plan_(0, 4) = local_footstep_planner_->getTerrainSlope(
//         //     current_state_(0), current_state_(1), current_state_(6),
//         //     current_state_(7));

//         // // Adaptive roll and pitch
//         // local_footstep_planner_->getTerrainSlope(
//         //     ref_body_plan_(0, 0), ref_body_plan_(0, 1), ref_body_plan_(0, 5),
//         //     ref_body_plan_(0, 3), ref_body_plan_(0, 4));

//         // 前向欧拉，获得全部的body plan
//         for (int i = 1; i < N_; i++) {
//             Eigen::VectorXd current_cmd_vel = cmd_vel_;

//             double yaw = ref_body_plan_(i - 1, 5);
//             current_cmd_vel[0] =
//                 cmd_vel_[0] * cos(yaw) - cmd_vel_[1] * sin(yaw);
//             current_cmd_vel[1] =
//                 cmd_vel_[0] * sin(yaw) + cmd_vel_[1] * cos(yaw);

//             for (int j = 0; j < 6; j++) {
//                 if (i == 1) {
//                     ref_body_plan_(i, j) =
//                         ref_body_plan_(i - 1, j) +
//                         current_cmd_vel[j] * first_element_duration_;
//                 } else {
//                     ref_body_plan_(i, j) =
//                         ref_body_plan_(i - 1, j) + current_cmd_vel[j] * dt_;
//                 }
//                 ref_body_plan_(i, j + 6) = (current_cmd_vel[j]);
//             }

//             // ref_ground_height_(i) = local_footstep_planner_->getTerrainHeight(
//             //     ref_body_plan_(i, 0), ref_body_plan_(i, 1));
//             // 只考虑平面
//             ref_ground_height_(i) = 0.0;
//             ref_body_plan_(i, 2) = z_des_ + ref_ground_height_(i);
//             // Alternatively only adaptive pitch
//             // ref_body_plan_(i, 4) = local_footstep_planner_->getTerrainSlope(
//             //     ref_body_plan_(i, 0), ref_body_plan_(i, 1), ref_body_plan_(i,
//             //     6), ref_body_plan_(i, 7));

//             // // Adaptive roll and pitch
//             // local_footstep_planner_->getTerrainSlope(
//             //     ref_body_plan_(i, 0), ref_body_plan_(i, 1),
//             //     ref_body_plan_(i, 5), ref_body_plan_(i, 3),
//             //     ref_body_plan_(i, 4));

//         }


//     } 
//     else { // 不使用遥控器的情况 Use global plan
//         for (int i = 0; i < N_; i++) {
//             // 如果水平线超过了参考轨迹，只需保持最后一个状态即可
//             if (i + current_plan_index_ > body_plan_msg_->plan_indices.back()) {
//                 ref_body_plan_.row(i) = quad_utils::bodyStateMsgToEigen(
//                     body_plan_msg_->states.back().body);
//                 if (i < N_) {
//                     ref_primitive_plan_(i) =
//                         body_plan_msg_->primitive_ids.back();
//                 }
//             } else {
//                 ref_body_plan_.row(i) = quad_utils::bodyStateMsgToEigen(
//                     body_plan_msg_->states[i + current_plan_index_].body);
//                 if (i < N_) {
//                     ref_primitive_plan_(i) =
//                         body_plan_msg_->primitive_ids[i + current_plan_index_];
//                 }
//             }
//             // ref_ground_height_(i) = local_footstep_planner_->getTerrainHeight(
//             //     ref_body_plan_(i, 0), ref_body_plan_(i, 1));
//             // 只考虑平面
//             ref_ground_height_(i) = 0.0;
//         }
//         // ref_ground_height_(0) = local_footstep_planner_->getTerrainHeight(
//         //     current_state_(0), current_state_(1));
//         // 只考虑平面
//         ref_ground_height_(0) = 0.0;
//         // Stand if the plan has been tracked
//         if ((current_state_ - ref_body_plan_.bottomRows(1).transpose())
//                 .norm() <= stand_pos_error_threshold_) {
//             control_mode_ = static_cast<int>(LocalPlannerMode::STAND);
//         }
//     } // endif

//     //----------------------------------------------------
//     // Update the body plan to use for foot planning
//     // 更新body_plan_，用于足端规划
//     int N_current_plan = body_plan_.rows();
//     if (N_current_plan < N_) {
//         // Cold start with reference plan
//         body_plan_.conservativeResize(N_, 12);

//         // Initialize with the current foot positions
//         // 使用当前的足位置进行初始化
//         for (int i = N_current_plan; i < N_; i++) {
//             body_plan_.row(i) = ref_body_plan_.row(i);
//             foot_positions_body_.row(i) = current_foot_positions_body_;
//             foot_positions_world_.row(i) = current_foot_positions_world_;
//         }
//     } else {
//         // Only shift the foot position if it's a solve for a new plan index
//         // 仅在为新的规划索引求解时才移动足端位置
//         if (plan_index_diff_ > 0) {
//             body_plan_.topRows(N_ - 1) = body_plan_.bottomRows(N_ - 1);
//             grf_plan_.topRows(N_ - 2) = grf_plan_.bottomRows(N_ - 2);

//             foot_positions_body_.topRows(N_ - 1) =
//                 foot_positions_body_.bottomRows(N_ - 1);
//             foot_positions_world_.topRows(N_ - 1) =
//                 foot_positions_world_.bottomRows(N_ - 1);
//         }
//     }

//     // Unwrap yaw to avoid discontinuity at -pi to pi 
//     // 避免偏航角 -pi 至 pi 处的不连续性
//     // (requires NLP constraint bounds beyond [-pi, pi])
//     unwrapYawReference();

//     // Initialize with current foot and body positions
//     body_plan_.row(0) = current_state_;
//     foot_positions_body_.row(0) = current_foot_positions_body_;
//     foot_positions_world_.row(0) = current_foot_positions_world_;

// }