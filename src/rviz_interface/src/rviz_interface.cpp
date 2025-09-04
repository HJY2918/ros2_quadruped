// ROS2-compatible version of RVizInterface constructor
#include <rviz_interface/rviz_interface.hpp>


RVizInterface::RVizInterface(rclcpp::Node::SharedPtr nh) 
{
  nh_ = nh;

  update_rate_ = 100.0;
  map_frame_ = "map";
  // tf_prefix_ = "";
  // Setup rviz_interface parameters
  front_left_color_ = {166,25,46};  // Red, a6192e
  back_left_color_ = {0,45,114};    // Blue, 002e72
  front_right_color_ = {0,132,61}; // Green, 00843d
  back_right_color_ = {242,169,0}; // Yellow, f2a900
  net_grf_color_ = {55,51,58};      // Black
  individual_grf_color_ = {45,31,38};      // Black

  double period = 0.36, dt = 0.03;
  orientation_subsample_interval_ = int(period / dt);
  

  // -------------------------------------Setup plan subs and pubs------------------------------
  // local_plan_sub_ = nh_->create_subscription<quad_msgs::msg::RobotPlan>("/local_planner/robot_plan", 1,
    // std::bind(&RVizInterface::robotPlanCallback, this, std::placeholders::_1)); 
  // global_plan_sub_ = node_->create_subscription<quad_msgs::msg::RobotPlan>(
  //     global_plan_topic, 1,
  //     [this](const quad_msgs::msg::RobotPlan::SharedPtr msg) {
  //       this->robotPlanCallback(msg, GLOBAL);
  //     });
  local_plan_sub_ = nh_->create_subscription<quad_msgs::msg::RobotPlan>("/local_planner/robot_plan", 1,
    [this](const quad_msgs::msg::RobotPlan::SharedPtr msg) {
        this->robotPlanCallback(msg, LOCAL);
      });
  local_plan_viz_pub_ = nh_->create_publisher<visualization_msgs::msg::Marker>("/local_plan_viz", 1); // 发布mpc窗口内规划的位置
  local_plan_ori_viz_pub_ = nh_->create_publisher<geometry_msgs::msg::PoseArray>("/local_plan_ori_viz", 1); // 发布mpc窗口内规划的姿态
  local_plan_grf_viz_pub_ = nh_->create_publisher<visualization_msgs::msg::MarkerArray>("/local_plan_grf_viz", 1); // 发布mpc窗口内规划的反作用力数组
  discrete_body_plan_viz_pub_ = nh_->create_publisher<visualization_msgs::msg::Marker>("/discrete_body_plan_viz", 1); // 没用
  
  grf_sub_ = nh_->create_subscription<quad_msgs::msg::GRFArray>("/leg_controller/grf_array", 1, 
    std::bind(&RVizInterface::grfCallback, this, std::placeholders::_1)); // 当前插值后得到的地面反作用力,转换后current_grf_viz_pub_
  current_grf_viz_pub_ = nh_->create_publisher<visualization_msgs::msg::MarkerArray>("/current_grf_viz", 1); // 发布当前插值后的期望的地面反作用力
  // ---------------------------------------------------------------------------------------------------------------

  // --------------------------------落脚点和多样条插值轨迹-------------------------------------------------------
  foot_plan_discrete_sub_ = nh_->create_subscription<quad_msgs::msg::MultiFootPlanDiscrete>("/local_planner/foot_plan_discrete", 1, 
    std::bind(&RVizInterface::footPlanDiscreteCallback, this, std::placeholders::_1));
  foot_plan_continuous_sub_ = nh_->create_subscription<quad_msgs::msg::MultiFootPlanContinuous>("/local_planner/foot_plan_continuous", 1,
    std::bind(&RVizInterface::footPlanContinuousCallback, this, std::placeholders::_1));
  
  foot_plan_discrete_viz_pub_ = nh_->create_publisher<visualization_msgs::msg::Marker>("/foot_plan_discrete_viz", 1); // 发布离散的足部规划
  foot_0_plan_continuous_viz_pub_ = nh_->create_publisher<nav_msgs::msg::Path>("/foot_0_plan_continuous_viz", 1); // 发布连续的足部规划
  foot_1_plan_continuous_viz_pub_ = nh_->create_publisher<nav_msgs::msg::Path>("/foot_1_plan_continuous_viz", 1);
  foot_2_plan_continuous_viz_pub_ = nh_->create_publisher<nav_msgs::msg::Path>("/foot_2_plan_continuous_viz", 1);
  foot_3_plan_continuous_viz_pub_ = nh_->create_publisher<nav_msgs::msg::Path>("/foot_3_plan_continuous_viz", 1);
  // ---------------------------------------------------------------------------------------------------------------
  
  // ---------------------------------------------状态跟踪subs&pubs------------------------------------------------------
  // state_estimate_sub_ = nh_->create_subscription<quad_msgs::msg::RobotState>("/leg_controller/robot_state_topic", 1, 
  //   std::bind(&RVizInterface::robotStateEstimateCallback, this, std::placeholders::_1)); // 估计的机器人状态，看成是真值
  state_estimate_sub_ = nh_->create_subscription<quad_msgs::msg::RobotState>(
      "/leg_controller/robot_state_topic", 1,
      [this](const quad_msgs::msg::RobotState::SharedPtr msg) {
        this->robotStateCallback(msg, ESTIMATE);
      });
  state_estimate_trace_pub_ = nh_->create_publisher<visualization_msgs::msg::Marker>("/state_estimate_trace", 1); // 发布估计的实际机器人状态轨迹
  estimate_joint_states_viz_pub_ = nh_->create_publisher<sensor_msgs::msg::JointState>("/visualization/estimate_joint_states", 1); // 发布估计的关节状态
  // trajectory_state_sub_ = nh_->create_subscription<quad_msgs::msg::RobotState>("/leg_controller/trajectry_robot_state", 1, 
  // std::bind(&RVizInterface::robotStateTrajectoryCallback, this, std::placeholders::_1)); // 规划的机器人状态
  trajectory_state_sub_ = nh_->create_subscription<quad_msgs::msg::RobotState>(
          "/leg_controller/trajectry_robot_state", 1,
          [this](const quad_msgs::msg::RobotState::SharedPtr msg) {
            this->robotStateCallback(msg, TRAJECTORY);
          });
  // trajectory_state_sub_ = nh_->create_subscription<quad_msgs::msg::RobotState>(
  //         "/local_planner/reference_state", 1,
  //         [this](const quad_msgs::msg::RobotState::SharedPtr msg) {
  //           this->robotStateCallback(msg, TRAJECTORY);
  //         });
  // 发布期望的机器人状态轨迹,键盘控制下发布的是插值的参考轨迹，global planner则发布全局轨迹
  trajectory_state_trace_pub_ = nh_->create_publisher<visualization_msgs::msg::Marker>("/trajectory_state_trace", 1); 
  trajectory_joint_states_viz_pub_ = nh_->create_publisher<sensor_msgs::msg::JointState>("/visualization/trajectory_joint_states", 1); // 发布期望的关节状态

  // --------------------------------------------------------------------------------------------------
  

  // ---------------------------------------------------------------------------------------------------------------------------
   // 初始化 TransformBroadcaster
  estimate_base_tf_br_ = std::make_shared<tf2_ros::TransformBroadcaster>(nh_);
  trajectory_base_tf_br_ = std::make_shared<tf2_ros::TransformBroadcaster>(nh_);

  // Initialize Path message to visualize body plan
  state_estimate_trace_msg_.action = visualization_msgs::msg::Marker::ADD;
  state_estimate_trace_msg_.pose.orientation.w = 1;
  state_estimate_trace_msg_.type = visualization_msgs::msg::Marker::LINE_STRIP;
  state_estimate_trace_msg_.scale.x = 0.02;
  state_estimate_trace_msg_.header.frame_id = map_frame_;
  geometry_msgs::msg::Point dummy_point;
  state_estimate_trace_msg_.points.push_back(dummy_point);
  // ground_truth_state_trace_msg_ = state_estimate_trace_msg_;
  trajectory_state_trace_msg_ = state_estimate_trace_msg_;

  // Define visual properties for traces
  state_estimate_trace_msg_.id = 5;
  state_estimate_trace_msg_.color.a = 1.0;
  state_estimate_trace_msg_.color.r = static_cast<float>(front_left_color_[0]) / 255.0;
  state_estimate_trace_msg_.color.g = static_cast<float>(front_left_color_[1]) / 255.0;
  state_estimate_trace_msg_.color.b = static_cast<float>(front_left_color_[2]) / 255.0;

  // ground_truth_state_trace_msg_.id = 6;
  // ground_truth_state_trace_msg_.color.a = 1.0;
  // ground_truth_state_trace_msg_.color.r = static_cast<float>(back_left_color_[0]) / 255.0;
  // ground_truth_state_trace_msg_.color.g = static_cast<float>(back_left_color_[1]) / 255.0;
  // ground_truth_state_trace_msg_.color.b = static_cast<float>(back_left_color_[2]) / 255.0;

  trajectory_state_trace_msg_.id = 7;
  trajectory_state_trace_msg_.color.a = 1.0;
  trajectory_state_trace_msg_.color.r = static_cast<float>(front_right_color_[0]) / 255.0;
  trajectory_state_trace_msg_.color.g = static_cast<float>(front_right_color_[1]) / 255.0;
  trajectory_state_trace_msg_.color.b = static_cast<float>(front_right_color_[2]) / 255.0;

  
}

void RVizInterface::spin() {
  rclcpp::Rate rate(update_rate_);
  while (rclcpp::ok()) {
    rclcpp::spin_some(nh_);
    rate.sleep();
  }
}


// void RVizInterface::robotPlanCallback(const quad_msgs::msg::RobotPlan::SharedPtr msg)

void RVizInterface::robotPlanCallback(
    const quad_msgs::msg::RobotPlan::SharedPtr msg, const int pub_id)
{
    // const int pub_id = LOCAL;
  // Initialize Path message to visualize body plan
    visualization_msgs::msg::Marker body_plan_viz;
    body_plan_viz.header = msg->header;
    body_plan_viz.action = visualization_msgs::msg::Marker::ADD;
    body_plan_viz.pose.orientation.w = 1;
    body_plan_viz.id = 5;
    body_plan_viz.type = visualization_msgs::msg::Marker::LINE_STRIP;
    body_plan_viz.scale.x = 0.03;

    // Construct PoseArray for body plan orientation
    geometry_msgs::msg::PoseArray body_plan_ori_viz;
    body_plan_ori_viz.header = msg->header;

    // Loop through the BodyPlan message to get the state info
    int length = msg->states.size();
    for (int i = 0; i < length; i++) 
    {
      // Load in the pose data directly from the Odometry message
      geometry_msgs::msg::PoseStamped pose_stamped;
      pose_stamped.header = msg->states[i].header;
      pose_stamped.pose = msg->states[i].body.pose;

      std_msgs::msg::ColorRGBA color;
      color.a = 1;
      if (pub_id == LOCAL) 
      {
        color.g = 1.0;
      } else 
      {
        if (msg->primitive_ids[i] == FLIGHT) 
        {
          color.r = static_cast<float>(back_left_color_[0]) / 255.0;
          color.g = static_cast<float>(back_left_color_[1]) / 255.0;
          color.b = static_cast<float>(back_left_color_[2]) / 255.0;
        } else if (msg->primitive_ids[i] == LEAP_STANCE ||
                   msg->primitive_ids[i] == LAND_STANCE)
        {
          color.r = static_cast<float>(front_right_color_[0]) / 255.0;
          color.g = static_cast<float>(front_right_color_[1]) / 255.0;
          color.b = static_cast<float>(front_right_color_[2]) / 255.0;
        } else if (msg->primitive_ids[i] == CONNECT)
        {
          color.r = static_cast<float>(front_left_color_[0]) / 255.0;
          color.g = static_cast<float>(front_left_color_[1]) / 255.0;
          color.b = static_cast<float>(front_left_color_[2]) / 255.0;
        } else
        {
          RCLCPP_WARN_THROTTLE(nh_->get_logger(), *nh_->get_clock(), 1000,
                             "Invalid primitive ID received in RViz interface");
        }
      }


      // Add the pose to the body plan visualization message
      body_plan_viz.colors.push_back(color);
      body_plan_viz.points.push_back(msg->states[i].body.pose.position);

      // Add poses to the orientation message
      if (i % orientation_subsample_interval_ == 0) 
      {
        body_plan_ori_viz.poses.push_back(pose_stamped.pose);
      }
    }

    // Publish the full path
    if (pub_id == GLOBAL) {
      // global_plan_viz_pub_->publish(body_plan_viz);
    } else if (pub_id == LOCAL) {
      local_plan_viz_pub_->publish(body_plan_viz);
      local_plan_ori_viz_pub_->publish(body_plan_ori_viz);
    }

    // Construct MarkerArray and Marker message for GRFs
    visualization_msgs::msg::MarkerArray grfs_viz_msg;
    visualization_msgs::msg::Marker marker;

    // Initialize the headers and types
    marker.header = msg->header;
    marker.type = visualization_msgs::msg::Marker::ARROW;

    // Define the shape of the discrete states
    double arrow_diameter = 0.01;
    marker.scale.x = arrow_diameter;
    marker.scale.y = 4 * arrow_diameter;
    marker.color.g = 0.733f;
    marker.pose.orientation.w = 1.0;

    for (int i = 0; i < length; i++) {
      for (int j = 0; j < msg->grfs[i].vectors.size(); j++) {
        // Reset the marker message
        marker.points.clear();
        marker.color.a = 1.0;
        marker.id = i * msg->grfs[i].vectors.size() + j;

        if (msg->grfs[i].vectors.size() > 1) {
          marker.color.r = static_cast<float>(individual_grf_color_[0]) / 255.0;
          marker.color.g = static_cast<float>(individual_grf_color_[1]) / 255.0;
          marker.color.b = static_cast<float>(individual_grf_color_[2]) / 255.0;
        } else {
          marker.color.r = static_cast<float>(net_grf_color_[0]) / 255.0;
          marker.color.g = static_cast<float>(net_grf_color_[1]) / 255.0;
          marker.color.b = static_cast<float>(net_grf_color_[2]) / 255.0;
        }

        // Define point messages for the base and tip of each GRF arrow
        geometry_msgs::msg::Point p_base, p_tip;
        p_base = msg->grfs[i].points[j];

        // Define the endpoint of the GRF arrow
        double grf_length_scale = 0.002;
        p_tip.x = p_base.x + grf_length_scale * msg->grfs[i].vectors[j].x;
        p_tip.y = p_base.y + grf_length_scale * msg->grfs[i].vectors[j].y;
        p_tip.z = p_base.z + grf_length_scale * msg->grfs[i].vectors[j].z;

        // if GRF = 0, set alpha to zero
        if (!msg->grfs[i].contact_states[j]) {
          marker.color.a = 0.0;
        }

        // Add the points to the marker and add the marker to the array
        marker.points.push_back(p_base);
        marker.points.push_back(p_tip);
        grfs_viz_msg.markers.push_back(marker);
      }
    }

    // Publish grfs
    if (pub_id == GLOBAL) {
      // global_plan_grf_viz_pub_->publish(grfs_viz_msg);
    } else if (pub_id == LOCAL) {
      local_plan_grf_viz_pub_->publish(grfs_viz_msg);
    }
}

void RVizInterface::grfCallback(const quad_msgs::msg::GRFArray::SharedPtr msg)
{
  if (msg->vectors.empty()) {
      return;
    }

    // Construct MarkerArray and Marker message for GRFs
    visualization_msgs::msg::MarkerArray grfs_viz_msg;
    visualization_msgs::msg::Marker marker;

    // Initialize the headers and types
    marker.header = msg->header;
    marker.type = visualization_msgs::msg::Marker::ARROW;

    // Define the shape of the discrete states
    double arrow_diameter = 0.01;
    marker.scale.x = arrow_diameter;
    marker.scale.y = 4 * arrow_diameter;
    marker.color.g = 0.733f;
    marker.pose.orientation.w = 1.0;

    for (size_t i = 0; i < msg->vectors.size(); ++i) {
      // Reset the marker message
      marker.points.clear();
      marker.color.a = 1.0;
      marker.id = static_cast<int>(i);

      marker.color.r = static_cast<float>(individual_grf_color_[0]) / 255.0;
      marker.color.g = static_cast<float>(individual_grf_color_[1]) / 255.0;
      marker.color.b = static_cast<float>(individual_grf_color_[2]) / 255.0;

      // Define point messages for the base and tip of each GRF arrow
      geometry_msgs::msg::Point p_base, p_tip;
      p_base = msg->points[i];

      // Define the endpoint of the GRF arrow
      double grf_length_scale = 0.002;
      p_tip.x = p_base.x + grf_length_scale * msg->vectors[i].x;
      p_tip.y = p_base.y + grf_length_scale * msg->vectors[i].y;
      p_tip.z = p_base.z + grf_length_scale * msg->vectors[i].z;

      // If GRF = 0, set alpha to zero
      if (!msg->contact_states[i]) {
        marker.color.a = 0.0;
      }

      // Add the points to the marker and add the marker to the array
      marker.points.push_back(p_base);
      marker.points.push_back(p_tip);
      grfs_viz_msg.markers.push_back(marker);
    }

    // Publish the GRF markers
    current_grf_viz_pub_->publish(grfs_viz_msg);
}

void RVizInterface::discreteBodyPlanCallback(const quad_msgs::msg::RobotPlan::SharedPtr msg)
{
  // Construct Marker message
    visualization_msgs::msg::Marker discrete_body_plan;

    // Initialize the headers and types
    discrete_body_plan.header = msg->header;
    discrete_body_plan.id = 0;
    discrete_body_plan.type = visualization_msgs::msg::Marker::POINTS;

    // Define the shape of the discrete states
    double scale = 0.2;
    discrete_body_plan.scale.x = scale;
    discrete_body_plan.scale.y = scale;
    discrete_body_plan.color.r = 0.733f;
    discrete_body_plan.color.a = 1.0;

    // Loop through the discrete states
    int length = msg->states.size();
    for (int i = 0; i < length; i++) {
      geometry_msgs::msg::Point p;
      p.x = msg->states[i].body.pose.position.x;
      p.y = msg->states[i].body.pose.position.y;
      p.z = msg->states[i].body.pose.position.z;
      discrete_body_plan.points.push_back(p);
    }

    // Publish the discrete body plan
    discrete_body_plan_viz_pub_->publish(discrete_body_plan);
}

void RVizInterface::footPlanDiscreteCallback(const quad_msgs::msg::MultiFootPlanDiscrete::SharedPtr msg)
{
  // Initialize Marker message to visualize footstep plan as points
    visualization_msgs::msg::Marker points;
    points.header = msg->header;
    points.action = visualization_msgs::msg::Marker::ADD;
    points.pose.orientation.w = 1.0;
    points.id = 0;
    points.type = visualization_msgs::msg::Marker::SPHERE_LIST;

    // POINTS markers use x and y scale for width/height respectively
    points.scale.x = 0.05;
    points.scale.y = 0.05;
    points.scale.z = 0.05;

    // Loop through each foot
    int num_feet = msg->feet.size();
    for (int i = 0; i < num_feet; ++i) {
      // Loop through footstep in the plan
      int num_steps = msg->feet[i].footholds.size();
      for (int j = 0; j < num_steps; ++j) {
        // Create point message from FootstepPlan message, adjust height
        geometry_msgs::msg::Point p;
        p.x = msg->feet[i].footholds[j].position.x;
        p.y = msg->feet[i].footholds[j].position.y;
        p.z = msg->feet[i].footholds[j].position.z;

        // Set the color of each marker (green for front, blue for back)
        std_msgs::msg::ColorRGBA color;
        color.a = 1.0;
        if (i == 0) {
          color.r = static_cast<float>(front_left_color_[0]) / 255.0;
          color.g = static_cast<float>(front_left_color_[1]) / 255.0;
          color.b = static_cast<float>(front_left_color_[2]) / 255.0;
        } else if (i == 1) {
          color.r = static_cast<float>(back_left_color_[0]) / 255.0;
          color.g = static_cast<float>(back_left_color_[1]) / 255.0;
          color.b = static_cast<float>(back_left_color_[2]) / 255.0;
        } else if (i == 2) {
          color.r = static_cast<float>(front_right_color_[0]) / 255.0;
          color.g = static_cast<float>(front_right_color_[1]) / 255.0;
          color.b = static_cast<float>(front_right_color_[2]) / 255.0;
        } else if (i == 3) {
          color.r = static_cast<float>(back_right_color_[0]) / 255.0;
          color.g = static_cast<float>(back_right_color_[1]) / 255.0;
          color.b = static_cast<float>(back_right_color_[2]) / 255.0;
        }

        // Add to the Marker message
        points.colors.push_back(color);
        points.points.push_back(p);
      }
    }

    // Publish the full marker array
    foot_plan_discrete_viz_pub_->publish(points);
}

void RVizInterface::footPlanContinuousCallback(const quad_msgs::msg::MultiFootPlanContinuous::SharedPtr msg)
{
    std::vector<nav_msgs::msg::Path> foot_paths;
    foot_paths.resize(4);

    // Loop through the feet
    for (size_t j = 0; j < msg->states[0].feet.size(); ++j) {
      foot_paths[j].header.frame_id = map_frame_;  // Assume map_frame_ is set elsewhere

      // Loop through the footstep states
      for (size_t i = 0; i < msg->states.size(); ++i) {
        geometry_msgs::msg::PoseStamped foot;
        foot.pose.position.x = msg->states[i].feet[j].position.x;
        foot.pose.position.y = msg->states[i].feet[j].position.y;
        foot.pose.position.z = msg->states[i].feet[j].position.z;

        foot_paths[j].poses.push_back(foot);
      }
    }

    // Publish the foot paths
    foot_0_plan_continuous_viz_pub_->publish(foot_paths[0]);
    foot_1_plan_continuous_viz_pub_->publish(foot_paths[1]);
    foot_2_plan_continuous_viz_pub_->publish(foot_paths[2]);
    foot_3_plan_continuous_viz_pub_->publish(foot_paths[3]);
}

void RVizInterface::robotStateCallback(
    const quad_msgs::msg::RobotState::SharedPtr msg, const int pub_id) {
  // Make a transform message for the body, populate with state estimate data
    geometry_msgs::msg::TransformStamped transformStamped;
    transformStamped.header = msg->header;
    transformStamped.header.stamp = rclcpp::Clock(RCL_ROS_TIME).now();
    transformStamped.header.frame_id = map_frame_;
    transformStamped.transform.translation.x = msg->body.pose.position.x;
    transformStamped.transform.translation.y = msg->body.pose.position.y;
    transformStamped.transform.translation.z = msg->body.pose.position.z;
    transformStamped.transform.rotation = msg->body.pose.orientation;

    // Copy the joint portion of the state estimate message to a new message
    sensor_msgs::msg::JointState joint_msg = msg->joints;

    // Set the header to the main header of the state estimate message and publish
    joint_msg.header = msg->header;
    joint_msg.header.stamp = rclcpp::Clock(RCL_ROS_TIME).now();

    Eigen::Vector3d current_pos, last_pos;
    quad_utils::pointMsgToEigen(msg->body.pose.position, current_pos);

    if (pub_id == ESTIMATE) {
      // transformStamped.child_frame_id = tf_prefix_ + "_estimate/body";
      transformStamped.child_frame_id = "base";

      estimate_base_tf_br_->sendTransform(transformStamped);
      estimate_joint_states_viz_pub_->publish(joint_msg); // 注释掉，不发布关节状态, 已经由joint_broadcast发布

      quad_utils::pointMsgToEigen(state_estimate_trace_msg_.points.back(), last_pos);

      // Erase trace if state displacement exceeds threshold, otherwise show
      if ((current_pos - last_pos).norm() >= trace_reset_threshold_) {
        state_estimate_trace_msg_.action = visualization_msgs::msg::Marker::DELETEALL;
        state_estimate_trace_msg_.points.clear();
      } else {
        state_estimate_trace_msg_.action = visualization_msgs::msg::Marker::ADD;
      }
      //  RCLCPP_INFO(nh_->get_logger(), "Current pos: %f, %f, %f", current_pos.x(), current_pos.y(), current_pos.z());
      state_estimate_trace_msg_.points.push_back(msg->body.pose.position);
      state_estimate_trace_msg_.header.stamp = joint_msg.header.stamp;
      state_estimate_trace_pub_->publish(state_estimate_trace_msg_);
    } else if (pub_id == TRAJECTORY) {
      transformStamped.child_frame_id = "go2_trajectory/base"; //不能用大写字母
      // transformStamped.child_frame_id = "base";
      trajectory_base_tf_br_->sendTransform(transformStamped);
      trajectory_joint_states_viz_pub_->publish(joint_msg);

      quad_utils::pointMsgToEigen(trajectory_state_trace_msg_.points.back(), last_pos);

      // Erase trace if state displacement exceeds threshold, otherwise show
      if ((current_pos - last_pos).norm() >= trace_reset_threshold_) {
        trajectory_state_trace_msg_.action = visualization_msgs::msg::Marker::DELETEALL;
        trajectory_state_trace_msg_.points.clear();
      } else {
        trajectory_state_trace_msg_.action = visualization_msgs::msg::Marker::ADD;
      }

      trajectory_state_trace_msg_.points.push_back(msg->body.pose.position);
      trajectory_state_trace_msg_.header.stamp = joint_msg.header.stamp;
      trajectory_state_trace_pub_->publish(trajectory_state_trace_msg_);  
    } else {
      RCLCPP_WARN_THROTTLE(
          nh_->get_logger(), *nh_->get_clock(), 1000,
          "Invalid publisher id, not publishing robot state to rviz");
    }
}
