#include "quad_utils/ros2tools/ros2_utils.hpp"

namespace quad_utils {

void eigenToVector(const Eigen::VectorXd &eigen_vec, std::vector<double> &vec) {
  vec.resize(eigen_vec.size());
  for (int i = 0; i < eigen_vec.size(); i++) {
    vec[i] = eigen_vec(i);
  }
}

void vectorToEigen(const std::vector<double> &vec, Eigen::VectorXd &eigen_vec) {
  eigen_vec.resize(vec.size());
  for (int i = 0; i < vec.size(); i++) {
    eigen_vec(i) = vec[i];
  }
}

void vector3MsgToEigen(const geometry_msgs::msg::Vector3 &vec,
                       Eigen::Vector3d &eigen_vec) {
  eigen_vec.x() = vec.x;
  eigen_vec.y() = vec.y;
  eigen_vec.z() = vec.z;
}

void Eigen3ToVector3Msg(const Eigen::Vector3d &eigen_vec,
                        geometry_msgs::msg::Vector3 &vec) {
  vec.x = eigen_vec.x();
  vec.y = eigen_vec.y();
  vec.z = eigen_vec.z();
}

void pointMsgToEigen(const geometry_msgs::msg::Point &vec,
                     Eigen::Vector3d &eigen_vec) {
  eigen_vec.x() = vec.x;
  eigen_vec.y() = vec.y;
  eigen_vec.z() = vec.z;
}

void Eigen3ToPointMsg(const Eigen::Vector3d &eigen_vec,
                      geometry_msgs::msg::Point &vec) {
  vec.x = eigen_vec.x();
  vec.y = eigen_vec.y();
  vec.z = eigen_vec.z();
}


// --------------------------------------------------------------
// --------------------------------------------------------------
void ikRobotState(quad_utils::QUADKD &kinematics,
                  const quad_msgs::msg::BodyState &body_state,
                  const quad_msgs::msg::MultiFootState &multi_foot_state,
                  sensor_msgs::msg::JointState &joint_state) {
  joint_state.header = multi_foot_state.header;
  // If this message is empty set the joint names
  if (joint_state.name.empty()) {
      joint_state.name = {
          "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
          "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
          "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
          "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint"};
  }
  joint_state.position.clear();
  joint_state.velocity.clear();
  joint_state.effort.clear();
  for (int i = 0; i < multi_foot_state.feet.size(); i++) {
    // Get foot position data
    Eigen::Vector3d foot_pos;
    foot_pos[0] = multi_foot_state.feet[i].position.x;
    foot_pos[1] = multi_foot_state.feet[i].position.y;
    foot_pos[2] = multi_foot_state.feet[i].position.z;

    // Get corresponding body plan data
    Eigen::Vector3d body_pos = {body_state.pose.position.x,
                                body_state.pose.position.y,
                                body_state.pose.position.z};
    tf2::Quaternion quat;
    tf2::convert(body_state.pose.orientation, quat);
    tf2::Matrix3x3 m(quat);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);
    Eigen::Vector3d body_rpy = {roll, pitch, yaw};

    // Compute IK to get joint data
    Eigen::Vector3d leg_joint_state;
    kinematics.worldToFootIK_WorldFrame(i, body_pos, body_rpy, foot_pos, 
                                             leg_joint_state);

    // Add to the joint state vector
    joint_state.position.push_back(leg_joint_state[0]);
    joint_state.position.push_back(leg_joint_state[1]);
    joint_state.position.push_back(leg_joint_state[2]);

    joint_state.effort.push_back(0.0);
    joint_state.effort.push_back(0.0);
    joint_state.effort.push_back(0.0);
  }

  // RCLCPP_INFO(rclcpp::get_logger("ikRobotState"), "IK computed1");
  // Declare state data as Eigen vectors
  Eigen::VectorXd ref_body_state(12), ref_foot_positions(12),
      ref_foot_velocities(12);

  // Load state data
  ref_body_state = quad_utils::bodyStateMsgToEigen(body_state);
  quad_utils::multiFootStateMsgToEigen(multi_foot_state, ref_foot_positions,
                                       ref_foot_velocities);

  // Define vectors for joint positions and velocities
  Eigen::VectorXd joint_positions(12), joint_velocities(12);

  // Load joint positions
  quad_utils::vectorToEigen(joint_state.position, joint_positions);

  // Define vectors for state positions
  VecM<double, 19> q_data; // Pinocchio state vector

  // RCLCPP_INFO(rclcpp::get_logger("ikRobotState"), "IK computed2");
  q_data << body_state.pose.position.x,  body_state.pose.position.y, body_state.pose.position.z,
     body_state.pose.orientation.x, body_state.pose.orientation.y, body_state.pose.orientation.z, body_state.pose.orientation.w,
     joint_state.position[0], joint_state.position[1], joint_state.position[2], joint_state.position[3], 
     joint_state.position[4], joint_state.position[5], 
     joint_state.position[6], joint_state.position[7], 
     joint_state.position[8], joint_state.position[9], 
     joint_state.position[10], joint_state.position[11];

  // RCLCPP_INFO(rclcpp::get_logger("ikRobotState"), "IK computed3");
  // Compute jacobian
  Eigen::MatrixXd jacobian = Eigen::MatrixXd::Zero(12, 18);
  kinematics.get_footJacobiansBodyAngVel(jacobian, q_data);

  // Compute joint velocities
  joint_velocities = jacobian.rightCols(12).colPivHouseholderQr().solve(
      ref_foot_velocities - jacobian.leftCols(6) * ref_body_state.tail(6));
        
  // Populate joint velocities message
  for (int i = 0; i < 12; ++i) {
      joint_state.velocity.push_back(joint_velocities(i));
  }
  // RCLCPP_INFO(rclcpp::get_logger("ikRobotState"), "IK computed4");
}

void ikRobotState(quad_utils::QUADKD &kinematics,
                  quad_msgs::msg::RobotState &state) {
  ikRobotState(kinematics, state.body, state.feet, state.joints);
}

void fkRobotState(quad_utils::QUADKD &kinematics,
                  const quad_msgs::msg::BodyState &body_state,
                  const sensor_msgs::msg::JointState &joint_state,
                  quad_msgs::msg::MultiFootState &multi_foot_state) {
  multi_foot_state.header = joint_state.header;
  // If this message is empty set the joint names

  int num_feet = 4;
  multi_foot_state.feet.resize(num_feet);

  VecM<double, 37> x;
  x << body_state.pose.position.x,  body_state.pose.position.y, body_state.pose.position.z,
     body_state.pose.orientation.x, body_state.pose.orientation.y, body_state.pose.orientation.z, body_state.pose.orientation.w,
     joint_state.position[0], joint_state.position[1], joint_state.position[2], joint_state.position[3],
     joint_state.position[4], joint_state.position[5], joint_state.position[6], joint_state.position[7],
     joint_state.position[8], joint_state.position[9], joint_state.position[10], joint_state.position[11],
     body_state.twist.linear.x, body_state.twist.linear.y, body_state.twist.linear.z,
     body_state.twist.angular.x, body_state.twist.angular.y, body_state.twist.angular.z,
     joint_state.velocity[0], joint_state.velocity[1], joint_state.velocity[2], joint_state.velocity[3], 
     joint_state.velocity[4], joint_state.velocity[5], 
     joint_state.velocity[6], joint_state.velocity[7], 
     joint_state.velocity[8], joint_state.velocity[9], 
     joint_state.velocity[10], joint_state.velocity[11];

  Vec3<double> foot_pos[4];
  kinematics.get_footPositions(foot_pos, x);

  for (int i = 0; i < multi_foot_state.feet.size(); i++) {
    // Add to the foot position vector
    multi_foot_state.feet[i].position.x = foot_pos[i][0];
    multi_foot_state.feet[i].position.y = foot_pos[i][1];
    multi_foot_state.feet[i].position.z = foot_pos[i][2];
    multi_foot_state.feet[i].header = multi_foot_state.header;
  }

  Vec3<double> foot_vel[4];
  kinematics.get_foot2BVelocities(foot_vel, x);

  // Populate foot velocities message
  for (int i = 0; i < multi_foot_state.feet.size(); ++i) {
    multi_foot_state.feet[i].velocity.x = foot_vel[i][0];
    multi_foot_state.feet[i].velocity.y = foot_vel[i][1];
    multi_foot_state.feet[i].velocity.z = foot_vel[i][2];
  }
}

void fkRobotState(quad_utils::QUADKD &kinematics,
                  quad_msgs::msg::RobotState &state) {
  fkRobotState(kinematics, state.body, state.joints, state.feet);
}


// --------------------------------------------------------------
// Eigen::VectorXd RobotStateMsgToPinocchioState_q(const quad_msgs::msg::RobotState &state_msg){
//   Eigen::VectorXd state = Eigen::VectorXd::Zero(19);
//   state << state_msg.body.pose.position.x,  state_msg.body.pose.position.y, state_msg.body.pose.position.z,
//      state_msg.body.pose.orientation.x, state_msg.body.pose.orientation.y, state_msg.body.pose.orientation.z, state_msg.body.pose.orientation.w,
//      state_msg.joints.position[0], state_msg.joints.position[1], state_msg.joints.position[2], state_msg.joints.position[3], 
//      state_msg.joints.position[4], state_msg.joints.position[5], 
//      state_msg.joints.position[6], state_msg.joints.position[7], 
//      state_msg.joints.position[8], state_msg.joints.position[9], 
//      state_msg.joints.position[10], state_msg.joints.position[11];
//   return state;
// }

Eigen::VectorXd RobotStateMsgToPinocchioState(const quad_msgs::msg::RobotState &state_msg){
  Eigen::VectorXd state = Eigen::VectorXd::Zero(37);
  state << state_msg.body.pose.position.x,  state_msg.body.pose.position.y, state_msg.body.pose.position.z,
     state_msg.body.pose.orientation.x, state_msg.body.pose.orientation.y, state_msg.body.pose.orientation.z, state_msg.body.pose.orientation.w,
     state_msg.joints.position[0], state_msg.joints.position[1], state_msg.joints.position[2], state_msg.joints.position[3], 
     state_msg.joints.position[4], state_msg.joints.position[5], 
     state_msg.joints.position[6], state_msg.joints.position[7], 
     state_msg.joints.position[8], state_msg.joints.position[9], 
     state_msg.joints.position[10], state_msg.joints.position[11], 
     state_msg.body.twist.linear.x, state_msg.body.twist.linear.y, state_msg.body.twist.linear.z,
     state_msg.body.twist.angular.x, state_msg.body.twist.angular.y, state_msg.body.twist.angular.z,
     state_msg.joints.velocity[0], state_msg.joints.velocity[1], state_msg.joints.velocity[2], state_msg.joints.velocity[3], 
     state_msg.joints.velocity[4], state_msg.joints.velocity[5], 
     state_msg.joints.velocity[6], state_msg.joints.velocity[7], 
     state_msg.joints.velocity[8], state_msg.joints.velocity[9], 
     state_msg.joints.velocity[10], state_msg.joints.velocity[11];
  return state;
}


quad_msgs::msg::BodyState eigenToBodyStateMsg(const Eigen::VectorXd &state) {
  quad_msgs::msg::BodyState state_msg;

  // Transform from RPY to quat msg
  tf2::Quaternion quat_tf;
  geometry_msgs::msg::Quaternion quat_msg;
  quat_tf.setRPY(state[3], state[4], state[5]);
  quat_msg = tf2::toMsg(quat_tf);

  // Load the data into the message
  state_msg.pose.position.x = state[0];
  state_msg.pose.position.y = state[1];
  state_msg.pose.position.z = state[2];
  state_msg.pose.orientation = quat_msg;

  state_msg.twist.linear.x = state[6];
  state_msg.twist.linear.y = state[7];
  state_msg.twist.linear.z = state[8];
  state_msg.twist.angular.x = state[9];
  state_msg.twist.angular.y = state[10];
  state_msg.twist.angular.z = state[11];

  return state_msg;
}

Eigen::VectorXd bodyStateMsgToEigen(const quad_msgs::msg::BodyState &body) {
  Eigen::VectorXd state = Eigen::VectorXd::Zero(12);

  // Position
  state(0) = body.pose.position.x;
  state(1) = body.pose.position.y;
  state(2) = body.pose.position.z;

  // Orientation
  tf2::Quaternion quat;
  tf2::convert(body.pose.orientation, quat);
  double r, p, y;
  tf2::Matrix3x3 m(quat);
  m.getRPY(r, p, y);
  state(3) = r;
  state(4) = p;
  state(5) = y;

  // Linear Velocity
  state(6) = body.twist.linear.x;
  state(7) = body.twist.linear.y;
  state(8) = body.twist.linear.z;

  // Angular Velocity
  state(9) = body.twist.angular.x;
  state(10) = body.twist.angular.y;
  state(11) = body.twist.angular.z;

  return state;
}

void eigenToGRFArrayMsg(const Eigen::VectorXd &grf_array,
                        const quad_msgs::msg::MultiFootState &multi_foot_state_msg,
                        quad_msgs::msg::GRFArray &grf_msg) {
  grf_msg.vectors.clear();
  grf_msg.points.clear();
  grf_msg.contact_states.clear();

  for (int i = 0; i < multi_foot_state_msg.feet.size(); i++) {
    Eigen::Vector3d grf = grf_array.segment<3>(3 * i);

    geometry_msgs::msg::Vector3 vector_msg;
    vector_msg.x = grf[0];
    vector_msg.y = grf[1];
    vector_msg.z = grf[2];
    geometry_msgs::msg::Point point_msg;
    point_msg.x = multi_foot_state_msg.feet[i].position.x;
    point_msg.y = multi_foot_state_msg.feet[i].position.y;
    point_msg.z = multi_foot_state_msg.feet[i].position.z;

    grf_msg.vectors.push_back(vector_msg);
    grf_msg.points.push_back(point_msg);

    bool contact_state = (grf.norm() >= 1e-6);
    grf_msg.contact_states.push_back(contact_state);
  }
}

Eigen::VectorXd grfArrayMsgToEigen(const quad_msgs::msg::GRFArray &grf_array_msg_) {
  Eigen::VectorXd grf_array(3 * grf_array_msg_.vectors.size());

  for (int i = 0; i < grf_array_msg_.vectors.size(); i++) {
    grf_array(3 * i) = grf_array_msg_.vectors[i].x;
    grf_array(3 * i + 1) = grf_array_msg_.vectors[i].y;
    grf_array(3 * i + 2) = grf_array_msg_.vectors[i].z;
  }

  return grf_array;
}

void footStateMsgToEigen(const quad_msgs::msg::FootState &foot_state_msg,
                         Eigen::Vector3d &foot_position) {
  foot_position[0] = foot_state_msg.position.x;
  foot_position[1] = foot_state_msg.position.y;
  foot_position[2] = foot_state_msg.position.z;
}

void multiFootStateMsgToEigen(
    const quad_msgs::msg::MultiFootState &multi_foot_state_msg,
    Eigen::VectorXd &foot_positions) {
  for (int i = 0; i < multi_foot_state_msg.feet.size(); i++) {
    foot_positions[3 * i] = multi_foot_state_msg.feet[i].position.x;
    foot_positions[3 * i + 1] = multi_foot_state_msg.feet[i].position.y;
    foot_positions[3 * i + 2] = multi_foot_state_msg.feet[i].position.z;
  }
}

void multiFootStateMsgToEigen(
    const quad_msgs::msg::MultiFootState &multi_foot_state_msg,
    Eigen::VectorXd &foot_positions, Eigen::VectorXd &foot_velocities,
    Eigen::VectorXd &foot_acceleration) {
      // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "multi_foot_state_msg.feet.size() = %d", multi_foot_state_msg.feet.size());
  multiFootStateMsgToEigen(multi_foot_state_msg, foot_positions,
                           foot_velocities);

  for (int i = 0; i < multi_foot_state_msg.feet.size(); i++) {
    foot_acceleration[3 * i] = multi_foot_state_msg.feet[i].acceleration.x;
    foot_acceleration[3 * i + 1] = multi_foot_state_msg.feet[i].acceleration.y;
    foot_acceleration[3 * i + 2] = multi_foot_state_msg.feet[i].acceleration.z;
  }
}

void multiFootStateMsgToEigen(
    const quad_msgs::msg::MultiFootState &multi_foot_state_msg,
    Eigen::VectorXd &foot_positions, Eigen::VectorXd &foot_velocities) {
  for (int i = 0; i < multi_foot_state_msg.feet.size(); i++) {
    foot_positions[3 * i] = multi_foot_state_msg.feet[i].position.x;
    foot_positions[3 * i + 1] = multi_foot_state_msg.feet[i].position.y;
    foot_positions[3 * i + 2] = multi_foot_state_msg.feet[i].position.z;

    foot_velocities[3 * i] = multi_foot_state_msg.feet[i].velocity.x;
    foot_velocities[3 * i + 1] = multi_foot_state_msg.feet[i].velocity.y;
    foot_velocities[3 * i + 2] = multi_foot_state_msg.feet[i].velocity.z;
  }
}

void eigenToFootStateMsg(const Eigen::VectorXd &foot_positions,
                         const Eigen::VectorXd &foot_velocities,
                         const Eigen::VectorXd &foot_acceleration,
                         quad_msgs::msg::FootState &foot_state_msg) {
  eigenToFootStateMsg(foot_positions, foot_velocities, foot_state_msg);

  foot_state_msg.acceleration.x = foot_acceleration[0];
  foot_state_msg.acceleration.y = foot_acceleration[1];
  foot_state_msg.acceleration.z = foot_acceleration[2];
}

void eigenToFootStateMsg(const Eigen::VectorXd &foot_positions,
                         const Eigen::VectorXd &foot_velocities,
                         quad_msgs::msg::FootState &foot_state_msg) {
  foot_state_msg.position.x = foot_positions[0];
  foot_state_msg.position.y = foot_positions[1];
  foot_state_msg.position.z = foot_positions[2];

  foot_state_msg.velocity.x = foot_velocities[0];
  foot_state_msg.velocity.y = foot_velocities[1];
  foot_state_msg.velocity.z = foot_velocities[2];
}


//-----------------------------------插值-----------------------------------------------
void updateStateHeaders(quad_msgs::msg::RobotState &msg, const rclcpp::Time &stamp,
                        const std::string &frame, int traj_index) {
  // Fill in the data across the messages
  msg.header.stamp = stamp;
  msg.header.frame_id = frame;
  // msg.header.seq = traj_index; ROS2中移除了seq字段
  msg.body.header = msg.header;
  msg.feet.header = msg.header;
  for (int i = 0; i < msg.feet.feet.size(); i++) {
    msg.feet.feet[i].header = msg.header;
  }
  msg.joints.header = msg.header;

  msg.traj_index = traj_index;
  msg.feet.traj_index = traj_index;
  for (int i = 0; i < msg.feet.feet.size(); i++) {
    msg.feet.feet[i].traj_index = traj_index;
  }
}

void interpHeader(const std_msgs::msg::Header &header_1,
                  const std_msgs::msg::Header &header_2,
                  double t_interp, std_msgs::msg::Header &interp_header) {
  // Copy everything from the first header
  interp_header.frame_id = header_1.frame_id;
  // interp_header.seq = header_1.seq;
  rclcpp::Time time1 = header_1.stamp;
  rclcpp::Time time2 = header_2.stamp;

  // Compute the correct ros::Time corresponding to t_interp
  t_interp = std::max(std::min(t_interp, 1.0), 0.0);
  rclcpp::Duration state_duration = time2 - time1;
  rclcpp::Duration interp_duration = rclcpp::Duration::from_seconds(t_interp * state_duration.seconds());
  interp_header.stamp = time1 + rclcpp::Duration(interp_duration);
}

void interpOdometry(const quad_msgs::msg::BodyState &state_1,
                    const quad_msgs::msg::BodyState &state_2,
                    double t_interp, quad_msgs::msg::BodyState &interp_state) {
  interpHeader(state_1.header, state_2.header, t_interp, interp_state.header);

  // Interp body position
  interp_state.pose.position.x = math_utils::lerp(
      state_1.pose.position.x, state_2.pose.position.x, t_interp);
  interp_state.pose.position.y = math_utils::lerp(
      state_1.pose.position.y, state_2.pose.position.y, t_interp);
  interp_state.pose.position.z = math_utils::lerp(
      state_1.pose.position.z, state_2.pose.position.z, t_interp);

  // Interp body orientation with smath_utils::lerp
  tf2::Quaternion q_1, q_2, q_interp;
  tf2::convert(state_1.pose.orientation, q_1);
  tf2::convert(state_2.pose.orientation, q_2);
  q_interp = q_1.slerp(q_2, t_interp); //四元数的线性插值
  interp_state.pose.orientation = tf2::toMsg(q_interp);

  // Interp twist
  interp_state.twist.linear.x = math_utils::lerp(
      state_1.twist.linear.x, state_2.twist.linear.x, t_interp);
  interp_state.twist.linear.y = math_utils::lerp(
      state_1.twist.linear.y, state_2.twist.linear.y, t_interp);
  interp_state.twist.linear.z = math_utils::lerp(
      state_1.twist.linear.z, state_2.twist.linear.z, t_interp);

  interp_state.twist.angular.x = math_utils::lerp(
      state_1.twist.angular.x, state_2.twist.angular.x, t_interp);
  interp_state.twist.angular.y = math_utils::lerp(
      state_1.twist.angular.y, state_2.twist.angular.y, t_interp);
  interp_state.twist.angular.z = math_utils::lerp(
      state_1.twist.angular.z, state_2.twist.angular.z, t_interp);
}

void interpJointState(const sensor_msgs::msg::JointState &state_1,
                      const sensor_msgs::msg::JointState &state_2, double t_interp,
                      sensor_msgs::msg::JointState &interp_state) {
  interpHeader(state_1.header, state_2.header, t_interp, interp_state.header);

  // Interp joints, 记住这还有个name
  interp_state.name.resize(state_1.position.size());
  interp_state.position.resize(state_1.position.size());
  interp_state.velocity.resize(state_1.position.size());
  interp_state.effort.resize(state_1.position.size());
  // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "state_1.position.size() = %d", state_1.position.size());
  //  RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "state_1.effort.size() = %d", state_1.effort.size());
  for (int i = 0; i < state_1.position.size(); i++) {
    interp_state.name[i] = state_1.name[i];
    interp_state.position[i] =
        math_utils::lerp(state_1.position[i], state_2.position[i], t_interp);
    interp_state.velocity[i] =
        math_utils::lerp(state_1.velocity[i], state_2.velocity[i], t_interp);
    interp_state.effort[i] =
        math_utils::lerp(state_1.effort[i], state_2.effort[i], t_interp);
  }
}

void interpMultiFootState(const quad_msgs::msg::MultiFootState &state_1,
                          const quad_msgs::msg::MultiFootState &state_2,
                          double t_interp,
                          quad_msgs::msg::MultiFootState &interp_state) {
  interpHeader(state_1.header, state_2.header, t_interp, interp_state.header);

  // Interp foot state
  interp_state.feet.resize(state_1.feet.size());
  for (int i = 0; i < interp_state.feet.size(); i++) {
    interp_state.feet[i].header = interp_state.header;

    interp_state.feet[i].position.x = math_utils::lerp(
        state_1.feet[i].position.x, state_2.feet[i].position.x, t_interp);
    interp_state.feet[i].position.y = math_utils::lerp(
        state_1.feet[i].position.y, state_2.feet[i].position.y, t_interp);
    interp_state.feet[i].position.z = math_utils::lerp(
        state_1.feet[i].position.z, state_2.feet[i].position.z, t_interp);

    // Interp foot velocity
    interp_state.feet[i].velocity.x = math_utils::lerp(
        state_1.feet[i].velocity.x, state_2.feet[i].velocity.x, t_interp);
    interp_state.feet[i].velocity.y = math_utils::lerp(
        state_1.feet[i].velocity.y, state_2.feet[i].velocity.y, t_interp);
    interp_state.feet[i].velocity.z = math_utils::lerp(
        state_1.feet[i].velocity.z, state_2.feet[i].velocity.z, t_interp);

    // Interp foot acceleration
    interp_state.feet[i].acceleration.x =
        math_utils::lerp(state_1.feet[i].acceleration.x,
                         state_2.feet[i].acceleration.x, t_interp);
    interp_state.feet[i].acceleration.y =
        math_utils::lerp(state_1.feet[i].acceleration.y,
                         state_2.feet[i].acceleration.y, t_interp);
    interp_state.feet[i].acceleration.z =
        math_utils::lerp(state_1.feet[i].acceleration.z,
                         state_2.feet[i].acceleration.z, t_interp);

    // Set contact state to the first state
    interp_state.feet[i].contact = state_1.feet[i].contact;
  }
}

void interpGRFArray(const quad_msgs::msg::GRFArray &state_1,
                    const quad_msgs::msg::GRFArray &state_2,
                    double t_interp, quad_msgs::msg::GRFArray &interp_state) {
  interpHeader(state_1.header, state_2.header, t_interp, interp_state.header);

  // Interp grf state
  interp_state.vectors.resize(state_1.vectors.size());
  interp_state.points.resize(state_1.points.size());
  interp_state.contact_states.resize(state_1.contact_states.size());
  for (int i = 0; i < interp_state.vectors.size(); i++) {
    interp_state.vectors[i].x =
        math_utils::lerp(state_1.vectors[i].x, state_2.vectors[i].x, t_interp);
    interp_state.vectors[i].y =
        math_utils::lerp(state_1.vectors[i].y, state_2.vectors[i].y, t_interp);
    interp_state.vectors[i].z =
        math_utils::lerp(state_1.vectors[i].z, state_2.vectors[i].z, t_interp);

    interp_state.points[i].x =
        math_utils::lerp(state_1.points[i].x, state_2.points[i].x, t_interp);
    interp_state.points[i].y =
        math_utils::lerp(state_1.points[i].y, state_2.points[i].y, t_interp);
    interp_state.points[i].z =
        math_utils::lerp(state_1.points[i].z, state_2.points[i].z, t_interp);

    // Set contact state to the first state
    interp_state.contact_states[i] = state_1.contact_states[i];
  }
}

void interpRobotState(const quad_msgs::msg::RobotState &state_1,
                      const quad_msgs::msg::RobotState &state_2, double t_interp,
                      quad_msgs::msg::RobotState &interp_state) {
  // Interp individual elements
  interpHeader(state_1.header, state_2.header, t_interp, interp_state.header);
  interpOdometry(state_1.body, state_2.body, t_interp, interp_state.body);
  interpJointState(state_1.joints, state_2.joints, t_interp,
                   interp_state.joints);
  // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "joint finished");
  interpMultiFootState(state_1.feet, state_2.feet, t_interp, interp_state.feet);
}

void interpRobotPlan(const quad_msgs::msg::RobotPlan &msg, double t,
                     quad_msgs::msg::RobotState &interp_state,
                     int &interp_primitive_id,
                     quad_msgs::msg::GRFArray &interp_grf) {
  // Define some useful timing parameters
  rclcpp::Time t0_ros = msg.states.front().header.stamp;
  rclcpp::Time t_ros = t0_ros + rclcpp::Duration::from_seconds(t);

  // Declare variables for interpolating between, both for input and output data
  quad_msgs::msg::RobotState state_1, state_2;
  int primitive_id_1, primitive_id_2;
  quad_msgs::msg::GRFArray grf_1, grf_2;

  // Find the correct index for interp (return the first index if t < 0)
  int index = 0;
  rclcpp::Time msg_time;
  if (t >= 0) {
    for (int i = 0; i < msg.states.size() - 1; i++) {
      index = i;
      msg_time = msg.states[i].header.stamp;
      if (msg_time <= t_ros &&
          t_ros < msg.states[i + 1].header.stamp) {
        break;
      }
    }
  }

  // Extract correct states
  state_1 = msg.states[index];
  state_2 = msg.states[index + 1];
  primitive_id_1 = msg.primitive_ids[index];
  grf_1 = msg.grfs[index];
  grf_2 = msg.grfs[index + 1];

  // Compute t_interp = [0,1]
  double t1, t2;
  rclcpp::Time state_1_time = state_1.header.stamp;
  rclcpp::Duration t1_ros = state_1_time - t0_ros;
  t1 = t1_ros.seconds();
  rclcpp::Time state_2_time = state_2.header.stamp;
  rclcpp::Duration t2_ros = state_2_time - t0_ros;
  t2 = t2_ros.seconds();
  double t_interp = (t - t1) / (t2 - t1);

  // Compute interpolation
  interpRobotState(state_1, state_2, t_interp, interp_state);
  interp_primitive_id = primitive_id_1;
  interpGRFArray(grf_1, grf_2, t_interp, interp_grf);
}

quad_msgs::msg::MultiFootState interpMultiFootPlanContinuous(
    const quad_msgs::msg::MultiFootPlanContinuous &msg, double t) {
  // Define some useful timing parameters
  rclcpp::Time t0_ros = msg.states.front().header.stamp;
  rclcpp::Time t_ros = t0_ros + rclcpp::Duration::from_seconds(t);

  // Declare variables for interpolating between, both for input and output data
  quad_msgs::msg::MultiFootState state_1, state_2, interp_state;

  // Find the correct index for interp (return the first index if t < 0)
  int index = 0;
  rclcpp::Time msg_time;
  if (t >= 0) {
    for (int i = 0; i < msg.states.size() - 1; i++) {
      index = i;
      msg_time = msg.states[i].header.stamp;
      if (msg_time <= t_ros &&
          t_ros < msg.states[i + 1].header.stamp) {
        break;
      }
    }
  }

  // Extract correct states
  state_1 = msg.states[index];
  state_2 = msg.states[index + 1];
  rclcpp::Time state_1_time = state_1.header.stamp;
  rclcpp::Time state_2_time = state_2.header.stamp;
  // Compute t_interp = [0,1]
  double t1, t2;
  rclcpp::Duration t1_ros = state_1_time - t0_ros;
  t1 = t1_ros.seconds();
  rclcpp::Duration t2_ros = state_2_time - t0_ros;
  t2 = t2_ros.seconds();
  double t_interp = (t - t1) / (t2 - t1);

  // Compute interpolation
  interpMultiFootState(state_1, state_2, t_interp, interp_state);

  return interp_state;
}


}