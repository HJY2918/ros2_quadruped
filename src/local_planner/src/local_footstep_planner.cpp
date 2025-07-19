#include "local_planner/local_footstep_planner.hpp"

LocalFootstepPlanner::LocalFootstepPlanner() {}

void LocalFootstepPlanner::setTemporalParams(
    double dt, int period, int horizon_length,
    const std::vector<double> &duty_cycles,
    const std::vector<double> &phase_offsets) {
  dt_ = dt;
  period_ = period;
  horizon_length_ = horizon_length;
  duty_cycles_ = duty_cycles;
  phase_offsets_ = phase_offsets;

  nominal_contact_schedule_.resize(period_);

  for (int i = 0; i < period_; i++) {  // For each finite element
    nominal_contact_schedule_.at(i).resize(num_feet_);
    for (int leg_idx = 0; leg_idx < num_feet_; leg_idx++) {  // For each leg
      // If this index in the horizon is between touchdown and liftoff, set
      // contact to true
      if ((i >= period_ * phase_offsets_[leg_idx] &&
           i < period_ * (phase_offsets_[leg_idx] + duty_cycles_[leg_idx])) ||
          i < period_ *
                  (phase_offsets_[leg_idx] + duty_cycles_[leg_idx] - 1.0)) {
        nominal_contact_schedule_.at(i).at(leg_idx) = true;
      } else {
        nominal_contact_schedule_.at(i).at(leg_idx) = false;
      }
    }
  }
}

void LocalFootstepPlanner::setSpatialParams(
    double ground_clearance, double hip_clearance, double grf_weight,
    double standing_error_threshold,
    std::shared_ptr<quad_utils::QUADKD> kinematics,
    double foothold_search_radius, double foothold_obj_threshold,
    std::string obj_fun_layer, double toe_radius) {
  ground_clearance_ = ground_clearance;
  hip_clearance_ = hip_clearance;
  standing_error_threshold_ = standing_error_threshold;
  grf_weight_ = grf_weight;
  quadKD_ = kinematics;
  foothold_search_radius_ = foothold_search_radius;
  foothold_obj_threshold_ = foothold_obj_threshold;
  obj_fun_layer_ = obj_fun_layer;
  toe_radius_ = toe_radius;
}


// void LocalFootstepPlanner::updateMap(const FastTerrainMap &terrain) {
//   terrain_ = terrain;
// }

void LocalFootstepPlanner::updateMap(const grid_map::GridMap &terrain) {
  terrain_grid_ = terrain;
}

void LocalFootstepPlanner::getFootPositionsBodyFrame(
    const Eigen::VectorXd &body_plan,
    const Eigen::VectorXd &foot_positions_world,
    Eigen::VectorXd &foot_positions_body) {
  for (int i = 0; i < num_feet_; i++) {
    foot_positions_body.segment<3>(3 * i) =
        foot_positions_world.segment<3>(3 * i) - body_plan.segment<3>(0);
  }
}

void LocalFootstepPlanner::getFootPositionsBodyFrame(
    const Eigen::MatrixXd &body_plan,
    const Eigen::MatrixXd &foot_positions_world,
    Eigen::MatrixXd &foot_positions_body) {
  Eigen::VectorXd foot_pos = Eigen::VectorXd::Zero(3 * num_feet_);
  for (int i = 0; i < horizon_length_; i++) {
    foot_pos.setZero();
    getFootPositionsBodyFrame(body_plan.row(i), foot_positions_world.row(i),
                              foot_pos);
    foot_positions_body.row(i) = foot_pos;
  }
}

void LocalFootstepPlanner::computeContactSchedule(
    int current_plan_index, const Eigen::MatrixXd &body_plan,
    const Eigen::VectorXi &ref_primitive_plan, int control_mode,
    std::vector<std::vector<bool>> &contact_schedule) {
  // Compute the current phase in the nominal contact schedule
  int phase = current_plan_index % period_;

  // Compute the current contact schedule by looping through the nominal
  // starting at the phase
  contact_schedule.resize(horizon_length_);
  for (int i = 0; i < horizon_length_; i++) {
    contact_schedule[i].resize(num_feet_);
    // 站立阶段
    if (control_mode == static_cast<int>(LocalPlannerMode::STAND)) {
      for (int j = 0; j < contact_schedule[i].size(); j++) {
        contact_schedule[i][j] = true;
      }
    } else {
      // 在步进过程中，我们需要通过相位移动标称接触时间表
      contact_schedule[i] = nominal_contact_schedule_[(i + phase) % period_]; 
    }
  }


  // // Check the primitive plan to see if there's standing or flight phase
  // // 检查原始平面图，看是否有站立或飞行阶段
  // for (int i = 0; i < horizon_length_; i++) {
  //   // Leaping and landing
  //   if (ref_primitive_plan(i) == static_cast<int>(LegPlanMode::LEAP_STANCE)) {
  //     int leading_leg_liftoff_idx = std::min(i, horizon_length_ - 1);

  //     if (ref_primitive_plan(leading_leg_liftoff_idx) == static_cast<int>(LegPlanMode::FLIGHT)) {
  //       contact_schedule.at(i) = {false, true, false, true};
  //     } else {
  //       contact_schedule.at(i) = {true, true, true, true};
  //     }
  //   } else if (ref_primitive_plan(i) == static_cast<int>(LegPlanMode::FLIGHT)) {
  //     // Flight
  //     std::fill(contact_schedule.at(i).begin(), contact_schedule.at(i).end(),
  //               false);
  //   } else if (ref_primitive_plan(i) == static_cast<int>(LegPlanMode::LAND_STANCE)) {
  //     contact_schedule.at(i) = {true, true, true, true};
  //   }
  // }

}

void LocalFootstepPlanner::computeFootPlan(
    int current_plan_index,
    const std::vector<std::vector<bool>> &contact_schedule,
    const Eigen::MatrixXd &body_plan, const Eigen::MatrixXd &grf_plan,
    const Eigen::MatrixXd &ref_body_plan,
    const Eigen::VectorXd &foot_positions_current,
    const Eigen::VectorXd &foot_velocities_current,
    double first_element_duration,
    quad_msgs::msg::MultiFootState &past_footholds_msg,
    Eigen::MatrixXd &foot_positions, Eigen::MatrixXd &foot_velocities,
    Eigen::MatrixXd &foot_accelerations) {
  // Loop through each foot to compute the new footholds
  for (int j = 0; j < num_feet_; j++) {
    // Loop through the horizon to identify instances of touchdown
    for (int i = 1; i < contact_schedule.size(); i++) {
      // 前一时刻不接触，当前时刻接触的情况下，计算新的落脚点
      if (isNewContact(contact_schedule, i, j)) {
        // Declare foot position vectors
        Eigen::Vector3d foot_position, foot_position_grf, foot_position_nominal,
            hip_position_midstance, centrifugal, vel_tracking,
            foot_position_raibert;

        // Declare body and grf vectors
        Eigen::Vector3d body_pos_midstance, body_rpy_midstance,
            body_vel_touchdown, ref_body_vel_touchdown, body_ang_vel_touchdown,
            ref_body_ang_vel_touchdown, grf_midstance;

        // Compute the number of timesteps corresponding to the end of stance phase
        int end_of_stance = getNextLiftoffIndex(contact_schedule, i, j); // 计算下一次抬脚的索引，如果没找到，会返回最后一个索引

        // Compute the body plan including the stance phase
        Eigen::MatrixXd body_plan_stance;
        if (isContact(contact_schedule, end_of_stance, j)) { // 没找到下一次抬脚的索引，说明 stance phase 没有结束
          // Compute the index of the end of the stance phase using the nominal
          // stance duration (make sure not smaller than horizon)
          end_of_stance =
              std::max(i + int(period_ * duty_cycles_[j]), end_of_stance); // 计算stance phase的结束索引，保证不小于horizon

          // Integrate the plan if out of the horizon 计算超出窗口大小的站立阶段的body plan
          body_plan_stance = Eigen::MatrixXd(end_of_stance + 1, 12);
          body_plan_stance.topRows(horizon_length_) = body_plan;
          for (size_t k = horizon_length_; k < end_of_stance; k++) {
            body_plan_stance.row(k) = computeFutureBodyPlan(
                k - (horizon_length_ - 1), body_plan.row(horizon_length_ - 1)); // 前向欧拉位置，保持姿态不变
          }
        } else {
          body_plan_stance = body_plan;
        }

        // Compute the hip position during stance 计算站立阶段的hip位置
        std::vector<Eigen::Vector2d> P, R;
        for (size_t k = i; k < end_of_stance; k++) {
          quadKD_->worldToNominalHipFKWorldFrame(
              j, body_plan_stance.row(k).segment(0, 3),
              body_plan_stance.row(k).segment(3, 3), hip_position_midstance);

          // RCLCPP_INFO(rclcpp::get_logger("LOCAL_PLANNER"), "hip_position_midstance: %f, %f, %f", hip_position_midstance.x(), hip_position_midstance.y(), hip_position_midstance.z());

          Eigen::Vector2d p;
          p << hip_position_midstance.x(), hip_position_midstance.y();

          bool duplicate = false; // 检查是否重复
          for (size_t l = 0; l < P.size(); l++) {
            if ((P.at(l) - p).norm() < foothold_obj_threshold_) { // 当位置变化很小时，不需要添加落脚点，原来为1e-3，导致很小的变化就会变动步态，在此增大了
              duplicate = true;
              break;
            }
          }
          if (!duplicate) {
            P.push_back(p);
          }
        }

        // Compute the minimum circle center
        hip_position_midstance = welzlMinimumCircle(P, R); // 返回不同落脚点之间最小圆的圆心和半径（x,y,R）

        // Get touchdown information for body state
        body_vel_touchdown = body_plan.block<1, 3>(i, 6);
        ref_body_vel_touchdown = ref_body_plan.block<1, 3>(i, 6);
        body_ang_vel_touchdown = body_plan.block<1, 3>(i, 9);
        ref_body_ang_vel_touchdown = ref_body_plan.block<1, 3>(i, 9);

        // // 检查
        // grid_map::Position tfoot_position_grid_map = {body_plan(i,0), body_plan(i,1)};
        // if (!terrain_grid_.isInside(tfoot_position_grid_map)) {
        //   RCLCPP_WARN(rclcpp::get_logger("local_planner"),
        //       "Foot11 position is outside the map: Position = (%f, %f), Map bounds: [%f, %f, %f, %f]",
        //       tfoot_position_grid_map.x(), tfoot_position_grid_map.y(),
        //       terrain_grid_.getPosition()(0), terrain_grid_.getPosition()(1),
        //       terrain_grid_.getLength().x(), terrain_grid_.getLength().y());
        //   continue;
        // }

        // // Compute dynamic shift 计算动态位移
        // double body_height_touchdown =
        //     std::max(body_plan(i, 2) - terrain_grid_.atPosition("z_inpainted", body_plan.row(i).segment<2>(0)),
        //              0.0);

        // 只考虑平面
        double body_height_touchdown = std::max(body_plan(i, 2) - 0.0, 0.0);


        // Ref: Highly Dynamic Quadruped Locomotion via Whole-Body Impulse Control
        // and Model Predictive Control (Centrifugal force and capture point)
        // 公式（15）
        centrifugal = body_height_touchdown / 9.81 *
                      body_vel_touchdown.cross(ref_body_ang_vel_touchdown);
        // Ref: MIT Cheetah 3: Design and Control of a Robust, Dynamic Quadruped Robot (Capture point)
        // 公式（6）捕获点
        vel_tracking = std::sqrt(body_height_touchdown / 9.81) *
                       (body_vel_touchdown - ref_body_vel_touchdown);

        // foot_position_grf =
        //     terrain_.projectToMap(hip_position_midstance, -1.0 *
        //     grf_midstance);

        // Combine these measures to get the nominal foot position and grab correct height
        // Raibert落脚点规划，参考QUAD-SDK的公式（2）（3）
        foot_position_raibert =
            hip_position_midstance + centrifugal + vel_tracking;
        foot_position_nominal = foot_position_raibert;

        // grid_map::Position foot_position_grid_map = {foot_position_nominal.x(),
        //                                              foot_position_nominal.y()};
        // if (!terrain_grid_.isInside(foot_position_grid_map)) {
        //   // RCLCPP_WARN(rclcpp::get_logger("local_planner"),
        //   //     "Foot position is outside the map. Steer the robot in "
        //   //     "another direction");
        //   RCLCPP_WARN(rclcpp::get_logger("local_planner"),
        //     "Foot22 position is outside the map: Position = (%f, %f), Map bounds: [%f, %f, %f, %f]",
        //     foot_position_nominal.x(), foot_position_nominal.y(),
        //     terrain_grid_.getPosition()(0), terrain_grid_.getPosition()(1),
        //     terrain_grid_.getLength().x(), terrain_grid_.getLength().y());
        //   // 输出 body_plan.row(i).segment<2>(0) 的值，检查是否为 nan
        //   RCLCPP_INFO(rclcpp::get_logger("local_planner"),
        //               "body_plan.xy: (%f, %f)",
        //               body_plan(i, 0), body_plan(i, 1));

        //   continue;
        // }

        // Toe has 20cm radius so we need to shift the foot height from terrain

        // foot_position_nominal.z() =
        //     terrain_grid_.atPosition(
        //         "z_inpainted",
        //         terrain_grid_.getClosestPositionInMap(foot_position_grid_map),
        //         grid_map::InterpolationMethods::INTER_NEAREST) +
        //     toe_radius_;
        // 只考虑平面
        foot_position_nominal.z() = 0.0 + toe_radius_;

        // Optimize the foothold location to get the final position
        Eigen::Vector3d foot_position_previous =
            foot_positions.block<1, 3>(i, 3 * j);
        // // 删除优化落脚点搜索，只有网格地图需要
        // foot_position = getNearestValidFoothold(foot_position_nominal,
        //                                         foot_position_previous); // ????????
        foot_position = foot_position_nominal;

        // Store foot position in the Eigen matrix
        foot_positions.block<1, 3>(i, 3 * j) = foot_position;

      } else {
        // If this isn't a new contact just hold the previous position
        // Note: this should get ignored for a foot in flight
        foot_positions.block<1, 3>(i, 3 * j) =
            getFootData(foot_positions, i - 1, j);
      }
    }
  }

  // Loop through each foot to interpolate the swing foot states
  // 在每个脚上循环，插值出摆动脚的状态
  for (int j = 0; j < num_feet_; j++) {
    // Declare variables for computing initial swing foot state 声明用于计算初始摆动脚状态的变量
    // Identify index for the liftoff and touchdown events 确定升空和着陆事件的索引
    quad_msgs::msg::FootState most_recent_foothold_msg = past_footholds_msg.feet[j];

    int i_liftoff = most_recent_foothold_msg.traj_index - current_plan_index; // 升空索引
    int i_touchdown = getNextContactIndex(contact_schedule, 0, j);            // 落地索引
    double swing_duration = i_touchdown - i_liftoff; // 摆动持续时间

    // Identify positions of the previous and next footholds 确定上一个和下一个支点的位置
    Eigen::Vector3d foot_position_prev, foot_position_prev_nominal;
    quad_utils::footStateMsgToEigen(most_recent_foothold_msg,
                                    foot_position_prev);
    quad_utils::footStateMsgToEigen(most_recent_foothold_msg,
                                    foot_position_prev_nominal);
    Eigen::Vector3d foot_velocity_prev;
    foot_velocity_prev = Eigen::Vector3d::Zero();
    Eigen::Vector3d foot_position_next = getFootData(foot_positions, i_touchdown, j); // 下一个支撑点的位置
    Eigen::Vector3d foot_velocity_next = Eigen::Vector3d::Zero();

    // Compute the midair index
    int mid_air = std::round(i_liftoff + swing_duration / 2);  // 最高点的索引

    // Initialize variables
    Eigen::VectorXd body_plan_mid_air;
    double swing_apex; // 摆动顶点

    if (mid_air < 0) {
      // If the mid_air is something in previous, take it from the memory
      // 如果索引是过去的信息，保持目前的高度
      swing_apex = most_recent_foothold_msg.velocity.z;
    } else {
      // Otherwise, update it using the latest plan
      body_plan_mid_air = body_plan.row(mid_air); // 最高点的身体规划

      // Compute the swing apex
      swing_apex = computeSwingApex(
          j, body_plan_mid_air, foot_position_prev_nominal, foot_position_next);

      // Update the memory, we borrow the past_footholds_msg since its velocity is unused
      // 更新内存时，我们借用 past_footholds_msg 的速度，因为它未被使用
      past_footholds_msg.feet[j].velocity.z = swing_apex;
    }

    // Loop through the horizon
    for (int i = 0; i < contact_schedule.size(); i++) {
      // Create the foot state message
      quad_msgs::msg::FootState foot_state_msg;
      foot_state_msg.traj_index = current_plan_index + i;

      Eigen::Vector3d foot_position;        // 足端位置
      Eigen::Vector3d foot_velocity;        // 足端速度
      Eigen::Vector3d foot_acceleration;    // 足端加速度

      // Determine the foot state at this index
      if (!isContact(contact_schedule, i, j) ||
          (i != 0 && isNewContact(contact_schedule, i, j))) {
        // In swing (or new contact, we compute acceleration for interplation in inverse dynamics)
        if (isNewLiftoff(contact_schedule, i, j)) {
          // Set the indices and data for liftoff
          i_liftoff = i;
          foot_position_prev = getFootData(foot_positions, i_liftoff, j); // 获取窗口i_liftoff, 脚j的位置
          foot_position_prev_nominal = getFootData(foot_positions, i_liftoff, j);
          foot_velocity_prev = Eigen::Vector3d::Zero();

          // Set the indices and data for touchdown
          i_touchdown = getNextContactIndex(contact_schedule, i, j);

          // If the touchdown index would extend past the horizon, use heuristic to compute it
          // 如果触地index会超过窗口，则使用启发式方法计算
          if (!isContact(contact_schedule, i_touchdown, j)) {
            int stance_duration = period_ * (duty_cycles_[j]);
            swing_duration = period_ - stance_duration; // 由于超过窗口大小，持续时间根据设置的周期和触地时间计算

            // Apply basic footstep heuristic, no searching 应用基本的脚步启发式，无需搜索
            // 计算启发式的身体位置
            Eigen::VectorXd body_plan_midstance = computeFutureBodyPlan((i_liftoff + swing_duration + 0.5 * stance_duration) -(horizon_length_ - 1), body_plan.row(horizon_length_ - 1));
            Eigen::Vector3d body_pos_midstance = body_plan_midstance.segment(0, 3);
            Eigen::Vector3d body_rpy_midstance = body_plan_midstance.segment(3, 3);
            quadKD_->worldToNominalHipFKWorldFrame(
                j, body_pos_midstance, body_rpy_midstance, foot_position_next); // 髋关节位置计算

            // // Toe has 20cm radius so we need to shift the foot height from
            // // terrain
            // grid_map::Position foot_position_next_grid_map =
            //     foot_position_next.head(2);
            // if (!terrain_grid_.isInside(foot_position_next_grid_map)) {
            //   RCLCPP_WARN(rclcpp::get_logger("local_planner"),
            //       "computeFootPlan prediction receives a position out of "
            //       "range, pick the previous position in map!");
            //   foot_position_next_grid_map = foot_position_prev.head(2);
            //   foot_position_next = foot_position_prev.head(2);
            // }
            // foot_position_next.z() =
            //     terrain_grid_.atPosition(
            //         "z_inpainted", foot_position_next_grid_map,
            //         grid_map::InterpolationMethods::INTER_NEAREST) +
            //     toe_radius_;
            // 只考虑平面
            foot_position_next.z() = 0.0 + toe_radius_; 
          } else {
            foot_position_next = getFootData(foot_positions, i_touchdown, j);
            swing_duration = i_touchdown - i_liftoff;
          }

          // Compute the midair index
          mid_air = std::round(i_liftoff + swing_duration / 2);
          if (mid_air > horizon_length_ - 1) {
            // Apply basic footstep heuristic, no searching
            body_plan_mid_air = computeFutureBodyPlan(
                (i_liftoff + swing_duration / 2) - (horizon_length_ - 1),
                body_plan.row(horizon_length_ - 1));
          } else {
            body_plan_mid_air = body_plan.row(mid_air);
          }

          // Compute the swing apex
          swing_apex =
              computeSwingApex(j, body_plan_mid_air, foot_position_prev_nominal,
                               foot_position_next);
        }

        // Compute the period index of plan and current states
        // For the first step, it might be duplicated in the same plan index so
        // we need to refine the phase based on the time duration to next plan
        // index
        double swing_idx =
            (i == 0) ? (i - i_liftoff + (dt_ - first_element_duration) / dt_)
                     : (i - i_liftoff);
        double swing_idx_current =
            0 - i_liftoff + (dt_ - first_element_duration) / dt_;

        // Define interpolate phase and duration
        double interp_phase;
        double interp_duration;

        // We use the plan
        interp_phase = swing_idx / swing_duration;
        interp_duration = swing_duration * dt_;

        // Interplate x and y
        cubicHermiteSpline(foot_position_prev.x(), foot_velocity_prev.x(),
                           foot_position_next.x(), foot_velocity_next.x(),
                           interp_phase, interp_duration, foot_position.x(),
                           foot_velocity.x(), foot_acceleration.x());
        cubicHermiteSpline(foot_position_prev.y(), foot_velocity_prev.y(),
                           foot_position_next.y(), foot_velocity_next.y(),
                           interp_phase, interp_duration, foot_position.y(),
                           foot_velocity.y(), foot_acceleration.y());

        // Interplate z
        // Start from plan
        interp_phase = (2 * swing_idx >= swing_duration)
                           ? (2 * swing_idx / swing_duration - 1)
                           : (2 * swing_idx / swing_duration);
        interp_duration = swing_duration * dt_ / 2;

        if (swing_idx / swing_duration < 0.5) {
          // Swing upwards
          cubicHermiteSpline(foot_position_prev.z(), foot_velocity_prev.z(),
                             swing_apex, 0, interp_phase, interp_duration,
                             foot_position.z(), foot_velocity.z(),
                             foot_acceleration.z());
        } else {
          // Swing downwards
          cubicHermiteSpline(swing_apex, 0, foot_position_next.z(),
                             foot_velocity_next.z(), interp_phase,
                             interp_duration, foot_position.z(),
                             foot_velocity.z(), foot_acceleration.z());
        }

        foot_state_msg.contact = false;
      }

      if (isContact(contact_schedule, i, j)) {
        // In contact
        // Log current foot position and zero velocity
        foot_position = getFootData(foot_positions, i, j);
        foot_velocity = Eigen::VectorXd::Zero(3);
        if (!(i != 0 && isNewContact(contact_schedule, i, j))) {
          // If it's a new contact, keep the acceleration for swing ID
          // interplation It should not be used after contact since it will be
          // GRF instead
          foot_acceleration = Eigen::VectorXd::Zero(3);
        }

        foot_state_msg.contact = true;
      }

      // Load state data into the message
      quad_utils::eigenToFootStateMsg(foot_position, foot_velocity,
                                      foot_acceleration, foot_state_msg);
      foot_positions.block<1, 3>(i, 3 * j) = foot_position;
      foot_velocities.block<1, 3>(i, 3 * j) = foot_velocity;
      foot_accelerations.block<1, 3>(i, 3 * j) = foot_acceleration;

      // If this is the end of a contact, add to the past footholds message
      if (i < period_ * duty_cycles_[j] &&
          isNewLiftoff(contact_schedule, i, j)) {
        past_footholds_msg.feet[j] = foot_state_msg;
      }
    }
  }
}



void LocalFootstepPlanner::loadFootPlanMsgs(
    const std::vector<std::vector<bool>> &contact_schedule,
    int current_plan_index, double first_element_duration,
    const Eigen::MatrixXd &foot_positions,
    const Eigen::MatrixXd &foot_velocities,
    const Eigen::MatrixXd &foot_accelerations,
    quad_msgs::msg::MultiFootPlanDiscrete &future_footholds_msg,
    quad_msgs::msg::MultiFootPlanContinuous &foot_plan_continuous_msg) {
  foot_plan_continuous_msg.states.resize(contact_schedule.size());
  future_footholds_msg.feet.resize(num_feet_);

  // Loop through each foot to construct the continuous foot plan message
  for (int j = 0; j < num_feet_; j++) {
    future_footholds_msg.feet[j].header = future_footholds_msg.header;

    // Loop through the horizon
    for (int i = 0; i < contact_schedule.size(); i++) {
      // Update header for multi foot state if first time through
      if (j == 0) {
        foot_plan_continuous_msg.states[i].header =
            foot_plan_continuous_msg.header;
        if (i == 0) {
          foot_plan_continuous_msg.states[i].header.stamp =
              foot_plan_continuous_msg.header.stamp;
        } else {
          rclcpp::Duration d1 = rclcpp::Duration::from_seconds(first_element_duration);
          rclcpp::Duration d2 = rclcpp::Duration::from_seconds((i - 1) * dt_);
          rclcpp::Time base_time(foot_plan_continuous_msg.header.stamp);
          rclcpp::Time new_time = base_time + d1 + d2;
          foot_plan_continuous_msg.states[i].header.stamp = new_time;
          // foot_plan_continuous_msg.states[i].header.stamp =
          //     foot_plan_continuous_msg.header.stamp +
          //     rclcpp::Duration(first_element_duration) +
          //     rclcpp::Duration((i - 1) * dt_);
        }
        foot_plan_continuous_msg.states[i].traj_index = current_plan_index + i;
      }

      // Create the foot state message
      quad_msgs::msg::FootState foot_state_msg;
      foot_state_msg.header = foot_plan_continuous_msg.header;
      foot_state_msg.traj_index = foot_plan_continuous_msg.states[i].traj_index;
      quad_utils::eigenToFootStateMsg(foot_positions.block<1, 3>(i, 3 * j),
                                      foot_velocities.block<1, 3>(i, 3 * j),
                                      foot_accelerations.block<1, 3>(i, 3 * j),
                                      foot_state_msg);
      foot_state_msg.contact = isContact(contact_schedule, i, j);

      // If this is a touchdown event, add to the future footholds message
      if (isNewContact(contact_schedule, i, j)) {
        future_footholds_msg.feet[j].footholds.push_back(foot_state_msg);
      }

      // Add the message to the plan
      foot_plan_continuous_msg.states[i].feet.push_back(foot_state_msg);
    }
  }
}

// Eigen::Vector3d LocalFootstepPlanner::getNearestValidFoothold(
//     const Eigen::Vector3d &foot_position,
//     const Eigen::Vector3d &foot_position_prev_solve) const {
//   // 初始化 foot_position_best 为输入的目标落脚点 foot_position，它会在函数运行过程中更新为最优落脚点。
//   Eigen::Vector3d foot_position_best = foot_position;
//   // pos_center：目标落脚点的前两维（即平面上的 x 和 y）。
//   // pos_center_aligned：与目标位置对齐的实际格网位置。
//   // offset：目标位置与格网位置的偏差。
//   // // pos_valid：搜索过程中的候选落脚点。目标落脚点的前两维（即平面上的 x 和 y）
//   // grid_map::Position pos_center, pos_center_aligned, offset, pos_valid;

//   // // Compute the closest index to the nominal and find the offset
//   // pos_center = foot_position.head<2>();
//   // grid_map::Index idx;
//   // terrain_grid_.getIndex(pos_center, idx);
//   // terrain_grid_.getPosition(idx, pos_center_aligned);
//   // offset = pos_center - pos_center_aligned;
  
//   Eigen::Vector2d pos_center = foot_position.head<2>();
//   Eigen::Vector2d offset = pos_center - foot_position.head<2>();


//   double best_kin_cost = std::numeric_limits<double>::max();
//   // // Spiral outwards from the nominal until we find a valid foothold
//   // // 这一部分实现了一个 螺旋迭代器，用于在一定半径内从目标落脚点搜索有效的落脚点
//   // for (grid_map::SpiralIterator iterator(terrain_grid_, pos_center_aligned,
//   //                                        foothold_search_radius_);
//   //      !iterator.isPastEnd(); ++iterator) {
//   //   // Apply the offset to realign with the nominal foot position
//   //   terrain_grid_.getPosition(*iterator, pos_valid);
//   //   pos_valid += offset;

//   //   if (!terrain_grid_.isInside(pos_valid)) {
//   //     continue;
//   //   }

//   //   // Get objective function and kinematic cost
//   //   // double traversability = terrain_grid_.atPosition(obj_fun_layer_, pos_valid);
//   //   double traversability = 1.0;
//   //   double kin_cost =
//   //       (pos_valid - foot_position.head<2>()).norm() +
//   //       0.5 * (pos_valid - foot_position_prev_solve.head<2>()).norm();

//   //   // Compare to threshold and best so far, accept if valid and better
//   //   if (traversability > foothold_obj_threshold_ &&
//   //       (kin_cost < best_kin_cost)) {
//   //     foot_position_best.head<2>() = pos_valid;
//   //     best_kin_cost = kin_cost;
//   //   }
//   // }

//   // If no foothold is found in the radius, keep the nominal and issue a warning
//   if (best_kin_cost == std::numeric_limits<double>::max()) {
//     // ROS_WARN_THROTTLE(
//     //     0.1, "No valid foothold found in radius of nominal, returning nominal");
//     RCLCPP_INFO(rclcpp::get_logger("foot planner"), "No valid foothold found in radius of nominal, returning nominal");
//   }
//   // foot_position_best.z() =
//   //     terrain_grid_.atPosition("z_inpainted", foot_position_best.head<2>(),
//   //                              grid_map::InterpolationMethods::INTER_LINEAR) +
//   //     toe_radius_;
//   // // 只考虑平面
//   foot_position_best.z() = 0.0 + toe_radius_;
//   return foot_position_best;
// }


/// ---------------------------------------------------------------------------------
void LocalFootstepPlanner::cubicHermiteSpline(double pos_prev, double vel_prev,
                                              double pos_next, double vel_next,
                                              double phase, double duration,
                                              double &pos, double &vel,
                                              double &acc) {
  // Sometimes phase will be slightly smaller than zero due to numerical issues
  phase = std::min(std::max(phase, 0.), 1.);

  double t = phase * duration;
  double t2 = t * t;
  double t3 = t * t * t;
  double duration2 = duration * duration;
  double duration3 = duration * duration * duration;

  pos = pos_prev + vel_prev * t +
        (t3 * (2 * pos_prev - 2 * pos_next + duration * vel_prev +
               duration * vel_next)) /
            duration3 -
        (t2 * (3 * pos_prev - 3 * pos_next + 2 * duration * vel_prev +
               duration * vel_next)) /
            duration2;
  vel = vel_prev +
        (3 * t2 *
         (2 * pos_prev - 2 * pos_next + duration * vel_prev +
          duration * vel_next)) /
            duration3 -
        (2 * t *
         (3 * pos_prev - 3 * pos_next + 2 * duration * vel_prev +
          duration * vel_next)) /
            duration2;
  acc = (6 * t *
         (2 * pos_prev - 2 * pos_next + duration * vel_prev +
          duration * vel_next)) /
            duration3 -
        (2 * (3 * pos_prev - 3 * pos_next + 2 * duration * vel_prev +
              duration * vel_next)) /
            duration2;
}

// Compute minimum covering circle problem using Welzl's algorithm
Eigen::Vector3d LocalFootstepPlanner::welzlMinimumCircle(
    std::vector<Eigen::Vector2d> P, std::vector<Eigen::Vector2d> R) {
  if (R.size() == 3) {
    // Circumscribed circle
    Eigen::Vector3d D;
    D << (0.5000 * (R.at(0).x() * R.at(0).x() * R.at(1).y() -
                    R.at(0).x() * R.at(0).x() * R.at(2).y() -
                    R.at(1).x() * R.at(1).x() * R.at(0).y() +
                    R.at(1).x() * R.at(1).x() * R.at(2).y() +
                    R.at(2).x() * R.at(2).x() * R.at(0).y() -
                    R.at(2).x() * R.at(2).x() * R.at(1).y() +
                    R.at(0).y() * R.at(0).y() * R.at(1).y() -
                    R.at(0).y() * R.at(0).y() * R.at(2).y() -
                    R.at(0).y() * R.at(1).y() * R.at(1).y() +
                    R.at(0).y() * R.at(2).y() * R.at(2).y() +
                    R.at(1).y() * R.at(1).y() * R.at(2).y() -
                    R.at(1).y() * R.at(2).y() * R.at(2).y())) /
             (R.at(0).x() * R.at(1).y() - R.at(1).x() * R.at(0).y() -
              R.at(0).x() * R.at(2).y() + R.at(2).x() * R.at(0).y() +
              R.at(1).x() * R.at(2).y() - R.at(2).x() * R.at(1).y()),
        (0.5000 * (-R.at(0).x() * R.at(0).x() * R.at(1).x() +
                   R.at(0).x() * R.at(0).x() * R.at(2).x() +
                   R.at(0).x() * R.at(1).x() * R.at(1).x() -
                   R.at(0).x() * R.at(2).x() * R.at(2).x() +
                   R.at(0).x() * R.at(1).y() * R.at(1).y() -
                   R.at(0).x() * R.at(2).y() * R.at(2).y() -
                   R.at(1).x() * R.at(1).x() * R.at(2).x() +
                   R.at(1).x() * R.at(2).x() * R.at(2).x() -
                   R.at(1).x() * R.at(0).y() * R.at(0).y() +
                   R.at(1).x() * R.at(2).y() * R.at(2).y() +
                   R.at(2).x() * R.at(0).y() * R.at(0).y() -
                   R.at(2).x() * R.at(1).y() * R.at(1).y())) /
            (R.at(0).x() * R.at(1).y() - R.at(1).x() * R.at(0).y() -
             R.at(0).x() * R.at(2).y() + R.at(2).x() * R.at(0).y() +
             R.at(1).x() * R.at(2).y() - R.at(2).x() * R.at(1).y()),
        (0.5000 *
         std::sqrt((R.at(0).x() * R.at(0).x() - 2 * R.at(0).x() * R.at(1).x() +
                    R.at(1).x() * R.at(1).x() + R.at(0).y() * R.at(0).y() -
                    2 * R.at(0).y() * R.at(1).y() + R.at(1).y() * R.at(1).y()) *
                   (R.at(0).x() * R.at(0).x() - 2 * R.at(0).x() * R.at(2).x() +
                    R.at(2).x() * R.at(2).x() + R.at(0).y() * R.at(0).y() -
                    2 * R.at(0).y() * R.at(2).y() + R.at(2).y() * R.at(2).y()) *
                   (R.at(1).x() * R.at(1).x() - 2 * R.at(1).x() * R.at(2).x() +
                    R.at(2).x() * R.at(2).x() + R.at(1).y() * R.at(1).y() -
                    2 * R.at(1).y() * R.at(2).y() +
                    R.at(2).y() * R.at(2).y()))) /
            std::abs(R.at(0).x() * R.at(1).y() - R.at(1).x() * R.at(0).y() -
                     R.at(0).x() * R.at(2).y() + R.at(2).x() * R.at(0).y() +
                     R.at(1).x() * R.at(2).y() - R.at(2).x() * R.at(1).y());

   return D;
  }
  if (P.empty()) {
    // Trivial
    Eigen::Vector3d D;
    switch (R.size()) {
      case 0:
        D << 0, 0, 0;
        break;
      case 1:
        D << R.at(0).x(), R.at(0).y(), 0;
        break;
      case 2:
        D << (R.at(0).x() + R.at(1).x()) / 2, (R.at(0).y() + R.at(1).y()) / 2,
            (R.at(0) - R.at(1)).norm() / 2;
        break;

      default:
        D << 0, 0, 0;
        break;
    }

    return D;
  } 

  // Recursive
  Eigen::Vector2d p = P.back();
  P.pop_back();
  Eigen::Vector3d D = welzlMinimumCircle(P, R);
  if ((p - D.segment(0, 2)).norm() < D.z()) {
    return D;
  }

  R.push_back(p);
  return welzlMinimumCircle(P, R);
}


// Compute swing apex by ground and hip height
double LocalFootstepPlanner::computeSwingApex(
    int leg_idx, const Eigen::VectorXd &body_plan,
    const Eigen::Vector3d &foot_position_prev,
    const Eigen::Vector3d &foot_position_next) {
  // Compute hip height
  Eigen::Vector3d nominal_hip_pos_world;
  quadKD_->worldToNominalHipFKWorldFrame(leg_idx, body_plan.segment(0, 3),
                                      body_plan.segment(3, 3), nominal_hip_pos_world);
  double hip_height = nominal_hip_pos_world(2); // 髋关节高度
  double max_extension = 0.1; // 最大伸展距离,足底不能超过这个值

  // Compute swing apex，摆动顶点，即足底离地面的最大高度
  double swing_apex =
      std::min(ground_clearance_ - toe_radius_ +
                   std::max(foot_position_prev.z(), foot_position_next.z()),
               hip_height - hip_clearance_);
  swing_apex = std::max(swing_apex, hip_height - max_extension);

  return swing_apex;
}
