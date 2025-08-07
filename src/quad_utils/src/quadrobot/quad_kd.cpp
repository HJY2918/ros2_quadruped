#include <iostream>

#include <quad_utils/quadrobot/quad_kd.hpp>

namespace quad_utils
{



void QUADKD::updateContactFrameIds(const CtactStatusType &contact)
{
    contactFrameIds_cur.clear();
    contactFootIds_cur.clear();
    for (size_t foot(0); foot < 4; ++foot)
    {
        if (contact[foot] > 0)
        {
            contactFrameIds_cur.push_back(contactFootFrameIds[foot]);
            contactFootIds_cur.push_back(foot);
        }
    }
    N_contacts = contactFrameIds_cur.size();
}

void QUADKD::get_contactFootHeights(
    DVec<double> &EE_heights,
    const StateType &x,
    const CtactStatusType &contact)
{
    if (contact.sum() > 0)
    {
        updateContactFrameIds(contact);
        EE_heights.setZero(N_contacts);
        pinocchio::forwardKinematics(pin_model, pin_data, x.head<nq>());
        for (size_t i = 0; i < N_contacts; i++)
        {
            pinocchio::updateFramePlacement(pin_model, pin_data, contactFrameIds_cur[i]);
            EE_heights[i] = pin_data.oMf[contactFrameIds_cur[i]].translation()[2];
        }
    }
}

void QUADKD::get_footXYPositions(
    VecM<double, 8> &EE_XY,
    const StateType &x)
{
    EE_XY.setZero();
    pinocchio::forwardKinematics(pin_model, pin_data, x.head<nq>());
    for (size_t i = 0; i < 4; i++)
    {
        pinocchio::updateFramePlacement(pin_model, pin_data, contactFootFrameIds[i]);
        EE_XY.segment<2>(2 * i) = pin_data.oMf[contactFootFrameIds[i]].translation().head<2>();
    }
}

void QUADKD::get_footPositions(
    VecM<double, 3> EE_pos[4],
    const StateType &x)
{
    pinocchio::forwardKinematics(pin_model, pin_data, x.head<nq>());
    for (size_t i = 0; i < 4; i++)
    {
        pinocchio::updateFramePlacement(pin_model, pin_data, contactFootFrameIds[i]);
        EE_pos[i] = pin_data.oMf[contactFootFrameIds[i]].translation();
    }
}


void QUADKD::get_foot2BPositions(VecM<double, 3> EE_pos[4],
    const StateType &x)
{
    // 直接从 x 中取出数据并赋值给临时变量
    VecM<double, nq> q_temp = x.head<nq>();  // 取出头部前 nq 个元素，并赋给非 const 临时变量
    VecM<double, nv> v_temp = x.tail<nv>();  // 取出尾部前 nv 个元素，并赋给非 const 临时变量
    // 身体的位姿/速度和角速度设为0
    q_temp.head<7>().setZero();
    q_temp[6] = 1.0; // 四元数的w 
    v_temp.head<6>().setZero();
    
    pinocchio::forwardKinematics(pin_model, pin_data, q_temp, v_temp);
    for (size_t i = 0; i < 4; i++)
    {
        pinocchio::updateFramePlacement(pin_model, pin_data, contactFootFrameIds[i]);
        EE_pos[i] = pin_data.oMf[contactFootFrameIds[i]].translation();
        // pinocchio::updateFramePlacement(pin_model, pin_data, contactFootFrameIds[i]);
        //  // 获取身体坐标系到世界坐标系的变换矩阵 0T1
        // Eigen::Affine3d body_in_world = pin_data.oMf[bodyFrameId];
        // // 获取足端相对于世界坐标系的变换矩阵 0T2 = 0T1 * 1T2
        // Eigen::Affine3d foot_in_world = pin_data.oMf[contactFootFrameIds[i]];
        // // 计算足端相对于身体坐标系的变换 1T2 = 0T1_inv * 0T2   
        // Eigen::Affine3d foot_in_body = body_in_world.inverse() * foot_in_world;
        // // 获取相对于身体坐标系的足端位置
        // EE_pos[i] = foot_in_body.translation().head<3>();
    }
    
}

void QUADKD::get_footVelocities(
    VecM<double,3> EE_vel[4], 
    const StateType &x)
{
    const auto& q_temp = x.head<nq>();
    const auto& v_temp = x.tail<nv>();
    pinocchio::forwardKinematics(pin_model, pin_data, q_temp, v_temp);
    for (size_t i = 0; i < 4; i++)
    {
        pinocchio::updateFramePlacement(pin_model, pin_data, contactFootFrameIds[i]);        

        EE_vel[i] = pinocchio::getFrameVelocity(pin_model, pin_data, contactFootFrameIds[i], pinocchio::LOCAL_WORLD_ALIGNED).toVector().head(3);        
    }
}

void QUADKD::get_foot2BVelocities(
    VecM<double,3> EE_vel[4],
    const StateType &x)
{
    // 直接从 x 中取出数据并赋值给临时变量
    VecM<double, nq> q_temp = x.head<nq>();  // 取出头部前 nq 个元素，并赋给非 const 临时变量
    VecM<double, nv> v_temp = x.tail<nv>();  // 取出尾部前 nv 个元素，并赋给非 const 临时变量
    // 身体的位姿/速度和角速度设为0
    q_temp.head<7>().setZero();  
    q_temp[6] = 1.0; // 四元数的w 
    v_temp.head<6>().setZero();
    
    pinocchio::forwardKinematics(pin_model, pin_data, q_temp, v_temp);
    for (size_t i = 0; i < 4; i++)
    {
        pinocchio::updateFramePlacement(pin_model, pin_data, contactFootFrameIds[i]);        
        // EE_vel[i] = pinocchio::getFrameVelocity(pin_model, pin_data, contactFootFrameIds[i], pinocchio::LOCAL_WORLD_ALIGNED).toVector().head(3);  
        EE_vel[i] = pinocchio::getFrameVelocity(pin_model, pin_data, contactFootFrameIds[i], pinocchio::LOCAL_WORLD_ALIGNED).toVector().head(3);
    }
}




void QUADKD::get_contactFootJacobians(
    DMat<double> &J_EE, 
    const StateType &x, 
    const CtactStatusType &contact
)
{
    if (contact.sum() > 0)
    {
        updateContactFrameIds(contact);
        pinocchio::computeJointJacobians(pin_model, pin_data, x.head<nq>());
        J_EE.setZero(3 * N_contacts, nv);
        for (size_t i(0); i < N_contacts; ++i)
        {
            // Get spatial Jacobian
            J_6D.setZero();
            pinocchio::getFrameJacobian(pin_model, pin_data, contactFrameIds_cur[i], pinocchio::LOCAL_WORLD_ALIGNED, J_6D);

            // The top three rows of spatial Jacian corresponds to translation
            J_EE.block(3 * i, 0, 3, pin_model.nv) = J_6D.topRows(3);
        }
    }
}

void QUADKD::get_footJacobiansBodyAngVel(MatMN<double, 12, nv> &jacobian,
    const VecM<double, nq>& q_data)
{
    pinocchio::computeJointJacobians(pin_model, pin_data, q_data);
    pinocchio::updateFramePlacements(pin_model, pin_data);
    jacobian.setZero();

    for (size_t i(0); i < 4; ++i)
    {
        

        // Get spatial Jacobian
        J_6D.setZero();
        pinocchio::getFrameJacobian(pin_model, pin_data, contactFootFrameIds[i], pinocchio::LOCAL_WORLD_ALIGNED, J_6D);

        // The top three rows of spatial Jacian corresponds to translation
        jacobian.block(3 * i, 0, 3, 18) = J_6D.topRows(3); 
    }
}

void QUADKD::printModelInfo()
{
    // Print model information
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "--------------- Model Information -----------------");
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Robot name: %s", pin_model.name.c_str());
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Number of joints: %d", pin_model.njoints);
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Number of bodies: %d", pin_model.nbodies);
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Number of position variables nq: %d", pin_model.nq);
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Number of velocity variables nv: %d", pin_model.nv);

    // 打印关节信息
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "--------------- Joint Information -----------------");
    for (int j = 0; j < pin_model.njoints; ++j) {
        RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Joint %d name: %s", j, pin_model.names[j].c_str());
    }

    // 打印帧信息
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "--------------- Frame Information -----------------");
    for (const auto& frame : pin_model.frames) {
        RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Frame id: %ld Frame name: %s", pin_model.getFrameId(frame.name), frame.name.c_str());
    }

    // 打印接触信息
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "--------------- Current Contact Information -----------------");
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Number of contacts: %d", N_contacts);
    for (const auto& f : contactFootFrameIds) {
        RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "contactFrameId = %ld frameName: %s", f, pin_model.frames[f].name.c_str());
    }
}



bool QUADKD::worldToFootIK_WorldFrame(int leg_index,
                                  const Eigen::Vector3d &body_pos,
                                  const Eigen::Vector3d &body_rpy,
                                  const Vec3<double> &foot_pos_world,
                                  Vec3<double> &joint_state)
{
    tf2::Quaternion quat_tf;
    geometry_msgs::msg::Quaternion quat_msg;
    quat_tf.setRPY(body_rpy[0], body_rpy[1], body_rpy[2]);
    Eigen::VectorXd q(nq);  // 例如，包含机器人所有关节的位置
    q.setZero();
    q(0) = body_pos[0];  // 位置 x
    q(1) = body_pos[1];  // 位置 y
    q(2) = body_pos[2];  // 位置 z
    q(3) = quat_tf.x();  // 四元数 x
    q(4) = quat_tf.y();  // 四元数 y
    q(5) = quat_tf.z();  // 四元数 z
    q(6) = quat_tf.w();  // 四元数 w

    // 使用 Pinocchio 进行前向运动学计算，获取机器人的当前状态
    pinocchio::forwardKinematics(pin_model, pin_data, q);
    pinocchio::updateFramePlacements(pin_model, pin_data);  // <--- 必须的！
    
    // 计算脚的位置在腿基坐标系中的位置
    Vec3<double> foot_pos_legbase;

    // 通过前向运动学计算，获取每个关节（hip）的姿态， 即每条腿的基座legbase
    pinocchio::SE3 legbase_to_world = pin_data.oMf[hipFrameIds[leg_index]];  // 获取腿hip在世界坐标系中的位姿

    // 将脚的目标位置（在世界坐标系中）转换为腿基坐标系中的位置
    pinocchio::SE3 foot_target;
    foot_target.translation() = foot_pos_world;
    foot_target.rotation() = I3;
    foot_pos_legbase = (legbase_to_world.inverse() * foot_target).translation();
    // 调用 legbaseToFootIK_LegbaseFrame 来计算关节状态
    //输出leg_index, legbase_to_world.translation(), foot_pos_legbase 
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "leg_index: %d, legbase_to_world: %f %f %f, foot_pos_legbase: %f %f %f", leg_index, legbase_to_world.translation()[0], legbase_to_world.translation()[1], legbase_to_world.translation()[2], foot_pos_legbase[0], foot_pos_legbase[1], foot_pos_legbase[2]);
    
    return legbaseToFootIK_LegbaseFrame(leg_index, foot_pos_legbase, joint_state);

    // const auto& q_temp = x.head<nq>();
    // const auto& v_temp = x.tail<nv>();
    // pinocchio::forwardKinematics(pin_model, pin_data, q_temp, v_temp);

    // // set the foot target in world frame
    // pinocchio::SE3 foot_target;
    // foot_target.translation() = foot_pos_world;
    // foot_target.rotation() = I3;

    // bool success = pinocchio::inver
    // contactFootFrameIds[leg_index]

}

bool QUADKD::legbaseToFootIK_LegbaseFrame(int leg_index,
                                       const Vec3<double> &foot_pos_legbase,
                                       Vec3<double> &joint_state)
{
    // int base_index = 7 + 3 * leg_index; // 腿leg_index的index

    // KDL::Frame frame_leg;
    // frame_leg.p = KDL::Vector(foot_pos_legbase[0], foot_pos_legbase[1], foot_pos_legbase[2]);
    // frame_leg.M = KDL::Rotation::Identity();

    // // 当前腿的关节角度作为初始猜测
    // KDL::JntArray q_init(3);
    // q_init(0) = x[base_index];  
    // q_init(1) = x[base_index + 1];
    // q_init(2) = x[base_index + 2];
    // KDL::JntArray q(3);
    // int result = ik_pose_solvers_[leg_index]->CartToJnt(q_init, frame_leg, q);
    // if (result >= 0) {
    //     joint_state[0] = q(0);
    //     joint_state[1] = q(1);
    //     joint_state[2] = q(2);
    //     return true;  // IK求解成功
    // }
    // return false;  // IK求解失败
    float _sideSign;
    // leg_index 的顺序是0 - FL,1- FR,2- RL,3-RR
    if (leg_index == 1 || leg_index == 3)
        _sideSign = -1; // 右侧腿
    else if (leg_index == 0 || leg_index == 2)
        _sideSign = 1; // 左侧腿
    else{
        RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Invalid leg index: %d", leg_index);
        return false; // 无效的腿索引
    }

    float q1, q2, q3; // Hip, Thigh, Calf
    float b2y, b3z, b4z, a, b, c;
    // Go2 腿连杆长度数据
    const float _abadLinkLength = 0.0955;
    const float _hipLinkLength = 0.213;
    const float _kneeLinkLength = 0.213;


    b2y = _abadLinkLength * _sideSign;
    b3z = -_hipLinkLength;
    b4z = -_kneeLinkLength;
    a = _abadLinkLength;
    c = sqrt(pow(foot_pos_legbase[0], 2) + pow(foot_pos_legbase[1], 2) + pow(foot_pos_legbase[2], 2)); // whole length
    b = sqrt(pow(c, 2) - pow(a, 2)); // distance between shoulder and footpoint

    float L = sqrt(pow(foot_pos_legbase[1],2)+pow(foot_pos_legbase[2],2)-pow(b2y,2));
    q1 = atan2(foot_pos_legbase[2]*b2y+foot_pos_legbase[1]*L, foot_pos_legbase[1]*b2y-foot_pos_legbase[2]*L);

    float temp;
    temp = (pow(b3z, 2) + pow(b4z, 2) - pow(b, 2))/(2*fabs(b3z*b4z));
    if(temp>1) temp = 1;
    if(temp<-1) temp = -1;
    q3 = acos(temp); //0~pi
    q3 = -(M_PI - q3); 

    float a1, a2, m1, m2;
    a1 = foot_pos_legbase[1]*sin(q1) - foot_pos_legbase[2]*cos(q1);
    a2 = foot_pos_legbase[0];
    m1 = b4z*sin(q3);
    m2 = b3z + b4z*cos(q3);
    q2 = atan2(m1*a1+m2*a2, m1*a2-m2*a1);

    joint_state[0] = q1;
    joint_state[1] = q2;
    joint_state[2] = q3;

    // 输出leg_index，foot_pos_legbase，joint_state
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "leg_index: %d, joint_state: [%f, %f, %f]", leg_index, joint_state[0], joint_state[1], joint_state[2]);
    return true;  // IK求解成功

}


void QUADKD::worldToNominalHipFKWorldFrame(
    int leg_index, const Eigen::Vector3d &body_pos,
    const Eigen::Vector3d &body_rpy,
    Eigen::Vector3d &nominal_hip_pos_world){
    // Compute transforms
   // Transform from RPY to quat msg
    tf2::Quaternion quat_tf;
    geometry_msgs::msg::Quaternion quat_msg;
    quat_tf.setRPY(body_rpy[0], body_rpy[1], body_rpy[2]);
    Eigen::VectorXd q(nq);  // 例如，包含机器人所有关节的位置
    q.setZero();
    q(0) = body_pos[0];  // 位置 x
    q(1) = body_pos[1];  // 位置 y
    q(2) = body_pos[2];  // 位置 z
    q(3) = quat_tf.x();  // 四元数 x
    q(4) = quat_tf.y();  // 四元数 y
    q(5) = quat_tf.z();  // 四元数 z
    q(6) = quat_tf.w();  // 四元数 w

    // 使用 Pinocchio 进行前向运动学计算，获取机器人的当前状态
    pinocchio::forwardKinematics(pin_model, pin_data, q);
    pinocchio::updateFramePlacements(pin_model, pin_data);  // <--- 必须的！

    // Compute transform from body to legbase
    nominal_hip_pos_world = pin_data.oMf[thighFrameIds[leg_index]].translation();  // 获取该关节的位置

}

//  void QUADKD::getJacobianGenCoord(const StateType &x,
//                              DMat<double> &jacobian)
// {
//     // pinocchio uses Jacobian w.r.t. floating base angular velocity in body frame,
//     // which is multiplied by Jacobian to map it to Euler angle change rate here
//     // 使用 Pinocchio 计算机器人关节的雅可比矩阵
//     // 使用 Pinocchio 计算机器人关节的雅可比矩阵
//     pinocchio::computeJointJacobians(pin_model, pin_data, x.head<nq>());
    
//     // 获取机器人状态中的位置和速度
//     Vec3<double> body_pos = x.head<3>();  // 提取机器人的位置
//     Vec3<double> body_rpy = x.segment<3>(3);  // 提取机器人的姿态（roll, pitch, yaw）

//     // 对于每个脚，计算其雅可比矩阵
//     for (size_t i = 0; i < 4; ++i) {
//         // 获取每个脚的雅可比矩阵
//         pinocchio::updateFramePlacement(pin_model, pin_data, contactFootFrameIds[i]);

//         // 获取空间雅可比矩阵（6D：3个平移自由度 + 3个旋转自由度）
//         J_6D.setZero();  // 空间雅可比矩阵
//         pinocchio::getFrameJacobian(pin_model, pin_data, contactFootFrameIds[i], pinocchio::LOCAL_WORLD_ALIGNED, J_6D);

//         // 提取雅可比矩阵的前三行，表示与脚部的平移相关的部分
//         Eigen::MatrixXd J_translation = J_6D.topRows(3);

//         // 计算浮动基角速度转换矩阵
//         Eigen::MatrixXd transform_jac(3, 3);
//         transform_jac << 1, 0, -sin(body_rpy[2]),
//                          0, cos(body_rpy[0]), cos(body_rpy[2]) * sin(body_rpy[0]),
//                          0, -sin(body_rpy[0]), cos(body_rpy[0]) * cos(body_rpy[2]);

//         // 更新雅可比矩阵：乘以旋转矩阵，转换为欧拉角的变化率
//         jacobian.block(3 * i, 15, 3, 3) = J_translation * transform_jac;
//     }
// }



void QUADKD::computeInverseDynamics(const StateType &x,
                                const Eigen::VectorXd &foot_acc,
                                const Eigen::VectorXd &grf,
                                const std::vector<int> &contact_mode,
                                Eigen::VectorXd &tau)
{
    // 直接从 x 中取出数据并赋值给临时变量
    VecM<double, nq> q_temp = x.head<nq>();  // 取出头部前 nq 个元素，并赋给非 const 临时变量
    VecM<double, nv> v_temp = x.tail<nv>();  // 取出尾部前 nv 个元素，并赋给非 const 临时变量

    // Compute jacobians
    MatMN<double, 12, 18> jacobian; // nu = 12 rows for 4 feet, nv = 18 columns for full state
    get_footJacobiansBodyAngVel(jacobian, q_temp);
    
    // Compute the equivalent force in generalized coordinates
    Eigen::VectorXd tau_stance = -jacobian.transpose() * grf; // 18 x 1 vector
    // Eigen::VectorXd tau_stance = -jacobian.block(0, np, 12, 12).transpose() * grf;

    // Compute 运动方程
    pinocchio::crba(pin_model, pin_data, q_temp);  // 计算惯性矩阵M(q),pin_data.M(上三角惯性矩阵)
    pin_data.M.transpose().triangularView<Eigen::Upper>() = pin_data.M.triangularView<Eigen::Upper>(); // 将上三角矩阵转化为对角矩阵，完整的pin_date.M
    pinocchio::nonLinearEffects(pin_model, pin_data, q_temp, v_temp);  // 计算非线性效应,pin_model.nle(科里奥利和重力项)

    // 计算 J_dot * q_dot
    // Run forward kinematics, and compute the drift term Jdot * qdot
    pinocchio::forwardKinematics(pin_model, pin_data, q_temp, v_temp, VecM<double, nv>::Zero());
    pinocchio::updateFramePlacements(pin_model, pin_data);  // <--- 必须的！
    VecM<double, 12> foot_acc_J_dot; 
    for (size_t i = 0; i < 4; i++) {
        // Linear component of spatial acceleration
        foot_acc_J_dot.segment(3 * i, 3) =
            pinocchio::getFrameAcceleration(pin_model, pin_data, contactFootFrameIds[i], pinocchio::LOCAL_WORLD_ALIGNED).linear(); // 获取每个脚的加速度
    }

    // Compute constraint Jacobian A and A_dot*q_dot
    int constraints_num =
        3 * std::count(contact_mode.begin(), contact_mode.end(), true);
    Eigen::MatrixXd A(constraints_num, nv);
    Eigen::VectorXd A_dotq_dot(constraints_num);
    int constraints_count = 0;
    for (size_t i = 0; i < 4; i++) {
        if (contact_mode.at(i)) {
            A.block(3 * constraints_count, 0, 3, nv) =
                jacobian.block(3 * i, 0, 3, nv);
            A_dotq_dot.segment(3 * constraints_count, 3) =
                foot_acc_J_dot.segment(3 * i, 3);
            constraints_count++;
        }
    }

    // Compute J_dot*q_dot
    Eigen::VectorXd foot_acc_q_ddot = foot_acc - foot_acc_J_dot;

    // Compuate damped jacobian inverser
    Eigen::MatrixXd jacobian_inv =
        math_utils::sdlsInv(jacobian.block(0, np, 12, 12));

    // In the EOM, we know M, N, tau_grf, and a = J_b*q_ddot_b + J_l*q_ddot_l,
    // we need to solve q_ddot_b and tau_swing
    Eigen::MatrixXd blk_mat =
        Eigen::MatrixXd::Zero(nv + constraints_num, nv + constraints_num);
    blk_mat.block(0, 0, np, np) =
        -pin_data.M.block(0, 0, np, np) +
        pin_data.M.block(0, np, np, 12) * jacobian_inv * jacobian.block(0, 0, 12, np);
    blk_mat.block(np, 0, 12, np) =
        -pin_data.M.block(np, 0, 12, np) +
        pin_data.M.block(np, np, 12, 12) * jacobian_inv * jacobian.block(0, 0, 12, np);
    // Fill the diagonal blocks for the stance legs
    for (size_t i = 0; i < 4; i++) {
        if (!contact_mode.at(i)) {
            blk_mat.block(3 * i + np, 3 * i + np, 3, 3).diagonal().fill(1);
        }
    }

    blk_mat.block(0, nv, nv, constraints_num) = -A.transpose();
    blk_mat.block(nv, 0, constraints_num, np) =
        -A.leftCols(np) +
        A.rightCols(12) * jacobian_inv * jacobian.block(0, 0, 12, np);
    
    // Perform inverse dynamics
    Eigen::VectorXd tau_swing(12), blk_sol(nv + constraints_num),
        blk_vec(nv + constraints_num);
    blk_vec.segment(0, np) << pin_data.nle.segment(0, np) + pin_data.M.block(0, np, np, 12) *
                                                   jacobian_inv *
                                                   foot_acc_q_ddot;
    blk_vec.segment(np, 12) << pin_data.nle.segment(np, 12) +
                                  pin_data.M.block(np, np, 12, 12) * jacobian_inv *
                                      foot_acc_q_ddot -
                                  tau_stance.segment(np, 12);
    blk_vec.segment(nv, constraints_num)
        << A_dotq_dot + A.rightCols(12) * jacobian_inv * foot_acc_q_ddot;
    blk_sol = blk_mat.bdcSvd(Eigen::ComputeThinU | Eigen::ComputeThinV)
                  .solve(blk_vec);
    tau_swing = blk_sol.segment(np, 12);

    // Convert the order back
    for (size_t i = 0; i < 4; i++) {
        if (contact_mode.at(i)) {
            tau.segment(3 * i, 3) =
                tau_stance.segment(np + 3 * i, 3);
            // tau.segment(3 * i, 3) =
            //     tau_stance.segment(3 * i, 3);
        } else {
            tau.segment(3 * i, 3) =
                tau_swing.segment(3 * i, 3);
        }
    }

    // Check inf or nan
    if (!(tau.array() == tau.array()).all() ||
        !((tau - tau).array() == (tau - tau).array()).all()) {
        tau.setZero();
    }
    
}

void QUADKD::computeTorque(const StateType &x, const Eigen::VectorXd &grf, Eigen::VectorXd &tau)
{
    std::vector<std::shared_ptr<KDL::ChainJntToJacSolver>> jac_solvers_;
    std::vector<KDL::Chain> chains_ = {fl_chain_, fr_chain_, rl_chain_, rr_chain_};
    for (int i = 0; i < 4; i++) {
        jac_solvers_.push_back(std::make_shared<KDL::ChainJntToJacSolver>(chains_[i]));
    }
    

    for (int i = 0; i < 4; i++) {
        // Compute the Jacobian
        KDL::Jacobian jacobian(chains_[i].getNrOfJoints());
        KDL::JntArray joint_positions(chains_[i].getNrOfJoints());
        for (int j = 0; j < chains_[i].getNrOfJoints(); j++) {
            joint_positions(j) = x(7+ 3 * i + j);
        }
        jac_solvers_[i]->JntToJac(joint_positions, jacobian);
        // Compute the torque
        Vec3<double> grfi = grf.segment<3>(3 * i);
        tau.segment<3>(3 * i) = - jacobian.data.topRows(3).transpose() * grfi;
    }

}


bool QUADKD::convertCentroidalToFullBody(const StateType &x,
                                         const DVec<double> &foot_positions,
                                         const DVec<double> &foot_velocities,
                                         const DVec<double> &grfs,
                                         DVec<double> &joint_positions,
                                         DVec<double> &joint_velocities,
                                         DVec<double> &torques) 
{
    // Assume the conversion is exact unless a check below fails
    bool is_exact = true;
    VecM<double, nq> q_temp = x.head<nq>();
    VecM<double, nv> v_temp = x.tail<nv>();
    // // Extract kinematic quantities (position and orientation from body_state)
    Vec3<double> body_pos = x.head<3>();
    Vec4<double> body_quat = x.segment<4>(3);
    Mat3<double> Rot = math::quadToRotMat(body_quat);
    Vec3<double> body_rpy = math::rotMatToRPY(Rot);

    // Vec3<double> body_rpy = x.segment<3>(3);
    auto t_start = std::chrono::steady_clock::now();
    // Perform IK for each leg
    for (int i = 0; i < 4; i++) {
        Vec3<double> leg_joint_state;
        Vec3<double> foot_pos_world = foot_positions.segment<3>(3 * i);

        // Perform inverse kinematics for each foot
        is_exact = is_exact && worldToFootIK_WorldFrame(i, body_pos, body_rpy, foot_pos_world, leg_joint_state);

        // Store the joint positions
        joint_positions.segment<3>(3 * i) = leg_joint_state;

    }

    auto t_ik = std::chrono::steady_clock::now();

    // Compute joint velocities using Jacobian
    MatMN<double, 12, 18> jacobian; // nu = 12 rows for 4 feet, nq = 19 columns for full state
    get_footJacobiansBodyAngVel(jacobian, q_temp);
    
    auto t_jacob = std::chrono::steady_clock::now();

    joint_velocities = jacobian.rightCols(nu).colPivHouseholderQr().solve(
            foot_velocities - jacobian.leftCols(np) * v_temp.head(np));
    
    auto t_ik_vel = std::chrono::steady_clock::now();

    torques = -jacobian.rightCols(nu).transpose() * grfs;

    auto t_id = std::chrono::steady_clock::now();

    std::chrono::duration<double> t_diff_ik =
        std::chrono::duration_cast<std::chrono::duration<double>>(t_ik -
                                                                  t_start);
    std::chrono::duration<double> t_diff_jacob =
        std::chrono::duration_cast<std::chrono::duration<double>>(t_jacob -
                                                                  t_ik);
    std::chrono::duration<double> t_diff_ik_vel =
        std::chrono::duration_cast<std::chrono::duration<double>>(t_ik_vel -
                                                                  t_jacob);
    std::chrono::duration<double> t_diff_id =
        std::chrono::duration_cast<std::chrono::duration<double>>(t_id -
                                                                  t_ik_vel);

    return is_exact;
}


} // namespace quad_utils