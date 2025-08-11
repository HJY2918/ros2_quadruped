// #include "quad_utils/RobotLeg.hpp"

// RobotLeg::RobotLeg(const pinocchio::Model &model, const std::string &frame_name)
//     : model_(model), frame_idx_(model.getFrameId(frame_name)) {
//     data_ = pinocchio::Data(model_);
// }

// pinocchio::SE3 RobotLeg::calcPEe2B(const Eigen::VectorXd &joint_positions) const {
//     pinocchio::forwardKinematics(model_, data_, joint_positions);
//     return data_.oMi[frame_idx_];
// }

// Eigen::VectorXd RobotLeg::calcQ(const pinocchio::SE3 &pEe, const Eigen::VectorXd &q_init) const {
//     // Use Inverse Kinematics (IK) solver, if available in Pinocchio or implement one
//     Eigen::VectorXd q = q_init;  // Dummy, replace with actual IK computation
//     return q;
// }

// Eigen::MatrixXd RobotLeg::calcJaco(const Eigen::VectorXd &joint_positions) const {
//     pinocchio::forwardKinematics(model_, data_, joint_positions);
//     return pinocchio::computeJointJacobians(model_, data_, joint_positions, frame_idx_);
// }

// Eigen::VectorXd RobotLeg::calcTorque(const Eigen::VectorXd &joint_positions, const Eigen::Vector3d &force) const {
//     Eigen::MatrixXd jacobian = calcJaco(joint_positions);
//     Eigen::VectorXd torque = jacobian.transpose() * force;
//     return torque;
// }
