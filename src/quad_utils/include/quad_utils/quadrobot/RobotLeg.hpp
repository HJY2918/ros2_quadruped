#ifndef ROBOTLEG_HPP
#define ROBOTLEG_HPP

#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/contact-jacobian.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/multibody/data.hpp>

class RobotLeg {
public:
    explicit RobotLeg(const pinocchio::Model &model, const std::string &frame_name);

    ~RobotLeg() = default;

    /**
     * Use forward kinematic to calculate the Pose of End effector to Body frame.
     * @param joint_positions Leg joint positions
     * @return Pose of End effector to Body frame
     */
    [[nodiscard]] pinocchio::SE3 calcPEe2B(const Eigen::VectorXd &joint_positions) const;

    /**
     * Use inverse kinematic to calculate the joint positions.
     * @param pEe target position of end effector
     * @param q_init current joint positions
     * @return target joint positions
     */
    [[nodiscard]] Eigen::VectorXd calcQ(const pinocchio::SE3 &pEe, const Eigen::VectorXd &q_init) const;

    /**
     * Calculate the current jacobian matrix.
     * @param joint_positions Leg joint positions
     * @return jacobian matrix
     */
    [[nodiscard]] Eigen::MatrixXd calcJaco(const Eigen::VectorXd &joint_positions) const;

    /**
     * Calculate the torque based on joint positions and end force
     * @param joint_positions current joint positions
     * @param force foot end force
     * @return joint torque
     */
    [[nodiscard]] Eigen::VectorXd calcTorque(const Eigen::VectorXd &joint_positions, const Eigen::Vector3d &force) const;

protected:
    pinocchio::Model model_;
    pinocchio::FrameIndex frame_idx_;
    pinocchio::Data data_;
};

#endif //ROBOTLEG_HPP
