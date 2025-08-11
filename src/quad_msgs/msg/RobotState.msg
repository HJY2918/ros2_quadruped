# This is a message to hold a robot state
#
# The state is defined as an Odometry message with the body odometry, and a JointState message with joint positions and velocities
# Accurate timing information is stored in the header

std_msgs/Header header
uint32 traj_index
quad_msgs/BodyState body # BodyState message containing the state of the robot body
sensor_msgs/JointState joints # JointState message containing joint positions and velocities
quad_msgs/MultiFootState feet # MultiFootState message containing the state of all feet