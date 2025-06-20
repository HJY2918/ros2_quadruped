# This is a message to hold the state of all feet of a legged robot
#
# The states of each foot are stored in a vector of FootState messages
# (0 = FR, 1 = FL, 2 = RR, 3 = RL).
# Accurate timing information is stored in the header

std_msgs/Header header
uint32 traj_index
quad_msgs/FootState[] feet