# This is a message to hold a discrete foot plan for multiple robot feet
#
# The plans of each foot are stored in a vector of FootPlanDiscrete messages
# (0 = FR, 1 = FL, 2 = RR, 3 = RL).
# Accurate timing information to localize the plans is stored in the header

std_msgs/Header header
quad_msgs/FootPlanDiscrete[] feet