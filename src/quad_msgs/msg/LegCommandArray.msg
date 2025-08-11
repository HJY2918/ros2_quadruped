# This is a message of leg commands for each leg on quad. The order is in FR FL RR RL.
#
# Accurate timing information is stored in the header

std_msgs/Header header

LegCommand[] leg_commands # (0 = FL, 1 = FR, 2 = RL, 3 = RR)
