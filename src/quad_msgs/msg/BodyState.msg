# This is a message to hold a robot body state
#
# The body state is defined as an pose and twist messages
# Accurate timing information is stored in the header

std_msgs/Header header
uint32 traj_index
geometry_msgs/Pose pose #  position and orientation of the body Pose.position.x Pose.position.y Pose.position.z Pose.orientation.x Pose.orientation.y Pose.orientation.z Pose.orientation.w
geometry_msgs/Twist twist # linear and angular velocity of the body Twist.linear.x Twist.linear.y Twist.linear.z Twist.angular.x Twist.angular.y Twist.angular.z
