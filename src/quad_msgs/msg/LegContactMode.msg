# This is a message to hold contact mode of one leg
std_msgs/Header header

float32 contact_prob # Probability of contact with the ground, 0.0 to 1.0
bool contact_state  # True if the leg is in contact with the ground
# geometry_msgs/Vector3 contact_forces #fx,fy,fz Unitree just have one DoF
float32 contact_forces 
