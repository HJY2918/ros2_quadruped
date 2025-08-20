import sqlite3
from robot_state_msgs.msg import State  # 或 Trajectory，根据需要选择
from rclpy.serialization import deserialize_message
import rclpy