import sqlite3
from rclpy.serialization import deserialize_message
import rclpy
import csv
import os  # 用于文件路径操作
from quad_msgs.msg import RobotState
from quad_msgs.msg import RobotPlan
from quad_msgs.msg import GRFArray
from quad_msgs.msg import LegCommandArray  # <--- 新增导入指令数组消息类型

# 映射话题名到消息类型
TOPIC_TYPE_MAP = {
    '/leg_controller/grf_array': GRFArray,
    '/leg_controller/robot_state_topic': RobotState,
    '/local_planner/reference_state': RobotState,
    '/leg_controller/trajectry_robot_state': RobotState,
    '/local_planner/robot_plan': RobotPlan,
    '/leg_controller/leg_command_array': LegCommandArray  # <--- 新增话题映射
}

def read_and_process_db3_multiple_files(db_path, output_dir):
    rclpy.init()

    # 如果输出目录不存在则创建
    if not os.path.exists(output_dir):
        os.makedirs(output_dir)

    try:
        conn = sqlite3.connect(db_path)
        cursor = conn.cursor()

        # 遍历每个话题，并为每个话题生成一个 CSV 文件
        for topic_name, msg_type in TOPIC_TYPE_MAP.items():
            # 为当前话题生成文件名，例如 'grf_array.csv'
            csv_filename = topic_name.replace('/', '_').strip('_') + '.csv'
            csv_path = os.path.join(output_dir, csv_filename)

            with open(csv_path, mode='w', newline='') as csv_file:
                # 根据消息类型定义不同的列名
                if msg_type == GRFArray:
                    fieldnames = ['timestamp', 'grf_0_x', 'grf_0_y', 'grf_0_z',
                                  'grf_1_x', 'grf_1_y', 'grf_1_z',
                                  'grf_2_x', 'grf_2_y', 'grf_2_z',
                                  'grf_3_x', 'grf_3_y', 'grf_3_z']
                elif msg_type == RobotState:
                    if topic_name == '/leg_controller/robot_state_topic':
                        fieldnames = [
                            'timestamp', 
                            'position_x', 'position_y', 'position_z',
                            'orientation_x', 'orientation_y', 'orientation_z', 'orientation_w',
                            'velocity_x', 'velocity_y', 'velocity_z',
                            'omega_x', 'omega_y', 'omega_z',
                            'FL_hip_joint', 'FL_thigh_joint', 'FL_calf_joint',
                            'FR_hip_joint', 'FR_thigh_joint', 'FR_calf_joint',
                            'RL_hip_joint', 'RL_thigh_joint', 'RL_calf_joint',
                            'RR_hip_joint', 'RR_thigh_joint', 'RR_calf_joint',
                            'FL_hip_jointv', 'FL_thigh_jointv', 'FL_calf_jointv',
                            'FR_hip_jointv', 'FR_thigh_jointv', 'FR_calf_jointv',
                            'RL_hip_jointv', 'RL_thigh_jointv', 'RL_calf_jointv',
                            'RR_hip_jointv', 'RR_thigh_jointv', 'RR_calf_jointv',
                            # --- 新增实际测量力矩字段 ---
                            'FL_hip_jointe', 'FL_thigh_jointe', 'FL_calf_jointe',
                            'FR_hip_jointe', 'FR_thigh_jointe', 'FR_calf_jointe',
                            'RL_hip_jointe', 'RL_thigh_jointe', 'RL_calf_jointe',
                            'RR_hip_jointe', 'RR_thigh_jointe', 'RR_calf_jointe'
                        ]
                    elif topic_name == '/local_planner/reference_state': 
                        fieldnames = [
                            'timestamp', 
                            'position_d_x', 'position_d_y', 'position_d_z',
                            'orientation_d_x', 'orientation_d_y', 'orientation_d_z', 'orientation_d_w',
                            'velocity_d_x', 'velocity_d_y', 'velocity_d_z',
                            'omega_d_x', 'omega_d_y', 'omega_d_z'
                        ]
                    elif topic_name == '/leg_controller/trajectry_robot_state': 
                        fieldnames = [
                            'timestamp', 
                            'FL_hip_joint_d', 'FL_thigh_joint_d', 'FL_calf_joint_d',
                            'FR_hip_joint_d', 'FR_thigh_joint_d', 'FR_calf_joint_d',
                            'RL_hip_joint_d', 'RL_thigh_joint_d', 'RL_calf_joint_d',
                            'RR_hip_joint_d', 'RR_thigh_joint_d', 'RR_calf_joint_d',
                            'FL_hip_jointv_d', 'FL_thigh_jointv_d', 'FL_calf_jointv_d',
                            'FR_hip_jointv_d', 'FR_thigh_jointv_d', 'FR_calf_jointv_d',
                            'RL_hip_jointv_d', 'RL_thigh_jointv_d', 'RL_calf_jointv_d',
                            'RR_hip_jointv_d', 'RR_thigh_jointv_d', 'RR_calf_jointv_d'
                        ]
                    else:
                        fieldnames = ['timestamp']  

                elif msg_type == RobotPlan:
                    fieldnames = ['timestamp', 'compute_time']

                # --- 新增 LegCommandArray 表头逻辑 ---
                elif msg_type == LegCommandArray:
                    fieldnames = [
                        'timestamp',
                        'FL_hip_effort', 'FL_thigh_effort', 'FL_calf_effort',
                        'FR_hip_effort', 'FR_thigh_effort', 'FR_calf_effort',
                        'RL_hip_effort', 'RL_thigh_effort', 'RL_calf_effort',
                        'RR_hip_effort', 'RR_thigh_effort', 'RR_calf_effort'
                    ]

                writer = csv.DictWriter(csv_file, fieldnames=fieldnames)
                writer.writeheader()

                # 只查询当前话题的数据
                cursor.execute('''
                    SELECT m.timestamp, m.data
                    FROM messages m
                    JOIN topics t ON m.topic_id = t.id
                    WHERE t.name = ?
                    ORDER BY m.timestamp
                ''', (topic_name,))
                
                rows = cursor.fetchall()

                for timestamp, serialized_data in rows:
                    msg = deserialize_message(serialized_data, msg_type)
                    row_dict = {'timestamp': timestamp}

                    if msg_type == GRFArray:
                        if msg.vectors:
                            row_dict['grf_0_x'] = msg.vectors[0].x; row_dict['grf_0_y'] = msg.vectors[0].y; row_dict['grf_0_z'] = msg.vectors[0].z
                            row_dict['grf_1_x'] = msg.vectors[1].x; row_dict['grf_1_y'] = msg.vectors[1].y; row_dict['grf_1_z'] = msg.vectors[1].z
                            row_dict['grf_2_x'] = msg.vectors[2].x; row_dict['grf_2_y'] = msg.vectors[2].y; row_dict['grf_2_z'] = msg.vectors[2].z
                            row_dict['grf_3_x'] = msg.vectors[3].x; row_dict['grf_3_y'] = msg.vectors[3].y; row_dict['grf_3_z'] = msg.vectors[3].z

                    elif msg_type == RobotState:
                        if topic_name == '/leg_controller/robot_state_topic':
                            row_dict['position_x'] = msg.body.pose.position.x; row_dict['position_y'] = msg.body.pose.position.y; row_dict['position_z'] = msg.body.pose.position.z
                            row_dict['orientation_x'] = msg.body.pose.orientation.x; row_dict['orientation_y'] = msg.body.pose.orientation.y; row_dict['orientation_z'] = msg.body.pose.orientation.z; row_dict['orientation_w'] = msg.body.pose.orientation.w
                            row_dict['velocity_x'] = msg.body.twist.linear.x; row_dict['velocity_y'] = msg.body.twist.linear.y; row_dict['velocity_z'] = msg.body.twist.linear.z
                            row_dict['omega_x'] = msg.body.twist.angular.x; row_dict['omega_y'] = msg.body.twist.angular.y; row_dict['omega_z'] = msg.body.twist.angular.z
                            
                            row_dict['FL_hip_joint'] = msg.joints.position[0]; row_dict['FL_thigh_joint'] = msg.joints.position[1]; row_dict['FL_calf_joint'] = msg.joints.position[2]
                            row_dict['FR_hip_joint'] = msg.joints.position[3]; row_dict['FR_thigh_joint'] = msg.joints.position[4]; row_dict['FR_calf_joint'] = msg.joints.position[5]
                            row_dict['RL_hip_joint'] = msg.joints.position[6]; row_dict['RL_thigh_joint'] = msg.joints.position[7]; row_dict['RL_calf_joint'] = msg.joints.position[8]
                            row_dict['RR_hip_joint'] = msg.joints.position[9]; row_dict['RR_thigh_joint'] = msg.joints.position[10]; row_dict['RR_calf_joint'] = msg.joints.position[11]
                            
                            row_dict['FL_hip_jointv'] = msg.joints.velocity[0]; row_dict['FL_thigh_jointv'] = msg.joints.velocity[1]; row_dict['FL_calf_jointv'] = msg.joints.velocity[2]
                            row_dict['FR_hip_jointv'] = msg.joints.velocity[3]; row_dict['FR_thigh_jointv'] = msg.joints.velocity[4]; row_dict['FR_calf_jointv'] = msg.joints.velocity[5]
                            row_dict['RL_hip_jointv'] = msg.joints.velocity[6]; row_dict['RL_thigh_jointv'] = msg.joints.velocity[7]; row_dict['RL_calf_jointv'] = msg.joints.velocity[8]
                            row_dict['RR_hip_jointv'] = msg.joints.velocity[9]; row_dict['RR_thigh_jointv'] = msg.joints.velocity[10]; row_dict['RR_calf_jointv'] = msg.joints.velocity[11]
                            
                            # --- 新增解析实际测量力矩 ---
                            row_dict['FL_hip_jointe'] = msg.joints.effort[0]; row_dict['FL_thigh_jointe'] = msg.joints.effort[1]; row_dict['FL_calf_jointe'] = msg.joints.effort[2]
                            row_dict['FR_hip_jointe'] = msg.joints.effort[3]; row_dict['FR_thigh_jointe'] = msg.joints.effort[4]; row_dict['FR_calf_jointe'] = msg.joints.effort[5]
                            row_dict['RL_hip_jointe'] = msg.joints.effort[6]; row_dict['RL_thigh_jointe'] = msg.joints.effort[7]; row_dict['RL_calf_jointe'] = msg.joints.effort[8]
                            row_dict['RR_hip_jointe'] = msg.joints.effort[9]; row_dict['RR_thigh_jointe'] = msg.joints.effort[10]; row_dict['RR_calf_jointe'] = msg.joints.effort[11]

                        elif topic_name == '/local_planner/reference_state':
                            row_dict['position_d_x'] = msg.body.pose.position.x; row_dict['position_d_y'] = msg.body.pose.position.y; row_dict['position_d_z'] = msg.body.pose.position.z
                            row_dict['orientation_d_x'] = msg.body.pose.orientation.x; row_dict['orientation_d_y'] = msg.body.pose.orientation.y; row_dict['orientation_d_z'] = msg.body.pose.orientation.z; row_dict['orientation_d_w'] = msg.body.pose.orientation.w
                            row_dict['velocity_d_x'] = msg.body.twist.linear.x; row_dict['velocity_d_y'] = msg.body.twist.linear.y; row_dict['velocity_d_z'] = msg.body.twist.linear.z
                            row_dict['omega_d_x'] = msg.body.twist.angular.x; row_dict['omega_d_y'] = msg.body.twist.angular.y; row_dict['omega_d_z'] = msg.body.twist.angular.z
                        elif topic_name == '/leg_controller/trajectry_robot_state':
                            row_dict['FL_hip_joint_d'] = msg.joints.position[0]; row_dict['FL_thigh_joint_d'] = msg.joints.position[1]; row_dict['FL_calf_joint_d'] = msg.joints.position[2]
                            row_dict['FR_hip_joint_d'] = msg.joints.position[3]; row_dict['FR_thigh_joint_d'] = msg.joints.position[4]; row_dict['FR_calf_joint_d'] = msg.joints.position[5]
                            row_dict['RL_hip_joint_d'] = msg.joints.position[6]; row_dict['RL_thigh_joint_d'] = msg.joints.position[7]; row_dict['RL_calf_joint_d'] = msg.joints.position[8]
                            row_dict['RR_hip_joint_d'] = msg.joints.position[9]; row_dict['RR_thigh_joint_d'] = msg.joints.position[10]; row_dict['RR_calf_joint_d'] = msg.joints.position[11]
                            row_dict['FL_hip_jointv_d'] = msg.joints.velocity[0]; row_dict['FL_thigh_jointv_d'] = msg.joints.velocity[1]; row_dict['FL_calf_jointv_d'] = msg.joints.velocity[2]
                            row_dict['FR_hip_jointv_d'] = msg.joints.velocity[3]; row_dict['FR_thigh_jointv_d'] = msg.joints.velocity[4]; row_dict['FR_calf_jointv_d'] = msg.joints.velocity[5]
                            row_dict['RL_hip_jointv_d'] = msg.joints.velocity[6]; row_dict['RL_thigh_jointv_d'] = msg.joints.velocity[7]; row_dict['RL_calf_jointv_d'] = msg.joints.velocity[8]
                            row_dict['RR_hip_jointv_d'] = msg.joints.velocity[9]; row_dict['RR_thigh_jointv_d'] = msg.joints.velocity[10]; row_dict['RR_calf_jointv_d'] = msg.joints.velocity[11]

                    elif msg_type == RobotPlan:
                        row_dict['compute_time'] = msg.compute_time
                        
                    # --- 新增解析 LegCommandArray 逻辑 ---
                    elif msg_type == LegCommandArray:
                        if msg.leg_commands:
                            row_dict['FL_hip_effort'] = msg.leg_commands[0].motor_commands[0].effort
                            row_dict['FL_thigh_effort'] = msg.leg_commands[0].motor_commands[1].effort
                            row_dict['FL_calf_effort'] = msg.leg_commands[0].motor_commands[2].effort
                            row_dict['FR_hip_effort'] = msg.leg_commands[1].motor_commands[0].effort
                            row_dict['FR_thigh_effort'] = msg.leg_commands[1].motor_commands[1].effort
                            row_dict['FR_calf_effort'] = msg.leg_commands[1].motor_commands[2].effort
                            row_dict['RL_hip_effort'] = msg.leg_commands[2].motor_commands[0].effort
                            row_dict['RL_thigh_effort'] = msg.leg_commands[2].motor_commands[1].effort
                            row_dict['RL_calf_effort'] = msg.leg_commands[2].motor_commands[2].effort
                            row_dict['RR_hip_effort'] = msg.leg_commands[3].motor_commands[0].effort
                            row_dict['RR_thigh_effort'] = msg.leg_commands[3].motor_commands[1].effort
                            row_dict['RR_calf_effort'] = msg.leg_commands[3].motor_commands[2].effort

                    writer.writerow(row_dict)
        
        conn.close()

    except Exception as e:
        print(f"Error reading .db3 file: {e}")

    rclpy.shutdown()


if __name__ == "__main__":
    # db_path = '/home/hjy/ros2_quadruped/data/go2_data2_sim/go2_data2_sim_0.db3'
    # output_directory = './output_csvs_realrobot/go2_data2_sim'
    # db_path = '/home/hjy/ros2_quadruped/data/manifoldmpc_sim/manifoldmpc_sim_0.db3'
    # output_directory = './output_csvs_sim_compare/manifoldmpc_sim'
    # db_path = '/home/hjy/ros2_quadruped/data/rfmpc_sim/rfmpc_sim_0.db3'
    # output_directory = './output_csvs_sim_compare/rfmpc_sim'
    # db_path = '/home/hjy/ros2_quadruped/data/nmpc_sim/nmpc_sim_0.db3'
    # output_directory = './output_csvs_sim_compare/nmpc_sim'
    # db_path = '/home/hjy/ros2_quadruped/data/manifoldmpc_sim1/manifoldmpc_sim1_0.db3'
    # output_directory = './output_csvs_sim_compare/manifoldmpc_sim1'
    # db_path = '/home/hjy/ros2_quadruped/data/manifoldmpc_sim2/manifoldmpc_sim2_0.db3'
    # output_directory = './output_csvs_sim_compare/manifoldmpc_sim2'
    # db_path = '/home/hjy/ros2_quadruped/data/rfmpc_sim1/rfmpc_sim1_0.db3'
    # output_directory = './output_csvs_sim_compare/rfmpc_sim1'
    # db_path = '/home/hjy/ros2_quadruped/data/nmpc_sim1/nmpc_sim1_0.db3'
    # output_directory = './output_csvs_sim_compare/nmpc_sim1'
    # db_path = '/home/hjy/ros2_quadruped/data/manifoldmpc_sim_push/manifoldmpc_sim_push_0.db3'
    # output_directory = './output_csvs_sim_compare/manifoldmpc_sim_push'
    # db_path = '/home/hjy/ros2_quadruped/data/manifoldmpc_sim_push_0d8/manifoldmpc_sim_push_0d8_0.db3'
    # output_directory = './output_csvs_sim_compare/manifoldmpc_sim_push_0d8'
    # db_path = '/home/hjy/ros2_quadruped/data/manifoldmpc_sim_push_1d2/manifoldmpc_sim_push_1d2_0.db3'
    # output_directory = './output_csvs_sim_compare/manifoldmpc_sim_push_1d2'
    # db_path = '/home/hjy/ros2_quadruped/data/manifoldmpc_sim_push_1d4/manifoldmpc_sim_push_1d4_0.db3'
    # output_directory = './output_csvs_sim_compare/manifoldmpc_sim_push_1d4'
    # db_path = '/home/hjy/ros2_quadruped/data/rfmpc_sim_push/rfmpc_sim_push_0.db3'
    # output_directory = './output_csvs_sim_compare/rfmpc_sim_push'
    # db_path = '/home/hjy/ros2_quadruped/data/cmpc_sim_push/cmpc_sim_push_0.db3'
    # output_directory = './output_csvs_sim_compare/cmpc_sim_push'
    # db_path = '/home/hjy/ros2_quadruped/realrobotTIE/oursMPC_line_0.db3'
    # output_directory = './output_csvs_realrobotTIE_compare/oursMPC_line'
    # db_path = '/home/hjy/ros2_quadruped/realrobotTIE/RFMPC_sin_0.db3'
    # output_directory = './output_csvs_realrobotTIE_compare/RFMPC_sin'
    db_path = '/home/hjy/ros2_quadruped/realrobotTIE/go2_data_0.db3'
    output_directory = './output_csvs_realrobotTIE_compare/RFMPC_sin2'
    read_and_process_db3_multiple_files(db_path, output_directory)

# import sqlite3
# from rclpy.serialization import deserialize_message
# import rclpy
# import csv
# import os  # 用于文件路径操作
# from quad_msgs.msg import RobotState
# from quad_msgs.msg import RobotPlan
# from quad_msgs.msg import GRFArray

# # 映射话题名到消息类型
# TOPIC_TYPE_MAP = {
#     '/leg_controller/grf_array': GRFArray,
#     '/leg_controller/robot_state_topic': RobotState,
#     '/local_planner/reference_state': RobotState,
#     '/leg_controller/trajectry_robot_state': RobotState,
#     '/local_planner/robot_plan': RobotPlan
# }

# def read_and_process_db3_multiple_files(db_path, output_dir):
#     rclpy.init()

#     # 如果输出目录不存在则创建
#     if not os.path.exists(output_dir):
#         os.makedirs(output_dir)

#     try:
#         conn = sqlite3.connect(db_path)
#         cursor = conn.cursor()

#         # 遍历每个话题，并为每个话题生成一个 CSV 文件
#         for topic_name, msg_type in TOPIC_TYPE_MAP.items():
#             # 为当前话题生成文件名，例如 'grf_array.csv'
#             csv_filename = topic_name.replace('/', '_').strip('_') + '.csv'
#             csv_path = os.path.join(output_dir, csv_filename)

#             with open(csv_path, mode='w', newline='') as csv_file:
#                 # 根据消息类型定义不同的列名
#                 if msg_type == GRFArray:
#                     fieldnames = ['timestamp', 'grf_0_x', 'grf_0_y', 'grf_0_z',
#                                   'grf_1_x', 'grf_1_y', 'grf_1_z',
#                                   'grf_2_x', 'grf_2_y', 'grf_2_z',
#                                   'grf_3_x', 'grf_3_y', 'grf_3_z']
#                 elif msg_type == RobotState:
#                     # 检查是 robot_state_topic 还是 trajectry_robot_state
#                     if topic_name == '/leg_controller/robot_state_topic':
#                         fieldnames = [
#                             'timestamp', 
#                             'position_x', 'position_y', 'position_z',
#                             'orientation_x', 'orientation_y', 'orientation_z', 'orientation_w',
#                             'velocity_x', 'velocity_y', 'velocity_z',
#                             'omega_x', 'omega_y', 'omega_z',
#                             'FL_hip_joint', 'FL_thigh_joint', 'FL_calf_joint',
#                             'FR_hip_joint', 'FR_thigh_joint', 'FR_calf_joint',
#                             'RL_hip_joint', 'RL_thigh_joint', 'RL_calf_joint',
#                             'RR_hip_joint', 'RR_thigh_joint', 'RR_calf_joint',
#                             'FL_hip_jointv', 'FL_thigh_jointv', 'FL_calf_jointv',
#                             'FR_hip_jointv', 'FR_thigh_jointv', 'FR_calf_jointv',
#                             'RL_hip_jointv', 'RL_thigh_jointv', 'RL_calf_jointv',
#                             'RR_hip_jointv', 'RR_thigh_jointv', 'RR_calf_jointv'
#                         ]
#                     elif topic_name == '/local_planner/reference_state': # '/local_planner/reference_state'
#                         fieldnames = [
#                             'timestamp', 
#                             'position_d_x', 'position_d_y', 'position_d_z',
#                             'orientation_d_x', 'orientation_d_y', 'orientation_d_z', 'orientation_d_w',
#                             'velocity_d_x', 'velocity_d_y', 'velocity_d_z',
#                             'omega_d_x', 'omega_d_y', 'omega_d_z'
#                         ]
#                     elif topic_name == '/leg_controller/trajectry_robot_state': # '/leg_controller/trajectry_robot_state' 参考关节位置
#                         fieldnames = [
#                             'timestamp', 
#                             'FL_hip_joint_d', 'FL_thigh_joint_d', 'FL_calf_joint_d',
#                             'FR_hip_joint_d', 'FR_thigh_joint_d', 'FR_calf_joint_d',
#                             'RL_hip_joint_d', 'RL_thigh_joint_d', 'RL_calf_joint_d',
#                             'RR_hip_joint_d', 'RR_thigh_joint_d', 'RR_calf_joint_d',
#                             'FL_hip_jointv_d', 'FL_thigh_jointv_d', 'FL_calf_jointv_d',
#                             'FR_hip_jointv_d', 'FR_thigh_jointv_d', 'FR_calf_jointv_d',
#                             'RL_hip_jointv_d', 'RL_thigh_jointv_d', 'RL_calf_jointv_d',
#                             'RR_hip_jointv_d', 'RR_thigh_jointv_d', 'RR_calf_jointv_d'
#                         ]
#                     else:
#                         fieldnames = ['timestamp']  # 默认只包含时间戳

#                 # --- 新增 RobotPlan 逻辑 ---
#                 elif msg_type == RobotPlan:
#                     fieldnames = ['timestamp', 'compute_time']

#                 writer = csv.DictWriter(csv_file, fieldnames=fieldnames)
#                 writer.writeheader()

#                 # 只查询当前话题的数据
#                 cursor.execute('''
#                     SELECT m.timestamp, m.data
#                     FROM messages m
#                     JOIN topics t ON m.topic_id = t.id
#                     WHERE t.name = ?
#                     ORDER BY m.timestamp
#                 ''', (topic_name,))
                
#                 rows = cursor.fetchall()

#                 for timestamp, serialized_data in rows:
#                     msg = deserialize_message(serialized_data, msg_type)
#                     row_dict = {'timestamp': timestamp}

#                     # 根据消息类型提取数据
#                     if msg_type == GRFArray:
#                         if msg.vectors:
#                             row_dict['grf_0_x'] = msg.vectors[0].x
#                             row_dict['grf_0_y'] = msg.vectors[0].y
#                             row_dict['grf_0_z'] = msg.vectors[0].z
#                             row_dict['grf_1_x'] = msg.vectors[1].x
#                             row_dict['grf_1_y'] = msg.vectors[1].y
#                             row_dict['grf_1_z'] = msg.vectors[1].z
#                             row_dict['grf_2_x'] = msg.vectors[2].x
#                             row_dict['grf_2_y'] = msg.vectors[2].y
#                             row_dict['grf_2_z'] = msg.vectors[2].z
#                             row_dict['grf_3_x'] = msg.vectors[3].x
#                             row_dict['grf_3_y'] = msg.vectors[3].y
#                             row_dict['grf_3_z'] = msg.vectors[3].z

#                     elif msg_type == RobotState:
#                         if topic_name == '/leg_controller/robot_state_topic':
#                             row_dict['position_x'] = msg.body.pose.position.x
#                             row_dict['position_y'] = msg.body.pose.position.y
#                             row_dict['position_z'] = msg.body.pose.position.z
#                             row_dict['orientation_x'] = msg.body.pose.orientation.x
#                             row_dict['orientation_y'] = msg.body.pose.orientation.y
#                             row_dict['orientation_z'] = msg.body.pose.orientation.z
#                             row_dict['orientation_w'] = msg.body.pose.orientation.w
#                             row_dict['velocity_x'] = msg.body.twist.linear.x
#                             row_dict['velocity_y'] = msg.body.twist.linear.y
#                             row_dict['velocity_z'] = msg.body.twist.linear.z
#                             row_dict['omega_x'] = msg.body.twist.angular.x
#                             row_dict['omega_y'] = msg.body.twist.angular.y
#                             row_dict['omega_z'] = msg.body.twist.angular.z
#                             # position
#                             row_dict['FL_hip_joint'] = msg.joints.position[0]
#                             row_dict['FL_thigh_joint'] = msg.joints.position[1]
#                             row_dict['FL_calf_joint'] = msg.joints.position[2]
#                             row_dict['FR_hip_joint'] = msg.joints.position[3]
#                             row_dict['FR_thigh_joint'] = msg.joints.position[4]
#                             row_dict['FR_calf_joint'] = msg.joints.position[5]
#                             row_dict['RL_hip_joint'] = msg.joints.position[6]
#                             row_dict['RL_thigh_joint'] = msg.joints.position[7]
#                             row_dict['RL_calf_joint'] = msg.joints.position[8]
#                             row_dict['RR_hip_joint'] = msg.joints.position[9]
#                             row_dict['RR_thigh_joint'] = msg.joints.position[10]
#                             row_dict['RR_calf_joint'] = msg.joints.position[11]
#                             # velocity
#                             row_dict['FL_hip_jointv'] = msg.joints.velocity[0]
#                             row_dict['FL_thigh_jointv'] = msg.joints.velocity[1]
#                             row_dict['FL_calf_jointv'] = msg.joints.velocity[2]
#                             row_dict['FR_hip_jointv'] = msg.joints.velocity[3]
#                             row_dict['FR_thigh_jointv'] = msg.joints.velocity[4]
#                             row_dict['FR_calf_jointv'] = msg.joints.velocity[5]
#                             row_dict['RL_hip_jointv'] = msg.joints.velocity[6]
#                             row_dict['RL_thigh_jointv'] = msg.joints.velocity[7]
#                             row_dict['RL_calf_jointv'] = msg.joints.velocity[8]
#                             row_dict['RR_hip_jointv'] = msg.joints.velocity[9]
#                             row_dict['RR_thigh_jointv'] = msg.joints.velocity[10]
#                             row_dict['RR_calf_jointv'] = msg.joints.velocity[11]
#                         elif topic_name == '/local_planner/reference_state': # '/local_planner/reference_state'
#                             row_dict['position_d_x'] = msg.body.pose.position.x
#                             row_dict['position_d_y'] = msg.body.pose.position.y
#                             row_dict['position_d_z'] = msg.body.pose.position.z
#                             row_dict['orientation_d_x'] = msg.body.pose.orientation.x
#                             row_dict['orientation_d_y'] = msg.body.pose.orientation.y
#                             row_dict['orientation_d_z'] = msg.body.pose.orientation.z
#                             row_dict['orientation_d_w'] = msg.body.pose.orientation.w
#                             row_dict['velocity_d_x'] = msg.body.twist.linear.x
#                             row_dict['velocity_d_y'] = msg.body.twist.linear.y
#                             row_dict['velocity_d_z'] = msg.body.twist.linear.z
#                             row_dict['omega_d_x'] = msg.body.twist.angular.x
#                             row_dict['omega_d_y'] = msg.body.twist.angular.y
#                             row_dict['omega_d_z'] = msg.body.twist.angular.z
#                         elif topic_name == '/leg_controller/trajectry_robot_state': # '/leg_controller/trajectry_robot_state' 参考关节位置
#                             row_dict['FL_hip_joint_d'] = msg.joints.position[0]
#                             row_dict['FL_thigh_joint_d'] = msg.joints.position[1]
#                             row_dict['FL_calf_joint_d'] = msg.joints.position[2]
#                             row_dict['FR_hip_joint_d'] = msg.joints.position[3]
#                             row_dict['FR_thigh_joint_d'] = msg.joints.position[4]
#                             row_dict['FR_calf_joint_d'] = msg.joints.position[5]
#                             row_dict['RL_hip_joint_d'] = msg.joints.position[6]
#                             row_dict['RL_thigh_joint_d'] = msg.joints.position[7]
#                             row_dict['RL_calf_joint_d'] = msg.joints.position[8]
#                             row_dict['RR_hip_joint_d'] = msg.joints.position[9]
#                             row_dict['RR_thigh_joint_d'] = msg.joints.position[10]
#                             row_dict['RR_calf_joint_d'] = msg.joints.position[11]
#                             # velocity
#                             row_dict['FL_hip_jointv_d'] = msg.joints.velocity[0]
#                             row_dict['FL_thigh_jointv_d'] = msg.joints.velocity[1]
#                             row_dict['FL_calf_jointv_d'] = msg.joints.velocity[2]
#                             row_dict['FR_hip_jointv_d'] = msg.joints.velocity[3]
#                             row_dict['FR_thigh_jointv_d'] = msg.joints.velocity[4]
#                             row_dict['FR_calf_jointv_d'] = msg.joints.velocity[5]
#                             row_dict['RL_hip_jointv_d'] = msg.joints.velocity[6]
#                             row_dict['RL_thigh_jointv_d'] = msg.joints.velocity[7]
#                             row_dict['RL_calf_jointv_d'] = msg.joints.velocity[8]
#                             row_dict['RR_hip_jointv_d'] = msg.joints.velocity[9]
#                             row_dict['RR_thigh_jointv_d'] = msg.joints.velocity[10]
#                             row_dict['RR_calf_jointv_d'] = msg.joints.velocity[11]  
#                         else:
#                             pass  # 其他 RobotState 话题的处理（如果有）
#                     elif msg_type == RobotPlan:
#                         # 提取 compute_time，单位通常是秒或毫秒，取决于你在 C++ 里的实现
#                         row_dict['compute_time'] = msg.compute_time

#                     writer.writerow(row_dict)
        
#         conn.close()

#     except Exception as e:
#         print(f"Error reading .db3 file: {e}")

#     rclpy.shutdown()

# if __name__ == "__main__":
#     # db_path = '/home/hjy/ros2_quadruped/data/go2_data2_sim/go2_data2_sim_0.db3'
#     # output_directory = './output_csvs_realrobot/go2_data2_sim'
#     # db_path = '/home/hjy/ros2_quadruped/data/manifoldmpc_sim/manifoldmpc_sim_0.db3'
#     # output_directory = './output_csvs_sim_compare/manifoldmpc_sim'
#     # db_path = '/home/hjy/ros2_quadruped/data/rfmpc_sim/rfmpc_sim_0.db3'
#     # output_directory = './output_csvs_sim_compare/rfmpc_sim'
#     # db_path = '/home/hjy/ros2_quadruped/data/nmpc_sim/nmpc_sim_0.db3'
#     # output_directory = './output_csvs_sim_compare/nmpc_sim'
#     # db_path = '/home/hjy/ros2_quadruped/data/manifoldmpc_sim1/manifoldmpc_sim1_0.db3'
#     # output_directory = './output_csvs_sim_compare/manifoldmpc_sim1'
#     # db_path = '/home/hjy/ros2_quadruped/data/rfmpc_sim1/rfmpc_sim1_0.db3'
#     # output_directory = './output_csvs_sim_compare/rfmpc_sim1'
#     # db_path = '/home/hjy/ros2_quadruped/data/nmpc_sim1/nmpc_sim1_0.db3'
#     # output_directory = './output_csvs_sim_compare/nmpc_sim1'
#     # db_path = '/home/hjy/ros2_quadruped/data/manifoldmpc_sim_push/manifoldmpc_sim_push_0.db3'
#     # output_directory = './output_csvs_sim_compare/manifoldmpc_sim_push'
#     db_path = '/home/hjy/ros2_quadruped/data/rfmpc_sim_push/rfmpc_sim_push_0.db3'
#     output_directory = './output_csvs_sim_compare/rfmpc_sim_push'
#     # db_path = '/home/hjy/ros2_quadruped/data/cmpc_sim_push/cmpc_sim_push_0.db3'
#     # output_directory = './output_csvs_sim_compare/cmpc_sim_push'
#     read_and_process_db3_multiple_files(db_path, output_directory)