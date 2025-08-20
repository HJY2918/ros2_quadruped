import sqlite3
from rclpy.serialization import deserialize_message
import rclpy
import csv
import os  # 用于文件路径操作
from quad_msgs.msg import RobotState
from quad_msgs.msg import GRFArray

# 映射话题名到消息类型
TOPIC_TYPE_MAP = {
    '/leg_controller/grf_array': GRFArray,
    '/leg_controller/robot_state_topic': RobotState,
    '/leg_controller/trajectry_robot_state': RobotState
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
                    fieldnames = ['timestamp', 'grf_0.x', 'grf_0.y', 'grf_0.z',
                                  'grf_1.x','grf_1.y','grf_1.z',
                                  'grf_2.x','grf_2.y','grf_2.z',
                                  'grf_3.x','grf_3.y','grf_3.z']
                elif msg_type == RobotState:
                    # 检查是 robot_state_topic 还是 trajectry_robot_state
                    if topic_name == '/leg_controller/robot_state_topic':
                        fieldnames = [
                            'timestamp', 
                            'position_x', 'position_y', 'position_z',
                            'orientation_x', 'orientation_y', 'orientation_z', 'orientation_w'
                        ]
                    else: # '/leg_controller/trajectry_robot_state'
                        fieldnames = [
                            'timestamp', 
                            'position_d_x', 'position_d_y', 'position_d_z',
                            'orientation_d_x', 'orientation_d_y', 'orientation_d_z', 'orientation_d_w'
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

                    # 根据消息类型提取数据
                    if msg_type == GRFArray:
                        if msg.vectors:
                            row_dict['grf_0.x'] = msg.vectors[0].x
                            row_dict['grf_0.y'] = msg.vectors[0].y
                            row_dict['grf_0.z'] = msg.vectors[0].z
                            row_dict['grf_1.x'] = msg.vectors[1].x
                            row_dict['grf_1.y'] = msg.vectors[1].y
                            row_dict['grf_1.z'] = msg.vectors[1].z
                            row_dict['grf_2.x'] = msg.vectors[2].x
                            row_dict['grf_2.y'] = msg.vectors[2].y
                            row_dict['grf_2.z'] = msg.vectors[2].z
                            row_dict['grf_3.x'] = msg.vectors[3].x
                            row_dict['grf_3.y'] = msg.vectors[3].y
                            row_dict['grf_3.z'] = msg.vectors[3].z

                    elif msg_type == RobotState:
                        if topic_name == '/leg_controller/robot_state_topic':
                            row_dict['position_x'] = msg.body.pose.position.x
                            row_dict['position_y'] = msg.body.pose.position.y
                            row_dict['position_z'] = msg.body.pose.position.z
                            row_dict['orientation_x'] = msg.body.pose.orientation.x
                            row_dict['orientation_y'] = msg.body.pose.orientation.y
                            row_dict['orientation_z'] = msg.body.pose.orientation.z
                            row_dict['orientation_w'] = msg.body.pose.orientation.w
                        else:
                            row_dict['position_d_x'] = msg.body.pose.position.x
                            row_dict['position_d_y'] = msg.body.pose.position.y
                            row_dict['position_d_z'] = msg.body.pose.position.z
                            row_dict['orientation_d_x'] = msg.body.pose.orientation.x
                            row_dict['orientation_d_y'] = msg.body.pose.orientation.y
                            row_dict['orientation_d_z'] = msg.body.pose.orientation.z
                            row_dict['orientation_d_w'] = msg.body.pose.orientation.w
                    
                    writer.writerow(row_dict)
        
        conn.close()

    except Exception as e:
        print(f"Error reading .db3 file: {e}")

    rclpy.shutdown()

if __name__ == "__main__":
    db_path = '/home/kui/ros2_quadruped/data/2025-08-20-11-13-27/2025-08-20-11-13-27_0.db3'
    output_directory = './output_csvs'
    read_and_process_db3_multiple_files(db_path, output_directory)