import sqlite3
from rclpy.serialization import deserialize_message
import rclpy
import csv
import os
import glob

from quad_msgs.msg import RobotState, RobotPlan, GRFArray, LegCommandArray

TOPIC_TYPE_MAP = {
    '/leg_controller/grf_array': GRFArray,
    '/leg_controller/robot_state_topic': RobotState,
    '/local_planner/reference_state': RobotState,
    '/leg_controller/trajectry_robot_state': RobotState,
    '/local_planner/robot_plan': RobotPlan,
    '/leg_controller/leg_command_array': LegCommandArray
}

def get_fieldnames(topic_name, msg_type):
    if msg_type == GRFArray:
        return ['timestamp', 'grf_0_x', 'grf_0_y', 'grf_0_z',
                'grf_1_x', 'grf_1_y', 'grf_1_z',
                'grf_2_x', 'grf_2_y', 'grf_2_z',
                'grf_3_x', 'grf_3_y', 'grf_3_z']

    elif msg_type == RobotState:
        if topic_name == '/leg_controller/robot_state_topic':
            return [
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
                'FL_hip_jointe', 'FL_thigh_jointe', 'FL_calf_jointe',
                'FR_hip_jointe', 'FR_thigh_jointe', 'FR_calf_jointe',
                'RL_hip_jointe', 'RL_thigh_jointe', 'RL_calf_jointe',
                'RR_hip_jointe', 'RR_thigh_jointe', 'RR_calf_jointe'
            ]
        elif topic_name == '/local_planner/reference_state':
            return [
                'timestamp',
                'position_d_x', 'position_d_y', 'position_d_z',
                'orientation_d_x', 'orientation_d_y', 'orientation_d_z', 'orientation_d_w',
                'velocity_d_x', 'velocity_d_y', 'velocity_d_z',
                'omega_d_x', 'omega_d_y', 'omega_d_z'
            ]
        elif topic_name == '/leg_controller/trajectry_robot_state':
            return [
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
            return ['timestamp']

    elif msg_type == RobotPlan:
        return ['timestamp', 'compute_time']

    elif msg_type == LegCommandArray:
        return [
            'timestamp',
            'FL_hip_effort', 'FL_thigh_effort', 'FL_calf_effort',
            'FR_hip_effort', 'FR_thigh_effort', 'FR_calf_effort',
            'RL_hip_effort', 'RL_thigh_effort', 'RL_calf_effort',
            'RR_hip_effort', 'RR_thigh_effort', 'RR_calf_effort'
        ]

    return ['timestamp']


def process_one_message(topic_name, msg_type, timestamp, serialized_data):
    msg = deserialize_message(serialized_data, msg_type)
    row = {'timestamp': timestamp}

    if msg_type == GRFArray:
        if len(msg.vectors) >= 4:
            for i, leg in enumerate(['0', '1', '2', '3']):
                row[f'grf_{leg}_x'] = msg.vectors[i].x
                row[f'grf_{leg}_y'] = msg.vectors[i].y
                row[f'grf_{leg}_z'] = msg.vectors[i].z

    elif msg_type == RobotState:
        if topic_name == '/leg_controller/robot_state_topic':
            row['position_x'] = msg.body.pose.position.x
            row['position_y'] = msg.body.pose.position.y
            row['position_z'] = msg.body.pose.position.z
            row['orientation_x'] = msg.body.pose.orientation.x
            row['orientation_y'] = msg.body.pose.orientation.y
            row['orientation_z'] = msg.body.pose.orientation.z
            row['orientation_w'] = msg.body.pose.orientation.w
            row['velocity_x'] = msg.body.twist.linear.x
            row['velocity_y'] = msg.body.twist.linear.y
            row['velocity_z'] = msg.body.twist.linear.z
            row['omega_x'] = msg.body.twist.angular.x
            row['omega_y'] = msg.body.twist.angular.y
            row['omega_z'] = msg.body.twist.angular.z

            if len(msg.joints.position) >= 12:
                names = ['FL', 'FR', 'RL', 'RR']
                joints = ['hip', 'thigh', 'calf']
                for leg_i, leg in enumerate(names):
                    for j_i, joint in enumerate(joints):
                        row[f'{leg}_{joint}_joint'] = msg.joints.position[leg_i * 3 + j_i]

            if len(msg.joints.velocity) >= 12:
                names = ['FL', 'FR', 'RL', 'RR']
                joints = ['hip', 'thigh', 'calf']
                for leg_i, leg in enumerate(names):
                    for j_i, joint in enumerate(joints):
                        row[f'{leg}_{joint}_jointv'] = msg.joints.velocity[leg_i * 3 + j_i]

            if len(msg.joints.effort) >= 12:
                names = ['FL', 'FR', 'RL', 'RR']
                joints = ['hip', 'thigh', 'calf']
                for leg_i, leg in enumerate(names):
                    for j_i, joint in enumerate(joints):
                        row[f'{leg}_{joint}_jointe'] = msg.joints.effort[leg_i * 3 + j_i]

        elif topic_name == '/local_planner/reference_state':
            row['position_d_x'] = msg.body.pose.position.x
            row['position_d_y'] = msg.body.pose.position.y
            row['position_d_z'] = msg.body.pose.position.z
            row['orientation_d_x'] = msg.body.pose.orientation.x
            row['orientation_d_y'] = msg.body.pose.orientation.y
            row['orientation_d_z'] = msg.body.pose.orientation.z
            row['orientation_d_w'] = msg.body.pose.orientation.w
            row['velocity_d_x'] = msg.body.twist.linear.x
            row['velocity_d_y'] = msg.body.twist.linear.y
            row['velocity_d_z'] = msg.body.twist.linear.z
            row['omega_d_x'] = msg.body.twist.angular.x
            row['omega_d_y'] = msg.body.twist.angular.y
            row['omega_d_z'] = msg.body.twist.angular.z

        elif topic_name == '/leg_controller/trajectry_robot_state':
            if len(msg.joints.position) >= 12:
                names = ['FL', 'FR', 'RL', 'RR']
                joints = ['hip', 'thigh', 'calf']
                for leg_i, leg in enumerate(names):
                    for j_i, joint in enumerate(joints):
                        row[f'{leg}_{joint}_joint_d'] = msg.joints.position[leg_i * 3 + j_i]

            if len(msg.joints.velocity) >= 12:
                names = ['FL', 'FR', 'RL', 'RR']
                joints = ['hip', 'thigh', 'calf']
                for leg_i, leg in enumerate(names):
                    for j_i, joint in enumerate(joints):
                        row[f'{leg}_{joint}_jointv_d'] = msg.joints.velocity[leg_i * 3 + j_i]

    elif msg_type == RobotPlan:
        row['compute_time'] = msg.compute_time

    elif msg_type == LegCommandArray:
        if len(msg.leg_commands) >= 4:
            names = ['FL', 'FR', 'RL', 'RR']
            joints = ['hip', 'thigh', 'calf']
            for leg_i, leg in enumerate(names):
                if len(msg.leg_commands[leg_i].motor_commands) >= 3:
                    for j_i, joint in enumerate(joints):
                        row[f'{leg}_{joint}_effort'] = msg.leg_commands[leg_i].motor_commands[j_i].effort

    return row


def read_and_process_db3_multiple_files(db_files, output_dir):
    if not os.path.exists(output_dir):
        os.makedirs(output_dir)

    rclpy.init()
    try:
        for topic_name, msg_type in TOPIC_TYPE_MAP.items():
            csv_filename = topic_name.replace('/', '_').strip('_') + '.csv'
            csv_path = os.path.join(output_dir, csv_filename)

            with open(csv_path, mode='w', newline='') as csv_file:
                fieldnames = get_fieldnames(topic_name, msg_type)
                writer = csv.DictWriter(csv_file, fieldnames=fieldnames)
                writer.writeheader()

                total_written = 0

                for db_path in db_files:
                    print(f"Reading topic {topic_name} from {db_path}")
                    conn = sqlite3.connect(db_path)
                    cursor = conn.cursor()

                    cursor.execute("""
                        SELECT m.timestamp, m.data
                        FROM messages m
                        JOIN topics t ON m.topic_id = t.id
                        WHERE t.name = ?
                        ORDER BY m.timestamp
                    """, (topic_name,))

                    rows = cursor.fetchall()

                    for timestamp, serialized_data in rows:
                        try:
                            row_dict = process_one_message(topic_name, msg_type, timestamp, serialized_data)
                            writer.writerow(row_dict)
                            total_written += 1
                        except Exception as e:
                            print(f"[WARN] topic={topic_name}, timestamp={timestamp}, error={e}")
                            continue

                    conn.close()

                print(f"Finished {topic_name}, wrote {total_written} rows.")

    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    base_db_dir = '/media/hjy/Hu/博士期间论文投稿/Quadruped-四足/四足实验视频/实验数据2026'
    base_out_dir = './data_and_plotfunc/experiment_data'

    data_names = [
        'rfmpc_12kg_418_0',
    ]

    for name in data_names:
        db_files = sorted(glob.glob(os.path.join(base_db_dir, f"{name}*.db3")))
        output_directory = os.path.join(base_out_dir, name)

        print(f"Found db files: {db_files}")
        read_and_process_db3_multiple_files(db_files, output_directory)