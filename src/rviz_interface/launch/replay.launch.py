import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

package_description = "go2_description"


def launch_setup(context, *args, **kwargs):
    pkg_path = os.path.join(get_package_share_directory(package_description))
    # 获取机器人urdf描述的robot.xacro文件的路径
    xacro_file = os.path.join(pkg_path, 'xacro', 'robot.xacro')
    # 将机器人的描述文件转换为.xml格式
    robot_description = xacro.process_file(xacro_file).toxml()
    # 获取rviz配置文件的路径
    rviz_config_file = os.path.join(get_package_share_directory(package_description), "rviz", "quad.rviz")
    local_planner_params = PathJoinSubstitution(
        [
            FindPackageShare("local_planner"),  # 包名
            "config",
            "local_planner.yaml",
        ]
    )

    # 创建rviz节点
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz_ocs2',
        output='screen', # 输出到屏幕
        arguments=["-d", rviz_config_file] # RVIZ的命令行参数，表示加载配置文件，等价于在终端运行：rviz2 -d <rviz_config_file>
    )

    rivz_interface = Node(
        package='rviz_interface',
        executable='rviz_interface_node',
        name='rviz_interface_node',
        output='screen',
        parameters=[  
                local_planner_params
            ]
    )

    robot_state_publisher_trajectory = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher_trajectory',
        # namespace='go2_trajectory',
        remappings=[('joint_states', 'visualization/trajectory_joint_states')],
        parameters=[{
            'publish_frequency': 20.0, 
            'use_tf_static': True,   
            'frame_prefix': 'go2_trajectory/', # ros1中为tf_prefix, ros2 humble中为frame_prefix, 并且一定要加上“/”
            'robot_description': robot_description,
            'ignore_timestamp': True
        }]
    )
    
    robot_state_publisher = Node(
        package='robot_state_publisher',    # 节点所在 ROS 2 包名
        executable='robot_state_publisher', # 要执行的程序名
        name='robot_state_publisher',       # 节点名字
        remappings=[('joint_states', 'visualization/estimate_joint_states')],
        parameters=[                        # 参数列表，传递给节点的配置
            {
                'publish_frequency': 20.0,                  # TF 发布频率，单位 Hz
                'use_tf_static': True,                      # 是否使用静态 TF    
                'robot_description': robot_description,     # 机器人描述，一般是 URDF XML 字符串, .xacro 文件中定义好了硬件接口, 用于rivz显示
                'ignore_timestamp': True                    # 是否忽略消息时间戳
            }
        ],
    )

    # 返回节点列表
    return [
        robot_state_publisher_trajectory,
        robot_state_publisher,
        rviz,
        rivz_interface,  
    ]

def generate_launch_description():
    # 声明一个名为pkg_description的启动参数，默认值为go2_description，描述为机器人描述的包
    pkg_description = DeclareLaunchArgument(
        'pkg_description',
        default_value='go2_description',
        description='package for robot description'
    )

    # 返回一个启动描述，包含pkg_description和launch_setup函数
    return LaunchDescription([
        pkg_description,
        OpaqueFunction(function=launch_setup),
    ])
