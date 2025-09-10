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

    # 返回节点列表
    return [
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
