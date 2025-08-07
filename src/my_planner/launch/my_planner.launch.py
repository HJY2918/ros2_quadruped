import launch
from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    my_planner_params = PathJoinSubstitution(
        [
            FindPackageShare("my_planner"),  # 包名
            "config",
            "my_planner.yaml",
        ]
    )

    my_planner = Node(
            package='my_planner',  # 包名
            executable='my_planner_node',  # 可执行文件名，即节点名称
            name='local_planner',  # 节点名称
            output='screen',  # 输出到终端
            parameters=[  
                my_planner_params
            ]
        )

    return LaunchDescription([
        my_planner
    ])
