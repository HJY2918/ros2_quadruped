import launch
from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    local_planner_params = PathJoinSubstitution(
        [
            FindPackageShare("local_planner"),  # 包名
            "config",
            "local_planner.yaml",
        ]
    )

    # control_input = Node(
    #     package = 'keyboard_input',
    #     executable='keyboard_input',
    #     name = 'control_input',
    #     output='screen'
    # )

    local_planner = Node(
            package='local_planner',  # 包名
            executable='local_planner_node',  # 可执行文件名，即节点名称
            name='local_planner',  # 节点名称
            output='screen',  # 输出到终端
            parameters=[  
                local_planner_params
            ]
        )

    return LaunchDescription([
        # control_input,
        local_planner
    ])
