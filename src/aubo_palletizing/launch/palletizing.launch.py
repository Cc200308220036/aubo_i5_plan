import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def launch_setup(context, *args, **kwargs):
    # 码垛任务节点
    palletizing_node = Node(
        package='aubo_palletizing',
        executable='palletizing_task_node',
        name='palletizing_task',
        output='screen',
        parameters=[
            os.path.join(
                get_package_share_directory('aubo_palletizing'),
                'config', 'palletizing_params.yaml'),
            {'use_sim_time': True},
        ],
    )

    # 吸盘控制节点
    suction_node = Node(
        package='aubo_palletizing',
        executable='suction_controller_node',
        name='suction_controller',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    return [palletizing_node, suction_node]


def generate_launch_description():
    return LaunchDescription([
        OpaqueFunction(function=launch_setup),
    ])
