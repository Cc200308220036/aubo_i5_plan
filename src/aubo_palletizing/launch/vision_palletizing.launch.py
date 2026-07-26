"""
视觉码垛系统整合启动文件

启动顺序：
  1. Gazebo（含 pick_rgbd_camera + overhead_camera，不含box）— 0s
  2. MoveIt2 — 15s
  3. spawn_boxes_node + suction_controller — 25s
  4. aubo_rgbd_vision_node — 30s
  5. palletizing_task_node (use_vision:=True) — 35s
"""
import os
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # 参数
    num_boxes_arg = DeclareLaunchArgument(
        'num_boxes', default_value='6',
        description='Number of boxes to spawn and palletize')

    multi_sku_arg = DeclareLaunchArgument(
        'multi_sku', default_value='true',
        description='Enable multi-SKU mode (6 variable-size boxes)')

    robot_type_arg = DeclareLaunchArgument(
        'robot_type', default_value='aubo_i5',
        description='Robot type for MoveIt config')

    seed_arg = DeclareLaunchArgument(
        'seed', default_value='-1',
        description='Random seed for box positions (-1 for random)')

    # VLM 相关参数（可通过命令行覆盖）
    vlm_model_arg = DeclareLaunchArgument(
        'vlm_model', default_value='glm-4.6v-flash',
        description='VLM model name (glm-4.6v-flash / glm-4.6v / gpt-4o / qwen-vl-max)')

    vlm_use_arg = DeclareLaunchArgument(
        'vlm_use', default_value='true',
        description='Enable VLM (false=fallback geometric plan only)')

    planning_mode_arg = DeclareLaunchArgument(
        'planning_mode', default_value='topk_vlm',
        description='topk_vlm or geometry_best')

    vlm_api_key_arg = DeclareLaunchArgument(
        'vlm_api_key', default_value='',
        description='VLM API KEY (empty=use DEFAULT_API_KEY in vlm_client.py or env var)')

    vlm_api_base_arg = DeclareLaunchArgument(
        'vlm_api_base', default_value='',
        description='VLM API base URL (empty=use default https://open.bigmodel.cn/api/paas/v4)')

    # 1. Gazebo (含 pick_rgbd_camera + overhead_camera，不含box)
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('aubo_gazebo'),
                'launch', 'palletizing.launch.py')),
    )

    # 2. MoveIt2 (延迟15s)
    moveit_launch = TimerAction(
        period=25.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        get_package_share_directory('aubo_moveit_config'),
                        'launch', 'aubo_moveit.launch.py')),
                launch_arguments=[('use_sim_time', 'true')],
            )
        ],
    )

    # 3. spawn_boxes_node (延迟25s)
    spawn_boxes_node = TimerAction(
        period=35.0,
        actions=[
            Node(
                package='aubo_palletizing',
                executable='spawn_boxes_node',
                name='spawn_boxes_node',
                output='screen',
                parameters=[
                    {'use_sim_time': True},
                    {'num_boxes': LaunchConfiguration('num_boxes')},
                    {'seed': LaunchConfiguration('seed')},
                    {'multi_sku': LaunchConfiguration('multi_sku')},
                ],
            )
        ],
    )

    # 3. suction_controller_node (延迟25s，与spawn同时)
    suction_node = TimerAction(
        period=35.0,
        actions=[
            Node(
                package='aubo_palletizing',
                executable='suction_controller_node',
                name='suction_controller',
                output='screen',
                parameters=[{'use_sim_time': True}],
            )
        ],
    )

    # 4. world → pick_rgbd_camera_link 静态 TF
    # 相机位置: (0.58, -0.15, 1.14), pitch=π/2 (垂直朝下看)
    # RPY(0, π/2, 0) → q = (0, 0.7071, 0, 0.7071)
    pick_camera_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='pick_camera_tf_publisher',
        arguments=[
            '0.58', '-0.15', '1.14',   # x, y, z
            '0.0000', '0.7071', '0.0000', '0.7071',  # quaternion (pitch=90°)
            'world', 'pick_rgbd_camera_link'
        ],
        parameters=[{'use_sim_time': True}],
    )

    # 4.5 pick_rgbd_camera_link → pick_rgbd_camera_optical_frame 静态 TF
    # 光学坐标系 (x=右, y=下, z=前) 相对于 link (x=前, y=左, z=上)
    # 四元数 q = (x=-0.5, y=0.5, z=-0.5, w=0.5)
    pick_camera_optical_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='pick_camera_optical_tf_publisher',
        arguments=[
            '0', '0', '0',              # no translation
            '-0.5', '0.5', '-0.5', '0.5',  # link→optical rotation
            'pick_rgbd_camera_link', 'pick_rgbd_camera_optical_frame'
        ],
        parameters=[{'use_sim_time': True}],
    )

    # 4. aubo_rgbd_vision_node (延迟30s)
    vision_node = TimerAction(
        period=30.0,
        actions=[
            Node(
                package='aubo_palletizing',
                executable='vision_node',
                name='aubo_rgbd_vision',
                output='screen',
                parameters=[
                    {'use_sim_time': True},
                    {'multi_sku': LaunchConfiguration('multi_sku')},
                ],
            )
        ],
    )

    # 4.6 vlm_planner_node (延迟35s，视觉启动后 5s)
    # 订阅 /palletizing/marked_image + /palletizing/scene_info
    # 发布 /palletizing/pallet_plan（含 VLM 计划或 fallback 几何计划）
    # API KEY 优先级：launch 参数 vlm_api_key > 环境变量 > vlm_client.py DEFAULT_API_KEY
    vlm_planner_node = TimerAction(
        period=35.0,
        actions=[
            Node(
                package='aubo_palletizing',
                executable='vlm_planner_node',
                name='vlm_planner',
                output='screen',
                parameters=[
                    {'use_sim_time': True},
                    {'model': LaunchConfiguration('vlm_model')},
                    {'temperature': 0.01},
                    {'max_tokens': 4096},
                    {'timeout': 120},
                    {'use_vlm': LaunchConfiguration('vlm_use')},
                    {'plan_latch': True},
                    {'enable_legacy_full_plan': False},
                    {'planning_mode': LaunchConfiguration('planning_mode')},
                    {'api_key': LaunchConfiguration('vlm_api_key')},
                    {'api_base': LaunchConfiguration('vlm_api_base')},
                ],
                additional_env={
                    'OPENAI_API_KEY': os.environ.get('OPENAI_API_KEY', ''),
                    'OPENAI_API_BASE': os.environ.get(
                        'OPENAI_API_BASE',
                        'https://open.bigmodel.cn/api/paas/v4'),
                },
            )
        ],
    )

    # 5. palletizing_task_node (延迟45s, use_vision:=True)
    # Step 5.8: 移除 multi_sku 的 UnlessCondition，传递 multi_sku 参数
    palletizing_node = TimerAction(
        period=45.0,
        actions=[
            Node(
                package='aubo_palletizing',
                executable='palletizing_task_node',
                name='palletizing_task',
                output='screen',
                parameters=[
                    os.path.join(
                        get_package_share_directory('aubo_palletizing'),
                        'config', 'palletizing_params.yaml'),
                    {'use_sim_time': True},
                    {'use_vision': True},
                    {'vision_timeout': 5.0},
                    {'num_boxes': LaunchConfiguration('num_boxes')},
                    {'multi_sku': LaunchConfiguration('multi_sku')},
                    {'vlm_plan_timeout': 60.0},
                    {'dynamic_pick_order': True},
                ],
            )
        ],
    )

    return LaunchDescription([
        num_boxes_arg,
        multi_sku_arg,
        robot_type_arg,
        seed_arg,
        vlm_model_arg,
        vlm_use_arg,
        planning_mode_arg,
        vlm_api_key_arg,
        vlm_api_base_arg,
        gazebo_launch,
        moveit_launch,
        spawn_boxes_node,
        suction_node,
        pick_camera_tf,
        pick_camera_optical_tf,
        vision_node,
        vlm_planner_node,
        palletizing_node,
    ])
