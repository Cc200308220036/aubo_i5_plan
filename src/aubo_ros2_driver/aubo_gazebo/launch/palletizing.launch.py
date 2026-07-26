from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def launch_setup(context, *args, **kwargs):

    # Set GAZEBO_MODEL_PATH
    gazebo_model_path = SetEnvironmentVariable(
        name="GAZEBO_MODEL_PATH",
        value=[
            PathJoinSubstitution([FindPackageShare("aubo_description"), ".."]),
        ],
    )

    # Set GAZEBO_PLUGIN_PATH to include IFRA LinkAttacher plugin
    gazebo_plugin_path = SetEnvironmentVariable(
        name="GAZEBO_PLUGIN_PATH",
        value=[
            PathJoinSubstitution([FindPackageShare("ros2_linkattacher"), "..", "lib"]),
        ],
    )

    robot_type = LaunchConfiguration("robot_type")

    # Robot description
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [FindPackageShare("aubo_description"), "urdf/xacro/inc", "aubo_ros2.xacro"]
            ),
            " ",
            "aubo_type:=",
            robot_type,
            " ",
            "use_gazebo:=true",
            " ",
            "use_suction_cup:=true",
            " ",
        ]
    )
    robot_description = {"robot_description": robot_description_content}

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[
            {"use_sim_time": True},
            robot_description,
        ],
    )

    # Gazebo with palletizing world
    world_file = PathJoinSubstitution(
        [FindPackageShare("aubo_gazebo"), "worlds", "palletizing.world"]
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [FindPackageShare("gazebo_ros"), "/launch", "/gazebo.launch.py"]
        ),
        launch_arguments={"world": world_file}.items(),
    )

    # Spawn robot at ground level (z=0)
    gazebo_spawn_robot = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name="spawn_aubo",
        arguments=["-entity", "aubo", "-topic", "robot_description",
                   "-x", "0", "-y", "0", "-z", "0"],
        output="screen",
    )

    # Use the controller_manager spawner executable directly.  Calling
    # ``ros2 control`` here goes through the ros2cli daemon; a stale daemon can
    # fail with ``xmlrpc ... !rclpy.ok()`` and leave Gazebo with no joint state
    # or trajectory controller even though the robot entity was spawned.
    load_joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "60",
        ],
        output="screen",
    )

    load_joint_trajectory_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_trajectory_controller",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "60",
        ],
        output="screen",
    )

    # Event handler chain: spawn -> broadcaster -> controller
    delay_joint_state_broadcaster = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=gazebo_spawn_robot,
            on_exit=[load_joint_state_broadcaster],
        )
    )

    delay_joint_trajectory_controller = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=load_joint_state_broadcaster,
            on_exit=[load_joint_trajectory_controller],
        )
    )

    nodes_to_start = [
        gazebo_model_path,
        gazebo_plugin_path,
        gazebo,
        robot_state_publisher_node,
        gazebo_spawn_robot,
        delay_joint_state_broadcaster,
        delay_joint_trajectory_controller,
    ]

    return nodes_to_start


def generate_launch_description():
    declared_arguments = []
    declared_arguments.append(
        DeclareLaunchArgument(
            "robot_type",
            default_value="aubo_i5",
            description="Type of aubo robot.",
        )
    )
    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
