import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    IfElseSubstitution,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# Resolve symlinks up front: this workspace is commonly reached through a
# symlink ("digital twin" -> "digital_twin"), and the space in that path
# makes `gz sim` fail its local-world lookup and fall into a Fuel download
# attempt that kills the process (observed 2026-11-27). Realpaths keep
# every gz-facing path space-free.
def _real_share(pkg, *parts):
    return os.path.realpath(os.path.join(get_package_share_directory(pkg), *parts))

ARGUMENTS = [
    DeclareLaunchArgument(
        "ur_type",
        description="Type/series of used UR robot. Selects the committed plant description file.",
        choices=[
            "ur3", "ur3e", "ur5", "ur5e", "ur7e", "ur10", "ur10e", "ur12e",
            "ur16e", "ur8long", "ur15", "ur18", "ur20", "ur30",
        ],
        default_value="ur5e",
    ),
    DeclareLaunchArgument(
        "description_file",
        default_value=PathJoinSubstitution(
            [FindPackageShare("ur_plant_description"), "models", LaunchConfiguration("ur_type"), "ur_plant.urdf"]
        ),
        description="Path to the plant's committed URDF description file.",
    ),
    DeclareLaunchArgument(
        "world_file",
        default_value=_real_share("ur_plant_world", "worlds", "ur_plant_world.sdf"),
        description="Absolute path to the Gazebo world file (pinned DART physics).",
    ),
    DeclareLaunchArgument(
        "servo_config_file",
        default_value=_real_share("ur_plant_controller", "config", "plant_servo.yaml"),
        description="Path to the in-plant servo (plant_servo) configuration.",
    ),
    DeclareLaunchArgument(
        "start_servo",
        default_value="true",
        description="Start the in-plant servo node (the 500 Hz PID + "
        "FollowJointTrajectory action). false = open-loop plant observation.",
    ),
    DeclareLaunchArgument(
        "activate_joint_controller",
        default_value="true",
        description="Whether the in-plant servo accepts trajectory goals on startup.",
    ),
    DeclareLaunchArgument(
        "initial_joint_controller",
        default_value="scaled_joint_trajectory_controller",
        choices=["joint_trajectory_controller", "scaled_joint_trajectory_controller"],
        description="Kept for caller compatibility — a no-op since the "
        "gz_ros2_control stack is removed (the in-plant servo replaces it).",
    ),
    DeclareLaunchArgument(
        "launch_rviz",
        default_value="true",
        description="Launch RViz.",
    ),
    DeclareLaunchArgument(
        "rviz_config_file",
        default_value=_real_share("ur_description", "rviz", "view_robot.rviz"),
        description="RViz configuration file.",
    ),
    DeclareLaunchArgument(
        "gazebo_gui",
        default_value="true",
        description="Start Gazebo with GUI. False starts a headless server.",
    ),
]


def generate_launch_description():
    ur_type = LaunchConfiguration("ur_type")
    description_file = LaunchConfiguration("description_file")
    world_file = LaunchConfiguration("world_file")
    rviz_config_file = LaunchConfiguration("rviz_config_file")

    # Read the committed URDF in Python so robot_description is a plain str
    # (launch parses substitution output as YAML, which URDF text is not).
    # OpaqueFunction so the file path resolves from the launch context — the
    # ur_type argument selects the file. Both the URDF read and the gz spawn
    # use the realpath, so the symlinked workspace path never reaches gz.
    def create_robot_state_publisher(context):
        desc_file = os.path.realpath(context.perform_substitution(description_file))
        with open(desc_file, "r") as infp:
            robot_desc = infp.read()
        return [
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                output="both",
                parameters=[{"use_sim_time": True}, {"robot_description": robot_desc}],
            ),
            # Fixed spawn name "ur" — the bridge YAML's gz topic names depend on it.
            Node(
                package="ros_gz_sim",
                executable="create",
                output="screen",
                arguments=["-file", desc_file, "-name", "ur"],
            ),
        ]

    robot_state_publisher = OpaqueFunction(function=create_robot_state_publisher)

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("launch_rviz")),
    )

    # gz_ros2_control is removed: no controller_manager, no JSB spawner, no
    # initial-joint-controller spawners. The in-plant plant_servo (optional,
    # start_servo) replaces the action + PID + /joint_states republish.

    # Fixed spawn name "ur" is handled inside the robot_state_publisher
    # OpaqueFunction (realpath'd -file argument, see above).

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])]
        ),
        launch_arguments={"gz_args": IfElseSubstitution(
            LaunchConfiguration("gazebo_gui"),
            [" -r -v 4 ", world_file],
            [" -s -r -v 4 ", world_file],
        )}.items(),
    )

    ros_gz_bridge_node = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        output="screen",
        parameters=[
            {
                "config_file": PathJoinSubstitution(
                    [FindPackageShare("ur_plant_bringup"), "config", "bridges.yaml"]
                )
            }
        ],
    )

    # In-plant servo (stage-2 true fix): gated by start_servo. Off =
    # open-loop plant observation — nothing commands the joints, the
    # actuator plugin is the only dynamic element. On = the 500 Hz PID,
    # the FollowJointTrajectory action and /joint_states republish.
    plant_servo_node = Node(
        package="ur_plant_controller",
        executable="plant_servo",
        name="plant_servo",
        output="both",
        parameters=[
            {"use_sim_time": True},
            {"accept_goals": LaunchConfiguration("activate_joint_controller")},
            LaunchConfiguration("servo_config_file"),
        ],
        condition=IfCondition(LaunchConfiguration("start_servo")),
    )

    # With the servo off nothing publishes /joint_states, so TF in RViz
    # would freeze: relay the plugin's joint positions (pure passthrough,
    # no control logic). The servo owns /joint_states when started.
    joint_state_relay = Node(
        package="ur_plant_bringup",
        executable="joint_state_relay.py",
        name="joint_state_relay",
        output="both",
        parameters=[{"use_sim_time": True}],
        condition=UnlessCondition(LaunchConfiguration("start_servo")),
    )

    nodes = [
        robot_state_publisher,
        gz_sim,
        ros_gz_bridge_node,
        plant_servo_node,
        joint_state_relay,
        rviz_node,
    ]

    return LaunchDescription(ARGUMENTS + nodes)
