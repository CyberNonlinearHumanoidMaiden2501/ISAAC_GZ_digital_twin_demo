import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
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
        "controllers_file",
        default_value=_real_share("ur_plant_bringup", "config", "ur_plant_controllers.yaml"),
        description="Path to the ros2_control controllers configuration.",
    ),
    DeclareLaunchArgument(
        "world_file",
        default_value=_real_share("ur_plant_world", "worlds", "ur_plant_world.sdf"),
        description="Absolute path to the Gazebo world file (pinned DART physics).",
    ),
    DeclareLaunchArgument(
        "servo_config_file",
        default_value=_real_share("ur_plant_bringup", "config", "plant_servo.yaml"),
        description="Path to the in-plant servo (plant_servo) configuration.",
    ),
    DeclareLaunchArgument(
        "activate_joint_controller",
        default_value="true",
        description="Activate the joint trajectory controller on startup.",
    ),
    DeclareLaunchArgument(
        "initial_joint_controller",
        default_value="scaled_joint_trajectory_controller",
        choices=["joint_trajectory_controller", "scaled_joint_trajectory_controller"],
        description="Initially loaded robot controller.",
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
    controllers_file = LaunchConfiguration("controllers_file")
    world_file = LaunchConfiguration("world_file")
    initial_joint_controller = LaunchConfiguration("initial_joint_controller")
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
        condition=IfCondition(LaunchConfiguration("launch_rviz")),
    )

    # The broadcaster publishes the clean joint states as /raw_joint_states
    # (ground truth); the Stage 2 plant_sensors node republishes the noisy
    # plant data. The remapping lives in the URDF's gz_ros2_control <ros>
    # block — it must apply to the controller_manager process, which a
    # spawner-side remapping cannot reach.
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    delay_rviz_after_joint_state_broadcaster_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[rviz_node],
        ),
    )

    initial_joint_controller_spawner_started = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[initial_joint_controller, "-c", "/controller_manager"],
        condition=IfCondition(LaunchConfiguration("activate_joint_controller")),
    )
    initial_joint_controller_spawner_stopped = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[initial_joint_controller, "-c", "/controller_manager", "--stopped"],
        condition=UnlessCondition(LaunchConfiguration("activate_joint_controller")),
    )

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

    # In-plant servo (stage-2 true fix, T2): runs ALONGSIDE gz_ros2_control
    # in monitor mode — feedback path + debug topics only, effort
    # passthrough (NaN overrides); its action server and real topic names
    # come with active mode in T3, after gz_ros2_control is deleted.
    plant_servo_node = Node(
        package="ur_plant_bringup",
        executable="plant_servo",
        name="plant_servo",
        output="both",
        parameters=[
            {"use_sim_time": True},
            LaunchConfiguration("servo_config_file"),
        ],
    )

    nodes = [
        robot_state_publisher,
        joint_state_broadcaster_spawner,
        delay_rviz_after_joint_state_broadcaster_spawner,
        initial_joint_controller_spawner_started,
        initial_joint_controller_spawner_stopped,
        gz_sim,
        ros_gz_bridge_node,
        plant_servo_node,
    ]

    return LaunchDescription(ARGUMENTS + nodes)
