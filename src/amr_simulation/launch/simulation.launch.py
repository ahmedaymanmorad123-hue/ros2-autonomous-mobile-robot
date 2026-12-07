import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc_share = get_package_share_directory("amr_description")
    sim_share = get_package_share_directory("amr_simulation")
    ctrl_share = get_package_share_directory("amr_control")
    ros_gz_sim_share = get_package_share_directory("ros_gz_sim")

    xacro_file = os.path.join(desc_share, "urdf", "amr_robot.urdf.xacro")
    controllers_yaml = os.path.join(ctrl_share, "config", "controllers.yaml")
    world_file = os.path.join(sim_share, "worlds", "complex_warehouse.sdf")
    bridge_config = os.path.join(sim_share, "config", "bridge.yaml")
    gz_sim_launch = os.path.join(ros_gz_sim_share, "launch", "gz_sim.launch.py")

    gz_args_arg = DeclareLaunchArgument(
        "gz_args",
        default_value="-r -v 3",
        description="Arguments passed to gz sim (add -s for headless server-only)",
    )

    robot_description = ParameterValue(
        Command([
            "xacro ", xacro_file,
            " use_ros2_control:=true",
            " controllers_yaml:=", controllers_yaml,
        ]),
        value_type=str,
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{
            "robot_description": robot_description,
            "use_sim_time": True,
        }],
    )

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_sim_launch),
        launch_arguments={
            "gz_args": [LaunchConfiguration("gz_args"), " ", world_file],
        }.items(),
    )

    spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-name", "amr_robot",
            "-topic", "robot_description",
            "-x", "0.0",
            "-y", "0.0",
            "-z", "0.15",
        ],
    )

    ros_gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="ros_gz_bridge",
        output="screen",
        parameters=[{
            "config_file": bridge_config,
            "use_sim_time": True,
        }],
    )

    ld = LaunchDescription()
    ld.add_action(gz_args_arg)
    ld.add_action(robot_state_publisher)
    ld.add_action(gz_sim)
    ld.add_action(spawn_entity)
    ld.add_action(ros_gz_bridge)
    return ld
