import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sim_share = get_package_share_directory("amr_simulation")
    ctrl_share = get_package_share_directory("amr_control")
    nav_share = get_package_share_directory("amr_navigation")

    default_map = os.path.join(nav_share, "maps", "warehouse_map.yaml")

    gz_args_arg = DeclareLaunchArgument(
        "gz_args",
        default_value="-r -v 3",
        description="Arguments passed to gz sim",
    )
    map_arg = DeclareLaunchArgument(
        "map",
        default_value=default_map,
        description="Full path to map yaml file",
    )
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="true",
        description="Whether to launch RViz2",
    )

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sim_share, "launch", "simulation.launch.py")
        ),
        launch_arguments={"gz_args": LaunchConfiguration("gz_args")}.items(),
    )

    control = TimerAction(
        period=4.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(ctrl_share, "launch", "control.launch.py")
                )
            )
        ],
    )

    navigation = TimerAction(
        period=12.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav_share, "launch", "navigation.launch.py")
                ),
                launch_arguments={"map": LaunchConfiguration("map")}.items(),
            )
        ],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", os.path.join(nav_share, "rviz", "nav2.rviz")],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    ld = LaunchDescription()
    ld.add_action(gz_args_arg)
    ld.add_action(map_arg)
    ld.add_action(use_rviz_arg)
    ld.add_action(simulation)
    ld.add_action(control)
    ld.add_action(navigation)
    ld.add_action(rviz)
    return ld
