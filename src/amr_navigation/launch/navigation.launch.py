import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap


def generate_launch_description():
    nav_share = get_package_share_directory("amr_navigation")
    nav2_bringup_dir = get_package_share_directory("nav2_bringup")

    default_map = os.path.join(nav_share, "maps", "warehouse_map.yaml")
    nav2_params = os.path.join(nav_share, "config", "nav2_params.yaml")
    nav2_launch_file = os.path.join(nav2_bringup_dir, "launch", "navigation_launch.py")

    map_arg = DeclareLaunchArgument(
        "map",
        default_value=default_map,
        description="Full path to map yaml file to load",
    )

    localization_lifecycle_nodes = ["map_server", "amcl"]
    navigation_lifecycle_nodes = [
        "controller_server",
        "smoother_server",
        "planner_server",
        "behavior_server",
        "bt_navigator",
        "waypoint_follower",
        "velocity_smoother",
    ]

    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[{
            "yaml_filename": LaunchConfiguration("map"),
            "use_sim_time": True,
        }],
    )

    amcl_node = Node(
        package="nav2_amcl",
        executable="amcl",
        name="amcl",
        output="screen",
        parameters=[nav2_params, {"use_sim_time": True}],
    )

    lifecycle_manager_localization = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_localization",
        output="screen",
        parameters=[
            {"use_sim_time": True},
            {"autostart": True},
            {"node_names": localization_lifecycle_nodes},
        ],
    )

    lifecycle_manager_navigation = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        output="screen",
        parameters=[
            {"use_sim_time": True},
            {"autostart": True},
            {"node_names": navigation_lifecycle_nodes},
            {"bond_timeout": 0.0},
        ],
    )

    navigation_launch = GroupAction(
        actions=[
            SetRemap(src="/cmd_vel_smoothed", dst="/diff_drive_controller/cmd_vel"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(nav2_launch_file),
                launch_arguments={
                    "params_file": nav2_params,
                    "use_sim_time": "true",
                }.items(),
            ),
        ]
    )

    ld = LaunchDescription()
    ld.add_action(map_arg)
    ld.add_action(map_server)
    ld.add_action(amcl_node)
    ld.add_action(lifecycle_manager_localization)
    ld.add_action(navigation_launch)
    ld.add_action(lifecycle_manager_navigation)
    return ld
