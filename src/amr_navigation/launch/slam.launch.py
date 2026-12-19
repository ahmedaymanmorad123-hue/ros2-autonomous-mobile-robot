import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    nav_share = get_package_share_directory("amr_navigation")
    slam_toolbox_dir = get_package_share_directory("slam_toolbox")

    slam_params_file = os.path.join(nav_share, "config", "mapper_params_online_async.yaml")
    slam_launch_file = os.path.join(slam_toolbox_dir, "launch", "online_async_launch.py")

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(slam_launch_file),
        launch_arguments={
            "slam_params_file": slam_params_file,
            "use_sim_time": "true",
        }.items(),
    )

    ld = LaunchDescription()
    ld.add_action(slam_launch)
    return ld
