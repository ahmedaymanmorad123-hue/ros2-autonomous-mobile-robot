import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("amr_control")
    controllers_yaml = os.path.join(pkg_share, "config", "controllers.yaml")
    ekf_config = os.path.join(pkg_share, "config", "ekf.yaml")

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "30",
            "--switch-timeout", "30",
        ],
        output="screen",
    )

    diff_drive_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "diff_drive_controller",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "30",
            "--switch-timeout", "30",
            "--param-file", controllers_yaml,
        ],
        output="screen",
    )

    delay_diff_drive_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[diff_drive_controller_spawner],
        )
    )

    noisy_encoder_node = Node(
        package="amr_control",
        executable="noisy_encoder_node",
        name="noisy_encoder_node",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    ekf_filter_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[ekf_config, {"use_sim_time": True}],
    )

    lifecycle_manager_ekf = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_ekf",
        output="screen",
        parameters=[
            {"use_sim_time": True},
            {"autostart": True},
            {"node_names": ["ekf_filter_node"]},
            {"bond_timeout": 0.0},
        ],
    )

    ld = LaunchDescription()
    ld.add_action(joint_state_broadcaster_spawner)
    ld.add_action(delay_diff_drive_spawner)
    ld.add_action(noisy_encoder_node)
    ld.add_action(ekf_filter_node)
    ld.add_action(lifecycle_manager_ekf)
    return ld
