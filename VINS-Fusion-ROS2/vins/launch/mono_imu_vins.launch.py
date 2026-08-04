#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_config = PathJoinSubstitution(
        [FindPackageShare("vins"), "config", "my_mono_imu_config.yaml"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                default_value=default_config,
                description="Path to a monocular camera + IMU VINS configuration",
            ),
            Node(
                package="vins",
                executable="vins_node",
                output="screen",
                arguments=[LaunchConfiguration("config_file")],
            ),
        ]
    )
