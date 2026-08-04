#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    video_device = LaunchConfiguration("video_device")
    config_file = LaunchConfiguration("config_file")

    declare_video_device = DeclareLaunchArgument(
        "video_device",
        default_value="/dev/video0",
        description="单目相机设备路径",
    )

    declare_config_file = DeclareLaunchArgument(
        "config_file",
        default_value=PathJoinSubstitution(
            [FindPackageShare("vins"), "config", "my_mono_imu_config.yaml"]
        ),
        description="VINS-Fusion 配置文件绝对路径",
    )

    witmotion_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("witmotion_ros"), "launch", "wt901_launch.py"]
            )
        )
    )

    camera_node = Node(
        package="v4l2_camera",
        executable="v4l2_camera_node",
        name="camera",
        output="screen",
        parameters=[
            {
                "video_device": video_device,
                "pixel_format": "YUYV",
                "output_encoding": "mono8",
                "image_size": [640, 480],
                "time_per_frame": [1, 20],
                "camera_frame_id": "cam0",
            }
        ],
        remappings=[
            ("image_raw", "/cam0/image_raw"),
            ("camera_info", "/cam0/camera_info"),
        ],
    )

    vins_node = TimerAction(
        period=3.0,
        actions=[
            Node(
                package="vins",
                executable="vins_node",
                name="vins_estimator",
                output="screen",
                arguments=[config_file],
            )
        ],
    )

    vins_rviz = TimerAction(
        period=5.0,
        actions=[
            IncludeLaunchDescription(
                AnyLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare("vins"), "launch", "vins_rviz.launch.xml"]
                    )
                )
            )
        ],
    )

    return LaunchDescription(
        [
            declare_video_device,
            declare_config_file,
            witmotion_launch,
            camera_node,
            vins_node,
            vins_rviz,
        ]
    )
