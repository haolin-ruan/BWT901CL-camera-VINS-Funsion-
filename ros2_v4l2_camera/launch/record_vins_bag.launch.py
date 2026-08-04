"""Record camera and IMU topics for offline VINS-Fusion playback."""

from datetime import datetime
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bag_root = Path.home() / "vins_bags"
    bag_root.mkdir(parents=True, exist_ok=True)
    default_output = bag_root / datetime.now().strftime("vins_%Y%m%d_%H%M%S")

    bag_output = LaunchConfiguration("bag_output")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "bag_output",
                default_value=str(default_output),
                description="Output directory for the rosbag2 recording",
            ),
            ExecuteProcess(
                cmd=[
                    "ros2",
                    "bag",
                    "record",
                    "--output",
                    bag_output,
                    "/cam0/image_raw",
                    "/cam0/camera_info",
                    "/imu",
                ],
                output="screen",
            ),
        ]
    )
