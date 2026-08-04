"""Launch the camera with the settings expected by VINS-Fusion."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    video_device = LaunchConfiguration("video_device")
    camera_frame_id = LaunchConfiguration("camera_frame_id")
    use_v4l2_buffer_timestamps = ParameterValue(
        LaunchConfiguration("use_v4l2_buffer_timestamps"),
        value_type=bool,
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "video_device",
                default_value="/dev/video0",
                description="V4L2 camera device",
            ),
            DeclareLaunchArgument(
                "camera_frame_id",
                default_value="cam0",
                description="Frame ID used in image and camera-info messages",
            ),
            DeclareLaunchArgument(
                "use_v4l2_buffer_timestamps",
                default_value="false",
                description="Use camera-driver timestamps instead of ROS system time",
            ),
            Node(
                package="v4l2_camera",
                executable="v4l2_camera_node",
                name="v4l2_camera",
                output="screen",
                parameters=[
                    {
                        "video_device": video_device,
                        "pixel_format": "YUYV",
                        "output_encoding": "mono8",
                        "image_size": [640, 480],
                        "time_per_frame": [1, 30],
                        "camera_frame_id": camera_frame_id,
                        # VINS and ros2 topic echo commonly request RELIABLE QoS.
                        "use_sensor_data_qos": False,
                        # Publish sensor_msgs/Image directly on image_raw.
                        "use_image_transport": False,
                        # Keep camera and IMU in the same ROS system-time domain.
                        # V4L2 buffer timestamps are often monotonic on USB cameras/VMs.
                        "use_v4l2_buffer_timestamps": use_v4l2_buffer_timestamps,
                    }
                ],
                remappings=[
                    ("image_raw", "/cam0/image_raw"),
                    ("camera_info", "/cam0/camera_info"),
                ],
            ),
        ]
    )

