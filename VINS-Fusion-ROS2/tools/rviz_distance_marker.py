#!/usr/bin/env python3

import csv
import math
from datetime import datetime
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64
from visualization_msgs.msg import Marker, MarkerArray


class RvizDistanceMarker(Node):
    """Display straight-line VINS displacement and coordinates in RViz."""

    def __init__(self):
        super().__init__("rviz_distance_marker")

        self.declare_parameter("odometry_topic", "/odometry")
        self.declare_parameter("marker_topic", "/vins_measurement_markers")
        self.declare_parameter("origin_delay_sec", 5.0)
        self.declare_parameter("text_height", 0.09)
        self.declare_parameter("text_offset_z", 0.30)
        self.declare_parameter(
            "result_file", str(Path.home() / "vins_displacement_results.csv")
        )

        odometry_topic = (
            self.get_parameter("odometry_topic").get_parameter_value().string_value
        )
        marker_topic = (
            self.get_parameter("marker_topic").get_parameter_value().string_value
        )
        self.origin_delay_sec = (
            self.get_parameter("origin_delay_sec").get_parameter_value().double_value
        )
        self.text_height = (
            self.get_parameter("text_height").get_parameter_value().double_value
        )
        self.text_offset_z = (
            self.get_parameter("text_offset_z").get_parameter_value().double_value
        )
        self.result_file = Path(
            self.get_parameter("result_file").get_parameter_value().string_value
        ).expanduser()

        self.marker_pub = self.create_publisher(MarkerArray, marker_topic, 10)
        self.distance_pub = self.create_publisher(
            Float64, "/vins_straight_displacement", 10
        )
        self.odom_sub = self.create_subscription(
            Odometry,
            odometry_topic,
            self.odometry_callback,
            qos_profile_sensor_data,
        )

        self.first_message_time = None
        self.origin = None
        self.latest_position = None
        self.frame_id = None
        self.final_result_reported = False

        self.get_logger().info(
            f"Listening to {odometry_topic}; markers: {marker_topic}; "
            f"origin will be set after {self.origin_delay_sec:.1f} s; "
            f"results: {self.result_file}"
        )

    @staticmethod
    def point_tuple(msg):
        p = msg.pose.pose.position
        return (float(p.x), float(p.y), float(p.z))

    def base_marker(self, msg, marker_id, marker_type):
        marker = Marker()
        marker.header = msg.header
        marker.ns = "vins_distance"
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.color.a = 1.0
        return marker

    def text_marker(self, msg, marker_id, position, z_offset, text):
        marker = self.base_marker(msg, marker_id, Marker.TEXT_VIEW_FACING)
        marker.pose.position.x = position[0]
        marker.pose.position.y = position[1]
        marker.pose.position.z = position[2] + z_offset
        marker.scale.z = self.text_height
        marker.color.r = 1.0
        marker.color.g = 1.0
        marker.color.b = 1.0
        marker.text = text
        return marker

    def delete_marker(self, msg, marker_id):
        marker = self.base_marker(msg, marker_id, Marker.TEXT_VIEW_FACING)
        marker.action = Marker.DELETE
        return marker

    def sphere_marker(self, msg, marker_id, position, red, green, blue):
        marker = self.base_marker(msg, marker_id, Marker.SPHERE)
        marker.pose.position.x = position[0]
        marker.pose.position.y = position[1]
        marker.pose.position.z = position[2]
        marker.scale.x = 0.08
        marker.scale.y = 0.08
        marker.scale.z = 0.08
        marker.color.r = red
        marker.color.g = green
        marker.color.b = blue
        return marker

    def line_marker(self, msg, origin, current):
        marker = self.base_marker(msg, 5, Marker.LINE_LIST)
        marker.scale.x = 0.015
        marker.color.r = 1.0
        marker.color.g = 0.8
        marker.color.b = 0.0

        start = msg.pose.pose.position.__class__()
        start.x, start.y, start.z = origin
        end = msg.pose.pose.position.__class__()
        end.x, end.y, end.z = current
        marker.points = [start, end]
        return marker

    def publish_waiting_marker(self, msg, current, remaining):
        markers = MarkerArray()
        markers.markers.append(
            self.text_marker(
                msg,
                0,
                current,
                self.text_offset_z,
                f"Keep still: origin in {max(remaining, 0.0):.1f} s",
            )
        )
        self.marker_pub.publish(markers)

    def odometry_callback(self, msg):
        current = self.point_tuple(msg)
        self.latest_position = current

        if self.frame_id is not None and msg.header.frame_id != self.frame_id:
            self.get_logger().warning("Odometry frame changed; resetting origin")
            self.first_message_time = None
            self.origin = None

        self.frame_id = msg.header.frame_id
        now = self.get_clock().now()

        if self.first_message_time is None:
            self.first_message_time = now

        if self.origin is None:
            elapsed = (now - self.first_message_time).nanoseconds / 1.0e9
            remaining = self.origin_delay_sec - elapsed
            if remaining > 0.0:
                self.publish_waiting_marker(msg, current, remaining)
                return

            self.origin = current
            self.get_logger().info(
                "Origin set: "
                f"x={current[0]:.4f}, y={current[1]:.4f}, z={current[2]:.4f}"
            )

        dx = current[0] - self.origin[0]
        dy = current[1] - self.origin[1]
        dz = current[2] - self.origin[2]
        displacement = math.sqrt(dx * dx + dy * dy + dz * dz)
        manhattan_distance = abs(dx) + abs(dy) + abs(dz)

        distance_msg = Float64()
        distance_msg.data = displacement
        self.distance_pub.publish(distance_msg)

        markers = MarkerArray()
        markers.markers.extend(
            [
                self.text_marker(
                    msg,
                    0,
                    current,
                    self.text_offset_z,
                    f"Straight displacement: {displacement:.3f} m",
                ),
                self.text_marker(
                    msg,
                    1,
                    current,
                    self.text_offset_z - self.text_height,
                    f"{self.frame_id} xyz: "
                    f"x: {current[0]:.2f}, y: {current[1]:.2f}, "
                    f"z: {current[2]:.2f} m",
                ),
                self.text_marker(
                    msg,
                    2,
                    current,
                    self.text_offset_z - 2.0 * self.text_height,
                    f"delta xyz: {dx:+.3f}, {dy:+.3f}, {dz:+.3f} m; "
                    f"Manhattan: {manhattan_distance:.3f} m",
                ),
                self.sphere_marker(msg, 3, self.origin, 0.1, 1.0, 0.1),
                self.sphere_marker(msg, 4, current, 1.0, 0.1, 0.1),
                self.line_marker(msg, self.origin, current),
            ]
        )
        self.marker_pub.publish(markers)

    def report_final_result(self):
        """Print and save the displacement measured when Ctrl+C is pressed."""
        if self.final_result_reported:
            return
        self.final_result_reported = True

        if self.origin is None:
            self.get_logger().warning(
                "No origin was recorded. Keep the node running until the "
                f"{self.origin_delay_sec:.1f} s countdown finishes."
            )
            return

        if self.latest_position is None:
            self.get_logger().warning("No odometry position was received.")
            return

        end = self.latest_position
        dx = end[0] - self.origin[0]
        dy = end[1] - self.origin[1]
        dz = end[2] - self.origin[2]
        abs_dx = abs(dx)
        abs_dy = abs(dy)
        abs_dz = abs(dz)
        manhattan_distance = abs_dx + abs_dy + abs_dz
        euclidean_distance = math.sqrt(dx * dx + dy * dy + dz * dz)
        timestamp = datetime.now().astimezone().isoformat(timespec="seconds")

        separator = "=" * 62
        lines = [
            separator,
            "FINAL VINS DISPLACEMENT RESULT",
            f"Frame             : {self.frame_id}",
            f"Start position    : x={self.origin[0]:.6f}, "
            f"y={self.origin[1]:.6f}, z={self.origin[2]:.6f} m",
            f"End position      : x={end[0]:.6f}, "
            f"y={end[1]:.6f}, z={end[2]:.6f} m",
            f"Signed displacement: dx={dx:+.6f}, "
            f"dy={dy:+.6f}, dz={dz:+.6f} m",
            f"Axis displacement : |dx|={abs_dx:.6f}, "
            f"|dy|={abs_dy:.6f}, |dz|={abs_dz:.6f} m",
            f"Manhattan distance: {manhattan_distance:.6f} m",
            f"Euclidean distance: {euclidean_distance:.6f} m",
            f"Saved to          : {self.result_file}",
            separator,
        ]
        for line in lines:
            self.get_logger().info(line)

        self.result_file.parent.mkdir(parents=True, exist_ok=True)
        file_exists = self.result_file.exists()
        with self.result_file.open("a", newline="", encoding="utf-8") as csv_file:
            writer = csv.writer(csv_file)
            if not file_exists:
                writer.writerow(
                    [
                        "timestamp",
                        "frame_id",
                        "start_x_m",
                        "start_y_m",
                        "start_z_m",
                        "end_x_m",
                        "end_y_m",
                        "end_z_m",
                        "dx_m",
                        "dy_m",
                        "dz_m",
                        "abs_dx_m",
                        "abs_dy_m",
                        "abs_dz_m",
                        "manhattan_m",
                        "euclidean_m",
                    ]
                )
            writer.writerow(
                [
                    timestamp,
                    self.frame_id,
                    *self.origin,
                    *end,
                    dx,
                    dy,
                    dz,
                    abs_dx,
                    abs_dy,
                    abs_dz,
                    manhattan_distance,
                    euclidean_distance,
                ]
            )


def main(args=None):
    rclpy.init(args=args)
    node = RvizDistanceMarker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Ctrl+C received; recording the final position.")
    finally:
        node.report_final_result()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
