#!/usr/bin/env python3
"""Static health check for a ROS 2 sensor_msgs/msg/Imu topic."""

import math
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


class ImuHealthCheck(Node):
    def __init__(self):
        super().__init__("imu_health_check")

        # Defaults match witmotion_ros/config/wt901.yml.
        self.declare_parameter("topic", "/imu")
        self.declare_parameter("duration", 15.0)
        self.declare_parameter("warmup", 2.0)
        self.declare_parameter("wait_timeout", 10.0)
        self.declare_parameter("expected_hz", 20.0)
        self.declare_parameter("gravity", 9.80665)

        # These are general-purpose warning limits, not sensor calibration values.
        self.declare_parameter("gyro_mean_limit", 0.03)       # rad/s
        self.declare_parameter("gyro_std_limit", 0.01)        # rad/s
        self.declare_parameter("acc_norm_error_limit", 0.75)  # m/s^2
        self.declare_parameter("acc_std_limit", 0.20)         # m/s^2

        self.topic = str(self.get_parameter("topic").value)
        self.duration = float(self.get_parameter("duration").value)
        self.warmup = float(self.get_parameter("warmup").value)
        self.wait_timeout = float(self.get_parameter("wait_timeout").value)
        self.expected_hz = float(self.get_parameter("expected_hz").value)
        self.gravity = float(self.get_parameter("gravity").value)

        self.gyro_mean_limit = float(
            self.get_parameter("gyro_mean_limit").value
        )
        self.gyro_std_limit = float(self.get_parameter("gyro_std_limit").value)
        self.acc_norm_error_limit = float(
            self.get_parameter("acc_norm_error_limit").value
        )
        self.acc_std_limit = float(self.get_parameter("acc_std_limit").value)

        self.acc = []
        self.gyro = []
        self.orientation_norms = []
        self.orientation_unavailable_count = 0
        self.empty_frame_id_count = 0
        self.header_times = []
        self.arrival_times = []
        self.non_finite_count = 0
        self.all_zero_count = 0
        self.zero_stamp_count = 0

        self.node_start = time.monotonic()
        self.first_message_time = None
        self.finished = False
        self.exit_code = 1

        self.create_subscription(
            Imu, self.topic, self.imu_callback, qos_profile_sensor_data
        )
        self.create_timer(0.1, self.timer_callback)

        self.get_logger().info(
            f"等待 {self.topic}；收到数据后预热 {self.warmup:.1f}s，"
            f"再静置采样 {self.duration:.1f}s。采样期间不要移动 IMU。"
        )

    def imu_callback(self, msg: Imu):
        now = time.monotonic()
        if self.first_message_time is None:
            self.first_message_time = now
            self.get_logger().info("已收到第一帧 IMU 数据，开始预热。")

        if now - self.first_message_time < self.warmup:
            return

        values = np.array(
            [
                msg.linear_acceleration.x,
                msg.linear_acceleration.y,
                msg.linear_acceleration.z,
                msg.angular_velocity.x,
                msg.angular_velocity.y,
                msg.angular_velocity.z,
            ],
            dtype=float,
        )

        if not np.all(np.isfinite(values)):
            self.non_finite_count += 1
            return

        if np.all(values == 0.0):
            self.all_zero_count += 1

        if not msg.header.frame_id:
            self.empty_frame_id_count += 1

        quaternion = np.array(
            [
                msg.orientation.x,
                msg.orientation.y,
                msg.orientation.z,
                msg.orientation.w,
            ],
            dtype=float,
        )
        orientation_disabled = (
            len(msg.orientation_covariance) > 0
            and msg.orientation_covariance[0] < 0.0
        )
        if (
            orientation_disabled
            or not np.all(np.isfinite(quaternion))
            or np.linalg.norm(quaternion) < 1e-12
        ):
            self.orientation_unavailable_count += 1
        else:
            self.orientation_norms.append(float(np.linalg.norm(quaternion)))

        stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(
            msg.header.stamp.nanosec
        )
        if stamp_ns == 0:
            self.zero_stamp_count += 1

        self.acc.append(values[0:3])
        self.gyro.append(values[3:6])
        self.header_times.append(stamp_ns * 1e-9)
        self.arrival_times.append(now)

    def timer_callback(self):
        now = time.monotonic()

        if self.first_message_time is None:
            if now - self.node_start >= self.wait_timeout:
                self.get_logger().error(
                    f"{self.wait_timeout:.1f}s 内没有收到 {self.topic}。"
                    "请检查话题名、消息类型和 QoS。"
                )
                self.finished = True
            return

        if now - self.first_message_time >= self.warmup + self.duration:
            self.report()
            self.finished = True

    @staticmethod
    def vector_text(vector):
        return "[" + ", ".join(f"{value: .6f}" for value in vector) + "]"

    def report(self):
        sample_count = len(self.acc)
        if sample_count < 2:
            self.get_logger().error("有效样本不足，无法统计。")
            return

        acc = np.asarray(self.acc)
        gyro = np.asarray(self.gyro)
        header_times = np.asarray(self.header_times)
        arrival_times = np.asarray(self.arrival_times)

        acc_mean = np.mean(acc, axis=0)
        acc_std = np.std(acc, axis=0, ddof=1)
        acc_min = np.min(acc, axis=0)
        acc_max = np.max(acc, axis=0)
        gyro_mean = np.mean(gyro, axis=0)
        gyro_std = np.std(gyro, axis=0, ddof=1)
        gyro_min = np.min(gyro, axis=0)
        gyro_max = np.max(gyro, axis=0)

        acc_norm = np.linalg.norm(acc, axis=1)
        gyro_norm = np.linalg.norm(gyro, axis=1)

        header_dt = np.diff(header_times)
        valid_header_dt = header_dt[header_dt > 0.0]
        arrival_dt = np.diff(arrival_times)

        non_increasing_stamps = int(np.count_nonzero(header_dt <= 0.0))
        if valid_header_dt.size:
            median_dt = float(np.median(valid_header_dt))
            measured_hz = 1.0 / median_dt
            gap_count = int(np.count_nonzero(valid_header_dt > 3.0 * median_dt))
            max_gap = float(np.max(valid_header_dt))
        else:
            median_dt = math.nan
            measured_hz = math.nan
            gap_count = 0
            max_gap = math.nan

        arrival_hz = (
            1.0 / float(np.median(arrival_dt))
            if arrival_dt.size and np.median(arrival_dt) > 0.0
            else math.nan
        )

        checks = []

        def add_check(ok, name, detail):
            checks.append(bool(ok))
            state = "PASS" if ok else "WARN"
            print(f"[{state}] {name}: {detail}")

        print("\n================ IMU 静置检测报告 ================")
        print(f"话题                  : {self.topic}")
        print(f"有效样本数            : {sample_count}")
        print(f"消息时间戳频率        : {measured_hz:.3f} Hz")
        print(f"本机接收频率          : {arrival_hz:.3f} Hz")
        print(f"时间戳中断/倒退数量   : {non_increasing_stamps}")
        print(f"大间隔数量(>3倍中值) : {gap_count}")
        print(f"最大消息时间间隔      : {max_gap:.6f} s")
        print(f"零时间戳数量          : {self.zero_stamp_count}")
        print(f"NaN/Inf 消息数量      : {self.non_finite_count}")
        print(f"六轴全部为零的数量    : {self.all_zero_count}")
        print(f"空 frame_id 数量      : {self.empty_frame_id_count}")
        print(f"无效姿态四元数数量    : {self.orientation_unavailable_count}")

        print("\n线加速度 [x, y, z]，单位 m/s^2")
        print(f"  mean : {self.vector_text(acc_mean)}")
        print(f"  std  : {self.vector_text(acc_std)}")
        print(f"  min  : {self.vector_text(acc_min)}")
        print(f"  max  : {self.vector_text(acc_max)}")
        print(
            f"  |a| mean/std        : "
            f"{np.mean(acc_norm):.6f} / {np.std(acc_norm, ddof=1):.6f}"
        )

        print("\n角速度 [x, y, z]，单位 rad/s")
        print(f"  mean : {self.vector_text(gyro_mean)}")
        print(f"  std  : {self.vector_text(gyro_std)}")
        print(f"  min  : {self.vector_text(gyro_min)}")
        print(f"  max  : {self.vector_text(gyro_max)}")
        print(
            f"  |w| mean/max        : "
            f"{np.mean(gyro_norm):.6f} / {np.max(gyro_norm):.6f}"
        )

        if self.orientation_norms:
            orientation_norms = np.asarray(self.orientation_norms)
            print("\n姿态四元数")
            print(
                f"  norm mean/min/max   : {np.mean(orientation_norms):.6f} / "
                f"{np.min(orientation_norms):.6f} / "
                f"{np.max(orientation_norms):.6f}"
            )

        print("\n自动检查（通用经验阈值）")
        add_check(
            self.non_finite_count == 0,
            "数值有效性",
            f"NaN/Inf={self.non_finite_count}",
        )
        add_check(
            self.all_zero_count == 0,
            "全零数据",
            f"all-zero={self.all_zero_count}",
        )
        add_check(
            self.zero_stamp_count == 0 and non_increasing_stamps == 0,
            "时间戳",
            f"zero={self.zero_stamp_count}, non-increasing={non_increasing_stamps}",
        )
        add_check(
            self.empty_frame_id_count == 0,
            "frame_id",
            f"empty={self.empty_frame_id_count}",
        )
        add_check(
            gap_count == 0,
            "数据连续性",
            f"large gaps={gap_count}, max gap={max_gap:.6f}s",
        )

        if self.expected_hz > 0.0 and math.isfinite(measured_hz):
            rate_error = abs(measured_hz - self.expected_hz) / self.expected_hz
            add_check(
                rate_error <= 0.10,
                "发布频率",
                f"{measured_hz:.3f}Hz，期望 {self.expected_hz:.3f}Hz",
            )

        mean_acc_norm = float(np.mean(acc_norm))
        add_check(
            abs(mean_acc_norm - self.gravity) <= self.acc_norm_error_limit,
            "静止加速度模长",
            f"{mean_acc_norm:.4f}m/s^2，期望约 {self.gravity:.4f}m/s^2",
        )
        add_check(
            float(np.max(acc_std)) <= self.acc_std_limit,
            "加速度静态波动",
            f"最大轴标准差={np.max(acc_std):.6f}m/s^2",
        )
        add_check(
            float(np.linalg.norm(gyro_mean)) <= self.gyro_mean_limit,
            "陀螺仪静态零偏",
            f"|mean|={np.linalg.norm(gyro_mean):.6f}rad/s",
        )
        add_check(
            float(np.max(gyro_std)) <= self.gyro_std_limit,
            "陀螺仪静态波动",
            f"最大轴标准差={np.max(gyro_std):.6f}rad/s",
        )

        if self.orientation_norms:
            max_quaternion_norm_error = float(
                np.max(np.abs(np.asarray(self.orientation_norms) - 1.0))
            )
            add_check(
                max_quaternion_norm_error <= 0.02,
                "姿态四元数归一化",
                f"最大 |norm-1|={max_quaternion_norm_error:.6f}",
            )
        else:
            print(
                "[INFO] 姿态四元数不可用；VINS-Fusion主要使用角速度和加速度，"
                "因此这本身不妨碍VINS。"
            )

        passed = all(checks)
        self.exit_code = 0 if passed else 2
        result = "全部通过" if passed else "存在警告，请结合传感器规格检查"
        print(f"\n结论: {result}")
        print(
            "说明: 原始 IMU 静止时角速度应接近 0；"
            "加速度三个分量不一定为 0，但模长应接近重力加速度。"
        )
        print("===================================================\n")


def main(args=None):
    rclpy.init(args=args)
    node = ImuHealthCheck()

    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        node.get_logger().warning("检测被用户中断。")
    finally:
        exit_code = node.exit_code
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    return exit_code


if __name__ == "__main__":
    sys.exit(main())
