#!/usr/bin/env python3
"""Interactive motion-response check for a ROS 2 sensor_msgs/msg/Imu topic."""

import math
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


class ImuMotionCheck(Node):
    def __init__(self):
        super().__init__("imu_motion_check")

        # Defaults match witmotion_ros/config/wt901.yml.
        self.declare_parameter("topic", "/imu")
        self.declare_parameter("warmup", 2.0)
        self.declare_parameter("baseline_duration", 5.0)
        self.declare_parameter("motion_duration", 30.0)
        self.declare_parameter("wait_timeout", 10.0)
        self.declare_parameter("expected_hz", 20.0)

        # Generic activity thresholds. They can be adjusted for gentler motion.
        self.declare_parameter("gyro_activity_threshold", 0.30)  # rad/s
        self.declare_parameter("acc_activity_threshold", 2.00)   # m/s^2
        self.declare_parameter("max_frozen_ratio", 0.20)

        self.topic = str(self.get_parameter("topic").value)
        self.warmup = float(self.get_parameter("warmup").value)
        self.baseline_duration = float(
            self.get_parameter("baseline_duration").value
        )
        self.motion_duration = float(
            self.get_parameter("motion_duration").value
        )
        self.wait_timeout = float(self.get_parameter("wait_timeout").value)
        self.expected_hz = float(self.get_parameter("expected_hz").value)
        self.gyro_activity_threshold = float(
            self.get_parameter("gyro_activity_threshold").value
        )
        self.acc_activity_threshold = float(
            self.get_parameter("acc_activity_threshold").value
        )
        self.max_frozen_ratio = float(
            self.get_parameter("max_frozen_ratio").value
        )

        self.node_start = time.monotonic()
        self.first_message_time = None
        self.motion_announced = False
        self.finished = False
        self.exit_code = 1

        self.baseline_acc = []
        self.baseline_gyro = []
        self.motion_acc = []
        self.motion_gyro = []
        self.motion_quaternion = []
        self.motion_stamps = []
        self.motion_values = []
        self.invalid_count = 0
        self.zero_stamp_count = 0

        self.create_subscription(
            Imu, self.topic, self.imu_callback, qos_profile_sensor_data
        )
        self.create_timer(0.1, self.timer_callback)

        self.get_logger().info(
            f"等待 {self.topic}。收到数据后请先保持 IMU 静止 "
            f"{self.warmup + self.baseline_duration:.1f}s。"
        )
        self.get_logger().info(
            "随后看到“开始运动”提示时：绕 X/Y/Z 三轴分别正反旋转，"
            "再沿前后、左右、上下三个方向往复移动。不要撞击设备。"
        )

    def imu_callback(self, msg: Imu):
        now = time.monotonic()
        if self.first_message_time is None:
            self.first_message_time = now
            self.get_logger().info("已收到第一帧，开始静止预热和基线采样。")

        elapsed = now - self.first_message_time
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
            self.invalid_count += 1
            return

        if elapsed < self.warmup:
            return

        baseline_end = self.warmup + self.baseline_duration
        if elapsed < baseline_end:
            self.baseline_acc.append(values[0:3])
            self.baseline_gyro.append(values[3:6])
            return

        if elapsed >= baseline_end + self.motion_duration:
            return

        stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(
            msg.header.stamp.nanosec
        )
        if stamp_ns == 0:
            self.zero_stamp_count += 1

        quaternion = np.array(
            [
                msg.orientation.x,
                msg.orientation.y,
                msg.orientation.z,
                msg.orientation.w,
            ],
            dtype=float,
        )

        self.motion_acc.append(values[0:3])
        self.motion_gyro.append(values[3:6])
        self.motion_values.append(values)
        self.motion_stamps.append(stamp_ns * 1e-9)

        if (
            np.all(np.isfinite(quaternion))
            and np.linalg.norm(quaternion) > 1e-12
            and not (
                len(msg.orientation_covariance) > 0
                and msg.orientation_covariance[0] < 0.0
            )
        ):
            self.motion_quaternion.append(
                quaternion / np.linalg.norm(quaternion)
            )

    def timer_callback(self):
        now = time.monotonic()
        if self.first_message_time is None:
            if now - self.node_start >= self.wait_timeout:
                self.get_logger().error(
                    f"{self.wait_timeout:.1f}s 内没有收到 {self.topic}。"
                    "请检查话题名、驱动参数、串口和 QoS。"
                )
                self.finished = True
            return

        elapsed = now - self.first_message_time
        baseline_end = self.warmup + self.baseline_duration

        if elapsed >= baseline_end and not self.motion_announced:
            self.motion_announced = True
            self.get_logger().warning(
                "========== 开始运动测试 =========="
            )
            self.get_logger().warning(
                "现在绕 X、Y、Z 轴分别正反旋转；"
                "并沿 X、Y、Z 方向分别往复移动。"
            )

        if elapsed >= baseline_end + self.motion_duration:
            self.report()
            self.finished = True

    @staticmethod
    def vector_text(vector):
        return "[" + ", ".join(f"{value: .6f}" for value in vector) + "]"

    @staticmethod
    def integrate_absolute_activity(values, timestamps):
        """Trapezoidal integral of |values| using positive timestamp gaps."""
        if len(values) < 2:
            return np.zeros(3)
        dt = np.diff(timestamps)
        valid = dt > 0.0
        midpoint = 0.5 * (np.abs(values[:-1]) + np.abs(values[1:]))
        return np.sum(midpoint[valid] * dt[valid, None], axis=0)

    def report(self):
        if len(self.baseline_acc) < 2 or len(self.motion_acc) < 2:
            self.get_logger().error("静止或运动样本不足，无法统计。")
            return

        baseline_acc = np.asarray(self.baseline_acc)
        baseline_gyro = np.asarray(self.baseline_gyro)
        motion_acc = np.asarray(self.motion_acc)
        motion_gyro = np.asarray(self.motion_gyro)
        motion_values = np.asarray(self.motion_values)
        stamps = np.asarray(self.motion_stamps)

        acc_bias = np.mean(baseline_acc, axis=0)
        gyro_bias = np.mean(baseline_gyro, axis=0)
        acc_delta = motion_acc - acc_bias
        gyro_delta = motion_gyro - gyro_bias

        acc_peak = np.max(np.abs(acc_delta), axis=0)
        gyro_peak = np.max(np.abs(gyro_delta), axis=0)
        acc_range = np.ptp(motion_acc, axis=0)
        gyro_range = np.ptp(motion_gyro, axis=0)
        acc_rms = np.sqrt(np.mean(np.square(acc_delta), axis=0))
        gyro_rms = np.sqrt(np.mean(np.square(gyro_delta), axis=0))

        dt = np.diff(stamps)
        positive_dt = dt[dt > 0.0]
        non_increasing = int(np.count_nonzero(dt <= 0.0))
        if positive_dt.size:
            median_dt = float(np.median(positive_dt))
            measured_hz = 1.0 / median_dt
            gap_count = int(np.count_nonzero(positive_dt > 3.0 * median_dt))
            max_gap = float(np.max(positive_dt))
        else:
            measured_hz = math.nan
            gap_count = 0
            max_gap = math.nan

        if len(motion_values) > 1:
            frozen = np.all(np.diff(motion_values, axis=0) == 0.0, axis=1)
            frozen_ratio = float(np.mean(frozen))
        else:
            frozen_ratio = 1.0

        rotation_activity_rad = self.integrate_absolute_activity(
            gyro_delta, stamps
        )
        rotation_activity_deg = np.degrees(rotation_activity_rad)

        max_orientation_change_deg = None
        if len(self.motion_quaternion) >= 2:
            quaternions = np.asarray(self.motion_quaternion)
            reference = quaternions[0]
            dots = np.clip(
                np.abs(np.sum(quaternions * reference, axis=1)), 0.0, 1.0
            )
            max_orientation_change_deg = float(
                np.degrees(np.max(2.0 * np.arccos(dots)))
            )

        checks = []

        def add_check(ok, name, detail):
            checks.append(bool(ok))
            print(f"[{'PASS' if ok else 'WARN'}] {name}: {detail}")

        print("\n================ IMU 运动检测报告 ================")
        print(f"话题                    : {self.topic}")
        print(f"静止样本数              : {len(baseline_acc)}")
        print(f"运动样本数              : {len(motion_acc)}")
        print(f"测得频率                : {measured_hz:.3f} Hz")
        print(f"时间戳不递增数量        : {non_increasing}")
        print(f"大间隔数量              : {gap_count}")
        print(f"最大时间间隔            : {max_gap:.6f} s")
        print(f"运动阶段完全重复帧比例  : {100.0 * frozen_ratio:.2f}%")
        print(f"NaN/Inf 数量            : {self.invalid_count}")
        print(f"零时间戳数量            : {self.zero_stamp_count}")

        print("\n静止基线")
        print(
            f"  加速度均值 m/s^2      : {self.vector_text(acc_bias)}"
        )
        print(
            f"  角速度均值 rad/s      : {self.vector_text(gyro_bias)}"
        )

        print("\n运动响应 [X, Y, Z]")
        print(
            f"  加速度最大基线偏差    : {self.vector_text(acc_peak)} m/s^2"
        )
        print(
            f"  加速度峰峰值          : {self.vector_text(acc_range)} m/s^2"
        )
        print(
            f"  加速度 RMS            : {self.vector_text(acc_rms)} m/s^2"
        )
        print(
            f"  角速度最大基线偏差    : {self.vector_text(gyro_peak)} rad/s"
        )
        print(
            f"  角速度峰峰值          : {self.vector_text(gyro_range)} rad/s"
        )
        print(
            f"  角速度 RMS            : {self.vector_text(gyro_rms)} rad/s"
        )
        print(
            f"  累计旋转活动量        : "
            f"{self.vector_text(rotation_activity_deg)} deg"
        )
        if max_orientation_change_deg is not None:
            print(
                f"  四元数最大姿态变化    : "
                f"{max_orientation_change_deg:.3f} deg"
            )
        else:
            print("  四元数最大姿态变化    : 不可用（不影响VINS原始IMU输入）")

        print("\n自动检查（要求三个轴都实际运动过）")
        axis_names = ("X", "Y", "Z")
        for index, axis in enumerate(axis_names):
            add_check(
                gyro_peak[index] >= self.gyro_activity_threshold,
                f"陀螺仪 {axis} 轴响应",
                f"peak={gyro_peak[index]:.4f}rad/s，"
                f"阈值={self.gyro_activity_threshold:.4f}",
            )
        for index, axis in enumerate(axis_names):
            add_check(
                acc_peak[index] >= self.acc_activity_threshold,
                f"加速度计 {axis} 轴响应",
                f"peak={acc_peak[index]:.4f}m/s^2，"
                f"阈值={self.acc_activity_threshold:.4f}",
            )

        add_check(
            self.invalid_count == 0,
            "数值有效性",
            f"NaN/Inf={self.invalid_count}",
        )
        add_check(
            self.zero_stamp_count == 0 and non_increasing == 0,
            "时间戳",
            f"zero={self.zero_stamp_count}, non-increasing={non_increasing}",
        )
        add_check(
            gap_count == 0,
            "数据连续性",
            f"large gaps={gap_count}, max gap={max_gap:.6f}s",
        )
        add_check(
            frozen_ratio <= self.max_frozen_ratio,
            "运动阶段数据冻结",
            f"重复帧={100.0 * frozen_ratio:.2f}%，"
            f"允许上限={100.0 * self.max_frozen_ratio:.2f}%",
        )

        if self.expected_hz > 0.0 and math.isfinite(measured_hz):
            rate_error = abs(measured_hz - self.expected_hz) / self.expected_hz
            add_check(
                rate_error <= 0.10,
                "发布频率",
                f"{measured_hz:.3f}Hz，期望 {self.expected_hz:.3f}Hz",
            )

        passed = all(checks)
        self.exit_code = 0 if passed else 2
        print(
            "\n结论: "
            + (
                "全部通过，六轴在本次动作中均有明显响应。"
                if passed
                else "存在警告。若某轴未按要求运动，请重测；否则可能存在死轴、"
                "频率、时间戳或驱动配置问题。"
            )
        )
        print(
            "注意: 本测试验证响应和数据流，不替代标定、Allan方差测试"
            "或相机-IMU时间同步测试。"
        )
        print("===================================================\n")


def main(args=None):
    rclpy.init(args=args)
    node = ImuMotionCheck()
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
