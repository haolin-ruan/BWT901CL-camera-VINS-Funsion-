#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
单目相机棋盘格内参标定。

操作：
- 检测到棋盘格后按 SPACE 保存当前视角
- 按 C 开始标定
- 按 Q 或 Esc 退出

默认棋盘格：
- 8 列 × 5 行“内角点”
- 每个方格边长 30 mm

输出目录默认：
./mono_calibration_output/
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import cv2
import numpy as np


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="使用棋盘格标定单目相机内参")
    parser.add_argument("--device", type=int, default=0, help="/dev/videoN 中的 N，默认 0")
    parser.add_argument("--cols", type=int, default=8, help="棋盘格内角点列数，默认 8")
    parser.add_argument("--rows", type=int, default=5, help="棋盘格内角点行数，默认 5")
    parser.add_argument("--square-mm", type=float, default=30.0, help="棋盘格单格边长，单位 mm")
    parser.add_argument("--frames", type=int, default=30, help="推荐采集图像数量，默认 30")
    parser.add_argument("--width", type=int, default=640, help="相机图像宽度，默认 1280")
    parser.add_argument("--height", type=int, default=480, help="相机图像高度，默认 720")
    parser.add_argument("--fps", type=int, default=30, help="目标帧率，默认 30")
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("mono_calibration_output2"),
        help="输出目录，默认 ./mono_calibration_output",
    )
    return parser.parse_args()


def open_camera(args: argparse.Namespace) -> cv2.VideoCapture:
    cap = cv2.VideoCapture(args.device, cv2.CAP_V4L2)
    if not cap.isOpened():
        raise RuntimeError(
            f"无法打开 /dev/video{args.device}，请检查设备编号、USB 连接和访问权限。"
        )

    # 优先使用 MJPG，避免高分辨率下退回低帧率 YUYV。
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    cap.set(cv2.CAP_PROP_FPS, args.fps)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap


def make_object_points(cols: int, rows: int, square_m: float) -> np.ndarray:
    """生成棋盘格角点在棋盘格坐标系中的三维坐标，Z 全部为 0。"""
    obj = np.zeros((rows * cols, 3), dtype=np.float32)
    obj[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2)
    obj[:, :2] *= square_m
    return obj


def detect_corners(gray: np.ndarray, pattern: tuple[int, int]):
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
    found, corners = cv2.findChessboardCorners(gray, pattern, flags)

    if found:
        criteria = (
            cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER,
            40,
            1e-4,
        )
        corners = cv2.cornerSubPix(
            gray,
            corners,
            winSize=(11, 11),
            zeroZone=(-1, -1),
            criteria=criteria,
        )
    return found, corners


def compute_view_errors(
    object_points: list[np.ndarray],
    image_points: list[np.ndarray],
    rvecs: tuple[np.ndarray, ...],
    tvecs: tuple[np.ndarray, ...],
    camera_matrix: np.ndarray,
    distortion: np.ndarray,
) -> list[float]:
    errors: list[float] = []
    for obj, observed, rvec, tvec in zip(
        object_points, image_points, rvecs, tvecs
    ):
        projected, _ = cv2.projectPoints(
            obj, rvec, tvec, camera_matrix, distortion
        )
        error = cv2.norm(observed, projected, cv2.NORM_L2) / math.sqrt(
            len(projected)
        )
        errors.append(float(error))
    return errors


def save_yaml(
    path: Path,
    image_size: tuple[int, int],
    camera_matrix: np.ndarray,
    distortion: np.ndarray,
    rms: float,
    mean_error: float,
) -> None:
    fs = cv2.FileStorage(str(path), cv2.FILE_STORAGE_WRITE)
    if not fs.isOpened():
        raise RuntimeError(f"无法写入标定文件：{path}")

    fs.write("image_width", image_size[0])
    fs.write("image_height", image_size[1])
    fs.write("camera_matrix", camera_matrix)
    fs.write("distortion_coefficients", distortion)
    fs.write("rms_reprojection_error", float(rms))
    fs.write("mean_view_reprojection_error", float(mean_error))
    fs.release()


def save_vins_yaml(
    path: Path,
    image_size: tuple[int, int],
    camera_matrix: np.ndarray,
    distortion: np.ndarray,
) -> None:
    fx = float(camera_matrix[0, 0])
    fy = float(camera_matrix[1, 1])
    cx = float(camera_matrix[0, 2])
    cy = float(camera_matrix[1, 2])

    coeff = distortion.reshape(-1)
    k1 = float(coeff[0]) if len(coeff) > 0 else 0.0
    k2 = float(coeff[1]) if len(coeff) > 1 else 0.0
    p1 = float(coeff[2]) if len(coeff) > 2 else 0.0
    p2 = float(coeff[3]) if len(coeff) > 3 else 0.0

    text = f"""%YAML:1.0
---
model_type: PINHOLE
camera_name: cam0
image_width: {image_size[0]}
image_height: {image_size[1]}
distortion_parameters:
   k1: {k1:.16g}
   k2: {k2:.16g}
   p1: {p1:.16g}
   p2: {p2:.16g}
projection_parameters:
   fx: {fx:.16g}
   fy: {fy:.16g}
   cx: {cx:.16g}
   cy: {cy:.16g}
"""
    path.write_text(text, encoding="utf-8")


def calibrate(
    object_points: list[np.ndarray],
    image_points: list[np.ndarray],
    image_size: tuple[int, int],
    preview: np.ndarray,
    output_dir: Path,
) -> bool:
    if len(image_points) < 10:
        print(f"至少需要 10 张有效图像，目前只有 {len(image_points)} 张。")
        return False

    rms, camera_matrix, distortion, rvecs, tvecs = cv2.calibrateCamera(
        object_points,
        image_points,
        image_size,
        None,
        None,
    )

    view_errors = compute_view_errors(
        object_points,
        image_points,
        rvecs,
        tvecs,
        camera_matrix,
        distortion,
    )
    mean_error = float(np.mean(view_errors))
    max_error = float(np.max(view_errors))

    calibration_path = output_dir / "camera_calibration.yaml"
    vins_path = output_dir / "cam0.yaml"
    preview_path = output_dir / "undistorted_preview.png"
    errors_path = output_dir / "view_errors.txt"

    save_yaml(
        calibration_path,
        image_size,
        camera_matrix,
        distortion,
        float(rms),
        mean_error,
    )
    save_vins_yaml(vins_path, image_size, camera_matrix, distortion)

    new_matrix, roi = cv2.getOptimalNewCameraMatrix(
        camera_matrix,
        distortion,
        image_size,
        1.0,
        image_size,
    )
    undistorted = cv2.undistort(
        preview,
        camera_matrix,
        distortion,
        None,
        new_matrix,
    )
    cv2.imwrite(str(preview_path), undistorted)

    with errors_path.open("w", encoding="utf-8") as f:
        for index, error in enumerate(view_errors, start=1):
            f.write(f"view_{index:03d}: {error:.6f} px\n")

    print("\n========== 标定完成 ==========")
    print(f"分辨率：{image_size[0]} x {image_size[1]}")
    print(f"有效图像：{len(image_points)} 张")
    print(f"OpenCV RMS 重投影误差：{rms:.6f} px")
    print(f"平均单图重投影误差：{mean_error:.6f} px")
    print(f"最大单图重投影误差：{max_error:.6f} px")
    print("\n相机内参矩阵 K：")
    print(camera_matrix)
    print("\n畸变系数：")
    print(distortion.reshape(-1))
    print(f"\n有效 ROI：{roi}")
    print("\n输出文件：")
    print(f"  OpenCV 标定文件：{calibration_path}")
    print(f"  VINS 相机文件：  {vins_path}")
    print(f"  去畸变预览：     {preview_path}")
    print(f"  各图误差：       {errors_path}")

    if rms < 0.5:
        print("\n结果评价：很好。")
    elif rms < 1.0:
        print("\n结果评价：通常可用，建议再用验证脚本检查边缘直线。")
    else:
        print("\n结果评价：误差偏大，建议重新采集更清晰、姿态更多样的棋盘格图像。")

    return True


def main() -> int:
    args = parse_args()

    if args.cols < 2 or args.rows < 2:
        print("内角点行列数必须大于等于 2。", file=sys.stderr)
        return 2
    if args.square_mm <= 0:
        print("方格边长必须大于 0。", file=sys.stderr)
        return 2

    output_dir = args.output.expanduser().resolve()
    image_dir = output_dir / "accepted_images"
    image_dir.mkdir(parents=True, exist_ok=True)

    print(f"输出目录：{output_dir}")
    print(f"棋盘格：{args.cols} 列 × {args.rows} 行内角点")
    print(f"方格边长：{args.square_mm} mm")
    print("操作：检测成功后按 SPACE 保存，按 C 标定，按 Q/Esc 退出。")
    print("采集时请让棋盘格覆盖画面中心、四角和边缘，并改变距离与倾角。")

    pattern = (args.cols, args.rows)
    template = make_object_points(
        args.cols,
        args.rows,
        args.square_mm / 1000.0,
    )

    object_points: list[np.ndarray] = []
    image_points: list[np.ndarray] = []
    image_size: tuple[int, int] | None = None
    last_accepted_frame: np.ndarray | None = None

    try:
        cap = open_camera(args)
    except RuntimeError as exc:
        print(exc, file=sys.stderr)
        return 1

    actual_width = int(round(cap.get(cv2.CAP_PROP_FRAME_WIDTH)))
    actual_height = int(round(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
    actual_fps = cap.get(cv2.CAP_PROP_FPS)
    print(
        f"相机实际参数：{actual_width}x{actual_height}，"
        f"驱动报告 {actual_fps:.1f} FPS"
    )

    try:
        while True:
            ok, frame = cap.read()
            if not ok or frame is None:
                print("读取相机图像失败。", file=sys.stderr)
                return 1

            height, width = frame.shape[:2]
            current_size = (width, height)

            if image_size is None:
                image_size = current_size
            elif current_size != image_size:
                print("采集过程中分辨率发生变化，标定已中止。", file=sys.stderr)
                return 1

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            found, corners = detect_corners(gray, pattern)

            display = frame.copy()
            if found:
                cv2.drawChessboardCorners(display, pattern, corners, found)

            status_color = (0, 255, 0) if found else (0, 0, 255)
            status_text = "DETECTED - SPACE TO SAVE" if found else "BOARD NOT DETECTED"

            cv2.putText(
                display,
                status_text,
                (20, 35),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                status_color,
                2,
            )
            cv2.putText(
                display,
                f"Accepted: {len(image_points)}/{args.frames}",
                (20, 70),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (255, 255, 0),
                2,
            )

            cv2.imshow("Monocular Camera Calibration", display)
            key = cv2.waitKey(1) & 0xFF

            if key == 32 and found:  # SPACE
                image_points.append(corners.copy())
                object_points.append(template.copy())
                last_accepted_frame = frame.copy()

                filename = image_dir / f"view_{len(image_points):03d}.png"
                if not cv2.imwrite(str(filename), frame):
                    print(f"保存图像失败：{filename}", file=sys.stderr)
                    return 1
                print(f"已保存第 {len(image_points)} 张：{filename}")

            elif key in (ord("c"), ord("C")):
                if (
                    image_size is not None
                    and last_accepted_frame is not None
                    and calibrate(
                        object_points,
                        image_points,
                        image_size,
                        last_accepted_frame,
                        output_dir,
                    )
                ):
                    return 0

            elif key in (ord("q"), ord("Q"), 27):
                return 0

    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    raise SystemExit(main())
