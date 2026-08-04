# VINS-Fusion ROS 2 Humble — Monocular Camera + IMU

This is a focused ROS 2 Humble package set for **monocular visual-inertial odometry**. It keeps the complete VINS estimator and camera-model code required at build and run time, while excluding stereo/dataset examples, loop closure, GPS/global fusion, large vocabularies, demo media, and calibration image sets.

## Included

- `camera_models`: camera projection models required by `vins`
- `vins`: estimator, IMU preintegration, initialization, feature tracking and ROS 2 node
- `vins/config`: one-camera calibration, IMU/camera parameters and RViz configuration
- `tools`: optional calibration and sensor-check scripts

Loop closure and GPS/global fusion are intentionally not included. The estimator still provides local monocular visual-inertial odometry.

## Requirements

- Ubuntu 22.04 and ROS 2 Humble
- OpenCV, Ceres Solver, Eigen3 and Boost
- ROS packages declared in both `package.xml` files
- A camera publisher and an IMU publisher

Install the ROS dependencies from the workspace root:

```bash
rosdep install --from-paths src --ignore-src -r -y
```

## Build

Clone this repository under the `src` directory of a ROS 2 workspace:

```bash
cd ~/ros2_ws
colcon build --symlink-install --packages-up-to vins
source install/setup.bash
```

## Configure sensors

The supplied configuration expects:

- image: `/cam0/image_raw`, 640 x 480, mono8
- IMU: `/imu`

Before real use, verify these files:

- `vins/config/cam0.yaml`: camera intrinsics and distortion
- `vins/config/my_mono_imu_config.yaml`: topics, IMU noise, camera-to-IMU extrinsics and time offset

The included numerical calibration belongs to the original sensor setup. A different camera or IMU must be calibrated; copying these numbers unchanged can produce incorrect odometry even though the node starts successfully.

## Run

Start your own camera and IMU drivers first, then run the hardware-independent estimator launch:

```bash
ros2 launch vins mono_imu_vins.launch.py
```

Use another configuration without editing the package:

```bash
ros2 launch vins mono_imu_vins.launch.py config_file:=/absolute/path/to/config.yaml
```

RViz can be started separately:

```bash
ros2 launch vins vins_rviz.launch.xml
```

`mono_imu_vins_all.launch.py` is an optional example for the original setup. It also starts `witmotion_ros` and `v4l2_camera`, so those packages are required only when using that launch file.

## License

The source code remains under GPLv3. See `LICENCE`.
