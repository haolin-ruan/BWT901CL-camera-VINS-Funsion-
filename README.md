# 基于 VINS-Fusion 的单目相机与 BWT901CL IMU 自定位项目

本项目是一个开源教学项目，使用深圳维特智能科技有限公司的 BWT901CL IMU，结合维特自研的单目相机与 VINS-Fusion 算法，实现视觉惯性自定位。本项目使用了VINS-Funsion算法进行定位获取位姿和轨迹

**作者：** 阮浩林

## 项目演示

![项目演示：7 月 31 日](images/7月31日.gif)

![项目演示：8 月 3 日](images/8月3日.gif)

## 使用的开源项目

- [witmotion_IMU_ros](https://github.com/ElettraSciComp/witmotion_IMU_ros.git)：维特智能 IMU 的 ROS 驱动。
- [VINS-Fusion](https://github.com/HKUST-Aerial-Robotics/VINS-Fusion.git)：本项目使用其中的单目相机与 IMU 融合算法。
- [ros2_v4l2_camera](https://github.com/tier4/ros2_v4l2_camera.git)：用于发布单目相机图像话题的 ROS 2 节点。

## 1. 准备工作

### 1.1 系统与 ROS 环境

本项目基于以下环境：

- Ubuntu 22.04
- ROS 2 Humble

开始前，请先完成 ROS 2 环境的安装与配置。

### 1.2 构建 ROS 2 工作空间

以下命令中的仓库地址请替换为本项目对应的仓库地址：

```bash
cd ~/ros2_ws/src
git clone <项目仓库地址>
cd ..
colcon build --symlink-install
source ~/ros2_ws/install/setup.bash
```

### 1.3 硬件要求

本项目使用以下硬件：

- 维特智能 BWT901CL IMU
- 单目无畸变AI视觉相机

![BWT901CL IMU](images/IMU图片.png)

BWT901CL 是一款基于 [MEMS](https://baike.baidu.com/item/MEMS) 技术的三维运动姿态测量系统，包含三轴陀螺仪、三轴加速度计和三轴电子罗盘等运动传感器，能够以 200 Hz 的频率稳定发送数据。

![camera](images/相机图片.jpg)

单目相机为200万像素单目无畸变AI视觉摄像头机械臂USB免驱1080P相机模块

![cameraz](images/结构正面.png)  ![cameral](images/结构侧面.png)

硬件通过3D打印结构固定，3D结构文件在项目源码structure内可打开做为外参标定的参考，后期通过kaliber进行标定，以下是结构的模型图。
![cameral](images/建模固定结构图片.png)

VINS-Fusion 对传感器数据质量要求较高，使用前请注意：

1. 单目相机节点的发布频率应达到 30 Hz，帧率应为 30 FPS。
2. 单目相机应支持 YUYV 原始图像模式。
3. 使用棋盘格完成相机内参标定。
4. 固定 IMU 与相机后，使用 Kalibr 完成二者的外参标定。
5. VINS-Fusion 的配置文件可参考 `my_mono_imu_config.yaml`。

### 1.4 检查 IMU 与相机的时间同步

启动算法前，请确认：

1. IMU 与相机共享同一个系统时钟。
2. 两个话题的时间戳处于同一个 Unix 时间范围。
3. 两个硬件的数据发布频率保持稳定。

## 2. 使用设备运行项目

建议分别在不同终端中执行以下命令。

### 2.1 启动 IMU 节点

```bash
ros2 launch witmotion_ros wt901_launch.py
```

### 2.2 启动相机节点

```bash
ros2 launch v4l2_camera camera.launch.py
```

### 2.3 使用 RViz2 查看数据

以下路径为作者的本地路径，请根据实际目录修改：

```bash
rviz2 -d "/home/ruanhaolin/ros2_ws/src/VINS-function.rviz"
```

### 2.4 启动 VINS-Fusion 实时求解

以下路径为作者的本地路径，请根据实际目录修改：

```bash
ros2 run vins vins_node /home/ruanhaolin/ros2_ws/src/VINS-Fusion-ROS2-Humble/config/my_mono_imu_config/my_mono_imu_config.yaml
```
带日志
```bash
stdbuf -oL -eL ros2 run vins vins_node /home/ruanhaolin/ros2_ws/src/VINS-Fusion-ROS2-Humble/config/my_mono_imu_config/my_mono_imu_config.yaml 2>&1 | tee ~/vins.log
```

也可以提前录制传感器数据为 rosbag。启动算法后，再播放数据包：
```bash
ros2 bag record \
/cam0/image_raw \
/cam0/camera_info \
/imu \
```
```bash
ros2 bag play <rosbag路径>
```

## 3. 长距离轨迹精度演示

本次演示使用提前录制的数据包 `vins_20260803_143040`。

依次执行以下命令：

```bash
rviz2 -d "/home/ruanhaolin/ros2_ws/src/VINS-function.rviz"
```

```bash
ros2 run vins vins_node /home/ruanhaolin/ros2_ws/src/VINS-Fusion-ROS2-Humble/config/my_mono_imu_config/my_mono_imu_config.yaml
```

```bash
ros2 bag play /home/ruanhaolin/vins_bags/vins_20260803_143040
```

![长距离轨迹](images/走路轨迹1.gif)
![8月3](images/走路轨迹2.gif)
## 4. 致谢

感谢以下开源项目及其贡献者：

- VINS-Fusion：用于多传感器状态估计。
- witmotion_IMU_ros：用于发布维特智能 IMU 数据话题。
- ros2_v4l2_camera：用于发布单目相机图像话题。

## 5. 许可证

本项目基于 [GNU General Public License v3.0](https://www.gnu.org/licenses/gpl-3.0.html)（GPL-3.0）发布。

本项目使用了以下第三方开源软件，各组件的使用须遵循其各自的许可证：

### VINS-Fusion

- Copyright © HKUST Aerial Robotics Group
- 许可证：GNU General Public License v3.0（GPL-3.0）
- 仓库：[HKUST-Aerial-Robotics/VINS-Fusion](https://github.com/HKUST-Aerial-Robotics/VINS-Fusion)

### ros2_v4l2_camera

- Copyright © Tier IV, Inc. and contributors
- 许可证：Apache License 2.0
- 仓库：[tier4/ros2_v4l2_camera](https://github.com/tier4/ros2_v4l2_camera)

我们目前依旧在继续开发基于该项目的拓展，如ROS小车和无人机项目。
如有疑问可通过邮箱咨询：r2604904490@qq.com
