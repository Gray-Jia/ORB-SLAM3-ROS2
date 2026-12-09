# ORB-SLAM3 for ROS 2 Humble

在 Ubuntu 22.04 上构建并运行 ORB-SLAM3 ROS 2 Humble 版。复制整个 `orb_slam3_ros2/` 目录即可获取 ROS 2 节点、算法源码、词典、示例标定和 Pangolin 源码。

## 安装依赖

在 Ubuntu 22.04 上按官方指南配置 ROS 2 软件源并更新系统。 [ROS 2 Humble Ubuntu 安装指南](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)

配置软件源后，安装 ROS 2 Humble 和构建、运行及回放 SQLite 录包所需的依赖。

```bash
sudo apt update
sudo apt install build-essential cmake ninja-build python3-colcon-common-extensions \
  libopencv-dev libeigen3-dev libboost-serialization-dev libssl-dev \
  libgl1-mesa-dev libegl1-mesa-dev libglew-dev libx11-dev \
  ros-humble-ros-base ros-humble-ament-cmake ros-humble-ament-cmake-gtest ros-humble-cv-bridge \
  ros-humble-diagnostic-msgs ros-humble-launch-ros \
  ros-humble-rosbag2 ros-humble-rosbag2-storage-default-plugins
```

## 构建

在包含 `orb_slam3_ros2/` 的目录打开 Bash 终端，并执行以下命令。后续终端也以此目录为工作区根目录。

```bash
source /opt/ros/humble/setup.bash
export PYTHONNOUSERSITE=1
CMAKE_BUILD_PARALLEL_LEVEL=4 colcon build \
  --base-paths orb_slam3_ros2 --packages-select orb_slam3_ros2 --cmake-args -G Ninja
source install/setup.bash
ros2 pkg executables orb_slam3_ros2
```

看到 `orb_slam3_ros2 slam_node` 后即可启动节点。构建会解压包内的 ORB 词典，并安装示例标定。

## 运行回归测试

在工作区根目录完成构建后，执行以下命令。测试会在进程内发布合成图像和 IMU 消息，检查五种运行模式、时间戳同步、轨迹格式、鱼眼标定和无效输入。

```bash
colcon test --packages-select orb_slam3_ros2 --event-handlers console_direct+
colcon test-result --verbose
```

## 首次运行 EuRoC 双目示例

### 准备录包

已有 EuRoC 的 SQLite 格式 ROS 2 录包时，把下文的 `~/datasets/MH_01_easy_ros2` 替换为录包目录。如果使用官方原始数据，从下载页获取 `MH_01_easy.bag`，保存到 `~/datasets/`，再执行下面的转换命令。 [EuRoC MAV 官方下载页](https://projects.asl.ethz.ch/datasets/euroc-mav/)

```bash
sudo apt install python3-venv
python3 -m venv "$HOME/.venvs/orb-rosbags"
"$HOME/.venvs/orb-rosbags/bin/python" -m pip install 'rosbags==0.10.11'
"$HOME/.venvs/orb-rosbags/bin/rosbags-convert" \
  --src "$HOME/datasets/MH_01_easy.bag" \
  --dst "$HOME/datasets/MH_01_easy_ros2" \
  --dst-storage sqlite3 --dst-typestore ros2_humble \
  --include-topic /cam0/image_raw /cam1/image_raw /imu0
```

输出目录由转换工具创建。 [Rosbags 转换文档](https://ternaris.gitlab.io/rosbags/topics/convert.html)

### 启动与回放

在第一个终端进入工作区根目录，启动双目节点。请等待终端显示 `ORB-SLAM3 ready in stereo mode`。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
run_dir="$(pwd)/runs/stereo-$(date +%Y%m%d-%H%M%S)"
ros2 launch orb_slam3_ros2 slam.launch.py mode:=stereo \
  image_topic:=/cam0/image_raw second_image_topic:=/cam1/image_raw \
  output_dir:="$run_dir"
```

在第二个终端查看录包，确认包含 `/cam0/image_raw` 和 `/cam1/image_raw`，再以半速回放两路图像。

```bash
source /opt/ros/humble/setup.bash
bag="$HOME/datasets/MH_01_easy_ros2"
ros2 bag info "$bag"
ros2 bag play "$bag" --rate 0.5 --topics /cam0/image_raw /cam1/image_raw
```

如果录包话题名称不同，用 `ros2 bag info` 显示的名称替换启动参数和回放命令里的话题名称。

### 检查结果

回放期间，在第三个终端查看跟踪诊断和第一条位姿。跟踪初始化后会开始发布位姿。

```bash
source /opt/ros/humble/setup.bash
ros2 topic echo --once /orb_slam3/tracking
ros2 topic echo --once /orb_slam3/pose
```

回放结束后，在第一个终端按 Ctrl+C 并等待节点退出，再检查轨迹。已成功发布位姿时，`trajectory_online.tum` 应包含数据行。

```bash
wc -l "$run_dir"/*.tum
head -n 3 "$run_dir/trajectory_online.tum"
```

## 选择传感器模式

| `mode` | 默认输入话题 | 示例标定 |
| --- | --- | --- |
| `mono` | `/camera/image_raw` | EuRoC 左相机 |
| `stereo` | `/camera/left/image_raw`、`/camera/right/image_raw` | EuRoC 双目 |
| `rgbd` | `/camera/rgb/image_raw`、`/camera/depth_registered/image_raw` | TUM RGB-D fr1 |
| `mono_inertial` | `/camera/image_raw`、`/imu` | EuRoC 左相机与 IMU |
| `stereo_inertial` | `/camera/left/image_raw`、`/camera/right/image_raw`、`/imu` | EuRoC 双目与 IMU |

- 示例标定绑定数据集与成像模式。换相机或改分辨率时通过 `settings:=/path/to/camera.yaml` 指定对应的 ORB-SLAM3 YAML。EuRoC 双目示例接收原始图像并由核心校正。已校正图像应使用匹配的 `Rectified` 标定。旧式 ROS 1 双目标定可通过节点参数 `legacy_rectify` 读取 `LEFT.*` 和 `RIGHT.*`。
- RGB-D 深度图必须配准到 RGB 图像。支持 `16UC1` 和 `32FC1`，深度的单位由标定里的 `RGBD.DepthMapFactor` 或旧格式的 `DepthMapFactor` 指定。默认的 TUM fr1 文件适用于原始 16 位 TUM PNG 深度值。米制浮点深度用因子 `1.0`，常见的毫米整型深度用 `1000.0`。
- 节点按消息头时间戳配对。默认允许双目或 RGB-D 图像相差 5 ms，惯性模式等待 IMU 覆盖图像时刻。角速度单位为 rad/s，比力单位为 m/s²。节点参数 `camera_to_imu_offset_sec` 按 `t_imu = t_cam + offset` 定义，输出仍沿用原始图像时间。节点丢弃各输入流中时间戳重复或倒退的消息。录包回跳或循环时应重启节点。
- Pangolin 查看器默认关闭。有可用桌面 OpenGL 上下文时可传入 `use_viewer:=true`。用查看器菜单中的 `Close Viewer` 关闭窗口，结束 ROS 2 节点及保存轨迹时在启动终端按 Ctrl+C。

要启动双目惯性模式，在工作区根目录加载环境并复制示例参数文件。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
share="$(ros2 pkg prefix --share orb_slam3_ros2)"
cp -n "$share/config/stereo_inertial.yaml" ./stereo_inertial.yaml
```

按需要编辑 `stereo_inertial.yaml` 中的输入话题、同步窗口、队列、时间偏移和 `world_frame`，然后在同一终端启动节点。

```bash
ros2 run orb_slam3_ros2 slam_node --ros-args \
  --params-file ./stereo_inertial.yaml \
  -p vocabulary:="$share/vocabulary/ORBvoc.txt" \
  -p settings:="$share/settings/Stereo-Inertial/EuRoC.yaml"
```

回放双目惯性数据时，把参数文件中配置的 IMU 话题也加到 `ros2 bag play` 的 `--topics` 列表中。随包示例使用 `/imu0`。

## 位姿、诊断与轨迹

`~/pose` 为 `geometry_msgs/PoseStamped`，发布左相机或单相机光学系相对于 ORB-SLAM3 地图系的位姿 `T_world_camera`。仅在跟踪状态为 OK 且位姿有限时发布。单目视觉尺度任意，惯性模式的早期位姿可能先于 IMU 初始化，地图更新和重定位可改变位姿参考。使用 EuRoC 惯性真值进行评价时，先用标定外参将真值和估计转换到同一传感器坐标系。

`~/tracking` 为 `diagnostic_msgs/DiagnosticArray`，记录状态、ORB-SLAM3 返回的去畸变特征数量、跟踪内点、`Track*` 耗时和累计丢弃数。

启用 `output_dir` 时指定一个新目录。先结束录包回放，再用 Ctrl+C 关闭节点并等待程序退出。

| TUM 文件 | 内容 |
| --- | --- |
| `trajectory_online.tum` | 在线发布的相机位姿 |
| `trajectory_optimized.tum` | 退出时根据优化后的关键帧重建的逐帧相机轨迹，取关键帧最多的地图 |
| `trajectory_keyframes.tum` | 同一地图的关键帧相机轨迹 |

格式为 `timestamp tx ty tz qx qy qz qw`，时间戳单位为秒。纯单目可按 Sim(3) 评估，具备公制尺度的结果应采用 SE(3) 对齐。空文件表示本次运行没有对应的有效轨迹。

对照回环时，把同一份标定复制为两份，在顶层分别设置 `loopClosing: 0` 和 `loopClosing: 1`，并将两次运行的结果保存到各自的目录。

上游 ROS 1 的 MonoAR 是独立演示，本包迁移的是五种传感器跟踪入口。

## 源码与许可

- `src/slam_node.cpp` 负责 ROS 2 消息同步、调用跟踪器、发布位姿和导出轨迹。
- `orb_slam3/` 包含 ORB-SLAM3 核心及 DBoW2、g2o、Sophus。Humble 适配涵盖标定读取、线程退出、诊断和轨迹导出。 [UZ-SLAMLab/ORB_SLAM3 上游提交](https://github.com/UZ-SLAMLab/ORB_SLAM3/commit/4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4)
- `third_party/pangolin/` 包含随包编译的 Pangolin 0.6。 [Pangolin 上游提交](https://github.com/stevenlovegrove/Pangolin/commit/dd801d244db3a8e27b7fe8020cd751404aa818fd)

DBoW2 附带 ORB-SLAM3 上游 README 所引用的许可证文本。 [ORB-SLAM2 的 DBoW2 许可证](https://github.com/raulmur/ORB_SLAM2/blob/f2e6f51cdc8d067655d90a78c06261378e07e8f3/Thirdparty/DBoW2/LICENSE.txt)
