# 青岚 ROS 2 使用手册

[双版本使用手册](ROS_USAGE.html) · [ROS 1](ROS1.md) · [算法接入](ROS_DEVELOPMENT.md) · [工程首页](../README.md)

本册以 **Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic** 为主，也覆盖 **Isaac Sim 5.1**。已有 Ubuntu 20.04、Noetic 和 Gazebo 11 的机器可以继续用 [ROS 1 原生入口](ROS1.md)。两个版本分别运行，使用本册无需启动 roscore 或跨版本桥。

| 现在想做什么 | 从哪里开始 | 做到哪一步算成功 |
|---|---|---|
| 看地图、外观、安装位置 | 第 1 节，浏览器或仿真器 | 可以选模型、看碰撞和视场 |
| 首次接通 Gazebo 与 ROS 2 | 第 2～3 节 | 能读时间和位姿，空场试车后停稳 |
| 选择模型和出生位置 | 第 4 节 | 分区与全图的同一出生点能对上 |
| 看图像、点云、里程计和 TF | 第 5 节 | RViz2 中能看到带时间戳的观测 |
| 接规划器、机器人策略或飞控 | 第 6～8 节 | 发出命令后读到实际运动或关节反馈 |
| 换用 Isaac Sim | 第 9 节 | 系统终端能收到 Isaac Sim 发布的相同话题 |
| 复现实验和排查 | 第 10～11 节 | 能在隔离环境重放记录、定位断流环节 |

下文每个终端都从含 `run.py` 的工程根目录开始。使用 Bash，按终端和机型分开执行。**一个 ROS 域内先只运行一个场景**，不同会话可能同时发布 `/clock`、`/tf` 和同名传感器。退出时先停止控制程序，确认车已停止，再按 Ctrl+C 关闭启动器。

## 1. 只查看时怎么打开

### 浏览器离线查看

- [模型图册](previews/Fleet_3D.html)可以比较八款模型，切换碰撞体、感知范围和关节，检查云台朝向或试摆足式姿态。
- [全图漫游](previews/Qinglan_3D.html)查看道路与分区。[越野与山洞](previews/Terrain_3D.html)查看地形和洞内结构。[差速车传感器](previews/Rover_3D.html)检查安装位置。
- [交互式仿真指南](../青岚仿真指南.html)可选机型、地图和起点，按对应平台复制命令。预览不参与物理计算，也不发布话题。

### 在仿真器看实际几何

装好第 2 节环境后，在 Gazebo 终端用第一行查看清单，再从其余四行中选一行打开场景。

```bash
python3 run.py --list
python3 run.py map --world cave
python3 run.py map --world qinglan
python3 run.py fleet
python3 run.py plane --world airport --gazebo-only
```

`map` 只开地图，`fleet` 在全图中心按真实比例静态陈列八款模型。两者不接 ROS。`--gazebo-only` 可在没有 PX4 时检查单机外形和 Gazebo 原始话题，物理仍会运行，跳过 ROS 节点与 PX4，不能再加 `--ros` 或 `--pad-reader`。

Isaac Sim 可用 File → Open 打开 [全图 USD](../isaac/stages/qinglan.usda) 或 [轿车示例](../isaac/stages/demo_sedan_starter.usda)，保留相邻的 `assets` 及 `stages` 目录。要在系统终端订阅数据，使用第 9 节带 `--ros` 的启动命令。

## 2. 安装与环境检查

### Gazebo 与系统 ROS 终端

先按 [Jazzy Ubuntu 安装说明](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)配置 Ubuntu 24.04 的 ROS 2 软件源。若已安装桌面版，可保留现有环境，只补缺失组件。`ros-jazzy-ros-gz` 对应 [Harmonic 配套版本](https://gazebosim.org/docs/harmonic/ros_installation/)。

```bash
sudo apt update
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-tf2-ros-py \
  ros-jazzy-rosbag2 python3-numpy python3-opencv
```

**每个系统 ROS 2 终端**先加载环境。以下选用示例域 42，已有自己的域时保持启动器、RViz2、算法端一致。不要在已加载 Noetic 的终端叠加 Jazzy。Isaac Sim 自带 Python 的终端使用第 9 节单独的环境。

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42
```

第一次运行前逐项检查。

```bash
echo "$ROS_DISTRO"
python3 --version
python3 -c "import rclpy, tf2_ros, numpy, tomllib"
ros2 pkg prefix ros_gz_bridge
gz sim --versions
python3 run.py --list
```

预期发行版为 `jazzy`，系统 Python 为 3.12，导入无报错，能找到桥接包，Gazebo Sim 主版本为 8，清单中有八款模型和 17 张静态地图。图像和 GPU 雷达需要可用的图形驱动。`--headless` 关闭 Gazebo 窗口，离屏渲染仍需要 EGL。OpenCV 用于云台显示与标记识别，标记还要检查 `python3 -c "import cv2; print(hasattr(cv2, 'aruco'))"` 输出为 True。

### 直接运行和安装差速车包如何选

**日常使用全部模型，直接运行根目录的 [run.py](../run.py)。** 它为本次会话装配 SDF、桥接和节点，不要求先执行 colcon。第 3 节起都用这一入口。

需要 `ros2 launch` 管理独立差速车时，可选下面的安装步骤。根目录的 [setup.py](../setup.py)安装 `qinglan_rover`、共享地图和坐标模块。其他七款模型及 Isaac Sim 继续从工程根目录启动。下面从源码根目录开始，使用独立构建目录，不把 ROS 1 的 catkin 子包一起编译。

```bash
sudo apt install python3-colcon-common-extensions
export QL_ROOT="$PWD"
mkdir -p "$HOME/qinglan_jazzy_ws"
cd "$HOME/qinglan_jazzy_ws"
colcon build --paths "$QL_ROOT" --packages-select qinglan_rover
source install/setup.bash
cd "$QL_ROOT"
ros2 launch qinglan_rover sim.launch.py world:=bench
```

另一个系统 ROS 2 终端执行 `source "$HOME/qinglan_jazzy_ws/install/setup.bash"`，再运行 `ros2 run qinglan_rover watch_rover --watch`。修改已安装内容时需重新构建、重新加载工作区。独立包示例及参数见[差速车说明](ROVER.md)。

## 3. 第一次运行，先观察再试车

### 终端 A 打开空场

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42
python3 run.py rover --world starter
```

保持终端运行。窗口中应出现差速车，场景处于播放状态。`starter` 适合验证运动，周围可能没有可见目标。需要有已知距离的挡板时换用 `bench` 并保持静止。

### 终端 B 只读检查

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42
ros2 topic list -t
ros2 topic info -v /rover/cmd_vel
ros2 topic echo /clock --once --qos-reliability best_effort
ros2 topic echo /rover/map_pose --once
ros2 topic echo /rover/odom --once --qos-reliability best_effort
python3 tools/planner_demo.py rover --observe-only
```

确认速度话题已有订阅者、时间戳向前推进、`map_pose.header.frame_id` 为 `map`。最后一条收到时间同步的时钟和位姿后退出，不下发速度。若一直等待，先看第 11 节。

### 终端 B 验证短距离闭环

先确认场景是独立仿真的空场，前方有足够距离，键盘和其他速度源已退出。以下示例没有避障能力。

```bash
python3 tools/planner_demo.py rover --distance 2 --speed 0.35
ros2 topic echo /rover/map_pose --once
ros2 topic echo /rover/odom --once --qos-reliability best_effort
```

[示例程序](../tools/planner_demo.py)沿起步朝向行驶约 2 m 后发零速。默认朝东时应看到 `map_pose` 的 X 增加约 2 m，停车后 `odom.twist.twist.linear.x` 接近 0。用 `--source odom` 可切换到原始里程计反馈。脚本以车的初始朝向为参考，起步朝北时增加的是全图 Y。

## 4. 切换机型、地图与起点

### 八款模型如何启动

下表是 **Gazebo Harmonic** 命令，位置为各自默认场景坐标，单位 m，默认朝东。每次选择一行。六款地面模型默认启用 ROS 2。飞机需按第 8 节准备 PX4，再加 `--ros` 开启载荷和地图位姿。

| 机型 | 默认地图与初始 XYZ | 启动 | 首先检查 |
|---|---|---|---|
| 双轮差速车 | bench，0 / 0 / 0.015 | `python3 run.py rover` | `/rover/lidar/top/scan` |
| 四轮巡检车 | lab，20 / 78 / 0.015 | `python3 run.py car` | `/car/lidar/front/scan` |
| 轿车 | starter，0 / 0 / 0.015 | `python3 run.py sedan` | `/sedan/lidar/top/points` |
| 越野车 | starter，0 / 0 / 0.015 | `python3 run.py offroad` | `/offroad/radar/front/detections` |
| 人形机器人 | starter，0 / 0 / 0.895 | `python3 run.py humanoid` | `/humanoid/joint_states` |
| 机器狗 | starter，0 / 0 / 0.475 | `python3 run.py quadruped` | `/quadruped/joint_states` |
| 四旋翼 | aerial，24 / 72 / 0.312 | `python3 run.py quad --ros` | `/quad/landing/image` |
| 固定翼 | airport，−480 / 0 / 0.197 | `python3 run.py plane --ros` | `/plane/gimbal/image` |

### 用同一坐标复现实验

以下前三行把巡检车放到同一洞口，任选一条。第四行读取 [spawn.toml](../config/spawn.toml) 中的 `[car]` 配置，默认也在该洞口。后两行示范不同机型的地面试验段。

```bash
python3 run.py car --world cave --spawn 0 18 0.015 90
python3 run.py car --world cave --spawn-map 1500 18 0.015 90
python3 run.py car --world qinglan --site cave_spine
python3 run.py car --spawn-file config/spawn.toml
python3 run.py offroad --world course --site gravel_2
python3 run.py quadruped --world course --site steps_05
```

- `--spawn` 取所加载场景的局部坐标。`--spawn-map` 取全图 ENU，未给 `--world` 时加载全图。顺序均为 X、Y、Z、偏航角，前三项为米，末项为度，0° 朝东、90° 朝北。Z 填模型原点的绝对高度，换到坡面要另计地面高程。人形原点在骨盆，机器狗原点在躯干。
- `--spawn-file` 从文件读取世界和位姿，不能再传 `--world`。`--site` 选择[试验段](../terrain/sites.json)首点和朝向，不执行路线。四种定位方式互斥。`bench` 与 `starter` 没有全图配准，使用局部起点。
- 洞口例子中 `/car/map_pose` 的 XY 应在 (1500, 18) 附近。`cave` 分区中心为 (1500, 0)，局部 XY 为 (0, 18)。读取全图位姿后不要再次叠加中心。见 [12 分区起点表](MAP.md) 和 [TF 换算](COORDINATES.md)。
- 地面模型默认广播 `map → odom → base_link`。差速车里程计以起步为参考，其他地面模型保留场景坐标。要让 SLAM 或定位器接管 `map → odom`，启动时追加 `--no-map-tf`，仿真真值 `map_pose` 仍可用于评估。`map` 坐标系不会自动产生 `/map` 占据栅格。

## 5. 订阅传感器，配置 RViz2 和 QoS

### 选择正确的数据

表中 `K` 换成机型英文名，`D` 换成方向。命令使用实际话题名。数据类型均为 ROS 2 标准消息。

| 话题 | 类型 | 适用对象与用途 |
|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | 仿真时间，自己的节点设 `use_sim_time:=true` |
| `/K/map_pose` | `geometry_msgs/msg/PoseStamped` | 八款模型的仿真真值，独立场地使用本地参考 |
| `/K/odom` | `nav_msgs/msg/Odometry` | 六款地面模型的里程计和机体速度 |
| `/K/imu` | `sensor_msgs/msg/Imu` | 轿车、越野车、人形和机器狗的基座 IMU |
| `/rover/lidar/top/scan` | `sensor_msgs/msg/LaserScan` | 差速车顶置单线雷达，同前缀还有 `points` |
| `/car/lidar/D/scan` | `sensor_msgs/msg/LaserScan` | 巡检车 `front` 和 `rear` 为原始扫描，默认 `top` 是合并结果 |
| `/K/lidar/top/points` | `sensor_msgs/msg/PointCloud2` | 六款地面模型。轿车、越野车默认 32 线，两款足式模型默认 16 线，多线设备只输出点云 |
| `/K/radar/D/detections` | `sensor_msgs/msg/PointCloud2` | 四款车均有前后检测，轿车和越野车另有 `left`、`right`。无目标时允许空帧 |
| `/K/camera/front/image`、`depth_image` | `sensor_msgs/msg/Image` | 地面模型前视 RGB 与深度图。轿车和越野车另有 `rear` |
| `/K/camera/front/camera_info`、`points` | `sensor_msgs/msg/CameraInfo`、`sensor_msgs/msg/PointCloud2` | 相机内参和光学坐标系点云，点云按需生成 |

以轿车为例，在终端 A 运行 `python3 run.py sedan`。终端 B 逐项检查，`hz` 需按 Ctrl+C 结束。

```bash
ros2 topic info -v /sedan/lidar/top/points
ros2 topic echo /sedan/lidar/top/points --once --no-arr --qos-reliability best_effort
ros2 topic echo /sedan/camera/front/camera_info --once --qos-reliability best_effort
ros2 topic hz /sedan/imu
ros2 run tf2_ros tf2_echo map base_link
```

`--no-arr` 省略大数组，先查 `header.frame_id`、时间戳、宽高和步长。接点云时按 `fields` 和 `point_step` 解析，接图像时读 `encoding` 和 `step`。`ros2 topic hz` 显示当前订阅者的接收频率，受仿真实时率和机器负载影响。

### 在 RViz2 中查看

默认差速车直接加载 [RViz2 布局](../ros2/example/sensors.rviz)。

```bash
rviz2 -d ros2/example/sensors.rviz --ros-args -p use_sim_time:=true
```

初始固定坐标为 `base_link`，可手动勾选 RGB、深度图和深度点云。其他机型运行 `rviz2 --ros-args -p use_sim_time:=true`，按以下步骤添加。

1. 在 Global Options 里设 Fixed Frame。看相对障碍选 `base_link`，看地面模型的全图运动选 `map`。先添加 TF，确认能连到目标传感器。
2. 用 Add → By topic 添加 LaserScan、PointCloud2 和 Image。激光和图像的 Reliability 选 Best Effort，Durability 选 Volatile。点云使用 XYZ，先选固定颜色。分别添加 Pose 和 Odometry 查看 `map_pose` 与里程计。
3. 若报缺少变换，先将 Fixed Frame 设为消息自己的 `header.frame_id`。此时有点云说明数据已到，需检查 TF 链或时间戳。Harmonic 飞机只自动对齐至 `map → world → ql_quad/base_link` 或 `ql_plane/base_link`。将机载点云叠到地图前，需核实并补齐载荷坐标变换。查看原始图像可直接用 Image。

### 订阅策略和改配置

- 传感器、时钟和关节反馈建议订阅端使用 `SensorDataQoS` 或 `qos_profile_sensor_data`。若发布端为 Best Effort，要求 Reliable 的订阅不会匹配。控制指令用 Reliable、Volatile、深度 1。静态外参优先交给 tf2，直接订阅 `/tf_static` 要用 Transient Local 获取先前发布的变换。
- 在 [config](../config/) 中复制相应车型的 TOML，再增删 `[[sensors]]`。每个设备的 `name` 和 `topic` 要唯一，`xyz` 相对基座，单位 m，`rpy_deg` 用度，轴向为前、左、上。保存后给启动器和检查工具传同一份配置。默认 IMU 单独装配，飞机载荷见[载具说明](VEHICLES.md)。
- 下例先离线列出差速车多设备配置，再依次在 A、B 终端验证。`ros_interfaces.py` 生成接口清单，控制方向按跨版本桥标示，单独执行不会启动桥或节点。

```bash
python3 tools/ros_interfaces.py rover --config config/multi.toml --sensors --control
python3 run.py rover --world bench --config config/multi.toml
```

```bash
ros2 topic hz /rover/lidar/left/scan
# 按 Ctrl+C 停止频率检查后执行
python3 scripts/monitor.py --config config/multi.toml --watch
```

## 6. 四款车如何接收速度

终端 A 选择第 4 节中的车，追加 `--world starter` 在空场测试。终端 B 按机型选择一行。

```bash
python3 tools/keyboard.py rover --speed 0.3 --radius 1
python3 tools/keyboard.py car --speed 0.5 --radius 3
python3 tools/keyboard.py sedan --speed 1 --radius 8
python3 tools/keyboard.py offroad --speed 0.6 --radius 8
```

W / S 前进与倒车，Q / E 边前进边向左或向右转，A / D 打方向倒车，空格停车，X 退出。J / L 原地转向仅适用于差速车。终端需支持按键自动重复。退出键盘后再换成其他速度发布者。

### 用话题直接试车

以下假设终端 A 已运行 `python3 run.py sedan --world starter`。在终端 B 发一个半径约 8 m 的低速左转，短时观察即可。

```bash
ros2 topic pub -r 20 /sedan/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 1.0}, angular: {z: 0.125}}'
```

按 Ctrl+C 结束连续发布，再明确发零速并读回车速。

```bash
ros2 topic pub --once /sedan/cmd_vel geometry_msgs/msg/Twist '{}'
ros2 topic echo /sedan/odom --once --qos-reliability best_effort
```

- 跟踪器向 `/K/cmd_vel` 连续发布 `geometry_msgs/msg/Twist`，`linear.x` 为 m/s，`angular.z` 为偏航角速度 rad/s。阿克曼车取 `angular.z = linear.x × 曲率`，前轮转角由控制器计算。巡检车、轿车和越野车的最小转弯半径分别约为 1.38、5.16、4.96 m。
- 四款车默认指令超时 0.50 s，三款阿克曼车还检查里程计是否超过 0.40 s 未更新。超时清零目标，停车距离受速度和物理接触影响。发布程序退出前应主动发零速。
- 接入自己的算法时，先只读时钟、状态和传感器，确认坐标、单位和新鲜度，再让唯一的跟踪器发速度。`nav_msgs/msg/Path` 还需要跟踪器才能执行。底盘内部的 `/rover/drive` 与 `/K/actuator/*` 交由工程管理。参考[算法接入](ROS_DEVELOPMENT.md)与[闭环示例](../tools/planner_demo.py)。

## 7. 人形机器人与机器狗如何控制关节

### 先离线看关节和限位

```bash
python3 tools/posture.py humanoid --list
python3 tools/posture.py quadruped --list
python3 tools/posture.py humanoid wave --dry-run
```

### 人形机器人

终端 A 运行 `python3 run.py humanoid --world starter`。终端 B 先确认关节反馈，再发目标、复查实际角度。

```bash
ros2 topic echo /humanoid/joint_states --once --qos-reliability best_effort
python3 tools/posture.py humanoid wave --duration 2
python3 tools/posture.py humanoid --joint neck_yaw=0.2
ros2 topic echo /humanoid/joint_states --once --qos-reliability best_effort
python3 tools/posture.py humanoid stand
```

### 机器狗

停止上一场景，终端 A 改用 `python3 run.py quadruped --world starter`。终端 B 执行下面的命令。

```bash
python3 tools/posture.py quadruped crouch --duration 3
ros2 topic echo /quadruped/joint_states --once --qos-reliability best_effort
ros2 topic echo /quadruped/map_pose --once
python3 tools/posture.py quadruped stand
```

策略向 `/K/joint_targets` 发布目标，从 `/K/joint_states` 读取实测值，类型均为 `sensor_msgs/msg/JointState`。按名称匹配 `name` 和 `position`，单位 rad，不依赖数组顺序。可以只发部分关节，其余保持上次目标。名称重复、未知、数组不配对、超限或非有限值都会使整条目标被拒绝。

[姿态脚本](../tools/posture.py)从实测角度起步，使用仿真时间平滑过渡。`wave` 是举手姿态，`stand` 是回零目标。脚本结束仅表示目标已发出，需同时检查实际关节角、IMU 和基座高度。两款模型不接收 `cmd_vel`，自主行走及平衡需另接步态或策略控制器。详见[具身机器人说明](EMBODIED.md)。

## 8. PX4、机载感知和车机联合

### 启动飞行器并读取状态

按 [PX4 v1.16 开发环境](https://docs.px4.io/v1.16/en/dev_setup/dev_env_linux_ubuntu.html)准备带子模块的源码和 Gazebo 支持。以下以 `$HOME/PX4-Autopilot` 为例，工程内没有 PX4 可执行文件。第一次编译后任选一个机型，切换前退出前一实例。

```bash
export PX4_HOME="$HOME/PX4-Autopilot"
make -C "$PX4_HOME" px4_sitl
test -x "$PX4_HOME/build/px4_sitl_default/bin/px4"
```

```bash
python3 run.py quad --world aerial --px4 "$HOME/PX4-Autopilot" --ros
```

```bash
python3 run.py plane --world airport --px4 "$HOME/PX4-Autopilot" --ros
```

[启动器](../run.py)先打开 Gazebo，等待 IMU、卫星定位和气压计话题出现，再让 PX4 绑定已有机体。四旋翼对应 4001，固定翼对应 4003。看到 `pxh>` 后在 PX4 控制台执行 `commander status` 和 `listener vehicle_local_position`，也可用 QGroundControl 查看仿真机型和估计器状态。不要并行启动另一套默认 Gazebo 飞行示例。

**飞行控制由 PX4 执行。** `--ros` 开启本工程的 ROS 2 感知、位姿及相应云台桥接，不自动启动飞行任务或配置 `/fmu/*`。要向 PX4 发送规划目标，需要另外部署匹配的 PX4 接口，核对消息版本、时间、原点与 ENU / NED 转换。飞机没有默认的 `cmd_vel` 和 `odom` 接口。详见 [PX4 Gazebo 机型](https://docs.px4.io/v1.16/en/sim_gazebo_gz/)和[飞控对接](PLANNING.md)。

### 四旋翼和固定翼分别看什么

四旋翼启动后，另一个系统 ROS 终端执行下方命令。检查上、下两组 `PointCloud2`、下视 `Image` 和 `CameraInfo`。点云不会自动接到飞控避障。

```bash
ros2 topic echo /quad/map_pose --once
ros2 topic echo /quad/lidar/down/points --once --no-arr --qos-reliability best_effort
python3 tools/verify_native.py --payload quad
```

固定翼启动后，在 RViz2 中订阅 `/plane/gimbal/image`。可以运行 `python3 tools/gimbal_view.py` 使用滑杆，也可以退出滑杆窗口后用以下话题把机鼻云台置于水平前视，再下俯约 30° 并读取反馈。

```bash
ros2 topic pub --once /plane/gimbal/yaw_cmd std_msgs/msg/Float64 '{data: 0.0}'
ros2 topic pub --once /plane/gimbal/pitch_cmd std_msgs/msg/Float64 '{data: 0.0}'
ros2 topic pub --once /plane/gimbal/pitch_cmd std_msgs/msg/Float64 '{data: 0.523599}'
ros2 topic echo /plane/gimbal/joint_states --once --qos-reliability best_effort
python3 tools/verify_native.py --payload plane
```

ROS 话题使用弧度，偏航向左为正，俯仰向下为正，机械范围分别为 ±120° 和 0～90°。只做无飞控的地面检查时，可用 `python3 run.py plane --gazebo-only`，另一个同 Gazebo 分区终端使用 `python3 tools/gimbal.py --yaw 0 --pitch 30`，这个脚本经 Gazebo Transport 直接发角度，单位为度。

### 车顶双尺度标记

先做静态验码。使用 `dock --start check` 将车和相机固定，`--pad-reader` 会同时启动 ROS 桥接与识别，无需 PX4。

```bash
python3 run.py dock --start check --pad-distance 1 --pad-reader
```

另一个系统终端检查识别结果。

```bash
python3 tools/verify_native.py --payload check
ros2 topic echo /quad/landing/marker_id --once
ros2 topic echo /quad/landing/pose_valid --once
ros2 topic echo /quad/landing/pose --once
```

默认外码为 ID 31，内码 ID 0 同样有效。重启并将 `--pad-distance` 换成 `0.2` 可测试近距离内码。`-1` 表示未检测到。仅在 `pose_valid` 为真且测量新鲜时使用相机光学系位姿，否则可能收不到新的 `pose`。观测节点不接管降落。

需要动态联合仿真时，退出静态场景，运行 `python3 run.py dock --start beside --px4 "$HOME/PX4-Autopilot" --pad-reader`。四旋翼从车旁开始，改成 `--start pad` 可从车顶开始。车辆接受 `/car/cmd_vel`，飞机由 PX4 管理，两个模型各发自己的 `map_pose`。更多验收方法见[降落标记说明](LANDING.md)。

## 9. Isaac Sim 5.1 如何复用同一套算法

### 单独准备 Isaac 终端

以下按 Linux 解压版和 [Isaac Sim 5.1 内置 Jazzy 环境](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_ros.html)编写。新开一个没有加载系统 ROS、Conda 或工作区环境的终端，确认没有从启动脚本自动加载这些环境。按实际安装位置修改 `ISAAC`。每个新终端只设置一次库路径。

```bash
export ISAAC="$HOME/isaacsim"
test -x "$ISAAC/python.sh"
export ROS_DOMAIN_ID=42
export ROS_DISTRO=jazzy
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+$LD_LIBRARY_PATH:}$ISAAC/exts/isaacsim.ros2.bridge/jazzy/lib"
```

### 地面模型、静态展示和验码

在 Isaac 终端按需选一行。使用自带 Python 3.11，勿在此终端执行系统的 `source /opt/ros/jazzy/setup.bash`。另开系统 ROS 终端，按第 2 节加载 Jazzy，同样设置域 42。下列启动命令以外的 `ros2`、键盘、姿态和验码脚本均放在系统终端执行。

```bash
"$ISAAC/python.sh" run_isaac.py fleet
"$ISAAC/python.sh" run_isaac.py rover --world starter --ros
"$ISAAC/python.sh" run_isaac.py car --world cave --site cave_spine --ros
"$ISAAC/python.sh" run_isaac.py sedan --spawn-file config/spawn.toml --ros
"$ISAAC/python.sh" run_isaac.py offroad --world course --site grade_08 --ros
"$ISAAC/python.sh" run_isaac.py humanoid --world starter --ros
"$ISAAC/python.sh" run_isaac.py quadruped --world starter --ros
"$ISAAC/python.sh" run_isaac.py dock --start check --pad-distance 1 --ros
```

- 要接 ROS 2，动态模型都加 `--ros`。第 3 节的空场闭环、第 5～7 节中的 ROS 2 观测和控制命令继续有效。先检查 `ros2 topic info -v /clock` 只有一个发布者。`fleet` 和 `map` 仅展示，不能加 `--ros`。
- 只调车控或关节可加 `--no-sensors`，保留状态和控制，跳过感知及相关传感器外参。激光默认来自 PhysX 射线，相机由 Replicator 渲染，基座 IMU 由相邻物理位姿估算。不同平台的误差与频率可能不同。
- `dock --start check` 只启用下视相机载荷。在另一个系统终端运行 `python3 tools/read_pad.py`，再按第 8 节订阅结果。普通 `dock --ros` 支持车控与被动停放接触，未接入飞机起飞控制。
- 可选自动试车会让仿真车辆移动。先退出其他 Isaac 场景，在 Isaac 终端执行 `"$ISAAC/python.sh" run_isaac.py car --drive-test --headless`。脚本使用默认空场起点，短程直行后检查位移，不接收 ROS 指令。不要与 `--ros`、`--spawn` 或 `--site` 组合。

### 飞机使用 Gazebo 与 PX4 求解，Isaac 负责镜像和感知

保持两端机型、地图和起点一致。以下是同一主机的三个终端，A 和 B 采用第 2 节环境并保持相同 `GZ_PARTITION`，C 采用第 9 节 Isaac 环境。

```bash
# A，启用 PX4，省略 --ros，避免重复发布感知和时钟
python3 run.py quad --world aerial --px4 "$HOME/PX4-Autopilot"
```

```bash
# B，先检查 Harmonic 的 Python 绑定，再发送机体和刚体位姿
python3 -c "from gz.transport13 import Node; from gz.msgs10.pose_v_pb2 import Pose_V"
python3 isaac/flight_link.py quad
```

```bash
# C，接收位姿并发布 ROS 2 数据
"$ISAAC/python.sh" run_isaac.py quad --world aerial --ros
```

再开系统终端检查 `ros2 topic hz /quad/landing/image`。姿态镜像默认走本机 UDP 19460。若选择自定义端口，B 和 C 的 `--port` 必须一致。姿态流停止时，镜像时钟和感知会停止更新。

固定翼将 A、C 的机型和地图换成 `plane --world airport`，B 改成 `python3 isaac/flight_link.py plane`。云台由 Gazebo 端执行，Isaac 端只输出镜像画面。要用 ROS 滑杆，另开系统 ROS 终端运行 `ros2 run ros_gz_bridge parameter_bridge --ros-args -p "config_file:=$PWD/config/mirror_gimbal.yaml"`，再开一个运行 `python3 tools/gimbal_view.py`。该配置只桥接两轴指令和关节反馈。详见[双平台说明](DUAL_SIM.md)。

## 10. 用 rosbag2 录制和回放

先按第 3 节启动空场差速车，确认 `/clock` 在更新。另开系统终端，先录制小规模的观测数据。默认不录控制指令，也不录体积较大的图像和点云。

```bash
mkdir -p sim-output
BAG="sim-output/rover_$(date +%Y%m%d_%H%M%S)"
ros2 bag record --use-sim-time -o "$BAG" \
  /tf /tf_static /rover/map_pose /rover/odom /rover/lidar/top/scan
```

保持录制，另一个终端执行 `python3 tools/planner_demo.py rover --distance 2`。见到停车后，回录制终端按 Ctrl+C，等待写盘完成。在同一终端检查话题及消息数量。

```bash
ros2 bag info "$BAG"
```

检查传感器消息数大于 0，静态 TF 至少有相应的外参记录。`--use-sim-time` 使录制时间跟随仿真时钟，未收到时钟前不会开始写消息。若需复现图像算法，额外录制 `/rover/camera/front/image` 和 `/rover/camera/front/camera_info`，短时试录后按实际吞吐量估算磁盘空间。

**隔离回放**时先停仿真和控制端。另开系统终端，在独立域 43 中先启动 RViz2 或算法订阅者。

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=43
rviz2 -d ros2/example/sensors.rviz --ros-args -p use_sim_time:=true
```

回到保留 `BAG` 变量的录制终端，切到同一个回放域并启动回放。重新打开终端时，将 `BAG` 设为已有记录目录。

```bash
export ROS_DOMAIN_ID=43
ros2 bag play "$BAG" --clock 50
```

回放利用仿真时间记录重建 `/clock`。可在 RViz2 看激光与 TF，其他未录话题不会出现。回放不会重建物理场景。下一次实时报文试验再切回域 42。参考 [Jazzy 录放教程](https://docs.ros.org/en/jazzy/Tutorials/Beginner-CLI-Tools/Recording-And-Playing-Back-Data/Recording-And-Playing-Back-Data.html)及 [rosbag2](https://github.com/ros2/rosbag2/tree/jazzy)。

## 11. 验收与故障排查

### 按目标选择检查工具

| 目标 | 命令 | 要看什么 |
|---|---|---|
| 离线检查工程 | `python3 workspace.py check` | 在临时目录重建后核对文件并运行测试 |
| 只看一份配置的装配结果 | `python3 run.py sedan --world starter --generate-only sim-output/sedan_gz` | 检查 `sim.sdf`、`bridge.yaml`、`devices.json` 与 `coordinates.json` |
| 离线检查同起点的 USD | `python3 run_isaac.py sedan --world starter --generate-only sim-output/sedan_usd` | 比对 `scene.usda` 和 `coordinates.json`，保留引用路径 |
| 用 Harmonic 检查 SDF | `python3 tools/verify_native.py` | 调用 `gz sdf -k` 解析模型与演示场景，不启动仿真 |
| 单独验收差速车 | `python3 tools/verify_rover.py` | 自动启动独立标定场，静止检查传感器后退出 |
| 检查正在运行的默认巡检车 | `python3 tools/verify_native.py --payload car` | 前、后及合并激光扫描和点云 |
| 检查正在运行的轿车 | `python3 tools/verify_native.py --payload sedan` | 按配置检查感知，其他三款新模型可换机型并附相同 `--config` |
| 检查正在运行的 Harmonic 控制链 | `python3 tools/verify_native.py --live humanoid` | 使用默认示例世界名。切换地图需用 `--world` 指定实际 SDF 中的世界名 |
| 在 Isaac 环境核验 USD | `"$ISAAC/python.sh" tools/check_usd.py` | 检查原生 USD 文件及引用。车辆运动另用第 9 节直行自检 |

### 按现象处理

| 现象 | 先检查 | 下一步 |
|---|---|---|
| 打开窗口却没有 ROS 话题 | 是否只打开了静态场景、`--gazebo-only` 或 `--generate-only` | 回到动态启动器，飞机和 Isaac 加 `--ros`，核对各终端 `ROS_DOMAIN_ID` |
| Gazebo 有数据，ROS 没有 | `gz topic -l`、`ros2 topic list -t`、`ros2 pkg prefix ros_gz_bridge` | 查桥接进程日志及实际配置，避免手工重复启动全量桥 |
| RViz2 能选话题却没有画面 | `ros2 topic info -v` 中发布者的 QoS、消息坐标系、时间 | 传感器改 Best Effort，先用原始帧，再逐段排查 TF |
| 点云有帧但没有障碍物 | 空场、视场、传感器方向、量程 | 差速车重启到 `bench`，静止时运行 `python3 scripts/monitor.py --bench`，前向激光中心约 4 m |
| 车不动或一动就停 | 播放状态、速度话题的订阅者和发布者、里程计 | 只留一个连续速度源，检查超时和实际位移。阿克曼车不能原地旋转 |
| 机器人有目标却没站稳 | 关节名、单位、限位、时间戳、初始高度 | 实测角度与目标分开检查。跌倒后重启空场，动态平衡需单独实现 |
| PX4 等待传感器 | `gz topic -l` 与启动日志给出的缺失路径 | 核对机型、`GZ_PARTITION` 和渲染状态。大地图加载慢时可加 `--timeout 180` |
| Isaac 内部导入 rclpy 失败 | 是否混入系统 Python 或重复设置库路径 | 新开干净终端只做第 9 节设置。外部 ROS 命令始终用系统终端 |

离线导出只能确认配置、文件与接口。物理运动、在线发布频率、渲染性能和飞行器状态要在相应原生环境中按上述步骤检查。
