# 青岚 · Ubuntu 20.04 + ROS Noetic + Gazebo 11 Classic

[工程首页](../README.md) · [交互式启动指南](../青岚仿真指南.html) · [地图与起点](MAP.md) · [坐标约定](COORDINATES.md) · [代码入口](../ros1/classic.py)

**这条路径只使用 ROS 1。** 在工程根目录运行 `python3 run.py 载具 --ros1`。它按当前配置生成 SDF 1.7、ODE 物理场景和 ROS 1 启动文件，使用本地 Gazebo 11 的 `gzserver`、`gazebo_ros`、roscpp、rospy 和 tf2。无需 ROS 2、DDS、ros_gz_bridge、ros1_bridge 或 Isaac Sim。

现有 `worlds/` 和 `models/` 中的源场景使用 Gazebo Sim 的插件，Classic 请通过 `--ros1` 启动。**不要把整个工程链接进 catkin 的 src。** 根目录保留了 ROS 2 的 package.xml，构建脚本只把 [ros1/](../ros1/) 注册为独立的 `qinglan_classic` 包。

## 1. 第一次配置

把完整工程放在 Ubuntu 本地目录，保留相对层级和网格。下文所有工程命令都在包含 `run.py` 的目录执行。使用 Noetic 系统的 `/usr/bin/python3`，不启用 Conda 环境。若已安装依赖，可直接从编译开始。以下假定 Noetic 软件源已配置。

```bash
source /opt/ros/noetic/setup.bash
sudo apt update
sudo apt install build-essential cmake gazebo11 libgazebo11-dev \
    ros-noetic-catkin ros-noetic-gazebo-ros-pkgs ros-noetic-gazebo-plugins \
    ros-noetic-gazebo-dev ros-noetic-tf2-ros ros-noetic-rviz \
    python3-numpy python3-opencv python3-pip
/usr/bin/python3 -m pip install --user 'tomli==2.0.1'

# 在工程根目录编译两个插件，默认使用 2 个并行任务
bash ros1/build.sh
source "$HOME/qinglan_noetic_ws/devel/setup.bash"
rospack find qinglan_classic
```

[构建脚本](../ros1/build.sh) 创建独立的 `~/qinglan_noetic_ws`，只链接本项目的 `ros1/`。如果该路径被另一个项目占用，可以先设置 `export QINGLAN_CATKIN_WS="$HOME/other_ql_ws"`，后续改为加载相应目录的 `devel/setup.bash`。内存紧张时使用 `QINGLAN_JOBS=1 bash ros1/build.sh`。

以后每个新终端只需进入工程根目录并加载环境。修改 C++ 插件后重新编译。修改传感器 TOML 或 Python 后重启场景。

```bash
source /opt/ros/noetic/setup.bash
source "$HOME/qinglan_noetic_ws/devel/setup.bash"
```

## 2. 先跑一次小车闭环

**终端 A**　选一个独立空场。roslaunch 会在本机需要时启动 ROS Master。先只开一个实例，确保 `/clock` 唯一。

```bash
python3 run.py rover --ros1 --world starter --rviz
```

**终端 B**　先读取数据，再进行可选的运动测试。其他终端同样要先执行上面的两条 source。

```bash
rostopic echo -n 1 /rover/map_pose
rostopic echo -n 1 /rover/odom
rostopic hz /rover/lidar/top/scan
# Ctrl+C 停止 hz 后运行只读验收
python3 -m ros1.check rover --timeout 60
```

**可选自动试车**　仅在独立仿真、车辆已经停稳、前方空旷且没有其他控制发布者时运行。验收程序先核对仿真标志、时钟来源、订阅节点和感知话题，然后以 0.15 m/s 行驶约 10 cm，发零速并检查停车。不要同时操作键盘或其他规划器。

```bash
python3 -m ros1.check rover --drive-test --timeout 60
```

**手动控制**　按住 W 前进，S 倒车，Q/E 转弯前进，A/D 转弯倒车。双轮差速车可以用 J/L 原地转向。空格停车，X 退出。

```bash
python3 tools/keyboard.py rover --ros1 --speed 0.3 --radius 1
```

要换成四轮车，先退出键盘，再在终端 A 按 Ctrl+C 停止旧场景，然后分别执行下方命令。

```bash
# 终端 A
python3 run.py car --ros1 --world starter --rviz
# 终端 B，验收结束再启动键盘
python3 -m ros1.check car --timeout 60
python3 tools/keyboard.py car --ros1 --speed 0.5 --radius 3
```

## 3. 地图、起点与传感器

以下命令每次选一条。`--spawn` 是场景坐标，`--spawn-map` 是全图 ENU。四个值依次表示 X、Y、Z（米）和偏航角（度）。`--site`、`--spawn`、`--spawn-map`、`--spawn-file` 互斥。

```bash
python3 run.py --list
python3 run.py map --ros1 --world qinglan
python3 run.py fleet --ros1
python3 run.py rover --ros1 --world bench --config config/multi.toml --rviz
python3 run.py car --ros1 --world lab --spawn-map -280 78 0.015 90
python3 run.py car --ros1 --world cave --site cave_spine
python3 run.py car --ros1 --spawn-file config/spawn.toml
```

- `lab` 全图点 `(-280, 78)` 对应场景点 `(20, 78)`。`bench`、`starter` 是独立标定场，使用本地原点。查看 [12 个区域边界](MAP.md) 和 [出生点配置](../config/spawn.toml)。
- 使用 [rover.toml](../config/rover.toml)、[car.toml](../config/car.toml) 或 [multi.toml](../config/multi.toml) 配置传感器。检查自定义车辆时也带上相同配置，例如 `python3 -m ros1.check rover --config config/multi.toml`。
- `--headless` 只关闭 gzclient 图形界面，不能与 `--rviz` 同用。相机仍需要可用的 OpenGL 渲染环境。第一次建议用桌面环境和小地图。`fleet` 是静态展示，不开四套控制器。
- 使用外部定位节点提供 `map → odom` 时加 `--no-map-tf`。`map_pose` 仍提供仿真真值。当前两款车使用同名 `odom/base_link`，不支持同时启动两个同名 TF 树。

## 4. 对接现有 ROS 1 规划程序

| 规划器操作 | 话题 | ROS 1 类型与约定 |
|---|---|---|
| 订阅仿真时间 | `/clock` | `rosgraph_msgs/Clock`，启动文件设置 `/use_sim_time=true` |
| 订阅全图真值 | `/rover/map_pose`、`/car/map_pose`、`/quad/map_pose`、`/plane/map_pose` | `geometry_msgs/PoseStamped`，`frame_id=map`，ENU |
| 订阅车辆反馈 | `/rover/odom`、`/car/odom` | `nav_msgs/Odometry`，车体系速度。双轮车以出生位姿归零，四轮车保持场景坐标 |
| 持续发布车速 | `/rover/cmd_vel`、`/car/cmd_vel` | `geometry_msgs/Twist`，`linear.x` 用 m/s，`angular.z` 用 rad/s。推荐 20 Hz |
| 订阅激光 | `/rover/lidar/top/scan`、`/car/lidar/front/scan`、`/car/lidar/rear/scan` | `sensor_msgs/LaserScan`。同前缀 `/points` 为 `PointCloud2` |
| 订阅毫米波检测 | `/rover/radar/front/detections`、`/car/radar/front/detections` 等 | `sensor_msgs/PointCloud2`，含位置、距离、方位、俯仰、径向速度估计和信噪比 |
| 订阅 RGB-D | `/rover/camera/front/` 或 `/car/camera/front/` | `image`、`depth_image` 用 Image，`camera_info` 用 CameraInfo，`points` 用光学坐标 PointCloud2 |

从 ROS 1 终端直接发速度，以下示例只用于空场中的虚拟车。停用键盘和自动试车后再执行。连续发布时按 Ctrl+C 停止，然后显式发零速。

```bash
rostopic pub -r 20 /rover/cmd_vel geometry_msgs/Twist '{linear: {x: 0.2}, angular: {z: 0.0}}'
rostopic pub -1 /rover/cmd_vel geometry_msgs/Twist '{}'
```

双轮车把限幅速度送到差速轮，四轮车根据速度反馈和转弯半径分配转向角与后轮转速。两车默认指令中断 0.50 s 后目标清零，四轮车另有 0.40 s 里程计超时。停车距离受物理状态影响。规划器不要直接发 `/rover/drive` 或 `/car/actuator/*`。如果算法只发布 Path，还需要轨迹跟踪器。

Classic 的 CPU 射线与碰撞几何相交。四轮车默认还提供合并后的 `/car/lidar/top/scan` 与 `/car/lidar/top/points`，两路扫描时间差最多 2 ms。合并数据的原点是虚拟帧，做射线清空时请使用各自的原始扫描。毫米波为检测级近似模型，未模拟多径与真实电磁传播。

## 5. 飞机、云台和降落板

### 先验证传感器，暂不加载 PX4

```bash
# 四旋翼，停在地面。上下点云和下视相机可用
python3 run.py quad --ros1 --no-px4 --world aerial --rviz
# 同一场景的终端 B
python3 -m ros1.check quad

# 关闭前一场景后，固定翼停在跑道上
python3 run.py plane --ros1 --no-px4 --world airport --rviz
# 同一场景的终端 B
python3 -m ros1.check plane
rostopic pub -1 /plane/gimbal/yaw_cmd std_msgs/Float64 'data: 0.35'
rostopic pub -1 /plane/gimbal/pitch_cmd std_msgs/Float64 'data: 0.5'
rostopic echo -n 1 /plane/gimbal/joint_states
```

| 设备 | 数据接口 | 说明 |
|---|---|---|
| 四旋翼 | `/quad/lidar/up/points`、`/quad/lidar/down/points` | 上下两个独立点云，sensor_msgs/PointCloud2 |
| 下视相机 | `/quad/landing/image`、`/quad/landing/camera_info` | RGB 和相机内参 |
| 固定翼云台 | `/plane/gimbal/image`、`/plane/gimbal/camera_info`、`/plane/gimbal/joint_states` | 机鼻前视，偏航正向向左，俯仰正向向下。输入均为弧度，俯仰 0 为水平 |
| 车顶降落板 | `/quad/landing/visible`、`marker_id`、`corners`、`center_px`、`pose`、`pose_valid`、`qr` | 均在 `/quad/landing/` 下。仅 `pose_valid=true` 时使用相机光学系相对位姿 |

```bash
# 两个模型固定在原位。镜头距车顶板 1 m，不需要 PX4
python3 run.py dock --ros1 --start check --pad-distance 1 --qr --rviz
# 终端 B
rostopic echo /quad/landing/pose_valid
```

`--qr` 启用 [双尺度识别器](../ros1/pad_reader.py)。外码 ID 31，内码 ID 0。仅发布观测，不自动起飞或降落。检查系统 OpenCV 可执行 `python3 -c "import cv2; print(cv2.__version__, hasattr(cv2, 'aruco'))"`。如果缺少 aruco，需补齐与 Python 3.8、系统 NumPy 兼容的 OpenCV contrib。未启动识别器时也可另开终端执行 `python3 -m ros1.pad_reader`，不要同时开两个。

### 使用 PX4 SITL 飞行

推荐用已有的 PX4 v1.15 系列 Classic 源码树，例如 v1.15.4，含对应子模块、SITL 编译依赖和 Gazebo Classic 插件。以下假定源码位于 `$HOME/PX4-Autopilot`。在该工程目录内按需编译，`DONT_RUN=1` 只构建。若原来只有新 Gazebo 的 `gz_x500` 构建，需另建 Classic 目标。

```bash
# 在 PX4 源码根目录执行
cd "$HOME/PX4-Autopilot"
DONT_RUN=1 make px4_sitl_default gazebo-classic
DONT_RUN=1 make px4_sitl_default gazebo-classic_plane
```

切回青岚工程根目录，按需选择一个命令。程序会从本地 PX4 读取 iris 或 plane 的 Classic 机型和 MAVLink 配置，检查可执行文件、启动脚本、机型和插件。缺少依赖时直接报错，不会悄悄切换到无飞控模式。

```bash
python3 run.py quad --ros1 --px4 "$HOME/PX4-Autopilot" --world aerial
python3 run.py plane --ros1 --px4 "$HOME/PX4-Autopilot" --world airport
python3 run.py dock --ros1 --start beside --px4 "$HOME/PX4-Autopilot" --qr
python3 run.py dock --ros1 --start pad --px4 "$HOME/PX4-Autopilot" --qr
```

- `beside` 把四旋翼放在车旁，`pad` 放在车顶。`--no-px4` 可以只看被动物理、感知和车控，飞行器不会自主悬停。`check` 固定两机并禁用车控。
- 飞行动力和控制通道基于本地 PX4 Classic 的 iris 或 plane，载荷、外形、碰撞与安装位姿来自青岚。与原 Harmonic 机型的质量和飞行响应可能不同。验收时单独确认舵面、转速、传感器、姿态和空速响应。
- 单机 SITL 实例 0 使用默认 MAVLink TCP 4560，启动脚本以后台模式运行 PX4。首次验证请在 QGroundControl 中检查心跳与传感器，保持未解锁。需要 ROS 1 飞控状态或目标接口时可另接 MAVROS。当前入口不自动启动 MAVROS、解锁或发飞行指令，也没有给飞机添加车辆式 `cmd_vel`。
- 只在仿真环境使用本指南。避免在同一 ROS Master 上同时接入实体车、实体飞控或重复的控制节点。

## 6. 离线生成、检查和故障定位

```bash
# 在 Noetic 机器上运行，从工程根目录导出。启动文件引用本机绝对路径
python3 run.py rover --ros1 --world bench --rviz --generate-only output/noetic_rover
gz sdf -k output/noetic_rover/sim.world
roslaunch output/noetic_rover/classic.launch

# 只运行 Classic 的离线测试，兼容系统 Python 3.8
python3 -m unittest discover -s tests -p 'test_classic*.py'
```

导出目录包含 `sim.world`、`classic.launch`、`coordinates.json`，车载配置另有 `devices.json`，载具模式还生成 `sensors.rviz`。`--generate-only` 不启动 ROS 或 Gazebo。跨电脑移动工程后请在新路径重新生成。正常启动用临时目录，关闭后自动清理。全库重建和原 ROS 2 文档中的 `workspace.py` 仍面向 Python 3.11+，Noetic 日常运行无需重建全库。

| 现象 | 先检查 |
|---|---|
| 找不到 qinglan_classic | 是否加载正确的 `devel/setup.bash`，`rospack find qinglan_classic` 是否指向独立工作区里的包 |
| 缺少插件或场景有模型但无话题 | `ls "$HOME/qinglan_noetic_ws/devel/lib"/libqinglan_*.so` 应列出 drive 和 ray；检查 gzserver 的插件报错。请从 roslaunch 启动，确保 ROS API 插件已加载 |
| 报 `tomllib`、`tomli` 或 `rospy` 缺失 | 用 `/usr/bin/python3` 检查依赖。默认 Python 3.8 需要 tomli，先加载 Noetic 环境 |
| 相机没有图像 | 先看 `rostopic hz /rover/camera/front/image`，再检查 OGRE、显示服务与 GPU。CPU 雷达有数据不能证明相机正常 |
| 车辆不走 | 检查 `/clock`、`/rover/cmd_vel` 或 `/car/cmd_vel` 的发布者和订阅者。四轮车另检查 `/car/odom`。`fleet` 和 `dock --start check` 禁用车控 |
| 慢或传感器超时 | 换 `starter` 或 `bench` 场景，关闭不需要的 RViz 图层或传感器，再调整 `ros1.check --timeout` |
| 飞机只有模型、没有心跳 | 检查是否选了 `--no-px4`，以及 PX4 编译版本、模型 SDF、MAVLink 插件、端口和 QGC 连接。不要重复启动第二个 PX4 实例 |

## 7. 维护入口与验证范围

| 路径 | 职责 |
|---|---|
| [classic.py](../ros1/classic.py) · [sensors.py](../ros1/sensors.py) | 世界装配、物理参数、相机和射线转换、启动文件 |
| [drive.cpp](../ros1/src/drive.cpp) · [ray_sensor.cpp](../ros1/src/ray_sensor.cpp) | ODE 关节、50 Hz 刚体状态、云台关节反馈、激光和雷达点云 |
| [ground.py](../ros1/ground.py) · [frames.py](../ros1/frames.py) | 车辆控制、感知加工、里程计配对、统一地图位姿和 TF |
| [flight.py](../ros1/flight.py) · [pad_reader.py](../ros1/pad_reader.py) | PX4 Classic 机体与载荷装配、双码相对位姿 |
| [check.py](../ros1/check.py) · [RViz 布局](../ros1/rviz.py) | 只读验收、可选的短距离闭环验证、按配置显示传感器 |

开发环境已做离线场景装配、消息替身和接口测试。实际 Gazebo 11 编译、原生插件加载、ROS Master 在线收发、动力学、渲染和 PX4 飞行均需在目标环境验收。Noetic 与 Classic 属于存量平台，请保留可复现的系统镜像和软件源配置。

[Gazebo Classic 与 SDF 版本](https://sdformat.org/tutorials/developers/roadmap/1.7/) · [Noetic 的 empty_world.launch](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/noetic-devel/gazebo_ros/launch/empty_world.launch) · [PX4 Classic 仿真](https://docs.px4.io/v1.15/en/sim_gazebo_classic/) · [PX4 ROS 1 接入](https://docs.px4.io/v1.15/en/simulation/ros_interface)
