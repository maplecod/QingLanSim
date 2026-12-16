# 青岚 · ROS 1 Noetic 与 Gazebo Classic 11 使用手册

[双版本使用手册](ROS_USAGE.html) · [ROS 2](ROS2.md) · [算法接入](ROS_DEVELOPMENT.md) · [PX4 与 MAVROS](PX4_MAVROS.md)

[工程首页](../README.md) · [交互式启动指南](../青岚仿真指南.html) · [地图与起点](MAP.md) · [坐标约定](COORDINATES.md) · [代码入口](../ros1/classic.py)

本章适用于 **Ubuntu 20.04、ROS 1 Noetic、Gazebo Classic 11** 和系统 Python 3.8。先把完整工程保存在本地，命令均从包含 `run.py` 的根目录执行。另开终端时重新加载 Noetic 环境。Ubuntu 22.04 + Humble 或 24.04 + Jazzy 的运行方式见 [ROS 2 手册](ROS2.md)。

| 目的 | 从哪里开始 | 怎么判断成功 |
|---|---|---|
| 只看地图、车体和传感器 | 第 1 节离线预览或 Gazebo 静态展示 | 可以旋转模型、查看安装位置，或在全图中比较八款模型的比例 |
| 第一次接通仿真 | 第 1 节编译，第 2 节启动空场和 RViz | 时钟推进，能读到位姿和传感器，短距离试车后停稳 |
| 换场景、调整安装位置 | 第 3 节 | 起点与全图坐标相符，新话题有数据 |
| 连接规划、感知或关节控制 | 第 4 节与[算法接入](ROS_DEVELOPMENT.md) | 目标和实测反馈可以一一对应 |
| 使用飞行器、云台、降落板 | 第 5 节 | 先验证载荷，再按需要接 PX4 SITL |
| 保存数据、重放和排查 | 第 6 节 | 仅用记录的数据就能复现传感器输入，不向控制器发指令 |

运行 `python3 run.py rover --ros1` 时，启动器按当前配置生成 SDF 1.7、ODE 物理场景和 ROS 1 启动文件，使用本地 Gazebo 11 的 `gzserver`、`gazebo_ros`、roscpp、rospy 和 tf2。无需 ROS 2、DDS、ros_gz_bridge、ros1_bridge 或 Isaac Sim。

现有 `worlds/` 和 `models/` 中的源场景使用 Gazebo Sim 的插件，Classic 请通过 `--ros1` 启动。**不要把整个工程链接进 catkin 的 src。** 根目录保留了 ROS 2 的 package.xml，构建脚本只把 [ros1/](../ros1/) 注册为独立的 `qinglan_classic` 包。

## 1. 先看模型，再准备运行环境

### 离线查看，无需 ROS

保留工程层级，在支持 WebGL 2 的桌面浏览器里直接打开以下文件。

- [八款模型](previews/Fleet_3D.html)可切换机型，显示外观、碰撞体、传感器及视场。人形和机器狗可以选关节调角、切换预设姿态。网页只演示关节几何。
- [全图漫游](previews/Qinglan_3D.html)用于选区，[东区地形](previews/Terrain_3D.html)用于查看山洞内部、桥面和坡道，[差速车](previews/Rover_3D.html)可检查传感器安装位置。
- [交互式启动指南](../青岚仿真指南.html)中选择机型、地图和起点，复制 **ROS 1 Noetic** 区域的命令。要查看实际点云、图像和运动，请继续启动仿真。

### 安装依赖

以下假定已有 Noetic 和相应软件源。在没有加载其他 ROS 版本或 Conda 的新终端运行。装好依赖的电脑可以直接进入编译步骤。

```bash
source /opt/ros/noetic/setup.bash
sudo apt update
sudo apt install build-essential cmake gazebo11 libgazebo11-dev \
    ros-noetic-catkin ros-noetic-gazebo-ros-pkgs ros-noetic-gazebo-plugins \
    ros-noetic-gazebo-dev ros-noetic-gazebo-msgs ros-noetic-std-srvs ros-noetic-tf2-ros ros-noetic-rviz \
    python3-numpy python3-opencv python3-pip
/usr/bin/python3 -m pip install --user 'tomli==2.0.1'
```

### 只在 Gazebo 中打开地图或静态模型

此处只需 Noetic、Gazebo、`gazebo_ros` 和工程 Python 依赖。`map`、`fleet` 不加载本项目的车控插件，无需先编译。以下启动命令每次运行一条，查看完在启动终端按 Ctrl+C，等进程退出后再换场景。

```bash
python3 run.py --list
```

| 静态查看 | 启动命令 |
|---|---|
| 完整地图 | `python3 run.py map --ros1 --world qinglan` |
| 只加载山洞 | `python3 run.py map --ros1 --world cave` |
| 八款模型同场展示 | `python3 run.py fleet --ros1` |

`map` 只装载环境。`fleet` 在完整地图中心并排静态展示八款模型，适合比较实际比例。两者不发布机型的动态位姿和感知数据，不接受 `--rviz`。它们仍会启动 Gazebo 和 ROS Master，结束后再进入下一步。

### 编译动态仿真插件

```bash
# 首次运行或更新了 C++ 插件后，在工程根目录编译。默认使用两个并行任务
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

检查 `echo "$ROS_DISTRO"` 应输出 `noetic`，`rospack find qinglan_classic` 应能找到独立包。插件目录应有 `libqinglan_drive.so` 和 `libqinglan_ray.so`。个人工作区目录不同的用户请将下文的默认路径换为自己的目录。

## 2. 启动动态模型，读传感器并试车

### 第一次启动

[生命周期控制](LIFECYCLE.md)默认自动上电。需要先加载算法时，可运行 `python3 run.py car --ros1 --world starter --power manual`，再从另一终端运行 `python3 tools/lifecycle.py car --panel --backend classic` 或 `python3 tools/lifecycle.py car on --backend classic`。ROS Master 使用本机地址。升级后先按第 1 节重新编译并加载插件。

**终端 A**　选一个独立空场。roslaunch 会在本机需要时启动 ROS Master。先只开一个实例，确保 `/clock` 唯一。

```bash
python3 run.py rover --ros1 --world starter --rviz
```

Gazebo 显示场景和实体外观，RViz 显示 ROS 消息和坐标系。看到车体后确认仿真未暂停。先观察，再控制。下文每组先开终端 A，保持运行，再在其他终端使用同一环境。

**终端 B**　先确认连接到目标仿真。

```bash
source /opt/ros/noetic/setup.bash
source "$HOME/qinglan_noetic_ws/devel/setup.bash"
rosparam get /use_sim_time
rosparam get /qinglan/classic_kind
rosnode list
rostopic info /clock
rostopic echo -n 2 /clock
rostopic echo -n 1 /rover/map_pose
rostopic echo -n 1 /rover/odom
rostopic hz /rover/lidar/top/scan
```

按 Ctrl+C 停止测频，在同一个终端执行只读验收。

```bash
python3 -m ros1.check rover --timeout 60
```

期望仿真时间参数为 `true`、机型为 `rover`，节点中至少有 `/qinglan_ground` 和 `/qinglan_frames`。`/clock` 应有且只有一个发布者，两次读取的数值应增加。默认差速车顶雷达配置为 10 Hz，空场中没有近距离命中也可能正常。检查程序核对消息类型、字段、坐标系、时间戳和清单中的静态外参，成功时显示通过的观测话题数。通过只读检查后再试运动。

`ros1.check` 默认按墙钟等待 30 秒。示例的 `--timeout 60` 把观测等待延长到 60 秒。动态观测至少需收到两个不同且递增的时间戳，静态外参按帧名核对。检查不测量传感器精度或保证达到配置频率。启动器 `run.py --timeout` 用于另一套 Harmonic 飞行后端，不改变 Classic 的验收时限。

### RViz 如何看实测数据

在左侧 Displays 面板按需勾选。`--rviz` 会按本次机型和 TOML 自动生成布局。默认布局不加载 URDF 机器人外观或完整城市网格。需要查看外观和真实碰撞位置时切回 Gazebo。

| 要看什么 | RViz 设置或话题 | 预期现象 |
|---|---|---|
| 本体周围的障碍物 | 地面模型默认 Fixed Frame 为 `base_link`，查看 TF 和 LaserScan | 车体坐标固定，移动时周围点随相对位置变化 |
| 全图位置 | 将 Global Options 下的 Fixed Frame 改成 `map`，勾选机型的 Pose，必要时将视角目标改为 `base_link` | 箭头表示地图位置和朝向。若禁用了地图对齐，先接入自己的定位 TF |
| 点云 | 选择 PointCloud2。差速车和巡检车默认启用毫米波检测，另外四款地面模型默认启用顶置激光点云 | 没有回波时检测点可为空。检查激光原始点和毫米波时要使用各自的话题 |
| 前视和深度 | 勾选 `/rover/camera/front/image`、`depth_image`，需要三维反投影时启用 `/rover/camera/front/points` | 地面图像和相机点云图层默认关闭。订阅点云后才按需计算，建议逐项开启 |
| 飞行器 | 单独启动四旋翼、固定翼或联合验码时，Fixed Frame 默认 `world` | 可看下视图像、上下点云或云台图像。普通车机联合的默认帧仍为 `base_link` |

如果想一边看图像一边测频率，在终端 C 加载环境后执行 `rostopic hz /rover/camera/front/image`。按 Ctrl+C 结束测频，仿真仍在终端 A 运行。

### 低速闭环与键盘

**可选自动试车**　仅在独立仿真、车辆已经停稳、前方空旷且没有其他控制发布者时运行。验收程序先核对仿真标志、时钟来源、订阅节点和感知话题，然后以 0.15 m/s 行驶约 10 cm，发零速并检查停车。只支持独立的 `rover`、`car`、`sedan`、`offroad`。不要同时操作键盘或其他规划器。测试要求 `cmd_vel` 的订阅者只有 `/qinglan_ground`，监听该速度话题的 `rostopic echo` 或录包进程也要先停止。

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
```

```bash
# 终端 B，验收结束再启动键盘
python3 -m ros1.check car --timeout 60
python3 tools/keyboard.py car --ros1 --speed 0.5 --radius 3
```

### 轿车、越野车、人形机器人和机器狗

若沿用旧版插件，请先按第 1 节重新编译并加载工作区环境。两个终端的命令按行对应，一次运行一款。更多参数和传感器见[智能驾驶与具身机器人](EMBODIED.md)。

| 机型 | 终端 A | 终端 B |
|---|---|---|
| 轿车 | `python3 run.py sedan --ros1 --world starter --rviz` | `python3 tools/keyboard.py sedan --ros1 --speed 1 --radius 8` |
| 越野车 | `python3 run.py offroad --ros1 --world starter --rviz` | `python3 tools/keyboard.py offroad --ros1 --speed 0.6 --radius 8` |
| 人形 | `python3 run.py humanoid --ros1 --world starter --rviz` | `python3 tools/posture.py humanoid wave --ros1` |
| 机器狗 | `python3 run.py quadruped --ros1 --world starter --rviz` | `python3 tools/posture.py quadruped crouch --ros1` |

建议先执行对应的只读检查，如 `python3 -m ros1.check humanoid --timeout 60`。两款机器人都支持 `stand` 回零及 `crouch` 下蹲目标。`wave` 是人形举手的目标姿态。关节伺服只控制角度，当前未集成自主步态和平衡控制器。失稳后可用“一键复位”恢复初始姿态，关节回零不能保证起身。两款飞机的启动和验收见第 5 节。

## 3. 地图、起点与传感器

### 把同一台车放到指定位置

用 `python3 run.py --list` 查看内置地图、各区左下角和中心。以下命令每次选一条。`--spawn` 是场景局部坐标，`--spawn-map` 是全图 ENU。四个值依次表示 X、Y、Z（米）和偏航角（度）。0° 朝东，90° 朝北。`--site`、`--spawn`、`--spawn-map`、`--spawn-file` 互斥。`--spawn-file` 已包含地图名，不再传 `--world`。

| 放置方式 | 终端 A 启动命令 |
|---|---|
| 实验场局部坐标 | `python3 run.py car --ros1 --world lab --spawn 20 78 0.015 90` |
| 同一点，全图坐标 | `python3 run.py car --ros1 --world lab --spawn-map -280 78 0.015 90` |
| 同一点，加载完整地图 | `python3 run.py car --ros1 --world qinglan --spawn-map -280 78 0.015 90` |
| 从 TOML 的 `[car]` 段读取洞口起点 | `python3 run.py car --ros1 --spawn-file config/spawn.toml` |
| 巡检车在洞口 | `python3 run.py car --ros1 --world cave --site cave_spine` |
| 越野车在碎石段 | `python3 run.py offroad --ros1 --world course --site gravel_2` |
| 人形机器人在 5 cm 台阶段 | `python3 run.py humanoid --ros1 --world course --site steps_05` |
| 机器狗在洞口 | `python3 run.py quadruped --ros1 --world cave --site cave_spine` |

- `lab` 全图点 `(-280, 78)` 对应场景点 `(20, 78)`。`bench`、`starter` 是独立标定场，使用本地原点。查看 [12 个区域边界](MAP.md) 和 [出生点配置](../config/spawn.toml)。
- 车轮着地的平坦地面高程为 0 时，四款车的初始 Z 可取 `0.015` m。人形骨盆取 `0.895` m，机器狗躯干取 `0.475` m。手动指定 Z 时还要加上实际地表高程。试验段只放置模型，参考线不会自动成为控制指令。
- `--headless` 只关闭 gzclient 图形界面，不能与 `--rviz` 同用。相机仍需要可用的 OpenGL 渲染环境。第一次建议用桌面环境和小地图。`fleet` 是静态展示，不启动控制器。
- 使用外部定位节点提供 `map → odom` 时加 `--no-map-tf`。`map_pose` 仍提供仿真真值。地面模型共用 `odom/base_link`，不支持同时启动两个同名 TF 树。

在第一个 `lab` 示例中，终端 B 对比以下两条。静止时 `map_pose` 的平面位置应接近 `(-280, 78)`，场景内的放置位置为 `(20, 78)`，六款地面模型的 `odom` 默认在上电时归零。向规划器输入 `map_pose` 时不要再叠加出生位置或区域中心。Z 可能因落地接触而变化。

```bash
rostopic echo -n 1 /car/map_pose
rostopic echo -n 1 /car/odom
```

### 修改感知配置后如何核验

地面模型的配置在 [config](../config/) 下，文件名与启动机型一致，例如 [rover.toml](../config/rover.toml)、[car.toml](../config/car.toml)。可以复制文件，在副本中增删 `[[sensors]]`，修改唯一的 `name` 和 `topic`，再调 `xyz`、`rpy_deg`、`rate`。单位依次为米、度、Hz，机体 X 向前、Y 向左、Z 向上。按机型选择匹配配置，飞机载荷由机体源码生成。

以随附的 [multi.toml](../config/multi.toml) 为例，顶部激光换成 16 线，左侧另有单线激光，车尾增加相机。启动、显示和验收都要使用这份配置。

```bash
# 终端 A
python3 run.py rover --ros1 --world bench --config config/multi.toml --rviz
```

```bash
# 终端 B，用同一份 TOML 检查。图像和点云只查看头部，避免打印整个数据数组
python3 -m ros1.check rover --config config/multi.toml --timeout 60
rostopic echo -n 1 /rover/lidar/top/points/header
rostopic echo -n 1 /rover/lidar/left/scan/header
rostopic echo -n 1 /rover/camera/rear/image/header
```

多线激光的公开输出为 `points`。换成这份配置后，不要再等待默认的 `/rover/lidar/top/scan`。检查左右、前后方向时，优先使用有明显墙角或障碍物的场景，在 RViz 同时观察 TF 和点云。修改安装角后还应检查是否被模型自身遮挡。

## 4. 对接现有 ROS 1 规划程序

### 查询实际接口

`rostopic list` 和 `rostopic info` 反映当前运行状态。示例使用第 2 节的默认差速车，先看类型和订阅节点，再观察反馈。未启动键盘或跟踪器时，`cmd_vel` 可以只有订阅者。

```bash
rostopic list
rostopic type /rover/map_pose
rostopic info /rover/cmd_vel
rosmsg show geometry_msgs/Twist
rostopic echo -n 1 /rover/radar/front/detections/fields
rostopic echo -n 1 /rover/camera/front/camera_info
```

如需在开发前列清单，离线执行 `python3 tools/ros_interfaces.py sedan --sensors --control`。查看表中的话题与 ROS 1 类型，方向列描述可选跨版本网关。该脚本不会连接 ROS Master，也不会启动桥。表中花括号代表可替换的机型，实际话题只使用一个名称。

| 规划器操作 | 话题 | ROS 1 类型与约定 |
|---|---|---|
| 订阅仿真时间 | `/clock` | `rosgraph_msgs/Clock`，启动文件设置 `/use_sim_time=true` |
| 订阅全图真值 | 八款模型的 `/{机型}/map_pose` | `geometry_msgs/PoseStamped`，`frame_id=map`，ENU |
| 订阅地面反馈 | 六款地面模型的 `/{机型}/odom` | `nav_msgs/Odometry`，车体系速度。默认以上电首帧的位置与姿态为参考 |
| 订阅飞行器局部真值 | `/quad/sim_local_odom`、`/plane/sim_local_odom` | `nav_msgs/Odometry`，仿真对照用，MAVROS 的飞控估计另行读取 |
| 持续发布车速 | `/{rover,car,sedan,offroad}/cmd_vel` | `geometry_msgs/Twist`，`linear.x` 用 m/s，`angular.z` 用 rad/s。推荐 20 Hz |
| 关节反馈与目标 | `/{humanoid,quadruped}/joint_states`、`joint_targets` | `sensor_msgs/JointState`，按名称配对，单位 rad |
| 订阅基座 IMU | 六款地面模型的 `/{机型}/imu` | `sensor_msgs/Imu`，坐标系 `base_link` |
| 轿车、越野车、人形和机器狗 | `/{机型}/lidar/top/points` | `sensor_msgs/PointCloud2`，默认多线激光无单层 scan |
| 订阅激光 | `/rover/lidar/top/scan`、`/car/lidar/front/scan`、`/car/lidar/rear/scan` | `sensor_msgs/LaserScan`。同前缀 `/points` 为 `PointCloud2` |
| 订阅毫米波检测 | `/rover/radar/front/detections`、`/car/radar/front/detections` 等 | `sensor_msgs/PointCloud2`，含位置、距离、方位、俯仰、径向速度估计和信噪比 |
| 订阅 RGB-D | `/rover/camera/front/` 或 `/car/camera/front/` | `image`、`depth_image` 用 Image，`camera_info` 用 CameraInfo，`points` 用光学坐标 PointCloud2 |

### 车辆速度跟踪

从 ROS 1 终端直接发速度，以下示例只用于空场中的虚拟车。停用键盘和自动试车后再执行。连续发布时按 Ctrl+C 停止，然后显式发零速。

```bash
rostopic pub -r 20 /rover/cmd_vel geometry_msgs/Twist '{linear: {x: 0.2}, angular: {z: 0.0}}'
```

```bash
# 停止前一条循环发布后，运行停车指令
rostopic pub -1 /rover/cmd_vel geometry_msgs/Twist '{}'
```

双轮车把限幅速度送到差速轮。`car`、`sedan`、`offroad` 根据速度反馈和曲率分配前轮转角与后轮转速，不支持原地旋转。要求轿车以 1 m/s 左转，后轴中心参考半径 8 m 时，可令 `linear.x = 1.0`、`angular.z = 0.125`。将实测 `odom.twist.twist.linear.x`、`angular.z` 与目标对照，再核对 `map_pose` 轨迹。不要直接向 `/rover/drive` 或 `/car/actuator/*` 发指令。

四车前进速度上限均为 30 m/s，倒车和正常加减速按车型设置。行驶时侧向加速度上限为 3 m/s²。更新底盘插件后请重新执行 `bash ros1/build.sh` 并加载工作区，避免继续使用旧关节限制。车型数值与制动距离见[运动约束说明](MOTION.md)。

四款车默认指令中断 0.50 s 后目标清零，阿克曼车辆另有 0.40 s 的里程计超时，均使用单调时钟。停车距离受物理状态影响。算法如果只发布 `nav_msgs/Path`，还要用轨迹跟踪器将路径和当前位姿转换为周期性的 `Twist`。订阅时用消息的 `header.stamp` 对齐传感器，仿真复位后清空旧轨迹和同步队列。参见[算法接入](ROS_DEVELOPMENT.md)。

### 足式机器人关节控制

使用 `humanoid` 或 `quadruped` 启动仿真。机器人不接收 `cmd_vel`。读取 `joint_states` 时通过 `name` 与 `position` 的对应关系取角度，避免依赖数组顺序。示例以人形为主。

```bash
# 离线查看名称与限位，检查姿态目标，不发消息
python3 tools/posture.py humanoid --list
python3 tools/posture.py quadruped crouch --dry-run

# 已在终端 A 启动人形后，在另一个终端查看反馈、平滑转头、核实结果
rostopic echo -n 1 /humanoid/joint_states
python3 tools/posture.py humanoid --joint neck_yaw=0.2 --duration 2 --ros1
rostopic echo -n 1 /humanoid/joint_states

# 另一种接法，直接向单个关节发绝对角度目标
rostopic pub -1 /humanoid/joint_targets sensor_msgs/JointState '{name: [neck_yaw], position: [0.0]}'
```

目标消息只需填写等长的 `name` 和 `position`，角度单位为 rad。未列出的关节保持原目标，重名、未知关节、非有限值或越界会导致整帧被拒绝。工具使用反馈插值，直接发目标则由位置伺服响应。命令发送结束后仍要看实测角度、机体高度和 IMU，尤其是下蹲和起身时。

### 感知数据如何解释

相机内参读取 ROS 1 `CameraInfo.K` 和 `D`。读取深度图先检查 `encoding` 与 `step`，本工程投影逻辑将 `32FC1` 解释为米、`16UC1` 或 `mono16` 解释为毫米。光学坐标系为右、下、前。将点变换到机体或地图系时应使用采样时刻的 TF。毫米波输出可通过 `PointCloud2.fields` 核对 `x, y, z, range, azimuth, elevation, radial_velocity, snr`。如果视场内没有目标，收到空点云也可能正常。

Classic 的 CPU 射线与碰撞几何相交。[激光插件](../ros1/src/ray_sensor.cpp)按订阅需要发布原始点云，每点含 `x, y, z` 三个 `FLOAT32` 字段，共 12 字节。无效距离对应的坐标为 NaN。每帧共用一个 `header.stamp`，没有 `intensity`、`ring` 或逐点时间字段。算法依赖这些字段时，应先核对实机消息，再决定如何适配。仅重映射话题名无法补齐字段。

巡检车 `car` 默认还提供合并后的 `/car/lidar/top/scan` 与 `/car/lidar/top/points`，两路扫描时间差最多 2 ms。合并数据的原点是虚拟帧，做射线清空时请使用各自的原始扫描。毫米波为检测级近似模型，未模拟多径与真实电磁传播。

## 5. 飞机、云台和降落板

### 先验证传感器，暂不加载 PX4

`--no-px4` 用于被动地面感知试验。模型有重力和碰撞，未加载旋翼动力或固定翼气动插件，不能保持空中悬停。先在默认场地检查下列两组，每次只启动一架。

```bash
# 终端 A，四旋翼停在地面，检查上下点云和下视相机
python3 run.py quad --ros1 --no-px4 --world aerial --rviz
```

```bash
# 同一场景的终端 B
python3 -m ros1.check quad
rostopic echo -n 1 /quad/lidar/down/points/header
rostopic echo -n 1 /quad/landing/camera_info
```

```bash
# 关闭前一场景后，在终端 A 启动跑道上的固定翼
python3 run.py plane --ros1 --no-px4 --world airport --rviz
```

```bash
# 同一场景的终端 B
python3 -m ros1.check plane
rostopic pub -1 /plane/gimbal/yaw_cmd std_msgs/Float64 'data: 0.35'
rostopic pub -1 /plane/gimbal/pitch_cmd std_msgs/Float64 'data: 0.5'
rostopic echo -n 1 /plane/gimbal/joint_states

# 回到前视
rostopic pub -1 /plane/gimbal/yaw_cmd std_msgs/Float64 'data: 0.0'
rostopic pub -1 /plane/gimbal/pitch_cmd std_msgs/Float64 'data: 0.0'
```

观察 RViz 云台图像随指令变化，按反馈中的 `gimbal_yaw` 和 `gimbal_pitch` 名称核对角度。偏航范围约 −2.094 至 +2.094 rad，俯仰范围 0 至 1.571 rad。Noetic 使用下列 ROS 1 接口，`tools/gimbal.py` 面向 Harmonic 的 Gazebo Transport。

| 设备 | 数据接口 | 说明 |
|---|---|---|
| 四旋翼 | `/quad/lidar/up/points`、`/quad/lidar/down/points` | 上下两个独立点云，sensor_msgs/PointCloud2 |
| 下视相机 | `/quad/landing/image`、`/quad/landing/camera_info` | RGB 和相机内参 |
| 固定翼云台 | `/plane/gimbal/image`、`/plane/gimbal/camera_info`、`/plane/gimbal/joint_states` | 机鼻前视，偏航正向向左，俯仰正向向下。输入均为弧度，俯仰 0 为水平 |
| 车顶降落板 | `/quad/landing/visible`、`marker_id`、`corners`、`center_px`、`pose`、`pose_valid`、`qr` | 均在 `/quad/landing/` 下。仅 `pose_valid=true` 时使用相机光学系相对位姿 |

### 不起飞也能验证降落板识别

```bash
# 终端 A，两个模型固定在原位。镜头距车顶板 1 m，不需要 PX4
python3 run.py dock --ros1 --start check --pad-distance 1 --qr --rviz
```

```bash
# 终端 B
rostopic echo -n 1 /quad/landing/visible
rostopic echo -n 1 /quad/landing/marker_id
rostopic echo -n 1 /quad/landing/pose_valid
# 检查有效后再读位姿
rostopic echo -n 1 /quad/landing/pose
```

`check` 模式关闭车控和车载传感器，四旋翼仍提供下视相机和上下点云。把镜头距离改成 `--pad-distance 0.2` 重启，可以对比近距离小码和远距离大码。`visible` 用于判断是否看到标记，使用姿态时还需检查 `pose_valid`、消息新鲜度和相机光学坐标系。应用程序不能仅凭一次历史有效值持续使用旧位姿。详见[降落板几何与有效性](LANDING.md)。

`--qr` 启用 [双尺度识别器](../ros1/pad_reader.py)。外码 ID 31，内码 ID 0。ID 0 是有效的小码，未检测到目标时 ID 为 −1。仅发布观测，不自动起飞或降落。检查系统 OpenCV 可执行 `python3 -c "import cv2; print(cv2.__version__, hasattr(cv2, 'aruco'))"`。如果缺少 aruco，需补齐与 Python 3.8、系统 NumPy 兼容的 OpenCV contrib。未启动识别器时也可另开终端执行 `python3 -m ros1.pad_reader`，不要同时开两个。

### 使用 PX4 SITL 飞行

推荐用已有的 PX4 v1.15 系列 Classic 源码树，例如 v1.15.4，含对应子模块、SITL 编译依赖和 Gazebo Classic 插件。以下假定源码位于 `$HOME/PX4-Autopilot`。通过 `make -C` 指定 PX4 工程目录，`DONT_RUN=1` 只构建。若原来只有新 Gazebo 的 `gz_x500` 构建，需另建 Classic 目标。

启动器依次采用 `--px4`、环境变量 `PX4_HOME`、`~/PX4-Autopilot`。同时保留多套 PX4 时，用 `--px4` 明确指定 Classic 源码根目录。[ROS 2 安装助手](PX4_SETUP.md) 不构建这里的 Classic 插件。`--ros1` 不能与 `--ros`、`--dds` 或 `--gazebo-only` 同用。

```bash
# 从工程根目录调用 PX4 的 Makefile
DONT_RUN=1 make -C "$HOME/PX4-Autopilot" px4_sitl_default gazebo-classic
DONT_RUN=1 make -C "$HOME/PX4-Autopilot" px4_sitl_default gazebo-classic_plane
```

在青岚工程根目录按需选择一个命令。程序会从本地 PX4 读取 iris 或 plane 的 Classic 机型和 MAVLink 配置，检查可执行文件、启动脚本、机型和插件。缺少依赖时直接报错。

| 使用方式 | 终端 A 启动命令 |
|---|---|
| 四旋翼 | `python3 run.py quad --ros1 --px4 "$HOME/PX4-Autopilot" --world aerial` |
| 固定翼 | `python3 run.py plane --ros1 --px4 "$HOME/PX4-Autopilot" --world airport` |
| 四旋翼停在车旁，开启识别 | `python3 run.py dock --ros1 --start beside --px4 "$HOME/PX4-Autopilot" --qr` |
| 四旋翼停在车顶，开启识别 | `python3 run.py dock --ros1 --start pad --px4 "$HOME/PX4-Autopilot" --qr` |

- `beside` 把四旋翼放在车旁，`pad` 放在车顶。`--no-px4` 可以只看被动物理、感知和车控，飞行器不会自主悬停。`check` 固定两机并禁用车控。
- 飞行动力和控制通道基于本地 PX4 Classic 的 iris 或 plane，载荷、外形、碰撞与安装位姿来自青岚。与原 Harmonic 机型的质量和飞行响应可能不同。验收时单独确认舵面、转速、传感器、姿态和空速响应。
- 本工程启动的 SITL 使用[独立仿真配置](../config/flight.toml)。四旋翼水平速度上限 20 m/s，固定翼校准空速上限 60 m/s。启动脚本加载机型后再核对参数。已有 MAVROS 连接状态和参数回读都不能代替实际速度测量，Harmonic 的静推估算也不能直接套用到 Classic。
- Gazebo 与单机 SITL 实例 0 使用 TCP 4560。首次验证请在 QGroundControl 中检查心跳与传感器，保持未解锁。需要飞控话题时可用 `python3 run.py plane --ros1 --mavros`，通过独立的 UDP 链路连接飞控。已有外部 MAVROS 时省略 `--mavros`。启动器不会发飞行指令。详见 [MAVROS 安装、端口与实机复用](PX4_MAVROS.md)。
- `python3 -m ros1.check plane` 和 `python3 -m ros1.check quad` 检查仿真位姿、时钟、动态 TF 及机载观测，不检查 MAVROS 或降落板识别结果。验收程序不接受 `dock` 参数。车机联合时按上文话题分开检查车辆、四旋翼和识别结果。飞控连接另看 `rostopic echo -n 1 /mavros/state` 中的 `connected`，再核对 `rostopic hz /mavros/local_position/pose`。
- 只在仿真环境使用本指南。避免在同一 ROS Master 上同时接入实体车、实体飞控或重复的控制节点。

## 6. 录包回放、场景导出与故障定位

### 只记录需要的观测

以默认 `rover` 为例。仿真运行后，另开终端 B 加载环境，只录制位姿、TF 和激光。若想观察运动，在终端 C 用键盘低速试车。录制结束按 Ctrl+C，等待写盘完成。示例使用单独的新目录，不覆盖已有记录。

```bash
BAG_DIR="$(mktemp -d "$HOME/qinglan-XXXXXXXX")"
BAG="$BAG_DIR/rover.bag"
echo "$BAG"
rosbag record -O "$BAG" /tf /tf_static /rover/odom /rover/map_pose /rover/lidar/top/scan
```

保留终端 B，在同一个终端运行 `rosbag info "$BAG"`，核对持续时间、消息数、话题和类型。若需要相机数据，可在录制时加入 `/rover/camera/front/image` 和 `/rover/camera/front/camera_info`。录制点云和深度图前先用 `rostopic bw /rover/camera/front/points` 测量带宽，再按时长估计磁盘需求。当前示例没有记录控制输入，也没有记录原始 `/clock`。

### 在独立 ROS Master 中回放

退出键盘并关闭仿真。回放只运行查看和离线算法，不接实体设备或执行器。选用本机空闲端口，例如 11321。以下三个终端均先加载 Noetic 和同一工作区，且各自设置相同的 `ROS_MASTER_URI`。

```bash
# 终端 A，新建回放专用的 Master
export ROS_MASTER_URI=http://127.0.0.1:11321
roscore -p 11321
```

```bash
# 终端 B，沿用录制时的 BAG 变量。新终端则把 BAG 设置成刚才输出的完整路径
export ROS_MASTER_URI=http://127.0.0.1:11321
rosparam set /use_sim_time true
```

```bash
# 终端 C，启动只读订阅。也可启动 rviz，手动添加 TF、LaserScan 及 Pose
export ROS_MASTER_URI=http://127.0.0.1:11321
rostopic echo /rover/map_pose
```

```bash
# 回到终端 B，按记录时间生成一个回放时钟
rosbag play --clock "$BAG"
```

在终端 C 应能看到记录的位姿和时间戳再次出现。回放前先开监听端，尤其是需要接收 `/tf_static` 的算法。若换成已经含 `/clock` 的旧包，使用原时钟时去掉 `--clock`，先用 `rosbag info` 确保不会回放历史控制命令。测试完关闭这组终端，重新开终端运行在线仿真，避免沿用回放用的 Master 地址。

### 只生成场景，检查后再手工启动

```bash
# 在 Noetic 机器上运行，从工程根目录导出。启动文件引用本机绝对路径
python3 run.py rover --ros1 --world bench --rviz --generate-only output/noetic_rover
gz sdf -k output/noetic_rover/sim.world
```

若检查通过，在已编译插件且加载工作区的终端手工启动。

```bash
roslaunch output/noetic_rover/classic.launch
```

```bash
# 只运行 Classic 的离线测试，兼容系统 Python 3.8
python3 -m unittest discover -s tests -p 'test_classic*.py'
```

直接运行导出的 `classic.launch` 使用常规 roslaunch 流程。需要上电、复位和现场恢复操作时，请用 `run.py --ros1` 统一入口。动态导出的 `lifecycle.json` 记录启动计划。

导出目录包含 `sim.world`、`classic.launch`、`coordinates.json`，动态地面模型另有 `devices.json`，单机和联合模式还生成 `sensors.rviz`。`--generate-only` 不启动 ROS 或 Gazebo。单独的 `gz sdf -k` 需要本机安装 Classic 命令行工具。跨电脑移动工程后请在新路径重新生成。正常启动使用临时目录，关闭后自动清理。全库重建工具 `workspace.py` 需要 Python 3.11+，Noetic 日常运行无需重建全库。

未构建 PX4 时，飞行器可加 `--no-px4` 导出载荷，或用 `dock --start check` 导出静态验码场景。导出启用飞控的模型时仍会检查本地 PX4 构建产物。离线单元测试使用简化的 PX4 模型与包查询替身，无需编译 PX4。具体范围见 [MAVROS 离线检查](PX4_MAVROS.md)。

### 从现象定位问题

| 现象 | 先检查 |
|---|---|
| 找不到 qinglan_classic | 是否加载正确的 `devel/setup.bash`，`rospack find qinglan_classic` 是否指向独立工作区里的包 |
| 缺少插件或场景有模型但无话题 | `ls "$HOME/qinglan_noetic_ws/devel/lib"/libqinglan_*.so` 应列出 drive 和 ray。检查 gzserver 的插件报错。请从 roslaunch 启动，确保 ROS API 插件已加载 |
| 报 `tomllib`、`tomli` 或 `rospy` 缺失 | 用 `/usr/bin/python3` 检查依赖。默认 Python 3.8 需要 tomli，先加载 Noetic 环境 |
| 相机没有图像 | 先看 `rostopic hz /rover/camera/front/image`，再检查 OGRE、显示服务与 GPU。CPU 雷达有数据不能证明相机正常 |
| 车辆不走 | 先运行 `python3 tools/lifecycle.py car status --backend classic` 确认上电且正在运行，`car` 换成实际入口名。检查 `/clock`、`/rover/cmd_vel` 或 `/car/cmd_vel` 的发布者和订阅者。阿克曼车辆另检查对应的 `odom`。`fleet` 和 `dock --start check` 禁用车控 |
| 慢或传感器超时 | 换 `starter` 或 `bench` 场景，关闭不需要的 RViz 图层或传感器，再调整 `ros1.check --timeout` |
| RViz 没有图像或地图 | 地面图像默认关闭。确认 Displays 勾选正确话题及 Fixed Frame 存在。`map` 是坐标系名，启动器不会自动发布 `/map` 栅格 |
| 报缺少关节 TF 或姿态不变 | 确认加载的是新编译插件，`/humanoid/joint_states` 时间戳在递增，名称和角度在 `--list` 范围内，检查是否暂停或已跌倒 |
| 录包后在线节点收不到数据 | 在各终端检查 `echo "$ROS_MASTER_URI"` 和 `rostopic info /clock`，同一任务应共用一个 Master 和一个时钟源 |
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

[ROS 1 命令速查](https://download.ros.org/downloads/ROScheatsheet.pdf) · [rosbag 录制选项](https://github.com/ros/ros_comm/blob/noetic-devel/tools/rosbag/src/record.cpp) · [ROS Master 端口](https://mirrors.osuosl.org/pub/ros/ros_wiki_mirror/roscore.html) · [Gazebo Classic 与 SDF 版本](https://sdformat.org/tutorials/developers/roadmap/1.7/) · [Noetic 的 empty_world.launch](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/noetic-devel/gazebo_ros/launch/empty_world.launch) · [PX4 Classic 仿真](https://docs.px4.io/v1.15/en/sim_gazebo_classic/) · [PX4 ROS 1 接入](https://docs.px4.io/v1.15/en/simulation/ros_interface)
