# 青岚 · Gazebo 与 Isaac Sim 双平台仿真

> [双版本使用手册](ROS_USAGE.html) · [ROS 1 Noetic](ROS1.md) · [ROS 2 Humble / Jazzy](ROS2.md) · [算法接入](ROS_DEVELOPMENT.md)
>
> 本页的 ROS 2 示例适用于 Harmonic 或 Isaac Sim。Classic 请按 ROS 1 手册使用 `--ros1`。

[工作空间首页](../README.md) · [离线总览](../青岚仿真指南.html) ·　[双平台运行指南](DUAL_SIM.md) · [越野与洞穴交互地图](previews/Terrain_3D.html) · [单文件 USD 试验区](../isaac/Qinglan_Highlands.usda)

![越野区实景几何、洞穴入口和洞内剖面](images/Terrain_View.jpg)

现在可在两个平台使用相同的地图、模型尺寸、传感器外参、四轮控制算法和 ROS 2 话题。Isaac Sim 入口为 `run_isaac.py`。六款地面模型采用 PhysX，飞行器由 Gazebo 和 PX4 解算后同步到 Isaac Sim。下面原有的 `run.py` 命令用于 Gazebo。

## 已有载具

![八款模型的 SDF 外观与传感器](images/Fleet_Eight.jpg)

[轿车、越野车、人形机器人和机器狗的配置与使用方法](EMBODIED.md)包含 ROS 1、ROS 2、关节限位和姿态示例。

统一入口 `run.py` 负责装配八款模型。可使用单车、单机和车机联合场景，切换前先退出上一个实例。`python3 run.py fleet` 在完整地图中央静态陈列全部八款模型，便于比较真实尺寸。**双击 [Fleet_3D.html](previews/Fleet_3D.html)** 可在本地浏览器检查外观、刚体、碰撞体和传感器位置。网页不运行飞控或物理引擎。

| 入口 | 模型 | 控制方式 | 默认地图和位置，单位 m |
|---|---|---|---|
| `rover` | [qinglan_rover](../models/qinglan_rover/model.sdf) | [双轮差速驱动](ROVER.md)，接收 `/rover/cmd_vel` | `bench` 标定场，(0, 0, 0.015) |
| `car` | [ql_car](../models/ql_car/model.sdf) | 自编 ROS 2 阿克曼控制器，前轮转向，双后轮独立驱动 | `lab` 试验场，(20, 78, 0.015) |
| `sedan` | [ql_sedan](../models/ql_sedan/model.sdf) | 后轮驱动，阿克曼转向 | `starter`，(0, 0, 0.015) |
| `offroad` | [ql_offroad](../models/ql_offroad/model.sdf) | 高底盘，阿克曼转向 | `starter`，(0, 0, 0.015) |
| `humanoid` | [ql_humanoid](../models/ql_humanoid/model.sdf) | 26 关节位置伺服 | `starter`，(0, 0, 0.895) |
| `quadruped` | [ql_quadruped](../models/ql_quadruped/model.sdf) | 12 关节位置伺服 | `starter`，(0, 0, 0.475) |
| `quad` | [ql_quad](../models/ql_quad/model.sdf) | PX4 SITL，4001，X500 配置 | `aerial` 穿越场 H 点，(24, 72, 0.312) |
| `plane` | [ql_plane](../models/ql_plane/model.sdf) | PX4 SITL，4003，RC Cessna 配置 | `airport` 跑道中心线，(−480, 0, 0.197) |

各自单独启动时初始朝向均为世界 +X。模型的尺寸、惯量和控制参数属于仿真设计值。四款车、四旋翼和固定翼的速度设定值与实测验收见[运动约束说明](MOTION.md)。双轮车独立安装时可用 `QINGLAN_WORLDS_DIR` 重新指定地图目录。模型不依赖 Fuel 资源。

## 车顶降落、上下测距与机鼻云台

### 车顶起降板与联合场景

[起降板](../fleet/pad.py) 与四轮车刚性连接。板面 0.800 × 0.800 m，平地名义高度 0.800 m。中心在车体系 (0.360, 0, 0.800) m，橙色箭头指向车头。2.4 kg 的板和支架已计入质量、重心与惯量。光滑碰撞面覆盖整块平台，黑白格只参与成像。四旋翼对齐车头、中心对准码面时，桨盘扫掠范围沿车身各边约留 86 mm。这是几何余量，带偏航、倾斜或横向偏移时需重新核算。

车顶完全留给降落板。两部激光雷达分别装在左前角和右后角，水平扫描高度 0.510 m。支柱下端在 0.610 m，板底在 0.772 m，支柱和平台均高于扫描面。规划和通道检查仍需采用含平台的 0.800 m 车宽。起降板不带吸附和锁扣，车机之间依靠接触与摩擦。

[车顶标记正视图](images/Pad_Render.png) 使用两枚同心、同方向的 `DICT_6X6_50` ArUco。ID 31 边长 560 mm，中心 ID 0 边长 64 mm。两码外黑边各为对应的量测边界，顶边均朝车头。保留 `QL-PAD-01` 作为逻辑平台名。`--qr` 是 `--pad-reader` 的兼容别名。详见 [降落标定与话题说明](LANDING.md)。

```bash
source /opt/ros/jazzy/setup.bash
python3 tools/check_pad.py
python3 run.py dock --start check --pad-distance 1.0 --pad-reader
```

另开终端加载同一 ROS 2 环境后执行 `python3 tools/verify_native.py --payload check`。可用 `--pad-distance 0.2` 验证外码出画时的小码测量。

| 启动命令 | 初始状态 | 控制与数据 |
|---|---|---|
| `python3 run.py dock --start check --qr` | 相机固定在平台上方 1 m，车辆和四旋翼静止 | 标定，桥接四旋翼载荷并估计平台位姿 |
| `python3 run.py dock --start beside --qr` | 四旋翼在平台中心左侧 2 m 的地面 | 车控、PX4、上下点云、下视相机与验码 |
| `python3 run.py dock` | 四旋翼滑橇初始距平台 6 mm，在重力下接触 | 车控、PX4 和传感器桥接，按需追加 `--qr` |
| `python3 run.py quad --ros` | 四旋翼在穿越场 | PX4 与四旋翼传感器桥接 |
| `python3 run.py plane --ros` | 固定翼在机场 | PX4、机鼻视频和云台双向接口 |

联合场景支持 `--world qinglan`，`--spawn` 指定车辆后轴中点在地上的投影和车头朝向，四旋翼初始位置随车旋转。联合场景默认使用 `lab`，实飞模式需要 PX4 和 ROS 2。仅打开 Gazebo 时可直接载入 [停机场景](../worlds/demo_dock.sdf) 或 [静态验码场景](../worlds/demo_pad_check.sdf)。每次启动一个世界，所有实例默认共享话题名称。

### 四旋翼上下两部激光雷达

[四旋翼模型](../fleet/quad.py) 在机顶和机腹各配置一部三维激光雷达。两者均为 145 × 25 束、水平 72° × 垂直 48°、量程 0.035～30 m、20 Hz。下视 RGB 相机为 960 × 720、20 Hz、水平 88°。以下坐标均为相对机体原点的米制 FLU 坐标，X 前 Y 左 Z 上。载荷质量计入既有机身质量预算。使用 `--ros` 或 `--qr` 启动桥接，飞控的 PX4 接口与载荷桥接互相独立。

| 设备 | 安装点与方向 | ROS 2 话题和类型 |
|---|---|---|
| 上视雷达 | (0.041, 0, 0.118)，沿 +Z | `/quad/lidar/up/points` · PointCloud2 |
| 下视雷达 | (−0.062, 0, −0.148)，沿 −Z | `/quad/lidar/down/points` · PointCloud2 |
| 下视相机 | (0, 0, −0.148)，沿 −Z，画面上方为机头 | `/quad/landing/image` · Image，`/quad/landing/camera_info` · CameraInfo |
| 可选识别器 | [read_pad.py](../tools/read_pad.py)，使用 `--pad-reader` | `/quad/landing/marker_id` · Int32，`/quad/landing/pose` · PoseStamped，`/quad/landing/pose_valid` · Bool，另保留原状态和角点话题 |

点云在各自传感器系中，+X 为雷达中心束。上、下视安装俯仰角分别为 −90° 和 +90°。Gazebo 的原始扫描分别在 `/quad/lidar/up` 和 `/quad/lidar/down`。ROS 2 桥接三维点云，订阅时建议选 Sensor Data QoS。两部雷达暴露给感知程序，未自动注入 PX4 的高度估计或避障功能。

相机系位置单位为米，X 向右、Y 向下、Z 沿光轴向前。ID 0 是有效小码，−1 表示未检测到。`pose_valid=false` 或测量过期时丢弃上一帧。识别节点仅输出观测，不向 PX4 发送降落指令。

### 固定翼前轮前方的双轴云台

[固定翼模型](../fleet/plane.py) 的独立偏航关节和俯仰关节带动实体相机。镜头零位在机体系 (0.206, 0, −0.120) m。前轮最前沿的 X 为 0.160 m，镜头比它向前 46 mm。两轴归零时光轴沿机体 +X，偏航向左为正，范围 ±120°。俯仰由水平 0° 至正下方 90°，向下为正。命令为机体相对角，最大转速分别为 120°/s 和 90°/s。相机输出 1280 × 720 RGB，30 Hz，水平视场 75°。云台使用独立的 Gazebo 关节位置控制器和命令话题，不占用 PX4 的飞行舵面通道。两轴角度相对机身，未做惯性增稳，飞机俯仰时无法自动保持地平线。

按模型的水平零位检查，画面上缘低于桨叶完整旋转包络，余量约 2.5 mm。相机朝向侧后方时，机体或起落架仍可能入画。云台全行程的平地离地间隙约 10 mm，适合平整跑道。查看 [三维图册](previews/Fleet_3D.html) 的“机鼻侧视”可对照镜头光轴和桨叶扫掠区域。

**图形控制。** 在两个终端分别加载同一 ROS 2 环境。第一个终端运行 `python3 run.py plane --ros`。第二个终端运行 `python3 tools/gimbal_view.py`。实时窗口使用支持图形显示的 OpenCV，拖动两条滑杆调节角度，水平条 120 为正前方，越大越向左。R 回正，V 正下视，Esc 退出。状态栏显示关节反馈，`nan` 表示尚无反馈。离线网页的滑杆仅用于几何预览。

**命令行控制。** [gimbal.py](../tools/gimbal.py) 使用 Gazebo Transport，无需 ROS 2。可先用 `python3 run.py plane --gazebo-only` 做地面检查，再在相同 Gazebo 环境执行以下命令。脚本参数采用度，只修改指定轴，越界会拒绝。

```bash
python3 tools/gimbal.py --yaw 0 --pitch 0    # 回正，沿机体水平前视
python3 tools/gimbal.py --yaw 30 --pitch 45  # 左转 30° 并下俯 45°
python3 tools/gimbal.py --pitch 90           # 下视并保留当前偏航
gz topic -e -t /plane/gimbal/joint_states -n 1
```

| ROS 2 话题 | 类型 | 含义 |
|---|---|---|
| `/plane/gimbal/yaw_cmd` | std_msgs/msg/Float64 | 偏航指令，弧度 |
| `/plane/gimbal/pitch_cmd` | std_msgs/msg/Float64 | 俯仰指令，弧度 |
| `/plane/gimbal/joint_states` | sensor_msgs/msg/JointState | 实际关节位置，按 gimbal_yaw、gimbal_pitch 名称读取 |
| `/plane/gimbal/image` | sensor_msgs/msg/Image | 光学系 plane_gimbal_optical 的彩色图像 |
| `/plane/gimbal/camera_info` | sensor_msgs/msg/CameraInfo | 相机内参 |

使用 `--ros` 后可用 `python3 tools/verify_native.py --payload plane` 或 `--payload quad` 检查载荷数据。检查工具仅订阅，不会向模型发控制指令。

## 1　第一次运行

下方示例使用 Ubuntu 24.04、系统 Python 3.12、ROS 2 Jazzy 与 Gazebo Harmonic（gz-sim 8）。Ubuntu 22.04 使用 Humble、系统 Python 3.10、`python3-tomli` 和 `ros-humble-ros-gzharmonic`，依赖及环境加载见 [ROS 2 手册](ROS2.md)。飞行器使用本机编译的 PX4 SITL，按 PX4 v1.16 的 Gazebo 机型编号配置。另需本机有图形环境或可用的离屏渲染驱动。下方命令均在工程根目录执行。

### 双轮差速车

在配置好 ROS 2 和 Gazebo 的终端执行 `python3 run.py rover --world bench`，另一个 ROS 2 终端执行 `python3 tools/keyboard.py rover --speed 0.3 --radius 1`。J 和 L 用于原地转向。具体传感器、话题表和标定说明见 [双轮差速车](ROVER.md)。在同一场地换车时，将前一条命令中的 `rover` 换成 `car`，控制命令用 `python3 tools/keyboard.py car`。

### 四轮车

已配置 ROS 2 Jazzy 软件源的系统可用以下命令补齐运行依赖。若已有相应软件包可直接加载 ROS 环境。

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-tf2-ros ros-jazzy-tf2-ros-py ros-jazzy-rclpy python3-numpy
source /opt/ros/jazzy/setup.bash
python3 run.py car
```

新开终端进入同一目录，用键盘低速试车。默认出生位置前方是 1.20 m 宽的窄门。

```bash
source /opt/ros/jazzy/setup.bash
python3 tools/keyboard.py --speed 0.8 --radius 3
```

按住 W 直行，Q、E 分别向左和向右前进。S 倒车，A、D 保持前轮左偏或右偏倒车。空格发送零速，X 退出。终端按键靠系统重复输入，末次按键 0.30 s 后开始发零速。退出后可从自己的 ROS 节点发指令。同一时刻只保留一个指令来源。

```bash
ros2 topic pub -r 10 /car/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.8}, angular: {z: 0.0}}'
# Ctrl+C 停止连续发布，控制器会在指令超时后归零
ros2 topic echo /car/odom --once --qos-reliability best_effort
ros2 topic hz /car/lidar/front/scan
ros2 topic hz /car/lidar/rear/scan
ros2 topic hz /car/lidar/top/scan      # ROS 2 合并结果
python3 tools/verify_native.py --payload car
ros2 topic echo /car/radar/front/detections --once --no-arr
```

### 四旋翼与固定翼

工程提供[独立安装助手](PX4_SETUP.md)，下载和构建在工程外完成。使用助手时先加载生成的 `setup.bash`，再执行 `python3 run.py quad --ros --dds` 或 `python3 run.py plane --ros --dds`。已有外部 Agent 时去掉 `--dds`。ROS 1 的 Classic 机型按 [MAVROS 指南](PX4_MAVROS.md) 单独准备。

**手动编译方式**适用于已有源码的用户。按 [PX4 开发环境说明](https://docs.px4.io/v1.16/en/dev_setup/dev_env_linux_ubuntu.html) 准备好支持 Gazebo 的环境和带子模块的 PX4 源码。首次构建时执行下列命令。已有构建时只需指定路径。

```bash
export PX4_HOME="$HOME/PX4-Autopilot"
make -C "$PX4_HOME" px4_sitl
python3 run.py quad --px4 "$PX4_HOME"
```

退出四旋翼仿真后启动固定翼。

```bash
python3 run.py plane --px4 "$PX4_HOME"
```

[run.py](../run.py) 先将自建模型载入地图，等到 Gazebo 广告 IMU、卫星定位和气压计话题，再启动本地 `build/px4_sitl_default/bin/px4`。命令行保留 PX4 控制台。可在出现的 `pxh>` 提示符检查 `commander status`、`listener vehicle_attitude` 和 `listener vehicle_local_position`。用 QGroundControl 连接仿真飞控并确认机型、估计状态和健康检查。启动器不会自动解锁、滑跑或起飞。检查完成可以在 PX4 控制台执行 `shutdown`，也可在原终端按 Ctrl+C 关闭本次仿真。

启动时使用 `PX4_GZ_STANDALONE=1`、`PX4_SIMULATOR=gz` 和实际 SDF 世界名 `PX4_GZ_WORLD`。机型由 `PX4_SYS_AUTOSTART` 选择，`PX4_GZ_MODEL_NAME` 绑定已存在的同名模型。启动器在子进程里清除旧的生成模型变量，避免重复生成。无需手动再启动 `make px4_sitl gz_x500` 或 `make px4_sitl gz_rc_cessna`。飞行器通过 PX4 自带的 gz_bridge 通信，飞行控制本身不依赖 ROS 2。需要 ROS 2 飞控话题时可加 `--dds`，详见[共用算法指南](PX4_IO.md)。

### 只检查模型

如果只想打开场景，可选一条命令。裸开场景没有车辆控制节点，也没有 PX4 接管。

```bash
export GZ_SIM_RESOURCE_PATH="$PWD/worlds:$PWD/models:${GZ_SIM_RESOURCE_PATH:-}"
gz sim -r worlds/demo_car.sdf
gz sim -r worlds/demo_quad.sdf
gz sim -r worlds/demo_plane.sdf
```

## 2　四轮车控制原理

车身带默认传感器的可见包络约为 1.229 × 0.800 × 0.799 m，含起降板的质量合计 40.4 kg。后轴中心在地面上的投影为模型原点。X 向前，Y 向左，Z 向上。前轮各有一个转向关节和一个被动滚动关节，后轮各有一个驱动关节。

| 阶段 | 实现与接口 |
|---|---|
| 速度指令 | [drive_node.py](../fleet/drive_node.py) 订阅 `/car/cmd_vel`，读取 Twist 的 `linear.x` 和 `angular.z` |
| 速度反馈 | Harmonic 以目标 50 Hz 从 OdometryPublisher 数据计算局部 `/car/odom`，提供车体系纵向速度和横摆角速度。数据由仿真位姿估计，未模拟编码器漂移 |
| 自编算法 | [controller.py](../fleet/controller.py) 根据加减速限制、前馈、车速 PI、横摆误差比例修正和转角速率限制计算四路目标 |
| 关节执行 | ROS 2 Float64 经 ros_gz_bridge 转为 Gazebo Double，转向使用 JointPositionController，后轮使用 JointController。两类插件只负责执行关节目标 |
| 超时保护 | 默认速度命令间隔达到 0.50 s 或里程计中断达到 0.40 s 后，清除积分并发零目标。超时依赖控制进程和桥接仍可运行 |

给定后轴中心速度 v 和横摆角速度 ω，先计算曲率 κ = ω/v。轴距 L = 0.720 m，轮距 B = 0.560 m，轮胎半径 r = 0.145 m。设 a = 1 − κB/2，b = 1 + κB/2。经限幅和反馈修正后的曲率、速度分别代入下式。

| 执行量 | 计算式 | ROS 2 话题 |
|---|---|---|
| 左前转角 | atan2(Lκ, a) | `/car/actuator/steer_left` |
| 右前转角 | atan2(Lκ, b) | `/car/actuator/steer_right` |
| 左后轮角速度 | va/r | `/car/actuator/wheel_rl` |
| 右后轮角速度 | vb/r | `/car/actuator/wheel_rr` |

以 1 m/s 和 0.4 rad/s 稳态左转、反馈误差为零时，左前轮约 0.314 rad，右前轮约 0.253 rad，左右后轮分别约 6.124 和 7.669 rad/s。内轮转角更大、后轮转得更慢。机械限位 ±0.60 rad，算法给内轮预留 0.02 rad 裕度，对应后轴中心最小几何转弯半径约 1.379 m。规划时还需计入车头外摆和障碍物间隙。车辆无法原地旋转，倒车先减速过零。

巡检车前进 / 倒车上限为 30 / 3 m/s，横摆请求上限为 1.5 rad/s，单轮转速限值为 220 rad/s。受 3 m/s² 侧向加速度约束，30 m/s 时横摆角速度最多为 0.10 rad/s。正常加速和减速分别限制在 1.35 和 2.20 m/s²。PI 依据递增的仿真时间更新，超时按单调墙钟判断。底层轮速为理想速度接口，未建模电机电流、驱动器延时和轮胎侧偏曲线。此处实现车辆底盘控制，路径规划和自主避障可从上层接入。

## 3　传感器数量、位置与话题

`/car/odom` 默认在上电时建立零起点，`/car/map_pose` 仍保留全图位置。局部原点可在[仿真控制面板](LIFECYCLE.md)单独重设。编辑 [config/car.toml](../config/car.toml) 后重新启动。复制或删去 `[[sensors]]` 段即可增减数量，也可以写 `enabled = false` 暂停单个设备。每个设备需要独立的 `name` 和 `topic`，安装坐标 `xyz` 用米，`rpy_deg` 用度。相对车体的正俯仰向下，正偏航向左。传感器外观、测量、静态 TF 和桥接配置一起更新。调整位置后需检查车体遮挡。传感器计入原车体的等效质量。两角的激光雷达外壳已加入碰撞几何。

| 默认设备 | 数量与频率 | ROS 2 输出 |
|---|---|---|
| 左前 270° 激光雷达 | 10 Hz，541 束 | `/car/lidar/front/scan` 和 `/car/lidar/front/points` |
| 右后 270° 激光雷达 | 10 Hz，541 束 | `/car/lidar/rear/scan` 和 `/car/lidar/rear/points` |
| ROS 2 合并输出 | 同时间戳配对后发布 | `/car/lidar/top/scan` 为 LaserScan，`/car/lidar/top/points` 为 PointCloud2 |
| 前后毫米波检测近似 | 2 × 12 Hz | `/car/radar/front/detections`、`/car/radar/rear/detections`，均为 PointCloud2，原始射线点云后缀为 `/raw` |
| 前视 RGB-D | 1 × 15 Hz，640 × 480 | `/car/camera/front/` 下有 `image`、`depth_image`、`camera_info`、`points` |
| 基座 IMU | 100 Hz | `/car/imu`，`sensor_msgs/msg/Imu`，坐标系 `base_link`。不通过 `[[sensors]]` 增删 |
| 时间与坐标 | 仿真时间 | `/clock`、`/tf`、`/tf_static` |

**激光雷达和车身的关系。** 左前雷达的车体系坐标为 (0.872, 0.331, 0.510) m，偏航 +45°。右后雷达为 (−0.152, −0.331, 0.510) m，偏航 −135°。两部的 90° 非扫描扇区均朝向车身，角度采样间距 0.5°，各自量程 0.12～30 m。默认水平扫描共 1,082 束，离线射线检查未发现车体、平台或停放的四旋翼遮挡。两部雷达能覆盖全部方位，但各自有最小量程，且离地 0.510 m 的单线扫描无法发现低于该面的矮障碍。可在图册中打开“雷达视野”。

**原话题兼容。** [scan_merge.py](../fleet/scan_merge.py) 将两份原始扫描的有效端点变换到与车身同向的虚拟帧 `lidar_top`，其原点现为 (0.360, 0, 0.510) m。旧程序若曾硬编码车顶雷达的高度，请改用 TF。合并点云保留有效端点的 XYZ，合并扫描分为 720 格，每格取最近端点，空格用正无穷标记，不插值。**建图时要用两份原始扫描及各自的 TF 做射线清空**，合并后的空格和从虚拟原点到端点的连线都不能直接视为空闲区域。

兼容输出由运行中的 ROS 2 感知节点提供。只有 `lidar_front` 与 `lidar_rear` 均为同高度、水平、同频的单线雷达，且虚拟帧和话题没有被占用时才启用。仅匹配仿真时间戳完全相同的两帧。两路不同步时仍能订阅各自的原始扫描，兼容话题可能没有消息。

[radar.py](../fleet/radar.py) 对 GPU 射线结果施加距离和角度量化、噪声、简化信噪比门限与帧间关联。字段依次为 x、y、z、range、azimuth、elevation、radial_velocity、snr。相对径向速度正值表示远离，无法唯一关联时为 NaN。模型适用于检测、跟踪和融合接口验证，未仿真射频传播、真实多普勒、多径和材料反射。相机点云按深度图和内参反投影，使用右、下、前的光学坐标系，有订阅者时才计算。

## 4　PX4 的控制链路

Gazebo 生成姿态与传感器测量，PX4 SITL 进行状态估计、飞行控制与执行器分配。Gazebo 的电机和舵机插件执行输出，再由物理引擎更新状态。两款飞行器使用独立的参数化机身与关节，接口和部分动力学参数参考对应 PX4 示例。

| 项目 | 四旋翼 | 固定翼 |
|---|---|---|
| 质量和尺寸 | 2.064 kg，对角电机中心距 0.492 m，旋转桨盘整体横向包络约 0.627 m | 1.712 kg，翼展 1.003 m，机长约 0.782 m |
| 传感器 | IMU、气压计、磁力计、GNSS、上下雷达和下视相机 | IMU、气压计、磁力计、GNSS、云台相机和空速计。PX4 实际空速来源由本机版本与机型参数决定 |
| 电机话题 | `/ql_quad/command/motor_speed` | `/ql_plane/command/motor_speed` |
| 执行器分配 | 从上方看，数组 0 右前逆时针、1 左后逆时针、2 左前顺时针、3 右后顺时针 | 电机 0 为前拉桨。`/model/ql_plane/servo_0` 至 `servo_5` 对应左副翼、右副翼、升降舵、方向舵、左襟翼、右襟翼 |
| 动力学 | 四个 MulticopterMotorModel，带一阶电机响应和滑橇接触 | 牵引电机、六组 LiftDrag、六个舵面关节、三轮起落架 |
| SITL 速度设定值上限 | 水平速度 20 m/s | 校准空速 60 m/s |
| 机动参考 | 水平加速度 5 m/s²，飞行倾角上限 45° | 定高类模式横滚设定值上限 40° |

工程按[飞行配置](../config/flight.toml)生成独立 SITL 启动脚本。Harmonic 固定翼采用 18 N 等效理想静推。Classic 继续从外部 PX4 加载动力学插件。运行 `python3 tools/check_airframe.py` 可查看 Harmonic 离线筛查的假设和结果。实机参数不受本地仿真配置影响。

Gazebo 世界坐标为 ENU，机体采用前、左、上。PX4 常用 NED 和前、右、下，飞控桥接负责相应变换。自行对比同原点的位置时，NED 坐标等于 ENU 的 (y, x, −z)，另外还要补偿两个局部原点之差。固定翼气动面积是参考模型的等效参数，机鼻相机随云台两轴运动。舵面方向、配平、起飞能力和闭环稳定性仍需在目标机联调。

## 5　地图、生成与验证

原有 2,400 × 1,800 m 地图的东边已接入 600 × 600 m 试验区。全图地面覆盖约 4.68 km²，边界为非矩形，共有全图和 16 个独立入口。坐标以米为单位，地理参考点用于 GNSS 仿真，建筑与道路布局为虚构场景。单车模式的双轮车在全图原点开始。四轮车、四旋翼及固定翼在全图中的起点相对各自默认场地分别平移 (−300, 0)、(−900, 0) 和 (−600, −600) m。独立分区会从自身原点重新计算经纬度。换用其他分区时请用 `--spawn X Y Z YAW_DEG` 指定无障碍位置，尤其需要给固定翼预留跑道。

```bash
python3 run.py car --world qinglan
python3 run.py car --world starter --spawn 0 0 0.015 0 --config config/car.toml
python3 run.py quad --world qinglan --overview
python3 run.py plane --generate-only output/plane
```

`--headless` 使用无 GUI 的 EGL 渲染。只运行模型可用 `--gazebo-only`。全图磁盘和显卡负荷较高，可增加 `--timeout 180` 延长飞行器启动等待时间。导出目录中的 `sim.sdf` 使用本机绝对网格路径，迁移电脑时请携带完整工程，并在目标机重新导出。预先生成的 `worlds/demo_*.sdf` 使用相对路径。

Gazebo 启动器会根据配置临时装配世界。以下命令从根目录重建并核对地图和八款模型。离线检查需要 Python 3.11 或更高版本和 NumPy。

```bash
python3 workspace.py build
python3 workspace.py check
```

离线测试包含车载双雷达扫描与合并、机鼻云台离地间隙和水平前视视场检查。从 SDF 几何和基准 PNG 分别还原两级标记，核验字典、位置与尺寸，核对双雷达方向、云台限位、车机组合位置与三种启动方式。还检查了模型导出一致性、质量惯量、几何间隙、地图文件、通道、传感器配置、转弯半径、倒车、停车保护和简化运动学响应。进程编排测试使用模拟进程，网页由实际 SDF 几何渲染。当前环境没有运行 Isaac Sim、OpenUSD 原生解析器、Gazebo、ROS 2、PX4 或 ROS 2 实时读码，尚无实测运动、飞行、视频、实景标记识别率和性能结果。

在安装好 Gazebo 的 Ubuntu 环境可先运行静态检查。启动一个示例后，在同一环境的新终端选择相应的实时检查。全图检查时追加 `--world qinglan`。

```bash
python3 tools/verify_native.py
python3 tools/verify_native.py --live car
python3 tools/verify_native.py --live quad
python3 tools/verify_native.py --live plane --timeout 20
```

实时检查只读话题。退出码 0 表示所选检查通过，1 表示存在未确认项，2 表示参数问题或缺少依赖。未解锁时某些版本不会发出执行器帧。检查未确认时先核对世界名、终端环境和 `GZ_PARTITION`，再对照 PX4 版本检查机型与舵机配置。无需为通过通信检查而解锁。

## 6　接口依据

- [PX4 v1.16 的 Gazebo 机型、启动变量与现有模型绑定](https://docs.px4.io/v1.16/en/sim_gazebo_gz/index)
- [PX4 X500 机体](https://github.com/PX4/PX4-gazebo-models/blob/main/models/x500_base/model.sdf) 与 [电机配置](https://github.com/PX4/PX4-gazebo-models/blob/main/models/x500/model.sdf)
- [RC Cessna 参考模型](https://github.com/PX4/PX4-gazebo-models/blob/947f75b2/models/rc_cessna/model.sdf) 与 [4003 机型参数](https://github.com/PX4/PX4-Autopilot/blob/d31c6923/ROMFS/px4fmu_common/init.d-posix/airframes/4003_gz_rc_cessna)
- [Gazebo Sim 8 关节位置控制](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1JointPositionController.html) 与 [ROS 2 Jazzy ros_gz_bridge](https://docs.ros.org/en/jazzy/p/ros_gz_bridge/)
