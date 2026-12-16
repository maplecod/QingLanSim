# 青岚 QL-02 · 可配置差速小车

> [双版本使用手册](ROS_USAGE.html) · [ROS 1 Noetic](ROS1.md) · [ROS 2 Humble / Jazzy](ROS2.md) · [算法接入](ROS_DEVELOPMENT.md)
>
> 本页的 ROS 2 示例适用于 Harmonic 或 Isaac Sim。Classic 请按 ROS 1 手册使用 `--ros1`。

默认配备 1 台 360° 单线激光雷达、前后各 1 台检测级毫米波雷达和 1 台前视 RGB-D 相机。车体、传感器外观、视场、外参、桥接和话题订阅均使用同一份配置。八款模型共用根目录 `worlds/` 下的 17 个静态场景，包含小车标定场 `bench`、带东区的全图 `qinglan`、山洞 `cave` 及越野场 `course`。

![默认安装位置](images/Rover_View.jpg)

## 1. 启动与订阅

以下安装示例使用 Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic 和系统 Python 3.12。先安装 Jazzy 并启用其 apt 源。Ubuntu 22.04 直接运行源码时使用 Humble、系统 Python 3.10、`python3-tomli` 和 [Harmonic 专用桥](ROS2.md)。独立包的 `setup.py` 与全库 `workspace.py` 要求 Python 3.11 或更高版本。除 colcon 构建外，以下命令从工程根目录执行。

```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install ros-jazzy-ros-gz ros-jazzy-tf2-ros-py ros-jazzy-rviz2 python3-numpy
python3 run.py rover
```

默认在 bench 标定场启动 Gazebo、ros_gz_bridge 和车载处理节点。载入后保持小车静止。另开终端，在同一目录执行以下命令，先检查数据，再订阅前方三类传感器。

```bash
source /opt/ros/jazzy/setup.bash
python3 scripts/monitor.py --bench
python3 scripts/subscribe.py
```

- `scripts/monitor.py --bench` 检查时钟、里程计、传感器原始及处理后话题的消息类型、时间戳、帧名、数据布局和标定场距离。默认每路至少 3 个不同且递增的时间戳。若显卡较慢，可增加 `--timeout 90`。
- `python3 scripts/monitor.py --watch` 持续打印全部数据话题。修改为其它配置时给启动程序和监测程序传同一份 `--config`。在非默认配置、非标定场或已经移动车辆时省略 `--bench`。
- `python3 scripts/subscribe.py` 演示前向雷达、单线激光和深度相机的默认话题订阅。源代码在 `qinglan_rover/subscribe.py`，修改自定义前缀时可同步修改示例。按 Ctrl+C 结束。
- `rviz2 -d ros2/example/sensors.rviz` 以 base_link 显示默认激光和雷达点，按需启用 RGB、深度图和深度点云。无订阅者时相机点云不做反投影。
- 浏览器打开 `docs/previews/Fleet_3D.html` 可在八款模型之间切换。差速车专页 [Rover_3D.html](previews/Rover_3D.html) 可查看模型和视场。图形来自 SDF 的 visual 几何，视场仅为方向示意，无实际返回数据。

若希望从程序直接做一次端到端检查，关闭原仿真后执行 `python3 tools/verify_rover.py`。它仅用于目标 Linux 环境，创建独立 Gazebo 通信分区、设置测试 ROS 域，执行 gz sdf -k、启动标定场并检查全部订阅，然后停止该次仿真。支持 EGL 的无显示器环境可追加 `--headless`。

### Isaac Sim 入口

在已配置 `ISAAC` 的独立终端，可用同一份 `config/rover.toml` 加载差速车和山洞。仿真环境、话题差异和验证范围见[双平台运行指南](DUAL_SIM.md)。下文的原始桥接话题及标定工具针对 Gazebo。

```bash
"$ISAAC/python.sh" run_isaac.py rover --world cave --site cave_spine --ros
```

## 2. 默认 ROS 2 接口

前缀默认为 /rover。订阅传感器请使用 `rclpy.qos.qos_profile_sensor_data` 或 `rclcpp::SensorDataQoS()`。建议按消息头的仿真时间戳关联不同传感器。设计频率按仿真时间计，墙上时钟频率取决于实际实时率。

| 话题 | 消息 | 设计频率 | 含义 |
|---|---|---:|---|
| /rover/lidar/top/scan | sensor_msgs/msg/LaserScan | 10 Hz | 360°、720 点、0.12 至 30 m |
| /rover/lidar/top/points | sensor_msgs/msg/PointCloud2 | 10 Hz | 激光 XYZ 点云 |
| /rover/radar/front/detections | sensor_msgs/msg/PointCloud2 | 12 Hz | 前向雷达检测点 |
| /rover/radar/rear/detections | sensor_msgs/msg/PointCloud2 | 12 Hz | 后向雷达检测点 |
| /rover/radar/front/raw | sensor_msgs/msg/PointCloud2 | 12 Hz | 前向雷达专用测距射线输入 |
| /rover/radar/rear/raw | sensor_msgs/msg/PointCloud2 | 12 Hz | 后向雷达专用测距射线输入 |
| /rover/camera/front/image | sensor_msgs/msg/Image | 15 Hz | RGB 图像，640 × 480 |
| /rover/camera/front/depth_image | sensor_msgs/msg/Image | 15 Hz | 轴向深度，默认 32FC1，单位 m |
| /rover/camera/front/camera_info | sensor_msgs/msg/CameraInfo | 15 Hz | 图像尺寸和相机内参 |
| /rover/camera/front/points | sensor_msgs/msg/PointCloud2 | 15 Hz | 由深度与 K 反投影的 XYZ 有组织点云，按需发布 |
| /rover/imu | sensor_msgs/msg/Imu | 100 Hz | 基座 IMU，坐标系 base_link。不在 [[sensors]] 中配置 |
| /rover/odom | nav_msgs/msg/Odometry | 50 Hz | 默认以上电首帧为原点。Harmonic 取轮式里程计，Isaac Sim 取刚体相对位姿与速度 |
| /rover/map_pose | geometry_msgs/msg/PoseStamped | 跟随仿真更新 | 地图系仿真真值，位置单位 m，姿态为四元数，frame_id 为 map |
| /tf、/tf_static | tf2_msgs/msg/TFMessage | 动态、静态 | map → odom、odom → base_link 和传感器外参 |
| /clock | rosgraph_msgs/msg/Clock | 仿真时钟 | 下游 ROS 节点应启用 use_sim_time |
| /rover/cmd_vel | geometry_msgs/msg/Twist | 外部输入 | linear.x 与 angular.z |

```bash
ros2 topic list -t
ros2 topic echo /rover/map_pose --once --qos-reliability best_effort
ros2 run tf2_ros tf2_echo map base_link
ros2 topic hz /rover/lidar/top/scan
ros2 topic echo /rover/radar/front/detections --once --field fields --qos-reliability best_effort
ros2 topic echo /rover/camera/front/camera_info --once --qos-reliability best_effort
ros2 run tf2_ros tf2_echo base_link camera_front_optical
```

车辆控制示例仅用于此仿真。先完成静态标定，随后可在场地空旷处发布速度。Ctrl+C 停止发送。默认 0.50 s 无新命令时，正在运行的车载节点会将速度置零。节点失效时该软件超时机制也会停止工作。

```bash
ros2 topic pub -r 10 /rover/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.3}, angular: {z: 0.12}}'
ros2 topic pub --once /rover/cmd_vel geometry_msgs/msg/Twist '{}'
```

内部 `/rover/drive` 供速度处理节点和 Gazebo 差速插件使用，业务端使用 `/rover/cmd_vel`。统一入口的 `/rover/odom` 默认以上电首帧为原点。Harmonic 在 ROS 端用 `/rover/wheel_odom` 接收原始轮式数据，`/rover/sim_odom` 用于对齐真值。需要在全图定位时直接使用 `/rover/map_pose`，不要再次加上出生点或分区偏移。

[生命周期面板](LIFECYCLE.md)使用源码入口 `python3 run.py rover` 启动后，在另一终端运行 `python3 tools/lifecycle.py rover --panel`。旧脚本 `scripts/run_rover.py` 也转交统一入口。单独安装并使用 `ros2 launch` 时不会启动该面板的控制会话。

### 地图坐标与里程计

地图采用 ENU，X 向东、Y 向北、Z 向上。车体参考点是驱动轴中点在地面的投影。统一接口将仿真世界中的实际车体位姿换算到地图系。内置分区只需加分区中心平移，车辆航向不会随分区切换改变。以 `cave` 为例，洞口局部起点为 (0, 18, 0.015, 90°)，分区中心为 (1500, 0)。因此全图起点是 (1500, 18, 0.015, 90°)。实际高度以车辆落地后的测量为准。独立标定场 `bench`、`starter` 和自定义 SDF 使用自己的地图原点，没有青岚全图坐标。

默认由仿真位姿和同一时刻的里程计对齐 `map → odom`。评估 SLAM 或接入自己的定位器时，给启动命令加 `--no-map-tf`，或在 ROS 2 launch 中设置 `map_tf:=false`，让定位器单独维护这条变换。`/rover/map_pose` 仍可用于误差评估。将仿真真值与待评估的定位输入分开，以免把真值误作定位算法的输出。

## 3. 改数量、位置和视场

编辑 [config/rover.toml](../config/rover.toml)。每个 `[[sensors]]` 是一台设备。复制设备段并使用唯一的名称和话题前缀即可新增设备。设 `enabled = false` 可关掉这一台。修改后停止并重新启动，不需要手改 SDF 或桥接 YAML。

| 参数 | 说明 |
|---|---|
| kind | lidar、mmwave 或 depth |
| name | 唯一标识，也是 TF 中的安装坐标系 |
| topic | 唯一 ROS 话题前缀，以 / 开头，末尾不加 / |
| xyz | 相对 base_link 的测量原点，米。X 朝前，Y 朝左，Z 朝上 |
| rpy_deg | 横滚、俯仰、偏航，单位度。正俯仰向下，正偏航向左 |
| rate | 更新频率，Hz |
| min_range / max_range | 最小、最大量程，米 |
| horizontal_fov_deg | 水平视场角 |
| horizontal_samples / vertical_samples / vertical_fov_deg | 激光和雷达的射线采样与垂直视场。单线对应垂直视场 0° |
| width / height | 相机图像分辨率 |

例如追加一台左侧毫米波雷达，余下参数会采用默认值。

```toml
[[sensors]]
kind = "mmwave"
name = "radar_left"
topic = "/rover/radar/left"
xyz = [0.14, 0.245, 0.23]
rpy_deg = [0, 0, 90]
enabled = true
seed = 43
```

重启后可订阅 `/rover/radar/left/detections`。也可以使用已附的多设备配置，共 6 台，其中顶部为 16 线激光、左侧为单线激光，前后各有一台雷达和一台相机。多线激光仅桥接 points，避免把多层数据误读为平面扫描。

```bash
python3 run.py rover --config config/multi.toml --world lab
# 另一终端
python3 scripts/monitor.py --config config/multi.toml --watch
```

位置改变后应检查视场是否被车壳、支架或其它设备遮挡。前后雷达方向相反，各自局部 +X 都是朝向正前方。传感器仅影响外观和感知，不自动增加碰撞体或重量。多相机和多线扫描会提高渲染、内存及 DDS 带宽需求。

## 4. 尺寸与坐标约定

底盘左右驱动轮和前后低摩擦球形支承构成差速模型。轮距 0.478 m，轮半径 0.110 m，轮宽 0.072 m。主壳体 0.60 × 0.40 × 0.18 m，主壳离地 0.09 m。含保险杠和轮胎的物理外廓约 0.64 × 0.55 × 0.27 m，模型总质量 15 kg。前后支承球用低摩擦接触近似万向轮。

默认配置的前进 / 倒车上限为 30 / 1.5 m/s，正常加速 / 减速限制为 1.5 / 2.5 m/s²，横摆角速度上限为 2.2 rad/s。车辆可原地转向，行驶时还受 3 m/s² 侧向加速度限制。在 30 m/s 下，理论匀减速停车距离为 180 m，尚未计入控制延迟和接触误差。`bench` 和 `starter` 只适合低速短程验证。调整 [rover.toml](../config/rover.toml) 的 `[vehicle]` 后重新启动，计算方法见[运动约束说明](MOTION.md)。

base_link 为驱动轮轴中点在地面上的投影。X 向前、Y 向左、Z 向上。默认安装位置如下。

| frame | X | Y | Z | 横滚、俯仰、偏航 |
|---|---:|---:|---:|---|
| lidar_top | 0 | 0 | 0.415 | 0°, 0°, 0° |
| radar_front | 0.352 | 0 | 0.195 | 0°, 0°, 0° |
| radar_rear | −0.352 | 0 | 0.195 | 0°, 0°, 180° |
| camera_front | 0.310 | 0 | 0.332 | 0°, 3°, 0° |

RGB、深度、内参和重建点云使用 camera_front_optical，X 右、Y 下、Z 前。相机安装坐标系至光学坐标系固定旋转为 RPY (−90°, 0°, −90°)。相机点云使用 K 和轴向深度生成，支持带行填充的 32FC1、16UC1，过滤无效或超量程的值后相应 XYZ 为 NaN。为避免不同版本的原生 RGBD 点云坐标约定差异，直接使用 ROS 端重建的 points。

## 5. 毫米波数据的含义

独立的有限视场 GPU 测距输入驱动每台雷达，不复用车顶激光扫描。默认方位 ±60°、俯仰 ±10°，121 × 7 条射线，范围 0.25 至 60 m。将回波按距离、方位和俯仰分组，加入测距噪声，依照简化信噪比筛选并限制最大点数。每台实例独立维护随机种子和历史帧。

检测话题每个点为 8 个小端 float32，步长 32 字节。raw 是仿真中的几何量测输入，检测结果使用 detections。

| 字段 | 单位 | 解释 |
|---|---|---|
| x、y、z | m | 雷达本地坐标 |
| range | m | 量化并加噪的距离 |
| azimuth、elevation | rad | 方位角、俯仰角 |
| radial_velocity | m/s | 相邻帧距离变化率，正值远离，负值接近 |
| snr | dB | 简化信噪比，依据距离四次方衰减和有限单元增益估算 |

随车毫米波配置中的 `velocity_limit = 65.0` 用于帧间关联。两帧采样间隔为 Δt 秒时，同一角度单元允许的距离差最多为 `65 × Δt` 米。前后两帧需要能唯一对应。该参数不改变雷达量程和底盘速度上限。

首帧、时间倒退、时间间隔异常、遮挡或匹配不唯一时，速度可能为 NaN，XYZ 和距离仍可用。使用 read_points 时不要因为速度是 NaN 而丢弃整个有效检测。速度估计没有做自车运动补偿，转弯或视场掠过物体时可能产生伪速度。这是检测级仿真，不提供真实射频信号、多普勒频谱、雷达截面积、穿透或多径效应。不能据此验收某款实际雷达的性能。

## 6. 场景、型号切换与 ROS 包

从工程根目录使用统一启动入口。每次选择一条命令，切换前先关闭上一个仿真实例。

```bash
python3 run.py rover --world starter
python3 run.py rover --world lab --spawn 20 78 0.015 0
python3 run.py rover --world lab --spawn-map -280 78 0.015 0
python3 run.py rover --world qinglan --spawn-map -280 78 0.015 0
python3 run.py rover --spawn-file config/spawn.toml
python3 run.py rover --world town --overview
python3 run.py rover --world course
python3 run.py rover --world cave
python3 run.py rover --world highlands
python3 run.py rover --world cave --site cave_spine
python3 run.py rover --world qinglan --site cave_spine
```

`--spawn` 指定所选场景的局部起点，`--spawn-map` 指定青岚全图起点。两者依次输入 X、Y、Z 和偏航角，前三项单位米，末项单位度。上面的 lab 和 qinglan 例子都指向同一处 1.20 m 窄门的入口。省略 `--world` 且给出 `--spawn-map` 时，默认加载全图。独立标定场和外部 SDF 仅接受局部起点。使用 `--spawn-file` 会从 [spawn.toml](../config/spawn.toml) 的 `[rover]` 读取 `world` 与 `pose_map`，不能再给 `--world`。根目录的统一入口还支持 `--site` 选择地形参考线起点。每次只选一种起点指定方式。`--overview` 保留场景原始观察位姿。

| 场景名 | 用途 | 默认起点 x、y、z、偏航角 |
|---|---|---|
| `bench` | 包内标定场 | 0、0、0.015、0° |
| `course`、`highlands` | 台阶、碎石、斜坡与桥梁测试区入口 | −205、−188、0.015、0° |
| `cave` | 洞口，车头朝北 | 0、18、0.015、90° |
| `canal` | 运河岸边 | −180、0、0.015、0° |
| `alpine` | 山地西侧道路入口 | −278、0、0.015、0° |
| `qinglan`、`starter`、`lab`、`aerial`、`airport`、`fields`、`freight`、`plant`、`skyline`、`town`、`woodland` | 全图与其余分区 | 0、0、0.015、0° |

`--world` 支持现有单世界 SDF 文件路径。按短名查找时，`bench` 固定使用包内标定场，其他场景先查找可选环境变量 `QINGLAN_WORLDS_DIR` 指定的目录，再查找根目录或安装包的 `worlds/`。共享目录需保留 `meshes/`。`demo_*` 文件已自带载具，按短名启动时会排除。新地形的起点优先读取地图目录旁的 `terrain/sites.json`，单独部署地图目录时使用表中坐标。手动指定的 `--spawn` 始终优先。

### ROS 2 独立安装

将整个工程放入 ROS 2 工作区的 `src/` 下，例如 `~/ros2_ws/src/qinglan-sim/`。工程根目录的 `package.xml` 保留包名 `qinglan_rover`。在 ROS 2 工作区根目录执行以下命令。安装内容包括差速车、坐标节点、两份传感器配置、一份起点配置、标定示例、17 个静态场景、网格、分区边界和东区起点数据。其余七款模型及双平台联调继续使用工程根目录的统一脚本。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select qinglan_rover
source install/setup.bash
ros2 launch qinglan_rover sim.launch.py world:=bench
# 另一终端加载同一环境后
ros2 run qinglan_rover watch_rover --watch
```

安装后可以直接切换到其他场景。以下命令分别演示小车试验区和山洞，任选其一。

```bash
ros2 launch qinglan_rover sim.launch.py world:=lab spawn:="20 78 0.015 0"
ros2 launch qinglan_rover sim.launch.py world:=cave spawn_map:="1500 18 0.015 90"
ros2 run qinglan_rover run_rover --world cave --spawn-map 1500 18 0.015 90
ros2 run qinglan_rover run_rover --spawn-file "$(ros2 pkg prefix --share qinglan_rover)/config/spawn.toml"
```

外部场景可直接给 `world:=` 传入绝对 SDF 路径。ROS 2 launch 可传入 `config:=/absolute/path/to/rover.toml` 和 `spawn_file:=/absolute/path/to/spawn.toml`。未指定地图或起点时默认加载 `bench`。启动器自动拉起坐标节点，关闭仿真时一并停止。`--generate-only DIR` 会在目标目录生成 `coordinates.json` 供离线检查，不启动 ROS 2。

## 7. 文件与验收

- 建议使用统一命令 `python3 run.py rover`。兼容脚本 `python3 scripts/run_rover.py` 也会转交统一启动器。键盘控制可用 `python3 tools/keyboard.py rover --speed 0.3 --radius 1`，J / L 原地转向。
- `models/qinglan_rover/model.sdf` 与 model.config 是默认裸车。传感器系统由所加载的世界提供。单独打开 `gz sim -r ros2/example/sim.sdf` 可查看带车标定场与 Gazebo 原始话题。ROS 话题、雷达检测和光学点云需要完整启动程序。
- `ros2/example/` 下的 `bridge.yaml`、`devices.json`、`sensors.rviz` 是默认配置快照，启动时会按配置重新生成临时文件，不必修改快照。
- `python3 run.py rover --generate-only generated` 可离线复现默认标定场、话题配置、RViz 布局和 `generated/model/` 下的独立模型。运行 `python3 tools/rover_preview.py generated/model/model.sdf -o generated/view.html` 复现交互预览。第一条命令可追加 `--config config/multi.toml` 或 `--world cave`。带网格的生成文件引用本机绝对路径，跨机器移动后需重新生成。
- `python3 workspace.py test` 运行统一离线测试。差速车专项用例位于 `tests/test_build.py` 和 `tests/test_radar.py`，覆盖 17 个场景与网格引用、ROS 2 安装清单、示例快照、设备配置、坐标系、深度点云和雷达估速。
- 标定场车辆原点前 4 m、后 3 m 有固定挡板。按测量原点和俯角计算，静止时预期中轴读数为激光约 4.00 m、前雷达约 3.65 m、后雷达约 2.65 m、中心深度约 3.70 m。实际读数会有量化、像素、接触及噪声偏差。
- 驱动力、雷达射线、话题频率及 TF 连通性需在装有 ROS 2 和 Gazebo 的目标机验证。若消息缺失，先核对 `gz topic -l` 与 `ros2 topic list -t`，再核对设备名称和桥接表。传感器使用 OGRE2，缺少图形上下文时请检查显卡驱动或支持 EGL 的离屏环境。

## 技术参考

[Gazebo Harmonic 传感器](https://gazebosim.org/docs/harmonic/sensors/) · [差速驱动插件](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1DiffDrive.html) · [SDFormat 1.9 传感器](https://sdformat.org/spec/1.9/sensor/) · [ROS 2 话题桥](https://gazebosim.org/docs/harmonic/ros2_integration/) · [RGB-D 官方桥接示例](https://github.com/gazebosim/ros_gz/blob/ros2/ros_gz_sim_demos/config/rgbd_camera_bridge.yaml)
