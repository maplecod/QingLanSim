# 青岚仿真 · 规划与控制接入指南

> [双版本使用手册](ROS_USAGE.html) · [ROS 1 Noetic](ROS1.md) · [ROS 2 Humble / Jazzy](ROS2.md) · [算法接入](ROS_DEVELOPMENT.md)
>
> 本页的 ROS 2 示例适用于 Harmonic 或 Isaac Sim。Classic 请按 ROS 1 手册使用 `--ros1`。

[工程首页](../README.md) · [启动参数](DUAL_SIM.md) · [地图](MAP.md) · [车型与飞控](VEHICLES.md) · [降落标记](LANDING.md) · [ROS 1 兼容架构](ROS_COMPAT.md)

八款模型的全图位姿统一订阅 `/{机型}/map_pose`，类型为 `geometry_msgs/msg/PoseStamped`。这是仿真真值，适合验证规划和控制。真实定位算法评估应独立接入估计位姿，详见 [坐标接口与出生位置](COORDINATES.md)。

**四款车可直接接 ROS 2 规划器。** 读取里程计和传感器，规划出路径后，由轨迹跟踪器持续发布车体速度。底盘负责执行。**两款飞机通过 PX4 控制**，飞行状态与目标值走 PX4 接口，机载感知另走 ROS 2。工程没有把 `nav_msgs/msg/Path` 自动转换成车辆或飞机控制指令的节点。

| 入口 | 规划器可读取 | 跟踪器发送 | 谁执行运动 |
|---|---|---|---|
| `rover` 双轮差速车 | `/rover/map_pose`、`/rover/odom`、`/rover/lidar/top/scan` 等 | `/rover/cmd_vel` | Gazebo 差速插件或 Isaac Sim 双轮关节驱动 |
| `car` 四轮车 | `/car/map_pose`、`/car/odom`、`/car/lidar/front/scan` 等 | `/car/cmd_vel` | 共用 [阿克曼控制器](../fleet/controller.py)，由相应物理后端执行 |
| `sedan`、`offroad` | `/{机型}/map_pose`、`odom`、顶置点云、前后 RGB-D、四面雷达、IMU | `/{机型}/cmd_vel` | 阿克曼控制器读取本车几何和限速 |
| `humanoid`、`quadruped` | `/{机型}/joint_states`、`map_pose`、`odom`、IMU、点云及 RGB-D | `/{机型}/joint_targets` | [具名关节位置控制](EMBODIED.md)，平衡和步态由外部策略负责 |
| `quad` 四旋翼 | `/quad/map_pose`、PX4 状态、上下点云及下视相机 | PX4 支持的位置、速度等设定值 | PX4 SITL 和 Gazebo，Isaac Sim 可同步机体并输出感知 |
| `plane` 固定翼 | `/plane/map_pose`、PX4 状态、云台图像及关节反馈 | PX4 支持的固定翼目标，云台另有控制接口 | PX4 SITL 和 Gazebo，Isaac Sim 可同步机体和云台 |

## 1. 先跑通小车闭环

以下命令均从工程根目录执行。下方地面示例使用 Ubuntu 24.04 和 Jazzy。Ubuntu 22.04 按[安装说明](ROS2.md)准备 Humble 与 Harmonic 的桥接包，系统终端改为 `source /opt/ros/humble/setup.bash`。Isaac Sim 5.1 使用独立终端。先选一个后端和一台车。初次验证用 `starter` 空场，确认前方畅通。多台仿真器在同一 ROS 域会争用 `/clock` 和同名 TF，调试时一次保留一个时钟源和一个速度发布者。

### 终端 A · 任选一种启动方式

**Gazebo** 通过主启动器加载地图、装配车体并启动 ROS 2 桥和车控。双轮车和四轮车默认都开启 ROS 2。

```bash
source /opt/ros/jazzy/setup.bash
python3 run.py rover --world starter
```

**Isaac Sim** 用未加载系统 ROS 2 的新终端，按实际安装位置设置 `ISAAC`。添加 `--ros` 启动内置 ROS 2 适配。

```bash
export ISAAC="$HOME/isaacsim"
"$ISAAC/python.sh" run_isaac.py rover --world starter --ros
```

换四轮车时先退出原实例，再将启动命令、下方命令及话题中的 `rover` 换为 `car`。两个后端默认车型参数及设备话题采用相同配置。

### 终端 B · 检查接收，再发速度

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic list -t
ros2 topic info -v /rover/cmd_vel
ros2 topic echo /rover/map_pose --once
ros2 topic echo /rover/odom --once --qos-reliability best_effort
ros2 topic hz /rover/lidar/top/scan
```

用 Ctrl+C 结束频率查看。确认 `/rover/cmd_vel` 有订阅者，仿真已播放，`/clock` 和统一位姿时间戳持续增加。然后在同一终端运行 [最小闭环示例](../tools/planner_demo.py)。

```bash
python3 tools/planner_demo.py rover --observe-only
python3 tools/planner_demo.py rover --distance 2.0
```

第一条只观察 `/clock` 和 `/rover/map_pose`。附加 `--source odom` 可切换为局部里程计。第二条以启动时的车辆朝向为参考，尝试直行 2 m 并停车。默认速度 0.35 m/s，20 Hz 发送指令。该示例仅演示闭环，**没有避障能力**，不应直接在山洞、桥边或障碍密集处使用。

只想排查底盘时，先退出示例及键盘程序，再手动发送低速测试指令。按 Ctrl+C 结束连续发布后运行第二条发零速。

```bash
ros2 topic pub -r 20 /rover/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.25}, angular: {z: 0.0}}'
ros2 topic pub --once /rover/cmd_vel geometry_msgs/msg/Twist '{}'
```

验收时检查里程计的实际位移与速度，停车后确认车体静止。仅看到 `cmd_vel` 有数据只能说明指令已发布。

## 2. 地图、场景与模型如何组合

```bash
python3 run.py --list
python3 run.py map --world qinglan
# 以下各行分别运行，切换前退出原实例
python3 run.py car --world cave --site cave_spine
python3 run.py car --world qinglan --site cave_spine
python3 run.py rover --world lab --spawn 20 78 0.015 0
"$ISAAC/python.sh" run_isaac.py car --world cave --site cave_spine --ros
```

- **只看环境**可打开 [全图 SDF](../worlds/qinglan.sdf) 或 [全图 USD](../isaac/stages/qinglan.usda)。保留同级网格及 USD 相对目录。调试控制链路请用启动器。两端的 `fleet` 会将八款模型并排静态展示，`map` 仅加载地图。
- **放置模型**使用静态场景短名，避免把已有载具的 `demo_*` 再作为底图。`--spawn X Y Z YAW_DEG` 使用所选场景坐标、米和度。`--spawn-map X Y Z YAW_DEG` 使用青岚全图坐标，也可用 `--spawn-file config/spawn.toml` 读取配置。`--site` 从 [试验段表](../terrain/sites.json) 取起点并换算分区偏移，两者不能同时使用。洞口 `cave_spine` 在洞穴局部坐标为 (0, 18, 0.015, 90°)，在全图为 (1500, 18, 0.015, 90°)。
- **规划地图**与渲染场景分开处理。SDF 和 USD 提供碰撞与几何，车载 ROS 模式自动对齐 `map → odom`。启动器不自动发布 ROS `/map` 栅格或代价地图。在线建图可订阅激光或点云。已有 [局部栅格](../maps) 仅覆盖实验场部分区域，选择 `*_lab.yaml` 或 `*_full.yaml` 对应分区与全图原点，并自行接入地图服务和定位。桥上、桥下或洞穴存在同一平面位置多层高度时，规划应使用能区分高度的地图。
- **只检查装配**时可用 `python3 run.py car --world cave --generate-only output/gz` 和 `python3 run_isaac.py car --world cave --generate-only output/usd`。前者生成 `sim.sdf`、`bridge.yaml` 和车辆 `devices.json`，后者写 `scene.usda` 及引用。这两条都不启动原生仿真器，也不生成在线话题。

## 3. 规划器接线

### 3.1 输入输出与 QoS

以默认 [双轮车配置](../config/rover.toml)、[四轮车配置](../config/car.toml) 为准。表中 `{车}` 替换为 `rover` 或 `car`，`{方向}` 替换为 `front` 或 `rear`。方向均从规划器视角描述。

| 方向 | 话题 | ROS 2 消息类型 | 数据和用法 |
|---|---|---|---|
| 订阅 | `/clock` | `rosgraph_msgs/msg/Clock` | 仿真时间 |
| 订阅 | `/{车}/map_pose` | `geometry_msgs/msg/PoseStamped` | 全图位置及四元数，独立标定场按本地原点 |
| 订阅 | `/{车}/odom` | `nav_msgs/msg/Odometry` | 位姿、车体系速度，检查 `header.frame_id` 与 `child_frame_id` |
| 订阅 | `/tf`、`/tf_static` | `tf2_msgs/msg/TFMessage` | 用 tf2 按采样时间转换坐标 |
| 订阅 | `/rover/lidar/top/scan`、`/rover/lidar/top/points` | `sensor_msgs/msg/LaserScan`、`sensor_msgs/msg/PointCloud2` | 车顶单线雷达 |
| 订阅 | `/car/lidar/{方向}/scan`、`/car/lidar/{方向}/points` | 同上 | 前后各 270°，建图时分别使用各自外参及射线原点 |
| 订阅 | `/car/lidar/top/scan`、`/car/lidar/top/points` | 同上 | 两部雷达合并结果，用于快速观察障碍端点 |
| 订阅 | `/{车}/radar/{方向}/detections` | `sensor_msgs/msg/PointCloud2` | 毫米波检测近似，包含距离、角度、径向速度等。原始射线点云为同前缀的 `/raw` |
| 订阅 | `/{车}/camera/front/image`、`/{车}/camera/front/depth_image` | `sensor_msgs/msg/Image` | 彩色、深度图，读取编码和行步长 |
| 订阅 | `/{车}/camera/front/camera_info`、`/{车}/camera/front/points` | `sensor_msgs/msg/CameraInfo`、`sensor_msgs/msg/PointCloud2` | 相机内参及光学坐标系深度点云 |
| 发布 | `/{车}/cmd_vel` | `geometry_msgs/msg/Twist` | `linear.x` 纵向速度 m/s，`angular.z` 横摆角速度 rad/s，正值向左转 |

建议里程计、传感器和时钟订阅用 **Best Effort、Volatile**，按需保留 1～5 帧。速度命令用 **Reliable、Volatile、深度 1**，两车底盘以可靠模式订阅。静态 TF 通过 tf2 获取，直接订阅时采用 Transient Local 以接收已发布的外参。实际端点用 `ros2 topic info -v 话题名` 核对。ROS 2 C++ 节点可这样创建接口，示例中类名为 `Planner`，其 `on_map_pose` 接收 `geometry_msgs::msg::PoseStamped::ConstSharedPtr`，`on_odom` 接收 `nav_msgs::msg::Odometry::ConstSharedPtr`，回调及发布定时器由自己的节点实现。

```cpp
// 在 rclcpp::Node 的构造函数里，保存为成员，避免局部对象析构。
const auto ns = this->declare_parameter<std::string>("vehicle", "rover");
const std::string prefix = "/" + ns;
pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
    prefix + "/map_pose", rclcpp::SensorDataQoS(),
    std::bind(&Planner::on_map_pose, this, std::placeholders::_1));
odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    prefix + "/odom", rclcpp::SensorDataQoS(),
    std::bind(&Planner::on_odom, this, std::placeholders::_1));
cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
    prefix + "/cmd_vel", rclcpp::QoS(1).reliable());
```

将自己的规划节点设为 `use_sim_time:=true`。跟踪器按最新状态计算速度，20 Hz 是推荐的起点。规划、建图和路径跟踪可分开运行，跟踪器只使用未过期的轨迹。收到无效里程计、仿真时间回退、轨迹失效或无可通行路径时，停止沿用旧指令，发送零速并等待有效状态。仿真暂停时基于仿真时间的定时器也会停，通信超时使用单调墙钟判断。

### 3.2 规划时要约束的运动模型

| 参数 | 双轮差速车 | 四轮车 |
|---|---|---|
| `base_link` 参考点 | 驱动轴中点的地面投影 | 后轴中点的地面投影 |
| 前进 / 倒车速度上限 | 30 / 1.5 m/s | 30 / 3 m/s |
| 纵向加速 / 减速限制 | 1.5 / 2.5 m/s² | 1.35 / 2.20 m/s² |
| 横摆角速度上限 | 2.2 rad/s | 1.5 rad/s |
| 侧向加速度上限 | 3 m/s² | 3 m/s² |
| 默认命令超时 | 0.50 s | 0.50 s，另有 0.40 s 里程计超时 |
| 转向 | 可原地转向 | 最小几何转弯半径约 1.379 m，不能原地旋转 |
| 控制源码 | [速度处理](../qinglan_rover/node.py)、[底盘](../qinglan_rover/chassis.py) | [运动学分配](../fleet/controller.py)、[反馈节点](../fleet/drive_node.py) |

平面低速规划可用 `ẋ = v cos ψ`、`ẏ = v sin ψ`、`ψ̇ = ω`。差速车轮距 0.478 m、轮半径 0.110 m，左右轮角速度分别为 `(v − 0.239ω)/0.110`、`(v + 0.239ω)/0.110`。四轮车轴距 0.72 m，曲率 `κ = ω/v` 必须满足 `|κ| ≤ 0.7252 m⁻¹`。例如以 0.5 m/s 行驶，几何上可实现的横摆角速度约不超过 0.363 rad/s。还应考虑转角速率、侧向外摆、加减速和平台宽度。跟踪器应发送 `ω = v κ`，不要将前轮转角填入 `angular.z`。四轮车给定速度绝对值低于 0.01 m/s 时，控制器会把纵向与横摆请求都清零。

四车都要满足 `|v × ω| = v² × |κ| ≤ 3 m/s²`。按半径 8 m 行驶时，等速弯道速度最多约 4.90 m/s。速度达到 30 m/s 后，横摆角速度最多 0.10 rad/s，半径至少 300 m。提前按弯道曲率和可用制动距离降速，低速几何半径不能直接套到高速轨迹。轿车、越野车的转角和倒车限值以及四车制动距离见[运动约束说明](MOTION.md)。

控制器输出 `/car/actuator/*` 和 Gazebo 内部的 `/rover/drive` 由工程管理，业务节点只发 `cmd_vel`。阿克曼车的速度和曲率会受后轮转速、转角和反馈修正影响。规划器仍需按反馈重新评估轨迹的可行性。

### 3.3 坐标与感知差异

- 世界坐标为 ENU，车体为 FLU，光学坐标为右、下、前。动态 TF 为 `odom → base_link`，车辆传感器相对车体的外参经 `/tf_static` 发布。六款地面模型的 `odom` 默认以上电首帧建立局部参考，`pose` 已是相对该原点的位姿，避免逐帧相加。Harmonic 差速车通过车轮运动估计位移，其余地面模型的刚体位姿来自仿真器。
- [上电、里程计归零、复位和恢复现场](LIFECYCLE.md)可能改变起点。切换前停止下发旧目标，切换后清除跟踪器的历史与同步缓存，收到新状态后再规划。只要局部坐标就订阅 `odom`，全图航点需先由定位模块提供坐标变换。
- 动态车辆自动按同一时刻的位姿计算 `T_map_odom = T_map_base × inverse(T_odom_base)`。直接使用 `map_pose` 时无需再次叠加出生坐标。若要让外部定位节点提供这个 TF，请加 `--no-map-tf` 并从定位节点读取规划位姿。洞口车头朝北时，沿车头直行 2 m，全图 Y 从 18 增至约 20，起点系里程计的 X 增加约 2。
- 四轮车默认激光扫描面高 0.510 m，矮台阶和坑沿可能漏检。结合深度点云判断地面可通行性，避免用合并扫描空格判定整段通畅。原始双雷达与合并算法见 [scan_merge.py](../fleet/scan_merge.py)。自定义多线雷达以 `/points` 为主，单线 `/scan` 可能不可用。
- 两端话题接口一致，测量和接触误差可能不同。Gazebo 使用 GPU 扫描与渲染，Isaac Sim 默认使用 PhysX 射线和 Replicator 相机。毫米波是检测级近似。Isaac Sim 的 `--no-sensors` 会跳过车载感知与相关外参，`--rtx` 可另加对照点云。

## 4. 四旋翼与固定翼

### 4.1 在 Gazebo 启动 PX4 和机载传感器

先按 [PX4 安装指南](PX4_SETUP.md) 准备 SITL、Agent 和消息包。以下以 Humble 为例，Jazzy 用户更换第一行的发行版即可。只运行一个机型，已有外部 Agent 时去掉 `--dds`。启动器载入场景后会启动 PX4，保留飞控控制台。再次单独启动同一仿真实例会产生模型或端口冲突。

```bash
source /opt/ros/humble/setup.bash
source "$HOME/.local/share/qinglan/px4/$ROS_DISTRO/setup.bash"
export ROS_DOMAIN_ID=42
python3 run.py quad --world aerial --ros --dds
```

固定翼把最后一行换成 `python3 run.py plane --world airport --ros --dds`。`--ros` 对飞机开启 [机载桥接](../fleet/bridge.py)。可以先用下列接口联调视觉、雷达和云台。飞机没有 `/quad/cmd_vel`、`/plane/cmd_vel` 或默认的 `/plane/odom`。

| 方向 | 默认话题 | ROS 2 消息类型与说明 |
|---|---|---|
| 订阅 | `/quad/lidar/up/points`、`/quad/lidar/down/points` | `sensor_msgs/msg/PointCloud2`，上视和下视传感器系 |
| 订阅 | `/quad/landing/image`、`/quad/landing/camera_info` | `sensor_msgs/msg/Image`、`sensor_msgs/msg/CameraInfo`，[标记识别方法](LANDING.md) |
| 订阅 | `/plane/gimbal/image`、`/plane/gimbal/camera_info` | `sensor_msgs/msg/Image`、`sensor_msgs/msg/CameraInfo` |
| 订阅 | `/plane/gimbal/joint_states` | `sensor_msgs/msg/JointState`，按关节名读取反馈 |
| 发布 | `/plane/gimbal/yaw_cmd`、`/plane/gimbal/pitch_cmd` | `std_msgs/msg/Float64`，相对机体的弧度，偏航向左为正，俯仰向下为正。只控制云台 |

Gazebo 机载桥接默认没有发布整套飞机 TF。融合机载点云时先核对飞控姿态、传感器外参和时间戳。固定翼相机还要用对应时刻的云台反馈。四旋翼上下点云不会自动变成飞控的避障输入。

### 4.2 让规划器读飞控状态和发送目标

使用现有 PX4 规划节点时，可保留已验证的 PX4 接口。工程内的 `ros_gz_bridge` 只处理仿真话题，`/fmu/*` 由单独的 PX4 通信链路提供。下列为本工程面向的 PX4 v1.16 单机 SITL 默认 uXRCE-DDS 流程，其他版本按固件的实际配置核查。

1. 保持第 4.1 节的仿真运行。另一个终端加载相同 ROS 2、PX4 环境和域号，用 `python3 tools/px4_io.py sim quad` 检查飞控状态，固定翼用 `plane`。已有自定义飞控通信节点时按[共用算法入口](PX4_IO.md)选择 `--state-topic`。
2. 在 PX4 的 `pxh>` 终端检查 `uxrce_dds_client status` 和 `listener vehicle_local_position`。在 ROS 终端加载系统 ROS 2 及包含 `px4_msgs` 的工作区，运行 `ros2 topic list -t | grep '/fmu/'`。以实际命名空间、消息版本后缀和固件内 `dds_topics.yaml` 为准。
3. 用 Sensor Data QoS 订阅本地位置与速度、姿态和飞行状态。检查定位有效标志、重置计数及消息时间。常见的基础话题名见下表。缺少相应端点时，先补通信配置再接规划器。
4. 外部控制节点负责健康检查、模式管理、目标连续性和指令反馈。ROS 2 Offboard 的 `OffboardControlMode` 心跳在切入前应连续超过 1 秒，运行期间持续高于 2 Hz。收到传感器数据或发布一次目标都不能证明已进入 Offboard。检查状态和命令应答。

| 相对 PX4 的方向 | 话题基础名 | `px4_msgs/msg/` 下的类型 | 用途 |
|---|---|---|---|
| 读 | `/fmu/out/vehicle_local_position` | `VehicleLocalPosition` | 本地 NED 位置、速度及有效性 |
| 读 | `/fmu/out/vehicle_attitude` | `VehicleAttitude` | 姿态 |
| 读 | `/fmu/out/vehicle_status`、`/fmu/out/vehicle_command_ack` | `VehicleStatus`、`VehicleCommandAck` | 实际飞行模式和命令应答 |
| 写 | `/fmu/in/offboard_control_mode` | `OffboardControlMode` | 外部控制层级、心跳 |
| 写 | `/fmu/in/trajectory_setpoint` | `TrajectorySetpoint` | 四旋翼的位置、速度等目标，按对应控制模式设置字段 |
| 写 | `/fmu/in/vehicle_command` | `VehicleCommand` | 由飞控管理节点按状态机处理支持的飞行命令 |

**固定翼位置和空速应分别核对。** 若沿用固定翼的“位置 + 空速”跟踪器，需要确认其空速请求实际进入所用 PX4 固件的受支持接口。以 PX4 v1.16 的 MAVLink `SET_POSITION_TARGET_LOCAL_NED` 固定翼位置控制为例，速度和加速度字段会被忽略。因此要单独核对空速控制通道。请分别验证位置目标、空速反馈、模式和跟踪效果。

按[仿真飞行配置](../config/flight.toml)，四旋翼水平速度上限 20 m/s、横向加速度取 5 m/s² 时，等速圆弧半径至少 80 m。固定翼按近地无风、校准空速近似真空速、定高协调转弯计算，60 m/s、横滚 40° 对应半径约 437.5 m。规划时还需留出滚转过渡距离。两项均为理想估算，无法据此确认模型速度可达或已完成实机标定。

**坐标与时间。** 同一原点的 ENU 位置向量转换为 NED 为 `(y, x, −z)`。不同原点先扣除 PX4 局部原点在地图中的坐标。机体系 FLU 到 FRD 为 `(x, −y, −z)`。飞控消息时间通常以微秒计，不能直接填入 ROS 纳秒。PX4 默认 DDS 时间同步与 ROS 2 使用仿真时钟是两种时间配置。若采用 PX4 官方的 Gazebo 统一时钟方案，需按 [PX4 v1.16 ROS 2 时间同步说明](https://docs.px4.io/v1.16/en/ros2/user_guide) 同时核对 ROS 节点 `use_sim_time` 和 PX4 `UXRCE_DDS_SYNCT`，避免重复补偿。

接口依据可查 [PX4 v1.16 uXRCE-DDS](https://docs.px4.io/v1.16/en/middleware/uxrce_dds) 和 [不同机型支持的 Offboard 消息](https://docs.px4.io/v1.16/en/flight_modes/offboard)。

### 4.3 用 Isaac Sim 获取飞行器感知

飞行控制仍接第 4.2 节的 PX4。单独打开 USD 或只执行 Isaac Sim 的飞行脚本不会产生自主飞行。按以下顺序在同一台主机的三个终端中运行，A 和 B 使用相同 `GZ_PARTITION`。

```bash
# A，先加载第 4.1 节的环境和域号。外部 Agent 已运行时省略 --dds
python3 run.py quad --world aerial --dds

# B，系统 Python，需已安装 gz.transport13 和 gz.msgs10
python3 isaac/flight_link.py quad

# C，使用独立的 Isaac Sim 环境，域号与 A 一致
export ROS_DOMAIN_ID=42
"$ISAAC/python.sh" run_isaac.py quad --world aerial --ros
```

固定翼把三处 `quad` 换成 `plane`，两处 `aerial` 换成 `airport`。固定翼云台控制及反馈需按 [镜像运行说明](DUAL_SIM.md) 单独桥接 [mirror_gimbal.yaml](../config/mirror_gimbal.yaml)。Isaac Sim 接收完整姿态帧后发布图像、相关 TF 和时钟，镜像停止更新时不会继续生成新的飞行观测。两端必须使用同一张场景、相同分区原点及模型定义。

## 5. 联调排查

| 现象 | 优先核对 |
|---|---|
| 看见模型，ROS 2 没有话题 | 是否使用主启动器，是否处于 `map`、`fleet`、`--gazebo-only` 或 `--generate-only`。Isaac Sim 是否添加 `--ros`，仿真是否播放，两个终端的 `ROS_DOMAIN_ID` 是否一致 |
| 有话题却收不到数据 | `ros2 topic info -v` 检查消息类型和 QoS。云台、激光和相机优先使用 Sensor Data QoS。检查 `--no-sensors` 及自定义配置 |
| 有速度指令，车不走 | 检查控制端订阅数、是否有其他发布者覆盖指令、里程计和时钟是否递增、墙钟间隔是否超时。四轮车不能只给角速度 |
| 有机载图像，没有飞控状态 | `--ros` 提供仿真感知、位姿和时钟。检查是否启用了 `--dds` 或独立 Agent，并核对 PX4 客户端、消息版本及 DDS 域。若使用 MAVLink，按对应中间件的实际接口订阅 |
| 同一坐标在换图后落到不同位置 | 核对分区偏移、ENU/NED、地图与里程计原点、`--spawn` 的角度单位与 `cmd_vel` 的角速度单位 |
| 需要独立验证 | `python3 workspace.py check` 离线核对。Ubuntu 上的 `python3 tools/verify_rover.py` 会启动独立标定场。Gazebo 已运行四轮车时，另开终端执行 `python3 tools/verify_native.py --live car --world starter`，用实际场景名替换 `starter` |

本指南按工程启动器、生成配置和控制源码核对。原生 Gazebo、Isaac Sim、ROS 2 通信与 PX4 闭环需要在目标主机实测。
