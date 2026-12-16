# 青岚仿真 · ROS 1 与 ROS 2 兼容架构

[工程首页](../README.md) · [双平台启动](DUAL_SIM.md) · [规划与控制](PLANNING.md) · [地图坐标](COORDINATES.md) · [接口清单工具](../tools/ros_interfaces.py)

日常使用可查[双版本使用手册](ROS_USAGE.html)、[ROS 1 Noetic](ROS1.md) 或 [ROS 2 Humble / Jazzy](ROS2.md)。本工程提供两个独立的 Gazebo 运行入口。以下跨版本桥的设计只适用于需要连接现有 ROS 2 仿真机的情况。Noetic 本机运行 Classic 时无需部署网关。

| 系统 | 运行入口 | 通信链路 |
|---|---|---|
| Ubuntu 20.04、Noetic、Gazebo 11 | `python3 run.py rover --ros1` | Classic 插件与 rospy 原生 ROS 1 |
| Ubuntu 22.04、Humble、Gazebo Harmonic | `python3 run.py rover` | `ros-humble-ros-gzharmonic` 和 rclpy |
| Ubuntu 24.04、Jazzy、Gazebo Harmonic | `python3 run.py rover` | ros_gz_bridge 和 rclpy |
| Isaac Sim 5.1 | `run_isaac.py` 的 `--ros` | Isaac ROS 2 适配器 |
| ROS 1 规划器跨机连接 ROS 2 仿真 | 下文第 5 节 | 仍需单独部署跨版本网关 |

## 1. 先确定兼容的范围

| 需求 | 建议实现 | 影响范围 |
|---|---|---|
| 旧版 ROS 1 规划器、RViz 或录包工具继续工作 | 仿真也在 Noetic 时用 Classic；保留 ROS 2 主机时才增加网关 | 只转发用到的状态、感知、TF 和控制输入 |
| 两端都要运行同一套规划算法 | 纯算法接收数值结构，ROS 1 和 ROS 2 各自负责消息读写。每台车只启用一个控制源 | 新增两套薄节点，共用轨迹跟踪、约束和坐标计算 |
| 运行环境完全不能有 ROS 2 | 使用已实现的原生 Classic 后端 | 见第 6 节。Isaac 原生 ROS 1 未实现 |

Gazebo Harmonic 可搭配 Ubuntu 22.04 的 Humble 或 24.04 的 Jazzy。Humble 的默认桥适配 Fortress，按 [ROS 2 安装说明](ROS2.md) 选择 Harmonic 桥。Isaac Sim 5.1 的现有入口加载 `isaacsim.ros2.bridge`。Noetic 已于 2025-05-31 结束官方支持，官方 `ros1_bridge` 不支持在 Ubuntu 24.04 上直接搭建。Ubuntu 22.04 上的 ROS 1 方案也只受部分支持，并需源码构建。

### 可选的跨版本部署

```mermaid
flowchart TD
    G["Gazebo Harmonic"] -->|ros_gz_bridge| R["ROS 2 仿真节点"]
    I["Isaac Sim 适配器"] -->|另一种观测来源| R
    R -->|位姿、时钟、TF、指定感知| B["待部署的跨版本网关"]
    B -->|ROS 1 标准消息| P["ROS 1 规划与跟踪"]
    P -->|车速或云台指令| B
    B -->|限制输入话题| R
    R -->|车辆控制量| V["当前仿真后端的车轮关节"]
    X["PX4 SITL"] <-->|仿真传感器和执行器| G
```

- **仿真主机**沿用当前启动方式。ROS 2 端继续完成传感器加工、速度保护和坐标转换。两种后端依场景选择一个观测来源。
- **兼容环境**可放在单独主机、容器或虚拟机中。先实测一套可同时装载 ROS 1 与 ROS 2 库的系统，例如隔离的 Focal + Noetic 与可用的 ROS 2 构建。桥进程必须能加载两边的消息支持。只分别启动两个容器不会自动生成跨版本通信。
- **旧算法环境**只需接入 ROS 1 图。检查 `ROS_MASTER_URI`、节点公布的地址及双向可达性。桥的 ROS 2 端与仿真端核对 `ROS_DOMAIN_ID`、DDS 发现、RMW、类型和 QoS。若桥与仿真机使用不同 ROS 2 发行版，需要实测所选消息的跨版本收发。不能仅凭发现到节点判断互通。
- 若上述组合无法可靠互通，可改用两个独立进程。Jazzy 进程在仿真侧读写消息，Noetic 进程在算法侧读写消息，中间用带版本号的明确协议传递时间、坐标、类型和负载。该方案需要自行实现序列化、断线重连和背压处理，适合限制较多的部署环境。

## 2. 工程如何拆分

| 层次 | 现有位置与入口 | 依赖边界 |
|---|---|---|
| 模型、地形和参数 | [八款模型装配](../fleet/assemble.py)、[地图](../worlds/)、[配置](../config/)、[USD 导出](../isaac/export.py) | 两代 ROS 共用，保持模型、传感器外参和米制单位 |
| 数值控制 | [RoverController](../qinglan_rover/controller.py)、[Controller](../fleet/controller.py) | 输入车速、角速度、时间和必要的里程计反馈。两个类都不需要 ROS 消息对象 |
| 位姿几何 | [geometry.py](../qinglan_frames/geometry.py)、[catalog.py](../qinglan_frames/catalog.py) | 数学层只计算平移、四元数、插值和坐标变换。目录、分区和起点由 catalog 解析 |
| 话题定义 | [channels.py](../qinglan_io/channels.py) | `Channel` 描述名称、标准消息、用途、已知帧和可选 Gazebo 来源。选择载具后按 TOML 展开感知输出 |
| 适配与生成 | [ros2_gz.py](../qinglan_io/ros2_gz.py)、[compat.py](../qinglan_io/compat.py) | 前者生成已有 Gazebo 桥表和监测清单。后者生成 ROS 1 接入方向、类型与可见范围，尚不收发消息 |
| 运行时 | [Gazebo 启动](../run.py)、[Isaac 启动](../run_isaac.py)、[差速车独立入口](../qinglan_rover/app.py) | 负责节点、时钟、消息、QoS、进程启停和仿真器 API。现有 ROS 2 启动参数不变 |
| 规划与跟踪 | [规划示例](../tools/planner_demo.py)、[键盘控制](../tools/keyboard.py) | 选择一个指令源。规划器只产生路径时还需跟踪器，当前底盘直接接收的是 Twist |

### 三个经常混淆的清单

| 清单 | 回答的问题 | 不能从中推断的内容 |
|---|---|---|
| `bridge.yaml` | 哪些 Gazebo Transport 数据需要转入或转出 ROS 2 | 节点计算的光学点云、雷达检测、融合扫描和全图位姿 |
| `devices.json` 中的 `outputs` | 车辆监测工具要检查哪些输出 | 完整的控制输入、TF、飞行器和运行时追加的位姿 |
| `tools/ros_interfaces.py` 的输出 | 哪些标准话题应交给旧算法，以及期望的单向流向 | 当前是否有发布者、QoS 是否匹配、转发是否真的建立 |

双轮车的 [build.interfaces](../qinglan_rover/build.py) 和四轮车的 [bridge.interfaces](../fleet/bridge.py) 保留旧调用方式。两者现在复用同一个生成器。飞行器仍经 `bridge.aircraft` 装配。车机联合场景的 Gazebo 桥只保留一个 `/clock`。Harmonic 运行时坐标节点根据 `sim_odom` 和差速车的 `wheel_odom` 数据发布业务里程计及 TF，算法订阅 `/{机型}/odom` 即可。

## 3. 从实际配置生成接入清单

在工程根目录运行，使用现有 Python 3.11+ 环境。命令离线可用，不会启动仿真、开启跨版本连接或发布控制。

```bash
# 双轮车先核对基础观测，然后按实际多传感器配置增加左侧扫描
python3 tools/ros_interfaces.py rover
python3 tools/ros_interfaces.py rover --config config/multi.toml --topic /rover/lidar/left/scan --control

# 四轮车接入定位、里程计、TF、融合扫描及速度控制
python3 tools/ros_interfaces.py car --topic /car/lidar/top/scan --control --json

# 四旋翼只增加下视图像和内参，或者单独转发已运行的识别器结果
python3 tools/ros_interfaces.py quad --topic /quad/landing/image --topic /quad/landing/camera_info
python3 tools/ros_interfaces.py quad --pad

# 固定翼导出感知和云台输入。飞控命令另走 PX4
python3 tools/ros_interfaces.py plane --sensors --control
```

| 参数 | 影响 |
|---|---|
| 不带选项 | 仅基础状态。四款车各 5 条，足式机器人各 6 条，四旋翼 3 条，固定翼 4 条，含云台关节反馈 |
| `--topic` | 增加一个实际存在的公开感知话题，可重复。默认配置的虚拟扫描取决于两部单线激光雷达的配置 |
| `--sensors` | 列出所有标准感知输出，与 `--topic` 互斥。地面模型不导出毫米波原始回波和内部执行器 |
| `--control` | 加入车速、机器人关节目标或固定翼云台输入。四旋翼会拒绝该选项，飞行器没有车辆式速度接口 |
| `--pad` | 额外列出四旋翼识别器的 7 个结果话题。仍需实际运行 [read_pad.py](../tools/read_pad.py) |
| `--json` | 输出机器可读的接口清单。`frame_id` 为空时从真实消息或 TF 获取。该文件不能直接传给任何 `parameter_bridge` |

清单按单台动态载具生成。`fleet` 是静态展示，`dock` 另有停放和验码模式，不能简单合并两份清单。Isaac 中关闭感知、选择 RTX 对照或单独进行飞行镜像时，应按实际启动节点再裁剪。自定义车辆 TOML 必须与启动器读入的是同一份。

## 4. 话题和控制权

下表的方向以规划器为参照。观测由 ROS 2 传向 ROS 1，命令反向传递。ROS 1 标准类型写作 `包名/类型`，对应的 ROS 2 标准类型写作 `包名/msg/类型`。实际转换由编译到桥内的消息对决定。

| 范围 | 话题 | ROS 1 类型 | 方向与语义 |
|---|---|---|---|
| 共享 | `/clock` | `rosgraph_msgs/Clock` | 观测，当前仿真时间 |
| 共享 | `/tf`、`/tf_static` | `tf2_msgs/TFMessage` | 观测，静态外参按实际来源选择。当前单机飞行器清单只列动态 TF |
| 八款 | `/{机型}/map_pose` | `geometry_msgs/PoseStamped` | 观测，`frame_id=map`，仿真真值 |
| 地面 | `/{机型}/odom` | `nav_msgs/Odometry` | 观测，局部位姿默认以上电首帧归零，速度用机体系表达 |
| 飞行器 | `/{机型}/sim_local_odom` | `nav_msgs/Odometry` | 观测，局部真值独立于 PX4 估计器 |
| 四款车 | `/{rover,car,sedan,offroad}/cmd_vel` | `geometry_msgs/Twist` | 控制，`linear.x` 为 m/s，`angular.z` 为 rad/s |
| 足式 | `/{humanoid,quadruped}/joint_states`、`joint_targets` | `sensor_msgs/JointState` | 前者为观测，后者为位置目标，单位 rad |
| 地面 | `/{机型}/imu` | `sensor_msgs/Imu` | 观测，六款地面模型的基座惯性测量 |
| 地面 | `…/scan`、`…/points`、`…/detections` | `sensor_msgs/LaserScan`、`sensor_msgs/PointCloud2` | 观测，点云和检测保留各自字段布局 |
| 相机 | `…/image`、`…/depth_image`、`…/camera_info` | `sensor_msgs/Image`、`sensor_msgs/CameraInfo` | 观测，按相机能力选择，同步核对编码、步长、内参和光学帧 |
| 四旋翼 | `/quad/lidar/{up,down}/points`、`/quad/landing/…` | 点云、图像及可选识别结果 | 观测，板面相对位姿需同时检查 `pose_valid` |
| 固定翼 | `/plane/gimbal/{yaw_cmd,pitch_cmd}` | `std_msgs/Float64` | 控制，角度单位为弧度。云台关节反馈为 `sensor_msgs/JointState` |

花括号表示候选名称，省略号表示实际前缀。使用脚本获取展开后的完整名称。

### 地面模型怎样执行

- [轿车和越野车](EMBODIED.md)使用各自的轴距和轮距。人形和机器狗接收具名关节目标，执行端不接受车速输入。

- **双轮差速车**由 [node.Command](../qinglan_rover/node.py) 读取 Twist，传给 `RoverController.command(v,w,wall)`。Gazebo 节点每 40 ms 获取一次限幅后的命令，发布内部 `/rover/drive` 给差速插件。Isaac 的 [Driver](../isaac/driving.py) 调用同一核心后换算左右轮角速度。
- **四轮车**由 [drive_node](../fleet/drive_node.py) 将 Twist 和里程计交给阿克曼控制器，计算前轮转角和后轮角速度。Gazebo 使用 `/car/actuator/*`，Isaac 直接驱动关节。ROS 1 侧只控制 `/car/cmd_vel`，不跨版本回传执行器。
- 四款车默认速度指令超时均为 0.50 s，三款阿克曼车另有 0.40 s 里程计超时。保护逻辑按单调时钟计算。网关不得定时重发缓存中的最后一条速度，也不得在断线重连时回放缓存。Twist 没有时间戳，应在入口限制队列和命令寿命。
- 正常加减速按仿真时间计算，四款车的前进速度、倒车速度及转向约束见[运动参数和验证](MOTION.md)。旧规划器如只支持低速，可保留原来更低的速度上限。

### 两架飞机怎样执行

[run.py](../run.py) 中 `px4_env`、`wait_sensors`、`launch` 负责 PX4 SITL 和 Gazebo 接入。`--ros` 打开感知和位姿接口，`--dds` 启动飞控 Agent。已有通信节点时可复用原状态话题，详见[共用算法指南](PX4_IO.md)。开启通信不会自动进入 Offboard。

- 已有 ROS 2 飞控管理节点时，保留该节点。旧算法只向唯一的飞行管理端提供规划结果。使用 ROS 1 MAVROS 时可以用 [MAVROS 联合启动](PX4_MAVROS.md) 启动。两条路径只能选一个负责下发飞行目标。
- 验证 PX4 局部原点、位置和机体坐标系、空速单位、时基。`map_pose` 用 ENU，PX4 原生接口常用 NED / FRD。MAVROS 已转换的量不得再次交换坐标轴。固定翼的位置目标与空速目标分别验收。
- [飞行镜像](../isaac/flight_link.py) 用本机 UDP 同步位姿。按[双平台指南](DUAL_SIM.md)由 Gazebo 和 PX4 解算、Isaac 输出观测。镜像时避免 Gazebo 端再次开启全量 ROS 感知。固定翼需要云台反馈时另用 [mirror_gimbal.yaml](../config/mirror_gimbal.yaml) 的三条接口。每个 ROS 图只有一个有效时钟源。

## 5. 跨机混用两个 ROS 版本时的网关

`ros_gz_bridge` 处理 Gazebo Transport 与 ROS 2。`ros1_bridge` 处理 ROS 1 与 ROS 2。两个项目都有名为 `parameter_bridge` 的程序，其配置格式和职责不同。

官方 `ros1_bridge` 的动态桥按活跃端点建立连接，ROS 1 的 `rostopic echo` 无法总是独自触发桥接。参数桥可挑选话题，但普通话题按双向桥接。**本工程清单里的方向是设计要求，单靠官方参数桥的 topic 列表无法强制单向。** 原型验证时可让每个话题只有一个合法源。正式需要限制方向时，使用明确区分发布和订阅的网关，或将两侧话题重映射到隔离的中间名称，并由单向转发节点接入业务图。

| 问题 | ROS 2 端 | ROS 1 端及验收 |
|---|---|---|
| 时间 | 使用仿真时间给数据打戳。控制超时使用单调时钟 | 启动节点前设置 `/use_sim_time=true`。仿真暂停时数据时钟停止，复位后丢弃旧帧和旧命令 |
| 激光、点云和图像 | 按发布者匹配 QoS。可从 Best Effort、Volatile 和短队列开始 | 单独选择需要的流，测量队列延迟和带宽。转发订阅会激活按需生成的深度点云 |
| 速度与云台输入 | 车辆速度发布端使用 Reliable、Volatile、深度 1 | 速度输入不得锁存。关闭旧键盘或第二个规划器，断线后验证零速 |
| 静态 TF | 订阅端需要 Transient Local，核对可靠性和缓存 | ROS 1 侧锁存完整静态变换集合，晚启动 RViz 也能获取全部外参。多来源不能只保存最后一条 TFMessage |
| 动态 TF | 同一父子变换只由一个来源发布 | 沿用 `map → odom → base_link`。外部定位接管时用 `--no-map-tf`，避免重复发布 `map → odom` |
| 消息字段 | ROS 2 Python 时间为 `sec/nanosec`，CameraInfo 为 `k/d` | ROS 1 Python 为 `secs/nsecs` 和 `K/D`。自写适配器可统一用整数纳秒，保留图像步长、字节序和点云字段偏移 |
| 多车与重映射 | 六款地面模型共用 `odom`、`base_link` | 要同时运行两台动态车，需给 TF 帧及子帧加车辆前缀。只给 ROS 话题加命名空间不能消除 TF 冲突 |

**起点回归样例**　选择 `lab`，场景坐标 `(20, 78, 0.015)` 对应全图 `(-280, 78, 0.015)`。ROS 1 和 ROS 2 读到的 `map_pose` 应一致。六款地面模型的 `odom` 默认都在上电时归零。网关不得第二次叠加分区或出生点偏移。`bench`、`starter` 使用独立本地原点，见[坐标说明](COORDINATES.md)。

## 6. 已实现的原生 ROS 1 后端

[Classic 装配器](../ros1/classic.py) 复用模型、地图与 TOML，按需替换仿真插件。通过 [独立 catkin 包](../ros1/package.xml) 编译，两个版本的构建目录隔离。

```mermaid
flowchart TD
    A["地图、模型和传感器配置"] --> B["Classic 世界与启动文件"]
    B --> C["Gazebo 11 与 ROS 1 插件"]
    C -->|原始观测与里程计| D["感知处理和坐标转换"]
    D -->|地图位姿与感知| E["ROS 1 规划和轨迹跟踪"]
    E -->|cmd_vel| F["双轮或四轮控制器"]
    F -->|轮速与转角| C
    G["PX4 SITL"] <-->|Classic 飞控接口| C
```

- [地面节点](../ros1/ground.py) 调用共用数值控制器、雷达检测模型和深度投影。ROS 1 消息字段处理与 ROS 2 节点隔离。
- [位姿节点](../ros1/frames.py) 使用 Classic 的同时间戳刚体状态和里程计。六款动态地面模型都以本次上电的首帧位姿为局部参考。切换原点时清除所有跨原点缓存。详见[生命周期与里程计](LIFECYCLE.md)。
- [Classic 飞机适配](../ros1/flight.py) 从用户的 PX4 构建目录读取插件和动力学机型。ROS 1 可观测机载数据并控制固定翼云台。
- [ROS 1 验收](../ros1/check.py) 支持话题载荷检查及独立车辆的短距离试车。原生运行按 [ROS1.md](ROS1.md) 操作。以下第 7 节仅用于另行部署的跨版本桥。

## 7. 可选跨版本桥的分阶段验收

| 阶段 | 操作与完成条件 |
|---|---|
| 0 · 离线接口 | 从根目录执行 `python3 workspace.py check`。已有 SDF、USD、桥表和示例文件保持一致。[接口测试](../tests/test_ros_interfaces.py)覆盖自定义传感器、方向和拒绝内部话题 |
| 1 · 只读接入 | 在独立桥环境运行 `ros2 run ros1_bridge dynamic_bridge --print-pairs`，逐项核对已编译消息对。部署选定的转发节点后检查时钟、位姿、里程计、动态与静态 TF。先不接速度指令 |
| 2 · 双轮车闭环 | 在 `starter` 空场只接一个 ROS 1 跟踪器。低速前进、停车、断开发布者、暂停后恢复和断线重连，核对不会恢复旧速度。记录输入时间、控制输出和里程计，区分控制清零与物理刹停 |
| 3 · 四轮车与感知 | 验证阿克曼转向及里程计中断保护，再逐条增加扫描、检测和相机。确认 ROS 1 端收到的时间戳、帧、字段和数据单位与 ROS 2 一致 |
| 4 · 航空和双平台 | 核对上下点云、下视图、双码结果和可控云台。分别验收 Gazebo 和 Isaac 镜像，确保时钟和观测源唯一。PX4 飞行控制单独验收 |

桥环境搭好后，可用下列命令对照。先启动 ROS 1 Master 并设置仿真时间，再启动依赖仿真时间的节点。下方 ROS 1 观察命令假定所选话题已建立转发。

```bash
# ROS 1 终端，先设置时间
rosparam set /use_sim_time true

# 仿真主机的 ROS 2 终端，在工程根目录启动
python3 run.py rover --world lab --spawn-map -280 78 0.015 0

# 另一 ROS 2 终端
ros2 topic echo /rover/map_pose --once
ros2 topic info -v /rover/cmd_vel

# ROS 1 终端，在网关运行后检查
rostopic echo -n 1 /clock
rostopic echo -n 1 /rover/map_pose
rostopic echo -n 1 /rover/odom
rostopic info /rover/cmd_vel
```

控制输入只在显式选择并部署控制转发后才可见。离线测试和安装检查不覆盖 DDS 跨发行版通信、ROS 1 回调、原生物理和飞行闭环。

## 官方资料

- [ROS 1 生命周期](https://index.ros.org/r/ros/) · [ros1_bridge 系统支持、参数桥及静态 TF 配置](https://github.com/ros2/ros1_bridge) · [消息映射规则](https://github.com/ros2/ros1_bridge/blob/master/doc/index.rst)
- [Gazebo 与 ROS 版本组合](https://gazebosim.org/docs/harmonic/ros_installation/) · [Isaac Sim 5.1 的 ROS 2 环境](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_ros.html)
- [PX4 v1.16 与 ROS 1 MAVROS](https://docs.px4.io/v1.16/en/ros/mavros_installation)
