# 青岚双平台仿真运行指南

> [双版本使用手册](ROS_USAGE.html) · [ROS 1 Noetic](ROS1.md) · [ROS 2 Humble / Jazzy](ROS2.md) · [算法接入](ROS_DEVELOPMENT.md)
>
> 本页的 ROS 2 示例适用于 Harmonic 或 Isaac Sim。Classic 请按 ROS 1 手册使用 `--ros1`。

![双肋钢拱桥、入口、山洞剖切和试车道路](images/Terrain_View.jpg)

本工程保留原有场地与坐标，并在城市东侧接入 600 × 600 m 的越野与山洞试验区。两个平台读取同一套米制几何，双轮车共用 [差速配置](../config/rover.toml)，四轮车共用 [阿克曼控制算法](../fleet/controller.py) 和 [传感器配置](../config/car.toml)。新试验区可独立运行，不必先加载城市、机场和山区。

## 1　选择入口

两个后端都读取同一份 [起点配置](../config/spawn.toml)，使用 `--spawn-file config/spawn.toml` 选择当前机型的分区和全图位姿。也可用 `--world cave --spawn-map 1500 18 0.015 90`。动态模式的 ROS 2 接口统一为 `/{机型}/map_pose`，与地面模型的局部里程计 `/{机型}/odom` 并存，详见 [全图坐标与 TF](COORDINATES.md)。

**默认自动上电**，无需单独操作。手动模式在启动命令上加 `--power manual`。另开系统终端运行 `python3 tools/lifecycle.py --panel`，在本机选择会话。飞行镜像有 Gazebo 和 Isaac 两个会话，前者负责物理仿真及 SITL，后者只影响本地镜像和感知。镜像复位不移动 Gazebo 飞行器。详见[各后端支持的操作](LIFECYCLE.md)。

| 使用目的 | 入口 | 运行条件 |
|---|---|---|
| 离线看地图、漫游与洞穴剖面 | [Terrain_3D.html](previews/Terrain_3D.html) | 支持 WebGL 2 和 gzip 解压的现代桌面浏览器 |
| 检查载具外形、碰撞体和云台 | [Fleet_3D.html](previews/Fleet_3D.html) | 离线浏览器 |
| 在 Isaac Sim 单独看全部新地形 | [Qinglan_Highlands.usda](../isaac/Qinglan_Highlands.usda) | File → Open，已内嵌几何、材质、光照和静态碰撞 |
| 在 Isaac Sim 看完整地图 | [qinglan.usda](../isaac/stages/qinglan.usda) | 保留整个 isaac 目录的 assets 和 stages 相对结构 |
| 在 Gazebo 单独看新增地图 | [highlands.sdf](../worlds/highlands.sdf) | Gazebo Harmonic，保留 worlds/meshes |
| 在 Gazebo 看完整地图 | [qinglan.sdf](../worlds/qinglan.sdf) | 原始坐标未变，新增东部道路连接 |
| 使用传感器、车控和飞机 | 后文两个启动脚本 | 直接打开场景只加载资产。ROS、控制器和飞行同步由脚本提供 |

以下命令均从工程根目录执行。系统 ROS 2 和 Gazebo 的安装步骤见 [ROS 2 手册第 2 节](ROS2.md)。Isaac Sim 入口按 5.1 API 编写，未测试其他版本。

| 平台 | Ubuntu 22.04 | Ubuntu 24.04 |
|---|---|---|
| 系统 ROS 2 | Humble，Python 3.10，补装 `python3-tomli` | Jazzy，Python 3.12 |
| Gazebo Harmonic | OSRF 提供的 `ros-humble-ros-gzharmonic`，避免混装面向 Fortress 的默认桥 | `ros-jazzy-ros-gz` |
| Isaac Sim 5.1 | 内置 Humble，Python 3.11 | 内置 Jazzy，Python 3.11 |

**系统终端**用于 Gazebo、PX4、ROS 2 工具及算法。每个终端只加载对应系统的一套 ROS 2。本文使用仿真域 42，已有配置时改成实际域号。实机域 0 也是示例，须与实际飞控一致，注意隔离仿真与实机。

```bash
# Ubuntu 22.04
source /opt/ros/humble/setup.bash
# Ubuntu 24.04 改为下面一行，跳过上面的 Humble 命令
# source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42
```

**Isaac 终端**使用独立环境。新开一个未加载系统 ROS、PX4 工作区或 Conda 的终端，按安装位置修改 `ISAAC`。只在这里使用 Isaac 的 `python.sh`。启用 `--ros` 时启动器会打开内置桥，按系统自动选择内置库。无需在这个终端加载系统 ROS 或 PX4 的 `setup.bash`。手动选择内置库的方法见 [Isaac Sim 5.1 说明](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_ros.html)。

```bash
export ISAAC="$HOME/isaacsim"
test -x "$ISAAC/python.sh"
export ROS_DOMAIN_ID=42
```

### 八款模型同场查看

[智能驾驶与具身机器人](EMBODIED.md)介绍 `sedan`、`offroad`、`humanoid`、`quadruped`。在 Harmonic 可运行 `python3 run.py humanoid --world starter`，在 Isaac Sim 可运行 `"$ISAAC/python.sh" run_isaac.py humanoid --world starter --ros`。另开 ROS 2 终端执行 `python3 tools/posture.py humanoid wave` 测试关节。

在 Gazebo 终端运行 `python3 run.py fleet`，或在 Isaac Sim 终端运行 `"$ISAAC/python.sh" run_isaac.py fleet`。同一组米制坐标把八款模型并排放在全图中央道路，便于比较车宽、机翼、起降板和安装位置。此入口固定载具，不启动 ROS 2、PX4 或传感器数据流。分别仿真时使用下文对应机型。

### 车顶精准降落标定

在 Gazebo 运行 `python3 run.py dock --start check --pad-distance 1 --pad-reader`，或在 Isaac Sim 终端运行 `"$ISAAC/python.sh" run_isaac.py dock --start check --pad-distance 1 --ros` 并在另一个 ROS 2 终端运行 `python3 tools/read_pad.py`。同一时刻只运行一个识别器。两端共用 560 mm 和 64 mm 两级 ArUco 码，位置、坐标轴与验证说明见 [LANDING.md](LANDING.md)。规划和控制接口见 [PLANNING.md](PLANNING.md)。

## 2　从同一位置开始试车

### 双轮差速车

两个环境共用 [rover.toml](../config/rover.toml)，也可用 `--config config/multi.toml` 加载多设备方案。以下命令分属不同终端，任选其一。

```bash
# Gazebo，使用第 1 节的系统终端
python3 run.py rover --world cave --site cave_spine
```

```bash
# Isaac Sim，使用第 1 节的 Isaac 终端
"$ISAAC/python.sh" run_isaac.py rover --world cave --site cave_spine --ros
```

另开 ROS 2 终端运行 `python3 tools/keyboard.py rover --speed 0.3 --radius 1`。使用 `/rover/cmd_vel` 发送速度，订阅 `/rover/odom` 与 [差速车话题表](ROVER.md) 中的激光、毫米波和 RGB-D 输出。Gazebo 的差速插件计算轮式里程计，Isaac Sim 用起始车体坐标系下的刚体位姿和差分速度。两者的车轮打滑误差模型不同。Isaac Sim 的控制直接写入物理关节，Gazebo 桥的 `/rover/drive` 不作为跨平台控制入口。

### 四轮车

Gazebo 和 Isaac 分别使用以下入口。使用同一组控制和传感器话题时一次只开启一个车控实例，防止时钟和里程计重名。

**Gazebo** 使用第 1 节的系统终端。

```bash
python3 run.py car --world highlands --site arch_bridge
```

**Isaac Sim** 使用第 1 节的 Isaac 独立终端。控制与物理使用 PhysX，车控不需要 Gazebo。

```bash
"$ISAAC/python.sh" run_isaac.py car --world highlands --site arch_bridge --ros
```

**键盘与反馈。** 在另一系统终端执行以下命令。两端使用同一 ROS_DOMAIN_ID。W 前进、S 倒车、Q / E 左右转弯前进、空格给零速、X 退出。也可以用自己的节点持续发布 `/car/cmd_vel`，Twist 的 linear.x 为车速，angular.z 为横摆角速度。

```bash
python3 tools/keyboard.py car --speed 0.6 --radius 3
```

可在其他 ROS 终端查看 `ros2 topic echo /car/odom --once --qos-reliability best_effort` 和 `ros2 topic hz /car/lidar/front/scan`。默认指令超时为 0.5 s。Isaac 的 `--no-sensors` 可与 `--ros` 组合，先只看车控和里程计。未传 `--ros` 时不会收取 ROS 驾驶命令。

## 3　越野区与回音峡

[试验段参数与参考线](../terrain/sites.json) 保存了 20 条路线。运行 `python3 -m terrain.sites` 可查看起点坐标与偏航角。两个启动器共用 `--site` 参数。它只设置初始位置和朝向，参考线不会自动下发。

| 内容 | 试验段 | 实际设计 |
|---|---|---|
| 四档台阶 | `steps_02`、`steps_05`、`steps_09`、`steps_15` | 每级 2、5、9、15 cm，单级踏面长 1.35 m，各 8 级上行和 8 级下行 |
| 碎石 | `gravel_1`、`gravel_2`、`gravel_3`、`bypass` | 15～32、34～66、67～125 mm 三档共 924 个独立固定碰撞体，另有一条绕行道。细小装饰石不单独碰撞 |
| 纵坡 | `grade_04`、`grade_08`、`grade_15`、`grade_25` | 峰值纵坡 4%、8%、15%、25%，包含渐变接坡。这些数值为高差与水平长度之比 |
| 双肋钢拱桥 | `arch_bridge` | 桥面高 8.4 m、宽 10.4 m，桥下最小净高 7.345 m |
| 木栈桥及下穿路 | `timber_bridge`、`under_bridges` | 木桥高 3.2 m、宽 3.6 m，桥下最小净高 2.765 m，南北向路可依次穿过两桥 |
| 穿山干道 | `cave_spine`、`cave_cross` | 南北参考线约 322 m，东西长廊约 590 m |
| 洞内环路 | `cave_west`、`cave_east` | 西环约 498 m，东环约 402 m，有低洞、岔路、石笋、天井和水池 |
| 洞厅穿飞 | `cave_flight` | 约 320 m，参考高度 3.15 m。四旋翼从地面开始，不自动起飞 |

台阶、斜坡和碎石用于比较通行能力。巡检车 `car` 默认车轮半径 14.5 cm，最高一级台阶达到 15 cm，可能无法越过。建议按小台阶、细碎石、缓坡、双桥再到复杂洞穴的顺序测试。该车激光扫描面距地约 51 cm，低矮障碍应结合深度相机判断。碎石没有滚动，轮胎没有柔性变形。洞内几何遮挡不会自动变成 GNSS 失锁、无线衰减或照明故障。

山洞使用 12,400 个三角形的静态碰撞网格，保留四个侧向出入口和两个贯通天井。山顶最高约 47.91 m，中央洞厅局部顶高约 20.15 m，西环低洞样点净高约 2.66 m。浏览器的 2.15 m 水平剖切只影响预览。路线按净空包络验证，未进行车辆越障或飞行稳定性实测。

| 地图名 | 内容 | 坐标 |
|---|---|---|
| highlands | 南侧试车区和北侧回音峡 | 区域局部坐标，原点在中央公路 |
| course | 单独载入南区 | 与 highlands 共原点 |
| cave | 单独载入北区 | 与 highlands 共原点 |
| qinglan | 原 2,400 × 1,800 m 场景和东侧扩建区 | 新区局部 X 加 1,500 m，Y 与 Z 不变。全图非矩形，地面面积约 4.68 km² |

例如，洞口试车可用 `python3 run.py car --world cave --site cave_spine` 或 `"$ISAAC/python.sh" run_isaac.py car --world cave --site cave_spine --ros`。局部车位为 (0, 18, 0.015) m，朝北。全图同一点为 (1500, 18, 0.015) m，使用 `--world qinglan --site cave_spine` 会自动换算。独立世界的地理原点重新起算，迁移经纬度任务时需核对坐标基准。

## 4　传感器和控制的对应关系

| 功能 | Gazebo | Isaac Sim |
|---|---|---|
| 双轮车 | DiffDrive 差速插件及 ROS 2 速度限幅、超时停车 | PhysX 左右轮独立速度驱动，复用轮距、半径、车速与超时参数 |
| 四轮车 | 原生车辆关节插件 | USD Physics 关节、真实惯量和接触，PhysX 执行转角与轮速。控制器共用 `fleet/controller.py` |
| 巡检车里程计 | 从 OdometryPublisher 输出计算上电相对位姿，保留机体系速度 | 相对首帧后轴位姿，速度由相邻仿真帧计算 |
| ROS 2 时钟 | 单独运行时由 `ros_gz_bridge` 传入 `/clock` | 地面场景使用 PhysX 仿真时间，飞行镜像使用 Gazebo 姿态帧时间。镜像时由 Isaac 单独发布 `/clock` |
| 激光雷达 | GPU LiDAR | 默认使用 PhysX 碰撞射线，自身碰撞会遮挡。两端采用同一套角度、量程和外参，ROS 端合并方法相同 |
| 毫米波雷达 | GPU 射线和检测级近似 | 默认使用 PhysX 射线和相同的回波分箱、噪声及帧间速度近似 |
| RGB-D、下视和云台相机 | Gazebo 渲染 | Replicator RGB 及轴向深度产品。图像时间戳是读取帧时刻，可能存在渲染延迟 |
| 四旋翼、固定翼 | PX4 SITL 及原有电机、舵面和气动插件 | 收取模型和各刚体的位姿，渲染视角并输出机载感知。未移植原生飞行动力学求解器 |
| 车顶停机 | `run.py dock` 支持车控和 PX4 同场 | `run_isaac.py dock --ros` 支持车控及被动停放接触，当前不驱动四旋翼起飞 |

四轮车传感器具体话题见 [载具及控制说明](VEHICLES.md)。用 `--config config/car.toml` 可在两端选用同一配置。车辆自编控制器仍以弧度为输入，Isaac 适配器换算成度制关节目标。接触解算、轮胎打滑、视频噪声与帧率可能不同。两端不要共用同名里程计、时钟和控制发布者做无隔离的并行试验。

**可选 RTX 对照。** 需要支持 RTX 的显卡与相应传感器扩展。下例在两处既有安装位姿额外创建 OmniLidar 与 OmniRadar，保持默认话题不变。Isaac 自带配置可能需要下载 NVIDIA 对应传感器资产。

```bash
"$ISAAC/python.sh" run_isaac.py car --world highlands --ros --rtx lidar_front --rtx radar_front
```

附加的 XYZ 点云分别为 `/car/lidar/front/rtx_points`、`/car/radar/front/rtx_points`。默认激光配置为 Example_Rotary，使用 `--rtx-lidar-profile` 可指定其他已安装配置。对照通道按共同量程与视场裁切，单线激光取水平附近 ±1.5°，保留每个渲染帧的实际回波，不插补成 541 线。角分辨率、扫描节拍和材料响应取决于原生配置。通用 RTX 雷达只输出 XYZ 回波，未进行特定毫米波雷达标定。主话题仍采用上表的近似模型。

## 5　PX4 机体在 Isaac Sim 中同步

四车在两个后端都按车型配置限制前进、倒车、加减速和转向。飞行器的速度约束由 Gazebo 一侧启动的 PX4 SITL 处理。四旋翼水平速度上限为 20 m/s，固定翼校准空速上限为 60 m/s。Isaac Sim 只接收飞机位姿并生成观测，不能仅凭镜像轨迹推断固定翼空速。详见[运动参数和验证方法](MOTION.md)。

同一主机上按 A、B、C 顺序启动，三个终端都进入工程根目录。A 运行 Gazebo 和 PX4，B 通过本机 UDP 转发位姿，C 运行 Isaac Sim 并发布 ROS 2 数据。下面以四旋翼为例。先按 [PX4 安装指南](PX4_SETUP.md) 准备 SITL、Agent 和 `px4_msgs`。只做镜像且已经编译 PX4 时，可使用原有 `PX4_HOME`，省略下方 PX4 环境脚本和 `--dds`。

### 终端 A · 飞行动力学和飞控

使用第 1 节的系统终端。以下假设使用默认安装目录。`--dds` 仅启动本次 SITL 的 Agent，默认 UDP 8888。已有 Agent 时请去掉该选项。**镜像模式下终端 A 省略 `--ros`**，由 C 负责 ROS 2 载荷、位姿和时钟。

```bash
source "$HOME/.local/share/qinglan/px4/$ROS_DISTRO/setup.bash"
export ROS_DOMAIN_ID=42
python3 run.py quad --world highlands --site cave_flight --dds
```

### 终端 B · 姿态转发

使用系统 Python。与 A 保持相同的 `GZ_PARTITION`。先确认 Gazebo Harmonic 的 Python 绑定可用。

```bash
python3 -c "from gz.transport13 import Node; from gz.msgs10.pose_v_pb2 import Pose_V"
python3 isaac/flight_link.py quad
```

[位姿同步脚本](../isaac/flight_link.py) 从 `/model/ql_quad/pose` 读取机体和部件位姿，经 127.0.0.1 的 UDP 19460 向 C 转发。这个端口与 Agent 独立。修改时在 B 和 C 的命令中同时指定相同的 `--port`。

### 终端 C · 镜像和感知

使用第 1 节的 Isaac 独立终端，机型、地图、起点须与 A 一致。`--dds` 只属于 A 的 `run.py`。

```bash
"$ISAAC/python.sh" run_isaac.py quad --world highlands --site cave_flight --ros
```

C 使用最新的完整姿态帧，关闭镜像机体的二次物理求解。姿态流中断时，镜像时钟和传感器停止更新。单独打开 USD 文件只显示资产。

### 另一个系统终端 · 验收数据

先按第 1 节加载系统 ROS 2，保持仿真域一致。`/clock` 应只有一个发布者。`/quad/map_pose` 是场景中的地图系真值。飞控局部位置、姿态和状态由 DDS 链路提供。

```bash
ros2 topic info -v /clock
ros2 topic echo /clock --once --qos-reliability best_effort
ros2 topic echo /quad/map_pose --once
ros2 topic echo /quad/landing/image --once --no-arr --qos-reliability best_effort
```

已接入原生飞控 DDS 时，在此系统终端加载同版消息环境，再检查飞控与载荷。

```bash
source "$HOME/.local/share/qinglan/px4/$ROS_DISTRO/setup.bash"
python3 tools/px4_io.py sim quad --payload
```

[共用接口](PX4_IO.md) 默认 `sim.use_sim_time=false`，使用 PX4 DDS 时间同步。RViz2 和跟随场景的节点使用 `use_sim_time:=true`。融合两种来源前先核对时间基准。若要统一使用场景时钟，请按 [ROS 2 手册第 8 节](ROS2.md) 协同调整 SITL 的 `UXRCE_DDS_SYNCT` 与仿真配置。

### 固定翼和云台

先关掉四旋翼实例。保持各终端分工和环境，分别改用以下三条命令。固定翼场景不带 `--site`。

| 终端 | 命令 |
|---|---|
| A · Gazebo 与 PX4 | `python3 run.py plane --world airport --dds` |
| B · 姿态转发 | `python3 isaac/flight_link.py plane` |
| C · Isaac Sim | `"$ISAAC/python.sh" run_isaac.py plane --world airport --ros` |

检查飞控和图像可用 `python3 tools/px4_io.py sim plane --require /plane/gimbal/image`。云台运动由 Gazebo 执行，图像和内参由 Isaac 发布。需要 [滑杆控制窗口](../tools/gimbal_view.py) 或运行 `python3 tools/px4_io.py sim plane --payload` 时，请另开与 A 同分区、与 C 同域的系统终端。只桥接两轴指令与关节反馈，避免重复发布图像或时钟。

```bash
ros2 run ros_gz_bridge parameter_bridge --ros-args -p "config_file:=$PWD/config/mirror_gimbal.yaml"
```

保持这条桥运行，在其他系统终端检查 `/plane/gimbal/joint_states`，再运行 `python3 tools/gimbal_view.py`。直接使用 Gazebo Transport 时也可用 `python3 tools/gimbal.py --yaw 0 --pitch 0`，两种方式不要同时发指令。

## 6　重建和核验

从 [南区生成器](../terrain/course.py)、[山洞生成器](../terrain/cave.py) 与原有 SDF 地图生成场景。[USD 导出器](../isaac/export.py) 转换同一份碰撞几何与网格，按地块复用。八款模型由 [车辆导出器](../isaac/vehicles.py) 读取共享定义。文件格式为米制、Z 向上、右手系。新地形同时具有两端的显示网格和物理碰撞。

城市和东区从同一个生成入口构建，使用 [工作空间脚本](../workspace.py) 重建地图、预览与八款模型。重建检查使用 Python 3.11 及以上和 NumPy。Ubuntu 22.04 可用独立解释器做离线重建，启动 ROS 2 Humble 场景时仍使用系统 Python 3.10。

```bash
# Python 3.11+ 和 NumPy，重建双平台地图、模型与预览
python3 workspace.py build
python3 workspace.py check
```

```bash
# 系统终端，检查 Harmonic SDF
python3 tools/verify_native.py
```

```bash
# Isaac 独立终端
"$ISAAC/python.sh" tools/check_usd.py
"$ISAAC/python.sh" run_isaac.py car --drive-test --headless
```

`--drive-test` 仅在标定空场运行，先静置、后以 0.55 m/s 短程直行、再给零速，5 秒后检查 X 位移及横向偏差。资产入口在 [isaac/stages](../isaac/stages)，包含 17 张地图和 8 个带载具的示例，另有单文件独立试验区。完整地图约 101 万个可视三角形、8,632 个碰撞体，首次联调建议使用独立分区。

**本次验证范围。** 离线测试包括从 SDF 与 USD 导出数据核对碰撞数量、网格索引、引用、接口、关节、相机与同位置起点，并测试车载控制、感知模拟消息及本机姿态传输。工作环境未提供 Isaac Sim、OpenUSD 的 pxr、Gazebo、ROS 2 或 PX4。尚未完成原生打开、实车越障、飞行同步、RTX 回波或性能验证。

### 实现依据

- [Isaac Sim 5.1 ROS 2 环境与内置库](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_ros.html)
- [Isaac Sim 物理与场景设置](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/python_scripting/environment_setup.html)
- [RTX 激光](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/sensors/isaacsim_sensors_rtx_lidar.html)、[RTX 雷达](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/sensors/isaacsim_sensors_rtx_radar.html)和[回波读取](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/sensors/isaacsim_sensors_rtx_annotators.html)
- [Gazebo PosePublisher](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1PosePublisher.html) 与 [Python 传输接口](https://gazebosim.org/api/transport/13/python.html)
