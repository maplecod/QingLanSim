# 青岚双平台仿真运行指南

> [双版本使用手册](ROS_USAGE.html) · [ROS 1 Noetic](ROS1.md) · [ROS 2 Jazzy](ROS2.md) · [算法接入](ROS_DEVELOPMENT.md)
>
> 本页的 ROS 2 示例适用于 Harmonic 或 Isaac Sim。Classic 请按 ROS 1 手册使用 `--ros1`。

![双肋钢拱桥、入口、山洞剖切和试车道路](images/Terrain_View.jpg)

本工程保留原有场地与坐标，并在城市东侧接入 600 × 600 m 的越野与山洞试验区。两个平台读取同一套米制几何，双轮车共用 [差速配置](../config/rover.toml)，四轮车共用 [阿克曼控制算法](../fleet/controller.py) 和 [传感器配置](../config/car.toml)。新试验区可独立运行，不必先加载城市、机场和山区。

## 1　选择入口

两个后端都读取同一份 [起点配置](../config/spawn.toml)，使用 `--spawn-file config/spawn.toml` 选择当前机型的分区和全图位姿。也可用 `--world cave --spawn-map 1500 18 0.015 90`。动态模式的 ROS 2 接口统一为 `/{机型}/map_pose`，与原始里程计并存，详见 [全图坐标与 TF](COORDINATES.md)。

| 使用目的 | 入口 | 运行条件 |
|---|---|---|
| 离线看地图、漫游与洞穴剖面 | [Terrain_3D.html](previews/Terrain_3D.html) | 支持 WebGL 2 和 gzip 解压的现代桌面浏览器 |
| 检查载具外形、碰撞体和云台 | [Fleet_3D.html](previews/Fleet_3D.html) | 离线浏览器 |
| 在 Isaac Sim 单独看全部新地形 | [Qinglan_Highlands.usda](../isaac/Qinglan_Highlands.usda) | File → Open，已内嵌几何、材质、光照和静态碰撞 |
| 在 Isaac Sim 看完整地图 | [qinglan.usda](../isaac/stages/qinglan.usda) | 保留整个 isaac 目录的 assets 和 stages 相对结构 |
| 在 Gazebo 单独看新增地图 | [highlands.sdf](../worlds/highlands.sdf) | Gazebo Harmonic，保留 worlds/meshes |
| 在 Gazebo 看完整地图 | [qinglan.sdf](../worlds/qinglan.sdf) | 原始坐标未变，新增东部道路连接 |
| 使用传感器、车控和飞机 | 后文两个启动脚本 | 直接打开场景只加载资产。ROS、控制器和飞行同步由脚本提供 |

以下命令均从工程根目录执行。建议使用 Ubuntu 24.04、Gazebo Harmonic、ROS 2 Jazzy、Isaac Sim 5.1。Python 入口按 Isaac Sim 5.1 API 编写，未测试其他版本。脚本里的 `ISAAC` 表示本机解压的 Isaac Sim 根目录。

### 八款模型同场查看

[智能驾驶与具身机器人](EMBODIED.md)介绍 `sedan`、`offroad`、`humanoid`、`quadruped`。在 Harmonic 可运行 `python3 run.py humanoid --world starter`，在 Isaac Sim 可运行 `"$ISAAC/python.sh" run_isaac.py humanoid --world starter --ros`。另开 ROS 2 终端执行 `python3 tools/posture.py humanoid wave` 测试关节。

在 Gazebo 终端运行 `python3 run.py fleet`，或在 Isaac Sim 终端运行 `"$ISAAC/python.sh" run_isaac.py fleet`。同一组米制坐标把八款模型并排放在全图中央道路，便于比较车宽、机翼、起降板和安装位置。此入口固定载具，不启动 ROS 2、PX4 或传感器数据流。分别仿真时使用下文对应机型。

### 车顶精准降落标定

在 Gazebo 运行 `python3 run.py dock --start check --pad-distance 1 --pad-reader`，或在 Isaac Sim 终端运行 `"$ISAAC/python.sh" run_isaac.py dock --start check --pad-distance 1 --ros` 并在另一个 ROS 2 终端运行 `python3 tools/read_pad.py`。同一时刻只运行一个识别器。两端共用 560 mm 和 64 mm 两级 ArUco 码，位置、坐标轴与验证说明见 [LANDING.md](LANDING.md)。规划和控制接口见 [PLANNING.md](PLANNING.md)。

## 2　从同一位置开始试车

### 双轮差速车

两个环境共用 [rover.toml](../config/rover.toml)，也可用 `--config config/multi.toml` 加载多设备方案。以下命令分属不同终端，任选其一。

```bash
# Gazebo，先加载 ROS 2 Jazzy
python3 run.py rover --world cave --site cave_spine

# Isaac Sim，使用自带 Python 和 ROS 2 桥
"$ISAAC/python.sh" run_isaac.py rover --world cave --site cave_spine --ros
```

另开 ROS 2 终端运行 `python3 tools/keyboard.py rover --speed 0.3 --radius 1`。使用 `/rover/cmd_vel` 发送速度，订阅 `/rover/odom` 与 [差速车话题表](ROVER.md) 中的激光、毫米波和 RGB-D 输出。Gazebo 的差速插件计算轮式里程计，Isaac Sim 用起始车体坐标系下的刚体位姿和差分速度。两者的车轮打滑误差模型不同。Isaac Sim 的控制直接写入物理关节，Gazebo 桥的 `/rover/drive` 不作为跨平台控制入口。

### 四轮车

Gazebo 和 Isaac 分别使用以下入口。使用同一组控制和传感器话题时一次只开启一个车控实例，防止时钟和里程计重名。

**Gazebo。** 系统终端加载 ROS 2 环境，安装和 PX4 准备见 [载具文档](VEHICLES.md)。

```bash
source /opt/ros/jazzy/setup.bash
python3 run.py car --world highlands --site arch_bridge
```

**Isaac Sim。** 新开终端使用安装包自带 Python 3.11 和内置 ROS 2 Jazzy。避免在这个终端预先加载系统 Python 3.12 的 ROS 2 环境。控制与物理使用 PhysX，车控不需要 Gazebo。

```bash
export ISAAC="$HOME/isaacsim"
"$ISAAC/python.sh" run_isaac.py car --world highlands --site arch_bridge --ros
```

**键盘与反馈。** 在另一系统终端执行以下命令。两端使用同一 ROS_DOMAIN_ID。W 前进、S 倒车、Q / E 左右转弯前进、空格给零速、X 退出。也可以用自己的节点持续发布 `/car/cmd_vel`，Twist 的 linear.x 为车速，angular.z 为横摆角速度。

```bash
source /opt/ros/jazzy/setup.bash
python3 tools/keyboard.py --speed 0.6 --radius 3
```

可在其他 ROS 终端查看 `ros2 topic echo /car/odom --once` 和 `ros2 topic hz /car/lidar/front/scan`。默认指令超时为 0.5 s。Isaac 的 `--no-sensors` 可与 `--ros` 组合，先只看车控和里程计。未传 `--ros` 时不会收取 ROS 驾驶命令。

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
| 里程计 | OdometryPublisher | 根据后轴坐标系相邻仿真帧的位姿计算车体线速度、角速度，发布 `/car/odom`、TF 和 `/clock` |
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

同一主机上使用三个终端，全部进入工程目录。飞机姿态来自 Gazebo 和 PX4，单向传到 Isaac Sim。下面从四旋翼示范。先打开两端对应场景，确保 PX4 已构建。

```bash
# 终端 A，系统 Python 和 Gazebo，不附加 --ros
python3 run.py quad --world highlands --site cave_flight --px4 "$HOME/PX4-Autopilot"

# 终端 B，系统 Python，需支持 gz.transport13 与 gz.msgs10
python3 isaac/flight_link.py quad

# 终端 C，Isaac Sim 自带 Python
"$ISAAC/python.sh" run_isaac.py quad --world highlands --site cave_flight --ros
```

A 和 B 使用相同 GZ_PARTITION。B 默认向本机 127.0.0.1 的 UDP 19460 端口发送模型及全部刚体的同一时刻位姿，C 只使用最新完整帧，并关闭镜像机体自身的二次物理求解。如需指定端口，在 B、C 同时设置 `--port`。没有新姿态时，C 停止更新飞行镜像时钟与传感器。此前只打开 USD 演示文件只能检查模型，无法启动 PX4。

固定翼将 A、C 改为 `plane --world airport`，保留各自的 `--px4` 和 `--ros`，去掉 `--site`。B 使用 `python3 isaac/flight_link.py plane`。云台可在 Gazebo 环境用 `python3 tools/gimbal.py --yaw 0 --pitch 0`。若要同时使用 [滑杆控制窗口](../tools/gimbal_view.py)，在系统 ROS 2 终端单独桥接下面三条控制与反馈话题。图像由 Isaac 发布。

```bash
source /opt/ros/jazzy/setup.bash
ros2 run ros_gz_bridge parameter_bridge --ros-args -p "config_file:=$PWD/config/mirror_gimbal.yaml"
# 在另一 ROS 终端启动
python3 tools/gimbal_view.py
```

## 6　重建和核验

从 [南区生成器](../terrain/course.py)、[山洞生成器](../terrain/cave.py) 与原有 SDF 地图生成场景。[USD 导出器](../isaac/export.py) 转换同一份碰撞几何与网格，按地块复用。八款模型由 [车辆导出器](../isaac/vehicles.py) 读取共享定义。文件格式为米制、Z 向上、右手系。新地形同时具有两端的显示网格和物理碰撞。

城市和东区从同一个生成入口构建，使用 [工作空间脚本](../workspace.py) 重建地图、预览与八款模型。

```bash
# Python 3.11+ 和 NumPy，重建双平台地图、模型与预览
python3 workspace.py build
python3 workspace.py check

# 在相应仿真环境分别做原生检查
python3 tools/verify_native.py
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