# 青岚 · 地空机器人仿真

[ROS 1 与 ROS 2 使用手册](docs/ROS_USAGE.html) · [打开离线仿真指南](青岚仿真指南.html) · [八款模型](docs/previews/Fleet_3D.html) · [全图漫游](docs/previews/Qinglan_3D.html) · [山洞剖面](docs/previews/Terrain_3D.html) · [差速车传感器](docs/previews/Rover_3D.html)

双轮差速车、四轮巡检车、轿车、越野车、人形机器人、机器狗、四旋翼和固定翼共用一套地图。双击根目录的 **青岚仿真指南.html** 选择平台、载具、场景和起点，复制生成的启动命令。三维预览可离线使用，物理仿真需要配置对应的仿真器。下文命令均从工程根目录执行。

**第一次使用**可双击 [ROS_USAGE.html](docs/ROS_USAGE.html)。先选“查看场景”浏览模型和地图，再按系统进入对应分册。准备接自己的程序时，用[话题查询](docs/ROS_USAGE.html#topics)核对机型和消息类型，跟做[山洞入口定位实验](docs/ROS_DEVELOPMENT.md)。

| 要做的事 | 入口 | 详细说明 |
|---|---|---|
| 启动 Gazebo 或 Isaac Sim | [run.py](run.py) · [run_isaac.py](run_isaac.py) | [双平台运行指南](docs/DUAL_SIM.md) |
| 仿真上电、暂停、复位和恢复 | [启动配置](config/lifecycle.toml) · [本地面板](tools/lifecycle.py) | [生命周期与里程计](docs/LIFECYCLE.md) |
| 选择场景、设出生点 | [区域边界](maps/zones.json) · [起点配置](config/spawn.toml) | [12 区左下角和中心](docs/MAP.md) · [坐标转换](docs/COORDINATES.md) |
| 调传感器、接车控和 PX4 | [车型配置](config/) · [八款模型](models/) | [差速车](docs/ROVER.md) · [四轮车与飞行器](docs/VEHICLES.md) |
| 核对限速、转弯、制动和飞行约束 | [车辆配置](config/) · [飞行配置](config/flight.toml) | [运动参数、运行流程与新增机型](docs/MOTION.md) |
| PX4 仿真与实机共用算法 | [安装助手](tools/px4_setup.py) · [话题配置](config/px4_io.json) | [Ubuntu 22.04 / 24.04 共用节点](docs/PX4_IO.md) · [20.04 MAVROS](docs/PX4_MAVROS.md) |
| 智能驾驶和具身机器人 | [轿车与越野车](fleet/road.py) · [人形与机器狗](fleet/legged.py) | [配置、传感器、控制和试验](docs/EMBODIED.md) · [姿态工具](tools/posture.py) |
| 接入规划器、测试降落标记 | [规划示例](tools/planner_demo.py) · [标记识别](tools/read_pad.py) | [控制话题](docs/PLANNING.md) · [双码降落板](docs/LANDING.md) |
| 使用 ROS 1 Noetic | [第一次编译](ros1/build.sh) · [原生节点](ros1/) · [验收](ros1/check.py) | [Gazebo Classic 11 指南](docs/ROS1.md) · [双版本架构](docs/ROS_COMPAT.md) |
| 使用 ROS 2 Humble / Jazzy | [Gazebo Harmonic](run.py) · [Isaac Sim 5.1](run_isaac.py) | [安装、启动、RViz2、控制和录包](docs/ROS2.md) |
| 接入自己的 ROS 1 或 ROS 2 程序 | [分版本代码与实验](docs/ROS_DEVELOPMENT.md) · [话题清单](tools/ros_interfaces.py) | [按机型查方向和类型](docs/ROS_USAGE.html#topics) |
| 重建或检查工程 | [workspace.py](workspace.py) · [Windows 双击检查](scripts/Check_Workspace.cmd) | [重建和检查](#重建和检查) |

## 启动与复位

**默认自动上电。** 日常仿真沿用原命令。要先布置算法再启动传感器，可用 `python3 run.py car --world starter --power manual`，在另一终端运行 `python3 tools/lifecycle.py car --panel`，点击“上电”。不使用图形界面时执行 `python3 tools/lifecycle.py car on`。Classic 和 Isaac Sim 的控制命令分别追加 `--backend classic`、`--backend isaac`。

六款地面模型的 ROS 里程计默认以本次上电首帧为零点。里程计归零保留车辆当前位置，复位回到本次场景的出生点并重新上电。PX4 的估计原点独立，上电不会自动解锁。保存与恢复范围因后端而异，见[生命周期与里程计](docs/LIFECYCLE.md)。

## 运动参数速查

四款车的前进速度指令上限均为 **30 m/s**。倒车速度上限按车型区分，差速车 1.5 m/s、巡检车 3 m/s、轿车 15 m/s、越野车 10 m/s。侧向加速度限制为 3 m/s²。以 30 m/s 等速转弯，半径至少 300 m，狭窄路段需要提前减速。人形机器人、机器狗继续使用各自的关节限制。

仿真四旋翼的水平速度设定值上限为 **20 m/s**，固定翼的校准空速设定值上限为 **60 m/s**。巡航速度保持独立。默认静止启动，实际速度还受执行器、接触、气动和控制模式影响。调参和验证见[运动约束说明](docs/MOTION.md)。

## PX4 仿真和实机使用同一节点

| 系统 | 仿真后端 | 飞控接口 | 说明 |
|---|---|---|---|
| Ubuntu 20.04 · Noetic | Gazebo Classic 11 | `--ros1 --mavros`，复用已有 MAVROS 时省略 `--mavros` | [Classic 专用 PX4 和 MAVROS](docs/ROS_USAGE.html#mavros) |
| Ubuntu 22.04 · Humble | Gazebo Harmonic | `--ros --dds` | [Humble 桥接依赖](docs/ROS2.md) · [准备 PX4](docs/ROS_USAGE.html#setup) |
| Ubuntu 24.04 · Jazzy | Gazebo Harmonic | `--ros --dds` | [Jazzy 依赖](docs/ROS2.md) · [准备 PX4](docs/ROS_USAGE.html#setup) |

以下以 Ubuntu 22.04 为例。先准备 Humble、Harmonic、`python3-tomli`、`ros-humble-ros-gzharmonic` 及 [PX4 开发依赖](docs/PX4_SETUP.md)。首次在已加载 Humble 的终端运行 `python3 tools/px4_setup.py --install`。脚本默认预览，指定 `--install` 后才在工程外下载和构建缺少的组件，已有构建可复用。

```bash
source /opt/ros/humble/setup.bash
source "$HOME/.local/share/qinglan/px4/$ROS_DISTRO/setup.bash"
export ROS_DOMAIN_ID=42
python3 run.py plane --ros --dds
```

另一终端先执行上面前三行，再运行 `python3 tools/px4_io.py sim plane -- python3 tools/px4_state.py`。该示例只读地速。四旋翼把两条命令中的 `plane` 都改为 `quad`。已有 DDS Agent 时去掉 `--dds`。

实机使用板载 PX4，机载机加载匹配的消息包并接通飞控，在独立的实机 DDS 域中运行 `python3 tools/px4_io.py real plane -- python3 tools/px4_state.py`。不要在实机启动 SITL。`sim` 和 `real` 只选配置，不会自动切域或识别飞控身份。已有 `/fcu_comm/state/simple_vehicle` 接口时，两端都需原有通信节点和 `custom_msgs`。详见[共用算法指南](docs/ROS_USAGE.html#px4)。

## ROS 1 Noetic 快速开始

Ubuntu 20.04 + Gazebo Classic 11 直接使用 `--ros1`。首次请按[安装说明](docs/ROS1.md)准备 Noetic、Gazebo 开发包和 Python 3.8 的 tomli。在工程根目录运行以下命令。

```bash
source /opt/ros/noetic/setup.bash
bash ros1/build.sh
source "$HOME/qinglan_noetic_ws/devel/setup.bash"
python3 run.py rover --ros1 --world starter --rviz
```

更新过工程的 Noetic 用户请重新编译上面的插件。将 `rover` 换成 `sedan`、`offroad`、`humanoid` 或 `quadruped` 即可加载新模型。两车接收车速，机器人接收具名关节角。详见[四款新模型的 ROS 1 示例](docs/EMBODIED.md)。

另开终端，加载同一环境后执行 `python3 -m ros1.check rover`，或使用 `python3 tools/keyboard.py rover --ros1`。飞行器、车机联合、双码识别及云台示例见[完整操作说明](docs/ROS1.md)。下方 Harmonic 与 Isaac Sim 示例使用 ROS 2。

## ROS 2 Humble / Jazzy 快速开始

从源码根目录启动。首次按 [ROS 2 使用手册](docs/ROS2.md) 安装对应的 Harmonic 桥接依赖。下例用 Ubuntu 24.04 的 Jazzy，Ubuntu 22.04 的系统终端改为 `source /opt/ros/humble/setup.bash`。同组终端保持相同的域编号。使用 Isaac Sim 时请另按手册第 9 节配置独立终端。

```bash
# 终端 A
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42
python3 run.py rover --world starter
```

```bash
# 终端 B
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42
python3 tools/planner_demo.py rover --observe-only
python3 tools/keyboard.py rover --speed 0.3 --radius 1
```

只看几何可直接使用[离线预览](docs/previews/Fleet_3D.html)。`fleet` 和 `map` 是展示入口，订阅传感器和控制运动请选单机。版本切换和跨机接入见[双版本架构](docs/ROS_COMPAT.md)。

## 工程结构

| 用途 | 目录 | 维护方式 |
|---|---|---|
| 文档与演示 | [docs/](docs/) · [images/](docs/images/) · [previews/](docs/previews/) | 专题说明、插图和三维预览分开保存。四个 HTML 预览由构建生成 |
| 启动与调试 | [scripts/](scripts/) · [tools/](tools/) | 前者集中放启动、兼容及监测脚本，后者放键盘控制、云台、规划示例和校验工具 |
| 跨版本接口 | [qinglan_io/](qinglan_io/) | 共用话题定义，生成 ROS 2 与 Gazebo 的桥接配置和 ROS 1 接入清单。跨版本转发仍需单独部署 |
| ROS 1 | [ros1/](ros1/) · [C++ 插件](ros1/src/) | 独立 catkin 包。Noetic 直接驱动 Classic，不依赖 ROS 2 或跨版本桥 |
| ROS 2 | [ros2/launch/](ros2/launch/) · [resource/](ros2/resource/) · [example/](ros2/example/) | 启动文件、包索引标记和差速车示例。根目录保留 [package.xml](package.xml)、[setup.py](setup.py)、[setup.cfg](setup.cfg) 供 colcon 识别和安装 |
| 载具与坐标 | [fleet/](fleet/) · [qinglan_rover/](qinglan_rover/) · [qinglan_frames/](qinglan_frames/) | [统一装配](fleet/assemble.py)、差速车实现以及地图坐标和 TF 转换 |
| 参数与模型 | [config/](config/) · [models/](models/) | 编辑 TOML 和载具源码，重建桥接清单及八款 SDF 模型 |
| 地形与地图数据 | [terrain/](terrain/) · [maps/grids/](maps/grids/) · [maps/routes/](maps/routes/) | 从[城区布局](terrain/base/layout.py)和[东区地形](terrain/create.py)生成区域、栅格和参考路线。[东区试验点](terrain/sites.json)随地形更新 |
| 仿真资源 | [worlds/](worlds/) · [isaac/](isaac/) | Gazebo 场景与网格、Isaac Sim 适配代码和 USD 资源。保留网格和场景间的相对路径 |
| 回归验证 | [tests/](tests/) | 覆盖装配、坐标、控制、地图几何、双平台导出及文档路径 |

已有脚本调用辅助工具时，请使用 `bash scripts/run.sh lab`、`python3 scripts/monitor.py --bench` 或 `python3 scripts/subscribe.py`。地图区域表在 `maps/zones.json`，差速车 RViz 配置在 `ros2/example/sensors.rviz`。三个主入口的命令保持不变。

![八款模型的外观、尺寸与传感器](docs/images/Fleet_Eight.jpg)

## Gazebo Harmonic 与 Isaac Sim 快速开始

在装好 Gazebo Harmonic 的 Ubuntu 24.04 终端中按需选择下列命令。执行新场景前请先退出前一个实例。

```bash
python3 run.py --list                    # 查看共享场景及默认起点所在地图
python3 run.py fleet                     # 全图中心，八款模型按相同比例并排展示
python3 run.py map --world qinglan       # 只打开完整地图
python3 run.py map --world cave          # 只打开山洞
```

`fleet` 是静态展示，关闭传感器数据流和控制器。动态仿真选择对应机型。六款地面模型在 Harmonic 上默认接入 ROS 2，飞机需先配置 PX4 SITL。详见 [载具与控制](docs/VEHICLES.md)、[差速车传感器与订阅](docs/ROVER.md) 和 [地图说明](docs/MAP.md)。

| 启动参数 | 载具与默认世界 | 控制方式 | 模型与配置 |
|---|---|---|---|
| `rover` | [双轮差速车](docs/previews/Fleet_3D.html#rover) · bench | `/rover/cmd_vel`，可原地转向 | [SDF](models/qinglan_rover/model.sdf) · [rover.toml](config/rover.toml) |
| `car` | [四轮车](docs/previews/Fleet_3D.html#car) · lab | `/car/cmd_vel`，自编阿克曼控制器 | [SDF](models/ql_car/model.sdf) · [car.toml](config/car.toml) |
| `sedan` | [轿车](docs/previews/Fleet_3D.html#sedan) · starter | `/sedan/cmd_vel`，阿克曼转向 | [SDF](models/ql_sedan/model.sdf) · [sedan.toml](config/sedan.toml) |
| `offroad` | [越野车](docs/previews/Fleet_3D.html#offroad) · starter | `/offroad/cmd_vel`，阿克曼转向 | [SDF](models/ql_offroad/model.sdf) · [offroad.toml](config/offroad.toml) |
| `humanoid` | [人形机器人](docs/previews/Fleet_3D.html#humanoid) · starter | `/humanoid/joint_targets`，26 轴关节目标 | [SDF](models/ql_humanoid/model.sdf) · [humanoid.toml](config/humanoid.toml) |
| `quadruped` | [机器狗](docs/previews/Fleet_3D.html#quadruped) · starter | `/quadruped/joint_targets`，12 轴关节目标 | [SDF](models/ql_quadruped/model.sdf) · [quadruped.toml](config/quadruped.toml) |
| `quad` | [四旋翼](docs/previews/Fleet_3D.html#quad) · aerial | PX4 SITL，上下激光雷达与下视相机 | [SDF](models/ql_quad/model.sdf) · [机体定义](fleet/quad.py) |
| `plane` | [固定翼](docs/previews/Fleet_3D.html#plane) · airport | PX4 SITL，机鼻可控双轴云台 | [SDF](models/ql_plane/model.sdf) · [机体定义](fleet/plane.py) |
| `dock` | 四轮车与四旋翼 · lab | 停放与双尺度 ArUco 位姿识别 | [起降板](fleet/pad.py) · [识别](tools/read_pad.py) |

### 两款车在同一位置试车

```bash
source /opt/ros/jazzy/setup.bash
python3 run.py rover --world cave --site cave_spine
# 退出差速车后，换四轮车复用同一个洞口起点
python3 run.py car --world cave --site cave_spine
```

另开已加载 ROS 2 的终端，按当前车型执行 `python3 tools/keyboard.py rover --speed 0.3 --radius 1` 或 `python3 tools/keyboard.py car`。W / S 前进与倒车，Q / E 转弯前进，J / L 仅供差速车原地转向，空格停车，X 退出。

### 统一坐标与起点

[八款模型坐标接口](docs/COORDINATES.md) · [12 个区域的左下角及中心表](docs/MAP.md) · [起点配置](config/spawn.toml)

仿真中可在两个平台统一订阅 `/{机型}/map_pose` 作为真值对照，例如 `/sedan/map_pose` 或 `/humanoid/map_pose`，消息为 `geometry_msgs/msg/PoseStamped`，`frame_id=map`，单位为米，ENU。仿真和实机共用的飞行算法使用飞控估计。单独由 Gazebo 发布机载感知时加 `--ros`，使用 Isaac Sim 镜像时只在 Isaac 端加 `--ros`。打开 [仿真指南](青岚仿真指南.html#world) 可交互换算位置并按机型查看控制命令。

```bash
# 以下两条任选一条，车均在洞口，朝北
python3 run.py car --world cave --spawn-map 1500 18 0.015 90
"$ISAAC/python.sh" run_isaac.py car --spawn-file config/spawn.toml --ros

# 另开已加载 ROS 2 的终端
ros2 topic echo /car/map_pose --once
```

`--spawn` 使用当前场景原点，`--spawn-map` 使用全图原点。独立标定场 `bench` 与 `starter` 各自使用本地原点。车辆默认按仿真真值对齐 `map → odom`，使用外部定位时可加 `--no-map-tf`。

### 从规划器到车辆

[直线示例](tools/planner_demo.py) 默认订阅统一位姿和时钟，可用 `--source odom` 切换反馈。两个后端都可通过 ROS 2 订阅里程计和传感器，轨迹跟踪器向对应的 `cmd_vel` 连续发布 Twist。每次只运行一个速度发布者。用 `starter` 验证短直线时先确认前方畅通，操作见 [规划与控制接入指南](docs/PLANNING.md) 和 [闭环示例](tools/planner_demo.py)。飞行器由 PX4 控制。

### 车顶精准降落标记

[整板](docs/previews/Fleet_3D.html#pad) 使用 560 mm 外码与 64 mm [中心小码](docs/previews/Fleet_3D.html#pad-inner)，ID 分别为 31、0。两者的位姿原点相同。通过 [验码说明](docs/LANDING.md) 可在两端检查下视图像和板面相对位姿。识别器不会自动接管飞行。

### 飞行与 Isaac Sim

```bash
# 加载上文的 ROS 2 和 PX4 环境，任选一款。已有 Agent 时省略 --dds
python3 run.py quad --ros --dds
python3 run.py plane --ros --dds

# 新开未加载系统 ROS 的终端，将 ISAAC 指向 Isaac Sim 5.1 安装目录
"$ISAAC/python.sh" run_isaac.py fleet
"$ISAAC/python.sh" run_isaac.py rover --world cave --site cave_spine --ros
"$ISAAC/python.sh" run_isaac.py car --world highlands --site arch_bridge --ros
```

Isaac Sim 中四款车和两款足式机器人通过 PhysX 关节驱动。四旋翼和固定翼由 Gazebo 与 PX4 解算，用 [飞行同步脚本](isaac/flight_link.py) 把姿态传给 Isaac Sim。启动顺序、命令和两端传感器差异详见 [双平台说明](docs/DUAL_SIM.md)。`dock` 用于车与四旋翼联合试验，`fleet` 用于同场观察八款模型。

## 一套地图

![完整地图，含城区、机场、山区与东部越野区](docs/images/Map_All.jpg)

**全图共 4.68 km²，含 12 个区域及跨区路网。** 采用 ENU，单位米，Z 向上。基础区为 2,400 × 1,800 m，东侧另接 600 × 600 m 的越野场与回音峡。场景按米制比例建模，布局为虚构。全图预览内有 15 条基础参考线和 20 条东区试验线。台阶、碎石、斜坡、桥面及山洞的详细尺寸见 [试验段说明](docs/DUAL_SIM.md)。

| 场景 | Gazebo | Isaac Sim |
|---|---|---|
| 全图 `qinglan` | [qinglan.sdf](worlds/qinglan.sdf) | [qinglan.usda](isaac/stages/qinglan.usda) |
| 双轮标定场 `bench` | [bench.sdf](worlds/bench.sdf) | [bench.usda](isaac/stages/bench.usda) |
| 东区 `highlands` | [highlands.sdf](worlds/highlands.sdf) | [highlands.usda](isaac/stages/highlands.usda) |
| 越野场 `course` | [course.sdf](worlds/course.sdf) | [course.usda](isaac/stages/course.usda) |
| 山洞 `cave` | [cave.sdf](worlds/cave.sdf) | [cave.usda](isaac/stages/cave.usda) |

共 17 个共享静态入口，包含全图和 16 个独立入口。另有 [Harmonic 运动试验场](config/motion_test.sdf)，按文件路径加载。单独分区以本区为原点。东区局部位置 (0, 18) 在全图为 (1500, 18)，切换为 `--world qinglan --site cave_spine` 会自动换算。固定翼起飞请使用机场及有足够跑道的场景。预装载具的 `demo_*` 示例直接使用文件打开，传给 `--world` 时请选择静态场景名。

## 从源码到仿真场景

```mermaid
flowchart TD
    A["城市、道路与东区地形"] --> B["共享地图与碰撞几何"]
    B --> C["17 个静态 SDF"]
    B --> D["全域三维预览与路线"]
    E["载具源码与传感器配置"] --> F["八款模型"]
    C --> G["Gazebo 装配"]
    C --> H["Isaac Sim 导出"]
    F --> G
    F --> H
    G --> I["车辆控制或 PX4"]
    H --> J["PhysX 车控与机载感知"]
    I -->|飞机姿态| J
```

## 重建和检查

Windows 可双击 [Check_Workspace.cmd](scripts/Check_Workspace.cmd) 只读核对。PowerShell 中执行 `.\scripts\Check_Workspace.cmd build` 可更新生成文件。命令行需 Python 3.11 或更高版本和 NumPy。

```bash
python3 workspace.py test     # 快速回归
python3 workspace.py build    # 隔离生成地图和八款模型，测试通过后更新变更文件
python3 workspace.py check    # 从源码重新生成并核对，再跑测试
```

[离线 ROS 手册](docs/ROS_USAGE.html)由 [ROS 1](docs/ROS1.md)、[ROS 2](docs/ROS2.md)、[算法接入](docs/ROS_DEVELOPMENT.md)、[PX4 安装](docs/PX4_SETUP.md)、[共用节点](docs/PX4_IO.md)、[MAVROS](docs/PX4_MAVROS.md)、[运动约束](docs/MOTION.md)、[生命周期](docs/LIFECYCLE.md) 八份分册及默认接口清单生成。改文档后可单独执行 `python3 tools/ros_manual.py`，也可随全库重建更新。

飞控与载荷映射在 [px4_io.json](config/px4_io.json) 中维护。编辑源码、TOML 及手工定义的 `worlds/bench.sdf` 和 [独立运动试验场](config/motion_test.sdf)。模型和地图生成的 SDF、USD 及三维预览会随重建更新。更新前请保留对生成文件的手动修改。过期的 USD 地块只按旧清单移入本地归档。基础区和东区在同一构建过程中合并，全程只维护一个 `worlds/qinglan.sdf`。离线测试验证装配、几何、接口和控制计算，原生物理、ROS 1 与 ROS 2 实时话题、飞行及渲染需在对应平台另行验收。

保留 [qinglan_rover](package.xml) ROS 2 包名和原话题，单独安装差速车包时也包含 17 张地图。兼容旧参数的 [scripts/run_rover.py](scripts/run_rover.py) 直接转交统一入口。整个目录可作为一个 Git 仓库。提交前运行 `git status --short`，检查 [忽略规则](.gitignore) 和暂存清单。历史归档和其他试验输出已排除，公开发布前还需确定维护者信息和许可证。
