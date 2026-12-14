# 青岚 · 地空机器人仿真

[打开离线仿真指南](青岚仿真指南.html) · [四款载具](docs/previews/Fleet_3D.html) · [全图漫游](docs/previews/Qinglan_3D.html) · [山洞剖面](docs/previews/Terrain_3D.html) · [差速车传感器](docs/previews/Rover_3D.html)

双轮差速车、四轮阿克曼车、四旋翼和固定翼共用一套地图。双击根目录的 **青岚仿真指南.html** 选择平台、载具、场景和起点，复制生成的启动命令。三维预览可离线使用，物理仿真需要配置对应的仿真器。下文命令均从工程根目录执行。

| 要做的事 | 入口 | 详细说明 |
|---|---|---|
| 启动 Gazebo 或 Isaac Sim | [run.py](run.py) · [run_isaac.py](run_isaac.py) | [双平台运行指南](docs/DUAL_SIM.md) |
| 选择场景、设出生点 | [区域边界](maps/zones.json) · [起点配置](config/spawn.toml) | [12 区左下角和中心](docs/MAP.md) · [坐标转换](docs/COORDINATES.md) |
| 调传感器、接车控和 PX4 | [车型配置](config/) · [四款模型](models/) | [差速车](docs/ROVER.md) · [四轮车与飞行器](docs/VEHICLES.md) |
| 接入规划器、测试降落标记 | [规划示例](tools/planner_demo.py) · [标记识别](tools/read_pad.py) | [控制话题](docs/PLANNING.md) · [双码降落板](docs/LANDING.md) |
| 使用 ROS 1 Noetic | [第一次编译](ros1/build.sh) · [原生节点](ros1/) · [验收](ros1/check.py) | [Gazebo Classic 11 指南](docs/ROS1.md) · [双版本架构](docs/ROS_COMPAT.md) |
| 重建或检查工程 | [workspace.py](workspace.py) · [Windows 双击检查](scripts/Check_Workspace.cmd) | [重建和检查](#重建和检查) |

## ROS 1 Noetic 快速开始

Ubuntu 20.04 + Gazebo Classic 11 直接使用 `--ros1`。首次请按[安装说明](docs/ROS1.md)准备 Noetic、Gazebo 开发包和 Python 3.8 的 tomli。在工程根目录运行以下命令。

```bash
source /opt/ros/noetic/setup.bash
bash ros1/build.sh
source "$HOME/qinglan_noetic_ws/devel/setup.bash"
python3 run.py rover --ros1 --world starter --rviz
```

另开终端，加载同一环境后执行 `python3 -m ros1.check rover`，或使用 `python3 tools/keyboard.py rover --ros1`。飞行器、车机联合、双码识别及云台示例见[完整操作说明](docs/ROS1.md)。下方原有的 Harmonic 与 Isaac Sim 示例使用 ROS 2。

## 工程结构

| 用途 | 目录 | 维护方式 |
|---|---|---|
| 文档与演示 | [docs/](docs/) · [images/](docs/images/) · [previews/](docs/previews/) | 专题说明、插图和三维预览分开保存。四个 HTML 预览由构建生成 |
| 启动与调试 | [scripts/](scripts/) · [tools/](tools/) | 前者集中放启动、兼容及监测脚本，后者放键盘控制、云台、规划示例和校验工具 |
| 跨版本接口 | [qinglan_io/](qinglan_io/) | 共用话题定义，生成 ROS 2 与 Gazebo 的桥接配置和 ROS 1 接入清单。跨版本转发仍需单独部署 |
| ROS 1 | [ros1/](ros1/) · [C++ 插件](ros1/src/) | 独立 catkin 包。Noetic 直接驱动 Classic，不依赖 ROS 2 或跨版本桥 |
| ROS 2 | [ros2/launch/](ros2/launch/) · [resource/](ros2/resource/) · [example/](ros2/example/) | 启动文件、包索引标记和差速车示例。根目录保留 [package.xml](package.xml)、[setup.py](setup.py)、[setup.cfg](setup.cfg) 供 colcon 识别和安装 |
| 载具与坐标 | [fleet/](fleet/) · [qinglan_rover/](qinglan_rover/) · [qinglan_frames/](qinglan_frames/) | [统一装配](fleet/assemble.py)、差速车实现以及地图坐标和 TF 转换 |
| 参数与模型 | [config/](config/) · [models/](models/) | 编辑 TOML 和载具源码，重建桥接清单及四款 SDF 模型 |
| 地形与地图数据 | [terrain/](terrain/) · [maps/grids/](maps/grids/) · [maps/routes/](maps/routes/) | 从[城区布局](terrain/base/layout.py)和[东区地形](terrain/create.py)生成区域、栅格和参考路线。[东区试验点](terrain/sites.json)随地形更新 |
| 仿真资源 | [worlds/](worlds/) · [isaac/](isaac/) | Gazebo 场景与网格、Isaac Sim 适配代码和 USD 资源。保留网格和场景间的相对路径 |
| 回归验证 | [tests/](tests/) | 覆盖装配、坐标、控制、地图几何、双平台导出及文档路径 |

已有脚本调用辅助工具时，请使用 `bash scripts/run.sh lab`、`python3 scripts/monitor.py --bench` 或 `python3 scripts/subscribe.py`。地图区域表在 `maps/zones.json`，差速车 RViz 配置在 `ros2/example/sensors.rviz`。三个主入口的命令保持不变。

![四款载具的外观、碰撞体与传感器](docs/images/Fleet_All.jpg)

## Gazebo Harmonic 与 Isaac Sim 快速开始

在装好 Gazebo Harmonic 的 Ubuntu 24.04 终端中按需选择下列命令。执行新场景前请先退出前一个实例。

```bash
python3 run.py --list                    # 查看共享场景及默认起点所在地图
python3 run.py fleet                     # 全图中心，四款载具按相同比例并排展示
python3 run.py map --world qinglan       # 只打开完整地图
python3 run.py map --world cave          # 只打开山洞
```

`fleet` 是静态展示，关闭传感器数据流和控制器。动态仿真选择对应机型。两台车默认接入 ROS 2 Jazzy，飞机需先配置 PX4 SITL。详见 [载具与控制](docs/VEHICLES.md)、[差速车传感器与订阅](docs/ROVER.md) 和 [地图说明](docs/MAP.md)。

| 启动参数 | 载具与默认世界 | 控制方式 | 模型与配置 |
|---|---|---|---|
| `rover` | [双轮差速车](docs/previews/Fleet_3D.html#rover) · bench | `/rover/cmd_vel`，可原地转向 | [SDF](models/qinglan_rover/model.sdf) · [rover.toml](config/rover.toml) |
| `car` | [四轮车](docs/previews/Fleet_3D.html#car) · lab | `/car/cmd_vel`，自编阿克曼控制器 | [SDF](models/ql_car/model.sdf) · [car.toml](config/car.toml) |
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

[四款载具坐标接口](docs/COORDINATES.md) · [12 个区域的左下角及中心表](docs/MAP.md) · [起点配置](config/spawn.toml)

规划器在两个平台统一订阅 `/rover/map_pose`、`/car/map_pose`、`/quad/map_pose` 或 `/plane/map_pose`，消息为 `geometry_msgs/msg/PoseStamped`，`frame_id=map`，单位为米，ENU。原始里程计和 PX4 状态保留。飞行器在 Gazebo 要加 `--ros`，Isaac Sim 中所有机型都要加 `--ros`。打开 [仿真指南](青岚仿真指南.html#world) 第 04 节，可交互换算位置，第 05～08 节分别介绍双轮、四轮、四旋翼和固定翼。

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
# Gazebo 与 PX4，任选一款
python3 run.py quad --px4 "$HOME/PX4-Autopilot" --ros
python3 run.py plane --px4 "$HOME/PX4-Autopilot" --ros

# 新开未加载系统 ROS 的终端，将 ISAAC 指向 Isaac Sim 5.1 安装目录
"$ISAAC/python.sh" run_isaac.py fleet
"$ISAAC/python.sh" run_isaac.py rover --world cave --site cave_spine --ros
"$ISAAC/python.sh" run_isaac.py car --world highlands --site arch_bridge --ros
```

Isaac Sim 中两款车通过 PhysX 关节驱动。四旋翼和固定翼由 Gazebo 与 PX4 解算，用 [飞行同步脚本](isaac/flight_link.py) 把姿态传给 Isaac Sim。启动顺序、命令和两端传感器差异详见 [双平台说明](docs/DUAL_SIM.md)。`dock` 用于车与四旋翼联合试验，`fleet` 用于同场观察四款载具。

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

共 17 个静态入口，包含全图和 16 个独立入口。单独分区以本区为原点。东区局部位置 (0, 18) 在全图为 (1500, 18)，切换为 `--world qinglan --site cave_spine` 会自动换算。固定翼起飞请使用机场及有足够跑道的场景。预装载具的 `demo_*` 示例直接使用文件打开，传给 `--world` 时请选择静态场景名。

## 从源码到仿真场景

```mermaid
flowchart TD
    A["城市、道路与东区地形"] --> B["共享地图与碰撞几何"]
    B --> C["17 个静态 SDF"]
    B --> D["全域三维预览与路线"]
    E["载具源码与传感器配置"] --> F["四款模型"]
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
python3 workspace.py build    # 隔离生成地图和四款载具，测试通过后更新变更文件
python3 workspace.py check    # 从源码重新生成并核对，再跑测试
```

编辑源码、TOML 和手工定义的 `worlds/bench.sdf`。其余 SDF、USD 和三维预览会随重建更新。更新前请保留对生成文件的手动修改。过期的 USD 地块只按旧清单移入本地归档。基础区和东区在同一构建过程中合并，全程只维护一个 `worlds/qinglan.sdf`。离线测试验证装配、几何、接口和控制计算，原生物理、ROS 2 实时话题、飞行及渲染需在对应平台另行验收。

保留 [qinglan_rover](package.xml) ROS 2 包名和原话题，单独安装差速车包时也包含 17 张地图。兼容旧参数的 [scripts/run_rover.py](scripts/run_rover.py) 直接转交统一入口。整个目录可作为一个 Git 仓库。提交前运行 `git status --short`，检查 [忽略规则](.gitignore) 和暂存清单。历史归档和其他试验输出已排除，公开发布前还需确定维护者信息和许可证。
