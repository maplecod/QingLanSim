# 青岚 · 统一地图坐标接口

> [双版本使用手册](ROS_USAGE.html) · [ROS 1 Noetic](ROS1.md) · [ROS 2 Humble / Jazzy](ROS2.md) · [算法接入](ROS_DEVELOPMENT.md)

[交互式换算器](../青岚仿真指南.html#converter) · [12 区边界表](MAP.md) · [起点配置](../config/spawn.toml) · [规划器接线](PLANNING.md)

## 1. 同一个洞口，两种加载方式

车放在回音峡洞口，车头朝北。只加载山洞时，局部坐标为 (0, 18) m。加载全图时，同一位置为 (1500, 18) m。规划器在两种场景中都使用全图位置 **(1500, 18)**。启动高度 0.015 m 是车体模型原点放置时留出的间隙，落地后实际 Z 会变化。

以下命令在工程根目录执行。每次选择一个场景和一个仿真后端，切换前退出原实例。

```bash
# Gazebo，ROS 2 Jazzy 环境
source /opt/ros/jazzy/setup.bash
python3 run.py car --world cave --spawn-map 1500 18 0.015 90

# 另一种方式，在全图的同一位置启动
python3 run.py car --world qinglan --spawn-map 1500 18 0.015 90

# Isaac Sim，另开未加载系统 ROS 的终端，按安装位置设置 ISAAC
export ISAAC="$HOME/isaacsim"
"$ISAAC/python.sh" run_isaac.py car --world cave --spawn-map 1500 18 0.015 90 --ros
```

另开系统 ROS 2 终端。规划、定位和仿真端使用相同的 ROS_DOMAIN_ID。

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic echo /car/map_pose --once
ros2 topic echo /car/odom --once --qos-reliability best_effort
ros2 run tf2_ros tf2_echo map base_link
```

车辆静止在洞口时，统一位姿的 X、Y 应接近 1500、18。若朝北直行 2 m，Y 约为 20。切勿在 `map_pose` 上再加一次 1500 或初始偏航。

## 2. 八款模型使用同一消息

| 载具 | 位姿话题 | 对应原点 |
|---|---|---|
| 双轮差速车 | `/rover/map_pose` | 两驱动轮轴中点在地面上的投影 |
| 四轮阿克曼车 | `/car/map_pose` | 后轴中点在地面上的投影 |
| 轿车、越野车 | `/sedan/map_pose`、`/offroad/map_pose` | 后轴中点地面投影，平地初始 Z = 0.015 m |
| 人形机器人 | `/humanoid/map_pose` | 骨盆，平地初始 Z = 0.895 m |
| 机器狗 | `/quadruped/map_pose` | 躯干，平地初始 Z = 0.475 m |
| 四旋翼 | `/quad/map_pose` | 机体 base_link 原点 |
| 固定翼 | `/plane/map_pose` | 机体 base_link 原点 |

- 消息均为 `geometry_msgs/msg/PoseStamped`，使用仿真时间戳，`header.frame_id = map`。位置单位为米，X 向东、Y 向北、Z 向上，姿态为车体或机体 FLU 相对地图的四元数，顺序 x、y、z、w。
- 发布端使用 Reliable、Volatile、队列深度 5。订阅可用 Sensor Data QoS。速度仍从原始里程计或飞控状态获取。规划器要核对时间戳和数据新鲜度，暂停仿真、飞行镜像中断后不要沿用过期观测。
- Classic 统一用 `--ros1`。Harmonic 的六款地面模型和普通 `dock` 默认接入 ROS 2，飞机单独运行时加 `--ros`。Isaac Sim 接入 ROS 2 需要 `--ros`。车机组合各发自己的位姿。静态验码使用已知固定姿态和仿真时钟，`map` 和 `fleet` 纯展示模式不发布动态接口。
- `map_pose` 是仿真世界真值加分区偏移，用来检查规划和跟踪。它独立于车轮累计误差、SLAM 与 PX4 的 EKF 估计。飞控控制依然走 PX4，不能将世界 ENU 位姿直接当作飞控 NED 设定值。飞行镜像模式由 Isaac 端发布图像、位姿和时钟。飞控数据仍走 PX4，固定翼云台关节另用[专用桥](DUAL_SIM.md)。两个仿真器的起点、机型、场景必须一致。
- `map` 是坐标系名。启动器不会凭空生成 `/map` 栅格或代价地图。需要占据栅格时，使用 [栅格资源](../maps) 或自己的建图节点。带 `_full.yaml` 的实验场栅格采用全图原点，覆盖范围仍是该局部区域。

## 3. 选择起点

| 选项 | 参数约定 | 适用范围 |
|---|---|---|
| `--spawn X Y Z YAW` | 当前加载场景中的局部坐标 | 所有可放置场景，兼容原命令 |
| `--spawn-map X Y Z YAW` | 青岚全图坐标 | 内置全图、12 分区、course 和 cave，省略 world 时默认 qinglan |
| `--spawn-file config/spawn.toml` | 读取本次所选机型的 world 和 pose_map | 由文件指定场景，不能同时传 --world |
| `--site cave_spine` | 已有地形参考线的首点与朝向 | 对应东区、独立场景或全图。固定翼不支持 `--site`，可用 `--world airport` |

四种起点设置互斥。命令行和 TOML 的航向角单位为度，0° 朝东，90° 朝北，俯视逆时针为正。Z 是模型原点相对场景基准面的高度，加载分区不会改变 Z。程序检查全图和所选分区的平面范围，不判断地形高度、碰撞净空或跑道条件。区界坐标仅供定位，不能直接当作通行点。

```bash
# 分别启动，仅取与入口名相同的配置段，如 [sedan] 或 [quadruped]
python3 run.py rover --spawn-file config/spawn.toml
python3 run.py car --spawn-file config/spawn.toml
python3 run.py quad --spawn-file config/spawn.toml --ros
python3 run.py plane --spawn-file config/spawn.toml --ros
python3 run.py dock --spawn-file config/spawn.toml
```

飞机与动态联合场景需先配置 PX4 SITL。若只核对起点，无需 ROS、Gazebo 或 Isaac Sim，在同一目录运行下列命令。

```bash
python3 run.py --list
python3 run.py car --spawn-file config/spawn.toml --generate-only output/gz
python3 run_isaac.py car --spawn-file config/spawn.toml --generate-only output/usd
```

两处 `coordinates.json` 均记录 `scene`、`world_origin_in_map`、`agents.car.local` 及 `agents.car.map`。它们表示初始装配值。车辆行驶后要订阅实时位姿。两个入口共用 [坐标换算代码](../qinglan_frames/catalog.py)。

## 4. 左下角与分区原点

在 [完整坐标表](MAP.md) 或指南第 04 节中，左下角是分区的西南边界，中心才是该分区单独加载时的原点。

- 根据局部坐标求全图位置，使用 `全图位置 = 分区中心 + 局部位置`。
- 根据距西南角的距离求全图位置，使用 `全图位置 = 左下角 + (向东距离, 向北距离)`。
- 地面试验场左下角为 (−600, −300)，中心为 (−300, 0)。距左下角向东 320 m、向北 378 m 的位置，分区坐标为 (20, 78)，全图坐标为 (−280, 78)。
- `highlands`、`course` 和 `cave` 共用全图中心 (1500, 0)。`starter`、`bench` 和外部 SDF 没有全图配准关系，其 `map` 就是各自本地世界，清单中 `aligned_to_qinglan=false`。外部地图文件即使同名，也不能直接借用内置分区偏移。

## 5. TF、里程计与定位评估

动态车辆保留原有 `odom → base_link`。受仿真器和车型影响，原始里程计可从零起算，也可直接表示当前世界的位置。对齐模块采用同一时间、同一机体参考点进行三维刚体变换。

```text
T_map_base(t) = T_map_world × T_world_base(t)
T_map_odom(t) = T_map_base(t) × inverse(T_odom_base(t))
```

| 数据源 | 坐标处理 |
|---|---|
| Classic 地面模型 | 差速车相对出生位姿归零，三款阿克曼车和两款足式机器人使用场景坐标。插件提供 `sim_odom`，由原生 ROS 1 节点对齐 TF |
| Harmonic 双轮车 | 原 DiffDrive 输出保留。运行时另加三维世界里程计，仅内部使用 /rover/sim_odom。按仿真时间对齐轮式里程计，必要时在相邻真值帧间插值。缺少包围样本或间隔超过 100 ms 时跳过对应 TF |
| Harmonic 三款阿克曼车和两款足式机器人 | 复用三维 OdometryPublisher 的世界位姿，原始里程计已经包含场景内位置 |
| Gazebo 飞机 | 运行时从各自三维世界位姿发布器读取，独立于 PX4 估计器 |
| Isaac Sim | 从刚体的世界变换读取位置和旋转。双轮车保留相对起点的里程计，其余地面模型保留世界位姿。飞机镜像只在收到新姿态帧后更新 |

车辆建议在 RViz 以 `map` 为固定坐标系检查。飞机使用 `map → world → ql_quad/base_link` 或 `map → world → ql_plane/base_link`。两个独立车实例仍共享原有的 `odom`、`base_link` 等名称，同时运行时须隔离 ROS 域或配置独立的 TF 树。

**评估真实定位算法时**，给启动器增加 `--no-map-tf`，由外部定位或 SLAM 节点提供地图对齐。该选项只关闭本工程的地图对齐变换，`map_pose` 仍可作为误差参考。此时规划器要改订阅待测定位结果，避免把真值反馈给正在评估的算法。车辆直线示例默认使用 `map_pose`，切回原始里程计可执行 `python3 tools/planner_demo.py rover --observe-only --source odom`。

[Gazebo 坐标适配](../qinglan_frames/gazebo.py) · [统一位姿和 TF 发布](../qinglan_frames/publisher.py) · [Isaac Sim 入口](../run_isaac.py) · [Gazebo 三维里程计参数](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1OdometryPublisher.html)
