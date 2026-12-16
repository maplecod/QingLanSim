# 青岚 · 智能驾驶与具身机器人

> [双版本使用手册](ROS_USAGE.html) · [ROS 1 Noetic](ROS1.md) · [ROS 2 Humble / Jazzy](ROS2.md) · [算法接入](ROS_DEVELOPMENT.md)

[工程首页](../README.md) · [八款模型三维预览](previews/Fleet_3D.html) · [交互式启动指南](../青岚仿真指南.html) · [ROS 1 环境安装](ROS1.md) · [地图坐标](COORDINATES.md)

![八款模型的实际几何与传感器布置](images/Fleet_Eight.jpg)

## 选模型

表中外廓按零姿态、默认传感器和外观件估算，单位为米。规划时还要留转弯、摆臂和定位误差余量。模型采用米制通用尺寸，不对应某一量产型号。

| 单机入口 | 长 × 宽 × 高，约 | 总质量 | 执行机构 | 推荐试验 |
|---|---|---|---|---|
| [轿车 sedan](previews/Fleet_3D.html#sedan) | 4.83 × 2.11 × 1.56 | 1640 kg | 前轮转向，双后轮驱动 | 路径跟踪、倒车入位、相机和雷达融合 |
| [越野车 offroad](previews/Fleet_3D.html#offroad) | 4.92 × 2.22 × 2.01 | 2380 kg | 大轮径、高底盘，双后轮驱动 | 坡道通行、碎石感知、车宽与离地间隙检查 |
| [人形 humanoid](previews/Fleet_3D.html#humanoid) | 0.35 × 0.63 × 1.80 | 54.87 kg | 颈部 2 轴，双臂各 6 轴，双腿各 6 轴 | 关节控制、举手、屈膝、姿态估计 |
| [机器狗 quadruped](previews/Fleet_3D.html#quadruped) | 0.79 × 0.42 × 0.71 | 18.71 kg | 每腿髋侧摆、髋俯仰、膝俯仰各 1 轴 | 四足关节协同、下蹲、近地感知 |

两车共用[自编阿克曼控制器](../fleet/controller.py)，保留原巡检小车 `car` 和车顶降落板。两款机器人是自由基座多刚体，有质量、惯量、足部碰撞、关节限位和位置伺服。**当前提供关节级控制和姿态目标。动态平衡、自主行走、上下楼梯和抓取策略需要另接控制器。** 仿真中可能失稳跌倒，回零命令只改变关节目标，不能把已倒地的机体扶正。

## 先用 ROS 1 Noetic 和 Gazebo Classic 11

在 Ubuntu 20.04 的工程根目录运行。第一次使用按[安装说明](ROS1.md)准备依赖。已经使用旧版插件的工作区也要重新编译一次。

```bash
source /opt/ros/noetic/setup.bash
bash ros1/build.sh
source "$HOME/qinglan_noetic_ws/devel/setup.bash"
```

**终端 A** 每次选一行。先在 `starter` 空场验证，切换模型前退出原场景。只看比例和外观可以用最后一行，静态陈列没有控制器或传感器数据流。

```bash
python3 run.py sedan --ros1 --world starter --rviz
python3 run.py offroad --ros1 --world starter --rviz
python3 run.py humanoid --ros1 --world starter --rviz
python3 run.py quadruped --ros1 --world starter --rviz
python3 run.py fleet --ros1
```

**终端 B** 进入同一目录，执行两条 `source`。按终端 A 选择匹配的一组命令。只读检查会等待仿真时钟和传感器，先确认仿真正在运行。

```bash
source /opt/ros/noetic/setup.bash
source "$HOME/qinglan_noetic_ws/devel/setup.bash"

# 轿车，检查后再用键盘。W/S 前进与倒车，Q/E 前进转向，空格停车，X 退出
python3 -m ros1.check sedan --timeout 60
python3 tools/keyboard.py sedan --ros1 --speed 1 --radius 8

# 越野车
python3 -m ros1.check offroad --timeout 60
python3 tools/keyboard.py offroad --ros1 --speed 0.6 --radius 8

# 人形，先读反馈，再抬右臂、转头、回零
python3 -m ros1.check humanoid --timeout 60
rostopic echo -n 1 /humanoid/joint_states
python3 tools/posture.py humanoid wave --ros1 --duration 2
python3 tools/posture.py humanoid --joint neck_yaw=0.2 --ros1
python3 tools/posture.py humanoid stand --ros1

# 机器狗，平缓下蹲后回到站姿目标
python3 -m ros1.check quadruped --timeout 60
python3 tools/posture.py quadruped crouch --ros1 --duration 3
python3 tools/posture.py quadruped stand --ros1
```

### 车辆如何接规划器

用 `sedan` 或 `offroad` 替换下表中的 `K`。跟踪器持续向 `/K/cmd_vel` 发布 `geometry_msgs/Twist`，建议 20 Hz。`linear.x` 为后轴中心纵向速度，单位 m/s。`angular.z` 为偏航角速度，单位 rad/s，逆时针为正。空场中可单独试发以下命令，先退出键盘或其他发布者。

```bash
# 1 m/s 前进，左转半径约 8 m。Ctrl+C 后立即发下一条停车
rostopic pub -r 20 /sedan/cmd_vel geometry_msgs/Twist '{linear: {x: 1.0}, angular: {z: 0.125}}'
rostopic pub -1 /sedan/cmd_vel geometry_msgs/Twist '{}'
```

| 参数 | 轿车 | 越野车 |
|---|---|---|
| 轴距 / 轮距 / 轮胎半径 | 2.85 / 1.62 / 0.335 m | 2.94 / 1.69 / 0.415 m |
| 底盘标称离地间隙 | 0.156 m | 0.277 m |
| 前轮机械转角上限 | 0.60 rad | 0.64 rad |
| 低速几何最小转弯半径，约 | 5.16 m | 4.96 m |
| 前进 / 倒车速度上限 | 30 / 15 m/s | 30 / 10 m/s |
| 纵向加速 / 减速限制 | 2 / 4 m/s² | 1.8 / 4 m/s² |
| 侧向加速度上限 | 3 m/s² | 3 m/s² |

控制器按 `κ = angular.z / linear.x` 计算曲率，内轮转角预留 0.02 rad。等速转弯还受侧向加速度限制，30 m/s 时两车的弯道半径都应至少为 300 m。左右前轮角度、两后轮转速分别计算，不支持原地旋转。指令超过 0.50 s 或里程计超过 0.40 s 没有更新时会清零目标。轮胎与悬架采用刚性等效，越野车没有四驱、悬架行程或软土模型。外观后视镜、装饰件不逐一用于碰撞计算。更多计算见[运动约束说明](MOTION.md)。

### 机器人如何接策略

将 `K` 换为 `humanoid` 或 `quadruped`。订阅 `/K/joint_states`，向 `/K/joint_targets` 发布 `sensor_msgs/JointState`。按 `name` 配对读取 `position`，单位 rad，切勿假设不同后端返回的数组顺序一致。位置命令只需填写这两个数组。可只更新部分关节，其他关节保持上次目标。重名、未知关节、长度不符、非有限值或越界会使整条命令被拒绝。

```bash
# 离线查看关节名、上下限和最大速度，不需要 ROS
python3 tools/posture.py humanoid --list
python3 tools/posture.py quadruped --list
python3 tools/posture.py humanoid crouch --dry-run

# ROS 1 单关节直接发布示例。只在已启动对应仿真时使用
rostopic pub -1 /humanoid/joint_targets sensor_msgs/JointState '{name: [neck_yaw], position: [0.2]}'
```

[姿态工具](../tools/posture.py)读取关节反馈，从实测值按仿真时间做五次多项式插值，必要时延长 `--duration` 以满足目标速度限制。暂停、断流或时间回退时会超时或中止。`wave` 是举手招呼的目标姿态，`crouch` 是屈膝目标，`stand` 是关节零位。工具结束代表目标已发出，是否达到需对照实测角度、IMU 和机体高度。脚本不解算落脚点或重心稳定性，手指为外观件。两款机器人都不消费 `cmd_vel`。

## 感知、位姿与配置

以下按 ROS 1 写法列出默认话题，ROS 2 类型在包名后添加 `/msg`。`K` 为命令行机型名。传感器随 `base_link` 运动，人形胸前相机不会随颈部转动。

| 订阅话题 | 消息 | 说明 |
|---|---|---|
| `/K/map_pose` | `geometry_msgs/PoseStamped` | 机体原点的仿真真值，ENU，米。独立空场只作本场参考 |
| `/K/odom` | `nav_msgs/Odometry` | 默认相对上电首帧的位姿，附机体系速度 |
| `/K/imu` | `sensor_msgs/Imu` | 基座惯性数据。Gazebo 请求 100 Hz，Isaac 按物理步长差分估算，实际频率受仿真限制 |
| `/K/lidar/top/points` | `sensor_msgs/PointCloud2` | 两车 32 线、720 列、100 m。两机器人 16 线、360 列、35 m。默认 10 Hz |
| `/K/camera/front/image`、`depth_image` | `sensor_msgs/Image` | 前视 RGB-D，640 × 480。两车还有 `/K/camera/rear/` |
| `/K/camera/front/camera_info`、`points` | `sensor_msgs/CameraInfo`、`sensor_msgs/PointCloud2` | 相机内参与光学系点云 |
| `/K/radar/front/detections` | `sensor_msgs/PointCloud2` | 两车的检测级毫米波模拟，另有 `rear`、`left`、`right`，无原始射频波形 |

```bash
rostopic echo -n 1 /sedan/map_pose
rostopic hz /sedan/lidar/top/points
# Ctrl+C 后依次检查
rostopic hz /sedan/radar/front/detections
rostopic hz /sedan/camera/front/depth_image
```

直接编辑 [sedan.toml](../config/sedan.toml)、[offroad.toml](../config/offroad.toml)、[humanoid.toml](../config/humanoid.toml)、[quadruped.toml](../config/quadruped.toml)，也可以复制后用 `--config` 指定。增删 `[[sensors]]` 可调整激光雷达、深度相机和毫米波数量。`name` 和 `topic` 各自唯一，`xyz` 为相对基座的前、左、上偏移，单位 m，`rpy_deg` 为滚转、俯仰、偏航角度。IMU 固定在基座，单独装配。修改后重启并核实视线遮挡，离线预览和预制模型用 `python3 workspace.py build` 更新。

## 放到地图与切换仿真器

[起点文件](../config/spawn.toml)为每个机型各写一组全图坐标。`lab` 左下角与其余分区见[地图表](MAP.md)。全图 X 东、Y 北、Z 上，朝东为 0°。两车原点是后轴中心地面投影，人形是骨盆，机器狗是躯干。平地高度为 0 时，默认 Z 分别为 0.015、0.015、0.895、0.475 m，已留 15 mm 初始间隙。换到更高地面要加地面高程。`--spawn` 用局部坐标，`--spawn-map` 用全图坐标。四个机型还可用 `--site` 选择 19 个地面试验段的起点，自动使用对应基座高度和参考线首段方向。起点净空检查只覆盖默认装配，不能保证整段路线可通行。

```bash
# Classic，轿车对准宽门。该门净宽 2.4 m，越野车居中时两侧各只余约 9 cm
python3 run.py sedan --ros1 --world lab --spawn-map -280 100 0.015 0
python3 run.py quadruped --ros1 --spawn-file config/spawn.toml

# 按试验段选起点，不会自动行驶或迈步
python3 run.py offroad --ros1 --world course --site gravel_2
python3 run.py sedan --ros1 --world course --site grade_08
python3 run.py humanoid --ros1 --world course --site steps_05
python3 run.py quadruped --ros1 --world cave --site cave_spine

# ROS 2 Jazzy + Gazebo Harmonic，每次只启动一个仿真
source /opt/ros/jazzy/setup.bash
python3 run.py offroad --spawn-file config/spawn.toml
python3 run.py humanoid --world starter

# Isaac Sim 5.1，另开未加载系统 ROS 的终端，按本机路径设置 ISAAC
export ISAAC="$HOME/isaacsim"
"$ISAAC/python.sh" run_isaac.py sedan --world starter --ros
"$ISAAC/python.sh" run_isaac.py quadruped --world starter --ros
```

地面模型的局部位姿默认从零开始。用[生命周期面板](LIFECYCLE.md)可单独归零里程计，或用“一键复位”回到出生点。姿态工具的 `stand` 仅发送关节目标。

ROS 2 使用键盘和姿态工具时去掉 `--ros1`。不同模型仍使用同名 `odom`、`base_link` 等 TF，建议每次启动一台动态模型，每个仿真域只保留一个时钟源。直接打开 [SDF 目录](../models/) 或 [USD 场景](../isaac/stages/)可检查几何和关节。要收发 ROS 话题请用对应启动器。

[车辆几何](../fleet/road.py) · [足式本体与预设](../fleet/legged.py) · [关节校验](../fleet/articulation.py) · [Classic 插件](../ros1/src/drive.cpp) · [Harmonic 关节接口](../fleet/joint_node.py) · [Isaac 驱动](../isaac/driving.py)
