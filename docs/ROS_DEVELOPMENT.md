# 把自己的算法接入青岚仿真

[双版本使用手册](ROS_USAGE.html) · [ROS 1 Noetic](ROS1.md) · [ROS 2 Humble / Jazzy](ROS2.md) · [按机型查话题](ROS_USAGE.html#topics) · [坐标与 TF](COORDINATES.md)

建议先用一台车验证数据和坐标，再接入自己的跟踪器。第一次只读，第二次用项目自带的短距离试车工具，最后把控制权交给自己的程序。所有命令都从含 `run.py` 的工程根目录执行。每个终端单独加载相应环境，ROS 1 与 ROS 2 分开运行。系统 ROS 2 示例用 Jazzy，Ubuntu 22.04 按 [Humble 与 Harmonic 安装说明](ROS2.md) 准备依赖并改用 `source /opt/ros/humble/setup.bash`。

## 1. 按目标选择入口

| 想完成的工作 | 从哪里开始 | 如何确认做对了 |
|---|---|---|
| 看模型外形、关节、传感器朝向 | [八款模型](previews/Fleet_3D.html)，切换外观、碰撞体和视场 | 模型比例、预设姿态和安装方向符合预期。浏览器不会发 ROS 数据 |
| 选择试验区和出生点 | [地图漫游](previews/Qinglan_3D.html) · [山洞与越野区](previews/Terrain_3D.html) · [起点换算](../青岚仿真指南.html#world) | 记下场景名、局部点、全图点及朝向。先确认地面高程和净空 |
| 看物理运动 | 用单个机型启动 Gazebo 或 Isaac Sim | 仿真持续播放，`/clock` 递增。`map` 只载入环境，`fleet` 用于静态陈列 |
| 看算法实际收到的数据 | ROS 1 用 RViz，ROS 2 用 RViz2，添加激光、点云、相机、位姿和 TF | 数据带有效时间戳和正确坐标系。渲染场景与传感器观测有不同视角 |
| 复用已有定位、规划或控制代码 | 先跑通下面的单车实验，再按第 5～7 节选择控制接口 | 反馈能反映指令效果，停发或复位不会继续执行旧轨迹 |
| 再现实验 | 按对应版本手册录包，另存配置、起点和工程版本 | 停止仿真后，在独立环境中只回放观测，核对相同时间段的结果 |

普通单机使用对应版本的原生入口即可。仅在算法节点和仿真器属于不同 ROS 版本时，再考虑[跨版本通信](ROS_COMPAT.md)。工程的接口清单工具不会启动跨版本桥。

## 2. 跟做一个可核对坐标的实验

目标是把四轮巡检车放在山洞南口，确认车头朝北。车辆前进时，检查地图 Y 是否增加。先完成相应版本手册里的安装。示例使用两套独立环境，按本机版本选一套执行。

### ROS 1 的两个终端

终端 A 启动仿真并保留窗口。

```bash
source /opt/ros/noetic/setup.bash
source "$HOME/qinglan_noetic_ws/devel/setup.bash"
python3 run.py car --ros1 --world cave --site cave_spine --rviz
```

终端 B 先检查时钟、位置和一帧激光。最后一条取消息头，可避免打印整圈扫描数据。

```bash
source /opt/ros/noetic/setup.bash
source "$HOME/qinglan_noetic_ws/devel/setup.bash"
rostopic echo -n 1 /clock
rostopic echo -n 1 /car/map_pose
rostopic echo -n 1 /car/odom
rostopic echo -n 1 /car/lidar/front/scan/header
```

### ROS 2 的两个终端

终端 A 使用 Harmonic。若改用 Isaac Sim，先按 [ROS 2 手册](ROS2.md) 第 9 节准备独立 Isaac 终端，与系统端保持相同的 `ROS_DOMAIN_ID=42`，改为 `"$ISAAC/python.sh" run_isaac.py car --world cave --site cave_spine --ros`。只启动其中一端。

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42
python3 run.py car --world cave --site cave_spine
```

终端 B 与终端 A 使用相同的 ROS 2 域。此处仿真示例使用 `ROS_DOMAIN_ID=42`，使用其他域时所有相关终端保持一致。下列命令读一帧，若长时间等待请用 Ctrl+C 退出并排查。

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42
ros2 topic echo /clock --once --qos-reliability best_effort
ros2 topic echo /car/map_pose --once --qos-reliability best_effort
ros2 topic echo /car/odom --once --qos-reliability best_effort
ros2 topic echo /car/lidar/front/scan --field header --once --qos-reliability best_effort
```

### 什么结果算正常

| 对照项 | 预期结果 |
|---|---|
| `cave` 场景内初始位置 | X ≈ 0 m，Y ≈ 18 m，模型放置 Z = 0.015 m。接触地面后 Z 可变 |
| `/car/map_pose` | `header.frame_id` 为 `map`，X ≈ 1500 m，Y ≈ 18 m，偏航约 +90° |
| `/car/odom` | 默认上电首帧的位置与偏航均接近零。局部 X 沿起始车头方向，Y 指向起始车头左侧 |
| 换成 `--world qinglan --site cave_spine` | 仍在同一个全图点。此时世界原点已改变，不能再给 `map_pose` 加 1500 m |
| 水平直行 1 m | 全图 Y 约增 1 m，局部里程计 X 约增 1 m。里程计速度 `twist.twist.linear.x` 代表车体前向速度 |
| 观测异常 | 先比较 `/clock`、消息头和 TF，再检查是否使用了两套发布者或同名仿真实例 |

`starter` 与 `bench` 是独立场地。其 `map` 仅代表当前世界，无法直接叠加城区航点。需要用距区域左下角的距离定位时，按[分区边界](MAP.md)换算。分区的局部原点通常在中心。

## 3. 用代码读第一帧

保留终端 A，在**已加载对应环境**的终端 B 中粘贴一个完整代码块，默认读取上面的四轮巡检车。将第一行的 `car` 改成其他单机入口也能读对应的 `map_pose`。代码只订阅，等待最多 10 个墙钟秒，输出采样时间、米制位置及航向角。

### ROS 1 Python

```bash
python3 - car <<'PY'
import math
import sys
import rospy
from geometry_msgs.msg import PoseStamped

kind = sys.argv[1]
rospy.init_node("qinglan_pose_reader", anonymous=True)
m = rospy.wait_for_message("/" + kind + "/map_pose", PoseStamped, timeout=10.0)
if m.header.frame_id != "map":
    raise RuntimeError("意外坐标系 " + m.header.frame_id)
p, q = m.pose.position, m.pose.orientation
yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
print(f"t={m.header.stamp.to_sec():.3f} s  map=({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) m  yaw={math.degrees(yaw):.1f}°")
PY
```

### ROS 2 Python

```bash
python3 - car <<'PY'
import math
import sys
import time
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.qos import qos_profile_sensor_data

kind = sys.argv[1]
rclpy.init(args=[])
node = rclpy.create_node("qinglan_pose_reader")
try:
    samples = []
    sub = node.create_subscription(PoseStamped, "/" + kind + "/map_pose",
                                   samples.append, qos_profile_sensor_data)
    deadline = time.monotonic() + 10.0
    while rclpy.ok() and not samples and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not samples:
        raise RuntimeError("未收到位姿，请检查场景、ROS_DOMAIN_ID 和发布端")
    m = samples[-1]
    if m.header.frame_id != "map":
        raise RuntimeError("意外坐标系 " + m.header.frame_id)
    p, q = m.pose.position, m.pose.orientation
    stamp = m.header.stamp.sec + 1e-9*m.header.stamp.nanosec
    yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
    print(f"t={stamp:.3f} s  map=({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) m  yaw={math.degrees(yaw):.1f}°")
finally:
    node.destroy_node()
    rclpy.shutdown()
PY
```

两个例子都读取消息自身的时间戳。持续运行的算法应改成长期订阅，把最近有效的状态交给控制循环。ROS 1 通过启动文件设置 `/use_sim_time`。跟随场景时钟的 ROS 2 定位节点可加 `--ros-args -p use_sim_time:=true`。PX4 共用入口默认使用 `use_sim_time:=false`，飞控与载荷融合前按[时钟说明](PX4_IO.md)核对时间戳。仿真暂停时仍需使用单调墙钟检测断流。

## 4. 从默认配置找到需要的传感器

在工程根目录运行以下工具即可离线查表。双版本手册的[话题查询](ROS_USAGE.html#topics)列出默认配置。改过 TOML 时，命令行和仿真启动器要使用同一份文件。

```bash
python3 tools/ros_interfaces.py car --sensors --control
python3 tools/ros_interfaces.py rover --config config/multi.toml --sensors --control
python3 tools/ros_interfaces.py humanoid --sensors --control --json
python3 tools/ros_interfaces.py quad --sensors --pad
python3 tools/ros_interfaces.py plane --sensors --control
```

`--control` 显示车速、足式关节目标或固定翼云台输入，飞行控制另走 PX4。要查看共用飞控接口，可运行 `python3 tools/px4_io.py sim quad --dry-run`。`--pad` 列出识别器的可选结果。清单中的方向用于可选跨版本网关。编写本机算法时，按 **command 由算法发布，其余公开数据由算法订阅** 来接线。运行时还要看话题是否有发布者、数据是否持续更新。

| 数据 | 建议读取字段 | 常见误用 |
|---|---|---|
| `PoseStamped` | `header.stamp`、`frame_id`、`pose.position`、`pose.orientation` | `map_pose` 是仿真真值。评估 SLAM 时仅用它算误差 |
| `Odometry` | `header.frame_id`、`child_frame_id`、`pose.pose`、`twist.twist` | 差速车可能从零起算，阿克曼车的位姿包含场景偏移。不要把车体速度直接当地图速度 |
| `LaserScan` | `angle_min + i × angle_increment`、`ranges[i]`、量程上下限 | 无回波、无穷大和越界值要单独处理。巡检车合并扫描适合观察端点，建图保留各自射线原点 |
| `PointCloud2` | `fields`、`point_step`、`row_step`、字节序、时间戳和坐标系 | 多线雷达使用 `points`。默认轿车、越野车和足式模型没有顶置单线 `scan` |
| 毫米波检测点云 | `x y z range azimuth elevation radial_velocity snr` | [检测模型](../fleet/radar.py)用相邻观测估计径向速度，空帧可表示没有检测。不能直接当成目标世界速度 |
| RGB-D | `Image.encoding`、`step`、`CameraInfo.K`（ROS 2 Python 用 `k`）及光学帧 | 深度先核对编码和单位。相机光学坐标右、下、前，基座坐标前、左、上 |
| `Imu` 与 `JointState` | 角速度、线加速度、关节名、角度与速度 | 按时间对齐。关节用名字配对，允许不同后端数组顺序不同 |

### 修改安装位置后如何验证

1. 以差速车为例，先对照 [rover.toml](../config/rover.toml) 与 [multi.toml](../config/multi.toml)，查看 `[[sensors]]`、`name`、`topic`、`xyz` 和 `rpy_deg`。传感器名前缀、话题和坐标系应保持唯一。
2. 用上面的 `--config config/multi.toml` 清单确认实际输出。停止旧场景，ROS 1 用 `python3 run.py rover --ros1 --world bench --config config/multi.toml --rviz`，ROS 2 用 `python3 run.py rover --world bench --config config/multi.toml`。
3. 在 RViz 里以 `base_link` 为固定坐标系，添加 TF、对应的扫描或点云，观察正前方标定物。换成 `map` 检查运动时障碍物是否仍落在相同位置。检查量程、视场、遮挡和时间同步。
4. 发布到工程预制资产前再执行 `python3 workspace.py build`。日常改传感器后重启即可。完整重建使用 Python 3.11 以上和 NumPy，Noetic 默认 Python 3.8 可直接运行日常启动器。

## 5. 让车辆按规划结果运动

规划节点读取定位、地图和障碍物，输出路径或带时间的轨迹。**轨迹跟踪器**读取当前状态和轨迹，持续发布 `Twist`。底盘控制器把它转换为轮速和转角。工程没有把任意 `nav_msgs/Path` 自动转换成速度的通用节点。

| 入口 | 输入话题 | 几何约束 | 先用哪个场景 |
|---|---|---|---|
| `rover` | `/rover/cmd_vel` | 差速，允许原地转向。参考点为驱动轴中点的地面投影 | `bench` 标定或 `starter` 空场 |
| `car` | `/car/cmd_vel` | 阿克曼，最小转弯半径约 1.38 m | `lab` 或 `cave_spine` 起点 |
| `sedan` | `/sedan/cmd_vel` | 阿克曼，最小转弯半径约 5.16 m | `starter`，再试 `grade_08` |
| `offroad` | `/offroad/cmd_vel` | 阿克曼，最小转弯半径约 4.96 m | `starter`，再试 `gravel_1` |

三款阿克曼车的参考点都在后轴中心地面投影。表中的最小半径按低速转向几何计算。`linear.x` 为前向速度 v，单位 m/s。`angular.z` 为横摆角速度 ω，单位 rad/s。控制器需要 `ω = v × κ`，其中 κ 为有符号曲率。例如车辆以 1 m/s 沿半径 8 m 的左弯前进，发送 1.0 与 0.125。转角、方向盘角和度数都不能直接作为 ω。四车在 30 m/s 时按侧向加速度约束计算的半径至少为 300 m，跟踪器应在入弯前减速。参数和测试流程见[运动约束说明](MOTION.md)。

### 先用现成工具验证闭环

退出原场景，在空旷的 `starter` 启动同一台虚拟车，确认没有键盘、其他跟踪器或实际硬件接入。下列 A、B 两列在不同终端运行，均先加载对应环境。先运行只读验收，成功后再运行试车命令。

| 环境 | 终端 A | 终端 B 只读验收 | 终端 B 短距离试车 |
|---|---|---|---|
| ROS 1 | `python3 run.py car --ros1 --world starter` | `python3 -m ros1.check car` | `python3 -m ros1.check car --drive-test` |
| ROS 2 | `python3 run.py car --world starter` | `python3 tools/planner_demo.py car --observe-only` | `python3 tools/planner_demo.py car --distance 1 --speed 0.25` |

[ROS 1 验收](../ros1/check.py)会检查仿真来源、话题和初始静止条件，试车约 0.10 m 后用速度反馈确认停车。[ROS 2 直线示例](../tools/planner_demo.py)沿起步方向跟踪短直线，进入终点容差后发送零速。它没有避障功能，需另看 `odom` 确认实际停车。两个示例均支持四款轮式车辆。

### 换成自己的跟踪器

1. 每次回调校验时间戳、四元数、定位状态和坐标系。缓存最新有效状态。点云按其采样时刻查 TF，避免把上一时刻的位姿用于当前扫描。
2. 每 50 ms 计算一次控制量。ROS 1 的发布端使用 `rospy.Publisher("/car/cmd_vel", Twist, queue_size=1, latch=False)`。ROS 2 的发布端使用 `node.create_publisher(Twist, "/car/cmd_vel", 1)`，保持可靠、非持久化。两边都从 `geometry_msgs.msg` 导入 `Twist`。
3. 每个周期新建 `Twist()`，给 `linear.x`、`angular.z` 赋值。按车体能力限制速度、曲率和变化率。参考[运动模型与 C++ 接口](PLANNING.md)和[自编控制器](../fleet/controller.py)。
4. [复位、里程计归零、恢复现场](LIFECYCLE.md)后清空轨迹和同步队列，等待新参考系的有效位姿。这些操作不一定伴随仿真时间回退。时钟回退、反馈停更、目标撤销、轨迹过期或没有可行路径时，丢弃旧轨迹，发零速并等待新状态。四车默认指令超时 0.50 s，阿克曼车还检查 0.40 s 里程计超时。实际制动距离要看反馈。
5. 验收至少记录时间、期望与实测速度、横向误差、航向误差和终点误差。保留唯一的控制源。内部话题 `/rover/drive` 和 `/车名/actuator/*` 由底盘控制层管理。

## 6. 人形与机器狗如何接运动策略

两端的输入都是 `sensor_msgs/JointState`（ROS 2 为 `sensor_msgs/msg/JointState`），发布到 `/humanoid/joint_targets` 或 `/quadruped/joint_targets`。订阅同前缀 `joint_states`、`imu`、`odom` 和 `map_pose`。腿式模型没有接受机体速度指令的步态控制器。

```bash
# 可离线查看关节名称和限位，检查预设的目标数组
python3 tools/posture.py humanoid --list
python3 tools/posture.py quadruped --list
python3 tools/posture.py quadruped crouch --dry-run
```

| 步骤 | ROS 1 | ROS 2 Harmonic |
|---|---|---|
| A 启动人形 | `python3 run.py humanoid --ros1 --world starter` | `python3 run.py humanoid --world starter` |
| B 只改颈部 | `python3 tools/posture.py humanoid --joint neck_yaw=0.2 --ros1` | `python3 tools/posture.py humanoid --joint neck_yaw=0.2` |
| A 改用机器狗 | `python3 run.py quadruped --ros1 --world starter` | `python3 run.py quadruped --world starter` |
| B 屈膝 | `python3 tools/posture.py quadruped crouch --duration 3 --ros1` | `python3 tools/posture.py quadruped crouch --duration 3` |

人形 26 轴、机器狗 12 轴。策略输出 `name` 和等长的 `position`，单位 rad。局部更新保留其余目标，重名、越界、未知或非法值会导致整条指令被拒绝。先在低幅度下比较指令角和实测角，再结合 IMU、基座高度和足端位置检查稳定性。`stand` 将关节目标归零，不能让跌倒的机体自行起身。位置伺服不包含平衡、步态规划或抓取策略，细节见[具身机器人手册](EMBODIED.md)。

## 7. 飞行器、云台和降落板如何接算法

| 任务 | 订阅 | 输出或下一步 |
|---|---|---|
| 四旋翼上下感知 | `/quad/lidar/up/points`、`/quad/lidar/down/points` | 分别核对两部雷达坐标系和时间。项目不自动将点云转成飞控避障指令 |
| 固定翼前视 | `/plane/gimbal/image`、`camera_info`、`joint_states`（同一前缀） | `/plane/gimbal/yaw_cmd` 与 `/plane/gimbal/pitch_cmd` 分别发布 Float64，单位 rad，正偏航向左、正俯仰向下 |
| 双尺度标记 | `/quad/landing/image`、`camera_info`、识别器的 `visible`、`pose_valid`、`pose` | 只在同一时刻的位姿有效时用光学系相对量。先用静态验码，再接自主降落逻辑 |
| 飞行规划 | `/quad/map_pose` 或 `/plane/map_pose` 作真值对照，实际状态来自飞控 | ROS 1 用 MAVROS。ROS 2 选 PX4 DDS 或已有飞控状态节点。机体飞行目标交给 PX4 |

### 先验证感知，再接飞控

- **ROS 1** 可用 `python3 run.py plane --ros1 --no-px4 --world airport --rviz` 做地面载荷测试。要飞行需要 Classic 版 PX4，移除 `--no-px4` 并指定 `--px4`。需要 MAVROS 时加 `--mavros`，详见 [MAVROS 说明](PX4_MAVROS.md)。
- **ROS 2 Harmonic** 用 `python3 run.py plane --world airport --ros --dds`。`--ros` 开启机载感知、云台和位姿通道，`--dds` 启动 Agent。用 `python3 tools/px4_io.py sim plane` 检查状态。实机接入和自定义消息见[共用算法指南](PX4_IO.md)。
- **复用机载程序** 先按[共用节点说明](PX4_IO.md)配置驱动名称与时钟。已有 `fcu_comm` 时，用 `python3 tools/px4_io.py sim plane --state-topic /fcu_comm/state/simple_vehicle` 只检查该自定义状态。实机在独立域中改为 `real`。两端都须加载 `custom_msgs` 并运行原有发布节点。话题映射不转换消息类型。
- **Isaac Sim** 飞机使用 Gazebo 与 PX4 的运动结果，在 Isaac 中同步并渲染感知。按[镜像操作](DUAL_SIM.md)保持相同机型、世界和起点，避免同时在两端发布同名话题。
- **静态验码** 可选 `python3 run.py dock --ros1 --start check --pad-distance 1 --qr` 或 `python3 run.py dock --start check --pad-distance 1 --qr`。车辆和飞机固定，不启动飞控。检查[双码判据](LANDING.md)再做联动。`dock` 使用的是巡检车 `car`。

飞机没有工程提供的 `cmd_vel` 控制入口。请核对飞控接口自身使用的坐标系与原点，尤其区分地图 ENU 与 PX4 本地 NED。两者原点重合且航向基准一致时，向量可按 `(N,E,D) = (Y,X,−Z)` 交换和取反。原点不同时先扣除原点偏移，姿态与机体系还需单独旋转。MAVROS 可能已做坐标转换，应先核对所用接口。飞行器真值不等于飞控估计或已进入自动控制模式。

## 8. 联调时按数据流排查

| 现象 | ROS 1 | ROS 2 | 重点判断 |
|---|---|---|---|
| 有场景没有话题 | `rosnode list`、`rostopic list` | `ros2 node list`、`ros2 topic list -t` | 静态模式、缺少桥、Master 或域不一致 |
| 话题存在但收不到 | `rostopic info /car/odom` | `ros2 topic info /car/odom -v` | 有无有效发布者、仿真是否在播放、ROS 2 订阅 QoS 是否兼容 |
| 点云飘移 | `rosrun tf tf_echo map base_link` | `ros2 run tf2_ros tf2_echo map base_link` | 时间戳、固定坐标系、重复发布 TF、是否关闭了地图对齐 |
| 速度指令无响应 | `rostopic info /car/cmd_vel` | `ros2 topic info /car/cmd_vel -v` | 唯一发布者、控制订阅端、里程计是否新鲜，阿克曼车不能原地旋转 |
| 算法在实测和回放差异很大 | `rosbag info` 加文件名 | `ros2 bag info` 加录包目录 | 缺失静态外参、重复时钟、回放了旧控制指令、传感器配置不一致 |

ROS 1 的 `tf_echo` 由 `ros-noetic-tf` 提供，若未安装也可在 RViz 中查看 TF 树。

保存复现实验时，记录机型、地图、完整启动命令、传感器配置、定位来源、控制参数和录包起止时刻。保留 `--generate-only` 导出的 `coordinates.json` 可复查出生点。重放时关闭原仿真和控制发布者，只重放需要的观测。录放命令与对应版本的独立环境设置见 [ROS 1 手册](ROS1.md) 和 [ROS 2 手册](ROS2.md)。

[ROS 2 传感器 QoS 建议](https://reps.openrobotics.org/rep-2003/) · [公开话题定义](../qinglan_io/channels.py) · [ROS 1 运行检查](../ros1/check.py) · [ROS 2 运行检查](../tools/verify_native.py)
