# ROS 1 飞控状态接入

本页适用于 **Ubuntu 20.04、ROS 1 Noetic、Gazebo Classic 11** 和 PX4 v1.15 系列 Classic 构建。用 `--ros1 --mavros` 可以一起启动 PX4 SITL 与 MAVROS。默认不开启 MAVROS。仿真已有外部 MAVROS 时只用 `--ros1`，保留已有连接，避免两个进程争用 UDP 端口和 `/mavros` 命名空间。

ROS 1 算法直接订阅 MAVROS 和载荷话题。`tools/px4_setup.py`、`tools/px4_io.py`、`config/px4_io.json` 和 `--dds` 属于 [ROS 2 接入流程](PX4_IO.md)，本页的 Noetic 启动器不读取这份 JSON。

## 先准备环境

按 [Noetic 手册](ROS1.md) 第 1、5 节准备青岚工作区和对应的 Classic 机型。四旋翼与联合场景使用 `gazebo-classic` 目标的 iris，固定翼使用 `gazebo-classic_plane`。以下命令假定已经配置 Noetic 软件源，并使用默认 catkin 工作区。只测试载荷或已由其他进程运行 MAVROS 时，可跳过本机 MAVROS 安装。

```bash
source /opt/ros/noetic/setup.bash
source "$HOME/qinglan_noetic_ws/devel/setup.bash"
sudo apt-get install ros-noetic-mavros ros-noetic-mavros-extras ros-noetic-mavros-msgs
rospack find mavros
rospack find mavros_msgs
ls "$(rospack find mavros)/launch/px4.launch"
```

首次使用还需按 [PX4 的 ROS 1 安装说明](https://docs.px4.io/v1.15/en/ros/mavros_installation) 安装 GeographicLib 数据集。若 MAVROS 启动后提示缺少 `egm96-5.pgm`，先核对数据集和查找路径。实际启动时会检查 `mavros`、`mavros_msgs` 两个包以及 `px4.launch` 文件，数据集和飞控连接要另行确认。

## 选择一种仿真方式

从青岚工程根目录运行下表中的一条命令。每次只启动一个 PX4 实例。

| 用途 | 命令 |
|---|---|
| 四旋翼 | `python3 run.py quad --ros1 --mavros --px4 "$HOME/PX4-Autopilot"` |
| 固定翼 | `python3 run.py plane --ros1 --mavros --px4 "$HOME/PX4-Autopilot"` |
| 动态车机联合 | `python3 run.py dock --ros1 --start beside --mavros --px4 "$HOME/PX4-Autopilot"` |
| 复用外部 MAVROS | `python3 run.py quad --ros1 --px4 "$HOME/PX4-Autopilot"` |
| 单独测试四旋翼载荷 | `python3 run.py quad --ros1 --no-px4 --rviz` |

动态 `dock --start pad` 同样可用。`--mavros` 只支持 `--ros1` 下启动 PX4 的 `quad`、`plane` 和动态 `dock`。对地面载具、地图、静态展示、`dock --start check` 或 `--no-px4` 使用该参数会报错。生成的 `classic.launch` 引入 MAVROS 自带的 `px4.launch` 并设置 `gcs_url` 为空，保留 PX4 自身的地面站链路。启动器不自动解锁、切换模式或下发飞行目标。

本工程为单机 SITL 实例 0 设置的默认地址为 `udp://:14540@127.0.0.1:14580`。`@` 左侧是 MAVROS 本地监听端口，右侧是 PX4 端点。Gazebo 与 PX4 之间另用 TCP 4560。[PX4 v1.15 仿真说明](https://docs.px4.io/v1.15/en/simulation/) 列出 14580 等本地端口，[同版 ROS 教程](https://docs.px4.io/v1.15/en/simulation/ros_interface) 的示例还使用了 14557。以本机固件启动脚本和实际监听端口为准。

```bash
grep 'udp_offboard_port_' "$HOME/PX4-Autopilot/build/px4_sitl_default/etc/init.d-posix/px4-rc.mavlink"
# 以下显式传入默认端口。若已启动仿真，先退出旧实例
python3 run.py quad --ros1 --mavros --px4 "$HOME/PX4-Autopilot" --fcu-url 'udp://:14540@127.0.0.1:14580'
```

`--fcu-url` 只改变 MAVROS 端连接参数，需与 `--mavros` 同用，传入完整地址。若 PX4 配置了不同端口，将其 `udp_offboard_port_remote` 填在 `@` 左侧、`udp_offboard_port_local` 填在右侧。若脚本路径不同，请在本机 PX4 启动目录中查看 MAVLink 的实际配置。

## 离线检查

从工程根目录运行以下测试。测试使用简化机型和模拟的 ROS 包查询，检查默认地址、端口覆盖、参数冲突及 MAVROS 开关前后的世界文件和坐标清单。无需运行 ROS Master、Gazebo 或 PX4。

```bash
python3 -m unittest discover -s tests -p 'test_classic_mavros.py'
```

已有本地 PX4 Classic 构建时，还可以导出实际启动文件进行检查。

```bash
python3 run.py quad --ros1 --mavros --px4 "$HOME/PX4-Autopilot" --generate-only output/noetic_quad
grep -E 'qinglan_px4|mavros|fcu_url|gcs_url' output/noetic_quad/classic.launch
```

应看到一个 `qinglan_px4` 节点和一处 MAVROS 的 `px4.launch` 引用。导出跳过 ROS 包检查，不会连接飞控。生成文件引用本机绝对路径，换目录后需要重新生成。实际心跳、估计状态及载荷同步均需在线验证。

同目录的 `flight_limits.json` 记录仿真计划参数。运行时由独立 PX4 SITL 启动脚本加载并核对，MAVROS 只负责通信。Classic 使用外部机型的动力学，固定翼需单独核实校准空速，不能直接使用 Harmonic 的静态计算结果。详见[运动约束说明](MOTION.md)。

## 区分飞控估计、仿真真值与载荷

第二个终端加载相同工作区后，先看 `connected` 是否为 `true`，再看定位是否持续更新。心跳正常只能说明链路连通。定位话题还取决于 PX4 估计器、数据流和 MAVROS 插件配置。

```bash
rostopic info /mavros/state
rostopic echo -n 1 /mavros/state
rostopic hz /mavros/local_position/pose
```

| 来源 | ROS 1 话题 | 消息类型及用途 |
|---|---|---|
| MAVROS | `/mavros/state` | `mavros_msgs/State`，检查连接和当前模式 |
| MAVROS | `/mavros/local_position/pose` | `geometry_msgs/PoseStamped`，飞控估计的局部位姿 |
| MAVROS | `/mavros/imu/data` | `sensor_msgs/Imu`，姿态、角速度和线加速度 |
| 仿真真值 | `/quad/map_pose`、`/plane/map_pose` | `geometry_msgs/PoseStamped`，仅用于对照，比较前对齐局部原点、航向和采样时间 |
| 四旋翼载荷 | `/quad/lidar/up/points`、`/quad/lidar/down/points`、`/quad/landing/image` | 继续由传感器插件直接发布 |
| 固定翼载荷 | `/plane/gimbal/image`、`/plane/gimbal/joint_states` | 继续使用现有云台接口 |

`rostopic info` 应显示预期的发布者。若 `connected` 持续为假，先核对 SITL 进程、端口和是否重复启动 MAVROS。若能读到 `map_pose` 或图像，仍要单独确认飞控链路。`ros1.check` 和 `tools/ros_interfaces.py` 均不检查 MAVROS 话题。

## 实机复用

在独立的实机 ROS Master 上运行已有 MAVROS 和载荷驱动，保持相同的命名空间、话题类型及 TF 约定。实机不启动本工程的 Gazebo 或 SITL，确认 `/use_sim_time` 为假或未设置。若需单独启动 MAVROS，先按实际串口设备与波特率或网络配置填写 `FCU_URL`，再执行以下命令。

```bash
roslaunch mavros px4.launch fcu_url:="${FCU_URL:?请先设置实机连接地址}" gcs_url:=""
```

在实机端加载算法工作区，复用相同的 ROS 1 节点。先确认 `rostopic type /mavros/state` 返回 `mavros_msgs/State`。若飞控话题带命名空间，可在算法启动文件中重映射。例如实际话题为 `/uav1/mavros/state` 时，在算法的 `<node>` 下加入 `<remap from="/mavros/state" to="/uav1/mavros/state"/>`，其余订阅按实际名称对应调整。

MAVROS 的局部位姿通常按 ROS ENU 输出，避免重复按原始 PX4 NED 转换。实机没有仿真真值话题。相机和雷达仍由各自驱动发布，另行核对坐标系、时间戳、点云字段和外参。重映射只改变名称，若实机输出自定义消息，需由对应驱动或转换节点提供算法所需类型。
