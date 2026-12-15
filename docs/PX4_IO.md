# 仿真和实机共用同一套飞行算法

仿真端运行 PX4 SITL，实机端接机载 PX4。**在两端选择相同的状态接口、消息类型和算法启动命令**，通过 [px4_io.json](../config/px4_io.json) 区分命名空间、载荷驱动话题和时钟策略。[px4_io.py](../tools/px4_io.py) 先检查接口。未提供节点命令时，检查结束即退出。提供命令时，检查通过后才把重映射和时间参数交给该节点。检查器不常驻、不转发消息，不会自动解锁、切换模式或发送飞行目标。

| 选择 | 状态来源 | 使用条件 |
|---|---|---|
| ROS 2 默认模式 | PX4 的位置、姿态和状态 | 两端已有匹配的 `px4_msgs` 和 uXRCE-DDS 链路 |
| ROS 2 已有飞控通信节点 | `--state-topic /fcu_comm/state/simple_vehicle` | 两端运行原有通信节点并加载 `custom_msgs` |
| ROS 1 Noetic | MAVROS | Ubuntu 20.04 参照 [Classic 与 MAVROS](PX4_MAVROS.md)，使用 `--ros1 --mavros` |

同一套 ROS 2 节点可跨仿真和实机复用，前提是两端的字段、单位、坐标系和时钟语义一致。ROS 1 和 ROS 2 使用不同的客户端库和消息绑定。跨系统复用时保留算法核心，分别选择对应的 ROS 接口。x86 和 ARM 部署 C++ 节点还需为各自架构编译。已有 `fcu_comm` 的项目可直接看第 3 节。

## 1. 在 Ubuntu 22.04 启动仿真

先准备 ROS 2 Humble、Gazebo Harmonic、`python3-tomli` 和适用于 Harmonic 的 ROS 桥。Humble 的默认 Gazebo 版本是 Fortress，使用 Harmonic 应按 [Gazebo 官方组合说明](https://gazebosim.org/docs/harmonic/ros_installation/) 配置 `ros-humble-ros-gzharmonic`，避免与默认桥混装。Ubuntu 24.04 可换成 Jazzy。构建工具链和依赖见 [PX4 准备说明](PX4_SETUP.md)。

在青岚工程根目录执行。首次用 `--install` 构建，此后直接加载环境即可。已有构建可用 `--px4` 指定。默认在工程外准备 PX4 和通信组件。

```bash
source /opt/ros/humble/setup.bash
python3 tools/px4_setup.py --install
source "$HOME/.local/share/qinglan/px4/$ROS_DISTRO/setup.bash"
export ROS_DOMAIN_ID=42
python3 run.py plane --ros --dds
```

上例使用 42 作为独立仿真域。把启动和检查命令中的 `plane` 一起换成 `quad` 可测试四旋翼。`dock` 动态场景的飞控按照 `quad` 检查。静态 `dock --start check` 不启动 PX4，不能搭配 `--dds`。

`--ros` 开启 Gazebo 载荷、地图位姿和时钟桥接。`--dds` 单独负责启动并随仿真回收一个 Agent，默认 UDP 8888。复用已有 Agent 时省略 `--dds`。仿真端自定义端口可在启动前导出 `PX4_UXRCE_DDS_PORT`，对应的 Agent 必须使用同一个端口。`sim`、`real` 不会设置域号，未设置 `ROS_DOMAIN_ID` 时工具显示默认域 0。

第二个终端也在工程根目录运行。以下示例只读位置估计，计算水平地速，单位为 m/s。只想检查数据时去掉 `--` 及其后的命令。

```bash
source /opt/ros/humble/setup.bash
source "$HOME/.local/share/qinglan/px4/$ROS_DISTRO/setup.bash"
export ROS_DOMAIN_ID=42
python3 tools/px4_io.py sim plane -- python3 tools/px4_state.py
```

[地速示例](../tools/px4_state.py) 订阅原生 `VehicleLocalPosition`。当 `v_xy_valid` 有效且 `vx`、`vy` 均为有限数时，输出水平地速，按消息时间戳约每 0.5 秒打印一次。地速与空速含义不同。这个示例自身只订阅位置，前置检查仍会等待原生三路状态。

本工程为独立 SITL 设置四旋翼水平速度上限 20 m/s 和固定翼校准空速上限 60 m/s。使用 `px4_io.py` 检查接口不会改写飞控参数。固定翼应另查有效的校准空速，不能用地速示例验收，详见[运动约束说明](MOTION.md)。

换成自己的节点时先加载算法工作区，再把 `--` 后的内容改为实际节点命令，例如 `ros2 run my_package my_node`。节点要接受 ROS 2 的 `--ros-args`。工具不支持在 `--` 后直接传入 `ros2 launch`。使用 launch 文件时，把对应的 remappings 和时间参数配置到目标 Node。

**Isaac Sim** 保留 [Gazebo 飞行动力学和位姿同步](DUAL_SIM.md)。由 Isaac Sim 发布载荷时，Gazebo 终端用 `python3 run.py plane --dds`，另启位姿同步和 Isaac Sim 的 `--ros`。避免两套仿真器同时发布同名图像或时钟。固定翼使用 `--payload` 还要按镜像说明单独桥接 [云台关节反馈](../config/mirror_gimbal.yaml)。所有 ROS 2 进程应设置相同的仿真域号。

## 2. 在实机运行同一节点

实机使用飞控板上已部署的 PX4。机载计算机不运行 `run.py` 或 SITL。在飞控与机载机之间核对固件、消息定义、串口或 UDP、命名空间及 DDS 域。已部署的通信服务继续使用，无需再起一个 Agent。

使用 PX4 原生 ROS 2 时，机载机需有对应 ROS 2、匹配的 Agent、消息包及算法依赖。有载荷时还需启动真实驱动。默认示例使用 PX4 和 `px4_msgs` v1.16.2。若飞控与该版本匹配，可在加载系统 ROS 2 后首次运行 `python3 tools/px4_setup.py --components agent msgs --install`。如果实机固件与默认标签不同，优先使用实机匹配的消息包和同版 SITL，详见 [复用已有目录](PX4_SETUP.md)。

需要手动运行 Agent 时，另开终端，先加载与算法端一致的 ROS 2 和 Agent 环境，按实际连接设置下列变量。使用串口时运行 `MicroXRCEAgent serial --dev "$FCU_DEVICE" -b "$FCU_BAUD"`，设备和波特率要与飞控配置相符。使用 UDP 时改为 `MicroXRCEAgent udp4 -p "$FCU_PORT"`，核对飞控配置的机载机地址及端口。两种方式选一种。详见 [PX4 客户端与 Agent](https://docs.px4.io/v1.16/en/middleware/uxrce_dds)。

在机载机另开终端。这里以实机 DDS 域 0 为例，须与飞控的 `UXRCE_DDS_DOM_ID` 相同。示例第二行加载安装工具生成的环境。若复用外部工作区且未运行安装工具，改为加载本机对应工作区。

```bash
source /opt/ros/humble/setup.bash
source "$HOME/.local/share/qinglan/px4/$ROS_DISTRO/setup.bash"
export ROS_DOMAIN_ID=0
python3 tools/px4_io.py real plane -- python3 tools/px4_state.py
```

**隔离仿真与实机。** `sim` 和 `real` 是配置选择，不能证明远端身份。相同域内若存在同名发布端，可能订阅到另一台飞机。使用不同 DDS 域或隔离网络，并核对飞控身份。先运行只读检查，再自行选择经过验证的节点。传入的节点有自身的发布权限。

## 3. 已有自定义飞控接口

若算法已经订阅 `/fcu_comm/state/simple_vehicle`，**两端都要运行现有的飞控通信节点**，并在通信节点、检查器和算法终端加载提供 `custom_msgs/msg/SimpleVehicle` 的 ROS 2 工作区。此工程只登记了接口，不包含 `fcu_comm`、`custom_msgs`，也不从 `px4_msgs` 合成该消息。

将通信节点分别接到 SITL 和真实飞控。原通信链路仅使用 MAVLink 时，仿真可用 `python3 run.py plane --ros`，无需为这条链路加 `--dds`。若通信节点自身依赖 PX4 原生 DDS，仍须准备对应的 Agent 与消息包。下列命令在各自机器、已加载工作区的终端中分别运行，通信节点和算法应处于同一侧的域。

```bash
# 仿真机，示例域 42
export ROS_DOMAIN_ID=42
python3 tools/px4_io.py sim plane --state-topic /fcu_comm/state/simple_vehicle
```

```bash
# 机载机，示例域 0
export ROS_DOMAIN_ID=0
python3 tools/px4_io.py real plane --state-topic /fcu_comm/state/simple_vehicle
```

两条命令只检查接口。若要启动同一套算法，在两条命令末尾追加相同的 `-- ros2 run my_package my_node`，用实际包名和节点名替换示例。第 1 节的地速示例依赖原生 `VehicleLocalPosition`，不能直接读取 `SimpleVehicle`。

`--state-topic` 只能选择 `extra_inputs` 已登记的算法侧名称。选择后，工具完全移除原生 `/fmu/*` 检查和重映射，禁止使用 `--namespace`。还可检查显式要求的载荷、附加输入和启用的仿真时钟。若要同时核对原生三路状态和自定义状态，请改用 `--require /fcu_comm/state/simple_vehicle`，同时加载两套消息包。

## 4. 调整载荷和飞控话题

[默认配置](../config/px4_io.json) 假定两端载荷同名，飞控命名空间为空，`use_sim_time` 均为 `false`。可以复制一份本机配置，通过 `tools/px4_io.py` 的 `--config 文件路径` 加载。这里的 `--config` 与 `run.py` 的地面载具配置分开。下表列出可按设备调整的示例。

| 配置项 | 示例 | 含义 |
|---|---|---|
| `real.namespace` | `"/uav1"` | 飞控实际发布到 `/uav1/fmu/...` |
| `real.topics` 中的 `/quad/lidar/down/points` | `"/lidar_down/points"` | 下视雷达须提供 `sensor_msgs/msg/PointCloud2` |
| `real.topics` 中的 `/plane/gimbal/image` | `"/camera/image_raw"` | 相机须提供 `sensor_msgs/msg/Image` |
| `real.topics` 中的 `/plane/gimbal/camera_info` | `"/camera/camera_info"` | 同步核对内参和分辨率 |
| `real.topics` 中的 `/fcu_comm/state/simple_vehicle` | `"/uav1/fcu_comm/state/simple_vehicle"` | 重映射已登记的附加状态输入，算法侧仍使用原名 |
| `sim.use_sim_time` | `true` | 让启动的 ROS 2 节点使用仿真时钟，并额外检查 `/clock`。实机固定为 `false` |

`topics` 的键是算法侧固定名称，值是驱动侧实际名称。只支持登记过的载荷接口和附加输入，不允许在这里改写 `/fmu/*`。同一机型的两条接口不能映射到同一个目标。添加其他状态源时，在顶层 `extra_inputs` 登记完整话题名和 `包名/msg/消息名`。

原生话题由工具按本机 `px4_msgs` 的非零 `MESSAGE_VERSION` 添加 `_vN` 后缀。命名空间优先顺序为 `--namespace`、仅仿真使用的 `PX4_UXRCE_DDS_NS`、配置文件的 `namespace`。仿真启动和检查终端应使用一致的命名空间。它只作用于原生飞控话题，不能改变载荷和附加输入，也不会修改远端参数。用 `--require` 时传算法侧完整基础名，无需附加实际命名空间或版本后缀。可重复使用该选项。

| 需要核对的内容 | 运行命令 |
|---|---|
| 不连接 ROS，预览仿真映射 | `ROS_DOMAIN_ID=42 python3 tools/px4_io.py sim plane --dry-run` |
| 预览实机地速示例将收到的重映射 | `ROS_DOMAIN_ID=0 python3 tools/px4_io.py real plane --dry-run --namespace uav1 -- python3 tools/px4_state.py` |
| 额外检查固定翼图像 | `ROS_DOMAIN_ID=42 python3 tools/px4_io.py sim plane --require /plane/gimbal/image` |
| 额外检查四旋翼上下点云和下视相机 | `ROS_DOMAIN_ID=0 python3 tools/px4_io.py real quad --payload` |
| 额外检查指定话题是否存在同类型订阅端 | `ROS_DOMAIN_ID=42 python3 tools/px4_io.py sim quad --require /fmu/in/trajectory_setpoint` |

上表使用仿真域 42 和实机域 0 作为示例，请替换为目标环境的实际域号。`--dry-run` 只列出接口和命令，不启动节点。离线环境未加载匹配的 `px4_msgs` 时只显示基础名，实际版本后缀要在线核对。

## 5. 通过检查代表什么

带星号的接口必须在同一等待窗口内达标，默认 15 秒，可用 `--timeout 30` 调整。未加星号的接口仍可参与重映射，检查器不等它们的数据。超时或类型不符时不执行后续命令。

| 必检条件 | 具体接口与通过标准 |
|---|---|
| 原生状态 | `/fmu/out/vehicle_local_position`、`/fmu/out/vehicle_attitude`、`/fmu/out/vehicle_status`，分别为 `px4_msgs/msg/VehicleLocalPosition`、`VehicleAttitude`、`VehicleStatus`。每路必须只有一个同类型发布端，并各收到至少两帧 |
| 自定义状态及其他必检读接口 | 每路必须只有一个类型匹配的发布端，至少接收一帧。包括显式要求的其他飞控读接口、载荷以及启用的 `/clock` |
| `quad --payload` | `/quad/lidar/up/points`、`/quad/lidar/down/points` 为 PointCloud2，`/quad/landing/image` 为 Image，`/quad/landing/camera_info` 为 CameraInfo |
| `plane --payload` | `/plane/gimbal/image` 为 Image，`/plane/gimbal/camera_info` 为 CameraInfo，`/plane/gimbal/joint_states` 为 JointState。载荷反馈使用 `sensor_msgs/msg` 类型 |
| 显式要求的写接口 | 至少一个订阅端，所有已发现订阅端类型匹配。不给飞控或云台试发命令，也不验证订阅者身份、控制模式或执行结果 |

- `--payload` 只增加传感器和关节反馈检查，不要求云台控制命令、`/tf`、`map_pose` 或二维码识别结果。仅接一部分载荷时，按需使用 `--require`。例如只验固定翼图像时不必等待云台反馈。
- 检查为启动前快照，不监测运行中断流，不证明定位有效、控制模式就绪或整机可以起飞。算法要检查有效标志、重置计数、时戳和数据新鲜度。检查器使用 Sensor Data QoS。事件型读话题如 `/fmu/out/vehicle_command_ack` 平时可能无数据，加入必检会导致等待超时。
- 不将仿真真值 `map_pose` 作为飞控估计。PX4 的 NED / FRD 与机器人侧 ENU / FLU、局部原点、相机外参和点云字段需分别核对。重映射只修改名称，不改变类型、字段、时间戳或坐标。
- 默认 `use_sim_time=false` 时，ROS 节点使用系统时钟，依赖 PX4 原生 DDS 同步的仿真应接近实时运行。使用 Gazebo 统一时钟时，按 [PX4 时钟同步说明](https://docs.px4.io/v1.16/en/ros2/user_guide) 让相关 ROS 2 节点使用 `/clock`，设 `sim.use_sim_time=true`，并在 SITL 侧关闭 `UXRCE_DDS_SYNCT`。工具只为所启动的节点传参，不代改其他节点或飞控配置。自定义通信节点的时钟转换需另行核对。
