# 独立准备 PX4 SITL 和 ROS 2 通信组件

从工程根目录运行 [tools/px4_setup.py](../tools/px4_setup.py)。默认选择 `px4 agent msgs` 三个组件，只检查本地路径和常用命令、列出计划，不联网、不写文件。**预览成功不等于依赖齐全**，请查看输出中的提示。只有在 Linux 上添加 `--install` 才会下载和编译缺少的组件，并生成 Bash 环境文件。脚本不使用 sudo，不改 shell 配置，不启动仿真、Agent 或控制节点，也不连接或刷写实体飞控。

## 1. 选择对应版本

| 系统 | ROS 2 | PX4 SITL | Micro XRCE-DDS Agent | px4_msgs |
|---|---|---|---|---|
| Ubuntu 22.04 | Humble | v1.16.2 | v2.4.2 | v1.16.2 |
| Ubuntu 24.04 | Jazzy | v1.16.2 | v2.4.3 | v1.16.2 |

两个平台都面向青岚的 Gazebo Harmonic 场景。Humble 默认使用 Fortress。[Gazebo 官方说明](https://gazebosim.org/docs/harmonic/ros_installation/)列出的 Humble + Harmonic 桥接包为 `ros-humble-ros-gzharmonic`，它与默认 `ros-humble-ros-gz*` 包冲突，应先确认所用环境。PX4 和消息定义采用同版标签。Agent 用各自 ROS 2 的 Fast DDS 依赖，通过 colcon 构建。外部 PX4 如改过消息定义，需要用对应的消息工作区。

**按需准备依赖**　下表区分安装工具检查的命令和后续运行所需的环境。首次拉取须能访问 GitHub 和 PX4 子模块。脚本不运行系统安装脚本，也不安装 ROS、Gazebo 或载荷驱动。

| 用途 | 需准备的环境 |
|---|---|
| 新建 PX4 SITL | Git、CMake、Make、Ninja、`gz` 命令，以及 [PX4 v1.16 Ubuntu 开发环境](https://docs.px4.io/v1.16/en/dev_setup/dev_env_linux_ubuntu)中的编译器、Python 包和 Harmonic 开发库 |
| 新建 Agent 或 px4_msgs | Git、CMake、colcon、对应的 ROS 2 开发环境、C++ 编译器及 ROS 2 接口生成依赖。只准备这两项可跳过 Gazebo 和 SITL |
| 运行 `python3 run.py plane --ros` 等飞行场景 | Harmonic、兼容的 `ros_gz_bridge`、`rclpy`、`tf2_ros`、NumPy 和标准 ROS 消息。Ubuntu 22.04 的系统 Python 3.10 需另装 `python3-tomli`，Python 3.11 及以上有内置 `tomllib` |
| 运行 [共用接口检查](PX4_IO.md) | ROS 2 的 `rclpy`、`rosidl_runtime_py` 和所检消息包。已有 `fcu_comm` 接口还需原通信节点和 `custom_msgs`，本工具不提供这两项 |

## 2. 首次安装

以 Jazzy 为例，在干净的 Bash 终端中执行。使用 Humble 时，把第一行的 `jazzy` 改为 `humble`。不要在同一终端混用两个 ROS 版本。

```bash
source /opt/ros/jazzy/setup.bash
python3 tools/px4_setup.py
python3 tools/px4_setup.py --install
source "$HOME/.local/share/qinglan/px4/$ROS_DISTRO/setup.bash"
```

脚本采用 `--ros-distro`、当前 `ROS_DISTRO`、`jazzy` 的优先顺序。新建 Agent 或消息工作区前须已加载同版本 ROS 2。只准备 PX4 可以省略 ROS 2 环境，仍应指定后续使用的发行版以便复用对应目录。

| 需求 | 示例命令 |
|---|---|
| 只预览 Humble 所需工作 | `python3 tools/px4_setup.py --ros-distro humble` |
| 只安装 PX4 SITL，配置放在 Humble 目录 | `python3 tools/px4_setup.py --ros-distro humble --components px4 --install` |
| 只补 Agent 与消息接口 | `python3 tools/px4_setup.py --components agent msgs --install` |
| 只编译消息 | `python3 tools/px4_setup.py --components msgs --install` |
| 指定工程外目录 | `python3 tools/px4_setup.py --root "$HOME/sim-tools" --install` |

`--root` 之下按 `humble` 和 `jazzy` 分开存放，默认根目录为 `~/.local/share/qinglan/px4`。自选根目录后按脚本打印的路径加载 `<root>/<发行版>/setup.bash`。后续分批加入组件时重复使用同一根目录和发行版，脚本会保留已登记的组件。每个终端都需要分别加载环境。尚未加载 ROS 时，路径中直接写 `humble` 或 `jazzy`，不要引用未设置的 `$ROS_DISTRO`。

## 3. 复用现有目录

已构建的 PX4 优先使用 `--px4`，其次为 `PX4_HOME`、上次成功登记的目录和 `~/PX4-Autopilot`。显式指定的目录必须包含可执行的 `build/px4_sitl_default/bin/px4`。如果只下载过源码且尚未编译，脚本会拒绝改动。希望改用独立副本时，在新终端撤销无效的 `PX4_HOME` 并省略 `--px4`。

已有兼容 Agent 或消息包时，首次请显式指定安装前缀。安装器不会自动从 `PATH` 或已加载的 ROS 工作区中挑选外部组件。以后可以复用已登记且仍可用的路径。下例假设 Agent 安装在 `/usr/local/bin`，消息工作区使用默认的独立包安装布局。

```bash
python3 tools/px4_setup.py --install \
  --px4 "$HOME/PX4-Autopilot" \
  --agent-prefix /usr/local \
  --msgs-prefix "$HOME/ros2_ws/install"
```

`--agent-prefix` 下应有可执行文件 `bin/MicroXRCEAgent`，外部 Agent 的共享库应已在该终端可用。`--msgs-prefix` 传入含 `local_setup.bash` 的工作区 `install` 目录，支持默认隔离布局和 `--merge-install` 合并布局。加载时也会引入同一工作区中的其他包。脚本检查外部组件的产物路径，**不会验证外部固件、Agent 和消息包的精确版本**。

## 4. 检查安装和通信

加载生成的环境后，按所选组件检查。未安装的组件可跳过。

```bash
test -x "$PX4_HOME/build/px4_sitl_default/bin/px4" && echo "SITL 可执行文件就绪"
command -v MicroXRCEAgent
ros2 pkg prefix px4_msgs
ros2 interface show px4_msgs/msg/VehicleLocalPosition
```

环境脚本按已安装组件设置 `PX4_HOME`、`PX4_AGENT_PREFIX`、`PX4_MSGS_PREFIX` 和 Agent 搜索路径，并加载对应的 colcon 环境。若找不到 `px4-gz_bridge`，先确认构建时已安装 Harmonic 开发库。仅存在 PX4 主程序无法保证 Gazebo 模块已编入。

本工程的 [SITL 启动逻辑](../fleet/flight_limits.py) 还会读取构建目录的 `etc/init.d-posix/rcS`，生成本次仿真独立的启动脚本。若该启动脚本缺少唯一的 `rc.vehicle_setup` 调用，需核对所用 PX4 版本。安装助手只准备组件，启动时的参数检查与速度验收见[运动约束说明](MOTION.md)。

下例选固定翼，把两处 `plane` 换成 `quad` 可检查四旋翼。两个终端都先加载相同的系统 ROS 和上面生成的环境。仿真域 42、实机域 0 仅为示例，工具不自动分配域。

```bash
# 终端 A，启动单机仿真
export ROS_DOMAIN_ID=42
python3 run.py plane --ros --dds
```

```bash
# 终端 B，检查 ROS 2 发现结果和实际收到的飞控状态
export ROS_DOMAIN_ID=42
ros2 topic list -t | grep '/fmu/'
python3 tools/px4_io.py sim plane
```

启动器读取 `PX4_HOME`，`--dds` 启动并管理 Agent，`--ros` 桥接机载载荷、地图位姿和时钟。两项可单独使用。若在另一个已加载环境的终端使用 `MicroXRCEAgent udp4 -p 8888` 或已有同端口 Agent，去掉仿真命令的 `--dds`。端口被占用时，启动器会报错，不会自动复用进程。

在 PX4 的 `pxh>` 控制台确认 `uxrce_dds_client status` 已连接。列表能看到话题只表示 ROS 2 已发现端点。默认检查还需要收到位置、姿态和状态消息。要检查载荷，在终端 B 的最后一条命令追加 `--payload`。接口与算法的复用方式见[仿真与实机共用节点](PX4_IO.md)，坐标与时间约定见[规划接入指南](PLANNING.md)。

## 5. 失败恢复与范围

- 组件分别构建。新副本使用固定标签，PX4 递归获取子模块，仅调用 `make px4_sitl`。Agent 和消息包各自使用独立 colcon 目录。已成功准备的组件重复执行时复用。
- 构建中途失败可先补齐缺少的依赖再运行同一命令。工具只续建自己下载且 Git 提交、已跟踪文件未变化的副本。若克隆中断留下不完整目录，检查原目录或指定新的 `--root`。不会自动清除目录、重置分支或覆盖人工改动的环境脚本。
- **ROS 1 Noetic / Gazebo Classic 11** 使用独立的 PX4 Classic 构建、机型插件与 MAVLink。此脚本不安装 Classic、MAVROS 或 GeographicLib 数据集。请按 [ROS 1 说明](ROS1.md) 单独准备运行环境，按需使用 `--ros1 --mavros`，详见 [MAVROS 接入](PX4_MAVROS.md)。

版本和构建依据可查 [PX4 固件发行记录](https://github.com/PX4/PX4-Autopilot/releases)、[px4_msgs 标签与同步说明](https://github.com/PX4/px4_msgs/releases)、[PX4 v1.16 的 ROS 2 Agent 版本表](https://docs.px4.io/v1.16/en/middleware/uxrce_dds)、[eProsima 发布记录](https://github.com/eProsima/Micro-XRCE-DDS-Agent/releases) 和 [colcon 合并安装布局](https://colcon.readthedocs.io/en/released/reference/verb/build.html)。
