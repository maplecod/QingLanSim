# 仿真上电、复位与里程计

**默认启动后自动上电，无需额外点击。** 想让智能体回到出生点，用“一键复位”。只想把当前位置设为新起点，用“里程计归零”。想继续上次试验，用“恢复现场”，先确认该后端支持保存。

## 1. 打开控制面板

下面以 Ubuntu 22.04、ROS 2 Humble、Gazebo Harmonic 的巡检车为例。先按 [ROS 2 手册](ROS2.md)安装依赖。两个终端都进入工程根目录。终端 A 启动仿真并保持运行。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=42
python3 run.py car --world starter
```

终端 B 用系统 Python 打开[本地控制面板](../tools/lifecycle.py)。图形界面需要 Tk，Ubuntu 可安装 `python3-tk`。关闭面板不影响仿真。

```bash
python3 tools/lifecycle.py car --panel
```

也可以运行 `python3 tools/lifecycle.py --panel` 浏览本机会话。先核对后端、机型、地图和状态，再进行操作。面板仅操作启动器在本机创建的仿真会话。仿真上电只启用对应的仿真控制与观测通道，不自动解锁 PX4，也不触发起飞。

### 其他后端

| 入口 | 终端 A 启动示例 | 终端 B 面板 |
|---|---|---|
| [Classic 11](ROS1.md) | `python3 run.py car --ros1 --world starter` | `python3 tools/lifecycle.py car --panel --backend classic` |
| [Isaac Sim](DUAL_SIM.md) | `"$ISAAC/python.sh" run_isaac.py car --world starter --ros` | `python3 tools/lifecycle.py car --panel --backend isaac` |

Classic 使用已加载 Noetic 和本机 catkin 工作区的终端，更新插件后重新编译。Isaac Sim 使用其内置 Python 启动，系统 Python 负责面板。动态车机联合使用入口名 `dock`，面板控制本次联合场景。

## 2. 选择启动方式

临时改变启动方式时，给仿真启动命令加 `--power`。下面每次只选一条，退出当前仿真后再换另一种。最后一条需提前在相同场景中保存过有效快照。

```bash
# 直接上电
python3 run.py car --world starter --power auto

# 等待面板点击“上电”，或在另一终端运行 python3 tools/lifecycle.py car on
python3 run.py car --world starter --power manual

# 恢复上次保存的现场并运行
python3 run.py car --world starter --power restore
```

长期设置可编辑 [config/lifecycle.toml](../config/lifecycle.toml)，或用 `--lifecycle 文件路径` 选择另一份配置。默认值如下。

```toml
[lifecycle]
auto_power_on = true
reset_odom_on_power = true
restore_last_state = false
```

- `auto_power_on` 为 `false` 时，启动器等待上电。日常开发保留 `true` 即可。
- `reset_odom_on_power` 控制普通上电时是否重新建立局部原点。设为 `false` 时，同一会话内再次上电可沿用已有里程计。第一次启动没有历史参考时仍从零开始。
- `restore_last_state` 为 `true` 时优先恢复匹配快照，保留保存时的局部里程计。需要同时运行不支持恢复的机型时，建议单独使用配置文件或为这些机型传 `--power auto`。
- 命令行 `--power` 优先于文件中的启动方式，只作用于本次启动。复位始终重新归零，恢复现场始终使用快照中的里程计参考。

## 3. 无图形界面时怎么操作

先在另一终端查询当前会话。可将表中的动作放在机型名后面。省略 `--backend` 时默认选择 `harmonic`。

```bash
python3 tools/lifecycle.py --list
python3 tools/lifecycle.py car status --json
python3 tools/lifecycle.py car pause
python3 tools/lifecycle.py car resume
```

| 动作 | 面板按钮 | 结果 |
|---|---|---|
| `on` | 上电 | 从断电状态进入运行，按配置建立局部参考 |
| `off` | 断电 | 停止本次会话的控制与观测，支持快照的机型会尝试保存现场 |
| `pause` | 暂停 | 暂停仿真时间，保留上电状态与局部原点 |
| `resume` | 继续 | 从暂停位置继续运行，沿用原参考系 |
| `reset` | 一键复位 | 回到本次启动设定的出生位姿，清零运动速度，重建局部原点并上电。飞行镜像的例外见下文 |
| `zero-odom` | 里程计归零 | 用新的有效位姿重建局部原点，保留世界位置。暂停时可能要等继续播放才收到新帧 |
| `save` | 保存现场 | 写入本机快照，保持当前运行或暂停状态 |
| `restore` | 恢复现场 | 读取与本次配置匹配的快照，恢复后进入运行状态 |

`status --json` 返回的 `state` 区分运行 `running`、暂停 `paused`、断电 `off` 和处理中 `busy`。以 `actions` 列出的当前可用操作为准。操作超时后先重查状态，避免重复复位。仿真进程结束后需重新运行启动命令。

## 4. 里程计归零与物理复位的区别

六款动态地面模型的 `/{机型}/odom` 和 `odom → base_link` 默认以上电后第一帧有效位姿为参考。局部原点处 XYZ 为零，姿态四元数按 xyzw 为 (0, 0, 0, 1)。后续直接读取 `pose.pose`，无需逐帧累加。机体系速度由 `twist.twist` 提供。模型落地、悬架运动或初始滑移可能让稍后订阅的第一条消息带有小偏移。

以 [spawn.toml](../config/spawn.toml) 中的巡检车为例。车头朝北，启动时在全图 (1500, 18) m。下表按水平无打滑直行计算，两个操作从同一停车位置分别执行。

| 操作 | `/car/map_pose` 平面位置 m | `/car/odom` 平面位置 m |
|---|---|---|
| 上电 | (1500, 18) | (0, 0) |
| 前行 2 m 后停车 | (1500, 20) | (2, 0) |
| 在停车处点“里程计归零” | (1500, 20) | (0, 0) |
| 在停车处点“一键复位” | (1500, 18) | (0, 0) |

全图真值始终保留实际出生位置和朝向。若 SLAM 负责发布 `map → odom`，加 `--no-map-tf`，详见[坐标与 TF](COORDINATES.md)。复位、重建原点或恢复前，应先停止外部控制发布。操作后清空算法中的旧轨迹和同步缓存，等待新位姿与时间戳，再下发新目标。原点改变时仿真时钟可能仍向前走。

飞机使用独立的 PX4 估计。动态仿真提供的 `/quad/sim_local_odom`、`/plane/sim_local_odom` 仅用于对照仿真局部真值，ROS 2 需启用对应的 `--ros` 输出。归零不会重置 PX4 的估计器或修改实机参数。

## 5. 哪些状态可以恢复

| 后端 | 可保存和恢复的入口 | 可恢复内容 |
|---|---|---|
| Harmonic | 单台 `rover`、`car`、`sedan`、`offroad` | 停稳后的车体位姿与局部里程计，恢复时保持静止 |
| Classic | 上述四车及单台 `humanoid`、`quadruped` | 场景位姿、根模型线速度与角速度、关节位置和里程计参考，不恢复关节速度 |
| Isaac Sim | 六款地面模型及动态 `dock` | 刚体根位姿与速度、关节位置与速度、里程计参考 |

- **保存前先停车或稳定姿态。** 快照仅包含表中状态，不恢复求解器历史、全局时钟、控制器积分、传感器缓存、外部算法进程或 PX4 飞行状态。仅需短时间中断时，优先使用暂停和继续。使用控制面板的暂停和继续，避免同时在仿真器窗口切换播放状态。
- **Harmonic 复位和恢复**会重置本次仿真世界与仿真时钟。统一入口以本次启动的 `dock` 为整体操作对象，不单独复位车或飞机。飞行器在未启用 ROS 位姿输出时没有局部里程计可归零。
- **Classic 地面模型**保存时会短暂冻结世界并清空旧控制目标。若要保留最新现场，在关闭 Gazebo 窗口前先用 `save` 或 `off` 并检查保存结果。服务器退出后无法再读取最终姿态。
- **Classic 飞行模式和动态联合场景**使用独立启动流程。断电会结束本次启动的场景，再次上电时重新加载起点。手动模式在上电前可能尚未打开仿真窗口。
- **Isaac 单独启动的四旋翼和固定翼**由 Gazebo 提供飞行位姿。面板控制本机镜像和观测。镜像复位只在下一帧重设局部参考。要回到物理出生点，请操作 Gazebo 会话。
- **仅展示、验码和自检**不创建控制会话。使用 `map`、`fleet`、`dock --start check`、`--gazebo-only` 或 `--drive-test` 时，省略生命周期参数。单独打开 SDF、USD 或已导出的 launch 文件也不会启动这个本地控制面板的服务。

默认会话目录为 `~/.qinglan/lifecycle/<后端>/<机型>`。可在启动器和控制工具两端传入相同的 `--state-dir`，或设置 `QINGLAN_STATE_DIR`。同一目录下，同一后端和机型只允许一个活动会话。分开目录可隔离快照，ROS 时钟、TF 和控制话题仍需独立隔离。

系统用后端、入口、场景、出生位姿和模型配置摘要匹配快照。显式保存、断电或有序退出时成功保存的最新一份会替换相同条件下的旧快照。重置后退出也可能更新这份快照。若需保留多组试验结果，分别指定独立目录。强制结束进程不保证保存成功。优先看保存消息，再核对 `has_snapshot`，避免误用旧记录。

## 6. 如何验收

**检查生成结果。** 在工程根目录离线运行以下命令。检查 `lifecycle.json` 中的启动方式、机型和复原能力，以及 `coordinates.json` 中的初始位姿。导出不会启动仿真、生成活动会话或读取历史快照。

```bash
python3 run.py car --world starter --power manual --generate-only sim-output/lifecycle-check
```

**检查上电。** 动态启动时去掉 `--generate-only` 及目录。确认状态为 `off`，执行 `on` 后确认 `running`、时钟推进和局部里程计从零起算。用 `pause`、`resume` 检查局部参考不会随暂停改变。

**检查原点。** 在空场低速前行后停车。先 `save`，再 `zero-odom`，核对地图位置不变。执行 `reset` 后核对出生点、局部零点和近零速度。再执行 `restore`，确认回到保存位置并恢复保存时的局部读数。

**检查跨次恢复。** 确认静止且快照有效后用 `off` 断电，退出终端 A 的仿真。用同一场景、起点和配置重新启动并加 `--power restore`。若快照不匹配，先核对机型和目录，或改用 `--power auto` 从出生点开始。
