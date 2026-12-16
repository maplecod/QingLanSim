# 青岚 · 统一地图与场景生成

> [双版本使用手册](ROS_USAGE.html) · [ROS 1 Noetic](ROS1.md) · [ROS 2 Humble / Jazzy](ROS2.md) · [算法接入](ROS_DEVELOPMENT.md)
>
> 本页的 ROS 2 示例适用于 Harmonic 或 Isaac Sim。Classic 请按 ROS 1 手册使用 `--ros1`。

**完整地图从 `worlds/qinglan.sdf` 启动。** 基础区面积为 4.32 km²，东侧越野区与回音峡占地 0.36 km²，两者相连后共约 4.68 km²。工程采用米制 ENU 坐标，建筑、道路和地形按虚构布局建模。单独打开地图只需 Gazebo Harmonic，无需 ROS 2。

[仿真指南](../青岚仿真指南.html) · [全图三维预览](previews/Qinglan_3D.html) · [东区与山洞预览](previews/Terrain_3D.html) · [两轮差速车](ROVER.md) · [四轮车和飞行器](VEHICLES.md) · [Isaac Sim 与 Gazebo](DUAL_SIM.md)

## 1. 生成与打开

首次从源码获取工程，或修改任意地图生成器后，在**仓库根目录**执行全库构建和检查。若已经生成了完整地图，可直接启动。

```bash
python3 workspace.py build
python3 workspace.py check
```

在配置好 Gazebo Harmonic 的终端中（Ubuntu 22.04 或 24.04），进入仓库根目录后选择一条启动命令。脚本从统一的 `worlds/` 读取场景，并为当前进程设置 `GZ_SIM_RESOURCE_PATH`。

```bash
bash scripts/run.sh                    # 完整地图，包含东侧扩建区
bash scripts/run.sh bench              # 传感器标定场
bash scripts/run.sh starter            # 120 × 90 m 轻量标定场
bash scripts/run.sh lab                # 小车试验场
bash scripts/run.sh aerial             # 飞行试验场
bash scripts/run.sh highlands          # 越野区与回音峡
bash scripts/run.sh course             # 台阶、碎石、坡道与双桥
bash scripts/run.sh cave               # 回音峡山洞
bash scripts/run.sh list               # 列出全部地图
```

也可在仓库根目录执行 `gz sim -r worlds/qinglan.sdf`。保留 `worlds/meshes` 与 SDF 的相对位置。完整地图含 1,014,614 个 DAE 可视三角形与 8,632 个碰撞元素。首次测试建议先选 `starter`，再打开单个分区。

验证长距离加减速时，使用单独的 [Harmonic 运动试验场](../config/motion_test.sdf)。它采用独立局部原点，放在 `config/` 中，不计入 `worlds/` 的 17 个共享静态入口。用 `--world config/motion_test.sdf` 指定文件，启动示例和各车型制动距离见[运动约束说明](MOTION.md)。

- Windows 已配置 `gz` 时，双击 `scripts/Start_Gazebo.cmd` 可打开完整地图。缺少 `gz` 或地图时，脚本会提示原因，并尝试打开已有的离线预览。仅在 WSL 中安装了 Gazebo 时，请在 Linux 终端中运行上面的 Bash 脚本。
- Linux 终端找不到 `gz` 时，脚本会提示可用的离线页面。若通过 ROS 提供 Gazebo 环境，根据发行版加载 `source /opt/ros/humble/setup.bash` 或 `source /opt/ros/jazzy/setup.bash`。
- 双击 [Qinglan_3D.html](previews/Qinglan_3D.html) 可在同一张图中浏览基础区和东区，查看 15 条城市与飞行路线和 20 条越野与山洞参考线。选择右下小地图的 **12** 可定位东区。需要观察山洞内部结构时，使用 [Terrain_3D.html](previews/Terrain_3D.html) 的水平剖面。两个页面均可在支持 WebGL 2 和 gzip 解压的现代浏览器中离线打开。全图可左键旋转、右键平移、滚轮缩放、双击地面定位。选择路线后用滑块查看沿程坐标，黄线会叠加在遮挡物上方。预览未运行物理引擎。

## 2. 坐标与分区

X 向东，Y 向北，Z 向上，单位为米。全图边界呈非矩形。

| 范围 | 世界 X | 世界 Y | 内容 |
|---|---|---|---|
| 基础区 | −1,200 至 1,200 | −900 至 900 | 11 个分区与跨区道路 |
| 东区 | 1,200 至 1,800 | −300 至 300 | 越野试验段、中央公路与回音峡 |

分区边沿没有隐形护墙，驶出建模范围会失去地面支撑。大部分平地的接触面为 Z = 0。经纬高参考点为 47.397742°、8.545594°、488 m，用于 GNSS 仿真，周边场景与真实地形没有对应关系。

![全图的 12 个区域与跨区道路](images/Map_All.jpg)

### 2.1 各区域左下角和右上角

下表按 [全图三维预览](previews/Qinglan_3D.html) 的编号排列。俯视时上北、右东，坐标均为全图 `map` 系的 **(X, Y)**，单位 m。左下角是西南边界 `(Xmin, Ymin)`，右上角是东北边界 `(Xmax, Ymax)`。边界用于定位区域，放车或飞机时还要向内留出机体尺寸和运动空间，并检查地形与障碍物。

| 编号 | 区域 | 场景名 | 左下角 (m) | 中心 / 分区原点 (m) | 右上角 (m) | 东西 × 南北 (m) |
|---|---|---|---|---|---|---|
| 01 | 青岚山口 | `alpine` | (-1200, 300) | (-900, 600) | (-600, 900) | 600 × 600 |
| 02 | 林道营地 | `woodland` | (-600, 300) | (-300, 600) | (0, 900) | 600 × 600 |
| 03 | 风电农场 | `fields` | (0, 300) | (300, 600) | (600, 900) | 600 × 600 |
| 04 | 运河双桥 | `canal` | (600, 300) | (900, 600) | (1200, 900) | 600 × 600 |
| 05 | 立体穿越场 | `aerial` | (-1200, -300) | (-900, 0) | (-600, 300) | 600 × 600 |
| 06 | 地面试验场 | `lab` | (-600, -300) | (-300, 0) | (0, 300) | 600 × 600 |
| 07 | 花园街区 | `town` | (0, -300) | (300, 0) | (600, 300) | 600 × 600 |
| 08 | 滨河新城 | `skyline` | (600, -300) | (900, 0) | (1200, 300) | 600 × 600 |
| 09 | 青岚通用机场 | `airport` | (-1200, -900) | (-600, -600) | (0, -300) | 1200 × 600 |
| 10 | 工业与仓储 | `plant` | (0, -900) | (300, -600) | (600, -300) | 600 × 600 |
| 11 | 多式联运站 | `freight` | (600, -900) | (900, -600) | (1200, -300) | 600 × 600 |
| 12 | 越野区与回音峡 | `highlands` | (1200, -300) | (1500, 0) | (1800, 300) | 600 × 600 |

- 全图 `qinglan` 的世界原点为 (0, 0)。整体包围框从 (-1200, -900) 到 (1800, 900)，东侧仅在 Y 从 -300 到 300 的范围内有地面。`network` 为覆盖基础区的路网图层，范围从 (-1200, -900) 到 (1200, 900)，面积不重复计入。
- `highlands` 同时包含越野场和山洞。`course` 和 `cave` 分别加载其中一部分，仍使用第 12 区的整块地面与原点。三者的全图左下角均为 (1200, -300)。
- 独立分区的局部原点位于表中中心。机场局部左下和右上分别为 (-600, -300)、(600, 300)，其余分区分别为 (-300, -300)、(300, 300)。独立标定场另有自己的坐标系，`starter` 从 (-60, -45) 到 (60, 45)，`bench` 从 (-12, -9) 到 (12, 9)。这两个场景在青岚全图中没有对应位置。
- `starter` 和 `bench` 发布的 `map_pose.header.frame_id` 也为 `map`，此时原点就是当前标定场中心。标定场和自定义地图请用 `--spawn`，不支持 `--spawn-map`。

### 2.2 同一位置的两种输入

**全图坐标 = 分区中心 + 场景局部坐标**。若测量的是距左下角向东、向北的距离，则用 **全图坐标 = 左下角 + 东北向距离**。两种换算均保持 Z 和朝向不变。例如 `lab` 内的窄门入口位于局部 (20, 78)，相对左下角向东 320 m、向北 378 m，两种算法都得到全图 (-280, 78)。

`--spawn` 接收当前场景坐标，`--spawn-map` 接收全图坐标。四个参数依次为 X、Y、Z、偏航角，前三项用米，偏航用度，0° 朝东，90° 朝北。以下命令任选一条，在山洞南口同一点放置四轮车。独立分区只载入相应区域的模型。

```bash
python3 run.py car --world cave --spawn 0 18 0.015 90
python3 run.py car --world cave --spawn-map 1500 18 0.015 90
python3 run.py car --world qinglan --spawn-map 1500 18 0.015 90
"$ISAAC/python.sh" run_isaac.py car --world cave --spawn-map 1500 18 0.015 90 --ros
```

启用 ROS 2 后，八款模型统一通过 `/{机型}/map_pose` 提供 `geometry_msgs/msg/PoseStamped`。上例可用 `ros2 topic echo /car/map_pose --once --qos-reliability best_effort` 核对位置。分区已换算至全图的位姿可直接与全图航点比较，避免重复叠加中心坐标。六款地面模型的 `odom` 默认以上电首帧为零点，使用局部位姿时要与地图坐标区分。独立世界会从局部原点重新计算地理参考，跨图迁移经纬度任务时需核对地理基准。

### 2.3 场景与局部示例

下表列出的 16 个独立场景和全图均位于 `worlds/`。对应的 USD 入口位于 `isaac/stages/`。

| 独立场景 | 全图中心 X, Y | 主要内容 | 局部坐标示例 |
|---|---:|---|---|
| bench.sdf | 独立标定 | 差速车传感器标靶与障碍物 | 车辆从原点沿 +X 起步 |
| starter.sdf | 单独标定 | 空场、桩桶、箱列和门架 | 起点 (0,0)，H 点 (−35,24) |
| lab.sdf | −300, 0 | 0.70 至 2.40 m 六档窄门、双通道、S 弯、迷宫、停车场、台阶与坡桥 | 沿 (20,78) 到 (103,78) 穿 1.20 m 门 |
| aerial.sdf | −900, 0 | 四个环、五道矩形门、窗墙、立柱和悬梁 | 首个地面 H 点 (24,72)，门线首点 (24,72,10) |
| airport.sdf | −600, −600 | 1,100 × 42 m 跑道、两条滑行道、塔台、机库、航站楼和地勤 | 跑道沿 X 轴，两端 ±550，H 点 (−445,−158) |
| town.sdf | 300, 0 | 花园、住宅、学校、跑道、商场、钟楼 | (−202,188) 为校内开阔处 |
| skyline.sdf | 900, 0 | 最高 220 m，连廊、会展架空层、屋顶平台 | 屋顶 H 点 (−51,−137,62)，连廊底面高约 52 m |
| freight.sdf | 900, −600 | 箱阵、龙门吊、装卸库与铁路场 | 1.20 m 通道沿 y=−163，x 从 40 至 247 |
| plant.sdf | 300, −600 | 储罐、管廊、仓库货架、烟囱 | 货架通道 x=−121，y 从 88 至 242 |
| woodland.sdf | −300, 600 | 曲折林道、原木营地、木屋和瞭望塔 | H 点 (−145,137)、(185,158) |
| fields.sdf | 300, 600 | 风机、粮仓、田块、温室与果园 | H 点 (−72,−64) |
| alpine.sdf | −900, 600 | 山口、弯道与针叶林，封闭三角网格起伏地面 | 西入口 (−278,0)，山口中心地面约 17 m |
| canal.sdf | 900, 600 | 高位斜拉桥、低桥、河槽、码头和灯塔 | 主桥中心路面高 9 m，H 点 (−123,−93) |
| highlands.sdf | 1500, 0 | 越野区、回音峡和中央公路 | 原点 (0,0) 位于公路 |
| course.sdf | 1500, 0 | 四档台阶、碎石路、纵坡、钢拱桥和木栈桥 | 钢拱桥参考线起点 (−205,−188) |
| cave.sdf | 1500, 0 | 洞厅、环路、岔道、天井和水池 | 南口参考线起点 (0,18)，朝北 |

车辆出生高度需要结合地表高度和轮胎最低点相对模型原点的偏置，并保留少量初始间隙。全图原点位于道路上，附近 (−16,35) 设有起降标志。H 标志仅用于视觉识别。

地图 SDF 只包含静态环境。风机、停放车辆、飞机与船只保持静止，部分装饰只有视觉几何。河床参与碰撞，水面没有浮力或流体仿真。需要雷达、相机或其他传感器数据时，请从统一启动器选择载具，例如执行 `python3 run.py rover --world cave` 或 `python3 run.py car --world cave`。

## 3. 推荐试验

1. **基础建图**。在 starter 直路与桩桶区测试里程计、里程计坐标系和雷达扫描。再切到 lab，用分区局部坐标完成一轮门宽测试。
2. **窄通道和替代路径**。六条标准门中线的局部 Y 分别为 45、56、67、78、89、100 m，中心 X=60 m，净宽依次为 0.70、0.80、0.90、1.20、1.60、2.40 m。在相同起终点的北、南通道间测试重规划。门净宽按物理盒内侧计算，装饰涂层与传感器可见面可能有毫米级偏差。
3. **地形跟踪**。lab 西南侧三段坡桥的纵坡分别为 6%、12%、20%。沿局部 +X 方向，从 X=−234 行驶至 −94，对应 Y=−58、−108、−158。山口道路的世界坐标高程见 `maps/routes/mountain_profile.csv`，Z 列表示路面。
4. **跨区巡航**。在主图选择 main_loop，沿 4.2 km 的闭环测试大范围定位和地图切换。折线的直角节点需交由车辆规划器处理。
5. **飞行试验**。可从直线穿门转到变高度穿环、桥下、连廊和街谷。参考航点均为世界 ENU 坐标，未做 PX4 NED 转换。使用本地 NED 时要先核对本地零点，再按坐标约定换轴与翻转高度。参考线不会自动下发飞行指令。
6. **东区越野与山洞**。先比较台阶高度、碎石和纵坡，再测试双桥上行、桥下通行和山洞岔路。详见[东区 20 条参考线及试验参数](DUAL_SIM.md)。

## 4. 数据接口

- `maps/routes/waypoints.csv` 提供基础区 12 条小车路线和 3 条飞行路线。按 `route_id` 分组、`index` 升序取点。采用世界坐标，Z 表示检测球心高度。飞行路线仅含空中段。
- `maps/routes/verification.md` 记录基础区逐条净距及采样点数。小车和飞行器的检测球半径分别为 0.30 m、0.50 m，采样间距不超过 0.05 m，报告对相邻采样点之间的净距做了保守扣减。这 15 条路线避开山体网格，未核验轮胎接触、真实外形、速度和控制跟踪。东区的参考线与起点单独保存在 `terrain/sites.json`。
- `maps/grids/` 提供 gates、detour、maze 三幅局部无膨胀栅格，按 Z = 0.35 m 切取碰撞体，每像素 0.05 m。按规划器采用的坐标选原点。使用 `lab` 局部坐标时选 `*_lab.yaml`，使用统一全图 `map_pose` 时选 `*_full.yaml`，包括单独运行 `lab` 但按全图坐标规划的情况。两组配置覆盖同一小块区域。例如 gates 栅格的全图左下角为 (-290, 30)，该坐标只表示栅格切片的起点。切片未经过 SLAM 或 Nav2 实跑验证。
- [zones.json](../maps/zones.json) 为每项提供全图中心 `x, y`、东西宽度 `w`、南北高度 `h`、左下角 `lower_left` 和右上角 `upper_right`。角点格式为 `[X, Y]`，由生成器按中心加减半宽与半高计算。`network` 代表跨区道路，统计 12 个区域时需排除此项。`highlands` 汇总东区的 `ridge_road`、`course` 和 `cave`，三个地基与接缝另计。

## 5. 生成与检查全图

基础区由 `terrain/base/layout.py` 组织，东区由 `terrain/create.py`、`terrain/course.py` 和 `terrain/cave.py` 生成。两部分共用 `terrain/geometry.py` 和 `terrain/export.py`。构建器先在内存中拼接两区，再写入完整的 `worlds/qinglan.sdf`。标定场 `worlds/bench.sdf` 保留为独立输入。修改后从根目录执行 `python3 workspace.py build` 和 `python3 workspace.py check`，SDF、USD 和全图预览由统一流程刷新。

以下命令可针对当前地图分别运行。几何检查跳过已装配载具的 `demo_*` 场景，检查 17 张静态地图、63 个可视网格、山体与洞穴的两个闭合碰撞网格，以及分区与全图中的坐标、几何一致性。路线与栅格命令会更新对应文件。

```bash
python3 tools/check.py                 # 离线检查全图与独立入口
python3 tools/routes.py                # 计算基础区航点与净距报告
python3 tools/maps.py                  # 生成局部栅格和坐标配置
python3 tools/check.py --native        # 使用 Gazebo 检查代表性场景，各运行 50 步
python3 tools/check.py --native --all  # 使用 Gazebo 检查全部静态入口
```

若只调试地图生成，可执行 `python3 terrain/base/build.py --output output/map-test`，把连通全图、独立场景、参考路线、栅格和全域预览写入新目录。为避免误覆盖，目标中已有 `worlds/qinglan.sdf` 时会停止。调试输出不含双平台载具和 USD 场景，完整工程中可从[总指南](../青岚仿真指南.html)打开[东区剖面](previews/Terrain_3D.html)。

若出现灰屏，先通过 `bash scripts/run.sh starter` 检查 OGRE2 与图形驱动。仅启动服务器可用 `bash scripts/run.sh lab -s`。无显示器且需要渲染类传感器时，可在支持 EGL 的系统上加 `--headless-rendering`。服务端短测不覆盖 GUI 材质、传感器画面与实时率。

## 6. 官方文档

[Harmonic 世界配置](https://gazebosim.org/docs/harmonic/sdf_worlds/) · [模型资源相对路径](https://gazebosim.org/api/sim/8/migrationsdf.html) · [网格导出](https://gazebosim.org/api/sim/8/model_and_optimize_meshes.html) · [传感器系统](https://gazebosim.org/docs/harmonic/sensors/) · [地理基准](https://gazebosim.org/api/sim/8/spherical_coordinates.html) · [服务端限步运行](https://gazebosim.org/api/sim/8/model_photo_shoot.html) · [离屏渲染](https://gazebosim.org/api/sim/8/headless_rendering.html)
