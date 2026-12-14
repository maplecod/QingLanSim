# 车顶精准降落 · 双尺度标记和相对位姿

> [双版本使用手册](ROS_USAGE.html) · [ROS 1 Noetic](ROS1.md) · [ROS 2 Humble / Jazzy](ROS2.md) · [算法接入](ROS_DEVELOPMENT.md)

[工程首页](../README.md) · [规划器接入](PLANNING.md) · [整板俯视](previews/Fleet_3D.html#pad) · [放大内码](previews/Fleet_3D.html#pad-inner) · [基准 PNG](images/QL-PAD-01.png)

四轮车的车顶平台采用 **同心双尺度 ArUco**。下视相机远处看大码，接近平台后可用中心小码继续估计同一目标。识别节点输出观测，不进行自动解锁、下降、着陆或 PX4 模式切换。

![模型中的降落板，箭头指向车头](images/Pad_Render.png)

## 1. 板面几何

| 项目 | 设置 |
|---|---|
| 起降平台 | 800 × 800 mm，厚 28 mm，保持单一光滑接触面 |
| 板中心 | 四轮车 `base_link` 下 (0.360, 0, 0.800) m，X 向前、Y 向左、Z 向上 |
| 字典 | OpenCV `DICT_6X6_50`，单格黑边，读码方向与车头一致 |
| [外码](previews/Fleet_3D.html#pad-outer) | ID 31，黑边外沿之间 560 mm，单元 70 mm |
| [内码](previews/Fleet_3D.html#pad-inner) | ID 0，黑边外沿之间 64 mm，单元 8 mm |
| 图案 | 外码中央四个白格围出 140 mm 方形，小码完全位于其中，四侧各留 38 mm 白色间隙 |
| 相机 | 下视 960 × 720，20 Hz，水平视场 88°，光心位于四旋翼机体系 (0, 0, −0.148) m |

[板面源码](../fleet/pad.py) 同时生成 SDF 几何和 700 × 700 mm 白底基准图。USD 按同一份载具定义导出。标记仅参与成像，平台高度、碰撞、质量、重心和两侧激光雷达的安装位保持不变。原来的 `QL-PAD-01` 只作为平台名称。用 ArUco 识别，普通 QR 扫码器无法读取。

## 2. 先离线验码

在工程根目录使用带 NumPy 和 `cv2.aruco` 的 Python。Ubuntu ROS 2 系统终端可先检查模块，缺少时用相应系统软件包安装。Isaac Sim 的 Python 与系统 ROS 2 Python 分开使用。

```bash
python3 -c "import cv2,numpy;print(cv2.__version__,hasattr(cv2,'aruco'))"
# 需要时安装系统依赖，再复查上行输出为 True
sudo apt install python3-opencv python3-numpy
python3 tools/read_pad.py --image docs/images/Pad_Render.png
python3 tools/check_pad.py
```

第一张图是从三维模型正交渲染得到的，预期 `visible=true`、`ids=[0,31]`、`marker_id=31`。正交预览没有真实透视内参，默认 `pose=null`。只有使用已知水平视场、方形像素、主点居中且无畸变的透视图像时，才可传 `--hfov-deg 88` 估算位姿。在线识别使用实际 CameraInfo。

## 3. 固定车机，验证识别

先用 1.0 m 验证外码，再退出仿真并把 `--pad-distance` 改为 0.2 m 验证小码。参数表示**下视光心到板面的垂直距离**，范围 0.1～15 m 仅用于摆放模型。两端在此模式均固定车和飞机，不需要启动 PX4。两个后端任选一个。

### Gazebo Harmonic

```bash
source /opt/ros/jazzy/setup.bash
python3 run.py dock --start check --pad-distance 1.0 --pad-reader
```

`--pad-reader` 自动启动桥接和识别，兼容旧参数 `--qr`。若要独立调试识别器，可把它换为 `--ros` 再另开一个 ROS 2 终端执行 `python3 tools/read_pad.py`。

### Isaac Sim 5.1

在未加载系统 ROS 2 的终端启动仿真，按安装位置设置 `ISAAC`。

```bash
export ISAAC="$HOME/isaacsim"
"$ISAAC/python.sh" run_isaac.py dock --start check --pad-distance 1.0 --ros
```

另开系统 ROS 2 终端，使用相同的 `ROS_DOMAIN_ID`。

```bash
source /opt/ros/jazzy/setup.bash
python3 tools/read_pad.py
```

### 读取结果

在新的 ROS 2 终端中执行以下检查。先确认图像与 CameraInfo 都在发布，静态正对时位姿位置应接近 (0, 0, 设置距离) m。

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic list -t | grep /quad/landing
ros2 topic echo /quad/landing/marker_id --once
ros2 topic echo /quad/landing/pose_valid --once
ros2 topic echo /quad/landing/pose --once
python3 tools/verify_native.py --payload check
```

## 4. 规划接口

以下名称统一加前缀 `/quad/landing/`。识别器用 Sensor Data QoS 接收图像和内参，单工作线程解码。忙时跳帧，避免堆积历史图像。

| 话题后缀 | 类型 | 含义 |
|---|---|---|
| `image` | sensor_msgs/Image | 输入下视图像 |
| `camera_info` | sensor_msgs/CameraInfo | 输入相机内参和畸变参数 |
| `visible` | std_msgs/Bool | 有完整、有效的目标标记 |
| `marker_id` | std_msgs/Int32 | 31 为大码，**0 为有效小码**，−1 为无目标 |
| `qr` | std_msgs/String | 兼容原接口，目标可见时为 QL-PAD-01，否则为空 |
| `corners` | geometry_msgs/PolygonStamped | 所选标记的四个像素角点，从码面标准左上角顺时针排列 |
| `center_px` | geometry_msgs/PointStamped | 两条对角线的图像交点，单位像素，z 为 0 |
| `pose` | geometry_msgs/PoseStamped | 板中心在下视相机光学系中的位置和板坐标轴姿态，单位 m，四元数 xyzw |
| `pose_valid` | std_msgs/Bool | 有匹配内参且位姿解算通过检查 |

两个码都可见时检查同心程度和尺寸比，优先完整且边长像素更多的标记。外码出画时允许单独使用中心小码。完整边长不足 20 像素、边界过近、重复 ID 或矛盾的码对会被过滤。姿态解算使用对应码的实际边长与 `solvePnP`，要求目标在镜头前、正面可见、角点重投影均方根误差不超过 2 像素。平面标记的单帧姿态可能有歧义，尤其在视角接近正对、目标像素较少时。

位姿坐标系以消息头为准，期望 `quad_landing_optical`，X 向图像右侧、Y 向下、Z 沿镜头前方。板坐标轴为车头、车左、车上。若相机保持默认固定安装，相机中位置 `(x, y, z)` 转到四旋翼机体 FLU 为 `(−y, −x, −z − 0.148)`。求世界系位置还需要图像时刻的飞机位姿。机体倾斜时光轴方向距离不等于垂直高度。

**失效处理**　可见不代表位姿有效。缺标定或位姿失败时不会发布伪造的零位姿。未检出或默认超过 0.5 秒没有新帧时清空状态及角点，停止发布位姿和像素中心。消费端还应核对 `pose.header.stamp` 的仿真时间和本机接收超时，避免复用旧测量。若两码交替时位姿不连续，应先核对识别边长、相机内参和图像延迟。

## 5. 验证范围

本次使用 OpenCV 4.5.3 验证字典与模型，并检查 9 个尺寸的 WebGL 板面图、18 个距离和 5 个平面内转角的 90 组正视投影、5 个带偏心及倾角的投影，以及空白图和其他 ID。正视合成测试中，90 组均解出位姿，最大相对位置误差为 3.10%。上述结果只针对给定输入，不能推断实际识别距离或着陆成功率。运动模糊、遮挡、飞行姿态、双平台原生渲染与 ROS 2 延迟需要分别实测。

[OpenCV ArUco 检测与姿态估计](https://docs.opencv.org/4.x/d5/dae/tutorial_aruco_detection.html) · [识别源码](../tools/read_pad.py) · [复现实验](../tools/check_pad.py)
