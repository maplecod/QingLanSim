# sensor_view

读取标准 ROS 2 传感器话题，并用 RViz2 显示。话题和参考坐标系写在配置文件里，不写死在布局文件中。

## 依赖

ROS 2（Humble 或 Jazzy）、`rclpy`、`sensor_msgs`、NumPy、OpenCV。需要图形界面。

## 安装

功能包在 `demo/src/sensor_view`。在 `demo` 目录编译后直接启动，不必再在命令行列举话题：

```bash
cd demo
source /opt/ros/$ROS_DISTRO/setup.bash
export ROS_DOMAIN_ID=42
colcon build --packages-select sensor_view
source install/setup.bash
ros2 launch sensor_view view.launch.py
```

话题写在 [config/view.yaml](config/view.yaml)。当前差速车已有的前视相机、顶置激光和前后毫米波已经填好。每一路传感器占一行，引号留空表示这路先不订阅；补上话题后重新启动节点即可。彩色图和深度图按行号成对。

## 参数

| 参数 | 默认 | 含义 |
|---|---|---|
| `image_topics` | 前视彩色，后视留空 | 按顺序排列的彩色 `Image`。空字符串不订阅 |
| `depth_topics` | 前视深度，后视留空 | 与 `image_topics` 逐行对应。`32FC1` 为米，`16UC1` 与 `mono16` 为毫米 |
| `scan_topics` | 顶置单线激光，第二路留空 | `LaserScan` |
| `cloud_topics` | 激光点云、相机点云、前后毫米波检测和原始点，末行留空 | `PointCloud2` |
| `reliability` | `best_effort` | 与驱动不一致时改为 `reliable` |
| `stale_sec` | `1.0` | 超过该墙钟时间没有新消息就标 `STALE` |
| `bev_range_m` | `30` | 俯视图半幅对应的米数 |
| `max_points` | `8000` | 每个点云最多绘制的点数 |
| `depth_scale` | `0` | `0` 按上面的编码换算；正数则把原始值乘这个系数得到米 |
| `depth_clip_m` | `10` | 深度伪彩的上限 |

点云有 `x`、`y` 时直接使用，单位米。没有这两项时，用 `range`（米）和 `azimuth`（弧度）：`x = range cos azimuth`，`y = range sin azimuth`。若同时有 `radial_velocity`、`velocity`、`snr`、`intensity`、`reflectivity` 或 `range`，按这个顺序取第一个给点着色。

参考坐标系由 `fixed_frame` 决定，默认 `map`，画面不跟着车体锁死。后视相机把 `image_topics` 和 `depth_topics` 的第二行改成实际话题。仿真时钟由 `use_sim_time` 控制。

厂商自定义雷达消息和 `tf` 都不在这个程序里。驱动需要先发布上述标准消息。随车占据栅格由同目录的 `local_map` 发布。
