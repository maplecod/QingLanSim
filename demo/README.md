# demo

独立的 ROS 2 工作区。一次启动局部地图节点，并用同一块 RViz2 显示占据栅格以及已配置的相机、激光和毫米波。不启动仿真器。

Gazebo 在另一个终端运行，例如 `python3 run.py rover`。两个终端使用同一个 `ROS_DOMAIN_ID`。

```bash
cd demo
source /opt/ros/$ROS_DISTRO/setup.bash
export ROS_DOMAIN_ID=42
colcon build --packages-select sensor_view local_map planner
source install/setup.bash
ros2 launch local_map demo.launch.py
```

传感器话题在 [src/sensor_view/config/view.yaml](src/sensor_view/config/view.yaml)。留空的接口不会出现。参考坐标系是 `map`，场景留在原地。

局部地图的激光、窗口和膨胀半径在 [src/local_map/config/local_map.yaml](src/local_map/config/local_map.yaml)。默认订阅差速车 `/rover/lidar/top/scan`。

在 RViz2 工具栏选择 **2D Goal Pose**，在 `map` 上点一个位置并拖出朝向。这会向 `/goal_pose` 发布 `geometry_msgs/PoseStamped`：`pose.position` 是目标点，单位米；`pose.orientation` 是目标航向。四元数全零表示只要求到达位置。规划器读 `/local_map` 和 `/rover/map_pose`，把路径发到 `/plan`，把速度发到 `/rover/cmd_vel`。发目标前先退出键盘，避免两个速度源同时发布。取消目标：

```bash
ros2 topic pub --once /goal_pose_cancel std_msgs/msg/Empty {}
```

速度、到达容差和规划方法在 [src/planner/config/planner.yaml](src/planner/config/planner.yaml)。`global_method` 是 `astar` 或 `rrt`，只发布几何路径 `/plan`。`local_method` 是 `pursuit`、`dwa`、`teb`、`hybrid_astar`，只发布局部轨迹 `/local_trajectory` 并发送速度。差速车 `min_radius` 为 0，可以先原地转向。

只看传感器时用 `ros2 launch sensor_view view.launch.py`。只看占据栅格时用 `ros2 launch local_map local_map.launch.py`。
