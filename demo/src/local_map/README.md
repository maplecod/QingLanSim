# local_map

订阅激光 `LaserScan`，在 `map` 平面上维护一块随车滚动的占据栅格，并用 RViz2 显示。射线经过的格子标为空闲，命中末端标为占据，再按配置的半径做水平膨胀。

## 启动

仿真先在另一个终端跑起来，并发布 `/tf`。然后：

```bash
cd demo
source /opt/ros/$ROS_DISTRO/setup.bash
export ROS_DOMAIN_ID=42
colcon build --packages-select sensor_view local_map
source install/setup.bash
ros2 launch local_map demo.launch.py
```

`demo.launch.py` 同时打开局部地图和传感器图层。只看占据栅格时用 `ros2 launch local_map local_map.launch.py`。

参数在 [config/local_map.yaml](config/local_map.yaml)。默认订阅差速车 `/rover/lidar/top/scan`，把结果发到 `/local_map`。巡检车改为 `/car/lidar/front/scan` 和 `/car/lidar/rear/scan`。不要把合并后的 `/car/lidar/top/scan` 填进来，它的空箱不能当成空闲。

RViz2 的固定坐标系是 `map_frame`，地图显示的话题是 `map_topic`。占据是高代价，周围一圈是膨胀，灰色是还没被射线照到的未知区域。
