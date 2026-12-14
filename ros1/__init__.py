"""ROS Noetic 与 Gazebo Classic 11 原生后端。仅在启动节点时导入 rospy。"""
from fleet.profiles import LEGS, NEW, ROAD

WHEELED = ("rover", "car", *ROAD)
GROUND = (*WHEELED, *LEGS)
