#!/usr/bin/env python3
"""最小 ROS 2 订阅例子，默认取前向雷达与前相机、车顶激光。"""
import math
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Image, PointCloud2
from qinglan_rover.monitor import center_depth
from qinglan_rover.radar import FIELDS,RECORD

def scan(msg):
    good=(v for v in msg.ranges if math.isfinite(v) and msg.range_min<=v<=msg.range_max)
    print(f'激光扫描 {msg.header.frame_id}  有效最近距离 {min(good,default=math.nan):.3f} m')

def radar(msg):
    # 本工程输出的检测点为单行、8 个小端 float32。不能直接用本布局读取厂商雷达。
    if msg.point_step!=RECORD.size or tuple(f.name for f in msg.fields)!=FIELDS:return
    pts=RECORD.iter_unpack(msg.data)
    nearest=min(pts,key=lambda v:v[3],default=None)
    if nearest:
        x,y,z,r,az,el,v,snr=nearest
        print(f'雷达 {msg.header.frame_id}  共 {msg.width} 点，最近点 {r:.2f} m，径向速度 {v:.2f} m/s，模拟 SNR {snr:.1f} dB')
    else:print('雷达本帧无检测点')

def depth(msg):
    print(f'深度 {msg.header.frame_id}  {msg.width}×{msg.height} 中心 {center_depth(msg):.3f} m')

def main():
    rclpy.init();n=rclpy.create_node('rover_data_example')
    n.create_subscription(LaserScan,'/rover/lidar/top/scan',scan,qos_profile_sensor_data)
    n.create_subscription(PointCloud2,'/rover/radar/front/detections',radar,qos_profile_sensor_data)
    n.create_subscription(Image,'/rover/camera/front/depth_image',depth,qos_profile_sensor_data)
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:
        n.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
