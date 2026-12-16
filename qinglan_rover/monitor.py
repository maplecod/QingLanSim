"""以订阅者身份检查每个设备的消息、帧号、时戳和标定场特征距离。"""
from __future__ import annotations
from collections import defaultdict
import argparse
import math
import struct
import time
from pathlib import Path
from .build import package_root, interfaces
from .configure import load_config
from .radar import FIELDS

def center_depth(msg):
    if msg.encoding not in ('32FC1','16UC1','mono16'):raise ValueError('深度编码错误')
    big='>' if msg.is_bigendian else '<'
    code='f' if msg.encoding=='32FC1' else 'H'
    offset=(msg.height//2)*msg.step+(msg.width//2)*struct.calcsize(code)
    val=struct.unpack_from(big+code,msg.data,offset)[0]
    return val if code=='f' else .001*val

def on_axis(msg):
    fields={f.name:f for f in msg.fields}
    if not set(FIELDS)<=fields.keys():raise ValueError('缺少毫米波点字段')
    end='>' if msg.is_bigendian else '<'
    def get(key,i):
        return struct.unpack_from(end+'f',msg.data,i*msg.point_step+fields[key].offset)[0]
    values=[get('range',i) for i in range(msg.width)
            if abs(get('azimuth',i))<.01 and abs(get('elevation',i))<.01]
    return min(values,default=float('nan'))

def inspect_message(label,msg):
    name=label['topic']
    if label['frame'] and msg.header.frame_id!=label['frame']:
        raise ValueError('帧名 '+msg.header.frame_id+'，预期 '+label['frame'])
    typ=label['msg'].split('/')[-1];measurement=None
    stamp=msg.clock if typ=='Clock' else msg.header.stamp
    if typ=='LaserScan':
        if not msg.ranges or msg.angle_increment<=0:raise ValueError('扫描参数异常')
        idx=round(-msg.angle_min/msg.angle_increment)
        if 0<=idx<len(msg.ranges): measurement=msg.ranges[idx]
        desc=f'{len(msg.ranges)} beams'
    elif typ=='Image':
        if min(msg.width,msg.height,msg.step)<1 or len(msg.data)<msg.step*msg.height:
            raise ValueError('图像为空或数据不足')
        if name.endswith('/depth_image'): measurement=center_depth(msg)
        desc=f'{msg.width}×{msg.height} {msg.encoding}'
    elif typ=='PointCloud2':
        fields={f.name for f in msg.fields}
        if not {'x','y','z'}<=fields or msg.point_step<12 or msg.row_step<msg.width*msg.point_step or len(msg.data)<msg.row_step*msg.height:
            raise ValueError('点云布局异常')
        if name.endswith('/detections'): measurement=on_axis(msg)
        elif msg.width*msg.height==0:raise ValueError('原始点云为空')
        desc=f'{msg.width*msg.height} points'
    elif typ=='CameraInfo':
        if not (msg.k[0]>0 and msg.k[4]>0):raise ValueError('焦距无效')
        desc=f'fx={msg.k[0]:.1f} fy={msg.k[4]:.1f}'
    elif typ=='Odometry':
        if msg.child_frame_id!='base_link':raise ValueError('里程计子帧无效')
        desc=f'x={msg.pose.pose.position.x:.3f} y={msg.pose.pose.position.y:.3f}'
    elif typ=='Imu':
        values=(msg.orientation.x,msg.orientation.y,msg.orientation.z,msg.orientation.w,
                msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z,
                msg.linear_acceleration.x,msg.linear_acceleration.y,msg.linear_acceleration.z)
        if not all(map(math.isfinite,values)):raise ValueError('惯性测量无效')
        desc=f'az={msg.linear_acceleration.z:.3f}'
    else:desc='simulation time'
    if measurement is not None and math.isfinite(measurement):desc+=f'  中轴 {measurement:.3f} m'
    return stamp.sec*1_000_000_000+stamp.nanosec,desc,measurement

# 校准只用于默认车辆、默认出生点且未行驶的 bench 场景。
TARGETS={'/rover/lidar/top/scan':(4.,.08),'/rover/radar/front/detections':(3.648,.22),
         '/rover/radar/rear/detections':(2.648,.22),'/rover/camera/front/depth_image':(3.695,.11)}

def main():
    p=argparse.ArgumentParser(description='检查传感器话题。无需发布行驶指令。')
    p.add_argument('--config',type=Path,default=package_root()/'config/rover.toml')
    p.add_argument('--timeout',type=float,default=40.0)
    p.add_argument('--frames',type=int,default=3)
    p.add_argument('--bench',action='store_true',help='额外验收静止标定场的已知距离，仅用于默认配置')
    p.add_argument('--watch',action='store_true',help='持续输出各话题最新数值，Ctrl+C 停止')
    a=p.parse_args()
    if a.frames<1 or not a.timeout>0:p.error('帧数和等待时间需为正数')
    cfg=load_config(a.config)
    if a.bench and cfg!=load_config(package_root()/'config/rover.toml'):
        p.error('--bench 仅适用于默认车辆')
    _,labels=interfaces(cfg)
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_message
    rclpy.init(args=[])
    node=rclpy.create_node('qinglan_watch')
    count=defaultdict(int);last={};latest={};error={}
    def attach(row):
        name=row['topic']
        def receive(msg):
            try:
                stamp,desc,value=inspect_message(row,msg)
                if a.bench and name in TARGETS:
                    expected,tol=TARGETS[name]
                    if value is None or not math.isfinite(value) or abs(value-expected)>tol:
                        raise ValueError('标定距离不符 '+str(value))
                if stamp<last.get(name,0):count[name]=0
                if stamp>last.get(name,-1):count[name]+=1
                last[name]=stamp;latest[name]=desc;error.pop(name,None)
            except (ValueError,IndexError,struct.error,TypeError) as e:
                error[name]=str(e);count[name]=0
        return node.create_subscription(get_message(row['msg']),name,receive,qos_profile_sensor_data)
    refs=[attach(label) for label in labels]
    begin=printed=time.monotonic()
    def report():
        for row in labels:
            key=row['topic']
            print(f"{key:<40}  {count[key]:5d}  {error.get(key,latest.get(key,'等待数据'))}",flush=True)
    try:
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.1)
            now=time.monotonic()
            if a.watch:
                if now-printed>=1.0:report();printed=now
                continue
            if all(count[r['topic']]>=a.frames for r in labels):
                report();print('验收通过，所有数据话题均已收到递增时间戳。');return 0
            if now-begin>a.timeout:
                report();print('验收未通过，请核对运行配置、Gazebo 渲染和话题桥。');return 1
    except KeyboardInterrupt:return 0 if a.watch else 130
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    return 1
if __name__=='__main__':raise SystemExit(main())
