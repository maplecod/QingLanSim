"""ROS 2 端。按同一清单发布静态 TF、近似雷达检测和光学坐标点云。"""
from __future__ import annotations
from array import array
import json
from math import sin,cos,pi,isfinite
from pathlib import Path
import sys
import time
from . import radar
from .controller import RoverController
from qinglan_io.channels import velocity

def quat(r,p,y):
    a,b,c,d,e,f=cos(r/2),sin(r/2),cos(p/2),sin(p/2),cos(y/2),sin(y/2)
    return b*c*e-a*d*f, a*d*e+b*c*f, a*c*f-b*d*e, a*c*e+b*d*f

def static_transforms(sensors):
    for s in sensors:
        yield 'base_link',s['frame'],tuple(float(v) for v in s['xyz']),quat(*s['rpy'])
        if s['kind']=='depth':
            yield s['frame'],s['optical'],(0.,0.,0.),quat(-pi/2,0.,-pi/2)

def transforms(node,sensors):
    from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
    from geometry_msgs.msg import TransformStamped
    tf=StaticTransformBroadcaster(node)
    msgs=[]
    for parent,name,xyz,q in static_transforms(sensors):
        msg=TransformStamped()
        msg.header.stamp=node.get_clock().now().to_msg()
        msg.header.frame_id=parent;msg.child_frame_id=name
        t,r=msg.transform.translation,msg.transform.rotation
        t.x,t.y,t.z=xyz;r.x,r.y,r.z,r.w=q
        msgs.append(msg)
    if msgs:tf.sendTransform(msgs)
    return tf

def project(depth,info,lo,hi):
    """按标定矩阵将轴向深度反投影为右、下、前光学坐标，保留组织结构。"""
    import numpy as np
    h,w=depth.height,depth.width
    if h<=0 or w<=0 or h!=info.height or w!=info.width:
        raise ValueError('深度图与内参尺寸不同')
    fx,fy,cx,cy=(float(info.k[k]) for k in (0,4,2,5))
    if not all(map(isfinite,(fx,fy,cx,cy))) or fx<=0 or fy<=0:
        raise ValueError('内参矩阵无效')
    code={'32FC1':'f4','16UC1':'u2','mono16':'u2'}.get(depth.encoding)
    if code is None:raise ValueError('不支持的深度编码 '+depth.encoding)
    dtype=np.dtype(('>' if depth.is_bigendian else '<')+code)
    if depth.step<w*dtype.itemsize or len(depth.data)<depth.step*h:
        raise ValueError('深度图步长或缓冲区无效')
    p=np.ndarray((h,w),buffer=depth.data,dtype=dtype,strides=(depth.step,dtype.itemsize))
    z=p.astype(np.float32)
    if code=='u2':z*=.001
    z[(z<lo)|(z>hi)|~np.isfinite(z)]=np.nan
    out=np.empty((h,w,3),dtype='<f4')
    out[:,:,0]=z*((np.arange(w,dtype=np.float32)-cx)/fx)
    out[:,:,1]=z*((np.arange(h,dtype=np.float32)[:,None]-cy)/fy)
    out[:,:,2]=z
    return out

class DepthCloud:
    def __init__(self,node,s):
        from rclpy.qos import qos_profile_sensor_data as qos
        from sensor_msgs.msg import PointCloud2,PointField,CameraInfo,Image
        self.spec=s;self.info=None;self.node=node;self.cloud_type=PointCloud2
        self.fields=[PointField(name=a,offset=i*4,datatype=PointField.FLOAT32,count=1)
                     for i,a in enumerate('xyz')]
        t=s['topic']
        self.pub=node.create_publisher(PointCloud2,t+'/points',qos)
        self.a=node.create_subscription(CameraInfo,t+'/camera_info',self.set_info,qos)
        self.b=node.create_subscription(Image,t+'/depth_image',self.depth,qos)
    def set_info(self,msg):self.info=msg
    def depth(self,msg):
        if self.info is None or not self.pub.get_subscription_count():return
        try: xyz=project(msg,self.info,self.spec['min_range'],self.spec['max_range'])
        except (ValueError,TypeError,BufferError) as e:
            self.node.get_logger().warning(str(e),throttle_duration_sec=5.);return
        cloud=self.cloud_type()
        cloud.header.stamp=msg.header.stamp;cloud.header.frame_id=self.spec['optical']
        cloud.height,cloud.width=msg.height,msg.width
        cloud.fields=self.fields;cloud.is_bigendian=False;cloud.is_dense=False
        cloud.point_step=12;cloud.row_step=msg.width*12
        cloud.data=array('B',xyz.tobytes())
        self.pub.publish(cloud)

class Command(RoverController):
    """保留原有 Twist 接口，在 ROS 节点边界提取数值。"""
    def update(self,msg,now):
        self.command(msg.linear.x,msg.angular.z,now)

def main():
    from rclpy.clock import Clock,ClockType
    from rclpy.executors import ExternalShutdownException
    from geometry_msgs.msg import Twist
    import rclpy
    data=json.loads(Path(sys.argv[1]).read_text(encoding='utf8'))
    rclpy.init(args=['--ros-args','-p','use_sim_time:=true'])
    node=rclpy.create_node('qinglan_devices')
    tf=transforms(node,data['sensors']);devices=[]
    for s in data['sensors']:
        if s['kind']=='mmwave':devices.append(radar.attach(node,s))
        elif s['kind']=='depth':devices.append(DepthCloud(node,s))
    command=Command(data['vehicle'])
    pub=node.create_publisher(Twist,'/rover/drive',1)
    node.create_subscription(Twist,velocity('rover').topic,lambda m:command.update(m,time.monotonic()),1)
    def tick():
        msg=Twist()
        sim=node.get_clock().now().nanoseconds*1e-9
        msg.linear.x,msg.angular.z=command.sample(time.monotonic(),sim,ros_clock=True)
        pub.publish(msg)
    steady=Clock(clock_type=ClockType.STEADY_TIME)
    node.create_timer(.04,tick,clock=steady)
    node.get_logger().info('传感器已配置 '+', '.join(s['name'] for s in data['sensors']))
    try:rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        if rclpy.ok():pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
