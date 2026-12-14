"""Isaac Sim 车辆适配。阿克曼车、差速车共用位姿反馈和 ROS 2 里程计。"""
import math
import time
from fleet.controller import Controller, CHANNELS
from qinglan_io.channels import velocity
from qinglan_rover.controller import RoverController
from .vehicles import mul, inverse, rotate


def feedback(prev, current):
    """根据两帧仿真位姿求车体系线速度、角速度，四元数按 wxyz 排列。"""
    empty=(0.,0.,0.)
    if prev is None:return empty,empty
    t0,x0,q0=prev
    t,x,q=current
    dt=t-t0
    if dt<=0 or dt>.4:return empty,empty
    lin=rotate(inverse(q),tuple((b-a)/dt for a,b in zip(x0,x)))
    dq=mul(inverse(q0),q)
    if dq[0]<0:dq=tuple(-v for v in dq)
    n=math.hypot(*dq[1:])
    scale=2*math.atan2(n,dq[0])/(n*dt) if n>1e-12 else 0.
    return lin,tuple(v*scale for v in dq[1:])


def relative_pose(origin,pos,q):
    """差速车 odom 与起点对齐，洞口等带初始偏航角的场景也从零开始。"""
    p0,q0=origin
    inv=inverse(q0)
    return rotate(inv,tuple(x-y for x,y in zip(pos,p0))),mul(inv,q)


def wheel_rates(linear,angular):
    """由驱动轴中点速度计算左右轮角速度，单位 rad/s。"""
    from qinglan_rover.chassis import TRACK,RADIUS
    delta=angular*TRACK/2
    return (linear-delta)/RADIUS,(linear+delta)/RADIUS


class Driver:
    def __init__(self,stage,config,node,*,rover=False):
        from pxr import UsdPhysics
        self.rover=rover
        vehicle=config['vehicle']
        if rover:
            self.ctrl=RoverController(vehicle)
            namespace='/rover'
            name=vehicle['name']
            joints=('left_wheel_joint','right_wheel_joint')
        else:
            self.ctrl=Controller(vehicle)
            namespace='/car'
            name='ql_car'
            joints=CHANNELS
        base='/World/'+name+'/'
        self.body=stage.GetPrimAtPath(base+'base_link')
        if not self.body:raise RuntimeError('缺少底盘刚体 '+base+'base_link')
        self.prev=None
        self.origin=None
        self.node=node
        self.act=[]
        for i,name in enumerate(joints):
            prim=stage.GetPrimAtPath(base+'Joints/'+name)
            drive=UsdPhysics.DriveAPI.Get(prim,'angular')
            if not drive:raise RuntimeError('缺少关节驱动 '+name)
            self.act.append(drive.GetTargetPositionAttr() if not rover and i<2 else drive.GetTargetVelocityAttr())
        if node is None:return
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from std_msgs.msg import Float64
        from tf2_msgs.msg import TFMessage
        self.sub=node.create_subscription(Twist,velocity('rover' if rover else 'car').topic,self.command,1)
        self.odom=node.create_publisher(Odometry,namespace+'/odom',8)
        self.tf=node.create_publisher(TFMessage,'/tf',10)
        self.targets=[] if rover else [node.create_publisher(Float64,'/car/actuator/'+n,1) for n in CHANNELS]

    def command(self,msg):
        self.ctrl.command(msg.linear.x,msg.angular.z,time.monotonic())

    def hold(self):
        self.ctrl.reset()
        self.prev=None
        for a in self.act:a.Set(0.)

    def tick(self,sim,vtest=None,*,map_publisher=None):
        from pxr import UsdGeom
        m=UsdGeom.XformCache().GetLocalToWorldTransform(self.body)
        rot=m.ExtractRotationQuat().GetNormalized()
        pos=tuple(m.ExtractTranslation())
        q=(rot.GetReal(),*rot.GetImaginary())
        sample=sim,pos,q
        if self.origin is None or (self.prev and self.prev[0]>sim):
            self.origin=(pos,q)
        lin,ang=feedback(self.prev,sample)
        self.prev=sample
        wall=time.monotonic()
        if self.rover:
            # 与 Gazebo 共用速度限幅和稳态时钟看门狗。自检只使用低速直行指令。
            v,w=self.ctrl.sample(wall)
            if vtest is not None:v,w=min(vtest,self.ctrl.cfg['max_linear']),0.
            outputs=wheel_rates(v,w)
        else:
            if vtest is not None:self.ctrl.command(vtest,0.,wall)
            outputs=self.ctrl.feedback(lin[0],ang[2],sim,wall).outputs()
        # SDF 和控制器使用 rad，USD 关节按度及度每秒操作。
        for attr,val in zip(self.act,outputs,strict=True):
            attr.Set(math.degrees(val))
        if self.node is not None:
            body,rot=relative_pose(self.origin,pos,q) if self.rover else (pos,q)
            stamp=self.publish(sim,body,rot,lin,ang,outputs)
            if map_publisher is not None:
                # 世界位姿与里程计使用同一帧 USD 数据。驱动内部 wxyz，ROS 为 xyzw。
                world_pose=(*pos,*q[1:],q[0])
                odom_pose=(*body,*rot[1:],rot[0])
                map_publisher.publish_world('rover' if self.rover else 'car',stamp,world_pose,odom_pose)
        return pos

    def publish(self,sim,pos,q,lin,ang,outputs):
        from nav_msgs.msg import Odometry
        from tf2_msgs.msg import TFMessage
        from std_msgs.msg import Float64
        from .sensing import _tf,_stamp
        tf=_tf('odom','base_link',pos,(*q[1:],q[0]),_stamp(round(sim*1e9)))
        msg=Odometry()
        msg.header=tf.header
        msg.child_frame_id='base_link'
        msg.pose.pose.position.x,msg.pose.pose.position.y,msg.pose.pose.position.z=map(float,pos)
        msg.pose.pose.orientation=tf.transform.rotation
        for attr,values in ((msg.twist.twist.linear,lin),(msg.twist.twist.angular,ang)):
            attr.x,attr.y,attr.z=map(float,values)
        self.odom.publish(msg)
        self.tf.publish(TFMessage(transforms=[tf]))
        for pub,v in zip(self.targets,outputs):pub.publish(Float64(data=float(v)))
        return tf.header.stamp
