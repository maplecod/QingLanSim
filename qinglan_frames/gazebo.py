"""Gazebo 运行时的坐标适配。原控制器继续读取原始 odom，仿真真值只用于地图对齐。"""
from collections import deque
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

from .catalog import write_manifest
from .geometry import checked_pose, from_spawn, interpolate
from .publisher import MapPublisher


def prepare(folder,scene,members,*,fixed=False,broadcast_tf=True,rover_name='qinglan_rover'):
    """仅处理本次临时装配的文件，保留原地图、机体和独立 ROS 包的默认配置。"""
    folder=Path(folder)
    data=write_manifest(folder,scene,members,fixed=fixed,broadcast_tf=broadcast_tf)
    if fixed:
        return data
    path=folder/'sim.sdf'
    doc=ET.parse(path)
    channels=[]
    for kind,_ in members:
        if kind not in ('rover','quad','plane'):
            # 阿克曼车辆和腿式平台自带三维世界里程计，避免重复发布。
            continue
        name=rover_name if kind=='rover' else 'ql_'+kind
        model=doc.find(f"world/model[@name='{name}']")
        if model is None:
            raise ValueError('坐标适配未找到模型 '+name)
        topic=f'/{kind}/sim_odom'
        plugin=ET.SubElement(model,'plugin',filename='gz-sim-odometry-publisher-system',
                             name='gz::sim::systems::OdometryPublisher')
        for key,value in dict(odom_frame='world',robot_base_frame=name+'/base_link',
                              odom_topic=topic,tf_topic=f'/{kind}/sim_tf',
                              odom_publish_frequency='50',dimensions='3').items():
            ET.SubElement(plugin,key).text=value
        channels.append(dict(ros_topic_name=topic,gz_topic_name=topic,
                             ros_type_name='nav_msgs/msg/Odometry',gz_type_name='gz.msgs.Odometry',
                             direction='GZ_TO_ROS',qos_profile='SENSOR_DATA',lazy=False))
    if channels:
        ET.indent(doc,space='  ')
        doc.write(path,encoding='utf-8',xml_declaration=True)
        with (folder/'bridge.yaml').open('a',encoding='utf8') as stream:
            for row in channels:
                stream.write('- '+json.dumps(row)+'\n')
    return data


def read_odom(msg):
    p,q=msg.pose.pose.position,msg.pose.pose.orientation
    return checked_pose((p.x,p.y,p.z,q.x,q.y,q.z,q.w))


def ticks(stamp):
    if stamp.sec<0 or not 0<=stamp.nanosec<1_000_000_000:
        raise ValueError('无效仿真时间')
    return stamp.sec*1_000_000_000+stamp.nanosec


class RoverAlignment:
    """按仿真时间对齐真值与轮式里程计。不同回调到达顺序不影响结果。"""
    def __init__(self,output):
        self.output=output
        self.truth=deque(maxlen=24)
        self.odom=deque(maxlen=24)
        self.last={}

    def push(self,source,stamp,pose):
        time=ticks(stamp)
        if time<self.last.get(source,-1):
            self.truth.clear()
            self.odom.clear()
            self.last.clear()
        if time==self.last.get(source):
            return
        self.last[source]=time
        queue=self.truth if source=='truth' else self.odom
        queue.append((time,stamp,pose))
        while self.odom and self.truth:
            now,header,raw=self.odom[0]
            if now>self.truth[-1][0]:
                break
            self.odom.popleft()
            while len(self.truth)>1 and self.truth[1][0]<=now:
                self.truth.popleft()
            t0,_,p0=self.truth[0]
            if now==t0:
                world=p0
            elif t0<now and len(self.truth)>1:
                t1,_,p1=self.truth[1]
                if t1-t0>100_000_000:
                    continue
                world=interpolate(p0,p1,(now-t0)/(t1-t0))
            else:
                continue
            self.output(header,world,raw)


class GazeboFrames:
    def __init__(self,node,data):
        from nav_msgs.msg import Odometry
        from rosgraph_msgs.msg import Clock
        from rclpy.qos import qos_profile_sensor_data
        self.node=node
        self.pub=MapPublisher(node,data['scene'],tuple(data['agents']),data['broadcast_tf'])
        self.subs=[]
        if data['fixed']:
            self.fixed={k:from_spawn(v['local']) for k,v in data['agents'].items()}
            self.previous=None
            self.subs.append(node.create_subscription(Clock,'/clock',self.on_clock,qos_profile_sensor_data))
            return
        self.sync=None
        for kind in data['agents']:
            topic=f'/{kind}/sim_odom' if kind in ('rover','quad','plane') else f'/{kind}/odom'
            self.subs.append(node.create_subscription(Odometry,topic,
                lambda m,k=kind:self.on_state(k,m),qos_profile_sensor_data))
        if 'rover' in data['agents'] and data['broadcast_tf']:
            self.sync=RoverAlignment(self.pub.publish_alignment)
            self.subs.append(node.create_subscription(Odometry,'/rover/odom',
                lambda m:self.on_state('wheel',m),qos_profile_sensor_data))

    def on_clock(self,msg):
        t=ticks(msg.clock)
        if self.previous is not None and 0<=t-self.previous<20_000_000:
            return
        self.previous=t
        for kind,pose in self.fixed.items():
            self.pub.publish_world(kind,msg.clock,pose)

    def on_state(self,kind,msg):
        try:
            stamp=msg.header.stamp
            ticks(stamp)
            p=read_odom(msg)
            if kind=='wheel':
                self.sync.push('odom',stamp,p)
                return
            self.pub.publish_world(kind,stamp,p,p if kind not in ('rover','quad','plane') else None)
            if self.sync is not None and kind=='rover':
                self.sync.push('truth',stamp,p)
        except ValueError as exc:
            self.node.get_logger().warning('跳过无效坐标 '+str(exc),throttle_duration_sec=2.)


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    data=json.loads(Path(sys.argv[1]).read_text(encoding='utf8'))
    rclpy.init(args=[])
    node=rclpy.create_node('qinglan_map_coordinates')
    try:
        frames=GazeboFrames(node,data)
        node.get_logger().info('全局位姿 '+', '.join('/'+k+'/map_pose' for k in data['agents']))
        rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    main()
