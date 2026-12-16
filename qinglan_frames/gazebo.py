"""将 Gazebo 的地图真值和本次上电的局部里程计分开发布。"""
from collections import deque
from copy import deepcopy
import json
import math
import os
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

from qinglan_io.ros2_gz import local_odometry_bridge
from .catalog import write_manifest
from .geometry import checked_pose, compose_pose, from_spawn, interpolate, relative_pose
from .publisher import MapPublisher, assign

AIRCRAFT = ('quad', 'plane')


def odom_source(kind):
    return '/rover/wheel_odom' if kind == 'rover' else f'/{kind}/sim_odom'


def prepare(folder,scene,members,*,fixed=False,broadcast_tf=True,rover_name='qinglan_rover'):
    """仅处理本次临时装配的文件，保留原地图、机体和独立 ROS 包的默认配置。"""
    folder=Path(folder)
    members=tuple(members)
    data=write_manifest(folder,scene,members,fixed=fixed,broadcast_tf=broadcast_tf)
    if fixed:
        return data
    path=folder/'sim.sdf'
    doc=ET.parse(path)
    channels=[]
    for kind,_ in members:
        name=rover_name if kind=='rover' else 'ql_'+kind
        model=doc.find(f"world/model[@name='{name}']")
        if model is None:
            raise ValueError('坐标适配未找到模型 '+name)
        if kind != 'rover' and kind not in AIRCRAFT:
            # 阿克曼车和腿式机器人复用已有三维输出，明确原始数据使用世界坐标。
            odom = model.find("plugin[@name='gz::sim::systems::OdometryPublisher']")
            if odom is None:
                raise ValueError('未找到三维里程计 ' + name)
            odom.find('odom_frame').text = 'world'
            odom.find('robot_base_frame').text = name + '/base_link'
            continue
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
    ET.indent(doc,space='  ')
    doc.write(path,encoding='utf-8',xml_declaration=True)
    sources = {k: odom_source(k) for k in data['agents'] if k not in AIRCRAFT}
    local_odometry_bridge(folder/'bridge.yaml', sources, channels)
    # 旧清单的桥已经直接输出 /odom，不可再向同一话题写入局部数据。
    data['local_odometry'] = True
    (folder/'coordinates.json').write_text(
        json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False)+'\n', encoding='utf8')
    return data


def read_odom(msg):
    p,q=msg.pose.pose.position,msg.pose.pose.orientation
    return checked_pose((p.x,p.y,p.z,q.x,q.y,q.z,q.w))


def ticks(stamp):
    if stamp.sec<0 or not 0<=stamp.nanosec<1_000_000_000:
        raise ValueError('无效仿真时间')
    return stamp.sec*1_000_000_000+stamp.nanosec


def body_twist(msg):
    """Gazebo 的速度已是在机体系表达，改变里程计原点不改变它。"""
    twist = msg.twist.twist
    values = tuple(float(v) for a in (twist.linear, twist.angular) for v in (a.x, a.y, a.z))
    if not all(map(math.isfinite, values)):
        raise ValueError('无效机体速度')
    return values


class OdomSession:
    """每台机体独立锚定首帧。进程重启时可从上一次局部位姿接续。"""
    def __init__(self, kinds):
        self.kinds = set(kinds)
        state = os.getenv('QL_ODOM_STATE')
        self.path = Path(state) if state else None
        self.zero = Path(state + '.zero') if state else None
        self.reset()
        if self.path and os.getenv('QL_RESET_ODOM') == '0' and self.path.is_file():
            saved = json.loads(self.path.read_text(encoding='utf8'))
            self.seeds = {k: checked_pose(saved[k]['odom']) for k in self.kinds if k in saved}

    def reset(self):
        self.origins = {}
        self.seeds = {}
        self.last = {}
        self.samples = {}
        self.dirty = False
        self.deadline = 0.

    def observe(self, source, t):
        """时钟回退或主动归零时清理所有关联队列，下一帧重建各自的局部原点。"""
        requested = self.zero is not None and self.zero.is_file()
        changed = requested or t < self.last.get(source, -1)
        if changed:
            self.reset()
            # 轮速与真值可能分两帧才匹配，在新原点准备好前不能读到此前的记录。
            if self.path:
                self.path.unlink(missing_ok=True)
            if requested:
                self.zero.unlink(missing_ok=True)
        self.last[source] = t
        return changed

    def local(self, kind, raw):
        if kind not in self.origins:
            self.origins[kind] = raw
        relative = relative_pose(self.origins[kind], raw)
        return compose_pose(self.seeds[kind], relative) if kind in self.seeds else relative

    def record(self, kind, world, odom, twist):
        if self.path:
            self.samples[kind] = dict(world=world, odom=odom, twist=twist)
            self.dirty = True
            self.flush_due()

    def flush_due(self):
        if self.dirty and time.monotonic() >= self.deadline:
            self.flush()

    def flush(self):
        # dock 的车和飞机都就绪后才对外提供快照。退出前另保存最后一帧。
        if self.path and self.dirty and self.samples.keys() == self.kinds:
            tmp = self.path.with_name(self.path.name + '.tmp')
            tmp.write_text(json.dumps(self.samples, allow_nan=False), encoding='utf8')
            tmp.replace(self.path)
            self.dirty = False
            self.deadline = time.monotonic() + .1


class RoverAlignment:
    """按仿真时间对齐真值与轮式里程计。不同回调到达顺序不影响结果。"""
    def __init__(self,output):
        self.output=output
        self.truth=deque(maxlen=24)
        self.odom=deque(maxlen=24)
        self.last={}

    def clear(self):
        self.truth.clear()
        self.odom.clear()
        self.last.clear()

    def push(self,source,stamp,pose):
        time=ticks(stamp)
        if time<self.last.get(source,-1):
            self.clear()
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
        self.session=None
        self.outputs={}
        if data['fixed']:
            self.fixed={k:from_spawn(v['local']) for k,v in data['agents'].items()}
            self.previous=None
            self.subs.append(node.create_subscription(Clock,'/clock',self.on_clock,qos_profile_sensor_data))
            return
        self.sync=None
        if data.get('local_odometry'):
            self.session=OdomSession(data['agents'])
        for kind in data['agents']:
            if self.session:
                out = 'sim_local_odom' if kind in AIRCRAFT else 'odom'
                self.outputs[kind] = node.create_publisher(Odometry, f'/{kind}/{out}', 8)
            topic=f'/{kind}/sim_odom' if self.session or kind in ('rover',*AIRCRAFT) else f'/{kind}/odom'
            self.subs.append(node.create_subscription(Odometry,topic,
                lambda m,k=kind:self.on_state(k,m),qos_profile_sensor_data))
        if 'rover' in data['agents'] and (self.session or data['broadcast_tf']):
            self.sync=RoverAlignment(self.rover_aligned if self.session else self.pub.publish_alignment)
            topic=odom_source('rover') if self.session else '/rover/odom'
            self.subs.append(node.create_subscription(Odometry,topic,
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
            t=ticks(stamp)
            p=read_odom(msg)
            if self.session:
                twist = body_twist(msg)
                if self.session.observe(kind,t) and self.sync is not None:
                    self.sync.clear()
                self.on_local(kind,msg,p,twist)
                return
            # 兼容未改桥接端口的旧版离线导出。
            if kind=='wheel':
                self.sync.push('odom',stamp,p)
                return
            self.pub.publish_world(kind,stamp,p,p if kind not in ('rover','quad','plane') else None)
            if self.sync is not None and kind=='rover':
                self.sync.push('truth',stamp,p)
        except ValueError as exc:
            self.node.get_logger().warning('跳过无效坐标 '+str(exc),throttle_duration_sec=2.)

    def rover_aligned(self, stamp, world, sample):
        local, twist = sample
        self.pub.publish_alignment(stamp, world, local)
        self.session.record('rover', world, local, twist)

    def on_local(self, source, msg, raw, twist):
        stamp = msg.header.stamp
        if source == 'rover':
            self.pub.publish_world('rover', stamp, raw)
            self.sync.push('truth', stamp, raw)
            return
        kind = 'rover' if source == 'wheel' else source
        local = self.session.local(kind, raw)
        # 保留原时间戳、机体系 twist 和协方差。ROS 的 /odom 只改位姿与父子帧。
        output = deepcopy(msg)
        assign(output.pose.pose.position, output.pose.pose.orientation, local)
        if kind in AIRCRAFT:
            output.header.frame_id = f'ql_{kind}/sim_odom'
            output.child_frame_id = f'ql_{kind}/base_link'
        else:
            output.header.frame_id = 'odom'
            output.child_frame_id = 'base_link'
        self.outputs[kind].publish(output)
        if kind not in AIRCRAFT:
            self.pub.publish_body(stamp, local)
        if kind == 'rover':
            self.sync.push('odom', stamp, (local, twist))
        else:
            self.pub.publish_world(kind, stamp, raw, local)
            self.session.record(kind, raw, local, twist)

    def close(self):
        if self.session:
            self.session.flush()


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    data=json.loads(Path(sys.argv[1]).read_text(encoding='utf8'))
    rclpy.init(args=[])
    node=rclpy.create_node('qinglan_map_coordinates')
    frames=None
    try:
        frames=GazeboFrames(node,data)
        if frames.session and frames.session.path:
            # 使用本节点的系统时钟，仿真暂停、后续帧停止时仍刷新最后一个样本。
            node.create_timer(.1, frames.session.flush_due)
        node.get_logger().info('全局位姿 '+', '.join('/'+k+'/map_pose' for k in data['agents']))
        rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        if frames is not None:
            frames.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    main()
