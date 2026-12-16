"""Isaac Sim 地面平台。由 PhysX 实际刚体位姿计算里程计、关节状态与 TF。"""
import math
import time
from fleet.controller import Controller, CHANNELS
from qinglan_frames.geometry import relative_pose as local_pose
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
    """USD 使用 wxyz，统一坐标库使用 xyzw。初始滚转、俯仰和航向一并消除。"""
    p0,q0=origin
    pose=local_pose((*p0,*q0[1:],q0[0]),(*pos,*q[1:],q[0]))
    return pose[:3], (pose[-1],*pose[3:6])


def wheel_rates(linear,angular):
    """由驱动轴中点速度计算左右轮角速度，单位 rad/s。"""
    from qinglan_rover.chassis import TRACK,RADIUS
    delta=angular*TRACK/2
    return (linear-delta)/RADIUS,(linear+delta)/RADIUS


def body_pose(cache, prim):
    matrix = cache.GetLocalToWorldTransform(prim)
    rotation = matrix.ExtractRotationQuat().GetNormalized()
    return tuple(matrix.ExtractTranslation()), (rotation.GetReal(), *rotation.GetImaginary())


def angular_drive(stage, base, name):
    from pxr import UsdPhysics
    prim = stage.GetPrimAtPath(base + "Joints/" + name)
    drive = UsdPhysics.DriveAPI.Get(prim, "angular") if prim else None
    if not drive:
        raise RuntimeError("缺少关节驱动 " + name)
    return drive


def odometry(parent, child, stamp, body, rot, lin, ang):
    from nav_msgs.msg import Odometry
    msg = Odometry()
    msg.header.frame_id, msg.header.stamp, msg.child_frame_id = parent, stamp, child
    r = msg.pose.pose.orientation
    r.x, r.y, r.z, r.w = rot[1], rot[2], rot[3], rot[0]
    for attr, values in ((msg.pose.pose.position, body), (msg.twist.twist.linear, lin),
                         (msg.twist.twist.angular, ang)):
        attr.x, attr.y, attr.z = map(float, values)
    return msg


class FlightOdom:
    """只读飞行真值对照，保留 world 到机体的唯一 TF 链。"""
    def __init__(self, kind, node):
        from nav_msgs.msg import Odometry
        self.kind = kind
        self.prev = self.origin = None
        self.publisher = node.create_publisher(Odometry, "/" + kind + "/sim_local_odom", 8)

    def publish(self, stamp, world_pose):
        p, q = world_pose[:3], (world_pose[6], *world_pose[3:6])
        t = stamp.sec + stamp.nanosec * 1e-9
        if self.origin is None or (self.prev and t < self.prev[0]):
            self.origin = p, q
        current = t, p, q
        lin, ang = feedback(self.prev, current)
        self.prev = current
        body, rot = relative_pose(self.origin, p, q)
        prefix = "ql_" + self.kind
        self.publisher.publish(odometry(prefix + "/sim_odom", prefix + "/base_link", stamp,
                                        body, rot, lin, ang))


class _GroundBody:
    def __init__(self, stage, name, kind, node):
        self.kind = kind
        self.base = "/World/" + name + "/"
        self.body = stage.GetPrimAtPath(self.base + "base_link")
        if not self.body:
            raise RuntimeError("缺少根刚体 " + self.base + "base_link")
        self.prev = self.origin = None
        self.node = node
        self.sub = None
        self.command_generation = 0
        if node is not None:
            from nav_msgs.msg import Odometry
            from tf2_msgs.msg import TFMessage
            self.odom = node.create_publisher(Odometry, "/" + kind + "/odom", 8)
            self.tf = node.create_publisher(TFMessage, "/tf", 10)

    def suspend(self):
        self.commands(False)
        self.hold()

    def commands(self, enabled):
        """跨暂停或断电边界重建订阅，丢弃 DDS 队列以及已交给执行器的旧回调。"""
        if self.node is None or enabled == (self.sub is not None):
            return
        self.command_generation += 1
        if not enabled:
            self.node.destroy_subscription(self.sub)
            self.sub = None
            return
        generation = self.command_generation

        def receive(msg):
            if generation == self.command_generation:
                self.command(msg)

        self.sub = self.node.create_subscription(*self.input_port, receive, 1)

    def sample(self, cache, sim):
        pos, q = body_pose(cache, self.body)
        current = sim, pos, q
        if self.origin is None or (self.prev and self.prev[0] > sim):
            self.origin = pos, q
        lin, ang = feedback(self.prev, current)
        self.prev = current
        return pos, q, lin, ang

    def publish(self, sim, pos, q, lin, ang, map_publisher, transforms=()):
        """同一次物理采样同时生成地图位姿、里程计和 TF。内部 wxyz，ROS 为 xyzw。"""
        from tf2_msgs.msg import TFMessage
        from .sensing import _tf, _stamp
        body, rot = relative_pose(self.origin, pos, q)
        stamp = _stamp(round(sim*1e9))
        tf = _tf("odom", "base_link", body, (*rot[1:], rot[0]), stamp)
        self.odom.publish(odometry("odom", "base_link", stamp, body, rot, lin, ang))
        self.tf.publish(TFMessage(transforms=[tf, *transforms]))
        if map_publisher is not None:
            world_pose = (*pos, *q[1:], q[0])
            odom_pose = (*body, *rot[1:], rot[0])
            map_publisher.publish_world(self.kind, stamp, world_pose, odom_pose)
        return stamp


class Driver(_GroundBody):
    """差速车与三款阿克曼车辆的关节驱动。"""
    def __init__(self, stage, config, node, *, rover=False):
        self.rover = rover
        vehicle = config["vehicle"]
        kind = "rover" if rover else vehicle.get("kind", "car")
        super().__init__(stage, vehicle.get("name", "ql_" + kind), kind, node)
        self.ctrl = RoverController(vehicle) if rover else Controller(vehicle)
        self.act = []
        joints = ("left_wheel_joint", "right_wheel_joint") if rover else CHANNELS
        for i, name in enumerate(joints):
            drive = angular_drive(stage, self.base, name)
            self.act.append(drive.GetTargetPositionAttr() if not rover and i < 2 else drive.GetTargetVelocityAttr())
        if node is None:
            return
        from geometry_msgs.msg import Twist
        from std_msgs.msg import Float64
        self.input_port = Twist, velocity(kind).topic
        self.commands(True)
        self.targets = [] if rover else [node.create_publisher(Float64, f"/{kind}/actuator/{n}", 1)
                                         for n in CHANNELS]

    def command(self, msg):
        self.ctrl.command(msg.linear.x, msg.angular.z, time.monotonic())

    def hold(self):
        self.ctrl.reset()
        self.prev = None
        for attr in self.act:
            attr.Set(0.)

    def tick(self, sim, vtest=None, *, map_publisher=None):
        from pxr import UsdGeom
        pos, q, lin, ang = self.sample(UsdGeom.XformCache(), sim)
        wall = time.monotonic()
        if self.rover:
            if vtest is not None:
                self.ctrl.command(vtest, 0., wall)
            v, w = self.ctrl.sample(wall, sim)
            outputs = wheel_rates(v, w)
        else:
            if vtest is not None:
                self.ctrl.command(vtest, 0., wall)
            outputs = self.ctrl.feedback(lin[0], ang[2], sim, wall).outputs()
        # SDF、ROS 控制器使用 rad，USD 使用度和度每秒。
        for attr, val in zip(self.act, outputs, strict=True):
            attr.Set(math.degrees(val))
        if self.node is not None:
            from std_msgs.msg import Float64
            self.publish(sim, pos, q, lin, ang, map_publisher)
            for pub, v in zip(self.targets, outputs):
                pub.publish(Float64(data=float(v)))
        return pos


def joint_angle(rotation, axis):
    """零位父子轴对齐。取相对四元数在关节轴上的转角，消除四元数符号跳变。"""
    dot = sum(v * a for v, a in zip(rotation[1:], axis, strict=True))
    return math.remainder(2 * math.atan2(dot, rotation[0]), math.tau)


class LeggedDriver(_GroundBody):
    """足式平台的物理位置伺服。基座自由运动，关节反馈来自实际姿态。"""
    def __init__(self, stage, kind, node):
        from fleet.articulation import joint_table
        super().__init__(stage, "ql_" + kind, kind, node)
        self.table = joint_table(kind)
        self.links = {}
        self.drives = {}
        for j in self.table:
            name = j["name"]
            child = j["child"]
            prim = stage.GetPrimAtPath(self.base + child)
            if not prim:
                raise RuntimeError("缺少关节子刚体 " + child)
            self.links[child] = prim
            self.drives[name] = angular_drive(stage, self.base, name).GetTargetPositionAttr()
        self.hold()
        if node is not None:
            from sensor_msgs.msg import JointState
            self.input_port = JointState, f"/{kind}/joint_targets"
            self.commands(True)
            self.states = node.create_publisher(JointState, f"/{kind}/joint_states", 5)

    def command(self, msg):
        from fleet.articulation import update_targets
        try:
            self.targets = update_targets(self.table, self.targets, msg.name, msg.position)
        except ValueError as error:
            self.node.get_logger().warning(str(error), throttle_duration_sec=2.)

    def latch_positions(self, angles):
        """复位或切换控制权时，关节以实测位置保持，避免追赶上轮未完成的目标。"""
        for j in self.table:
            name = j['name']
            value = max(j['lower'], min(j['upper'], angles[name]))
            self.targets[name] = self.request[name] = value
            self.drives[name].Set(math.degrees(value))

    def suspend(self):
        angles = self.request.copy()
        if self.previous_angles is not None:
            angles = {j['name']:a for j,a in zip(self.table,self.previous_angles,strict=True)}
        super().suspend()
        self.latch_positions(angles)

    def hold(self):
        self.prev = self.previous_angles = None
        self.targets = dict.fromkeys(self.drives, 0.)
        self.request = self.targets.copy()
        for attr in self.drives.values():
            attr.Set(0.)

    def tick(self, sim, vtest=None, *, map_publisher=None):
        from pxr import UsdGeom
        if self.prev and sim < self.prev[0]:
            self.hold()
        dt = sim - self.prev[0] if self.prev else 0.
        cache = UsdGeom.XformCache()
        pos, q, lin, ang = self.sample(cache, sim)
        for j in self.table:
            name = j["name"]
            step = j["velocity"] * min(.1, max(0., dt))
            error = self.targets[name] - self.request[name]
            if error == 0. or step == 0.:
                continue
            self.request[name] += max(-step, min(step, error))
            self.drives[name].Set(math.degrees(self.request[name]))
        if self.node is None:
            return pos
        from sensor_msgs.msg import JointState
        from .sensing import _tf, _stamp
        poses = {name: body_pose(cache, prim) for name, prim in self.links.items()}
        poses["base_link"] = pos, q
        stamp = _stamp(round(sim*1e9))
        transforms, angles = [], []
        for j in self.table:
            parent, child = j["parent"], j["child"]
            xyz, rot = relative_pose(poses[parent], *poses[child])
            transforms.append(_tf(parent, child, xyz, (*rot[1:], rot[0]), stamp))
            angles.append(joint_angle(rot, j["axis"]))
        msg = JointState()
        msg.header.stamp = self.publish(sim, pos, q, lin, ang, map_publisher, transforms)
        msg.name = [j["name"] for j in self.table]
        msg.position = angles
        if self.previous_angles is not None and 0. < dt <= .4:
            msg.velocity = [math.remainder(a-b, math.tau)/dt
                            for a, b in zip(angles, self.previous_angles, strict=True)]
        self.previous_angles = angles
        self.states.publish(msg)
        return pos
