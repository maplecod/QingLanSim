"""ROS 1 的场景真值与上电里程计对齐。只在同一时间戳计算 map → odom。"""
import json
import math
from pathlib import Path
import sys
from threading import Lock

from fleet.articulation import axis_rotation
from fleet.scan_merge import ExactPair
from qinglan_frames.geometry import (IDENTITY, checked_pose, from_spawn, in_map,
                                     map_to_odom, quaternion_product)
from qinglan_io.channels import map_pose
from qinglan_rover.node import quat
from . import GROUND, LEGS


def sensor_pose(spec):
    x, y, z, r, p, a = spec["pose"]
    q = quat(r, p, a)
    if spec["optical"]:
        q = quaternion_product(q, quat(-math.pi / 2, 0., -math.pi / 2))
    return checked_pose((x, y, z, *q))


def joint_pose(spec, angles):
    angle = angles[spec["joint"]]
    if "axis" in spec:
        # 机器人关节原点与子连杆原点重合，轴向以关节零位局部坐标系给出。
        q = axis_rotation(spec["axis"], angle)
    else:
        q = quat(0., angle, 0.) if spec["joint"] == "gimbal_pitch" else quat(0., 0., angle)
    return checked_pose((*spec["xyz"], *q))


def state(msg):
    x = msg.pose.pose.position
    q = msg.pose.pose.orientation
    return checked_pose((x.x, x.y, x.z, q.x, q.y, q.z, q.w))


def assign(vector, rot, pose):
    vector.x, vector.y, vector.z, rot.x, rot.y, rot.z, rot.w = pose


class Frames:
    def __init__(self, data):
        import rospy
        import tf2_ros
        from geometry_msgs.msg import PoseStamped, TransformStamped
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import JointState
        from rosgraph_msgs.msg import Clock
        self.Pose = PoseStamped
        self.Transform = TransformStamped
        self.origin = tuple(data["world_origin_in_map"])
        self.align = data["broadcast_tf"]
        self.tf = tf2_ros.TransformBroadcaster()
        self.static = tf2_ros.StaticTransformBroadcaster()
        self.poses = {k: rospy.Publisher(map_pose(k).topic, PoseStamped, queue_size=5)
                      for k in data["agents"]}
        self.subs = []
        self.joints = []
        static = []
        for spec in data["payload_frames"]:
            if "joint" in spec:
                self.joints.append(spec)
            else:
                static.append(self.transform(rospy.Time(0), spec["parent"], spec["child"],
                                             sensor_pose(spec)))
        if static:
            self.static.sendTransform(static)
        if self.joints:
            prefix = next(("/" + k for k in data["agents"] if k in LEGS), "/plane/gimbal")
            self.subs.append(rospy.Subscriber(prefix + "/joint_states", JointState,
                                              self.joint_state, queue_size=4))
        if data["fixed"]:
            self.fixed = {k: from_spawn(row["local"]) for k, row in data["agents"].items()}
            self.previous = None
            self.subs.append(rospy.Subscriber("/clock", Clock, self.on_clock, queue_size=1))
            return
        self.pair = ExactPair()
        self.lock = Lock()
        for k in data["agents"]:
            self.subs.append(rospy.Subscriber("/" + k + "/sim_odom", Odometry,
                                               self.truth, callback_args=k, queue_size=8))
            if k in GROUND:
                self.subs.append(rospy.Subscriber("/" + k + "/odom", Odometry,
                                                   self.odom, queue_size=8))

    def transform(self, stamp, parent, child, pose):
        t = self.Transform()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
        assign(t.transform.translation, t.transform.rotation, pose)
        return t

    def publish(self, kind, stamp, pose):
        out = self.Pose()
        out.header.stamp, out.header.frame_id = stamp, "map"
        assign(out.pose.position, out.pose.orientation, in_map(self.origin, pose))
        self.poses[kind].publish(out)
        if kind in ("quad", "plane"):
            frames = [self.transform(stamp, "world", "ql_" + kind + "/base_link", pose)]
            if self.align:
                frames.append(self.transform(stamp, "map", "world", (*self.origin, *IDENTITY)))
            self.tf.sendTransform(frames)

    def match(self, side, stamp, pose):
        # 两路由同一个 C++ 插件在同一物理步发出。仅对齐完全相同的时间戳。
        if not self.align:
            return
        with self.lock:
            values = self.pair.push(side, stamp.to_nsec(), pose)
            if values is not None:
                world, odom = values
                alignment = map_to_odom(in_map(self.origin, world), odom)
                self.tf.sendTransform(self.transform(stamp, "map", "odom", alignment))

    def truth(self, msg, kind):
        stamp, pose = msg.header.stamp, state(msg)
        self.publish(kind, stamp, pose)
        if kind in GROUND:
            self.match(0, stamp, pose)

    def odom(self, msg):
        stamp, pose = msg.header.stamp, state(msg)
        self.tf.sendTransform(self.transform(stamp, "odom", "base_link", pose))
        self.match(1, stamp, pose)

    def joint_state(self, msg):
        if len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name):
            return
        angles = dict(zip(msg.name, msg.position))
        if all(math.isfinite(angles.get(s["joint"], math.nan)) for s in self.joints):
            self.tf.sendTransform([self.transform(msg.header.stamp, s["parent"], s["child"],
                                                  joint_pose(s, angles)) for s in self.joints])

    def on_clock(self, msg):
        now = msg.clock.to_nsec()
        if self.previous is not None and 0 <= now - self.previous < 20000000:
            return
        self.previous = now
        for kind, pose in self.fixed.items():
            self.publish(kind, msg.clock, pose)


def main():
    import rospy
    data = json.loads(Path(sys.argv[1]).read_text(encoding="utf8"))
    rospy.init_node("qinglan_frames")
    frames = Frames(data)
    rospy.loginfo("全图坐标接口已启动 %s", ", ".join(frames.poses))
    rospy.spin()


if __name__ == "__main__":
    main()
