"""无 ROS 时用 Noetic 字段格式和可控墙钟验收订阅及停车路径。"""
from contextlib import redirect_stdout
import io
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

from fleet.radar import FIELDS
from ros1 import check

ROOT = Path(__file__).resolve().parents[1]


def vec(x=0.):
    return NS(x=x, y=0., z=0.)


def message(port, probe, seconds, position=0., speed=0.):
    stamp = NS(secs=int(seconds), nsecs=round((seconds % 1) * 10**9))
    q = NS(x=0., y=0., z=0., w=1.)
    msg = NS(_type=port.message, header=NS(stamp=stamp, frame_id=port.frame or "camera"))
    if port.group == "clock":
        msg.clock = stamp
    elif port.group in ("tf", "static_tf"):
        parent, child = probe.link
        static = port.group == "static_tf"
        msg.transforms = [
            NS(header=NS(frame_id="base_link" if static else parent, stamp=stamp),
               child_frame_id=name, transform=NS(translation=vec(), rotation=q))
            for name in (probe.expected if static else [child])]
    elif port.group in ("pose", "odom"):
        pose = NS(position=vec(position), orientation=q)
        msg.pose = pose if port.group == "pose" else NS(pose=pose)
        msg.child_frame_id = f"ql_{probe.kind}/base_link" if probe.kind in ("quad", "plane") else "base_link"
        msg.twist = NS(twist=NS(linear=vec(speed), angular=vec()))
    elif port.message == "sensor_msgs/CameraInfo":
        msg.width, msg.height = 2, 1
        msg.K = [1., 0., 1., 0., 1., 1., 0., 0., 1.]
    elif port.message == "sensor_msgs/Image":
        msg.encoding = "32FC1" if port.topic.endswith("/depth_image") else "rgb8"
        msg.width, msg.height, msg.step, msg.data = 2, 1, 8, bytes(8)
    elif port.message == "sensor_msgs/PointCloud2":
        msg.fields = [NS(name=name, datatype=7, count=1, offset=4*i) for i, name in enumerate(FIELDS)]
        msg.width, msg.height, msg.point_step, msg.row_step, msg.data = 0, 1, 32, 0, b""
    elif port.message == "sensor_msgs/LaserScan":
        msg.ranges, msg.angle_increment = [float("inf")], .1
        msg.range_min, msg.range_max = .1, 12.
    elif port.group == "joint":
        msg.name, msg.position = ["yaw", "pitch"], [0., 0.]
    elif port.message == "sensor_msgs/Imu":
        msg.orientation = q
        msg.angular_velocity = vec()
        msg.linear_acceleration = vec(9.81)
    return msg


def running(kind, config=None):
    probe = check.Probe(kind, config)
    for port in probe.ports:
        for stamp in ([0.] if port.group == "static_tf" else [1., 2.]):
            probe.receive(message(port, probe, stamp), port)
    return probe


class FakeGazebo:
    """命令只保存在列表中，模拟 ROS Master 图及两条反馈。"""
    wall = 0.
    pos = 0.
    paused = False
    closed = False

    def __init__(self):
        self.commands = []
        self.params = {"/use_sim_time": True, "/qinglan/classic_kind": "car"}
        self.sources = {"/clock": ["/gazebo"], "/car/odom": ["/gazebo"]}
        self.sinks = {"/car/cmd_vel": ["/qinglan_ground"]}

    def get_param(self, name, default):
        return self.params.get(name, default)

    def get_name(self):
        return "/test"

    def is_shutdown(self):
        return False

    def getSystemState(self):
        return self.sources.items(), self.sinks.items(), []

    def Publisher(self, topic, *args, **kwargs):
        self.sources[topic] = [self.get_name()]
        return NS(get_num_connections=lambda: 1,
                  publish=lambda msg: self.commands.append(msg.linear.x),
                  unregister=lambda: setattr(self, "closed", True))

    def monotonic(self):
        return self.wall

    def sleep(self, dt):
        self.wall += dt
        if not self.paused:
            speed = self.commands[-1]
            self.pos += speed * dt
            for port in self.probe.ports:
                if port.group in ("clock", "odom"):
                    self.probe.receive(message(port, self.probe, 2. + self.wall, self.pos, speed), port)

    def drive(self):
        with patch.object(check, "time", self), redirect_stdout(io.StringIO()):
            self.probe = running("car")
            check.drive_test(self.probe, self, self, lambda: NS(linear=vec()))


class ClassicCheck(unittest.TestCase):
    def test_all_vehicles_and_custom_sensors(self):
        for kind in ("rover", "car", "quad", "plane"):
            probe = running(kind)
            self.assertEqual(probe.pending(), {})
            self.assertFalse(any(p.input_to_sim for p in probe.ports))
        multi = running("rover", ROOT/"config/multi.toml")
        self.assertEqual(multi.pending(), {})
        self.assertIn("/rover/lidar/left/scan", multi.count)
        self.assertNotIn("/rover/lidar/top/scan", multi.count)

    def test_invalid_frames_types_and_data(self):
        probe = running("car")
        probe.static_frames.clear()
        for port in probe.ports:
            data = message(port, probe, 3.)
            if port.group == "odom":
                data.child_frame_id = "wrong"
            elif port.group == "pose":
                data.header.frame_id = "other"
            elif port.topic.endswith("/detections"):
                data.fields = data.fields[:3]
            elif port.message == "sensor_msgs/CameraInfo":
                data.K[0] = 0.
            elif port.group == "clock":
                data._type = "other/Clock"
            else:
                continue
            probe.receive(data, port)
            self.assertIn(port.topic, probe.pending())
        self.assertIn("/tf_static", probe.pending())

    def test_stale_clock_and_reset(self):
        probe = running("rover")
        clock = next(p for p in probe.ports if p.group == "clock")
        probe.receive(message(clock, probe, 0.), clock)
        probe.receive(message(clock, probe, 0.), clock)
        self.assertIn("/clock", probe.pending())
        with self.assertRaises(ValueError):
            probe.feedback()
        probe.receive(message(clock, probe, 1.), clock)
        probe.arrival["/clock"] -= 2.
        self.assertIn("/clock", probe.pending())

    def test_drive_and_stop(self):
        sim = FakeGazebo()
        sim.drive()
        self.assertTrue(sim.closed)
        self.assertTrue(.10 <= sim.pos <= .12)
        self.assertEqual(sim.commands[-3:], [0.] * 3)
        self.assertEqual(set(sim.commands), {0., .15})

    def test_stop_when_paused(self):
        sim = FakeGazebo()
        sim.paused = True
        with self.assertRaisesRegex(ValueError, "中断"):
            sim.drive()
        self.assertTrue(sim.closed)
        self.assertEqual(sim.commands[-3:], [0.] * 3)

    def test_refuse_ambiguous_graph(self):
        for mutate in (lambda r: r.params.clear(),
                       lambda r: r.params.update({"/qinglan/classic_kind": "rover"}),
                       lambda r: r.sources.update({"/car/cmd_vel": ["/other"]}),
                       lambda r: r.sources.update({"/car/odom": ["/other"]}),
                       lambda r: r.sinks["/car/cmd_vel"].append("/other")):
            sim = FakeGazebo()
            mutate(sim)
            with self.assertRaises(ValueError):
                sim.drive()
            self.assertEqual(sim.commands, [])
