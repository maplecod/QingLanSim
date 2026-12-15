"""替身模拟 Noetic 消息及 rospy 收发，使用实际控制器、投影和雷达模型。"""
import json
from pathlib import Path
import struct
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

from fleet import radar
from ros1 import ground


ROOT = Path(__file__).resolve().parents[1]


def config(kind):
    path = "ros2/example/devices.json" if kind == "rover" else "config/devices.json"
    return json.loads((ROOT / path).read_text(encoding="utf8"))


class Stamp:
    def __init__(self, ns):
        self.secs, self.nsecs = divmod(ns, 10**9)

    def to_nsec(self):
        return self.secs * 10**9 + self.nsecs

    def to_sec(self):
        return self.to_nsec() * 1.e-9


class Field(NS):
    FLOAT32 = 7


def stamped(ns=0, **fields):
    return NS(header=NS(stamp=Stamp(ns)), **fields)


def twist(x=0., z=0.):
    return NS(linear=NS(x=x), angular=NS(z=z))


class Ros:
    def __init__(self):
        self.ns = 0
        self.Time = NS(now=lambda: Stamp(self.ns))
        self.outputs, self.inputs = {}, {}
        self.warnings = []

    def Publisher(self, topic, cls, **kwargs):
        messages = self.outputs[topic] = []
        return NS(publish=messages.append, get_num_connections=lambda: 1)

    def Subscriber(self, topic, cls, callback, **kwargs):
        self.inputs[topic] = callback
        return NS()

    def logwarn_throttle(self, period, warning):
        self.warnings.append(warning)


class ClassicGround(unittest.TestCase):
    def setUp(self):
        self.ros = Ros()
        self.frames = []
        tf = lambda: stamped(transform=NS(translation=NS(), rotation=NS()))
        modules = {
            "geometry_msgs.msg": NS(Twist=twist, TransformStamped=tf),
            "std_msgs.msg": NS(Float64=NS),
            "nav_msgs.msg": NS(Odometry=NS),
            "sensor_msgs.msg": NS(CameraInfo=NS, Image=NS, PointCloud2=stamped, PointField=Field,
                                  LaserScan=stamped),
            "tf2_ros": NS(StaticTransformBroadcaster=lambda: NS(sendTransform=self.frames.append)),
        }
        mocks = patch.dict(sys.modules, modules)
        mocks.start()
        self.addCleanup(mocks.stop)
        clock = patch.object(ground, "time", NS(monotonic=lambda: self.wall))
        clock.start()
        self.addCleanup(clock.stop)
        self.wall = 2.

    def test_rover_wall_timeout_and_rewind(self):
        drive = ground.Drive(self.ros, "rover", config("rover")["vehicle"])
        commands = self.ros.outputs["/rover/drive"]
        write = self.ros.inputs["/rover/cmd_vel"]
        write(twist(9., -6.))
        drive.tick()  # /clock 尚未送达
        self.assertEqual(commands[-1], twist())
        self.ros.ns = 75_000_000_000
        drive.tick()
        self.assertEqual(commands[-1], twist())
        self.ros.ns += 40_000_000
        drive.tick()
        self.assertAlmostEqual(commands[-1].linear.x, .06)
        self.assertLess(commands[-1].angular.z, 0.)
        self.assertLessEqual(abs(commands[-1].linear.x * commands[-1].angular.z), 3.)
        self.wall += .5
        drive.tick()  # /clock 暂停
        self.assertEqual(commands[-1], twist())
        write(twist(.5, .3))
        drive.tick()
        self.assertEqual(commands[-1], twist())
        self.ros.ns += 40_000_000
        drive.tick()
        self.assertAlmostEqual(commands[-1].linear.x, .06)
        self.ros.ns = 0
        drive.tick()
        self.assertEqual(commands[-1], twist())
        self.ros.ns += 80_000_000
        drive.tick()
        self.assertEqual(commands[-1], twist())
        drive.stop()
        count = len(commands)
        write(twist(1.))
        drive.tick()
        self.assertEqual(count, len(commands))

    def test_car_feedback_and_watchdog(self):
        car = ground.Drive(self.ros, "car", config("car")["vehicle"])
        cmd, odom = self.ros.inputs["/car/cmd_vel"], self.ros.inputs["/car/odom"]
        left = self.ros.outputs["/car/actuator/wheel_rl"]
        right = self.ros.outputs["/car/actuator/wheel_rr"]
        cmd(twist(1., .2))
        car.tick()
        self.assertEqual(left[-1].data, 0.)
        odom(stamped(10**9, twist=NS(twist=twist())))
        self.assertGreater(right[-1].data, left[-1].data)
        self.assertGreater(left[-1].data, 0.)
        self.wall += .41  # 速度仍然有效，里程计先超时
        car.tick()
        self.assertTrue(all(rows[-1].data == 0. for rows in self.ros.outputs.values()))
        car.stop()
        cmd(twist(1., 0.))
        odom(stamped(2 * 10**9, twist=NS(twist=twist())))
        self.assertEqual(right[-1].data, 0.)

    def test_sensor_frames_and_depth_cloud(self):
        cfg = config("rover")
        ground.attach_sensors(self.ros, "rover", cfg)
        self.assertEqual(len(self.frames), 1)
        sensor = next(s for s in cfg["sensors"] if s["kind"] == "depth")
        tf = {t.child_frame_id: t.header.frame_id for t in self.frames[0]}
        self.assertEqual(tf[sensor["frame"]], "base_link")
        self.assertEqual(tf[sensor["optical"]], sensor["frame"])
        prefix = sensor["topic"]
        image = stamped(500, width=2, height=2, step=4, encoding="16UC1", is_bigendian=False,
                        data=struct.pack("<4H", 1000, 2000, 3000, 4000))
        depth = self.ros.inputs[prefix + "/depth_image"]
        points = self.ros.outputs[prefix + "/points"]
        depth(image)
        self.assertFalse(points)
        self.ros.inputs[prefix + "/camera_info"](NS(width=2, height=2, K=[2,0,0,0,2,0,0,0,1]))
        depth(image)
        cloud = points[-1]
        self.assertIsInstance(cloud.data, bytes)
        self.assertEqual((cloud.height, cloud.width, cloud.point_step, cloud.row_step), (2,2,12,24))
        self.assertEqual(cloud.header.frame_id, sensor["optical"])
        self.assertEqual(cloud.header.stamp.to_nsec(), 500)
        self.assertEqual(struct.unpack_from("<3f", cloud.data, 12), (1., 0., 2.))
        image.data = b""
        depth(image)
        self.assertEqual(len(points), 1)
        self.assertTrue(self.ros.warnings)

    def test_mmwave_uses_nanoseconds_and_byte_array(self):
        ground.attach_sensors(self.ros, "rover", config("rover"))
        feed = self.ros.inputs["/rover/radar/front/raw"]
        for ns, distance in ((10**9, 2.), (10**9 + 100_000_000, 2.1)):
            feed(ground.xyz_cloud(Stamp(ns), "radar_front", 1, 1, struct.pack("<3f", distance, 0., 0.), True))
        msg = self.ros.outputs["/rover/radar/front/detections"][-1]
        self.assertEqual(tuple(field.name for field in msg.fields), radar.FIELDS)
        self.assertEqual(msg.header.stamp.to_nsec(), 1_100_000_000)
        self.assertIsInstance(msg.data, bytes)
        self.assertEqual((msg.width, msg.height, msg.point_step, len(msg.data)), (1, 1, 32, 32))
        self.assertAlmostEqual(radar.RECORD.unpack(msg.data)[6], 1., places=4)

    def test_scan_time_pairing_and_outputs(self):
        ground.attach_sensors(self.ros, "car", config("car"))
        self.assertIn("lidar_top", {t.child_frame_id for t in self.frames[0]})
        front = self.ros.inputs["/car/lidar/front/scan"]
        rear = self.ros.inputs["/car/lidar/rear/scan"]
        scans = self.ros.outputs["/car/lidar/top/scan"]
        points = self.ros.outputs["/car/lidar/top/points"]

        def scan(ns):
            return stamped(ns, angle_min=0., angle_increment=.02, range_min=.12, range_max=30., ranges=[1.])

        front(scan(10**9))
        rear(scan(10**9 + 2_000_001))
        self.assertFalse(scans)
        rear(scan(2 * 10**9 + 2_000_000))
        front(scan(2 * 10**9))
        self.assertEqual(len(scans[-1].ranges), 720)
        self.assertEqual(scans[-1].header.stamp.to_nsec(), 2_002_000_000)
        self.assertEqual((points[-1].width, len(points[-1].data)), (2, 24))
        front(scan(2 * 10**9))
        rear(scan(2 * 10**9 + 2_000_000))
        self.assertEqual(len(scans), 1)
        front(scan(0))
        rear(scan(0))
        self.assertEqual(len(scans), 2)
        self.assertEqual(points[-1].header.stamp.to_nsec(), 0)
