"""毫米波检测模型及 ROS 2 消息适配器离线测试，无需启动 Gazebo。"""
import math
from array import array
from struct import Struct
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

from qinglan_rover import radar


def sensor(**kwargs):
    return radar.RadarModel(dict({"rate": 10, "noise_std": 0, "range_resolution": .1}, **kwargs))


def cloud(rows, big=False):
    # 组织点云，每行保留 9 字节填充，混合额外字段、单精度和双精度，XYZ 顺序打散。
    rec = Struct((">" if big else "<") + "Ifdf")
    raw = b"".join(b"".join(rec.pack(42, z, y, x) for x, y, z in row) + b"\x00"*9
                   for row in rows)
    return NS(header=NS(frame_id="mock", stamp=NS(sec=17, nanosec=5)),
              point_step=rec.size, row_step=rec.size*len(rows[0])+9, is_bigendian=big,
              height=len(rows), width=len(rows[0]), data=array("B", raw),
              fields=[NS(name=k, offset=off, datatype=typ, count=1)
                      for k, off, typ in [("ring", 0, 6), ("z", 4, 7), ("y", 8, 8), ("x", 16, 7)]])


class RadarTest(unittest.TestCase):
    def test_raw_buffer(self):
        rows = [[(1., 2., 3.), (2., -4., 4.)], [(5., -8., 1.), (9., 7., 322.)]]
        for big in (False, True):
            self.assertEqual(list(radar.xyz_from_cloud(cloud(rows, big))), rows[0]+rows[1])
        self.assertEqual(list(radar.xyz_from_cloud(cloud([[]]))), [])

    def test_invalid_buffer(self):
        msg = cloud([[(1, 2, 3)]])
        msg.data.pop()
        with self.assertRaises(ValueError):
            list(radar.xyz_from_cloud(msg))
        msg = cloud([[(1, 2, 3)]])
        msg.fields.pop()
        with self.assertRaises(ValueError):
            list(radar.xyz_from_cloud(msg))

    def test_geometry(self):
        s = sensor()
        pts = [(10, 0, 0), (10.01, .1, .1), (0, 10, 0), (0, 0, 10), (.01, 0, 0),
               (125, 0, 0), (math.nan, 0, 0), (0, 0, math.inf)]
        rows = s.process(pts, 123)
        self.assertEqual(len(rows), 3)
        self.assertEqual(rows[0][:6], (10, 0, 0, 10, 0, 0))
        mean_range = (10 + math.hypot(10.01, .1, .1)) / 2
        self.assertAlmostEqual(rows[0][7], 40 - 40*math.log10(mean_range/10) + 10*math.log10(2))
        self.assertTrue(all(math.isnan(r[6]) for r in rows))
        self.assertAlmostEqual(max(r[4] for r in rows), math.pi/2)
        self.assertAlmostEqual(max(r[5] for r in rows), math.pi/2)
        for p in rows:
            self.assertAlmostEqual(math.hypot(*p[:3]), p[3])

    def test_strength_and_limit(self):
        pts = [(18, 0, 0), (20, 0, 0), (40, 0, 0)]
        near = sensor(max_returns=1).process(pts, 0)
        self.assertEqual(len(near), 1)
        self.assertEqual(near[0][3], 18)
        self.assertEqual(len(sensor(min_snr_db=25).process(pts, 0)), 2)
        self.assertEqual(sensor(min_snr_db=80).process(pts, 0), [])

    def test_signed_velocity(self):
        s = sensor()
        out = [s.process([(r, 0, 0)], i * 100_000_000)[0][6]
               for i, r in enumerate([10, 10.25, 10.25, 9.55, 4])]
        self.assertTrue(math.isnan(out[0]))
        self.assertAlmostEqual(out[1], 2.5)
        self.assertAlmostEqual(out[2], 0)
        self.assertAlmostEqual(out[3], -7)
        self.assertTrue(math.isnan(out[4]))

    def test_reject_bad_association(self):
        s = sensor()
        s.process([(9.5, 0, 0), (10.5, 0, 0)], 0)
        self.assertTrue(math.isnan(s.process([(10, 0, 0)], 100_000_000)[0][6]))
        r = s.process([(9.5, 0, 0), (10.5, 0, 0)], 200_000_000)
        self.assertTrue(all(math.isnan(p[6]) for p in r))
        self.assertTrue(math.isnan(s.process([(0, 10, 0)], 300_000_000)[0][6]))
        s.process([], 400_000_000)
        self.assertTrue(math.isnan(s.process([(0, 10, 0)], 500_000_000)[0][6]))

    def test_time_discontinuities(self):
        s = sensor()
        for t in (0, 0, 2_000_000_000, 1_000_000_000, 1_000_000_005):
            self.assertTrue(math.isnan(s.process([(5, 0, 0)], t)[0][6]))

    def test_noise_and_seed(self):
        def series(seed):
            s = sensor(noise_std=.07, seed=seed)
            return [s.process([(10., 0, 0)], i * 100_000_000)[0][3] for i in range(12)]
        self.assertEqual(series(41), series(41))
        self.assertNotEqual(series(41), series(42))
        self.assertGreater(len(set(series(41))), 1)

    def test_validation(self):
        for bad in [{"rate": 0}, {"min_range": 3, "max_range": 2}, {"noise_std": -.1},
                    {"max_returns": 1.2}, {"velocity_limit": math.nan}, {"seed": True}]:
            with self.assertRaises(ValueError):
                sensor(**bad)

    def test_ros_adapter_contract(self):
        # 用轻量替身核对订阅、发布、帧与字节布局，不依赖 ROS 安装。
        class Field(NS):
            FLOAT32 = 7
        receive, sent = [], []
        def publisher(typ, topic, qos):
            self.assertEqual((topic, qos), ("/radar/front/detections", 5))
            return NS(publish=sent.append)
        def subscription(typ, topic, cb, qos):
            self.assertEqual((topic, qos), ("/radar/front/raw", "sensor_qos"))
            receive.append(cb)
        node = NS(create_subscription=subscription, create_publisher=publisher,
                  get_logger=lambda: NS(warning=lambda text: None))
        with patch.dict(sys.modules, {
                "rclpy.qos": NS(qos_profile_sensor_data="sensor_qos"),
                "sensor_msgs.msg": NS(PointCloud2=lambda: NS(header=NS()), PointField=Field)}):
            radar.attach(node, dict(topic="/radar/front", frame="front", noise_std=0.))
            receive[0](cloud([[(6., 0, 0)]]))
            receive[0](cloud([[]]))
        self.assertEqual(len(sent), 2)
        msg = sent[0]
        self.assertEqual(msg.header.frame_id, "front")
        self.assertEqual((msg.header.stamp.sec, msg.header.stamp.nanosec), (17, 5))
        self.assertEqual((msg.point_step, msg.row_step, msg.height, msg.width), (32, 32, 1, 1))
        self.assertFalse(msg.is_dense)
        self.assertFalse(msg.is_bigendian)
        self.assertEqual([f.name for f in msg.fields], list(radar.FIELDS))
        self.assertEqual([f.offset for f in msg.fields], list(range(0, 32, 4)))
        self.assertEqual(Struct("<8f").unpack(msg.data)[:6], (6, 0, 0, 6, 0, 0))
        self.assertEqual((sent[1].width, sent[1].row_step, len(sent[1].data)), (0, 0, 0))


if __name__ == "__main__":
    unittest.main()
