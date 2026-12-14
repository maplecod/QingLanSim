"""双雷达兼容输出离线回归，使用投影模型和轻量消息替身。"""
from math import inf, nan, pi, hypot, isfinite
from types import SimpleNamespace as NS
from unittest import TestCase
from fleet import scan_merge as sm
from fleet.sensors import validate


def config():
    return validate({'sensors':[
        dict(kind='lidar',name='lidar_front',xyz=[.872,.331,.51],rpy_deg=[0,0,45],
             topic='/car/lidar/front',horizontal_fov_deg=270,horizontal_samples=541),
        dict(kind='lidar',name='lidar_rear',xyz=[-.152,-.331,.51],rpy_deg=[0,0,-135],
             topic='/car/lidar/rear',horizontal_fov_deg=270,horizontal_samples=541)
    ]})


def scan(angle,*ranges):
    return NS(angle_min=angle,angle_increment=pi/360,range_min=.12,range_max=30.,
              ranges=ranges,header=NS(stamp=NS(sec=2,nanosec=42)))


class MergeTest(TestCase):
    def test_gate(self):
        cfg=config()
        self.assertTrue(sm.merge_enabled(cfg))
        self.assertEqual(sm.origin(cfg),(.36,0.,.51))
        cfg['sensors'].reverse()
        self.assertTrue(sm.merge_enabled(cfg))
        self.assertIsNone(sm.attach(None,{'sensors':[]}))
        for changes in (dict(name='lidar_top'),dict(topic='/car/lidar/top'),
                        dict(topic='/car/lidar/top/extra'),dict(enabled=False),
                        dict(frame='lidar_top'),dict(rate=15),dict(rpy=[.01,0,0]),
                        dict(xyz=[-.152,-.331,.6]),dict(vertical_samples=4)):
            cfg=config()
            cfg['sensors'][1].update(changes)
            self.assertFalse(sm.merge_enabled(cfg),changes)
        cfg=config()
        cfg['sensors'].append(dict(name='lidar_top',topic='/custom'))
        self.assertFalse(sm.merge_enabled(cfg))

    def test_extrinsics_and_empty_bins(self):
        bins,points,limit=sm.project(config(),[scan(-pi/4,1.),scan(-pi/4,1.)])
        self.assertEqual(len(bins),720)
        self.assertEqual(sum(map(isfinite,bins)),2)
        self.assertEqual(len(points),2)
        self.assertAlmostEqual(limit,30+hypot(.512,.331))
        for (x,y,z),sign in zip(points,(1,-1)):
            self.assertAlmostEqual(x,sign*1.512)
            self.assertAlmostEqual(y,sign*.331)
            self.assertEqual(z,0.)
        self.assertAlmostEqual(min(bins),hypot(1.512,.331))
        self.assertEqual(bins[360],inf)

    def test_nearest_and_no_interpolation(self):
        cfg=config()
        for s in cfg['sensors']:
            s['xyz']=[.36,0.,.51]
        bins,points,_=sm.project(cfg,[scan(-pi/4,3.,nan,inf,31.,-inf,.01),scan(3*pi/4,2.)])
        self.assertEqual(bins[360],2.)
        self.assertEqual(sum(map(isfinite,bins)),1)
        self.assertEqual(len(points),2)
        bins,points,_=sm.project(cfg,[scan(3*pi/4,4.),scan(-pi/4,1.)])
        self.assertAlmostEqual(bins[0],1.)
        self.assertEqual(len(points),2)

    def test_exact_time_and_reset(self):
        q=sm.ExactPair()
        self.assertIsNone(q.push(0,1,'a1'))
        self.assertIsNone(q.push(0,2,'a2'))
        self.assertEqual(q.push(1,1,'b1'),('a1','b1'))
        self.assertIsNone(q.push(1,1,'duplicate'))
        self.assertIsNone(q.push(1,3,'b3'))
        self.assertEqual(q.push(0,3,'a3'),('a3','b3'))
        self.assertIsNone(q.push(1,5,'b5'))
        self.assertIsNone(q.push(0,0,'reset'))
        self.assertIsNone(q.push(0,5,'fresh'))
        self.assertEqual(q.push(1,5,'new'),('fresh','new'))
        for t in range(6,100):
            self.assertIsNone(q.push(0,t,t))
        self.assertLessEqual(len(q.buffers[0]),4)
        self.assertIsNone(q.push(1,90,90))

    def test_ros_output_layout(self):
        # 在不依赖 ROS 安装的条件下走完整的配对、投影和消息打包流程。
        scans,clouds=[],[]
        node=sm.ScanMerger.__new__(sm.ScanMerger)
        node.cfg=config()
        node.period=.1
        node.sync=sm.ExactPair()
        node.scan_type=lambda:NS(header=NS())
        node.cloud_type=NS
        node.fields=[]
        node.scan_pub=NS(publish=scans.append)
        node.cloud_pub=NS(publish=clouds.append)
        node.receive(1,scan(-pi/4,1.))
        self.assertFalse(scans or clouds)
        node.receive(0,scan(-pi/4,1.))
        self.assertEqual(len(scans[0].ranges),720)
        self.assertEqual(clouds[0].header.frame_id,'lidar_top')
        self.assertEqual(clouds[0].header.stamp.nanosec,42)
        self.assertEqual(clouds[0].width,2)
        self.assertEqual(len(clouds[0].data),24)
        self.assertAlmostEqual(sm.XYZ.unpack_from(clouds[0].data)[0],1.512,places=6)
