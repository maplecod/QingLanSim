"""验证 Isaac Sim 导出坐标、同帧 USD 位姿和 ROS 里程计。无需启动 Kit。"""
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np

from fleet.assemble import ROOT
from isaac.driving import Driver
from isaac.sensing import Sensors
import run_isaac as sim


def matrix(xyz, xyzw):
    quat=NS(GetImaginary=lambda:xyzw[:3],GetReal=lambda:xyzw[3])
    return NS(ExtractTranslation=lambda:xyz,
              ExtractRotationQuat=lambda:NS(GetNormalized=lambda:quat))


def mock_usd(get_matrix):
    return NS(UsdGeom=NS(XformCache=lambda:NS(GetLocalToWorldTransform=get_matrix)))


class TestIsaacCoordinates(unittest.TestCase):
    def test_map_spawn(self):
        options=sim.options(['rover','--world','cave','--spawn-map','1500','18','.015','90',
                             '--ros','--no-sensors','--no-map-tf'])
        self.assertTrue(options.no_map_tf and options.no_sensors)
        self.assertEqual(options.spawn,[0.,18.,.015,90.])
        with tempfile.TemporaryDirectory() as tmp:
            _,members=sim.prepare(options,Path(tmp))
            self.assertEqual(members,[('rover',options.spawn)])
        options=sim.options(['car','--spawn-map','1500','18','.015','90'])
        self.assertEqual(options.world,'qinglan')
        self.assertEqual(options.spawn,[1500.,18.,.015,90.])

    def test_export_dock(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            cfg=root/'sample.toml'
            cfg.write_text('[dock]\nworld="cave"\npose_map=[1500,18,0.015,90]\n',encoding='utf8')
            subprocess.run([sys.executable,'-B',str(ROOT/'run_isaac.py'),'dock','--spawn-file',str(cfg),
                            '--start','check','--ros','--no-map-tf','--generate-only',tmp],
                           cwd=tmp,capture_output=True,check=True)
            data=json.loads((root/'coordinates.json').read_text('utf8'))
            self.assertEqual(data['scene'],'cave')
            self.assertTrue(data['fixed'])
            self.assertFalse(data['broadcast_tf'])
            car,quad=(data['agents'][kind] for kind in ('car','quad'))
            self.assertEqual(car['map'],[1500.,18.,.015,90.])
            np.testing.assert_allclose(quad['local'],[0.,18.36,1.963,90.],atol=1e-8)
            np.testing.assert_allclose(quad['map'],[1500.,18.36,1.963,90.])
            self.assertEqual(quad['topic'],'/quad/map_pose')

    def test_aircraft_and_static_vehicle_use_link_world_pose(self):
        stage=NS(GetPrimAtPath=lambda path:path)
        dock=[('car',None),('quad',None)]
        self.assertEqual(sim.passive_bodies(stage,dock,Mock()),{'quad':'/World/ql_quad/base_link'})
        self.assertEqual(sim.passive_bodies(stage,[('rover',None)],Mock()),{})
        for members in (dock,[('plane',None)],[('quad',None)]):
            passive=sim.passive_bodies(stage,members,None)
            target=Mock()
            q=(0.,.5,0.,math.sqrt(.75))
            get=Mock(return_value=matrix((1.,2.,3.),q))
            stamp=NS(sec=2,nanosec=42)
            with patch.dict(sys.modules,pxr=mock_usd(get)):
                sim.publish_passive(target,passive,stamp)
            self.assertEqual(target.publish_world.call_count,len(members))
            for kind,_ in members:
                get.assert_any_call('/World/ql_'+kind+'/base_link')
                target.publish_world.assert_any_call(kind,stamp,(1.,2.,3.,*q))

    def test_driver_world_and_odom_use_same_sample(self):
        def odometry():
            return NS(header=NS(), pose=NS(pose=NS(position=NS(), orientation=NS())),
                      twist=NS(twist=NS(linear=NS(),angular=NS())))

        q=(0.,0.,math.sqrt(.5),math.sqrt(.5))
        for rover in (True,False):
            get=Mock(side_effect=[matrix((0.,18.,.015),q),matrix((0.,19.,.015),q)])
            modules={'pxr':mock_usd(get),'builtin_interfaces.msg':NS(Time=NS),
                     'nav_msgs.msg':NS(Odometry=odometry),'std_msgs.msg':NS(Float64=NS),
                     'tf2_msgs.msg':NS(TFMessage=NS),
                     'geometry_msgs.msg':NS(TransformStamped=lambda:NS(
                         header=NS(),transform=NS(translation=NS(),rotation=NS())))}
            driver=Driver.__new__(Driver)
            driver.rover=rover
            driver.kind="rover" if rover else "car"
            driver.body=driver.node=object()
            driver.origin=driver.prev=None
            driver.odom,driver.tf,driver.ctrl=Mock(),Mock(),Mock()
            driver.ctrl.sample.return_value=(0.,0.)
            driver.ctrl.feedback.return_value.outputs.return_value=(0.,0.,0.,0.)
            driver.act=[Mock() for _ in range(2 if rover else 4)]
            driver.targets=[]
            target=Mock()
            with patch.dict(sys.modules,modules):
                driver.tick(1.,map_publisher=target)
                driver.tick(1.02,map_publisher=target)
            self.assertEqual(get.call_count,2)
            kind,stamp,world,odom=target.publish_world.call_args.args
            self.assertEqual(kind,'rover' if rover else 'car')
            self.assertEqual(world,(0.,19.,.015,*q))
            raw=driver.odom.publish.call_args.args[0]
            self.assertIs(raw.header.stamp,stamp)
            p,r=raw.pose.pose.position,raw.pose.pose.orientation
            self.assertEqual((p.x,p.y,p.z,r.x,r.y,r.z,r.w),odom)
            np.testing.assert_allclose(odom,(1.,0.,0.,0.,0.,0.,1.),atol=1e-8)
            first = target.publish_world.call_args_list[0].args
            self.assertEqual(first[2],(0.,18.,.015,*q))
            np.testing.assert_allclose(first[3],(0.,0.,0.,0.,0.,0.,1.),atol=1e-8)

    def test_sensor_tf_only_extrinsics(self):
        sensor=NS(model='ql_quad',frame='test_lidar',kind='lidar')
        head=NS(models=['ql_quad'],vehicle=None,heads=[(sensor,'lidar',None,None)],
                stage=NS(GetPrimAtPath=lambda path:path),tf_pub=Mock())
        cache=NS(GetLocalToWorldTransform=lambda prim:np.eye(4))
        with patch.dict(sys.modules,{'tf2_msgs.msg':NS(TFMessage=NS)}), \
                patch('isaac.sensing._tf_matrix',side_effect=lambda p,c,m,s:(p,c)):
            Sensors._frames(head,cache,None)
        frames=head.tf_pub.publish.call_args.args[0].transforms
        self.assertEqual(frames,[('ql_quad/base_link','test_lidar')])
