"""地图接口的真实导出、坐标运算与模拟 ROS 回调。无需启动仿真器。"""
from contextlib import redirect_stdout,redirect_stderr
import io
import json
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch
from xml.etree import ElementTree as ET

import numpy as np

from qinglan_frames.catalog import load_spawn, offset, regions, to_local, to_map
from qinglan_frames.gazebo import GazeboFrames, RoverAlignment
from qinglan_frames.publisher import from_spawn, map_to_odom, rotate, quaternion_product
import run
import run_isaac

ROOT=Path(__file__).resolve().parents[1]


def pose_msg():
    return NS(header=NS(),pose=NS(position=NS(),orientation=NS()))


def transform_msg():
    return NS(header=NS(),transform=NS(translation=NS(),rotation=NS()))


def sample(t,x=0.,y=0.,z=.015,yaw=0.):
    stamp=NS(sec=t//10**9,nanosec=t%10**9)
    v=from_spawn((x,y,z,yaw))
    return NS(header=NS(stamp=stamp),pose=NS(pose=NS(position=NS(x=x,y=y,z=z),
              orientation=NS(x=v[3],y=v[4],z=v[5],w=v[6]))))


class MockNode:
    def __init__(self):
        self.sent={}
        self.sub={}
        self.depth={}

    def create_publisher(self,typ,topic,depth):
        self.sent[topic]=[]
        self.depth[topic]=depth
        return NS(publish=self.sent[topic].append)

    def create_subscription(self,typ,topic,callback,qos):
        self.sub[topic]=callback
        return callback


def frontend(scene,kinds,*,tf=True,fixed=False):
    node=MockNode()
    modules={'geometry_msgs.msg':NS(PoseStamped=pose_msg,TransformStamped=transform_msg),
             'nav_msgs.msg':NS(Odometry=object),'rclpy.qos':NS(qos_profile_sensor_data=object()),
             'tf2_msgs.msg':NS(TFMessage=NS),'rosgraph_msgs.msg':NS(Clock=object)}
    agents={k:dict(local=[0.,18.,.015,90.]) for k in kinds}
    with patch.dict(sys.modules,modules):
        GazeboFrames(node,dict(scene=scene,agents=agents,broadcast_tf=tf,fixed=fixed))
    return node


class MapInterface(unittest.TestCase):
    def test_all_regions_including_aliases(self):
        self.assertEqual(len(regions()),12)
        for scene,zone in regions().items():
            for point in (zone['lower_left'],zone['upper_right'],[zone['x'],zone['y']]):
                p=[*point,2.75,123.]
                self.assertEqual(to_map(scene,to_local(scene,p)),p)
                self.assertEqual(to_local('qinglan',p),p)
        for k in ('highlands','course','cave'):
            self.assertEqual(offset(k),(1500.,0.,0.))
            self.assertEqual(to_local(k,[1500,18,.015,90]),[0.,18.,.015,90.])
        for scene,p in [('qinglan',[1300,400,0,0]),('cave',[0,18,0,0]),
                        ('starter',[0,0,0,0]),('bench',[0,0,0,0]),('lab',[1,1,1,1]),
                        ('network',[0,0,0,0]),('qinglan',[0,0,math.nan,0])]:
            with self.assertRaises(ValueError):
                to_local(scene,p)

    def test_nonzero_odom_3d(self):
        # 既有非零里程计原点、又有滚转和偏航时，拼接 TF 仍回到同一位姿。
        raw=(12.,-8.,1.,math.sin(.3),0.,0.,math.cos(.3))
        world=from_spawn((1500.,18.,2.,90.))
        transform=map_to_odom(world,raw)
        reconstructed=np.add(transform[:3],rotate(transform[3:],raw[:3]))
        np.testing.assert_allclose(reconstructed,world[:3],atol=1.e-10)
        np.testing.assert_allclose(quaternion_product(transform[3:],raw[3:]),world[3:],atol=1.e-10)
        with self.assertRaises(ValueError):
            map_to_odom(world,(0,0,0,0,0,0,0))

    def test_per_vehicle_map_pose(self):
        for kind in ('car','quad','plane'):
            n=frontend('cave',(kind,))
            raw=sample(40_000_000,y=18,yaw=90)
            n.sub['/car/odom' if kind=='car' else f'/{kind}/sim_odom'](raw)
            topic='/'+kind+'/map_pose'
            self.assertEqual(n.depth[topic],5)
            result=n.sent[topic][0]
            self.assertIs(result.header.stamp,raw.header.stamp)
            self.assertEqual(result.header.frame_id,'map')
            self.assertEqual(vars(result.pose.position),dict(x=1500.,y=18.,z=.015))
            self.assertAlmostEqual(result.pose.orientation.z,math.sqrt(.5))
            tf=n.sent['/tf'][0].transforms
            self.assertEqual(tf[0].child_frame_id,'odom' if kind=='car' else 'world')
            self.assertAlmostEqual(tf[0].transform.translation.x,1500)
            if kind!='car':
                self.assertEqual(tf[1].child_frame_id,'ql_'+kind+'/base_link')
                self.assertEqual(tf[1].transform.translation.y,18.)

    def test_rover_truth_alignment_and_reset(self):
        n=frontend('cave',('rover',))
        n.sub['/rover/odom'](sample(10_000_000,z=0))
        n.sub['/rover/sim_odom'](sample(0,y=17.99,yaw=90))
        self.assertFalse(n.sent['/tf'])
        n.sub['/rover/sim_odom'](sample(20_000_000,y=18.01,yaw=90))
        tf=n.sent['/tf'][0].transforms[0]
        self.assertEqual(tf.header.stamp.nanosec,10_000_000)
        self.assertEqual(tf.child_frame_id,'odom')
        self.assertAlmostEqual(tf.transform.translation.x,1500)
        self.assertAlmostEqual(tf.transform.translation.y,18)
        self.assertAlmostEqual(tf.transform.rotation.z,math.sqrt(.5))
        n.sub['/rover/sim_odom'](sample(0,y=18,yaw=90))
        n.sub['/rover/odom'](sample(0,z=0))
        self.assertEqual(len(n.sent['/tf']),2)
        n=frontend('lab',('rover',),tf=False)
        self.assertNotIn('/rover/odom',n.sub)
        n.sub['/rover/sim_odom'](sample(20_000_000,20.,78.))
        self.assertFalse(n.sent['/tf'])
        self.assertEqual(n.sent['/rover/map_pose'][0].pose.position.x,-280.)

    def test_alignment_rejects_gap(self):
        hits=[]
        sync=RoverAlignment(lambda *r:hits.append(r))
        p=from_spawn((0,0,0,0))
        for k,t in [('truth',0),('odom',5_000_000),('truth',500_000_000)]:
            sync.push(k,sample(t).header.stamp,p)
        self.assertFalse(hits)

    def test_fixed_clock(self):
        n=frontend('cave',('car','quad'),fixed=True)
        for t in (0,1_000_000,20_000_000):
            n.sub['/clock'](NS(clock=sample(t).header.stamp))
        self.assertEqual(len(n.sent['/quad/map_pose']),2)
        self.assertEqual(n.sent['/car/map_pose'][0].pose.position.x,1500.)
        self.assertEqual(set(n.sub),{'/clock'})

    def test_cli_rejected(self):
        for args in ('car --spawn-map 1500 18 .015 90 --site cave_spine',
                     'rover --spawn-map 0 0 0 0 --world bench',
                     'map --spawn-map 0 0 0 0',
                     'plane --world lab --spawn-file config/spawn.toml'):
            for main in (run.main,run_isaac.options):
                with self.subTest(args=args),redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):
                    main(args.split())

    def test_real_exports(self):
        path=ROOT/'config/spawn.toml'
        with tempfile.TemporaryDirectory() as tmp:
            for kind in ('rover','car','quad','plane','dock'):
                scene,start=load_spawn(path,kind)
                dst=Path(tmp)/kind
                args=[kind,'--spawn-file',str(path),'--generate-only',str(dst)]
                with redirect_stdout(io.StringIO()):
                    self.assertEqual(run.main(args),0)
                data=json.loads((dst/'coordinates.json').read_text('utf8'))
                body='car' if kind=='dock' else kind
                self.assertEqual(data['agents'][body]['map'],start)
                _,members=run_isaac.prepare(run_isaac.options(args),dst)
                self.assertEqual(data['scene'],scene)
                for name,loc in members:
                    np.testing.assert_allclose(data['agents'][name]['local'],loc)
                sdf=ET.parse(dst/'sim.sdf')
                yaml=(dst/'bridge.yaml').read_text('utf8')
                for name,_ in members:
                    topic='/car/odom' if name=='car' else '/'+name+'/sim_odom'
                    self.assertIn(topic,yaml)
                    matches=[p for p in sdf.iter('plugin') if p.findtext('odom_topic')==topic]
                    self.assertEqual(len(matches),1)
                    self.assertEqual(matches[0].findtext('dimensions'),'3')
                self.assertNotIn('sim_odom', (ROOT/'worlds'/(scene+'.sdf')).read_text('utf8'))
