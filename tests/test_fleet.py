"""在 Windows / Linux 离线核对交付物、地图、控制和 PX4 绑定。"""
from pathlib import Path
import json
import math
import os
import sys
import tempfile
import unittest
import subprocess
import xml.etree.ElementTree as ET
from unittest.mock import patch

from fleet.assemble import ROOT, NAME, DEFAULT_SCENE, build_world, vehicle_model
from fleet.controller import CHANNELS
from fleet.bridge import interfaces, bridge_yaml
from fleet.sensors import load_config
from tools.preview import parse, bounds
import run


def plugins(model, name):
    return model.findall("plugin[@name='gz::sim::systems::"+name+"']")


def path_for(kind):
    return ROOT/'models'/NAME[kind]/'model.sdf'


class TestAssembly(unittest.TestCase):
    def test_models(self):
        for k, name in NAME.items():
            m = ET.parse(path_for(k)).find('model')
            self.assertEqual(m.get('name'), name)
            self.assertEqual(m.findtext('static'), 'false')
            links = {p.get('name') for p in m.findall('link')}
            self.assertEqual(len(links),len(m.findall('link')))
            self.assertEqual(len(links),len(m.findall('joint'))+1)
            self.assertEqual({j.findtext('child') for j in m.findall('joint')}, links-{'base_link'})
            for j in m.findall('joint'):
                self.assertIn(j.findtext('parent'), links)
            for link in m.findall('link'):
                self.assertGreater(float(link.findtext('inertial/mass')),0)
                diag = [float(link.findtext('inertial/inertia/i'+a+a)) for a in 'xyz']
                self.assertGreater(min(diag),0.)
                self.assertLessEqual(2*max(diag),sum(diag)+1e-10)
                for tag in ('visual','collision','sensor'):
                    labels = [s.get('name') for s in link.findall(tag)]
                    self.assertEqual(len(labels),len(set(labels)))
            self.assertEqual(ET.parse(path_for(k).with_name('model.config')).findtext('sdf'),'model.sdf')
            self.assertFalse(m.findall('.//uri'))

    def test_shapes_and_clearance(self):
        for k, mass, bottom in [('car',40.4,0), ('quad',2.0643076923,-.23), ('plane',1.712,-.15)]:
            data = parse(path_for(k))
            self.assertAlmostEqual(data['mass'], mass)
            low = min(list(bounds(x))[2][0] for x in data['hulls'])
            self.assertAlmostEqual(low, bottom, places=5)
            w = ET.parse(ROOT/'worlds'/f'demo_{k}.sdf').find('world')
            z = float(w.findtext("model[@name='"+NAME[k]+"']/pose").split()[2])
            height = 0. if k == 'car' else 2*float(w.findtext("model[@name='ql_contact_surface']/pose").split()[2])
            self.assertTrue(.005 < z+low-height < .025)

    def test_maps_and_meshes(self):
        for file in (ROOT/'worlds').glob('*.sdf'):
            w = ET.parse(file).find('world')
            self.assertIsNotNone(w)
            for uri in w.iter('uri'):
                asset = Path(uri.text)
                self.assertFalse(asset.is_absolute())
                self.assertGreater((file.parent/asset).stat().st_size,0)
        for k,name in NAME.items():
            w = ET.parse(ROOT/'worlds'/f'demo_{k}.sdf').find('world')
            self.assertEqual(w.get('name'), DEFAULT_SCENE[k])
            self.assertEqual(len(w.findall(f"model[@name='{name}']")),1)
            for s in ('Physics','Imu','AirPressure','Magnetometer','NavSat','Sensors'):
                self.assertEqual(len(plugins(w,s)),1)

    def test_source_matches_exports(self):
        for kind,name in NAME.items():
            expected = ET.canonicalize(ET.tostring(vehicle_model(kind)),strip_text=True)
            actual = ET.parse(path_for(kind)).find('model')
            demo = ET.parse(ROOT/'worlds'/f'demo_{kind}.sdf').find(f"world/model[@name='{name}']")
            demo.remove(demo.find('pose'))
            for copy in (actual,demo):
                self.assertTrue(expected == ET.canonicalize(ET.tostring(copy),strip_text=True), '请运行 workspace.py build')

    def test_car_plugins(self):
        m = vehicle_model('car')
        for name in ('AckermannSteering','DiffDrive'):
            self.assertFalse(plugins(m,name))
        devices = plugins(m,'JointPositionController') + plugins(m,'JointController')
        self.assertEqual([p.findtext('joint_name') for p in devices], list(CHANNELS))
        cfg = load_config(ROOT/'config/car.toml')
        channels, outputs = interfaces(cfg)
        self.assertEqual({s['gz_topic_name'] for s in channels if s['direction']=='ROS_TO_GZ'},
                         {p.findtext('topic') for p in devices})
        self.assertEqual((ROOT/'config/bridge.yaml').read_text('utf8'),bridge_yaml(channels))
        self.assertEqual(json.loads((ROOT/'config/devices.json').read_text('utf8')),dict(cfg,outputs=outputs))
        imu=m.find("link[@name='base_link']/sensor[@name='body_imu']")
        self.assertEqual(imu.get('type'),'imu')
        self.assertEqual(imu.findtext('topic'),'/car/imu')
        self.assertEqual(imu.findtext('gz_frame_id'),'base_link')
        self.assertEqual(float(imu.findtext('update_rate')),100)
        self.assertEqual(len(m.findall('.//sensor')),len(cfg['sensors'])+1)

    def test_flight_channels(self):
        for k,turning in [('quad',['ccw','ccw','cw','cw']),('plane',['cw'])]:
            m = vehicle_model(k)
            motors = plugins(m,'MulticopterMotorModel')
            self.assertEqual([x.findtext('turningDirection') for x in motors],turning)
            for i,p in enumerate(motors):
                self.assertEqual(int(p.findtext('motorNumber')), i)
                self.assertEqual(p.findtext('commandSubTopic'),'command/motor_speed')
                self.assertEqual(m.findtext("joint[@name='"+p.findtext('jointName')+"']/child"),p.findtext('linkName'))
            for typ in ('imu','air_pressure','navsat','magnetometer'):
                s = m.find(f"link[@name='base_link']/sensor[@name='{typ}_sensor']")
                self.assertEqual(s.get('type'),typ)
                self.assertIsNone(s.find('topic'))
        quad = vehicle_model('quad')
        for i,sign in enumerate(((1,-1),(-1,1),(1,1),(-1,-1))):
            x,y = map(float,quad.findtext(f"link[@name='rotor_{i}']/pose").split()[:2])
            self.assertEqual((x,y),tuple(a*.174 for a in sign))
        plane = vehicle_model('plane')
        self.assertIsNotNone(plane.find("link[@name='airspeed_link']/sensor[@type='air_speed']"))
        joints = {j.get('name'):j.findtext('child') for j in plane.findall('joint')}
        servos = [p for p in plugins(plane,'JointPositionController') if p.find('sub_topic') is not None]
        self.assertEqual([p.findtext('sub_topic') for p in servos],[f'servo_{i}' for i in range(6)])
        self.assertEqual([joints[p.findtext('joint_name')] for p in servos],
                         ['left_elevon','right_elevon','elevator','rudder','left_flap','right_flap'])
        self.assertEqual({p.findtext('control_joint_name') for p in plugins(plane,'LiftDrag')},
                         {p.findtext('joint_name') for p in servos})
        self.assertAlmostEqual(float(plane.findtext("link[@name='rotor_puller']/pose").split()[4]), math.pi/2)

    def test_px4_binding(self):
        for kind,frame in [('quad','4001'),('plane','4003')]:
            base = dict(PX4_SIM_MODEL='gz_other',PX4_GZ_MODEL='other',PX4_GZ_MODEL_POSE='0,0,0',GZ_PARTITION='abc')
            env = run.px4_env(base,kind,'qinglan')
            self.assertFalse(set(base).difference({'GZ_PARTITION'}) & set(env))
            self.assertEqual(env['GZ_PARTITION'],'abc')
            self.assertEqual(env['PX4_SYS_AUTOSTART'],frame)
            self.assertEqual(env['PX4_GZ_MODEL_NAME'],NAME[kind])
            self.assertEqual(env['PX4_GZ_WORLD'],'qinglan')
            self.assertEqual(env['PX4_GZ_STANDALONE'],'1')
            self.assertEqual(env['PX4_SIMULATOR'],'gz')

    def test_runtime_assembly(self):
        for k,xy in [('car',(-280,78)), ('quad',(-876,72)), ('plane',(-1080,-600))]:
            with tempfile.TemporaryDirectory() as out:
                dest,world,spawn = build_world(k,out,'qinglan')
                self.assertEqual(world,'qinglan')
                self.assertEqual(tuple(spawn[:2]),xy)
                for uri in ET.parse(dest).iter('uri'):
                    self.assertTrue(Path(uri.text).is_file())

    def test_alternate_config(self):
        with tempfile.TemporaryDirectory() as folder:
            f = Path(folder)/'custom.toml'
            f.write_text('[[sensors]]\nkind="lidar"\nname="aft"\nxyz=[0,0,1]\nrpy_deg=[0,0,180]\n')
            dest,_,_ = build_world('car',folder,config=f,pose=[10,21,.02,-90])
            m = ET.parse(dest).find("world/model[@name='ql_car']")
            self.assertEqual([s.get('name') for s in m.findall('.//sensor')],['aft','body_imu'])
            self.assertEqual(m.findtext("link/sensor[@name='body_imu']/topic"),'/car/imu')
            self.assertAlmostEqual(float(m.findtext('pose').split()[-1]),-math.pi/2)
            self.assertIn('/car/aft/scan',dest.with_name('bridge.yaml').read_text('utf8'))

    def test_cli(self):
        for k,name in NAME.items():
            with tempfile.TemporaryDirectory() as out:
                result = subprocess.run([sys.executable,'-B',str(ROOT/'run.py'),k,'--generate-only',out],
                                        cwd=out,capture_output=True,env=dict(os.environ,PYTHONUTF8='1'))
                self.assertEqual(result.returncode,0,result.stderr.decode('utf8'))
                self.assertTrue((Path(out)/name/'model.sdf').is_file())
                self.assertIsNotNone(ET.parse(Path(out)/'sim.sdf').find(f"world/model[@name='{name}']"))

    def test_px4_probe(self):
        req = ['/world/lab/model/ql_plane/link/base_link/sensor/'+n for n in
               ('imu_sensor/imu','navsat_sensor/navsat','air_pressure_sensor/air_pressure')]
        with patch('run.subprocess.run') as topics, patch('run.subprocess.Popen') as proc:
            topics.return_value.stdout = '\n'.join(req)
            proc.poll.return_value = None
            run.wait_sensors(proc,{},'ql_plane','lab',1)
            self.assertTrue(topics.called)
