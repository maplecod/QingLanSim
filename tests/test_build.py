"""不依赖 ROS 的配置、世界、运动学约定与标定数据检查。"""
from copy import deepcopy
import runpy
import xml.etree.ElementTree as ET
from pathlib import Path
import tomllib,json,math,os,subprocess,sys,tempfile,struct,unittest
from types import SimpleNamespace as NS
from unittest.mock import patch
import numpy as np
from qinglan_rover.build import interfaces,generate,world_file
from qinglan_rover.configure import load_config,validate,model
from qinglan_rover.node import project,static_transforms,Command
from qinglan_rover.monitor import center_depth,on_axis,inspect_message,TARGETS
from qinglan_rover.radar import RadarModel,FIELDS,RECORD

ROOT=Path(__file__).resolve().parents[1]
WORLDS={'aerial','airport','alpine','bench','canal','cave','course','fields','freight',
        'highlands','lab','plant','qinglan','skyline','starter','town','woodland'}
CF=ROOT/'config/rover.toml'
EXAMPLE=ROOT/'ros2/example'
DEFAULT=load_config(CF)

class ConfigTest(unittest.TestCase):
    def test_default_topic_map(self):
        b,out=interfaces(DEFAULT)
        self.assertEqual((len(b),len(out)),(12,13))
        self.assertIn('/rover/imu',[o['topic'] for o in out])
        alltopics=[o['topic'] for o in out]
        self.assertTrue(set(TARGETS)<=set(alltopics))
        self.assertEqual(len({r['ros_topic_name'] for r in b}),len(b))
        self.assertEqual(sum(r['direction']=='ROS_TO_GZ' for r in b),1)
        self.assertFalse(any(r['gz_topic_name'].endswith('depth/camera_front/points') for r in b))
        self.assertEqual([s['name'] for s in DEFAULT['sensors']],['lidar_top','radar_front','radar_rear','camera_front'])
    def test_multi(self):
        m=load_config(ROOT/'config/multi.toml')
        self.assertEqual(len(m['sensors']),6)
        b,rows=interfaces(m)
        self.assertEqual(len(rows),18)
        self.assertIn('/rover/imu',[r['topic'] for r in rows])
        self.assertNotIn('/rover/lidar/top/scan',[r['topic'] for r in rows])
        self.assertIn('/rover/lidar/left/scan',[r['topic'] for r in rows])
        self.assertEqual(len(list(static_transforms(m['sensors']))),8)
        self.assertEqual(len(model(m).findall('.//sensor')),7)
    def test_disabled_moved_added(self):
        data=tomllib.loads(CF.read_text(encoding='utf8'))
        data['sensors'][0]['enabled']=False
        s=deepcopy(data['sensors'][1]);s.update(name='left',xyz=[0,.33,.30],rpy_deg=[0,0,90],topic='/custom/side')
        data['sensors'].append(s);cfg=validate(data)
        m=model(cfg);q=m.find(".//sensor[@name='left']")
        self.assertIsNone(m.find(".//sensor[@name='lidar_top']"))
        self.assertTrue(np.allclose(list(map(float,q.findtext('pose').split())),[0,.33,.3,0,0,math.pi/2]))
        self.assertIn('/custom/side/detections',[a['topic'] for a in interfaces(cfg)[1]])
        self.assertIsNotNone(m.find(".//visual[@name='mount_left_face']"))
    def test_rejections(self):
        raw=tomllib.loads(CF.read_text(encoding='utf-8'))
        for edits in [dict(name='radar_rear'),dict(topic='/rover/radar/rear'),dict(rate=0),
                      dict(xyz=[0,1]),dict(name='base_link'),dict(topic='invalid'),
                      dict(vertical_samples=5),dict(kind='test'),dict(max_range=.001),
                      dict(xyz=[1,0,math.inf]),dict(enabled='no'),dict(unknown=True),
                      dict(name='body_imu')]:
            c=deepcopy(raw);c['sensors'][0].update(edits)
            with self.subTest(edits=edits):
                with self.assertRaises(ValueError):validate(c)
    def test_no_sensors(self):
        c=validate({});m=model(c)
        imu=m.find(".//sensor[@name='body_imu']")
        self.assertEqual([s.get('name') for s in m.findall('.//sensor')],['body_imu'])
        self.assertEqual(imu.findtext('topic'),'/rover/imu')
        self.assertEqual(imu.findtext('gz_frame_id'),'base_link')
        self.assertEqual(float(imu.findtext('update_rate')),100)
        self.assertEqual(len(interfaces(c)[1]),3)
    def test_plugin_body(self):
        m=model(DEFAULT);body=m.find("link[@name='base_link']")
        self.assertEqual(len(m.findall('joint')),2)
        self.assertEqual(len(m.findall('.//collision')),7)
        self.assertAlmostEqual(sum(float(e.text) for e in m.findall('.//mass')),15.)
        for link in m.findall('link'):
            diag=[float(link.findtext('inertial/inertia/i'+a+a)) for a in 'xyz']
            self.assertTrue(min(diag)>0 and 2*max(diag)<sum(diag))
        for side,d in [('left',1),('right',-1)]:
            wheel=m.find(f"link[@name='{side}_wheel']")
            self.assertTrue(np.allclose(list(map(float,wheel.findtext('pose').split()))[:3],[0,d*.239,.11]))
            self.assertEqual(m.findtext('plugin/'+side+'_joint'),side+'_wheel_joint')
        self.assertEqual(len(body.findall('sensor')),5)
        imu=body.find("sensor[@name='body_imu']")
        self.assertEqual(imu.get('type'),'imu')
        self.assertEqual(imu.findtext('topic'),'/rover/imu')
        self.assertEqual(imu.findtext('gz_frame_id'),'base_link')
        self.assertEqual(m.findtext('plugin/topic'),'/rover/drive')
    def test_pose_scan_tf(self):
        m=model(DEFAULT)
        for spec in DEFAULT['sensors']:
            q=m.find(".//sensor[@name='"+spec['name']+"']")
            self.assertTrue(np.allclose(list(map(float,q.findtext('pose').split())),spec['xyz']+spec['rpy']))
            self.assertEqual(q.findtext('gz_frame_id'),spec.get('optical',spec['frame']))
        h=m.find(".//sensor[@name='lidar_top']/lidar/scan/horizontal")
        angles=np.linspace(float(h.findtext('min_angle')),float(h.findtext('max_angle')),int(h.findtext('samples')))
        self.assertAlmostEqual(angles[len(angles)//2],0)
        self.assertAlmostEqual(angles[1]-angles[0],2*math.pi/720)
        rot=list(static_transforms(DEFAULT['sensors']))[-1][-1]
        self.assertTrue(np.allclose(rot,[-.5,.5,-.5,.5]))
    @patch.dict(os.environ,QINGLAN_WORLDS_DIR='')
    def test_all_worlds(self):
        worlds={p.stem:p for p in (ROOT/'worlds').glob('*.sdf') if not p.stem.startswith('demo_')}
        self.assertEqual(set(worlds),WORLDS)
        with tempfile.TemporaryDirectory() as d:
            for name,f in worlds.items():
                self.assertEqual(world_file(name),f.resolve())
                manifest=generate(CF,name,d,portable=True)
                sim=ET.parse(Path(d)/'sim.sdf')
                self.assertEqual(len(sim.findall(".//model[@name='qinglan_rover']")),1)
                for uri in sim.findall('.//uri'):self.assertTrue(Path(uri.text).is_file())
                self.assertEqual(sim.find('world').get('name'),manifest['world'])
                self.assertEqual(len(sim.findall('.//sensor')),5)
                self.assertEqual(len([p for p in sim.findall('world/plugin') if p.get('name').endswith('::Sensors')]),1)
                if name in ('highlands','course','cave'):
                    expected=[0,18,.015,90] if name=='cave' else [-205,-188,.015,0]
                    self.assertEqual(manifest['spawn'],expected)
                    pose=sim.findtext("world/model[@name='qinglan_rover']/pose")
                    self.assertTrue(np.allclose(list(map(float,pose.split())),[*expected[:3],0,0,math.radians(expected[3])]))

    def test_ros_package_resources(self):
        # 仅读取安装清单，无需导入 ROS 2 或运行安装命令。
        result={}
        with patch.dict(sys.modules,setuptools=NS(setup=lambda **fields:result.update(fields))):
            runpy.run_path(str(ROOT/'setup.py'))
        self.assertEqual(set(result['packages']),{'qinglan_rover','qinglan_frames','qinglan_io'})
        dirs=dict(result['data_files'])
        share='share/qinglan_rover'
        self.assertEqual(dirs['share/ament_index/resource_index/packages'],['ros2/resource/qinglan_rover'])
        self.assertEqual(dirs[share],['package.xml'])
        self.assertEqual(dirs[share+'/launch'],['ros2/launch/sim.launch.py'])
        self.assertEqual(set(dirs[share+'/ros2/example']),{'ros2/example/'+name for name in
                         ('sim.sdf','bridge.yaml','devices.json','sensors.rviz')})
        self.assertEqual(dirs[share+'/docs'],['docs/ROVER.md'])
        self.assertEqual(dirs[share+'/docs/images'],['docs/images/Rover_View.jpg'])
        self.assertEqual(dirs[share+'/docs/previews'],['docs/previews/Rover_3D.html'])
        self.assertEqual(dirs[share+'/maps'],['maps/zones.json'])
        self.assertEqual(set(dirs[share+'/config']),{'config/rover.toml','config/multi.toml',
                         'config/rover32.toml','config/dual16.toml','config/spawn.toml'})
        self.assertEqual(dirs[share+'/terrain'],['terrain/sites.json'])
        self.assertEqual(set(dirs[share+'/worlds']),{'worlds/'+name+'.sdf' for name in WORLDS})
        for folder,names in dirs.items():
            for name in names:
                self.assertTrue((ROOT/name).is_file(),name)
                if folder.startswith(share) and folder!=share+'/launch':
                    self.assertEqual(Path(folder)/Path(name).name,Path(share)/name)
        refs={('worlds/'+u.text.strip()) for src in dirs[share+'/worlds']
              for u in ET.parse(ROOT/src).iter('uri')}
        self.assertEqual(set(dirs[share+'/worlds/meshes']),refs)
        self.assertIn('run_rover = qinglan_rover.app:main',result['entry_points']['console_scripts'])

    def test_installed_worlds(self):
        with tempfile.TemporaryDirectory() as d:
            package=Path(d)/'share/qinglan_rover'
            local=package/'worlds'
            local.mkdir(parents=True)
            for name in ('bench','cave'):
                (local/(name+'.sdf')).write_bytes((ROOT/('worlds/'+name+'.sdf')).read_bytes())
            external=Path(d)/'maps/worlds'
            external.mkdir(parents=True)
            for name in ('bench','course','cave','highlands','demo_car'):
                (external/(name+'.sdf')).write_text('<sdf><world name="custom"/></sdf>',encoding='utf8')
            with patch('qinglan_rover.build.package_root',return_value=package), patch.dict(os.environ,QINGLAN_WORLDS_DIR=''):
                self.assertEqual(world_file('bench'),(local/'bench.sdf').resolve())
                self.assertEqual(world_file('cave'),(local/'cave.sdf').resolve())
                self.assertEqual(world_file(external/'bench.sdf'),(external/'bench.sdf').resolve())
                with self.assertRaisesRegex(ValueError,'QINGLAN_WORLDS_DIR'):
                    world_file('course')
                os.environ['QINGLAN_WORLDS_DIR']=str(external)
                self.assertEqual(world_file('bench'),(local/'bench.sdf').resolve())
                self.assertEqual(world_file('cave'),(external/'cave.sdf').resolve())
                self.assertEqual(world_file('course.sdf'),(external/'course.sdf').resolve())
                with self.assertRaisesRegex(ValueError,'demo_'):
                    world_file('demo_car')
                for name in ('course','highlands','cave'):
                    expected=[0,18,.015,90] if name=='cave' else [-205,-188,.015,0]
                    self.assertEqual(generate(CF,name,d,portable=True)['spawn'],expected)
                metadata=external.parent/'terrain/sites.json'
                metadata.parent.mkdir()
                metadata.write_text(json.dumps({'cave':{'spawn':[4,5,.02,45]}}),encoding='utf8')
                self.assertEqual(generate(CF,'cave',d,portable=True)['spawn'],[4,5,.02,45])
                self.assertEqual(generate(CF,'cave',d,[1,2,3,4],portable=True)['spawn'],[1,2,3,4])

    def test_default_snapshots(self):
        with tempfile.TemporaryDirectory() as d:
            generate(CF,'bench',d)
            for f in ('sim.sdf','bridge.yaml','devices.json','sensors.rviz'):
                self.assertEqual((Path(d)/f).read_text(encoding='utf8'),(EXAMPLE/f).read_text(encoding='utf8'))
            for f in ('model.sdf','model.config'):
                self.assertEqual((Path(d)/'model'/f).read_text(encoding='utf8'),
                                 (ROOT/'models/qinglan_rover'/f).read_text(encoding='utf8'))
            preview=Path(d)/'view.html'
            subprocess.run([sys.executable,'-B',ROOT/'tools/rover_preview.py',Path(d)/'model/model.sdf','-o',preview],
                           stdout=subprocess.DEVNULL,check=True)
            self.assertEqual(preview.read_text(encoding='utf8'),(ROOT/'docs/previews/Rover_3D.html').read_text(encoding='utf8'))

    def test_command_timeout(self):
        c=Command(DEFAULT['vehicle']);self.assertEqual(c.sample(9),(0,0))
        c.update(NS(linear=NS(x=2.6),angular=NS(z=-3.5)),10)
        self.assertEqual(c.sample(10.,1.), (0.,0.))
        v,w=c.sample(10.04,1.04)
        self.assertAlmostEqual(v,.06)
        self.assertLess(w,0)
        self.assertLessEqual(abs(w*v),3.)
        self.assertEqual(c.sample(10.51,1.04),(0,0))
        c.update(NS(linear=NS(x=math.nan),angular=NS(z=1.)),20)
        self.assertEqual(c.sample(20.1),(0,0))

class DataTest(unittest.TestCase):
    def test_depth(self):
        for endian in ['<','>']:
            for enc,kind,factor in [('32FC1','f',1),('16UC1','H',1000)]:
                raw=b''.join(struct.pack(endian+'3'+kind,1*factor,2*factor,0)+b'__' for i in range(3))
                im=NS(width=3,height=3,encoding=enc,is_bigendian=endian=='>',step=len(raw)//3,data=raw)
                intr=NS(width=3,height=3,k=[2.,0,1.,0,2.,1.,0,0,1])
                cloud=project(im,intr,.1,5)
                self.assertEqual(center_depth(im),2)
                self.assertTrue(np.allclose(cloud[0,0],[-.5,-.5,1]))
                self.assertTrue(np.allclose(cloud[1,1],[0,0,2]))
                self.assertTrue(np.isnan(cloud[2,2]).all())
                self.assertEqual(cloud.dtype,np.dtype('<f4'))
    def test_depth_rejects(self):
        info=NS(width=1,height=1,k=[1,0,0,0,1,0,0,0,1])
        im=NS(width=1,height=1,encoding='32FC1',is_bigendian=False,step=4,data=b'xx')
        with self.assertRaises(ValueError):project(im,info,.1,1)
    def test_geometry_reference(self):
        # 直接读取标定场挡板碰撞面，独立推算静止车辆的中轴距离。
        sim=ET.parse(EXAMPLE/'sim.sdf')
        for s in DEFAULT['sensors']:
            x,_,z=s['xyz'];pitch,yaw=s['rpy'][1:];front=math.cos(yaw)>0
            name='front_board' if front else 'back_board'
            ob=sim.find(".//collision[@name='collision_"+name+"']")
            length,_,height=map(float,ob.findtext('geometry/box/size').split())
            gap=abs(float(ob.findtext('pose').split()[0])-x)-length*.5
            axial=gap/math.cos(pitch)
            self.assertTrue(0<z-axial*math.sin(pitch)<height)
            suffix={'lidar':'/scan','depth':'/depth_image','mmwave':'/detections'}[s['kind']]
            expected,eps=TARGETS[s['topic']+suffix]
            self.assertLess(abs(axial-expected),.005)
            if s['kind']=='mmwave':
                records=RadarModel(s).process([(axial,0,0)],1)
                cloud=NS(width=1,height=1,fields=[NS(name=f,offset=i*4) for i,f in enumerate(FIELDS)],
                    is_bigendian=False,point_step=32,row_step=32,data=RECORD.pack(*records[0]),
                    header=NS(stamp=NS(sec=0,nanosec=1),frame_id=s['frame']))
                self.assertLess(abs(on_axis(cloud)-expected),eps)
                row=next(t for t in interfaces(DEFAULT)[1] if t['topic']==s['topic']+suffix)
                self.assertEqual(inspect_message(row,cloud)[0],1)
if __name__=='__main__':unittest.main()
