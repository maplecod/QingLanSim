"""仅使用标准库对照两端实际导出物。原生 pxr 组合检查另见 tools/check_usd.py。"""
import json
from pathlib import Path
import math
import re
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from fleet.assemble import ROOT, NAME, VEHICLES, build_world, vehicle_model
from fleet.profiles import NEW
from isaac.export import ASSETS, STAGES, BASE, WORLDS, write_stage
from isaac.vehicles import quat, write_vehicle
from isaac.driving import feedback
from terrain.sites import catalogue,select


class Dual(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.meta=json.loads((BASE/'manifest.json').read_text(encoding='utf8'))

    def test_sites(self):
        data,table=catalogue()
        self.assertEqual(len(table),20)
        for name,(zone,pts) in table.items():
            scene,p=select('car',None,name)
            self.assertEqual(scene,'highlands')
            self.assertEqual(p[:2],pts[0][:2])
            self.assertEqual(select('car','qinglan',name)[1][0],p[0]+1500)
            self.assertEqual(select('quad',zone,name)[1][2],.24)
        with self.assertRaises(ValueError):select('car','course','cave_west')
        with self.assertRaises(ValueError):select('plane','cave','cave_spine')

    def test_all_usd_layer_links(self):
        files=list(BASE.rglob('*.usda'))
        self.assertGreaterEqual(len(files),45)
        for src in files:
            text=src.read_text(encoding='utf8')
            self.assertTrue(text.startswith('#usda 1.0\n'))
            self.assertIn('upAxis = "Z"',text)
            self.assertIn('metersPerUnit = 1',text)
            self.assertNotIn('\\',text)
            self.assertNotRegex(text,r'(?i)\b(?:NaN|Inf)\b')
            for left,right in ('{}','[]','()'):
                self.assertEqual(text.count(left),text.count(right),src)
            for target in re.findall('@([^@]+)@',text):
                self.assertFalse(Path(target).is_absolute())
                self.assertTrue((src.parent/target).resolve().is_file(),target)
            if src.parent==STAGES:
                self.assertIn('defaultPrim = "World"',text)

    def test_map_layers(self):
        for name,entry in self.meta['maps'].items():
            sdf=ET.parse(WORLDS/(name+'.sdf'))
            usd=(STAGES/(name+'.usda')).read_text('utf8')
            self.assertEqual(len(sdf.findall('world/model')),len(entry['tiles']))
            self.assertEqual(len(sdf.findall('world/model/link/collision')),entry['collisions'])
            self.assertEqual(re.findall('@../assets/map/(.+?)@',usd),entry['tiles'])
            for model in sdf.findall('world/model'):
                self.assertIn('def Xform "'+model.get('name')+'"',usd)
        for name in ['course','cave','highlands','qinglan']:
            s=ET.parse(WORLDS/(name+'.sdf'))
            for m in s.findall('world/model'):
                if m.get('name') in ('course','cave','ridge_road'):
                    self.assertAlmostEqual(float(m.findtext('pose').split()[0]),1500 if name=='qinglan' else 0)
        self.assertEqual(len(self.meta['maps']),17)
        self.assertEqual(set(self.meta['maps']),{p.stem for p in WORLDS.glob('*.sdf') if not p.stem.startswith('demo_')})

    def test_source_geometry(self):
        # 逐网格校验顶点、三角形数量、法向索引的替代处理和碰撞数量。
        for tile,stats in self.meta['assets'].items():
            text=(ASSETS/'map'/tile).read_text(encoding='utf8')
            self.assertEqual(text.count('bool physics:collisionEnabled = true'),stats['collisions'])
            triangles=0
            for group in text.split('def Mesh "')[1:]:
                mesh=group[:group.index('}')]
                n=mesh.split('point3f[] points = [')[1].split(']')[0].count('(')
                count=list(map(int,mesh.split('int[] faceVertexCounts = [')[1].split(']')[0].split(',')))
                indices=list(map(int,mesh.split('int[] faceVertexIndices = [')[1].split(']')[0].split(',')))
                self.assertEqual(set(count),{3})
                self.assertEqual(sum(count),len(indices))
                self.assertTrue(0<=min(indices)<=max(indices)<n)
                if 'physics:approximation' in mesh:
                    self.assertIn('physics:approximation = "none"',mesh)
                else:triangles+=len(count)
            self.assertEqual(triangles,stats['triangles'],tile)

    def test_cave_concave(self):
        single=(BASE/'Qinglan_Highlands.usda').read_text(encoding='utf8')
        self.assertNotIn('@',single)
        self.assertNotIn('</Tile/',single)
        self.assertIn('physics:approximation = "none"',single)
        self.assertEqual(single.count('bool physics:collisionEnabled = true'),self.meta['maps']['highlands']['collisions'])
        for key in ('cave','course','ridge_road'):
            self.assertIn(f'</World/Map/{key}/Looks/',single)
        self.assertEqual(ET.parse(WORLDS/'cave.sdf').findtext("world/model[@name='cave']/link/collision[@name='cave_surface']/geometry/mesh/uri"),'meshes/cave_surface.stl')

    def test_same_vehicles(self):
        for k in VEHICLES:
            with tempfile.TemporaryDirectory() as d:
                model=vehicle_model(k)
                file=write_vehicle(model,Path(d)/'generated.usda')
                self.assertEqual(file.read_bytes(),(ASSETS/(NAME[k]+'.usda')).read_bytes())

    def test_actual_cli(self):
        with tempfile.TemporaryDirectory(dir=ROOT) as d:
            folder=Path(d)
            for script,params in [('run.py',[]),('run_isaac.py',['--ros'])]:
                subprocess.run([sys.executable,'-B',str(ROOT/script),'car','--site','cave_spine',
                                '--generate-only',d,*params],check=True,capture_output=True,cwd=d)
            sdf=ET.parse(folder/'sim.sdf')
            x,y,z,r,p,a=map(float,sdf.findtext("world/model[@name='ql_car']/pose").split())
            self.assertEqual((x,y,z),(0,18,.015))
            self.assertAlmostEqual(a,math.pi/2)
            usd=(folder/'scene.usda').read_text(encoding='utf8')
            self.assertIn('(0, 18, 0.015)',usd)
            self.assertIn('highlands.usda@',usd)
            self.assertIn('configured_car.usda@',usd)
            self.assertTrue((folder/'configured_car.usda').exists())

    def test_odom(self):
        start=0.,(10.,2.,0.),quat(0,0,math.pi/2)
        now=.02,(10.,2.02,0.),start[2]
        vel,omega=feedback(start,now)
        self.assertAlmostEqual(vel[0],1.)
        self.assertAlmostEqual(vel[1],0.)
        self.assertAlmostEqual(omega[2],0.)
        flipped=tuple(-x for x in quat(0,0,math.pi/2+.02))
        self.assertAlmostEqual(feedback(start,(.02,start[1],flipped))[1][2],1.)
        self.assertEqual(feedback(now,start),((0.,)*3,(0.,)*3))

    def test_example_pose(self):
        for kind in NEW:
            demo='demo_'+kind+'_starter'
            self.assertEqual([m[0] for m in self.meta['demos'][demo]],[kind])
            self.assertIn(f'@../assets/{NAME[kind]}.usda@',(STAGES/(demo+'.usda')).read_text('utf8'))
        for label,members in self.meta['demos'].items():
            for k,pose in members:
                if label=='demo_dock_highlands' and k=='quad':continue
                scene=label.split('_')[-1]
                with tempfile.TemporaryDirectory() as d:
                    _,_,gz=build_world(k,d,scene)
                    for a,b in zip(pose,gz):self.assertAlmostEqual(a,b)

    def test_rtx_selection(self):
        from isaac.rtx import selected
        from fleet.sensors import load_config
        cfg=load_config(ROOT/'config/car.toml')
        specs={'ql_car':vehicle_model('car'),'ql_quad':vehicle_model('quad')}
        all_heads=selected(specs,cfg,['all'])
        self.assertEqual({h.name for h in all_heads},{'lidar_front','lidar_rear','radar_front','radar_rear','lidar_up','lidar_down'})
        self.assertEqual(len(selected(specs,cfg,['lidar_up'])),1)
        with self.assertRaises(ValueError):selected(specs,cfg,['typo'])

    def test_rtx_filter(self):
        try:import numpy as np
        except ImportError:self.skipTest('需要 NumPy')
        from isaac.rtx import selected,limit_points
        from fleet.sensors import load_config
        cfg=load_config(ROOT/'config/car.toml')
        head=selected({'ql_car':vehicle_model('car')},cfg,['lidar_front'])[0]
        pts=np.array([[1.,0.,0.],[.04,0.,0.],[100.,0.,0.],[-1.,0.,0.],[1.,0.,1.]])
        self.assertEqual(limit_points(head,pts).tolist(),[[[1.,0.,0.]]])
