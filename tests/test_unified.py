"""跨平台集成验收。使用真实装配器，独立于原生模拟器。"""
import json
import math
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest.mock import patch

import run
import run_isaac
from fleet.assemble import ROOT, DEFAULT_SCENE, NAME, VEHICLES, SHOWCASE, build_world
from tools.keyboard import velocity
from tools.preview import parse, bounds
from tools.routes import geometry


class TestUnified(unittest.TestCase):
    def test_one_catalogue(self):
        maps={f.stem for f in (ROOT/'worlds').glob('*.sdf') if not f.name.startswith('demo_')}
        meta=json.loads((ROOT/'isaac/manifest.json').read_text('utf8'))
        self.assertEqual(len(maps),17)
        self.assertEqual(maps,set(meta['maps']))
        self.assertEqual(set(NAME),set(VEHICLES))
        self.assertEqual(set(VEHICLES),{'rover','car','quad','plane','sedan','offroad','humanoid','quadruped'})
        self.assertEqual({p.parent.name for p in (ROOT/'models').glob('*/model.sdf')},set(NAME.values()))
        for kind in (*VEHICLES,'map','dock','fleet'):
            self.assertEqual(run_isaac.options([kind]).world,DEFAULT_SCENE[kind])

    def test_unified_site_and_config(self):
        with tempfile.TemporaryDirectory() as tmp:
            for world,x in (('cave',0.),('qinglan',1500.)):
                args=['rover','--world',world,'--site','cave_spine','--config',str(ROOT/'config/multi.toml')]
                with patch('builtins.print'):
                    self.assertEqual(run.main([*args,'--generate-only',tmp]),0)
                usd=run_isaac.options(args)
                path,members=run_isaac.prepare(usd,Path(tmp))
                data=json.loads((Path(tmp)/'devices.json').read_text('utf8'))
                self.assertEqual(data['spawn'],[x,18.,.015,90.])
                self.assertEqual(members,[('rover',data['spawn'])])
                self.assertEqual(len(data['sensors']),6)
                self.assertIn('configured_rover.usda',path.read_text('utf8'))
                self.assertTrue((Path(tmp)/'sensors.rviz').is_file())
                self.assertIn('/rover/drive',(Path(tmp)/'bridge.yaml').read_text('utf8'))

    def test_parked_fleet(self):
        obstacles,_=geometry()
        with tempfile.TemporaryDirectory() as tmp:
            sdf,world,_=build_world('fleet',tmp)
            stage,members=run_isaac.prepare(run_isaac.options(['fleet']),Path(tmp))
            self.assertEqual(world,'qinglan')
            self.assertEqual(members,list(SHOWCASE))
            text=stage.read_text('utf8')
            self.assertEqual(text.count('over "Joints" (active = false)'),len(VEHICLES))
            doc=ET.parse(sdf)
            right=-math.inf
            for kind,(x,y,z,deg) in members:
                model=doc.find("world/model[@name='"+NAME[kind]+"']")
                self.assertEqual(model.findtext('static'),'true')
                self.assertFalse(model.findall('plugin')+model.findall('.//sensor'))
                self.assertEqual(deg,90.)
                self.assertIn(NAME[kind]+'.usda@',text)
                pose=list(map(float,model.findtext('pose').split()))
                for a,b in zip(pose,[x,y,z,0.,0.,math.radians(deg)]):
                    self.assertAlmostEqual(a,b,places=5)
                data=parse(ROOT/'models'/NAME[kind]/'model.sdf')
                # 朝向北，机体局部 Y 轴反向投影至世界 X 轴。
                boxes=[tuple(bounds(part)) for part in data['parts']+data['hulls']]
                self.assertGreater(x-max(b[1][1] for b in boxes),right)
                right=x-min(b[1][0] for b in boxes)
                self.assertGreater(min(o.distance(x,y,z) for o in obstacles if not o.floor),2.)

    def test_keyboard(self):
        self.assertEqual(velocity('j','rover',.3,1.),(0.,.6))
        self.assertEqual(velocity('l','rover',.3,1.),(0.,-.6))
        self.assertEqual(velocity('j','car',.3,3.),(0.,0.))
        self.assertEqual(velocity('a','car',.6,2.),(-.6,-.3))
        self.assertEqual(velocity(' ','rover',.3,1.),(0.,0.))
