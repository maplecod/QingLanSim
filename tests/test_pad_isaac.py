"""核验静态验码场景的两端坐标、物理开关和相机流，无需加载仿真器。"""
from contextlib import redirect_stderr
import io
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from fleet.assemble import ROOT, build_world, vehicle_model
from isaac.export import ASSETS, write_stage
from isaac.sensing import devices
import run_isaac as isaac


class LandingCheck(unittest.TestCase):
    def test_view_matches_gazebo(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            origin = [20., 78., .015, 90.]
            for distance in (.1, .32, 1., 6., 15.):
                with self.subTest(distance=distance):
                    args = ['dock', '--start', 'check', '--ros', '--spawn', *map(str, origin)]
                    if distance != 1.:
                        args += ['--pad-distance', str(distance)]
                    options = isaac.options(args)
                    stage, members = isaac.prepare(options, folder)
                    text = stage.read_text(encoding='utf8')
                    self.assertEqual(text.count('over "Joints" (active = false)'), 2)
                    n_links = sum(len(vehicle_model(k).findall('link')) for k,_ in members)
                    self.assertEqual(text.count('bool physics:rigidBodyEnabled = false'), n_links)
                    self.assertEqual([k for k,_ in members], ['car','quad'])
                    pos = dict(members)
                    self.assertAlmostEqual(pos['quad'][0], origin[0])
                    self.assertAlmostEqual(pos['quad'][1], origin[1]+.36)
                    self.assertAlmostEqual(pos['quad'][2]-.148-origin[2]-.8, distance)
                    scene,_,_ = build_world('dock',folder,pose=origin,dock_start='check',
                                            pad_distance=distance)
                    world = ET.parse(scene).find('world')
                    for kind,xyz in members:
                        model = world.find("model[@name='ql_"+kind+"']")
                        self.assertEqual(model.findtext('static'),'true')
                        gz = list(map(float,model.findtext('pose').split()))
                        for a,b in zip(gz[:3]+[gz[5]],xyz[:3]+[math.radians(xyz[3])]):
                            self.assertAlmostEqual(a,b,places=5)

    def test_only_downward_camera(self):
        options = isaac.options(['dock','--start','check','--ros'])
        with tempfile.TemporaryDirectory() as tmp:
            _,members = isaac.prepare(options,Path(tmp))
            active = list(devices(isaac.sensor_models(options,members)))
        self.assertEqual(len(active),1)
        camera = active[0]
        self.assertEqual(camera.path,'/World/ql_quad/base_link/landing_camera')
        self.assertEqual(camera.topic,'/quad/landing')
        self.assertEqual(camera.kind,'camera')
        self.assertEqual(camera.hz,20)
        self.assertEqual(camera.frame,'quad_landing_optical')
        source = (ASSETS/'ql_quad.usda').read_text(encoding='utf8')
        self.assertIn('def Camera "landing_camera"',source)
        self.assertIn('"/quad/landing/image"',source)

    def test_default_dock_unchanged(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            stage, base = isaac.prepare(isaac.options(['dock']),folder)
            text = stage.read_text(encoding='utf8')
            self.assertNotIn('active = false',text)
            stage, other = isaac.prepare(isaac.options(['dock','--start','pad']),folder)
            self.assertEqual(base,other)
            self.assertEqual(text,stage.read_text(encoding='utf8'))

    def test_offline_cli(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            subprocess.run([sys.executable,'-B',str(ROOT/'run_isaac.py'),'dock','--start','check',
                            '--pad-distance','.2','--ros','--generate-only',str(folder)],
                           cwd=folder,check=True,capture_output=True)
            text = (folder/'scene.usda').read_text(encoding='utf8')
            self.assertIn('configured_car.usda@',text)
            self.assertIn('ql_quad.usda@',text)
            self.assertIn('(20.36, 78, 1.163)',text)

    def test_invalid_options(self):
        check = 'dock --start check '
        cases = ['car --start check','plane --start pad','dock --pad-distance .4',
                 'dock --start pad --pad-distance 1',check+'--no-sensors',
                 check+'--ros --rtx all',check+'--drive-test']
        for value in ['nan','inf','.099','15.1']:
            cases.append(check+'--pad-distance '+value)
        for line in cases:
            with self.subTest(line=line), redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                isaac.options(line.split())
        with tempfile.TemporaryDirectory() as tmp, self.assertRaises(ValueError):
            write_stage('lab','dock',Path(tmp)/'scene.usda',dock_start='pad',pad_distance=.3)
