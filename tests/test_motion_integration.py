"""离线模拟 PX4 参数命令及跨入口运动学约束，绝不连接真实飞控。"""
import contextlib
import io
import json
import math
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

from fleet import flight_limits as flight, motion
from qinglan_rover import radar
import run
from tools import check_motion, keyboard

ROOT = Path(__file__).resolve().parents[1]
ANCHOR = '. ${R}etc/init.d/rc.vehicle_setup'


class Integration(unittest.TestCase):
    def test_controls_and_limits(self):
        report = check_motion.calculate()
        for name in motion.WHEELED:
            self.assertEqual(report[name]['max_linear'],30)
            self.assertAlmostEqual(report[name]['steady_curve']['radius'],300, places=4)
            self.assertLess(report[name]['wheel_peak_rad_s'],report[name]['wheel_cap_rad_s'])
            v,w = keyboard.velocity('q',name,30.,3.)
            self.assertEqual(v,30.)
            self.assertAlmostEqual(w,.1)
            self.assertEqual(keyboard.velocity('s',name,30.,3.)[0],-report[name]['max_reverse'])
        self.assertEqual(report['quad']['parameters']['MPC_XY_VEL_MAX'],20.)
        self.assertAlmostEqual(report['quad']['ideal_level_turn']['radius'],80.)
        self.assertEqual(report['plane']['parameters']['FW_AIRSPD_MAX'],60.)
        self.assertAlmostEqual(report['plane']['ideal_level_turn']['radius'],437.49, places=2)
        self.assertNotIn('FW_AIRSPD_TRIM',report['plane']['parameters'])

    def test_custom_profiles(self):
        # 降低速度和侧向加速度，确保遥控与控制器都读取实际传入的文件。
        with tempfile.TemporaryDirectory() as directory:
            for kind in motion.WHEELED:
                path = Path(directory) / (kind + '.toml')
                source = (ROOT / 'config' / path.name).read_text(encoding='utf8')
                custom = source.replace('max_linear = 30.0', 'max_linear = 8.0').replace(
                    'max_lateral_acceleration = 3.0', 'max_lateral_acceleration = 2.0')
                path.write_text(custom, encoding='utf8')
                profile = motion.load(kind, path)
                self.assertEqual(keyboard.velocity('q', kind, 20., 1., profile), (8., .25))
                self.assertAlmostEqual(check_motion.ground(kind, path)['steady_curve']['radius'], 32., places=4)

    def test_rolling_sensor_windows(self):
        for kind in (*motion.WHEELED, 'multi'):
            cfg = flight.tomllib.loads((ROOT/'config'/(kind+'.toml')).read_text(encoding='utf8'))
            mm = [s for s in cfg['sensors'] if s['kind']=='mmwave']
            self.assertTrue(mm)
            for sensor in mm:
                self.assertGreaterEqual(sensor['velocity_limit'],60.)
                model = radar.RadarModel(dict(rate=10,noise_std=0,
                                              velocity_limit=sensor['velocity_limit']))
                model.process([(15.,0.,0.)],0)
                self.assertAlmostEqual(model.process([(9.,0.,0.)],100000000)[0][6],-60.)

    def test_generate_limits(self):
        for kind, aircraft in [('plane','plane'),('quad','quad'),('dock','quad')]:
            with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(run.main([kind, '--generate-only',d]),0)
                data = json.loads((Path(d)/'flight_limits.json').read_text(encoding='utf8'))
                self.assertEqual(data['parameters'],flight.parameters(aircraft,flight.load_limits()))
        with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(run.main(['dock','--start','check','--generate-only',d]),0)
            self.assertFalse((Path(d)/'flight_limits.json').exists())

    def test_motion_test_world(self):
        world = ROOT / 'config/motion_test.sdf'
        rectangle = ET.parse(world).findtext('world/model/link/collision/geometry/box/size')
        length,width,_ = map(float,rectangle.split())
        self.assertGreater(length, 2*540)
        self.assertGreater(width, 2*flight.level_turn('plane',flight.load_limits())['radius'])
        for kind in (*motion.WHEELED, 'plane', 'quad'):
            with self.subTest(kind=kind), tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(run.main([kind,'--world',str(world),'--generate-only',d]),0)
                self.assertEqual(ET.parse(Path(d)/'sim.sdf').find('world').get('name'),'motion_test')

    def test_range_and_script_validation(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d)/'flight.toml'
            raw = flight.CONFIG.read_text(encoding='utf8')
            for before,after in [('20.0','21.0'),('60.0','nan'),('45.0','20.0'),('40.0','true')]:
                p.write_text(raw.replace(before,after),encoding='utf8')
                with self.assertRaises(ValueError): flight.load_limits(p)
        for bad in ['',ANCHOR+'\n'+ANCHOR]:
            with self.assertRaises(ValueError): flight.startup_text(bad,'quad',flight.load_limits())
        with self.assertRaises(ValueError): flight.sitl_command('/tmp/px4','plane','.')

    @unittest.skipUnless(shutil.which('sh'), '需要 POSIX sh')
    def test_sitl_startup(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            build=root/'build/px4_sitl_default'
            rc=build/'etc/init.d-posix/rcS'
            rc.parent.mkdir(parents=True)
            original="""#!/bin/sh
param() {
 case "$1" in
    greater) return 1 ;;
    set) test "$4" = fail || exit 2; echo "$2=$3" >> set.log ;;
    compare) grep -q "^$2=$3$" set.log ;;
    *) exit 3 ;;
 esac
}
"""+ANCHOR+"\n"
            rc.write_text(original,encoding='utf8')
            for classic,kind in [(False,'quad'),(True,'plane')]:
                args,cwd = flight.sitl_command(build/'bin/px4',kind,root,classic=classic)
                self.assertEqual('-d' in args,classic)
                self.assertEqual(rc.read_text(encoding='utf8'),original)
                setup=cwd/'etc/init.d/rc.vehicle_setup'
                setup.parent.mkdir(parents=True)
                setup.write_text('test -s set.log || exit 5\n')
                script=args[args.index('-s')+1]
                res=subprocess.run(['sh',script],cwd=cwd,capture_output=True,text=True)
                self.assertEqual(res.returncode,0,res.stderr)
                self.assertIn('Qinglan SITL checked',res.stdout)
                setup.write_text(': > set.log\n')
                res=subprocess.run(['sh',script],cwd=cwd,capture_output=True,text=True)
                self.assertNotEqual(res.returncode,0)
                self.assertIn('mismatch',res.stderr)
