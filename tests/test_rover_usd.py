"""差速车的 Gazebo 与 Isaac Sim 跨平台导出及轮速控制检查，无需启动 Kit。"""
from contextlib import redirect_stderr
import io
import json
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

from fleet.assemble import ROOT, vehicle_model
from isaac.driving import Driver, relative_pose, wheel_rates
from isaac.export import BASE, STAGES, WORLDS, write_stage
from isaac.vehicles import quat, write_vehicle
from qinglan_rover.build import default_spawn
from qinglan_rover.chassis import RADIUS, TRACK
from qinglan_rover.configure import load_config
from run_isaac import options, prepare


class RoverUSD(unittest.TestCase):
    def test_default_and_all_maps(self):
        for kind,name in {'map':'qinglan','car':'lab','dock':'lab','rover':'bench',
                          'quad':'aerial','plane':'airport'}.items():
            self.assertEqual(options([kind]).world,name)
        self.assertEqual(options(['rover','--site','cave_spine']).world,'highlands')
        self.assertEqual(options(['rover','--drive-test']).world,'starter')
        demo=(STAGES/'demo_rover_bench.usda').read_text('utf8')
        self.assertIn('@bench.usda@',demo)
        self.assertIn('@../assets/qinglan_rover.usda@',demo)
        maps=json.loads((BASE/'manifest.json').read_text('utf8'))['maps']
        with tempfile.TemporaryDirectory(dir=ROOT) as tmp:
            scene=Path(tmp)/'test.usda'
            for name in maps:
                with self.subTest(scene=name):
                    pose=default_spawn(WORLDS/(name+'.sdf'))
                    self.assertEqual(write_stage(name,'rover',scene),[('rover',pose)])
                    self.assertIn('/'+name+'.usda@',scene.read_text('utf8'))

    def test_custom_model_and_site(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder=Path(tmp)
            cfg=folder/'vehicle.toml'
            cfg.write_text((ROOT/'config/multi.toml').read_text('utf8').replace(
                'name = "qinglan_rover"','name = "custom_rover"'),encoding='utf8')
            args=options(['rover','--site','cave_spine','--world','qinglan','--config',str(cfg),'--ros'])
            stage,members=prepare(args,folder)
            self.assertEqual(members,[('rover',[1500.,18.,.015,90.])])
            self.assertIn('def Xform "custom_rover"',stage.read_text('utf8'))
            data=(folder/'configured_rover.usda').read_text('utf8')
            self.assertEqual(data.count('custom string ql:sensorType'),6)
            self.assertEqual(data.count('PhysicsDriveAPI:angular'),2)
            self.assertIn('rel physics:body0 = </custom_rover/base_link>',data)
        with redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):
            options(['rover','--spawn','0','0','0','0','--site','cave_spine'])

    def test_reject_duplicate_drives(self):
        model=vehicle_model('rover')
        plugin=model.find('plugin')
        plugin.find('left_joint').text=plugin.findtext('right_joint')
        with tempfile.TemporaryDirectory() as tmp,self.assertRaises(ValueError):
            write_vehicle(model,Path(tmp)/'bad.usda')

    def test_wheel_geometry(self):
        for x,yaw in ((.6,0.),(0.,1.),(-.35,-.7)):
            left,right=wheel_rates(x,yaw)
            self.assertAlmostEqual((right+left)*RADIUS/2,x)
            self.assertAlmostEqual((right-left)*RADIUS/TRACK,yaw)
        self.assertLess(wheel_rates(0.,1.)[0],0.)

    def test_odom_start_heading(self):
        start=quat(0.,0.,math.pi/2)
        p,q=relative_pose(((1500.,18.,.015),start),(1500.,19.,.015),start)
        for value,expected in zip((*p,*q),(1.,0.,0.,1.,0.,0.,0.)):
            self.assertAlmostEqual(value,expected)

    def test_physics_drive_targets_and_timeout(self):
        # 用模拟属性验证接口选择、角速度单位、稳态时钟超时及暂停清零。
        attrs=[Mock(),Mock()]
        drives=[NS(GetTargetVelocityAttr=lambda v=v:v) for v in attrs]
        stage=NS(GetPrimAtPath=lambda path:path)
        get=Mock(side_effect=drives)
        matrix=Mock()
        matrix.ExtractTranslation.return_value=(0.,0.,.015)
        matrix.ExtractRotationQuat.return_value.GetNormalized.return_value=NS(
            GetReal=lambda:1.,GetImaginary=lambda:(0.,0.,0.))
        pxr=NS(UsdPhysics=NS(DriveAPI=NS(Get=get)),UsdGeom=NS(
            XformCache=lambda:NS(GetLocalToWorldTransform=lambda body:matrix)))
        cfg=load_config(ROOT/'config/rover.toml')
        with patch.dict(sys.modules,pxr=pxr),patch('isaac.driving.time.monotonic',return_value=1.) as clock:
            driver=Driver(stage,cfg,None,rover=True)
            for side,call in zip(('left','right'),get.call_args_list):
                self.assertEqual(call.args,(f'/World/qinglan_rover/Joints/{side}_wheel_joint','angular'))
            driver.command(NS(linear=NS(x=.7),angular=NS(z=.5)))
            driver.tick(.02)
            for attr in attrs:attr.Set.assert_called_with(0.)
            driver.tick(.04)
            speed = cfg['vehicle']['max_acceleration'] * .02
            for attr,rate in zip(attrs,wheel_rates(speed,.5*speed/.7)):
                self.assertAlmostEqual(attr.Set.call_args.args[0], math.degrees(rate))
            clock.return_value=1.+cfg['vehicle']['command_timeout']
            driver.tick(.04)
            for attr in attrs:attr.Set.assert_called_with(0.)
            driver.command(NS(linear=NS(x=-.7),angular=NS(z=0.)))
            driver.hold()
            driver.tick(.06)
            for attr in attrs:attr.Set.assert_called_with(0.)


if __name__=='__main__':
    unittest.main()
