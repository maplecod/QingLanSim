"""单测仿真启动的进程组织，模拟外部依赖，实际联调另用 verify_native.py。"""
import os
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch, Mock

import run
from fleet.assemble import NAME


class TestStart(unittest.TestCase):
    def emulate(self,kind,folder,mode=None):
        opt = SimpleNamespace(kind=kind,world=None,px4=Path(folder)/'px4',gazebo_only=False,
                              overview=False,config=None,spawn=None,generate_only=None,
                              headless=True,timeout=3,start=mode,ros=(mode=='check'))
        startup = opt.px4 / 'build/px4_sitl_default/etc/init.d-posix/rcS'
        startup.parent.mkdir(parents=True, exist_ok=True)
        startup.write_text('. ${R}etc/init.d/rc.vehicle_setup\n', encoding='utf8')
        # 此处只模拟进程启动和结束，真实的 SDF 装配不做替代。
        gz, proc = Mock(), Mock()
        gz.poll.return_value = 0
        proc.poll.return_value = 0
        with patch('run.shutil.which', return_value='/usr/bin/gz'), \
             patch('run.check_px4',return_value=opt.px4/'build/px4_sitl_default/bin/px4'), \
             patch('run.bridge_command',return_value=['parameter_bridge']), \
             patch('run.wait_sensors') as wait, \
             patch('run.subprocess.Popen',side_effect=[gz]+[proc]*7) as popen:
            with patch('run.os',wraps=os) as platform, patch('builtins.print'):
                platform.name = 'posix'
                platform.environ = os.environ
                platform.pathsep = ':'
                self.assertEqual(run.launch(opt,Path(folder)),0)
            calls = popen.call_args_list
            self.assertEqual(calls[0].args[0][:3],['gz','sim','-r'])
            self.assertIn('--headless-rendering',calls[0].args[0])
            if kind in ('dock','car','rover','sedan','offroad','humanoid','quadruped') or opt.ros:
                self.assertEqual(sum('qinglan_frames.gazebo' in item.args[0] for item in calls),1)
                self.assertTrue((Path(folder)/'coordinates.json').is_file())
            if kind=='dock':
                self.assertEqual(calls[1].args[0],['parameter_bridge'])
                if mode=='check':
                    wait.assert_not_called()
                    self.assertEqual(len(calls),3)
                else:
                    wait.assert_called_once()
                    self.assertEqual(len(calls),6)
                    self.assertEqual(calls[-1].kwargs['env']['PX4_GZ_MODEL_NAME'],'ql_quad')
                    self.assertEqual(calls[-1].kwargs['env']['PX4_SYS_AUTOSTART'],'4001')
            elif kind in ('rover','map','fleet'):
                wait.assert_not_called()
                self.assertEqual(len(calls),4 if kind=='rover' else 1)
                if kind=='rover':
                    self.assertEqual(calls[1].args[0],['parameter_bridge'])
                    self.assertIn('qinglan_rover.node',calls[2].args[0])
            elif kind in ('car','sedan','offroad','humanoid','quadruped'):
                wait.assert_not_called()
                self.assertEqual(len(calls),5)
                self.assertEqual(calls[1].args[0],['parameter_bridge'])
                self.assertIn('fleet.joint_node' if kind in ('humanoid','quadruped') else 'fleet.drive_node',calls[2].args[0])
                self.assertIn('fleet.perception',calls[3].args[0])
            else:
                wait.assert_called_once()
                self.assertEqual(len(calls),2)
                self.assertEqual(calls[1].kwargs['env']['PX4_GZ_MODEL_NAME'],NAME[kind])
                self.assertEqual(Path(calls[1].args[0][0]).name,'px4')
                self.assertIn('rc.ql', calls[1].args[0])
                rc = (calls[1].kwargs['cwd']/'rc.ql').read_text(encoding='utf8')
                self.assertIn('MPC_XY_VEL_MAX 20' if kind == 'quad' else 'FW_AIRSPD_MAX 60', rc)

    def test_rover_and_empty_map(self):
        for k in ('rover','map','fleet'):
            with tempfile.TemporaryDirectory() as directory:
                self.emulate(k,directory)

    def test_aircraft(self):
        for kind in ('quad','plane'):
            with tempfile.TemporaryDirectory() as directory:
                self.emulate(kind,directory)

    def test_car(self):
        for kind in ('car','sedan','offroad','humanoid','quadruped'):
            with tempfile.TemporaryDirectory() as directory:
                self.emulate(kind,directory)

    def test_dock_processes(self):
        for mode in ('pad','beside','check'):
            with tempfile.TemporaryDirectory() as tmp:
                self.emulate('dock',tmp,mode)
