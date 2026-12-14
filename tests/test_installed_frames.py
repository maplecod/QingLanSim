"""差速车独立入口的地图接口。模拟 ROS 启动器，实际执行 SDF 和坐标装配。"""
import json
import os
from pathlib import Path
import runpy
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

from qinglan_rover import app


ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / 'config/rover.toml'


def coordinates(folder):
    return json.loads((folder/'coordinates.json').read_text('utf8'))


@patch.dict(os.environ, QINGLAN_WORLDS_DIR='')
class StandaloneFrames(unittest.TestCase):
    def test_generate_with_spawn_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            spawn = folder/'start.toml'
            spawn.write_text('[rover]\nworld="lab"\npose_map=[-280,78,0.015,0]\n', encoding='utf8')
            args = ['run_rover', '--spawn-file', str(spawn), '--no-map-tf',
                    '--generate-only', str(folder)]
            with patch.object(sys, 'argv', args), patch('builtins.print'):
                self.assertEqual(app.main(), 0)
            info = coordinates(folder)
            self.assertEqual(info['scene'], 'lab')
            self.assertFalse(info['broadcast_tf'])
            self.assertEqual(info['frame_id'], 'map')
            self.assertEqual(info['agents']['rover']['topic'], '/rover/map_pose')
            self.assertEqual(info['agents']['rover']['local'], [20, 78, .015, 0])
            self.assertEqual(info['agents']['rover']['map'], [-280, 78, .015, 0])
            with self.assertRaises(ValueError):
                app.assemble(CONFIG, 'cave', None, False, folder, spawn_file=spawn)

    def test_local_and_external(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            app.assemble(CONFIG, None, None, False, folder)
            self.assertEqual(coordinates(folder)['scene'], 'bench')
            self.assertFalse(coordinates(folder)['aligned_to_qinglan'])
            self.assertTrue(coordinates(folder)['broadcast_tf'])
            with self.assertRaises(ValueError):
                app.assemble(CONFIG, 'starter', None, False, folder, spawn_map=[1,2,.015,0])
            override = folder/'external'
            override.mkdir()
            # 同名、不同文件。使用环境变量或显式路径都应当按外部场景处理。
            other = override/'lab.sdf'
            other.write_text('<sdf version="1.9"><world name="lab"/></sdf>', encoding='utf8')
            with patch.dict(os.environ, QINGLAN_WORLDS_DIR=str(override)):
                for key in ('lab', other):
                    with self.assertRaises(ValueError):
                        app.assemble(CONFIG, key, None, False, folder, spawn_map=[-280,78,.015,0])
                    app.assemble(CONFIG, key, [1,2,.015,90], False, folder)
                    info = coordinates(folder)
                    self.assertFalse(info['aligned_to_qinglan'])
                    self.assertEqual(info['agents']['rover']['map'], [1,2,.015,90])

    def test_launch_arguments_and_processes(self):
        # launch 的真实安装环境另验。这里检查启动参数传递、进程挂接和联动退出。
        modules = {
            'launch': NS(LaunchDescription=list),
            'launch.actions': NS(ExecuteProcess=NS, DeclareLaunchArgument=lambda name,**opts:(name,opts),
                                 RegisterEventHandler=lambda handler:handler, EmitEvent=NS, OpaqueFunction=NS),
            'launch.substitutions': NS(LaunchConfiguration=lambda key:NS(perform=lambda context:context[key])),
            'launch.event_handlers': NS(OnProcessExit=NS),
            'launch.events': NS(Shutdown=NS),
            'launch_ros.actions': NS(Node=NS),
            'ament_index_python.packages': NS(get_package_prefix=lambda pkg:'/opt/ros/jazzy'),
        }
        with tempfile.TemporaryDirectory() as tmp, patch.dict(sys.modules, modules), \
                patch.object(app.shutil, 'which', return_value='gz'), \
                patch.object(app.tempfile, 'mkdtemp', return_value=tmp), \
                patch.object(app.atexit, 'register'), patch('builtins.print'):
            launch = runpy.run_path(str(ROOT/'ros2/launch/sim.launch.py'))
            description = launch['generate_launch_description']()
            context = {k:v['default_value'] for k,v in description[:-1]}
            context.update(world='cave', spawn_map='1500,18,0.015,90', map_tf='false')
            actions = description[-1].function(context)
            self.assertEqual(len(actions), 8)
            for handler, process in zip(actions[:4], actions[4:]):
                self.assertIs(handler.target_action, process)
            self.assertEqual(actions[-1].cmd, [sys.executable, '-m', 'qinglan_frames.gazebo',
                                               str(Path(tmp)/'coordinates.json')])
            info = coordinates(Path(tmp))
            self.assertEqual(info['agents']['rover']['local'], [0,18,.015,90])
            self.assertFalse(info['broadcast_tf'])
            with self.assertRaises(ValueError):
                description[-1].function(dict(context,spawn='0 18 .015 90'))
