"""统一本地启动、ROS launch 和离线生成三种用法。"""
from __future__ import annotations
import argparse,atexit,os,sys,shutil,tempfile
from pathlib import Path
from .build import generate,package_root,world_file

def assemble(config,world,spawn,overview,out,*,spawn_map=None,spawn_file=None,map_tf=True):
    """离线生成、ros2 run 和 launch 共用地图选择、位姿换算和桥接准备。"""
    from qinglan_frames.catalog import load_spawn,to_local
    from qinglan_frames.gazebo import prepare
    if spawn_file:
        if world or spawn is not None or spawn_map is not None:
            raise ValueError('spawn_file 与 world、spawn、spawn_map 互斥')
        world,spawn_map=load_spawn(Path(spawn_file).expanduser(),'rover')
    if spawn_map is not None and spawn is not None:
        raise ValueError('spawn 和 spawn_map 只能选择一个')
    src=world_file(world or ('qinglan' if spawn_map is not None else 'bench'))
    # 按实际载入文件判断，避免对外部同名 SDF 套用内置分区中心。
    builtin=(package_root()/'worlds'/src.name).resolve()
    scene=src.stem if src==builtin and not src.stem.startswith('demo_') else str(src)
    if spawn_map is not None:
        spawn=to_local(scene,spawn_map)
    cfg=generate(config,src,out,spawn,not overview)
    prepare(out,scene,[('rover',cfg['spawn'])],fixed=False,broadcast_tf=map_tf,
            rover_name=cfg['vehicle']['name'])
    return cfg,src


def actions(config,world,spawn,gui,overview,*,spawn_map=None,spawn_file=None,map_tf=True):
    from launch.actions import ExecuteProcess,RegisterEventHandler,EmitEvent
    from launch.events import Shutdown as ShutdownEvent
    from launch.event_handlers import OnProcessExit
    from launch_ros.actions import Node
    from ament_index_python.packages import get_package_prefix
    get_package_prefix('ros_gz_bridge')
    if not shutil.which('gz'):raise RuntimeError('未找到 gz，请加载 Gazebo Harmonic 环境')
    # 各会话分别生成，随启动进程结束清理；源目录始终只读。
    tmp=Path(tempfile.mkdtemp(prefix='qinglan_'))
    atexit.register(shutil.rmtree,tmp,ignore_errors=True)
    cfg,src=assemble(config,world,spawn,overview,tmp,spawn_map=spawn_map,
                     spawn_file=spawn_file,map_tf=map_tf)
    print('已生成 '+str(tmp/'sim.sdf'),flush=True)
    print('世界',cfg['world'],'出生位姿',cfg['spawn'],flush=True)
    for t in cfg['outputs']:print('  '+t['topic']+'  '+t['msg'],flush=True)
    print('  /rover/map_pose geometry_msgs/msg/PoseStamped map',flush=True)
    paths=[str(src.parent),str(package_root()/'worlds')]
    if os.environ.get('GZ_SIM_RESOURCE_PATH'):paths.append(os.environ['GZ_SIM_RESOURCE_PATH'])
    child_env={'GZ_SIM_RESOURCE_PATH':os.pathsep.join(paths)}
    cmd=['gz','sim','-r','-v','3']
    if not gui:cmd+=['-s','--headless-rendering']
    sim=ExecuteProcess(cmd=cmd+[str(tmp/'sim.sdf')],additional_env=child_env,output='screen')
    bridge=Node(package='ros_gz_bridge',executable='parameter_bridge',name='qinglan_bridge',
                parameters=[{'config_file':str(tmp/'bridge.yaml')}],output='screen')
    # 源码直接启动和 colcon 安装后的包使用同一路径解析规则。
    prefix=str(Path(__file__).resolve().parents[1])
    if os.environ.get('PYTHONPATH'):prefix+=os.pathsep+os.environ['PYTHONPATH']
    node=ExecuteProcess(cmd=[sys.executable,'-m','qinglan_rover.node',str(tmp/'devices.json')],
                        additional_env={'PYTHONPATH':prefix},output='screen')
    frames=ExecuteProcess(cmd=[sys.executable,'-m','qinglan_frames.gazebo',str(tmp/'coordinates.json')],
                          additional_env={'PYTHONPATH':prefix},output='screen')
    names=['Gazebo','ros_gz_bridge','传感器节点','坐标节点']
    nodes=[sim,bridge,node,frames]
    handlers=[RegisterEventHandler(OnProcessExit(target_action=p,
              on_exit=[EmitEvent(event=ShutdownEvent(reason=n+' 已结束'))])) for p,n in zip(nodes,names)]
    return handlers+nodes

def launch_description():
    from launch import LaunchDescription
    from launch.actions import DeclareLaunchArgument,OpaqueFunction
    from launch.substitutions import LaunchConfiguration
    defaults=dict(world='',config=str(package_root()/'config/rover.toml'),gui='true',
                  overview='false',spawn='',spawn_map='',spawn_file='',map_tf='true')
    def pose(raw):
        values=raw.replace(',',' ').split()
        return [float(v) for v in values] if values else None
    def flag(raw):
        value=raw.strip().lower()
        if value in ('1','true','yes','on'):return True
        if value in ('0','false','no','off'):return False
        raise ValueError('布尔参数应使用 true 或 false，收到 '+raw)
    def start(context):
        q={k:LaunchConfiguration(k).perform(context) for k in defaults}
        return actions(q['config'],q['world'],pose(q['spawn']),flag(q['gui']),flag(q['overview']),
                       spawn_map=pose(q['spawn_map']),spawn_file=q['spawn_file'],map_tf=flag(q['map_tf']))
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]+[OpaqueFunction(function=start)])

def main():
    parser=argparse.ArgumentParser(description='青岚差速车与可配置传感器')
    parser.add_argument('--config',type=Path,default=package_root()/'config/rover.toml')
    parser.add_argument('--world',help='共享场景名（默认 bench，全图起点默认 qinglan）或本地世界 SDF 路径')
    location=parser.add_mutually_exclusive_group()
    coords=('X','Y','Z','YAW_DEG')
    location.add_argument('--spawn',nargs=4,type=float,metavar=coords,help='所选场景的局部起点')
    location.add_argument('--spawn-map',nargs=4,type=float,metavar=coords,help='全图 ENU 起点')
    location.add_argument('--spawn-file',type=Path,help='从 TOML 的 [rover] 读取地图和全图起点')
    parser.add_argument('--no-map-tf',action='store_true',help='保留 map_pose，交给外部定位器发布 map 到 odom')
    parser.add_argument('--overview',action='store_true',help='保留世界原始观察视角')
    parser.add_argument('--headless',action='store_true',help='用 OGRE2 EGL 无显示器运行')
    parser.add_argument('--generate-only',type=Path,metavar='DIR',help='只生成仿真文件，不启动 ROS 或 Gazebo')
    a=parser.parse_args()
    if a.world and a.spawn_file:
        parser.error('--spawn-file 不能与 --world 同用')
    options=dict(spawn_map=a.spawn_map,spawn_file=a.spawn_file,map_tf=not a.no_map_tf)
    try:
        if a.generate_only is not None:
            cfg,_=assemble(a.config,a.world,a.spawn,a.overview,a.generate_only,**options)
            print('生成目录',a.generate_only.resolve())
            for row in cfg['outputs']:print(row['topic'],row['msg'],row['frame'])
            print('/rover/map_pose geometry_msgs/msg/PoseStamped map')
            return 0
        from launch import LaunchDescription,LaunchService
        svc=LaunchService(argv=[])
        svc.include_launch_description(LaunchDescription(actions(a.config,a.world,a.spawn,not a.headless,a.overview,**options)))
        return svc.run()
    except ImportError as exc:parser.error(f'{exc}。先 source /opt/ros/jazzy/setup.bash 或使用 --generate-only DIR')
    except (ValueError,OSError,RuntimeError) as exc:parser.error(str(exc))

if __name__=='__main__':raise SystemExit(main())
