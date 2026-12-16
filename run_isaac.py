#!/usr/bin/env python3
"""青岚 Isaac Sim 5.1 入口。车辆和足式机器人用 PhysX，飞行器接收本机 Gazebo/PX4 的位姿。"""
from __future__ import annotations
import argparse
import math
from pathlib import Path
import sys
import tempfile
from contextlib import ExitStack

ROOT=Path(__file__).resolve().parent
if str(ROOT) not in sys.path:sys.path.insert(0,str(ROOT))
from fleet.assemble import DEFAULT_SCENE,NAME,VEHICLES,vehicle_model
from fleet.profiles import ROAD, LEGS, NEW, load
from isaac.export import STAGES,write_stage,asset_reference,validate_dock
from qinglan_frames import lifecycle
from qinglan_frames.catalog import add_arguments,resolve_arguments,write_manifest
from terrain.sites import select


def options(argv=None):
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('kind',choices=('map',*VEHICLES,'dock','fleet'))
    a.add_argument('--start',choices=('pad','check'),help='仅 dock 可用。pad 为停放，check 固定车和飞机进行下视验码')
    a.add_argument('--pad-distance',type=float,metavar='M',help='仅 dock --start check，可指定镜头离板面 0.1～15 米，默认 1 米')
    a.add_argument('--world',help='默认地图与 Gazebo 相同，使用 --site 时默认 highlands')
    a.add_argument('--site',help='试验段名称，如 steps_05、arch_bridge、cave_spine')
    a.add_argument('--spawn',type=float,nargs=4,metavar=('X','Y','Z','YAW_DEG'))
    a.add_argument('--config',type=Path,help='与 Gazebo 共用的地面模型 TOML')
    a.add_argument('--port',type=int,default=19460,help='本机飞行镜像端口')
    a.add_argument('--ros',action='store_true',help='启用 ROS 2，车辆接收 /机型/cmd_vel，足式机器人接收 /机型/joint_targets')
    a.add_argument('--no-sensors',action='store_true',help='跳过图像、雷达和 IMU，保留地图位姿、时钟、控制及里程计')
    a.add_argument('--rtx',action='append',default=[],metavar='NAME',help='额外输出指定雷达的 RTX 点云，可重复指定或填 all')
    a.add_argument('--rtx-lidar-profile',default='Example_Rotary',help='Isaac Sim 内置激光配置名')
    a.add_argument('--headless',action='store_true')
    a.add_argument('--frames',type=int,default=0,help='运行给定渲染循环数后正常退出，0 表示持续运行')
    a.add_argument('--drive-test',action='store_true',help='在 starter 空场自动低速直行、停车并检查位移')
    a.add_argument('--generate-only',type=Path,metavar='DIR',help='只写 USD 入口层，引用本机工程资源')
    add_arguments(a)
    lifecycle.add_arguments(a)
    o=a.parse_args(argv)
    resolve_arguments(a,o)
    try:validate_dock(o.kind,o.start,o.pad_distance)
    except ValueError as exc:a.error(str(exc))
    if o.start=='check' and (o.no_sensors or o.rtx or o.drive_test):
        a.error('静态验码仅启用下视相机，请移除 --no-sensors、--rtx 和 --drive-test')
    if o.rtx and (not o.ros or o.no_sensors or o.kind in ('map','plane')):
        a.error('--rtx 需地面模型或四旋翼启动 --ros 并启用感知')
    if o.frames<0 or not 1<=o.port<=65535:a.error('frames 或 port 范围错误')
    if o.config and o.kind not in ('car','rover','dock',*NEW):a.error('仅地面模型和联合场景支持 --config')
    if o.spawn and not all(map(math.isfinite,o.spawn)):a.error('--spawn 仅允许有限数字')
    if o.drive_test:
        if o.kind not in ('car','rover',*ROAD) or o.world not in (None,'starter') or o.spawn or o.site or o.frames or o.ros:
            a.error('直行自检仅支持单车、无外部 ROS 命令、默认位姿和默认运行时长')
        o.world='starter'
    if o.kind=='fleet' and (o.world not in (None,'qinglan') or o.spawn or o.site or o.ros):
        a.error('fleet 为全图静态展示，不启用控制器和 ROS')
    if o.kind=='map' and (o.spawn or o.site or o.ros):a.error('仅加载环境时请用 --world 选择地图')
    if o.site:
        if o.spawn:a.error('--site 与 --spawn 二选一')
        try:o.world,o.spawn=select(o.kind,o.world,o.site)
        except ValueError as e:a.error(str(e))
    o.world=o.world or DEFAULT_SCENE[o.kind]
    if not o.world.isidentifier() or o.world.startswith('demo_') or not (STAGES/(o.world+'.usda')).is_file():
        a.error('没有这个地图，请检查 isaac/stages 或先运行 workspace.py build')
    lifecycle.configure(a,o)
    return o


def vehicle_config(o):
    if o.kind not in ('car','rover','dock',*NEW):
        return None
    kind='car' if o.kind=='dock' else o.kind
    return o.config or ROOT/'config'/(kind+'.toml')


def prepare(o,folder):
    if o.kind=='map':return STAGES/(o.world+'.usda'),[]
    target=folder/'scene.usda'
    # 每次从当前配置装配车体，避免 TOML 修改后继续读到上次的传感器。
    members=write_stage(o.world,o.kind,target,o.spawn,vehicle_config(o),
                        dock_start=o.start,pad_distance=o.pad_distance)
    return target,members


def sensor_models(o,members):
    """静态验码只渲染下视相机，避免同时启动底盘、激光和深度数据流。"""
    if o.start=='check':
        quad=vehicle_model('quad')
        for link in quad.findall('link'):
            for sensor in link.findall('sensor'):
                if sensor.get('name')!='landing_camera':
                    link.remove(sensor)
        return {quad.get('name'):quad}
    models=(vehicle_model(k,o.config) for k,_ in members)
    return {model.get('name'):model for model in models}


def passive_bodies(stage,members,driver):
    """飞行器与静态验码车从相同的 base_link 读取位姿。行驶车辆由 Driver 同步发布。"""
    bodies={}
    for kind,_ in members:
        if driver is not None and kind in ('rover','car',*NEW):
            continue
        path='/World/'+NAME[kind]+'/base_link'
        body=stage.GetPrimAtPath(path)
        if not body:
            raise RuntimeError('缺少地图定位刚体 '+path)
        bodies[kind]=body
    return bodies


def publish_passive(publisher,bodies,stamp,flight=None):
    """每个新仿真时间戳重建变换缓存，获取含父级变换的世界位姿。"""
    from pxr import UsdGeom
    cache=UsdGeom.XformCache()
    for kind,body in bodies.items():
        matrix=cache.GetLocalToWorldTransform(body)
        q=matrix.ExtractRotationQuat().GetNormalized()
        world_pose=(*matrix.ExtractTranslation(),*q.GetImaginary(),q.GetReal())
        publisher.publish_world(kind,stamp,world_pose)
        if flight is not None and kind==flight.kind:
            flight.publish(stamp,world_pose)


def start(o,source,members):
    try:
        from isaacsim import SimulationApp
    except ImportError as exc:
        raise RuntimeError('请使用 Isaac Sim 5.1 的 python.sh 运行。系统 Python 可用 --generate-only DIR 验证导出。') from exc
    # Kit 的扩展参数与本脚本参数分离。
    sys.argv=sys.argv[:1]
    with ExitStack() as stack:
        app=SimulationApp({'headless':o.headless,'renderer':'RaytracedLighting','width':1280,'height':720})
        stack.callback(app.close)
        import carb,omni.usd
        from isaacsim.core.api import World
        from isaacsim.core.utils.stage import open_stage,is_stage_loading
        from isaacsim.core.utils.viewports import set_camera_view
        from pxr import Usd,UsdGeom
        settings=carb.settings.get_settings()
        settings.set_bool('/physics/updateToUsd',True)
        settings.set_bool('/physics/updateVelocitiesToUsd',True)
        if o.rtx:
            from isaacsim.core.utils.extensions import enable_extension
            enable_extension('isaacsim.sensors.rtx')
            for dev in ('lidar','radar'):settings.set_bool(f'/app/sensors/nv/{dev}/outputBufferOnGPU',True)
            app.update()
        if not open_stage(str(source)):raise RuntimeError('无法打开 '+str(source))
        app.update()
        while is_stage_loading():app.update()
        stage=omni.usd.get_context().get_stage()
        stage.SetEditTarget(Usd.EditTarget(stage.GetSessionLayer()))
        if not stage.GetPrimAtPath('/World/Map'):raise RuntimeError('地图引用失效，请检查 isaac/stages 和 isaac/assets')
        mirror=None
        if o.kind in ('quad','plane'):
            from isaac.flight_link import Mirror
            mirror=Mirror(stage,o.kind,o.port)
            stack.callback(mirror.close)
            print('等待本机飞行姿态，请在 Gazebo 终端运行 python3 isaac/flight_link.py',o.kind,flush=True)
        world=World(stage_units_in_meters=1.,physics_dt=.005,rendering_dt=.02,
                    physics_prim_path='/World/physicsScene',backend='numpy',device='cpu')
        settings.set_bool('/physics/updateToUsd',True)
        node=None
        if o.ros:
            from isaacsim.core.utils.extensions import enable_extension
            enable_extension('isaacsim.ros2.bridge')
            app.update()
            import rclpy
            from rosgraph_msgs.msg import Clock
            from rclpy.qos import QoSProfile, ReliabilityPolicy
            from isaac.sensing import Sensors,_stamp
            rclpy.init(args=[])
            stack.callback(lambda:rclpy.shutdown() if rclpy.ok() else None)
            node=rclpy.create_node('qinglan_isaac')
            stack.callback(node.destroy_node)
            clock=node.create_publisher(Clock,'/clock',QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
        cfg=None
        config_path=vehicle_config(o)
        if config_path is not None and o.start!='check':
            if o.kind in NEW:
                cfg=load(o.kind,config_path)
            else:
                if o.kind=='rover':
                    from qinglan_rover.configure import load_config
                else:
                    from fleet.sensors import load_config
                cfg=load_config(config_path)
        world.reset()
        if not o.headless:
            if o.kind=='fleet':
                set_camera_view(eye=[4.8,15.,6.7],target=[0.,0.,.75])
            elif members:
                x,y,z,yaw=members[0][1]
                a=math.radians(yaw)+.52
                # 两款公路车原点位于后轴中点，观察目标沿车头方向移到车身中部。
                advance=cfg['vehicle']['wheelbase']*.5 if o.kind in ROAD else 0.
                x+=advance*math.cos(math.radians(yaw))
                y+=advance*math.sin(math.radians(yaw))
                distance,height,focus=(8.,4.,.85) if o.kind in ROAD else (4.,2.4,.4)
                if o.kind in LEGS:distance,height,focus=(3.3,1.,0.)
                set_camera_view(eye=[x-distance*math.cos(a),y-distance*math.sin(a),z+height],target=[x,y,z+focus])
            else:
                from pxr import Gf
                cam=UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath('/World/Overview'))
                eye=cam.ExtractTranslation()
                set_camera_view(eye=list(eye),target=list(eye+cam.TransformDir(Gf.Vec3d(0,0,-1))*25.))
        driver=sensors=rtx=None
        if o.start=='check':
            print('静态验码，镜头距板面',o.pad_distance if o.pad_distance is not None else 1.,'m，已停用车控与飞行同步',flush=True)
        elif o.kind in LEGS:
            from isaac.driving import LeggedDriver
            driver=LeggedDriver(stage,o.kind,node)
            stack.callback(driver.hold)
        elif o.kind in ('car','rover','dock',*ROAD):
            from isaac.driving import Driver
            driver=Driver(stage,cfg,node,rover=o.kind=='rover')
            stack.callback(driver.hold)
        coordinates=flight=None
        if node is not None:
            from qinglan_frames.publisher import MapPublisher
            kinds=tuple(k for k,_ in members)
            coordinates=MapPublisher(node,o.world,kinds,broadcast_tf=not o.no_map_tf)
            passive=passive_bodies(stage,members,driver)
            if o.lifecycle and passive:
                from isaac.driving import FlightOdom
                flight=FlightOdom('quad' if o.kind=='dock' else o.kind,node)
        if node is not None and not o.no_sensors:
            specs=sensor_models(o,members)
            sensors=Sensors(node,stage,specs,cfg)
            stack.callback(sensors.close)
            if o.rtx:
                from isaac.rtx import Comparison
                rtx=Comparison(node,specs,cfg,o.rtx,o.rtx_lidar_profile)
                stack.callback(rtx.close)
        from isaac.lifecycle import IsaacLifecycle
        adapter=IsaacLifecycle(world,members,driver,sensors,mirror,flight)
        session=stack.enter_context(lifecycle.Session(o,'isaac',o.world,members))
        session.start(adapter)
        frame=0
        attempted=False
        previous=None
        first_position=None
        n_data=0
        print('已启动',o.kind,o.world,' | ROS 2',bool(node),' | 飞行镜像',bool(mirror),flush=True)
        while app.is_running() and (o.frames==0 or frame<o.frames):
            session.poll()
            frame+=1
            if node is not None and not rclpy.ok():break
            # 暂停或断电时仍处理面板与窗口事件。禁止物理步进、读取旧指令及发布数据。
            if not adapter.ready(session.running):
                app.update()
                continue
            attempted=True
            if node is not None:
                rclpy.spin_once(node,timeout_sec=0.)
            capture=mirror.tick() if mirror else None
            world.step(render=True)
            if not world.is_playing():
                adapter.suspend()
                continue
            t=capture if mirror else world.current_time
            if t is None or t==previous:continue
            if previous is not None and t<previous:
                # 外部 Stop + Play 或镜像源重启会使时钟回退，相关历史与订阅同时失效。
                adapter.suspend()
                adapter.power_on(True)
                adapter.resume()
            previous=t
            n_data+=1
            if node is not None:
                stamp=_stamp(round(t*1e9))
                clock.publish(Clock(clock=stamp))
                if passive:publish_passive(coordinates,passive,stamp,flight)
            if driver:
                speed=(.55 if .8<t<3.8 else 0.) if o.drive_test else None
                xyz=driver.tick(t,speed,map_publisher=coordinates)
                if o.drive_test:
                    if first_position is None and t>.55:first_position=xyz
                    if t>=5.0:
                        dx=xyz[0]-first_position[0]
                        if not .35<dx<3 or abs(xyz[1]-first_position[1])>.6 or abs(xyz[2])>.25:
                            raise RuntimeError(f'直行位移异常，起点 {first_position}，结束 {xyz}')
                        print(f'直行自检通过，X 位移 {dx:.3f} m')
                        break
            if sensors:sensors.tick(t)
            if rtx:rtx.tick(t)
        if o.frames and attempted and not n_data:raise RuntimeError('未收到有效仿真帧，请检查播放状态或飞行发送端')
        print('更新次数',n_data,flush=True)


def main():
    o=options()
    if o.generate_only:
        folder=o.generate_only.expanduser().resolve()
        folder.mkdir(parents=True,exist_ok=True)
        path,members=prepare(o,folder)
        if o.kind=='map':
            ref=asset_reference(path,folder)
            path=folder/'scene.usda'
            path.write_text('#usda 1.0\n(\n    defaultPrim = "World"\n    upAxis = "Z"\n    metersPerUnit = 1\n    subLayers = [@'+ref+'@]\n)\n',encoding='utf8')
        write_manifest(folder,o.world,members,broadcast_tf=not o.no_map_tf,
                       fixed=o.start=='check' or o.kind=='fleet')
        lifecycle.export(o,'isaac',o.world,members,folder)
        print(path,members)
        return
    with tempfile.TemporaryDirectory(dir=ROOT/'isaac',prefix='session_') as folder:
        source,members=prepare(o,Path(folder))
        start(o,source,members)


if __name__=='__main__':
    try:main()
    except KeyboardInterrupt:pass
