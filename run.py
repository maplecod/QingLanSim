#!/usr/bin/env python3
"""统一启动地图、地面车辆、腿式机器人、无人机或车机联合仿真。--ros1 选择 Noetic + Classic 11，默认 Harmonic。"""
from __future__ import annotations
import argparse
import os
from pathlib import Path
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time
from xml.etree import ElementTree as ET

from fleet.assemble import ROOT, NAME, VEHICLES, AUTOSTART, REF, SHOWCASE, build_world, scene_file, DEFAULT_SCENE, quad_pose_on_car
from fleet.profiles import NEW, LEGS
from qinglan_frames import lifecycle
from qinglan_frames.catalog import add_arguments, resolve_arguments, scene_key, to_local, write_manifest, regions
from qinglan_frames.gazebo import prepare as prepare_frames


def px4_env(source, kind, world):
    """连接已在场景内的模型，清除会请求 PX4 重复生成载具的环境变量。"""
    env = source.copy()
    for key in ('PX4_SIM_MODEL', 'PX4_GZ_MODEL', 'PX4_GZ_MODEL_POSE'):
        env.pop(key, None)
    env.update(PX4_SIMULATOR='gz', PX4_GZ_STANDALONE='1',
               PX4_SYS_AUTOSTART=str(AUTOSTART[kind]),
               PX4_GZ_WORLD=world, PX4_GZ_MODEL_NAME=NAME[kind])
    return env


def check_px4(root, kind):
    executable = root / 'build/px4_sitl_default/bin/px4'
    if not executable.is_file() or not os.access(executable, os.X_OK):
        raise RuntimeError(f'未找到可执行文件 {executable}。请指定 --px4 源码根目录，并先运行 make px4_sitl。')
    frame = f'{AUTOSTART[kind]}_gz_{REF[kind]}'
    init = root / 'ROMFS/px4fmu_common/init.d-posix/airframes'
    if init.is_dir() and not (init / frame).is_file():
        print(f'提示：本地源码没有 {frame}，请确认该 PX4 版本的机型编号与执行器配置。', file=sys.stderr)
    return executable


def dds_command(env):
    """只启动属于本次 SITL 的 Agent。已有外部 Agent 时省略 --dds。"""
    exe = shutil.which('MicroXRCEAgent') or shutil.which('micro-xrce-dds-agent')
    if not exe:
        raise RuntimeError('找不到 MicroXRCEAgent。请加载 tools/px4_setup.py 生成的环境，'
                           '或先自行运行 Agent 并去掉 --dds。')
    raw = env.get('PX4_UXRCE_DDS_PORT') or '8888'
    if not raw.isascii() or not raw.isdecimal() or not 1 <= int(raw) <= 65535:
        raise ValueError('PX4_UXRCE_DDS_PORT 必须是 1 至 65535 的 UDP 端口')
    port = int(raw)
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.bind(('0.0.0.0', port))
    except OSError as exc:
        raise RuntimeError(f'无法绑定 UDP {port}。已有 Agent 时去掉 --dds。{exc}') from exc
    return [exe, 'udp4', '-p', str(port)]


def bridge_command(folder):
    try:
        import rclpy, tf2_ros, numpy
        from ament_index_python.packages import get_package_prefix
        from sensor_msgs.msg import Image
        from nav_msgs.msg import Odometry
        from geometry_msgs.msg import Twist
        prefix = get_package_prefix('ros_gz_bridge')
    except (ImportError, LookupError) as err:
        raise RuntimeError(f'请加载 Humble 或 Jazzy 环境，确认已安装适用于 Harmonic 的 ros_gz_bridge、tf2_ros 和 numpy。{err}') from err
    exe = Path(prefix) / 'lib/ros_gz_bridge/parameter_bridge'
    if not exe.is_file():
        raise RuntimeError(f'找不到 ROS 2 桥接程序 {exe}')
    return [str(exe), '--ros-args', '-p', f'config_file:={folder / "bridge.yaml"}']


def wait_sensors(process, env, name, world, timeout):
    # 读取实际广告的传感器路径，避免 Gazebo 尚未载入地图就启动飞控。
    prefix = f'/world/{world}/model/{name}/link/base_link/sensor/'
    required = {prefix + suffix for suffix in ('imu_sensor/imu', 'navsat_sensor/navsat',
                                                 'air_pressure_sensor/air_pressure')}
    missing = required
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError(f'地图尚未载入，Gazebo 已退出，退出码 {process.returncode}')
        try:
            out = subprocess.run(['gz', 'topic', '-l'], env=env, text=True, timeout=5,
                                 capture_output=True, check=False)
            missing = required.difference(out.stdout.split())
            if not missing:
                return
        except subprocess.TimeoutExpired:
            pass
        time.sleep(.6)
    raise RuntimeError('等待传感器超时。请检查 Gazebo 日志、GZ_PARTITION 和以下话题，或增大 --timeout。\n'
                       + '\n'.join(sorted(missing)))


def stop(children):
    # 停掉本次启动的进程。Gazebo 自己的 GUI 与 server 一起退出。
    for _, proc, separate in reversed(children):
        if proc.poll() is None:
            try:
                if separate:
                    os.killpg(proc.pid, signal.SIGINT)
                else:
                    proc.send_signal(signal.SIGINT)
            except ProcessLookupError:
                pass
    deadline = time.monotonic() + 5
    for _, proc, separate in reversed(children):
        try:
            proc.wait(timeout=max(.1, deadline - time.monotonic()))
        except subprocess.TimeoutExpired:
            try:
                if separate:
                    os.killpg(proc.pid, signal.SIGKILL)
                else:
                    proc.kill()
            except ProcessLookupError:
                pass
            proc.wait()


def launch(args, folder):
    kind, px4 = args.kind, args.px4.expanduser().resolve()
    mode = getattr(args, 'start', None) or 'pad'
    dock = kind == 'dock'
    distance = getattr(args,'pad_distance',None)
    distance = 1. if distance is None else distance
    fixed = dock and mode == 'check'
    aircraft = 'quad' if dock else kind
    need_px4 = not args.gazebo_only and not fixed and aircraft in AUTOSTART
    drive = not args.gazebo_only and not fixed and kind in ('car','dock',*NEW)
    rover = not args.gazebo_only and kind == 'rover'
    qr = getattr(args, 'qr', False)
    use_ros = drive or rover or qr or getattr(args, 'ros', False)
    if kind == 'rover':
        from qinglan_rover.build import world_file
        source = world_file(args.world or DEFAULT_SCENE[kind])
    else:
        source = scene_file(args.world or DEFAULT_SCENE[kind])
    scene = scene_key(source)
    # 按解析后的真实路径复核，禁止环境变量指向的同名外部图误用全图偏移。
    if getattr(args,'spawn_map',None) is not None:
        args.spawn=to_local(scene,args.spawn_map)
    sim, world, pose = build_world(kind, folder, source, args.config, args.spawn,
                                   px4 if need_px4 else None, args.overview, dock_start=mode, pad_distance=distance)
    if kind in ('map','fleet'):
        if kind=='fleet':print('八款模型同场静态展示，不运行飞控或车辆控制器。')
        print(f'地图  ·  {world}\n{sim}', flush=True)
    else:
        label = NAME['car'] if dock else NAME[kind]
        if kind == 'rover':
            import json
            label = json.loads((folder/'devices.json').read_text(encoding='utf8'))['vehicle']['name']
        print(f'{label}  ·  {world}  ·  [x, y, z, yaw°] = {pose}\n{sim}', flush=True)
    if dock:
        print(f'ql_quad  ·  {mode}  ·  [x, y, z, yaw°] = {quad_pose_on_car(pose,mode,distance)}', flush=True)
    members = []
    if kind not in ('map', 'fleet'):
        members.append(('car' if dock else kind, pose))
        if dock:
            members.append(('quad', quad_pose_on_car(pose, mode, distance)))
    lifecycle.export(args, 'harmonic', scene, members, folder)
    if args.generate_only or use_ros:
        if kind in ('map','fleet'):
            write_manifest(folder,scene,SHOWCASE if kind=='fleet' else (),fixed=True,broadcast_tf=False)
        else:
            data=prepare_frames(folder,scene,members,fixed=fixed,rover_name=label,
                                broadcast_tf=not getattr(args,'no_map_tf',False))
            for member,record in data['agents'].items():
                print(f"{member} · map [x, y, z, yaw°] = {record['map']}",flush=True)
            if not data['aligned_to_qinglan']:
                print('独立场景的 map 与本地世界重合，未与青岚全图配准。',flush=True)
    if need_px4:
        from fleet.flight_limits import write_limits
        limits = write_limits(folder, aircraft)
        print('本次 SITL 计划参数', limits['parameters'], flush=True)
        print(f'PX4 SITL  ·  SYS_AUTOSTART={AUTOSTART[aircraft]}  ·  PX4_GZ_MODEL_NAME={NAME[aircraft]}', flush=True)
    if fixed:
        print(f'双尺度标记静态检查，镜头在平台正上方 {distance:g} m。未启动飞控与车辆控制器。', flush=True)
    if args.generate_only:
        return 0
    if shutil.which('gz') is None or os.name != 'posix':
        raise RuntimeError('启动需要 Linux 和 Gazebo Harmonic。可在当前系统用 --generate-only 目录 离线导出。')
    if use_ros:
        bridge = bridge_command(folder)
    if need_px4:
        from fleet.flight_limits import sitl_command
        executable = check_px4(px4, aircraft)
        sitl, sitl_dir = sitl_command(executable, aircraft, folder)
    if qr:
        try:
            import cv2
            from tools.read_pad import make_detector
            make_detector(cv2)
        except (ImportError, AttributeError, ValueError) as err:
            raise RuntimeError('--qr 需要支持 ArUco 的 OpenCV。'+str(err)) from err

    env = os.environ.copy()
    resources = [str(source.parent), str(ROOT / 'models'), env.get('GZ_SIM_RESOURCE_PATH', '')]
    env['GZ_SIM_RESOURCE_PATH'] = os.pathsep.join(filter(None, resources))
    env['PYTHONDONTWRITEBYTECODE'] = '1'
    agent = dds_command(env) if need_px4 and getattr(args, 'dds', False) else None
    children = []

    def start(label, argv, cwd=ROOT, settings=env, console=False):
        p = subprocess.Popen(argv, cwd=cwd, env=settings, start_new_session=not console,
                             stdin=None if console else subprocess.DEVNULL)
        children.append((label, p, not console))
        return p

    joint_hold = folder / 'suspend_joint_targets'

    def start_controller():
        if rover:
            start('差速车控制与感知', [sys.executable, '-m', 'qinglan_rover.node', str(folder / 'devices.json')])
        elif drive:
            legs = kind in LEGS
            module = 'joint_node' if legs else 'drive_node'
            settings = dict(env, QL_JOINT_HOLD=str(joint_hold)) if legs else env
            start(module, [sys.executable, '-m', 'fleet.' + module,
                           kind if legs else str(folder / 'devices.json')], settings=settings)

    def suspend_controller():
        # 暂停时移除速度订阅，继续后必须接收新命令。关节保持当前位置目标。
        if kind in LEGS:
            joint_hold.touch()
            return
        pending = [child for child in children if child[0] in ('差速车控制与感知', 'drive_node')]
        stop(pending)
        for child in pending:
            children.remove(child)

    def wake_controller():
        if kind in LEGS:
            joint_hold.unlink(missing_ok=True)
        else:
            start_controller()

    def start_devices(state, reset_odom):
        joint_hold.unlink(missing_ok=True)
        if use_ros:
            start('ROS 2 / Gazebo', bridge)
        start_controller()
        if drive:
            start('perception', [sys.executable, '-m', 'fleet.perception', str(folder / 'devices.json')])
        if use_ros:
            settings = dict(env, QL_ODOM_STATE=str(state), QL_RESET_ODOM='1' if reset_odom else '0')
            start('地图坐标', [sys.executable, '-m', 'qinglan_frames.gazebo', str(folder/'coordinates.json')],
                  settings=settings)
        if qr:
            start('QR', [sys.executable, str(ROOT / 'tools/read_pad.py')])

    def start_flight():
        wait_sensors(gz, env, NAME[aircraft], world, args.timeout)
        if agent:
            print(f'启动 PX4 DDS Agent，UDP {agent[-1]}，ROS_DOMAIN_ID={env.get("ROS_DOMAIN_ID", "0")}', flush=True)
            start('MicroXRCEAgent', agent)
        print('已发现 IMU、气压计和卫星定位话题，正在启动 PX4。默认保持未解锁。', flush=True)
        start('PX4', sitl, cwd=sitl_dir, settings=px4_env(env, aircraft, world), console=True)

    def shutdown_devices():
        # 进程列表首项是当前世界，开关设备不重载地图。
        stop(children[1:])
        del children[1:]

    from qinglan_frames.harmonic import World
    from qinglan_frames.harmonic_runtime import HarmonicRuntime
    with lifecycle.Session(args, 'harmonic', scene, members) as session:
        flags = ['-s', '--headless-rendering'] if args.headless else []
        auto = not session.config or session.config.mode == 'auto'
        if auto:
            flags.insert(0, '-r')
        controlled = rover or drive
        try:
            gz = start('Gazebo', ['gz', 'sim', *flags, '-v', '3', str(sim)])
            if session.config:
                adapter = HarmonicRuntime(
                    World(world, env, timeout=args.timeout), kind, label, folder,
                    start_devices, shutdown_devices, running=auto, odometry=use_ros,
                    suspend=suspend_controller if controlled else None,
                    wake=wake_controller if controlled else None,
                    flight=start_flight if need_px4 else None)
                session.start(adapter)
            else:
                start_devices(folder/'odometry.json', True)
                if need_px4:
                    start_flight()
            while True:
                for name, proc, _ in children:
                    code = proc.poll()
                    if code is not None:
                        if code or name not in ('Gazebo', 'PX4'):
                            raise RuntimeError(f'{name} 提前停止，退出码 {code}。请查看上方日志。')
                        return 0
                session.poll()
                time.sleep(.08)
        finally:
            stop(children)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('kind', nargs='?', choices=(*VEHICLES,'dock','map','fleet'), help='map 仅地图，fleet 八款同场静态展示，dock 车与四旋翼联合仿真')
    ap.add_argument('--list',action='store_true',help='列出载具和共享静态地图')
    ap.add_argument('--start', choices=('pad','beside','check'),help='dock 初始条件，车顶停放、车旁起飞或静态验码')
    ap.add_argument('--ros1', action='store_true', help='使用 ROS 1 Noetic + Gazebo Classic 11，自动启用原生话题')
    ap.add_argument('--rviz', action='store_true', help='Classic 同时打开 RViz 1，按当前传感器配置生成显示项')
    ap.add_argument('--no-px4', action='store_true', help='Classic 飞行器地面传感器试验，不启动 PX4、动力和飞行控制')
    ap.add_argument('--dds', action='store_true', help='为 PX4 SITL 启动 ROS 2 DDS Agent，默认 UDP 8888。载荷另加 --ros')
    ap.add_argument('--mavros', action='store_true', help='在 --ros1 飞行仿真中同时启动 MAVROS')
    ap.add_argument('--fcu-url', help='覆盖 --mavros 的 SITL 连接地址')
    ap.add_argument('--ros', action='store_true',help='开启机载传感器 ROS 2 桥接，dock 运行车辆时自动开启')
    ap.add_argument('--qr','--pad-reader', action='store_true',help='启动四旋翼双尺度标记识别及 ROS 2 桥接')
    ap.add_argument('--pad-distance', type=float, help='仅用于 dock --start check，下视镜头至板面距离 0.1 到 15 米')
    ap.add_argument('--world', help='分区名、qinglan 全图或自定义世界 SDF 路径')
    ap.add_argument('--site',help='越野/山洞参考线的地面起点，如 steps_05、arch_bridge 或 cave_spine')
    ap.add_argument('--spawn', nargs=4, type=float, metavar=('X', 'Y', 'Z', 'YAW_DEG'), help='相对当前场景原点的出生位姿，米和度')
    ap.add_argument('--config', type=Path, help='地面平台 TOML 配置')
    ap.add_argument('--px4', type=Path, default=Path(os.getenv('PX4_HOME') or '~/PX4-Autopilot'),
                    help='PX4-Autopilot 源码根目录')
    ap.add_argument('--timeout', default=90, type=int, help='等待 Gazebo 飞行传感器的最长秒数')
    ap.add_argument('--overview', action='store_true', help='使用原地图相机')
    ap.add_argument('--headless', action='store_true', help='无 GUI，使用 EGL 渲染')
    ap.add_argument('--gazebo-only', action='store_true', help='仅检查模型，跳过 PX4 或车辆 ROS 2 节点')
    ap.add_argument('--generate-only', type=Path, metavar='DIR', help='只导出当前配置，仿真世界使用本机资源路径')
    add_arguments(ap)
    lifecycle.add_arguments(ap)
    args = ap.parse_args(argv)
    if args.list:
        print('载具与默认地图')
        for kind in (*VEHICLES,'dock','map','fleet'):
            print(f'  {kind:12} {DEFAULT_SCENE[kind]}')
        print('共享地图', ' '.join(sorted(f.stem for f in (ROOT/'worlds').glob('*.sdf')
                                       if not f.name.startswith('demo_'))))
        print('全图分区  ·  左下角 (X,Y)  ·  中心 (X,Y)  ·  单位 m')
        for key,z in regions().items():
            x,y=z['lower_left']
            print(f"  {key:11} ({x:5g}, {y:4g})   ({z['x']:5g}, {z['y']:4g})  {z['label']}")
        return 0
    if not args.kind:ap.error('请选择载具、map 或使用 --list')
    if args.kind=='fleet' and (args.world not in (None,'qinglan') or args.site or args.spawn or args.ros):
        ap.error('fleet 为全图静态展示，请直接执行 run.py fleet')
    if args.kind=='map' and (args.spawn or args.site or args.ros):
        ap.error('地图模式仅加载场景，请用 --world 指定地图')
    if args.ros1 and (args.ros or args.gazebo_only):
        ap.error('--ros1 已自带 Noetic 话题，不能与 --ros 或 --gazebo-only 同用')
    if args.rviz and (not args.ros1 or args.kind in ('map','fleet') or args.headless):
        ap.error('--rviz 需要 --ros1 动态载具及图形环境')
    if args.no_px4 and (not args.ros1 or args.kind not in ('quad','plane','dock')):
        ap.error('--no-px4 仅适用于 --ros1 quad/plane/dock')
    flight = args.kind in ('quad', 'plane', 'dock') and args.start != 'check'
    if args.dds and (args.ros1 or args.gazebo_only or not flight):
        ap.error('--dds 需要启用 PX4 的 Harmonic 飞行仿真，支持 quad、plane 和动态 dock')
    if args.mavros and (not args.ros1 or args.no_px4 or not flight):
        ap.error('--mavros 需要启用 PX4 的 --ros1 飞行仿真，支持 quad、plane 和动态 dock')
    if args.fcu_url is not None and not args.mavros:
        ap.error('--fcu-url 需要 --mavros')
    resolve_arguments(ap,args)
    if args.site:
        from terrain.sites import select
        if args.spawn:ap.error('--site 与 --spawn 二选一')
        try:args.world,args.spawn=select(args.kind,args.world,args.site)
        except ValueError as exc:ap.error(str(exc))
    if args.config and args.kind not in ('car','rover','dock',*NEW):
        ap.error('--config 仅用于地面平台和联合场景')
    if args.pad_distance is not None and (args.kind!='dock' or args.start!='check' or not .1<=args.pad_distance<=15.):
        ap.error('--pad-distance 仅支持 dock --start check，范围 0.1 到 15 米')
    if args.start and args.kind!='dock':
        ap.error('--start 仅用于 dock 联合场景')
    if args.qr and args.kind not in ('quad','dock'):
        ap.error('--qr 仅用于四旋翼下视相机')
    if args.gazebo_only and (args.ros or args.qr):
        ap.error('--gazebo-only 仅启动仿真，若需要 ROS 2 或板面识别请去掉此选项')
    if args.timeout < 1:
        ap.error('--timeout 必须为正数')
    lifecycle.configure(ap, args)
    selected = launch
    if args.ros1:
        from ros1.classic import launch as selected
    try:
        if args.generate_only:
            return selected(args, args.generate_only.expanduser().resolve())
        with tempfile.TemporaryDirectory(prefix='ql_fleet_') as d:
            return selected(args, Path(d))
    except KeyboardInterrupt:
        return 130
    except (ValueError, OSError, RuntimeError, ET.ParseError) as exc:
        print(f'无法启动：{exc}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
