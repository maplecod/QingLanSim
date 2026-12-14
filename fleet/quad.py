"""QL-04 四旋翼调查平台，SDF 模型生成器。长度 m、质量 kg、角度 rad。

原创外形，坐标为 Gazebo 机体 FLU，机头 +X。飞控使用 PX4 SITL 的
4001_gz_x500。动力学参考参数与接口对应 PX4 官方公开模型。
https://github.com/PX4/PX4-gazebo-models/blob/main/models/x500_base/model.sdf
https://github.com/PX4/PX4-gazebo-models/blob/main/models/x500/model.sdf
https://github.com/PX4/PX4-Autopilot/blob/main/ROMFS/px4fmu_common/init.d-posix/airframes/4001_gz_x500

将 model 放在平地 z=0.24 m 处。滑橇最低点相对机身为 -0.23 m。
"""
from math import pi, cos, sin, atan2, hypot
from xml.etree import ElementTree as ET

# 顺序与 PX4 的 Motor 1 至 Motor 4 一致。PX4 的 FRD 机体系 Y 正向为右，
# Gazebo 的 FLU 机体系则以左为正，故下方 Y 与 CA_ROTORn_PY 的符号相反。
MOTORS = ((.174, -.174, 'ccw'), (-.174, .174, 'ccw'),
          (.174, .174, 'cw'), (-.174, -.174, 'cw'))
ARM_Z = .060
ROTOR_RADIUS = .13962
ZERO = (0., 0., 0.)
WHITE, ASH, GRAPHITE = 'f2f5ec', 'b3c3c8', '172833'
CARBON, STEEL, COPPER = '2b404b', '7b9199', 'c47940'
TEAL, MINT, ORANGE = '087c7d', '4ec5bd', 'ff762c'
GLASS, RED, GREEN = '16374d', 'ef4843', '28db99'


def _fmt(seq):
    return ' '.join(f'{v:.13g}' for v in seq)


def _tag(parent, key, value=None, **attrs):
    e = ET.SubElement(parent, key, **attrs)
    if value is not None:
        e.text = str(value)
    return e


def _shape(link, name, kind, p, dims, color, rpy=ZERO, *, solid=False,
           visible=True, lamp=False):
    """装饰件和参与碰撞的主体分开，视觉件不重复增加质量。"""
    for tag, enabled in (('visual', visible), ('collision', solid)):
        if not enabled:
            continue
        obj = _tag(link, tag, name=name + ('_collision' if tag == 'collision' else ''))
        _tag(obj, 'pose', _fmt((*p, *rpy)))
        geom = _tag(_tag(obj, 'geometry'), kind)
        if kind == 'cylinder':
            _tag(geom, 'radius', dims[0])
            _tag(geom, 'length', dims[1])
        else:
            _tag(geom, 'size', _fmt(dims))
        if tag == 'visual':
            mat = _tag(obj, 'material')
            rgba = _fmt([v / 255. for v in bytes.fromhex(color)] + [1.])
            for key in ('ambient', 'diffuse'):
                _tag(mat, key, rgba)
            _tag(mat, 'specular', '.11 .13 .15 1')
            if lamp:
                _tag(mat, 'emissive', rgba)
        elif name.startswith('skid_'):
            ode = _tag(_tag(_tag(obj, 'surface'), 'friction'), 'ode')
            _tag(ode, 'mu', .85)
            _tag(ode, 'mu2', .85)


def _box(link, name, p, dims, col, rpy=ZERO, **kwargs):
    _shape(link, name, 'box', p, dims, col, rpy, **kwargs)


def _disk(link, name, p, r, h, col, rpy=ZERO, **kwargs):
    _shape(link, name, 'cylinder', p, (r, h), col, rpy, **kwargs)


def _tube(link, name, start, stop, radius, col, solid=False):
    dx, dy, dz = (v - u for u, v in zip(start, stop))
    p = tuple((u + v) * .5 for u, v in zip(start, stop))
    angles = (0., atan2(hypot(dx, dy), dz), atan2(dy, dx))
    _disk(link, name, p, radius, hypot(dx, dy, dz), col, angles, solid=solid)


def _inertia(link, mass, diag):
    part = _tag(link, 'inertial')
    _tag(part, 'mass', mass)
    tensor = _tag(part, 'inertia')
    for axis, v in zip(('xx', 'yy', 'zz', 'xy', 'xz', 'yz'), (*diag, 0, 0, 0)):
        _tag(tensor, 'i' + axis, v)


def _sensor_suite(link):
    """传感器名称须与 PX4 gz_bridge 查找路径吻合，避免覆盖 Gazebo 默认话题。"""
    def sensor(kind, hz):
        s = _tag(link, 'sensor', name=kind + '_sensor', type=kind)
        _tag(s, 'gz_frame_id', 'base_link')
        _tag(s, 'always_on', 'true')
        _tag(s, 'update_rate', hz)
        return s

    def gaussian(elem, sigma):
        n = _tag(elem, 'noise', type='gaussian')
        _tag(n, 'mean', 0)
        _tag(n, 'stddev', sigma)

    imu = _tag(sensor('imu', 250), 'imu')
    for kind, sigmas in [('angular_velocity', (.0008726646,) * 3),
                         ('linear_acceleration', (.00637, .00637, .00686))]:
        section = _tag(imu, kind)
        for axis, val in zip('xyz', sigmas):
            gaussian(_tag(section, axis), val)
    baro = _tag(sensor('air_pressure', 50), 'air_pressure')
    gaussian(_tag(baro, 'pressure'), 3.)
    mag = _tag(sensor('magnetometer', 100), 'magnetometer')
    # 世界磁力计系统使用特斯拉，与 PX4 的 server.config 一致。
    for axis in 'xyz':
        gaussian(_tag(mag, axis), 3e-7)
    sensor('navsat', 30)


def _cabin(b):
    _box(b, 'deck', (0, 0, -.012), (.201, .128, .036), CARBON, solid=True)
    _box(b, 'upper_shell', (.005, 0, .020), (.166, .113, .034), WHITE, solid=True)
    _box(b, 'canopy', (.012, 0, .042), (.133, .090, .014), TEAL)
    _box(b, 'spine', (.015, 0, .050), (.064, .043, .004), GRAPHITE)
    _box(b, 'chin', (.095, 0, .019), (.026, .085, .030), TEAL, (0, .29, 0))
    _box(b, 'nose_band', (.107, 0, .017), (.005, .079, .013), GRAPHITE, (0, .29, 0))
    _box(b, 'aft_band', (-.087, 0, .015), (.024, .093, .026), ASH, (0, -.25, 0))
    _box(b, 'battery_case', (-.009, 0, -.053), (.151, .090, .048), GRAPHITE, solid=True)
    _box(b, 'battery_lid', (-.009, 0, -.079), (.151, .087, .006), TEAL)
    for sign in (-1, 1):
        n = 'left' if sign > 0 else 'right'
        _box(b, n + '_rubber', (.004, .057 * sign, .010), (.16, .004, .004), GRAPHITE)
        _box(b, n + '_inlay', (.005, .051 * sign, .038), (.122, .006, .003), ORANGE)
        _box(b, n + '_stripe', (.060, .011 * sign, .050), (.028, .006, .002), WHITE,
             (0., 0., -sign * .79))
        _box(b, n + '_head', (.110, .025 * sign, .019), (.003, .015, .006), MINT,
             (0., .29, 0.), lamp=True)
        _box(b, n + '_aft_beacon', (-.101, .033 * sign, .013), (.004, .017, .008),
             ORANGE, lamp=True)
        _box(b, n + '_clasp', (.040 * sign - .008, 0, -.054), (.018, .096, .058), CARBON)
        _box(b, n + '_clasp_tab', (.040 * sign - .008, 0, -.084), (.016, .037, .004), ORANGE)
        for j in range(5):
            _box(b, n + f'_vent_{j}', (.013 * j - .033, .058 * sign, .0215),
                 (.006, .003, .012), GRAPHITE, (0., .3, 0.))
        for side in (-1, 1):
            _disk(b, f'{n}_screw_{side}', (.005 + side * .073, sign * .046, .0385),
                  .0028, .003, STEEL)
    # 折叠天线座及定位圆盘均作机械外观，导航测量统一定义在 base_link。
    _disk(b, 'gnss_stem', (-.043, 0, .068), .007, .046, CARBON, solid=True)
    _disk(b, 'gnss_guard', (-.043, 0, .090), .031, .008, GRAPHITE)
    _disk(b, 'gnss_core', (-.043, 0, .095), .030, .005, ORANGE)
    _disk(b, 'gnss_dome', (-.043, 0, .102), .029, .010, WHITE)
    _disk(b, 'gnss_cap', (-.043, 0, .1075), .023, .003, WHITE)
    _disk(b, 'gnss_mark', (-.043, 0, .1095), .007, .002, TEAL)
    _disk(b, 'gnss_envelope', (-.043, 0, .09825), .031, .0245, WHITE, solid=True, visible=False)
    for j in range(4):
        _box(b, f'battery_status_{j}', (.033 - j * .011, 0, .0535),
             (.006, .021, .003), MINT if j < 3 else ORANGE, lamp=True)


def _inspection_payload(b):
    """上下视激光测量及机腹中心成像，设备质量包含在原有 2 kg 机体预算内。

    Gazebo 的测量方向为局部 +X。机体 FLU 下，绕 Y 轴转 -90° 时朝上，
    转 +90° 时朝下。机腹镜头图像上方指向机头，右方指向机身右侧。
    """
    # 机腹一体化支座，镜头与下视雷达窗口齐平，均低于机身、高于滑橇。
    _box(b, 'instrument_tray', (-.030, 0, -.091), (.127, .072, .012), STEEL, solid=True)
    _box(b, 'camera_case', (0, 0, -.112), (.059, .059, .032), WHITE, solid=True)
    _disk(b, 'camera_bezel', (0, 0, -.132), .025, .010, CARBON)
    _disk(b, 'camera_seal', (0, 0, -.138), .023, .003, ORANGE)
    _disk(b, 'camera_glass', (0, 0, -.1415), .020, .004, GLASS)
    _disk(b, 'camera_objective', (0, 0, -.144), .013, .002, TEAL)
    _disk(b, 'camera_envelope', (0, 0, -.1365), .025, .017, CARBON, solid=True, visible=False)

    for suffix, x, z, sign in [('up', .041, .118, 1), ('down', -.062, -.148, -1)]:
        name = 'lidar_' + suffix
        if sign > 0:
            _disk(b, 'lidar_up_mount', (x, 0, .065), .015, .038, GRAPHITE, solid=True)
            _disk(b, 'lidar_up_collar', (x, 0, .073), .016, .006, ORANGE)
        else:
            _disk(b, 'lidar_down_mount', (x, 0, -.106), .018, .020, GRAPHITE, solid=True)
        _box(b, name + '_shell', (x, 0, z-sign*.022), (.050, .060, .028), TEAL, solid=True)
        _box(b, name + '_band', (x, 0, z-sign*.011), (.051, .061, .004), ORANGE)
        _box(b, name + '_trim', (x, 0, z-sign*.007), (.046, .056, .004), GRAPHITE)
        _box(b, name + '_port', (x, 0, z-sign*.004), (.034, .047, .002), GLASS)
        for j in (-1, 1):
            _box(b, name + f'_aperture_{j}', (x+j*.007, 0, z-sign*.0025),
                 (.008, .035, .001), MINT)
        scan_sensor = _tag(b, 'sensor', name=name, type='gpu_lidar')
        _tag(scan_sensor, 'pose', _fmt((x, 0, z, 0, -sign*pi/2, 0)))
        _tag(scan_sensor, 'topic', '/quad/lidar/' + suffix)
        _tag(scan_sensor, 'gz_frame_id', 'quad_' + name)
        _tag(scan_sensor, 'always_on', 'true')
        _tag(scan_sensor, 'update_rate', 20)
        _tag(scan_sensor, 'visualize', 'false')
        lidar = _tag(scan_sensor, 'lidar')
        scan = _tag(lidar, 'scan')
        # 两轴均用奇数采样点，正中央那一束即传感器的法向测距。
        for direction, count, degrees in [('horizontal', 145, 72), ('vertical', 25, 48)]:
            axis = _tag(scan, direction)
            half = degrees*pi/360
            _tag(axis, 'samples', count)
            _tag(axis, 'resolution', 1)
            _tag(axis, 'min_angle', -half)
            _tag(axis, 'max_angle', half)
        ranges = _tag(lidar, 'range')
        _tag(ranges, 'min', .035)
        _tag(ranges, 'max', 30.)
        _tag(ranges, 'resolution', .005)
        noise = _tag(lidar, 'noise')
        _tag(noise, 'type', 'gaussian')
        _tag(noise, 'mean', 0.)
        _tag(noise, 'stddev', .005)

    cam = _tag(b, 'sensor', name='landing_camera', type='camera')
    _tag(cam, 'pose', _fmt((0, 0, -.148, 0, pi/2, 0)))
    _tag(cam, 'topic', '/quad/landing/image')
    _tag(cam, 'gz_frame_id', 'quad_landing_optical')
    _tag(cam, 'always_on', 'true')
    _tag(cam, 'update_rate', 20)
    _tag(cam, 'visualize', 'false')
    camera = _tag(cam, 'camera')
    _tag(camera, 'horizontal_fov', 88*pi/180)
    image = _tag(camera, 'image')
    _tag(image, 'width', 960)
    _tag(image, 'height', 720)
    _tag(image, 'format', 'R8G8B8')
    clip = _tag(camera, 'clip')
    _tag(clip, 'near', .025)
    _tag(clip, 'far', 50.)
    _tag(camera, 'optical_frame_id', 'quad_landing_optical')
    _tag(camera, 'camera_info_topic', '/quad/landing/camera_info')



def _undercarriage(b):
    for side in [-1, 1]:
        n = 'port' if side > 0 else 'stbd'
        y = side * .133
        _tube(b, 'skid_' + n, (-.143, y, -.22), (.143, y, -.22), .010, GRAPHITE, True)
        for end in [-1, 1]:
            label = f'{n}_{end}'
            root = (end * .073, side * .054, -.025)
            tip = (end * .095, y, -.217)
            _tube(b, 'strut_' + label, root, tip, .008, CARBON, True)
            _tube(b, 'strut_joint_' + label, root,
                  (end * .076, side * .066, -.055), .0115, TEAL)
            _tube(b, 'brace_' + label, (end * .024, side * .047, -.035),
                  (end * .085, side * .100, -.137), .004, ASH)
            _tube(b, 'sleeve_' + label, (end * .085, y, -.219),
                  (end * .108, y, -.219), .011, STEEL)
            _tube(b, 'skid_tip_' + label, (end * .142, y, -.220),
                  (end * .161, y, -.209), .009, ORANGE if end == 1 else TEAL)


def _arm(b, i, x, y):
    n = f'm{i}_'
    theta = atan2(y, x)
    length = hypot(x, y)
    def pos(r, z=0., offset=0.):
        return (r*cos(theta)-offset*sin(theta), r*sin(theta)+offset*cos(theta), z)
    _tube(b, n+'boom', pos(.05), pos(length), .0125, CARBON, True)
    _tube(b, n+'power', pos(.078, -.003, .010), pos(length, -.003, .010), .003, ORANGE)
    _tube(b, n+'white', pos(.080), pos(.126), .014, WHITE)
    _tube(b, n+'band', pos(.126), pos(.137), .014, TEAL)
    _tube(b, n+'outer', pos(.203), pos(.225), .014, ORANGE if x > 0 else TEAL)
    _box(b, n+'hinge', pos(.079), (.046, .035, .031), GRAPHITE, (0., 0., theta))
    _disk(b, n+'bracket', (x, y, -.004), .025, .024, TEAL, solid=True)
    _disk(b, n+'motor', (x, y, .017), .019, .026, GRAPHITE)
    _disk(b, n+'copper', (x, y, .021), .0199, .007, COPPER)
    _disk(b, n+'beacon_mount', (x, y, -.020), .019, .009, GRAPHITE)
    _disk(b, n+'beacon', (x, y, -.026), .016, .005, RED if y > 0 else GREEN, lamp=True)
    _disk(b, n+'diffuser', (x, y, -.029), .011, .002, ASH)


def _rotor(m, i, x, y, direction):
    n = 'rotor_' + str(i)
    r = _tag(m, 'link', name=n)
    phase = (.45, -.72, 1.19, -.38)[i]
    _tag(r, 'pose', _fmt((x,y,ARM_Z,0,0,phase)))
    _inertia(r, .016076923076923075,
             (3.8464910484e-7, 2.61158516917e-5, 2.64985823471e-5))
    _disk(r, 'motor_bell', (0,0,-.028), .0205, .017, STEEL)
    _disk(r, 'bell_rim', (0,0,-.021), .0208, .004, GRAPHITE)
    _disk(r, 'axle', (0,0,-.008), .006, .025, ASH)
    _disk(r, 'hub', ZERO, .015, .011, GRAPHITE)
    _disk(r, 'lock', (0,0,.0072), .008, .005, ORANGE if x > 0 else MINT)
    _disk(r, 'fastener', (0,0,.010), .0035, .002, ASH)
    # 每片桨叶分为四段，前缘向外渐收。相邻电机轴距 348 mm。
    sign = 1 if direction == 'ccw' else -1
    for side in (0,1):
        a = pi * side
        for j, (start, stop, chord, sweep, twist) in enumerate([
                (.011, .045, .016, 0., .23), (.044,.092,.021,.001,.16),
                (.091,.127,.016,-.0015,.11), (.126,.139,.011,-.003,.08)]):
            u = (start + stop) * .5
            v = sweep * sign
            p = (u*cos(a) - v*sin(a), u*sin(a)+v*cos(a), 0)
            _box(r, f'blade_{side}_{j}', p, (stop-start, chord, .0025),
                 GRAPHITE if j < 3 else ORANGE, (twist*sign, 0, a))
    _box(r, 'span', ZERO, (ROTOR_RADIUS*2,.019,.003), GRAPHITE,
         solid=True, visible=False)
    joint = _tag(m,'joint',name=n+'_joint',type='revolute')
    _tag(joint,'parent','base_link')
    _tag(joint,'child',n)
    axis = _tag(joint,'axis')
    _tag(axis,'xyz','0 0 1')
    limit = _tag(axis,'limit')
    _tag(limit,'lower','-1e16')
    _tag(limit,'upper','1e16')


def _actuator(m,i,direction):
    # 每个插件只取 PX4 电机数组的一个通道，不在仿真模型中再加姿态控制。
    plugin = _tag(m, 'plugin', filename='gz-sim-multicopter-motor-model-system',
                  name='gz::sim::systems::MulticopterMotorModel')
    for k, v in (
        ('jointName', f'rotor_{i}_joint'), ('linkName', f'rotor_{i}'),
        ('turningDirection', direction), ('motorNumber', i),
        ('commandSubTopic', 'command/motor_speed'), ('motorType', 'velocity'),
        ('maxRotVelocity',1000.), ('timeConstantUp',.0125), ('timeConstantDown',.025),
        ('motorConstant',8.54858e-6), ('momentConstant',.016),
        ('rotorDragCoefficient',8.06428e-5), ('rollingMomentCoefficient',1e-6),
        ('rotorVelocitySlowdownSim',10.)):
        _tag(plugin, k, v)


def build():
    """返回可嵌入 SDF world 的动态四旋翼 model，出生位姿由世界组装器给定。"""
    m = ET.Element('model',name='ql_quad',canonical_link='base_link')
    _tag(m,'static','false')
    _tag(m,'self_collide','false')
    base = _tag(m,'link',name='base_link')
    _tag(base,'pose','0 0 0 0 0 0')
    _inertia(base,2.,(.02166666666667, .02166666666667, .04))
    _cabin(base)
    _undercarriage(base)
    for i,(x,y,_) in enumerate(MOTORS):
        _arm(base,i,x,y)
    _sensor_suite(base)
    _inspection_payload(base)
    for i,(x,y,turn) in enumerate(MOTORS):
        _rotor(m,i,x,y,turn)
    for i,(_,_,turn) in enumerate(MOTORS):
        _actuator(m,i,turn)
    return m


