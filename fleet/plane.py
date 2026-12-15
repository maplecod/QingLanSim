"""青岚高翼测绘固定翼，Gazebo Harmonic + PX4 SITL 4003_gz_rc_cessna。

外形完全用参数化几何构建。米、千克、弧度。机头 +X，左翼 +Y，向上 +Z。
轮底距原点 0.150 m。平地推荐出生高度为地面高程 + 0.165 m。
质量、惯量与升阻力参考 PX4 的 rc_cessna。Harmonic 推进模型采用独立的等效静推 18 N。
https://github.com/PX4/PX4-gazebo-models/blob/947f75b2/models/rc_cessna/model.sdf
https://github.com/PX4/PX4-Autopilot/blob/d31c6923/ROMFS/px4fmu_common/init.d-posix/airframes/4003_gz_rc_cessna
"""
from math import atan2, hypot, pi
from xml.etree import ElementTree as ET

ZERO = (0, 0, 0)
X, Y, Z = (1, 0, 0), (0, 1, 0), (0, 0, 1)
ALONG_X, ALONG_Y = (0, pi / 2, 0), (-pi / 2, 0, 0)
WHITE, GRAPHITE, TEAL = "f3f6f2", "132838", "087c7d"
STEEL, ORANGE, GLASS = "9fb3bd", "ff762c", "215675"
RED, GREEN, BLACK = "ee373f", "24e997", "121a23"


def _add(node, key, value=None, **attrs):
    child = ET.SubElement(node, key, **attrs)
    if isinstance(value, (list, tuple)):
        child.text = " ".join(f"{n:.13g}" for n in value)
    elif value is not None:
        child.text = str(value)
    return child


def _fields(node, **kwargs):
    for k, v in kwargs.items():
        _add(node, k, v)


def _link(model, name, pos, mass, moments, rot=ZERO, com=ZERO):
    node = _add(model, "link", name=name)
    _add(node, "pose", pos + rot)
    inertial = _add(node, "inertial")
    _fields(inertial, pose=com + ZERO, mass=mass)
    a, b, c = moments
    _fields(_add(inertial, "inertia"), ixx=a, ixy=0, ixz=0, iyy=b, iyz=0, izz=c)
    return node


def _joint(model, name, child, axis=None, damping=0, limit=1e16):
    joint = _add(model, "joint", name=name, type="revolute" if axis else "fixed")
    _fields(joint, parent="base_link", child=child)
    if axis:
        a = _add(joint, "axis")
        _add(a, "xyz", axis)
        _fields(_add(a, "limit"), lower=-limit, upper=limit)
        _add(_add(a, "dynamics"), "damping", damping)


def _shape(link, name, geom, pos, dims, rgb, rot, lamp=False):
    """空颜色指定物理碰撞体，其余为独立的外观几何。"""
    node = _add(link, "visual" if rgb else "collision", name=name)
    _add(node, "pose", pos + rot)
    g = _add(_add(node, "geometry"), geom)
    if geom == "box":
        _add(g, "size", dims)
    elif geom == "cylinder":
        _fields(g, radius=dims[0], length=dims[1])
    else:
        _add(g, "radius", dims)
    if rgb:
        color = tuple(c / 255 for c in bytes.fromhex(rgb)) + (1,)
        shine = .42 if rgb == GLASS else .14
        m = _add(node, "material")
        _fields(m, ambient=color, diffuse=color, specular=(shine, shine, shine, 1))
        if lamp:
            _add(m, "emissive", color)
    return node


def _box(link, name, pos, dims, rgb, rot=ZERO):
    return _shape(link, name, "box", pos, dims, rgb, rot)


def _tube(link, name, pos, radius, length, rgb, rot=ZERO):
    return _shape(link, name, "cylinder", pos, (radius, length), rgb, rot)


def _ball(link, name, pos, radius, rgb, lamp=False):
    return _shape(link, name, "sphere", pos, radius, rgb, ZERO, lamp)


def _rod(link, name, start, end, radius, rgb):
    x, y, z = (b - a for a, b in zip(start, end))
    mid = tuple((a + b) * .5 for a, b in zip(start, end))
    rot = (0, atan2(hypot(x, y), z), atan2(y, x))
    _tube(link, name, mid, radius, hypot(x, y, z), rgb, rot)


def _fuselage(b):
    _box(b, "body_collision", (-.14, 0, 0), (.65, .08, .10), None)
    _box(b, "wing_collision", (-.01, 0, .07), (.1, 1, .01), None)
    _box(b, "tail_collision", (-.464, 0, .003), (.075, .324, .011), None)
    _box(b, "fin_collision", (-.472, 0, .066), (.054, .011, .113), None)
    # 各站位给出纵坐标、半宽、下缘和上缘。薄截面沿纵向插值形成收窄尾梁。
    stations = ((-.498, .009, -.008, .012), (-.34, .018, -.017, .026),
                (-.184, .035, -.035, .047), (-.115, .048, -.049, .068),
                (.044, .049, -.049, .068), (.096, .046, -.042, .032),
                (.158, .040, -.037, .030), (.193, .033, -.029, .026),
                (.208, .024, -.023, .022))
    idx = 0
    for a, d in zip(stations, stations[1:]):
        n = max(1, round((d[0] - a[0]) / .011))
        dx = (d[0] - a[0]) / n
        for i in range(n):
            x, w, lo, hi = (p + (q - p) * (i + .5) / n for p, q in zip(a, d))
            h = hi - lo
            # 上下盖比腰线收窄，机腹采用深蓝防污配色。
            _box(b, f"shell_{idx}", (x, 0, lo + .535*h), (dx, 2*w, .79*h), WHITE)
            _box(b, f"roof_{idx}", (x, 0, hi - .035*h), (dx, 1.77*w, .07*h), WHITE)
            _box(b, f"keel_{idx}", (x, 0, lo + .07*h), (dx, 1.76*w, .14*h), GRAPHITE)
            idx += 1
    _box(b, "windshield", (.070, 0, .052), (.067, .086, .006), GLASS, (0, .605, 0))
    _rod(b, "windshield_post", (.042, 0, .072), (.098, 0, .034), .0017, WHITE)
    _tube(b, "nose_collar", (.208, 0, 0), .023, .006, ORANGE, ALONG_X)
    _tube(b, "shaft", (.213, 0, 0), .006, .012, STEEL, ALONG_X)
    for tag, s in (("L", 1), ("R", -1)):
        _rod(b, f"post_{tag}", (.04, .044*s, .071), (.097, .044*s, .033), .003, WHITE)
        for i, (x, w) in enumerate(((.008, .073), (-.07, .068))):
            _box(b, f"frame_{tag}{i}", (x, .049*s, .037), (w, .003, .047), GRAPHITE)
            _box(b, f"glass_{tag}{i}", (x, .0505*s, .0375), (w-.006, .002, .040), GLASS)
        _box(b, f"handle_{tag}", (-.022, .050*s, .007), (.015, .0025, .003), STEEL)
        _box(b, f"cheatline_{tag}", (-.031, .0492*s, -.008), (.168, .002, .014), TEAL)
        _box(b, f"pinstripe_{tag}", (-.031, .0492*s, -.019), (.168, .002, .003), ORANGE)
        _rod(b, f"tail_sweep_{tag}", (-.114, .048*s, -.008), (-.185, .035*s, .009), .005, TEAL)
        _rod(b, f"tail_line_{tag}", (-.185, .035*s, .009), (-.405, .014*s, .012), .003, TEAL)
        for i in range(4):
            _box(b, f"vent_{tag}{i}", (.11 + .011*i, s*(.045-.001*i), .001),
                 (.005, .0025, .021), GRAPHITE, (0, -.32, 0))
    # 顶部 GNSS 整流罩。
    _tube(b, "patch", (0, 0, .093), .019, .008, WHITE)


def _wings(b):
    # 机翼固定段后缘 x=-0.070，所有活动翼面的铰链位于独立 link 原点。
    _box(b, "spar", (-.012, 0, .08), (.116, .99, .018), WHITE)
    _tube(b, "leading_edge", (.046, 0, .08), .009, .99, WHITE, ALONG_Y)
    _box(b, "carry_through", (-.087, 0, .08), (.034, .121, .011), WHITE)
    for tag, s, color in (("L", 1, RED), ("R", -1, GREEN)):
        for n, y, w, c in (("tip", .482, .028, TEAL), ("bar", .452, .014, ORANGE),
                           ("trim", .432, .005, GRAPHITE)):
            _box(b, f"{n}_{tag}", (-.012, y*s, .08), (.1162, w, .0186), c)
            _tube(b, f"{n}_edge_{tag}", (.046, y*s, .08), .0093, w, c, ALONG_Y)
        _ball(b, f"nav_{tag}", (.034, .496*s, .081), .0055, color, True)
        _rod(b, f"strut_{tag}", (-.02, .044*s, -.031), (-.007, .312*s, .073), .0035, GRAPHITE)
        _rod(b, f"brace_{tag}", (-.03, .045*s, -.029), (-.055, .245*s, .073), .002, WHITE)
        _box(b, f"rib_{tag}", (-.012, .309*s, .069), (.048, .012, .005), TEAL)
    _box(b, "tailplane", (-.454, 0, .003), (.09, .326, .012), WHITE)
    _tube(b, "tail_leading_edge", (-.409, 0, .003), .006, .326, WHITE, ALONG_Y)
    for tag, s in (("L", 1), ("R", -1)):
        _box(b, f"tail_tip_{tag}", (-.454, s*.155, .003), (.091, .017, .013), ORANGE)
    # 后掠垂尾，铰链旁留缝。
    for i in range(12):
        chord = .102 - .005*i
        color = TEAL if i < 8 else ORANGE if i == 9 else WHITE
        _box(b, f"fin_{i}", (-.499 + chord/2, 0, .015+i*.01), (chord, .012, .01), color)
    _ball(b, "beacon", (-.485, 0, .131), .0045, RED, True)


def _gear(model, b):
    for name, s in (("LeftWheel", 1), ("RightWheel", -1), ("CenterWheel", 0)):
        r, t = (.03 if s else .025), .01
        pos = (-.035, .13*s, -.12) if s else (.135, 0, -.125)
        if s:
            _rod(b, name+"_strut", (-.011, s*.036, -.043), pos, .005, TEAL)
            _rod(b, name+"_stay", (-.084, s*.035, -.042), pos, .0024, STEEL)
        else:
            _rod(b, "nose_damper", (.124, 0, -.03), (.132, 0, -.09), .0065, GRAPHITE)
            for side in (-1, 1):
                _rod(b, f"fork_{side}", (.132, 0, -.086), (.135, .008*side, -.125), .002, STEEL)
        ix = .05 * (3*r*r + t*t)/12
        w = _link(model, name, pos, .05, (ix, .025*r*r, ix))
        col = _tube(w, "wheel_contact", ZERO, r, t, None, ALONG_Y)
        _fields(_add(_add(_add(col, "surface"), "friction"), "ode"), mu=.8, mu2=.8)
        _tube(w, "rubber", ZERO, r, t, BLACK, ALONG_Y)
        _tube(w, "rim", ZERO, .58*r, t+.0015, STEEL, ALONG_Y)
        _tube(w, "hub", ZERO, .39*r, t+.002, GRAPHITE, ALONG_Y)
        _tube(w, "axle", ZERO, .15*r, t+.006, ORANGE, ALONG_Y)
        _joint(model, name+"Joint", name, Y, .000005)


def _plugin(model, file, plugin, **params):
    node = _add(model, "plugin", filename=f"gz-sim-{file}-system", name=f"gz::sim::systems::{plugin}")
    _fields(node, **params)
    return node


def _gimbal(model, base):
    """机鼻二轴云台。关节指令为弧度，零位沿机体 +X，左偏及下俯为正。"""
    # 前轮最前沿 x=0.160 m。中线支座将镜头置于轮前、桨盘下方。
    # 水平零位时镜头中心为 (0.206, 0, -0.120)，整个视锥从桨尖下通过。
    x, y = .186, 0.
    pitch_z = -.120
    yaw_z = pitch_z + .053
    root = "/plane/gimbal"
    # 支架上端嵌入机鼻收窄段，下端连接水平转台。支架计入机身质量。
    _box(base, "nose_mount_saddle", (.183, y, -.032), (.038, .032, .016), GRAPHITE)
    _box(base, "nose_mount_stem", (x, y, -.048), (.022, .023, .024), WHITE)
    _box(base, "nose_mount_core", (x, y, -.043), (.022, .023, .034), None)
    for s in (-1, 1):
        _rod(base, f"nose_mount_brace_{s}", (.166, .012*s, -.038),
             (.179, .012*s, -.059), .0025, TEAL)
    _tube(base, "gimbal_mount", (x, y, yaw_z+.0055), .019, .006, GRAPHITE)
    _tube(base, "mount_band", (x, y, yaw_z+.006), .0194, .0018, ORANGE)

    # 水平转台及 U 形叉架。两个 link 的 pose 均相对 model，关节原点在各自子 link。
    yaw = _link(model, "gimbal_yaw_link", (x, y, yaw_z), .012,
                (7e-6, 4.8e-6, 3.4e-6), com=(0, 0, -.023))
    _tube(yaw, "bearing", ZERO, .0195, .005, STEEL)
    _tube(yaw, "pan_motor", (0, 0, -.005), .018, .006, GRAPHITE)
    _tube(yaw, "pan_collision", (0, 0, -.003), .0195, .010, None)
    _box(yaw, "yoke", (0, 0, -.009), (.010, .039, .005), TEAL)
    for side in (-1, 1):
        side_y = side * .0175
        _box(yaw, f"arm_{side}", (0, side_y, -.031), (.008, .004, .044), TEAL)
        _box(yaw, f"arm_collision_{side}", (0, side_y, -.031), (.008, .004, .044), None)
        _tube(yaw, f"tilt_motor_{side}", (0, side_y, -.053), .006, .006, GRAPHITE, ALONG_Y)
        _tube(yaw, f"cap_{side}", (0, side * .021, -.053), .0038, .001, ORANGE, ALONG_Y)

    pitch = _link(model, "gimbal_pitch_link", (x, y, pitch_z), .018,
                  (1.5e-6, 1.9e-6, 1.9e-6))
    _ball(pitch, "camera_body", ZERO, .0145, WHITE)
    _ball(pitch, "camera_collision", ZERO, .0145, None)
    _tube(pitch, "barrel", (.013, 0, 0), .0075, .009, GRAPHITE, ALONG_X)
    _tube(pitch, "barrel_collision", (.015, 0, 0), .0075, .007, None, ALONG_X)
    _tube(pitch, "rim", (.017, 0, 0), .007, .002, STEEL, ALONG_X)
    _tube(pitch, "glass", (.018, 0, 0), .006, .001, GLASS, ALONG_X)

    # 绕机体 +Z 偏航后再绕局部 +Y 俯仰。镜头 +X 光轴随实际关节转动。
    # 限制速度以适配轻质云台，避免力矩 PID 驱动小惯量产生的振荡。
    for key, parent, child, axis, low, high, speed in (
            ("yaw", base, yaw, Z, -2*pi/3, 2*pi/3, 2*pi/3),
            ("pitch", yaw, pitch, Y, 0, pi/2, pi/2)):
        name = f"gimbal_{key}"
        joint = _add(model, "joint", name=name, type="revolute")
        _fields(joint, parent=parent.get("name"), child=child.get("name"))
        a = _add(joint, "axis")
        _add(a, "xyz", axis)
        _fields(_add(a, "limit"), lower=low, upper=high, velocity=speed)
        _plugin(model, "joint-position-controller", "JointPositionController",
                joint_name=name, topic=f"{root}/{key}_cmd", use_velocity_commands="true",
                cmd_max=speed, cmd_min=-speed)
    state = _plugin(model, "joint-state-publisher", "JointStatePublisher",
                    topic=f"{root}/joint_states")
    for name in ("gimbal_yaw", "gimbal_pitch"):
        _add(state, "joint_name", name)

    sensor = _add(pitch, "sensor", name="gimbal_camera", type="camera")
    frame = "plane_gimbal_optical"
    _fields(sensor, pose=(.020, 0, 0, 0, 0, 0), topic=f"{root}/image",
            gz_frame_id=frame, always_on="true", update_rate=30, visualize="false")
    camera = _add(sensor, "camera")
    _fields(camera, horizontal_fov=75*pi/180, optical_frame_id=frame,
            camera_info_topic=f"{root}/camera_info")
    _fields(_add(camera, "image"), width=1280, height=720, format="R8G8B8")
    _fields(_add(camera, "clip"), near=.01, far=1500)


def _propeller(model):
    # 电机施力沿自身 +Z，把转子绕 Y 旋转 90° 后，推力指向机头。
    rotor = _link(model, "rotor_puller", (.22, 0, 0), .005, (.0000197, .0000006, .000020), ALONG_X)
    _box(rotor, "prop_collision", ZERO, (.018, .22, .005), None)
    for s in (-1, 1):
        for i, (y, w, length, c) in enumerate(((.033, .016, .046, GRAPHITE),
                                                 (.074, .014, .037, BLACK),
                                                 (.096, .013, .008, WHITE),
                                                 (.105, .012, .01, ORANGE))):
            _box(rotor, f"blade_{s}_{i}", (0, s*y, 0), (w, length, .003), c, (0, .27*s, 0))
    _tube(rotor, "boss", ZERO, .017, .013, GRAPHITE)
    _tube(rotor, "ring", (0, 0, .008), .016, .003, ORANGE)
    _ball(rotor, "spinner", (0, 0, .009), .0155, WHITE)
    _joint(model, "rotor_puller_joint", "rotor_puller", Z)
    _plugin(model, "multicopter-motor-model", "MulticopterMotorModel",
            jointName="rotor_puller_joint", linkName="rotor_puller", turningDirection="cw",
            timeConstantUp=.0125, timeConstantDown=.025, maxRotVelocity=1000,
            motorConstant=1.8e-5, momentConstant=.016, commandSubTopic="command/motor_speed",
            motorNumber=0, rotorDragCoefficient=8.06428e-5, rollingMomentCoefficient=1e-6,
            rotorVelocitySlowdownSim=10, motorType="velocity")


def _surfaces(model):
    # 顺序为 PX4 的 Servo 1 至 Servo 6。area 是参考模型的等效气动面积，
    # cp 在机体系下给出。内部襟翼额外接入 4003 的第 5、6 路舵机。
    # 名称、关节、铰点、尺寸、压心、等效面积、零迎角补偿、舵效
    wing_a0 = .05984281113
    data = (
        ("left_elevon", "servo_0", (-.07, .4, .08), (.033, .190, .009), (-.05, .45, .05), .6, wing_a0, -.3),
        ("right_elevon", "servo_1", (-.07, -.4, .08), (.033, .190, .009), (-.05, -.45, .05), .6, wing_a0, -.3),
        ("elevator", "servo_2", (-.5, 0, 0), (.036, .319, .009), (-.5, 0, 0), .01, -.2, -4),
        ("rudder", "rudder_joint", (-.5, 0, .05), (.031, .008, .111), (-.5, 0, .05), .1, 0, .8),
        ("left_flap", "left_flap_joint", (-.07, .182, .08), (.033, .237, .009), (-.05, .15, .05), .6, wing_a0, -.1),
        ("right_flap", "right_flap_joint", (-.07, -.182, .08), (.033, .237, .009), (-.05, -.15, .05), .6, wing_a0, -.1),
    )
    for channel, (name, joint, hinge, dim, cp, area, a0, effectiveness) in enumerate(data):
        vertical = name == "rudder"
        x, y, z = dim
        center = (-x/2 - .001, 0, .023 if vertical else 0)
        mass = .002
        inertia = tuple(mass * v / 12 for v in (y*y+z*z, x*x+z*z, x*x+y*y))
        surf = _link(model, name, hinge, mass, inertia, com=center)
        _box(surf, "panel", center, dim, TEAL if vertical else WHITE)
        if vertical:
            _box(surf, "flash", (center[0], 0, .055), (x+.0005, y+.001, .010), ORANGE)
        elif channel < 2:
            s = 1 if channel == 0 else -1
            _box(surf, "wingtip", (center[0], .081*s, 0), (x+.0003, .028, z+.0005), TEAL)
            _box(surf, "stripe", (center[0], .052*s, 0), (x+.0003, .014, z+.0005), ORANGE)
        _joint(model, joint, name, Z if vertical else Y, 1, .78)
        _plugin(model, "joint-position-controller", "JointPositionController",
                joint_name=joint, sub_topic=f"servo_{channel}", p_gain=10)
        _plugin(model, "lift-drag", "LiftDrag", a0=a0, cla=4.752798721,
                cda=1.5 if channel < 2 else .6417112299, cma=0, alpha_stall=.3391428111,
                cla_stall=-3.85, cda_stall=-.9233984055, cma_stall=0, cp=cp, area=area,
                air_density=1.2041, forward=X, upward=Y if vertical else Z, link_name="base_link",
                control_joint_name=joint, control_joint_rad_to_cl=effectiveness)


def _sensors(model, base):
    # 名称决定 PX4 gz_bridge 订阅的完整路径。让 Gazebo 自动加上世界和实例名。
    def sensor(link, name, kind, rate):
        node = _add(link, "sensor", name=name, type=kind)
        _fields(node, always_on="true", update_rate=rate)
        return node

    def noise(parent, sigma, bias=None, tc=None):
        n = _add(parent, "noise", type="gaussian")
        _fields(n, mean=0, stddev=sigma)
        if bias is not None:
            _fields(n, dynamic_bias_stddev=bias, dynamic_bias_correlation_time=tc)

    sensor(base, "navsat_sensor", "navsat", 30)
    imu = _add(sensor(base, "imu_sensor", "imu", 250), "imu")
    gyro, accel = _add(imu, "angular_velocity"), _add(imu, "linear_acceleration")
    mag = _add(sensor(base, "magnetometer_sensor", "magnetometer", 100), "magnetometer")
    for axis in "xyz":
        noise(_add(gyro, axis), .0003394, 3.8785e-5, 1000)
        noise(_add(accel, axis), .004, .006, 300)
        noise(_add(mag, axis), 3e-7)  # 与四旋翼统一，默认单位为特斯拉
    baro = sensor(base, "air_pressure_sensor", "air_pressure", 50)
    noise(_add(_add(baro, "air_pressure"), "pressure"), .01)
    pitot = _link(model, "airspeed_link", (.082, .216, .068), .015, (.00001,)*3)
    _joint(model, "airspeed_joint", "airspeed_link")
    _tube(pitot, "pitot", (-.017, 0, 0), .0019, .046, STEEL, ALONG_X)
    _box(pitot, "bracket", (-.039, 0, .003), (.012, .006, .012), GRAPHITE)
    sensor(pitot, "air_speed", "air_speed", 50)


def build() -> ET.Element:
    model = ET.Element("model", name="ql_plane")
    _fields(model, static="false", self_collide="false")
    base = _link(model, "base_link", ZERO, 1.50, (.197563, .1458929, .1477))
    _fuselage(base)
    _wings(base)
    _gear(model, base)
    _gimbal(model, base)
    _sensors(model, base)
    _surfaces(model)
    _propeller(model)
    return model
