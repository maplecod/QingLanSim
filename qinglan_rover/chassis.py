"""青岚 QL-02 差速底盘的 SDF 生成器。长度 m、质量 kg、角度 rad。

base_link 在驱动轮轴中心的地面投影，X 前、Y 左、Z 上。用于避障的
实体由主壳体、保险杠、轮胎和支承球组成，毫米级装饰与传感器只参与渲染。
"""
from __future__ import annotations
from math import atan2, cos, hypot, pi, sin, sqrt
from xml.etree import ElementTree as ET

TRACK = 0.478
RADIUS = 0.110
DRIVE_LIMITS = dict(max_linear=30., max_reverse=1.5, max_angular=2.2, max_wheel_speed=280.)
TIRE_WIDTH = 0.072
TIRE_MASS = 0.900
BODY_MASS = 13.200
BODY_SIZE = (0.600, 0.400, 0.180)
BUMPER_LENGTH = 0.640
ZERO = (0.0, 0.0, 0.0)
TILT_Y = (-pi / 2, 0.0, 0.0)
TILT_X = (0.0, pi / 2, 0.0)

# 工业色板。前白后红的灯条和车顶箭头标示局部 X 正向。
CARBON, RUBBER, TREAD = "1e2933", "10181f", "25313c"
STEEL, ALLOY, ICE = "516575", "a0b5bd", "ecf0e9"
TEAL, SEA, YELLOW = "087d7f", "08535c", "f6ac32"
RED, GLASS, SKY = "db4434", "0e263b", "48bed3"


def _fmt(seq):
    return " ".join(f"{x:.10g}" if abs(x) >= 1e-10 else "0" for x in seq)


def _tag(parent, tag, value=None, **attrs):
    n = ET.SubElement(parent, tag, attrs)
    if value is not None:
        n.text = str(value)
    return n


def _shape(node, kind, size, pos, rpy=ZERO):
    _tag(node, "pose", _fmt((*pos, *rpy)))
    shape = _tag(_tag(node, "geometry"), kind)
    if kind == "box":
        _tag(shape, "size", _fmt(size))
    else:
        _tag(shape, "radius", size[0])
        if kind == "cylinder":
            _tag(shape, "length", size[1])


def _visible(link, name, kind, size, color, pos, rpy=ZERO):
    item = _tag(link, "visual", name=name)
    _shape(item, kind, size, pos, rpy)
    material = _tag(item, "material")
    rgb = _fmt(c / 255 for c in bytes.fromhex(color)) + " 1"
    _tag(material, "ambient", rgb)
    _tag(material, "diffuse", rgb)
    _tag(material, "specular", "0.06 0.06 0.06 1")


def _collision(link, name, kind, size, pos, rpy=ZERO, mu=0.7):
    item = _tag(link, "collision", name=name)
    _shape(item, kind, size, pos, rpy)
    ode = _tag(_tag(_tag(item, "surface"), "friction"), "ode")
    _tag(ode, "mu", mu)
    _tag(ode, "mu2", mu)


def _inertial(link, mass, center, diagonal):
    inertial = _tag(link, "inertial")
    _tag(inertial, "pose", _fmt((*center, *ZERO)))
    _tag(inertial, "mass", mass)
    tensor = _tag(inertial, "inertia")
    for name, v in zip(("ixx", "iyy", "izz"), diagonal):
        _tag(tensor, name, f"{v:.10g}")
    for name in ("ixy", "ixz", "iyz"):
        _tag(tensor, name, 0)


def _body(model):
    base = _tag(model, "link", name="base_link")
    _tag(base, "pose", "0 0 0 0 0 0")
    # 底盘、电池和支承球合并为一刚体，按等效均匀长方体估算惯量。
    dx, dy, dz = BODY_SIZE
    _inertial(base, BODY_MASS, (0, 0, 0.165),
              [BODY_MASS * (a*a + b*b) / 12 for a, b in
               ((dy, dz), (dx, dz), (dx, dy))])
    _collision(base, "body_collision", "box", BODY_SIZE, (0, 0, 0.18))

    def box(name, pos, size, color, rpy=ZERO):
        _visible(base, name, "box", size, color, pos, rpy)

    def cyl(name, pos, r, length, color, rpy=ZERO):
        _visible(base, name, "cylinder", (r, length), color, pos, rpy)

    box("undertray", (0, 0, .112), (.578, .382, .044), CARBON)
    box("body_shell", (0, 0, .181), (.600, .400, .096), TEAL)
    box("rubber_seal", (0, 0, .233), (.596, .397, .009), CARBON)
    box("flight_deck", (0, 0, .253), (.590, .391, .034), ICE)
    box("lid_frame", (-.018, 0, .272), (.38, .298, .004), STEEL)
    box("lid", (-.018, 0, .275), (.371, .289, .003), CARBON)
    for i in range(6):
        box(f"lid_louvre_{i}", (-.185 + i*.018, 0, .278),
            (.009, .219, .003), STEEL)
    for s in (-1, 1):
        box(f"direction_{s}", (.107, s*.029, .278), (.078, .018, .003),
            YELLOW, (0, 0, -s*pi/4))
        box(f"deck_stripe_{s}", (0, s*.169, .271), (.55, .015, .002), TEAL)
        for i, x in enumerate((-.19, -.071, .064, .154)):
            cyl(f"lid_screw_{s}_{i}", (x, s*.133, .277), .004, .003, ALLOY)
        # 驱动轴仅用于显示，主轮碰撞体内侧距车壳 3 mm。
        cyl(f"axle_{s}", (0, s*.181, .110), .020, .044, STEEL, TILT_Y)
        for end in (-1, 1):
            tag = f"{s}_{end}"
            box("side_panel_"+tag, (s*.204, end*.201, .176),
                (.145, .005, .079), SEA)
            for j in range(4):
                box(f"grille_{tag}_{j}", (s*(.16+j*.022), end*.204, .176),
                    (.011, .003, .052), CARBON, (0, .30, 0))
            box("corner_guard_"+tag, (s*.288, end*.184, .181),
                (.026, .036, .137), CARBON)
            box("lamp_frame_"+tag, (s*.303, end*.128, .221),
                (.009, .093, .028), STEEL)
            box("lamp_"+tag, (s*.308, end*.128, .221),
                (.004, .078, .016), ICE if s > 0 else RED)
            box("bumper_end_"+tag, (s*.31, end*.16375, .141),
                (.020, .0385, .048), YELLOW)
        # 保险杠与支承球。支承球采用低摩擦球形滑块简化，不单独增加约束关节。
        p = (s*.31, 0, .141)
        size = (.020, .366, .046)
        box(f"bumper_{s}", p, (.020, .289, .046), RUBBER)
        _collision(base, f"bumper_collision_{s}", "box", size, p)
        p = (s*.234, 0, .04235)
        _visible(base, f"caster_{s}", "sphere", (.042,), ALLOY, p)
        _collision(base, f"caster_collision_{s}", "sphere", (.042,), p, mu=.014)
        cyl(f"caster_bearing_{s}", (s*.234, 0, .076), .045, .028, CARBON)
        cyl(f"caster_rim_{s}", (s*.234, 0, .061), .047, .006, STEEL)
    cyl("power_ring", (-.248, .102, .273), .023, .006, YELLOW)
    cyl("power_button", (-.248, .102, .280), .016, .008, RED)
    for i in range(4):
        box(f"charge_{i}", (-.248, -.073-.016*i, .272),
            (.035, .010, .004), SKY if i < 3 else STEEL)
    return base


def _wheel(model, side, sign, max_wheel_speed):
    """圆柱局部 Z 轴转至车体 +Y。两侧关节的正速度均使小车朝 +X 前进。"""
    name = side + "_wheel"
    wheel = _tag(model, "link", name=name)
    _tag(wheel, "pose", _fmt((0, sign*TRACK/2, RADIUS, *ZERO)))
    radial = TIRE_MASS*(3*RADIUS**2 + TIRE_WIDTH**2)/12
    _inertial(wheel, TIRE_MASS, ZERO, (radial, TIRE_MASS*RADIUS**2/2, radial))
    _collision(wheel, "tire_collision", "cylinder", (RADIUS, TIRE_WIDTH),
               ZERO, TILT_Y, mu=1.2)

    def disk(key, y, radius, width, color, x=0, z=0):
        _visible(wheel, key, "cylinder", (radius, width), color,
                 (x, sign*y, z), TILT_Y)

    disk("carcass", 0, .106, .069, RUBBER)
    disk("ring", .032, .089, .006, STEEL)
    disk("rim", .033, .082, .0046, ALLOY)
    disk("inner", .034, .070, .003, CARBON)
    disk("hub", .0345, .035, .0028, TEAL)
    disk("cap", .035, .016, .002, YELLOW)
    for i in range(6):
        t = i*pi/3
        x, z = sin(t), cos(t)
        _visible(wheel, f"spoke_{i}", "box", (.014, .003, .036),
                 STEEL, (.052*x, sign*.0345, .052*z), (0, t, 0))
        disk(f"bolt_{i}", .035, .0041, .002, ICE, .026*x, .026*z)
    for i in range(16):
        t = i*pi/8
        _visible(wheel, f"tread_{i}", "box", (.022, .071, .0055),
                 TREAD, (.1066*sin(t), 0, .1066*cos(t)), (0, t, 0))
    joint = _tag(model, "joint", name=name+"_joint", type="revolute")
    _tag(joint, "parent", "base_link")
    _tag(joint, "child", name)
    # SDF 关节默认位姿相对 child，因此轴心与轮心严格重合。
    axis = _tag(joint, "axis")
    _tag(axis, "xyz", "0 1 0")
    limit = _tag(axis, "limit")
    _tag(limit, "lower", "-1e16")
    _tag(limit, "upper", "1e16")
    _tag(limit, "velocity", max_wheel_speed)
    # 粘性阻尼在 30 m/s 时每轮约消耗 0.55 N·m，给加速与接触阻力留出扭矩。
    _tag(_tag(axis, "dynamics"), "damping", .002)


def make_chassis(name: str, limits=None) -> tuple[ET.Element, ET.Element]:
    """返回可直接加入 SDF 世界的 model 及其传感器安装 link。"""
    model = ET.Element("model", name=name, canonical_link="base_link")
    _tag(model, "static", "false")
    _tag(model, "self_collide", "false")
    base = _body(model)
    p = DRIVE_LIMITS if limits is None else limits
    _wheel(model, "left", 1, p["max_wheel_speed"])
    _wheel(model, "right", -1, p["max_wheel_speed"])
    controller = _tag(model, "plugin", filename="gz-sim-diff-drive-system",
                      name="gz::sim::systems::DiffDrive")
    for k, v in [
        ("left_joint", "left_wheel_joint"), ("right_joint", "right_wheel_joint"),
        ("wheel_separation", TRACK), ("wheel_radius", RADIUS),
        # 加速度由共用控制器限制。插件只限制速度，急停不会再被二次缓启动。
        ("min_linear_velocity", -p["max_reverse"]), ("max_linear_velocity", p["max_linear"]),
        ("min_angular_velocity", -p["max_angular"]), ("max_angular_velocity", p["max_angular"]),
        ("topic", "/rover/drive"), ("odom_topic", "/rover/odom"),
        ("tf_topic", "/rover/tf"), ("frame_id", "odom"),
        ("child_frame_id", "base_link"), ("odom_publish_frequency", 50),
    ]:
        _tag(controller, k, v)
    return model, base


def sensor_visual(base_link, kind, name, xyz, rpy_rad):
    """以每个测量中心为原点布置支架和外壳，视觉件不改变动力学估计。

    传感器前向为局部 +X，深度相机光学坐标变换另由上层发布。
    头部后退并为水平激光切面留空。任意安装角仍需自行检查整车遮挡。
    """
    roll, pitch, yaw = rpy_rad
    a, b = cos(yaw), sin(yaw)
    c, d = cos(pitch), sin(pitch)
    e, f = cos(roll), sin(roll)
    rot = ((a*c, a*d*f - b*e, a*d*e + b*f),
           (b*c, b*d*f + a*e, b*d*e - a*f), (-d, c*f, c*e))
    prefix = "mount_" + name + "_"

    def transform(v):
        return tuple(offset + sum(u*w for u, w in zip(row, v))
                     for offset, row in zip(xyz, rot))

    def box(tag, pt, size, paint):
        _visible(base_link, prefix+tag, "box", size, paint, transform(pt), rpy_rad)

    def disk(tag, pt, r, length, paint, forward=False):
        ang = rpy_rad
        if forward:
            # 与传感器局部 +X 对齐，圆柱绕自身轴的角度无关。
            x, y, z = (row[0] for row in rot)
            ang = (0, atan2(hypot(x, y), z), atan2(y, x))
        _visible(base_link, prefix+tag, "cylinder", (r, length),
                 paint, transform(pt), ang)

    if kind == "lidar":
        joint = (0, 0, -.084)
        disk("shoe", (0, 0, -.079), .052, .011, STEEL)
        disk("housing", (0, 0, -.064), .046, .021, TEAL)
        disk("seal", (0, 0, -.052), .047, .004, YELLOW)
        disk("lens", (0, 0, -.040), .044, .021, GLASS)
        disk("rim", (0, 0, -.028), .045, .004, SKY)
        disk("lid", (0, 0, -.022), .042, .009, CARBON)
        disk("label", (0, 0, -.016), .023, .003, TEAL)
        for i in range(4):
            disk(f"screw_{i}", (.034*cos(i*pi/2), .034*sin(i*pi/2), -.016),
                 .0024, .003, ICE)
    elif kind == "depth":
        joint = (-.036, 0, -.022)
        box("frame", (-.027, 0, 0), (.044, .144, .046), ALLOY)
        box("glass", (-.005, 0, 0), (.004, .139, .040), CARBON)
        box("foot", joint, (.031, .058, .013), STEEL)
        for i, pos in enumerate((-.052, 0, .052)):
            disk(f"trim_{i}", (-.003, pos, 0), .014, .0026, TEAL, True)
            disk(f"lens_{i}", (-.002, pos, 0), .011, .0018, GLASS, True)
            disk(f"iris_{i}", (-.001, pos, 0), .005, .0008, SKY, True)
        disk("light", (-.003, .024, .008), .002, .002, YELLOW, True)
    elif kind == "mmwave":
        joint = (-.042, 0, 0)
        box("frame", (-.025, 0, 0), (.035, .11, .058), CARBON)
        box("cover", (-.007, 0, 0), (.005, .103, .051), STEEL)
        box("face", (-.004, 0, 0), (.002, .092, .045), GLASS)
        box("id", (-.002, 0, -.017), (.001, .056, .003), YELLOW)
        for i in (-1, 1):
            disk(f"screw_{i}", (-.006, i*.048, .018), .002,
                 .004, ALLOY, True)
    else:
        raise ValueError("未知传感器外观类型 " + str(kind))

    # 将安装支架连到最近的车身位置。贴在面板上的毫米波外壳直接落座。
    p = transform(joint)
    anchor = [min(max(v, lo), hi) for v, lo, hi in
              zip(p, (-.289, -.185, .107), (.289, .185, .268))]
    x, y, z = (u-v for u, v in zip(p, anchor))
    length = sqrt(x*x + y*y + z*z)
    if length > .001:
        ang = (0, atan2(hypot(x, y), z), atan2(y, x))
        center = tuple((u+v)/2 for u, v in zip(p, anchor))
        radius = .019 if kind == "lidar" else .011
        _visible(base_link, prefix+"stem", "cylinder", (radius, length+.003),
                 STEEL, center, ang)
        _visible(base_link, prefix+"foot_ring", "cylinder", (radius*2.05, .019),
                 CARBON, anchor, ang)

