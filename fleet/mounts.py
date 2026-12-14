"""四轮巡检车的传感器外观和安装支架。"""
from math import atan2, cos, hypot, pi, sin, sqrt
from xml.etree import ElementTree as ET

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


def sensor_visual(base_link, kind, name, xyz, rpy_rad, *, bracket=True):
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
        disk("housing", (0, 0, -.051), .046, .046, TEAL)
        disk("seal", (0, 0, -.028), .047, .004, YELLOW)
        # 光学中心和测量面一致，外壳不穿过水平扫描狭缝。
        disk("lens_lower", (0, 0, -.014), .044, .023, GLASS)
        disk("lens_upper", (0, 0, .008), .044, .011, GLASS)
        disk("rim", (0, 0, .015), .045, .003, SKY)
        disk("lid", (0, 0, .020), .043, .007, CARBON)
        disk("label", (0, 0, .024), .023, .002, TEAL)
        for i in range(4):
            disk(f"screw_{i}", (.034*cos(i*pi/2), .034*sin(i*pi/2), .024),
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

    if not bracket:
        return  # 大车和腿式机身自带安装面，不复用巡检车斜撑。
    # 将安装支架连到最近的车身位置。贴在面板上的毫米波外壳直接落座。
    p = transform(joint)
    anchor = [min(max(v, lo), hi) for v, lo, hi in
              zip(p, (-.214, -.185, .12), (.934, .185, .398))]
    # 两角采用沿车体边缘伸出的斜支架，固定点在承力底板上。
    # 对齐水平后外壳和支架也参与物理碰撞，射线从光学窗口发出。
    if kind == "lidar" and abs(p[1]) > .27 and p[2] > .395 and abs(roll)+abs(pitch)<1e-8:
        side = 1 if p[1] > 0 else -1
        anchor = [min(max(p[0],-.142),.862),side*.236,.375]
        box_size = (.067,.063,.018)
        _visible(base_link,prefix+"base_plate","box",box_size,CARBON,anchor)
        for key,dz,radius,height in (("body",-.044,.048,.081),("cap",.014,.045,.022)):
            hull=_tag(base_link,"collision",name=prefix+key)
            _shape(hull,"cylinder",(radius,height),transform((0,0,dz)),rpy_rad)
    if kind == "lidar" and .17 <= p[0] <= .55 and abs(p[1]) <= .18:
        anchor[2] = .62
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
