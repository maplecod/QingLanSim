"""青岚双足、四足关节模型。米、千克、弧度，+X 前、+Y 左、+Z 上。

根刚体在骨盆或躯干中心。各 link 的零位原点即其转轴中心，故关节无需额外
位姿。腿杆的初始弯曲由关节位置和零件造型表达，所有转轴在零位均对齐模型轴。
外观、碰撞、惯性分开建模。惯性采用质心处等效长方体的主惯量。
"""
from math import atan2, hypot, pi
from xml.etree import ElementTree as ET

HEIGHT = {"humanoid": .88, "quadruped": .46}
ZERO = (0., 0., 0.)
X, Y, Z = (0., pi/2, 0.), (-pi/2, 0., 0.), ZERO
AXES = {"roll": "1 0 0", "pitch": "0 1 0", "yaw": "0 0 1"}

# 白瓷与深蓝关节、青色识别带；四足采用赭黄护甲。
SHELL, FROST, STEEL = "ebf2f4", "b9cbd4", "688092"
INK, CARBON, RUBBER = "21374a", "112332", "10171e"
JADE, LIGHT, LENS = "00a99f", "59ede3", "092034"
AMBER, YELLOW, RED = "f49026", "ffc458", "fc5d50"


def _fmt(items):
    return " ".join(f"{v:.12g}" if abs(v) > 1e-12 else "0" for v in items)


def _add(parent, tag, value=None, **kwargs):
    child = ET.SubElement(parent, tag, **kwargs)
    if value is not None:
        child.text = str(value)
    return child


def _joint(model, name, parent, child, limits, effort, velocity):
    j = _add(model, "joint", name=name, type="revolute")
    _add(j, "parent", parent.node.get("name"))
    _add(j, "child", child.node.get("name"))
    a = _add(j, "axis")
    _add(a, "xyz", AXES[name.split("_")[-1]])
    limit = _add(a, "limit")
    for key, val in zip(("lower", "upper", "effort", "velocity"), (*limits, effort, velocity)):
        _add(limit, key, val)
    # 随执行器尺度增大轴阻尼，零角参考由外部关节控制器维持。
    _add(_add(a, "dynamics"), "damping", f"{effort * .004:.6g}")


class _Body:
    """一个刚体上的局部零件，rot 采用 SDF 的 RPY 定义。"""
    def __init__(self, model, name, origin, mass, extent, com=ZERO):
        self.model, self.origin = model, origin
        self.node = _add(model, "link", name=name)
        _add(self.node, "pose", _fmt((*origin, *ZERO)))
        inertia = _add(self.node, "inertial")
        _add(inertia, "pose", _fmt((*com, *ZERO)))
        _add(inertia, "mass", mass)
        tensor = _add(inertia, "inertia")
        x, y, z = extent
        for key, value in zip(("ixx", "iyy", "izz"), (y*y+z*z, x*x+z*z, x*x+y*y)):
            _add(tensor, key, f"{mass*value/12:.12g}")
        for key in ("ixy", "ixz", "iyz"):
            _add(tensor, key, 0)

    def motor(self, name, offset, mass, extent, limits, effort, speed, com=ZERO):
        origin = tuple(x+d for x, d in zip(self.origin, offset))
        out = _Body(self.model, name+"_link", origin, mass, extent, com)
        _joint(self.model, name, self, out, limits, effort, speed)
        return out

    def part(self, name, shape, pos, size, paint, rot=ZERO, mu=.75):
        tag = "visual" if paint else "collision"
        el = _add(self.node, tag, name=tag[0]+"_"+name)
        _add(el, "pose", _fmt((*pos, *rot)))
        g = _add(_add(el, "geometry"), shape)
        if shape == "box":
            _add(g, "size", _fmt(size))
        else:
            _add(g, "radius", size[0])
            if shape == "cylinder":
                _add(g, "length", size[1])
        if paint:
            mat = _add(el, "material")
            rgb = _fmt(v/255 for v in bytes.fromhex(paint))
            _add(mat, "ambient", rgb+" 1")
            _add(mat, "diffuse", rgb+" 1")
            _add(mat, "specular", "0.10 0.12 0.14 1")
            if paint == LIGHT:
                _add(mat, "emissive", "0.035 0.46 0.44 1")
        else:
            ode = _add(_add(_add(el, "surface"), "friction"), "ode")
            _add(ode, "mu", mu)
            _add(ode, "mu2", mu)

    def box(self, name, pos, size, paint, rot=ZERO, mu=.75):
        self.part(name, "box", pos, size, paint, rot, mu)

    def cyl(self, name, pos, r, length, paint, rot=Z):
        self.part(name, "cylinder", pos, (r, length), paint, rot)

    def ball(self, name, pos, r, paint, mu=.75):
        self.part(name, "sphere", pos, (r,), paint, mu=mu)

    def bar(self, name, start, end, width, depth, paint):
        # 两个端点位于同一 XZ 平面。局部 z 方向沿杆轴，厚度沿 y。
        dx, dz = end[0]-start[0], end[2]-start[2]
        mid = tuple((a+b)/2 for a, b in zip(start, end))
        self.box(name, mid, (width, depth, hypot(dx, dz)), paint, (0., atan2(dx, dz), 0.))

    def hub(self, side, radius, half, color):
        """横向减速器，外端面有同轴盖板和锁紧螺钉。"""
        self.cyl("rotor", ZERO, radius, 2*half, INK, Y)
        self.cyl("rim", (0, side*(half+.002), 0), radius*.91, .006, STEEL, Y)
        self.cyl("cap", (0, side*(half+.006), 0), radius*.74, .005, color, Y)
        self.cyl("axle", (0, side*(half+.010), 0), radius*.34, .005, CARBON, Y)
        for i, d in enumerate((-1, 1)):
            self.cyl("bolt_"+str(i), (0, side*(half+.010), d*radius*.54), radius*.069, .004, FROST, Y)


def _human_body(model):
    b = _Body(model, "base_link", ZERO, 19.6, (.224, .315, .565), (-.014, 0, .233))
    for name, p, size in [
        ("hips", (0, 0, .003), (.172, .282, .143)),
        ("core", (-.01, 0, .170), (.165, .196, .210)),
        ("ribs", (0, 0, .375), (.201, .306, .267)),
        ("spine", (-.119, 0, .374), (.058, .192, .292)),
        ("mast", (-.13, 0, .660), (.046, .054, .283)),
    ]:
        b.box(name, p, size, None)
    b.box("pelvis", (0, 0, .01), (.176, .282, .115), INK)
    b.box("buckle", (.091, 0, .018), (.024, .090, .064), FROST)
    b.box("buckle_stripe", (.104, 0, .018), (.004, .044, .014), JADE)
    b.cyl("spine", (0, 0, .161), .082, .219, CARBON)
    for i in range(5):
        b.cyl("rib_"+str(i), (0, 0, .097+i*.031), .094, .018, INK if i != 0 else JADE)
    b.box("thorax", (-.009, 0, .383), (.184, .258, .228), INK)
    b.box("chest", (.076, 0, .395), (.052, .208, .159), SHELL, (0, .03, 0))
    b.box("chest_socket", (.089, 0, .395), (.034, .158, .059), CARBON)
    b.box("collar", (0, 0, .49), (.150, .280, .052), FROST)
    b.box("sternum", (.086, 0, .304), (.028, .116, .077), STEEL, (0, .25, 0))
    b.box("sternum_led", (.101, 0, .310), (.006, .064, .011), LIGHT, (0, .25, 0))
    b.box("battery", (-.119, 0, .372), (.065, .207, .277), STEEL)
    b.box("battery_panel", (-.154, 0, .365), (.009, .188, .236), FROST)
    for i in range(5):
        b.box("vent_"+str(i), (-.160, 0, .301+i*.020), (.008, .124, .009), CARBON)
    # 脊柱后方独立的激光支杆，不随颈部转动。
    b.box("mast", (-.13, 0, .648), (.034, .048, .309), STEEL)
    b.box("mast_spine", (-.148, 0, .637), (.004, .023, .289), JADE)
    b.cyl("lidar_socket", (-.13, 0, .800), .055, .012, CARBON)
    for s, side in ((1, "l"), (-1, "r")):
        b.box(side+"_hip_guard", (.059, s*.103, .02), (.061, .093, .10), SHELL,
              (0, 0, -s*.24))
        b.box(side+"_rib", (0, s*.118, .337), (.177, .047, .181), FROST, (-s*.23, 0, 0))
        b.box(side+"_pectoral", (.064, s*.122, .412), (.059, .064, .145), SHELL,
              (-s*.17, .03, -s*.43))
        b.box(side+"_stripe", (.100, s*.085, .453), (.008, .106, .019), JADE, (s*.20, 0, 0))
        b.box(side+"_spine_rail", (-.075, s*.077, .168), (.032, .032, .215), STEEL)
    neck = b.motor("neck_yaw", (0, 0, .523), .50, (.096, .096, .093),
                   (-1.15, 1.15), 16, 3., (0, 0, .037))
    neck.cyl("neck", (0, 0, .029), .048, .093, INK)
    neck.cyl("neck_shell", (0, 0, .032), .048, .076, None)
    neck.cyl("line", (0, 0, .025), .049, .013, JADE)
    head = neck.motor("neck_pitch", (.016, 0, .084), 1.89, (.19, .173, .178),
                      (-.47, .62), 20, 3., (.004, 0, .061))
    head.box("head", (.003, 0, .059), (.185, .168, .165), None)
    head.box("core", (-.005, 0, .062), (.154, .172, .154), SHELL)
    head.cyl("helmet", (-.004, 0, .127), .088, .044, SHELL)
    head.cyl("crown", (-.008, 0, .149), .073, .011, FROST)
    head.box("visor", (.062, 0, .069), (.063, .153, .090), LENS, (0, -.068, 0))
    head.box("jaw", (.049, 0, -.001), (.060, .113, .051), FROST, (0, .28, 0))
    head.box("grille", (.082, 0, .006), (.006, .044, .009), INK, (0, .28, 0))
    for s, side in ((1, "l"), (-1, "r")):
        head.box(side+"_visor", (.054, s*.076, .068), (.057, .032, .089), CARBON,
                 (0, -.068, -s*.55))
        head.box(side+"_eye", (.095, s*.037, .075), (.008, .042, .011), LIGHT,
                 (s*.10, 0, 0))
        head.cyl(side+"_ear", (0, s*.090, .065), .044, .021, INK, Y)
        head.cyl(side+"_ear_cap", (0, s*.102, .065), .036, .007, JADE, Y)
        head.cyl(side+"_ear_ring", (0, s*.106, .065), .022, .004, SHELL, Y)
    return b


def _human_leg(base, s, side):
    # 三个髋轴采用独立轴承。胫股各 346 mm 竖直投影，足底到踝俯仰轴 76 mm。
    yaw = base.motor(side+"hip_yaw", (0, s*.103, -.04), 1.1, (.112, .103, .073),
                     (-.72, .72), 74, 5., (0, 0, -.022))
    yaw.cyl("yaw_motor", (0, 0, -.019), .056, .064, STEEL)
    yaw.cyl("yaw_ring", (0, 0, -.037), .057, .015, JADE)
    yaw.cyl("upper", (0, 0, -.020), .051, .061, None)
    roll = yaw.motor(side+"hip_roll", (0, 0, -.048), 1.1, (.115, .10, .103),
                     (-.46, .93) if s > 0 else (-.93, .46), 127, 5.)
    roll.cyl("roll_motor", ZERO, .055, .124, INK, X)
    roll.cyl("roll_hub", (.064, 0, 0), .038, .012, FROST, X)
    roll.cyl("roll_lock", (.071, 0, 0), .019, .006, STEEL, X)
    roll.cyl("housing", ZERO, .051, .112, None, X)
    thigh = roll.motor(side+"hip_pitch", (0, 0, -.024), 4.38, (.122, .114, .354),
                       (-1.64, .76), 168, 6., (.020, 0, -.139))
    thigh.hub(s, .059, .064, FROST)
    thigh.bar("thigh", (.007, 0, -.019), (.053, 0, -.317), .114, .107, None)
    thigh.bar("frame", (.003, 0, -.008), (.060, 0, -.345), .101, .091, INK)
    thigh.bar("quad", (.032, 0, -.058), (.072, 0, -.278), .092, .110, SHELL)
    thigh.bar("side_panel", (.018, s*.056, -.064), (.052, s*.056, -.254), .065, .009, FROST)
    thigh.bar("side_stripe", (.036, s*.061, -.09), (.060, s*.061, -.215), .014, .005, JADE)
    for i in range(3):
        thigh.box("air_slot_"+str(i), (.108+i*.002, 0, -.222-i*.012),
                  (.006, .060, .005), STEEL, (0, -.18, 0))
    thigh.bar("damper", (-.037, 0, -.063), (-.003, 0, -.273), .029, .085, STEEL)
    thigh.box("knee_guard", (.090, 0, -.300), (.047, .093, .073), FROST, (0, -.16, 0))
    shin = thigh.motor(side+"knee_pitch", (.060, 0, -.346), 2.79, (.104, .092, .345),
                       (-.34, 1.96), 174, 7., (-.026, 0, -.148))
    shin.hub(s, .056, .054, JADE)
    shin.bar("shin", (-.006, 0, -.012), (-.054, 0, -.310), .093, .091, None)
    shin.bar("rail", ZERO, (-.060, 0, -.346), .064, .074, INK)
    shin.bar("strut", (-.049, 0, -.040), (-.092, 0, -.257), .027, .059, STEEL)
    shin.bar("calf", (-.035, 0, -.075), (-.059, 0, -.207), .071, .092, FROST)
    shin.bar("greave", (.013, 0, -.060), (-.030, 0, -.285), .053, .094, SHELL)
    shin.bar("panel", (.025, 0, -.137), (.012, 0, -.203), .010, .040, FROST)
    shin.bar("ankle_mark", (.009, 0, -.229), (.005, 0, -.248), .010, .096, JADE)
    ankle = shin.motor(side+"ankle_pitch", (-.060, 0, -.346), .70, (.077, .090, .075),
                       (-.86, .58), 99, 6.)
    ankle.hub(s, .042, .047, STEEL)
    ankle.cyl("ankle", ZERO, .041, .091, None, Y)
    foot = ankle.motor(side+"ankle_roll", (0, 0, -.009), 1.27, (.263, .139, .063),
                       (-.49, .49), 67, 4., (.026, 0, -.038))
    foot.box("sole", (.034, 0, -.046), (.260, .137, .042), None, mu=1.2)
    foot.box("rubber", (.034, 0, -.052), (.260, .137, .023), RUBBER)
    foot.box("arch", (.026, 0, -.031), (.241, .131, .031), STEEL)
    foot.box("toe", (.105, 0, -.024), (.108, .133, .042), SHELL, (0, .105, 0))
    foot.box("heel", (-.068, 0, -.019), (.049, .124, .055), FROST)
    foot.box("strip", (.089, 0, -.006), (.016, .135, .008), JADE)
    for i in range(8):
        foot.box("grip_"+str(i), (-.080+i*.032, 0, -.064), (.021, .131, .006), CARBON)


def _human_arm(base, s, side):
    shoulder = base.motor(side+"shoulder_pitch", (0, s*.190, .43), .92, (.123, .091, .126),
                          (-2.60, 1.45), 73, 5.)
    shoulder.hub(s, .066, .048, JADE)
    shoulder.cyl("joint", ZERO, .064, .092, None, Y)
    arm = shoulder.motor(side+"shoulder_roll", (0, s*.047, -.011), .81, (.110, .115, .118),
                         (-.39, 2.06) if s > 0 else (-2.06, .39), 64, 4.)
    arm.cyl("abduction", ZERO, .058, .107, INK, X)
    arm.cyl("abduction_cap", (.056, 0, 0), .041, .01, STEEL, X)
    arm.box("shell", (-.005, s*.015, .038), (.137, .113, .079), SHELL, (-s*.22, 0, 0))
    arm.box("accent", (0, s*.070, .032), (.094, .009, .021), JADE, (-s*.22, 0, 0))
    arm.box("upper", ZERO, (.118, .111, .114), None)
    upper = arm.motor(side+"shoulder_yaw", (0, 0, -.058), 1.51, (.093, .094, .235),
                      (-1.62, 1.62), 38, 5., (-.014, 0, -.101))
    upper.cyl("yaw_drivetrain", (0, 0, -.014), .047, .071, STEEL)
    upper.cyl("rotator", (0, 0, -.027), .048, .012, CARBON)
    upper.bar("bicep", (0, 0, -.014), (-.028, 0, -.190), .092, .089, None)
    upper.bar("frame", ZERO, (-.033, 0, -.224), .075, .075, INK)
    upper.bar("cuff", (0, 0, -.047), (-.017, 0, -.161), .089, .091, SHELL)
    upper.bar("cuff_panel", (.008, s*.046, -.057), (-.007, s*.046, -.149), .023, .005, JADE)
    lower = upper.motor(side+"elbow_pitch", (-.033, 0, -.224), 1.12, (.098, .086, .237),
                        (-2.01, .38), 47, 6., (.032, 0, -.107))
    lower.hub(s, .047, .045, FROST)
    lower.bar("forearm", (.005, 0, -.012), (.081, 0, -.207), .084, .083, None)
    lower.bar("structure", ZERO, (.083, 0, -.221), .065, .066, INK)
    lower.bar("armour", (.027, 0, -.052), (.068, 0, -.174), .087, .087, SHELL)
    lower.bar("bracer", (.009, s*.044, -.048), (.057, s*.044, -.175), .048, .009, STEEL)
    for i in range(3):
        lower.box("slot_"+str(i), (.030+.007*i, s*.049, -.091-.019*i),
                  (.025, .004, .007), INK, (0, -.32, 0))
    wrist = lower.motor(side+"wrist_roll", (.083, 0, -.221), .285, (.062, .061, .059),
                        (-.86, .86), 12, 5.)
    wrist.cyl("wrist", ZERO, .033, .068, INK, X)
    wrist.cyl("wrist_hub", (.030, 0, 0), .022, .011, JADE, X)
    wrist.cyl("wrist_motor", ZERO, .033, .06, None, X)
    hand = wrist.motor(side+"wrist_pitch", (0, 0, -.035), .455, (.098, .051, .149),
                       (-1.19, 1.19), 11, 5., (.004, 0, -.06))
    hand.box("palm", (0, 0, -.033), (.089, .041, .076), INK)
    hand.box("backplate", (0, s*.018, -.030), (.076, .016, .056), SHELL)
    hand.box("patch", (.012, s*.027, -.029), (.023, .005, .019), JADE)
    hand.box("hand", (0, 0, -.068), (.092, .053, .139), None)
    # 指节为掌部固定外观，不把装饰件虚报成独立自由度。
    for i, length in enumerate((.059, .074, .079, .070)):
        x = (i-1.5)*.021
        hand.ball("knuckle_"+str(i), (x, 0, -.070), .011, STEEL)
        hand.box("proximal_"+str(i), (x, 0, -.073-length*.27), (.016, .019, length*.50), FROST)
        hand.ball("pivot_"+str(i), (x, 0, -.074-length*.53), .009, INK)
        hand.box("distal_"+str(i), (x, -s*.005, -.073-length*.75), (.015, .017, length*.44),
                 STEEL, (-s*.26, 0, 0))
        hand.ball("grip_"+str(i), (x, -s*.009, -.072-length), .0085, RUBBER)
    hand.box("thumb", (.050, -s*.018, -.049), (.025, .026, .061), FROST, (-s*.42, -.35, 0))
    hand.ball("thumb_tip", (.059, -s*.031, -.079), .014, RUBBER)


def _dog_body(model):
    b = _Body(model, "base_link", ZERO, 9.65, (.607, .214, .175), (.008, 0, .009))
    b.box("shell", (0, 0, .010), (.576, .202, .157), None)
    b.box("head", (.318, 0, .037), (.115, .162, .135), None)
    b.box("lidar_seat", (-.08, 0, .116), (.122, .121, .040), None)
    b.box("belly", (0, 0, -.032), (.546, .184, .081), CARBON)
    b.box("chassis", (0, 0, .017), (.561, .196, .106), INK)
    b.box("spine", (-.015, 0, .071), (.515, .162, .074), AMBER)
    b.box("top_plate", (-.009, 0, .107), (.432, .114, .009), YELLOW)
    b.box("receiver", (-.080, 0, .123), (.136, .120, .026), INK)
    b.box("nose", (.311, 0, .032), (.131, .156, .133), AMBER, (0, .08, 0))
    b.box("nose_cap", (.311, 0, .089), (.119, .144, .037), YELLOW, (0, .16, 0))
    b.box("visor", (.366, 0, .039), (.038, .163, .088), CARBON, (0, .06, 0))
    b.box("jaw", (.320, 0, -.023), (.108, .143, .034), INK, (0, -.27, 0))
    b.box("face_led", (.387, 0, .012), (.004, .092, .006), LIGHT)
    b.box("tail_cap", (-.277, 0, .017), (.071, .187, .134), AMBER, (0, -.135, 0))
    b.box("charge_panel", (-.317, 0, .034), (.012, .150, .078), CARBON, (0, -.135, 0))
    b.cyl("socket", (-.326, 0, .035), .025, .014, STEEL, X)
    b.cyl("socket_core", (-.334, 0, .035), .018, .004, RUBBER, X)
    for i in range(5):
        b.box("top_vent_"+str(i), (.042+i*.022, 0, .113), (.011, .093, .006), INK)
    for s, side in ((1, "l"), (-1, "r")):
        b.box(side+"_chamfer", (-.012, s*.085, .070), (.527, .043, .064), AMBER,
              (s*.57, 0, 0))
        b.box(side+"_panel", (-.010, s*.101, .004), (.271, .023, .092), AMBER)
        b.box(side+"_bar", (-.010, s*.115, .031), (.261, .010, .018), YELLOW)
        b.box(side+"_motor_bus", (0, s*.098, -.053), (.325, .020, .024), STEEL)
        b.box(side+"_id", (.061, s*.114, -.009), (.081, .006, .038), INK)
        b.box(side+"_led", (.061, s*.119, -.009), (.059, .004, .009), LIGHT)
        b.box(side+"_brake", (-.326, s*.056, .035), (.006, .012, .054), RED, (0, -.12, 0))
        b.box(side+"_brow", (.355, s*.083, .079), (.051, .016, .039), CARBON, (0, .22, 0))
        b.box(side+"_indicator", (.382, s*.081, .075), (.005, .013, .015), LIGHT)
        for j in range(4):
            b.box(f"{side}_intake_{j}", (-.109+.025*j, s*.114, -.010),
                  (.011, .008, .037), CARBON, (0, -.245, 0))
        # 背部提手，在扫描平面以下。
        b.cyl(side+"_handle", (-.038, s*.092, .125), .009, .221, INK, X)
        for k, x in enumerate((-.147, .071)):
            b.cyl(f"{side}_foot_{k}", (x, s*.092, .100), .012, .061, INK)
    return b


def _dog_leg(base, x, s, prefix):
    hip = base.motor(prefix+"hip_roll", (x, s*.097, -.012), .665,
                     (.119, .096, .106), (-.74, .74), 40, 14., (0, s*.025, 0))
    hip.cyl("motor", (0, s*.012, 0), .056, .125, INK, X)
    hip.cyl("housing", (0, s*.012, 0), .055, .122, None, X)
    hip.cyl("output", (0, s*.043, 0), .049, .052, STEEL, Y)
    hip.cyl("end_ring", (.059, s*.012, 0), .048, .014, AMBER, X)
    hip.cyl("end_cap", (.066, s*.012, 0), .032, .009, STEEL, X)
    # 大腿向后倾，小腿向前倾；接地点落在髋部正下方。
    upper = hip.motor(prefix+"hip_pitch", (0, s*.066, 0), 1.09,
                      (.077, .065, .226), (-1.27, 1.33), 54, 16., (-.037, 0, -.077))
    upper.hub(s, .060, .035, AMBER)
    upper.bar("leg", (-.009, 0, -.017), (-.099, 0, -.195), .072, .057, None)
    upper.bar("strut", ZERO, (-.105, 0, -.204), .062, .052, INK)
    upper.bar("armour", (-.022, 0, -.057), (-.071, 0, -.152), .069, .061, AMBER)
    upper.bar("stripe", (-.012, s*.031, -.061), (-.061, s*.031, -.154), .014, .005, YELLOW)
    upper.bar("brace", (-.051, 0, -.029), (-.117, 0, -.167), .016, .037, STEEL)
    lower = upper.motor(prefix+"knee_pitch", (-.105, 0, -.204), .51,
                        (.052, .041, .223), (-1.73, .81), 60, 17., (.047, 0, -.094))
    lower.hub(s, .041, .027, STEEL)
    lower.bar("shin", (.004, 0, -.010), (.092, 0, -.177), .038, .035, None)
    lower.bar("tibia", ZERO, (.105, 0, -.204), .032, .032, INK)
    lower.bar("brace", (.025, 0, -.029), (.070, 0, -.116), .024, .037, FROST)
    lower.bar("marker", (.032, s*.020, -.040), (.060, s*.020, -.096), .011, .005, AMBER)
    lower.bar("ankle", (.075, 0, -.148), (.100, 0, -.192), .043, .043, STEEL)
    foot = (.105, 0, -.204)
    lower.ball("pad", foot, .040, RUBBER)
    lower.ball("pad", foot, .040, None, mu=1.28)
    lower.cyl("trim", (.105, 0, -.187), .036, .009, AMBER)


def build(kind):
    """生成零角站姿。装配器按 HEIGHT 加上起点地面高度并配置传感器。"""
    if kind not in HEIGHT:
        raise ValueError("未知腿式机型 " + str(kind))
    model = ET.Element("model", name="ql_"+kind, canonical_link="base_link")
    _add(model, "static", "false")
    _add(model, "self_collide", "false")
    base = _human_body(model) if kind == "humanoid" else _dog_body(model)
    for s, side in ((1, "left_"), (-1, "right_")):
        if kind == "humanoid":
            _human_leg(base, s, side)
            _human_arm(base, s, side)
        else:
            _dog_leg(base, .229, s, "front_"+side)
            _dog_leg(base, -.229, s, "rear_"+side)
    return model


def _targets(kind, **poses):
    # 执行器保留未指明的关节位置；发完整向量以便任意两种姿态间直接切换。
    zero = {j.get("name"): 0. for j in build(kind).findall("joint")}
    return {"stand": zero, **{name: {**zero, **values} for name, values in poses.items()}}


def presets(kind):
    """关节目标，单位 rad；省略项归零。仅用于静态动作演示，不提供平衡或步态控制。"""
    if kind == "humanoid":
        crouch = {}
        for s in ("left_", "right_"):
            # 大小腿投影相等，髋、膝、踝角增量之和为零，两脚保持水平。
            crouch.update({s+"hip_pitch": -.28, s+"knee_pitch": .56, s+"ankle_pitch": -.28})
        wave = {"right_shoulder_roll": -1.17, "right_shoulder_pitch": -.41,
                "right_shoulder_yaw": -.93, "right_elbow_pitch": -1.67,
                "right_wrist_roll": -.12, "neck_yaw": -.17}
        return _targets(kind, wave=wave, crouch=crouch)
    if kind == "quadruped":
        crouch = {}
        for pos in ("front_", "rear_"):
            for side in ("left_", "right_"):
                crouch[pos+side+"hip_pitch"] = .37
                crouch[pos+side+"knee_pitch"] = -.74
        return _targets(kind, crouch=crouch)
    raise ValueError("未知腿式机型 " + str(kind))
