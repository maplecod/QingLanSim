"""青岚乘用车。米、千克、弧度。后轴中点地面投影为原点，+X 车头，+Y 左侧。

外观以纵、横分片构造曲面。碰撞只用车身包络、底梁与四个滚动圆柱，
不将装饰件逐一交给物理引擎。轮胎无弹性形变，悬架为刚性等效。
"""
from math import atan2, cos, hypot, pi, sin, sqrt
import xml.etree.ElementTree as ET

from .car import AXLE, LONG, ZERO, _link, _part, _t


SPECS = {
    'sedan': dict(wheelbase=2.85, track=1.62, radius=.335, steer_limit=.60,
                  tire_width=.235, clearance=.156, mass=1640., wheel_mass=23.,
                  knuckle_mass=6., front=3.74, rear=-1.02, half_width=.935,
                  wheel_effort=1300., wheel_speed=100., steer_effort=850., steer_rate=1.10,
                  max_reverse=15.),
    'offroad': dict(wheelbase=2.94, track=1.69, radius=.415, steer_limit=.64,
                    tire_width=.285, clearance=.277, mass=2380., wheel_mass=36.,
                    knuckle_mass=8., front=3.85, rear=-1.00, half_width=1.00,
                    wheel_effort=1900., wheel_speed=80., steer_effort=1250., steer_rate=.95,
                    max_reverse=10.),
}

BLACK, RUBBER, TREAD = '101921', '171f26', '27313a'
STEEL, ALLOY, SILVER = '435564', 'a4b5bf', 'd2dce1'
GLASS, SKY, SMOKE = '19344a', '436882', '122433'
LED, RED, AMBER = 'e4fbff', 'fb3948', 'ffac2c'


def _joint(model, name, parent, child, spec, steering=False):
    j = _t(model, 'joint', name=name, type='revolute')
    _t(j, 'parent', parent)
    _t(j, 'child', child)
    axis = _t(j, 'axis')
    _t(axis, 'xyz', '0 0 1' if steering else '0 1 0')
    limit = _t(axis, 'limit')
    angle = spec['steer_limit'] if steering else 1e16
    _t(limit, 'lower', -angle)
    _t(limit, 'upper', angle)
    _t(limit, 'effort', spec['steer_effort' if steering else 'wheel_effort'])
    _t(limit, 'velocity', spec['steer_rate' if steering else 'wheel_speed'])
    _t(_t(axis, 'dynamics'), 'damping', 1.6 if steering else .06)


def _wheel(model, spec, front, side, rugged):
    sign = 1 if side == 'left' else -1
    code = ('f' if front else 'r') + side[0]
    name = 'tire_' + code
    radius, width = spec['radius'], spec['tire_width']
    center = (spec['wheelbase'] if front else 0., sign * spec['track']/2, radius)
    parent = 'base_link'
    if front:
        parent = 'knuckle_' + side
        mass = spec['knuckle_mass']
        knuckle = _link(model, parent, center, mass, ZERO, (mass*.009,)*3)
        _part(knuckle, 'bearing', 'cylinder', (0, -sign*width/2, 0), (.075, .145), STEEL, AXLE)
        _joint(model, 'steer_' + side, 'base_link', parent, spec, True)
    mass = spec['wheel_mass']
    # 轮毂和轮胎以同轴厚壁圆环近似。转轴 Y 为主轴。
    axial = mass * (radius**2 + (.51*radius)**2) / 2
    radial = axial / 2 + mass * width**2 / 12
    wheel = _link(model, name, center, mass, ZERO, (radial, axial, radial))
    _part(wheel, 'contact', 'cylinder', ZERO, (radius, width), rot=AXLE, mu=1.08)
    _joint(model, 'wheel_' + code, parent, name, spec)

    # 胎面块不超出滚动半径，轮毂装饰随轮体旋转。
    edge = width / 2
    rim = .224 if rugged else .230
    def disk(tag, offset, r, thickness, color, dx=0., dz=0.):
        _part(wheel, tag, 'cylinder', (dx, sign*(edge-offset), dz), (r, thickness), color, AXLE)
    disk('sidewall', edge, radius-(.018 if rugged else .002), width-.012, RUBBER)
    disk('bead', .010, rim+.032, .014, TREAD)
    disk('lip', .009, rim+.008, .016, STEEL if rugged else ALLOY)
    disk('barrel', .008, rim-.006, .017, BLACK)
    disk('brake', .006, .163, .014, STEEL)
    disk('hub', .004, .079, .014, BLACK)
    disk('center', .002, .042, .015, ALLOY)
    disk('center_cap', 0., .032, .014, BLACK)
    count = 6 if rugged else 5
    for i in range(count):
        a = 2*pi*i/count
        for j in (-1, 1):
            b = a+j*.118
            _part(wheel, f'fork_{i}_{j}', 'box',
                  (.145*sin(b), sign*(edge+.002), .145*cos(b)),
                  (.034 if rugged else .024, .009, .173), STEEL if rugged else SILVER,
                  (0., a+j*.235, 0.))
        disk(f'lug_{i}', -.003, .009, .012, SILVER, .058*sin(a), .058*cos(a))
    if rugged:
        disk('center_tread', edge, radius, .112, RUBBER)
        for i in range(30):
            a = 2*pi*i/30
            r = radius-.015
            _part(wheel, f'lug_tread_{i}', 'box', (r*sin(a), 0., r*cos(a)),
                  (.061, width, .026), TREAD, (0., a, 0.))
            disk(f'rim_bolt_{i}', -.002, .006, .010, ALLOY, .224*sin(a), .224*cos(a))
    else:
        for i in range(3):
            disk(f'rib_{i}', edge+(i-1)*.068, radius, .060, TREAD)


def _body_link(model, spec, rugged):
    """集中质量分成底架、车身和上舱，按平行轴定理合并。"""
    total = spec['mass'] - 4*spec['wheel_mass'] - 2*spec['knuckle_mass']
    layers = ((.55, .48, 3.26, 1.58, .35), (.27, .91, 4.68, 1.97, .52),
              (.18, 1.46, 3.02, 1.75, .74)) if rugged else (
              (.55, .34, 3.13, 1.59, .32), (.30, .64, 4.60, 1.83, .40),
              (.15, 1.13, 2.58, 1.58, .51))
    cz = sum(f*z for f, z, *_ in layers)
    diag = [0., 0., 0.]
    for f, z, l, w, h in layers:
        m = f * total
        diag[0] += m*((w*w+h*h)/12 + (z-cz)**2)
        diag[1] += m*((l*l+h*h)/12 + (z-cz)**2)
        diag[2] += m*(l*l+w*w)/12
    return _link(model, 'base_link', ZERO, total, (spec['wheelbase']*.52, 0., cz), diag)


class _Shell:
    def __init__(self, base, spec, rugged):
        self.base = base
        self.off = rugged
        self.l = spec['wheelbase']
        self.r = spec['radius']
        self.rear, self.front = spec['rear'], spec['front']
        self.w = spec['half_width']
        self.t = spec['track']/2
        self.low = spec['clearance']
        self.belt = 1.10 if rugged else .89
        self.paint, self.hi, self.shade = (
            ('e98a2b', 'ffae47', 'be601f') if rugged else ('397acc', '629ee8', '255ea6'))

    def box(self, name, p, dims, color, rpy=ZERO):
        _part(self.base, name, 'box', p, dims, color, rpy)

    def slab(self, name, a, b, half, z0, z1, color):
        self.box(name, ((a+b)/2, 0., (z0+z1)/2), (b-a, 2*half, z1-z0), color)

    def tube(self, name, start, end, radius, color):
        dx, dy, dz = (b-a for a,b in zip(start,end))
        center = tuple((a+b)/2 for a,b in zip(start,end))
        _part(self.base, name, 'cylinder', center, (radius, hypot(dx,dy,dz)),
              color, (0., atan2(hypot(dx,dy),dz), atan2(dy,dx)))

    def chassis(self):
        # 主梁避开前轮从负限位到正限位的整个扫掠体。宽舱底只占据两轴之间。
        a, b, w, r = self.rear, self.front, self.w, self.r
        opening = r + (.063 if self.off else .052)
        deck = r + opening
        belt = self.belt
        paint = self.paint
        for c in (None, BLACK):
            self.slab('frame', a+.384, b-.364, .445, self.low, deck, c)
        for i, x in enumerate((0., self.l)):
            _part(self.base, f'axle_{i}', 'cylinder', (x, 0., r),
                  (.054, 2*self.t-.17), STEEL, AXLE)
        for name, x0, x1 in (('rear', a, -opening), ('center', opening, self.l-opening),
                             ('front', self.l+opening, b)):
            # 车身外段在下沿后收以留出接近角和离去角。
            z0 = self.low + (0.105 if name!='center' else .036)
            self.slab('body_'+name, x0, x1, w-.016, z0, deck, None)
            self.slab('skirt_'+name, x0+.008, x1-.008, w-.025, z0, r+.008, BLACK)
        self.slab('over_axles', a+.055, b-.055, w-.024, deck, belt-.11, None)
        # 选择足够窄的水平分片，片端落在圆弧饰板内部，保留真实轮洞。
        for i in range(8):
            h = i*opening/8
            dx = sqrt(opening**2 - h*h)
            for j, (x0,x1) in enumerate(((a+.046, -dx), (dx, self.l-dx), (self.l+dx, b-.044))):
                self.slab(f'panel_{j}_{i}', x0, x1, w-.023, r+h, r+h+opening/8, paint)
        for side in (1, -1):
            for axle, x in enumerate((0., self.l)):
                for i in range(15):
                    angle = ((i+.5)/15-.5)*pi
                    rad = opening + .025
                    self.box(f'arch_{side}_{axle}_{i}',
                             (x+rad*sin(angle), side*(w-.073), r+rad*cos(angle)),
                             (.221*rad, .146, .077), TREAD if self.off else self.hi,
                             (0., angle, 0.))
                    if self.off and i%2==1:
                        _part(self.base, f'arch_rivet_{side}_{axle}_{i}', 'cylinder',
                              (x+rad*sin(angle), side*(w-.002), r+rad*cos(angle)),
                              (.009, .004), ALLOY, AXLE)
            self.box(f'sill_{side}', (self.l/2, side*(w-.031), self.low+.096),
                     (self.l-2*opening-.02, .062, .110), BLACK)
            self.box(f'sill_trim_{side}', (self.l/2, side*(w-.022), self.low+.114),
                     (self.l-2*opening-.074, .046, .022), ALLOY if self.off else self.hi)
            # 门缝和门把手，两侧毫米波安装点位于分隔柱之后。
            for j, x in enumerate((opening+.09, self.l*.47, self.l-opening-.064)):
                self.box(f'door_cut_{side}_{j}', (x, side*(w-.022), (r+belt)/2),
                         (.009, .005, belt-r-.009), self.shade)
            for j, x in enumerate((.72, 1.65)):
                self.box(f'handle_{side}_{j}', (x, side*(w-.018), belt-.097),
                         (.158, .025, .033), BLACK if self.off else SILVER)
            self.box(f'rocker_{side}', (1.40, side*(w-.024), r+.075),
                     (self.l-2*opening-.136, .012, .041), self.shade)
        self.slab('shoulder', a+.085, b-.125, w-.023, deck, belt-.064, paint)
        self.slab('cabin_belt', -.80 if self.off else -.42, 2.75, w-.029,
                  belt-.064, belt+.013, paint)

    def cabin(self):
        x0, x1, rear, front, y0, y1, z1 = (
            (-.79, 2.77, -.66, 2.23, .913, .825, 1.81) if self.off else
            (-.42, 2.73, .49, 1.85, .846, .694, 1.396))
        z0 = self.belt
        dz = z1-z0
        # 玻璃顶和腰线之间用斜面铺片；柱条在两侧斜面与风挡的交线上。
        self.slab('cockpit', x0+.22, x1-.32, y0-.047, z0-.11, z0+.155, None)
        self.slab('upper_cabin', rear-.085, front+.085, y1-.015, z0+.155, z1, None)
        self.slab('window_base', x0-.026, x1+.024, y0+.026, z0-.002, z0+.029, BLACK)
        pieces = 14
        lean = atan2(y0-y1, dz)
        for i in range(pieces):
            f = (i+.5)/pieces
            y, z = y0-f*(y0-y1), z0+f*dz
            xr, xf = x0+f*(rear-x0), x1+f*(front-x1)
            for k, x, delta in (('back', xr, rear-x0), ('front', xf, front-x1)):
                self.box(f'glass_{k}_{i}', (x,0,z),
                         (.022, 2*y, hypot(delta,dz)/pieces), GLASS if k=='front' else SMOKE,
                         (0., atan2(delta, dz), 0.))
            for side in (1,-1):
                self.box(f'window_{side}_{i}', ((xr+xf)/2,side*y,z),
                         (xf-xr,.021,hypot(y0-y1,dz)/pieces), GLASS,
                         (side*lean, 0., 0.))
        for side in (1,-1):
            for label, start, end, thickness, color in (
                ('A', x1, front, .052, self.paint), ('B', 1.415, 1.345, .056, BLACK),
                ('C', x0, rear, .078 if self.off else .061, self.paint)):
                self.tube(f'pillar_{side}_{label}', (start,side*y0,z0), (end,side*y1,z1),
                          thickness, color)
            if self.off:
                self.tube(f'cargo_post_{side}', (.389,side*y0,z0), (.389,side*y1,z1), .057, BLACK)
            self.box(f'glass_gasket_{side}', ((rear+front)/2,side*y1,z1-.011),
                     (front-rear, .072, .072), BLACK)
            self.box(f'waist_stripe_{side}', ((x0+x1)/2,side*(y0+.036),z0+.012),
                     (x1-x0,.022,.025), BLACK if self.off else SILVER)
            self.box(f'upper_sill_{side}', ((x0+x1)/2, side*(self.w-.032),z0-.035),
                     (x1-x0,.030,.024), self.hi)
            # 镜壳加上单独的反射面和中继转向灯。
            x = 2.38
            y = (1.11 if self.off else 1.055) - (.095 if self.off else .086)*cos(.15) - .062*sin(.15)
            z = z0+.138
            self.tube(f'mirror_stalk_{side}', (x+.044,side*(y0-.01),z0+.045),
                      (x,side*y,z), .028, BLACK)
            for c in (BLACK, None):
                self.box(f'mirror_{side}', (x,side*y,z), (.124,.19 if self.off else .172,.117),
                         c, (0.,0.,-.15*side))
            self.box(f'mirror_face_{side}', (x-.063,side*(y+.010),z),
                     (.009,.148,.091), SKY, (0.,0.,-.15*side))
            self.box(f'mirror_blink_{side}', (x+.061,side*(y-.009),z),
                     (.007,.132,.020), AMBER, (0.,0.,-.15*side))
            self.box(f'flank_inlay_{side}', (self.l/2, side*(self.w-.019), .70 if self.off else .585),
                     (.306,.031,.086), BLACK)
        roof_top = 1.88 if self.off else 1.445
        for c in (None, 'e6e4d8' if self.off else self.paint):
            self.slab('roof', rear-.063, front+.064, y1+.042, z1-.018, roof_top, c)
        if self.off:
            for side in (1,-1):
                for c in (BLACK, None):
                    self.box(f'roof_rail_{side}', (.78,.744*side,1.91), (2.74,.055,.060), c)
                self.box(f'rack_{side}', (.89+side*.935,0,1.907), (.062,1.489,.049), STEEL)
            self.slab('lidar_plinth', 1.31, 1.49, .089, 1.879, 1.896, STEEL)
        else:
            self.slab('panoramic', rear+.071, front-.064, y1-.04, roof_top-.009, roof_top+.001, SMOKE)
            self.slab('panoramic_bar', 1.29, 1.32, y1-.03, roof_top+.001, roof_top+.004, BLACK)
            # 激光底座与行李架、天窗分隔梁错开高度。
            self.slab('lidar_plinth', 1.238, 1.402, .082, roof_top+.001, roof_top+.005, STEEL)

    def ends(self):
        # 端板、下保险杠及检测设备的安装面。毫米波中心高度与相机错开。
        a, b, w, z = self.rear, self.front, self.w, self.belt
        for k, face in ((1,b),(-1,a)):
            cap = .930 if self.off else .740
            base = self.low+.108
            self.box(f'bump_{k}', (face-k*.073,0,(cap+base)/2),
                     (.146,2*w-.235, cap-base), None)
            high = .717 if self.off and k==1 else .668 if not self.off else cap
            self.box(f'bump_skin_{k}', (face-k*.080,0,(high+base)/2),
                     (.142,2*w-.252,high-base), TREAD if self.off else self.paint)
            self.box(f'plate_{k}', (face-k*.030,0,.604 if self.off else .474),
                     (.060,.350,.095), BLACK)
            self.box(f'skid_{k}', (face-k*.044,0,base+.017),
                     (.077,1.16,.050), ALLOY if self.off else BLACK)
            for s in (1,-1):
                self.box(f'end_cheek_{k}_{s}', (face-k*.103,s*(w-.111),(cap+base)/2),
                         (.13,.16,cap-base), BLACK if self.off else self.paint,
                         (0.,0.,-s*k*.29))
        self.box('rear_lens_seat', (a+.012,0,.845 if self.off else .70), (.024,.199,.089), BLACK)
        for s in (1,-1):
            self.box(f'intake_{s}', (b-.008, s*.492,.60 if self.off else .462),
                     (.012,.59 if self.off else .515,.144 if self.off else .109), BLACK)
            for i in range(3):
                self.box(f'vanes_{s}_{i}', (b-.003, s*.499,(.570 if self.off else .436)+i*.029),
                         (.005,.469,.011), STEEL)
            self.box(f'rear_reflector_{s}', (a+.005, s*.658,.621 if self.off else .459),
                     (.008,.197,.025), RED)
        self.box('lens_seat', (b-.010,0,.845 if self.off else .68), (.020,.206,.092), BLACK)
        # 发动机盖略向前下倾。
        length = .954 if self.off else .886
        slope = .058 if self.off else .091
        xh = 2.739 + length/2
        zh = z-.044
        self.box('bonnet', (xh,0,zh), (length,1.78 if self.off else 1.73,.094),
                 self.paint, (0.,slope,0.))
        for s in (1,-1):
            self.box(f'bonnet_seam_{s}', (xh,s*.69,zh+.048), (length-.04,.012,.007),
                     self.shade, (0.,slope,0.))
        if self.off:
            self.expedition()
        else:
            self.sport()

    def sport(self):
        a, b = self.rear, self.front
        self.slab('trunk', a+.037, -.396, .879, .774, .892, self.paint)
        self.slab('tail_mask', a+.013, a+.114, .899, .693, .811, BLACK)
        self.slab('tail_bar', a+.008, a+.016, .818, .772, .791, RED)
        self.slab('trunk_spoiler', a+.018, a+.145, .82, .892, .907, self.hi)
        self.slab('led_mask', b-.179, b-.019, .874, .637, .774, SMOKE)
        self.slab('led_brow', b-.026, b-.012, .758, .737, .754, LED)
        for s in (1,-1):
            self.box(f'front_lamp_{s}', (b-.018,s*.63,.699), (.019,.403,.044), LED)
            self.box(f'front_amber_{s}', (b-.017,s*.833,.702), (.019,.045,.065), AMBER)
            self.box(f'drl_{s}', (b-.102,s*.869,.695), (.203,.028,.049), LED)
            self.box(f'tail_fold_{s}', (a+.019,s*.710,.74), (.024,.312,.047), RED)
            self.box(f'tail_inlay_{s}',(a+.009,s*.635,.706),(.009,.447,.018),RED)
            self.box(f'bumper_stripe_{s}', (a+.008,s*.551,.416), (.007,.431,.026), self.shade)
            self.box(f'tail_tip_{s}', (a+.118,s*.894,.753), (.217,.023,.069), RED)
            self.box(f'brake_duct_{s}', (b-.010,s*.793,.403), (.017,.116,.156), BLACK)
            self.box(f'blade_{s}',(b-.014,s*.69,.326),(.023,.317,.029),STEEL)
            for i in range(3):
                self.box(f'gill_{s}_{i}', (3.327+i*.065,s*.912,.536-i*.013),
                         (.030,.010,.117), self.shade, (0.,-.25,0.))
            self.box(f'diffuser_{s}', (a+.018,s*.579,.335), (.029,.292,.066), BLACK)
            for i in range(3):
                self.box(f'diffuser_fins_{s}_{i}', (a+.020,s*(.503+i*.075),.33),
                         (.035,.014,.055), ALLOY)
        # 深色尾窗下的刹车灯。
        self.box('high_brake', (.395,0,1.361), (.021,.493,.018), RED)

    def expedition(self):
        a, b = self.rear, self.front
        self.slab('front_top', b-.181,b-.027,.932,.93,1.04,self.paint)
        self.slab('front_dark', b-.126,b-.020,.915,.708,.99,BLACK)
        self.slab('rear_apron', a+.055,-.67,.96,.85,1.11,self.paint)
        for i in range(-4,5):
            self.box(f'vertical_grille_{i}',(b-.019,i*.101,.867),(.020,.026,.214),STEEL)
        for s in (1,-1):
            for i, (r, x, c) in enumerate(((.145,.038,STEEL),(.119,.022,LED),
                                           (.089,.017,GLASS),(.046,.011,SKY))):
                _part(self.base,f'round_lamp_{s}_{i}','cylinder',(b-x,s*.697,.853),
                      (r,.059 if i==0 else .016),c,LONG)
            self.box(f'round_lamp_bar_{s}',(b-.003,s*.697,.853),(.006,.202,.026),LED)
            self.box(f'fog_{s}', (b-.009,s*.734,.558), (.015,.164,.061), AMBER)
            self.box(f'tow_{s}', (b-.030,s*.369,.446),(.054,.134,.059),RED)
            self.box(f'front_cheek_{s}',(b-.094,s*.901,.859),(.154,.113,.247),BLACK)
            self.box(f'front_flare_{s}',(b-.085,s*.949,.848),(.101,.028,.059),AMBER)
            for i in range(3):
                self.box(f'fender_vent_{s}_{i}',(2.300,s*.977,.856-.055*i),(.226,.014,.028),BLACK)
            self.box(f'pillar_lamp_{s}', (a+.082,s*.827,1.015), (.075,.141,.394),BLACK)
            for j in range(3):
                self.box(f'tail_blocks_{s}_{j}', (a+.043,s*.827,.901+j*.112),
                         (.013,.102,.081), RED if j!=1 else AMBER)
            self.box(f'step_{s}', (1.48,s*.926,.332), (1.85,.144,.066), STEEL)
            for j in range(13):
                self.box(f'grip_{s}_{j}', (.672+j*.137,s*.958,.368), (.065,.082,.012), BLACK)
            self.box(f'step_hit_{s}', (1.48,s*.926,.332), (1.85,.144,.066), None)
        # 后背备胎不遮住低位后雷达。上半部位于后窗外侧。
        for i,(x,r,h,color) in enumerate(((-.877,.351,.187,RUBBER),(-.95,.236,.071,STEEL),
                                           (-.971,.202,.037,BLACK),(-.983,.096,.025,ALLOY))):
            _part(self.base,f'spare_{i}','cylinder',(x,0.,1.267),(r,h),color,LONG)
        _part(self.base,'spare','cylinder',(-.890,0.,1.267),(.365,.204),rot=LONG)
        self.box('spare_support',(-.80,0,1.27),(.21,.25,.18),BLACK)
        for i in range(24):
            angle = 2*pi*i/24
            self.box(f'spare_tread_{i}',(-.879,.353*cos(angle),1.267+.353*sin(angle)),
                     (.192,.031,.065),TREAD,(angle,0.,0.))


def build(kind):
    """只生成机体，传感器和控制插件由公共装配层添加。"""
    if kind not in SPECS:
        raise ValueError('未知道路车辆 ' + str(kind))
    spec = SPECS[kind]
    rugged = kind == 'offroad'
    model = ET.Element('model', name='ql_' + kind, canonical_link='base_link')
    _t(model, 'static', 'false')
    _t(model, 'self_collide', 'false')
    shell = _Shell(_body_link(model, spec, rugged), spec, rugged)
    shell.chassis()
    shell.cabin()
    shell.ends()
    for front in (True, False):
        for side in ('left', 'right'):
            _wheel(model, spec, front, side, rugged)
    return model
