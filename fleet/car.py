"""QL-Car 四轮巡检车。尺寸 m，质量 kg，欧拉角 rad，X 前 Y 左 Z 上。

模型原点为后轮轴中点在水平地面的投影。前转向轴通过轮心，前轮随
转向节自由滚动，后轮左右独立驱动。控制器和传感器由装配程序添加。
"""
from math import atan2, cos, hypot, pi, sin
import xml.etree.ElementTree as ET
from . import pad

WHEELBASE = .720
TRACK = .560
RADIUS = .145
WIDTH = .085
STEER_LIMIT = .60
# 执行关节硬上限。前轮虽自由滚动，同样要容许高速下外侧轮的轨迹速度。
WHEEL_SPEED_LIMIT = 220.0  # rad/s
STEER_SPEED_LIMIT = 1.5    # rad/s
SPEC = dict(wheelbase=WHEELBASE, track=TRACK, radius=RADIUS, steer_limit=STEER_LIMIT,
            wheel_speed=WHEEL_SPEED_LIMIT, steer_rate=STEER_SPEED_LIMIT, max_reverse=3.)
WHEEL_MASS = 1.8
KNUCKLE_MASS = .45
ZERO = (0., 0., 0.)
AXLE = (-pi / 2, 0., 0.)
LONG = (0., pi / 2, 0.)
# 车体主色、深色包角、玻璃、金属和车队识别色。
SNOW, GREY, BLACK, INK = 'edf1ee', 'abbcc2', '13232b', '253b46'
TEAL, MOSS, GOLD, LIME = '098684', '075657', 'f9a823', 'f3cd4f'
GLASS, MIRROR, RED, LAMP = '193b50', '477587', 'e54433', 'def7ff'
RUBBER, TREAD, STEEL = '111920', '20282c', '526371'


def _fmt(data):
    return ' '.join(f'{v:.11g}' if abs(v) > 1e-12 else '0' for v in data)


def _t(root, tag, value=None, **attrs):
    el = ET.SubElement(root, tag, attrs)
    if value is not None:
        el.text = str(value)
    return el


def _link(m, name, origin, mass, com, diag):
    l = _t(m, 'link', name=name)
    _t(l, 'pose', _fmt((*origin, *ZERO)))
    i = _t(l, 'inertial')
    _t(i, 'pose', _fmt((*com, *ZERO)))
    _t(i, 'mass', mass)
    tensor = _t(i, 'inertia')
    for key, val in zip(('ixx', 'iyy', 'izz', 'ixy', 'ixz', 'iyz'), (*diag, 0, 0, 0)):
        _t(tensor, key, f'{val:.11g}')
    return l


def _part(l, name, shape, p, dims, color=None, rot=ZERO, mu=.7):
    tag = 'collision' if color is None else 'visual'
    el = _t(l, tag, name=tag[0] + '_' + name)
    _t(el, 'pose', _fmt((*p, *rot)))
    geo = _t(_t(el, 'geometry'), shape)
    if shape == 'box':
        _t(geo, 'size', _fmt(dims))
    else:
        _t(geo, 'radius', dims[0])
        _t(geo, 'length', dims[1])
    if color is not None:
        rgb = _fmt(x/255 for x in bytes.fromhex(color)) + ' 1'
        mat = _t(el, 'material')
        _t(mat, 'ambient', rgb)
        _t(mat, 'diffuse', rgb)
        _t(mat, 'specular', '0.07 0.07 0.07 1')
    else:
        fr = _t(_t(_t(el, 'surface'), 'friction'), 'ode')
        _t(fr, 'mu', mu)
        _t(fr, 'mu2', mu)


def _joint(m, name, parent, child, steer=False):
    # 关节原点默认与 child 重合。车轮轴以转向节为父坐标系转动。
    j = _t(m, 'joint', name=name, type='revolute')
    _t(j, 'parent', parent)
    _t(j, 'child', child)
    a = _t(j, 'axis')
    _t(a, 'xyz', '0 0 1' if steer else '0 1 0')
    lim = _t(a, 'limit')
    angle = STEER_LIMIT if steer else 1e16
    _t(lim, 'lower', -angle)
    _t(lim, 'upper', angle)
    _t(lim, 'velocity', STEER_SPEED_LIMIT if steer else WHEEL_SPEED_LIMIT)
    _t(_t(a, 'dynamics'), 'damping', .065 if steer else .012)


def _carrier(m):
    # 电池、承力底板、设备舱和降落板分别等效为长方体，用平行轴定理合并惯量。
    layers = [(14.4, .173, .63, .33, .124),
              (11.3, .284, 1.108, .43, .132),
              (4.2, .478, .475, .394, .205),
              (pad.MASS, .769, pad.WIDTH, pad.WIDTH, .050)]
    total = sum(row[0] for row in layers)
    cz = sum(mass*h for mass, h, *_ in layers)/total
    diag = [0., 0., 0.]
    for mass, h, x, y, z in layers:
        diag[0] += mass*((y*y+z*z)/12+(h-cz)**2)
        diag[1] += mass*((x*x+z*z)/12+(h-cz)**2)
        diag[2] += mass*(x*x+y*y)/12
    base = _link(m, 'base_link', ZERO, total, (WHEELBASE/2, 0, cz), diag)

    def box(label, p, size, c, rot=ZERO):
        _part(base, label, 'box', p, size, c, rot)

    def tube(label, a, b, radius, c):
        u,v,w = (t-s for s,t in zip(a,b))
        _part(base, label, 'cylinder', [(i+j)/2 for i,j in zip(a,b)],
              (radius,hypot(u,v,w)), c, (0,atan2(hypot(u,v),w),atan2(v,u)))

    # 前轮旋转包络与中段电池包分离，宽翼子板底面高于轮胎上缘 20 mm。
    for label, p, size in [
        ('battery', (.18, 0, .21), (.68,.414,.20)),
        ('nose', (.707,0,.222), (.374,.278,.176)),
        ('rear_seal', (-.167,0,.227), (.014,.402,.166)),
        ('deck', (.36,0,.346), (1.068,.538,.072)),
        ('cabin', (.36,0,.486), (.438,.414,.208)),
        ('roof', (.36,0,.600), (.480,.452,.020)),
    ]:
        _part(base, label, 'box', p, size)
    box('battery_case', (.18,0,.21), (.68,.414,.20), INK)
    box('nose', (.707,0,.222), (.374,.278,.176), INK)
    box('rear_seal', (-.167,0,.227), (.014,.402,.166), INK)
    box('deck_sill', (.36,0,.32), (1.068,.538,.02), BLACK)
    box('deck_body', (.36,0,.354), (1.06,.526,.048), TEAL)
    box('deck_cover', (.36,0,.380), (1.068,.538,.009), SNOW)
    box('cab_bottom', (.36,0,.406), (.457,.428,.045), INK)
    box('cab_glass', (.36,0,.509), (.438,.414,.162), GLASS)
    box('roof_frame', (.36,0,.588), (.458,.429,.009), BLACK)
    box('roof_white', (.36,0,.601), (.480,.452,.018), SNOW)
    box('nose_bonnet', (.740,0,.388), (.288,.392,.009), SNOW)
    box('cargo_pan', (-.026,0,.390), (.257,.392,.014), BLACK)

    for i in range(7):
        box(f'cargo_slat_{i}',(-.132+i*.035,0,.399),(.017,.353,.006),STEEL)
    for k in (-1,1):
        # 车头进气栅、前后防撞杠及双色灯。
        face = .36+k*.553
        lamp = LAMP if k>0 else RED
        for name,p,dims,c in [
                ('fender',(face,0,.215),(.042,.526,.099),BLACK),
                ('mask',(.36+k*.547,0,.327),(.026,.500,.097),MOSS)]:
            box(f'{name}_{k}',p,dims,c)
            _part(base, f'{name}_{k}', 'box', p, dims)
        box(f'skirt_{k}', (face,0,.160),(.035,.455,.015),GREY)
        for index in range(4):
            box(f'grille_{k}_{index}',(.36+k*.562,0,.299+.016*index),
                (.006,.18,.010),BLACK)
        for side in (-1,1):
            t=f'{k}_{side}'
            box(f'shell_{t}',(face,side*.229,.216),(.042,.055,.101),GOLD)
            box(f'lamp_case_{t}',(.36+k*.563,side*.178,.33),(.012,.134,.057),BLACK)
            box(f'lamp_top_{t}',(.36+k*.570,side*.178,.344),(.005,.118,.016),lamp)
            box(f'lamp_tip_{t}',(.36+k*.570,side*.224,.325),(.005,.026,.03),lamp)
            box(f'indicator_{t}',(.36+k*.570,side*.132,.317),(.005,.028,.012),GOLD)
            box(f'cab_post_{t}',(.36+k*.213,side*.202,.506),(.025,.022,.16),SNOW)
            box(f'rail_foot_{t}',(.36+k*.153,side*.192,.617),(.024,.019,.014),BLACK)
            box(f'wing_{t}',(.36+k*.361,side*.257,.354),(.325,.025,.032),MOSS)
            box(f'wing_tape_{t}',(.36+k*.361,side*.270,.354),(.187,.003,.010),GOLD)
            box(f'wiper_{t}',(.36+k*.220,side*.091,.547),(.003,.158,.010),MIRROR)
            box(f'lash_{t}',(.36+k*.48,side*.226,.390),(.067,.019,.012),BLACK)
        # 底部窄轴承座、横臂与斜撑，其安装面避开轮子转动外廓。
        for axle_x,id_ in [(0,'r'),(WHEELBASE,'f')]:
            tube(f'axle_{k}_{id_}',(axle_x,k*.122,.145),(axle_x,k*(.211 if axle_x else .2375),.145),.019,STEEL)
            tube(f'spring_{k}_{id_}',(axle_x+.025,k*.192,.156),(axle_x-.027,k*.159,.292),.011,GOLD)
            tube(f'brace_{k}_{id_}',(axle_x-.040,k*.188,.24),(axle_x+.045,k*.177,.148),.009,GREY)
        # 两侧的散热鳍片、护板、舱门、箭头与车顶导轨。
        box(f'rail_{k}',(.36,k*.192,.628),(.371,.021,.011),STEEL)
        box(f'roof_band_{k}',(.36,k*.135,.611),(.426,.026,.002),TEAL)
        box(f'glass_bar_{k}',(.307,k*.207,.505),(.021,.014,.161),BLACK)
        box(f'cab_accent_{k}',(.36,k*.215,.407),(.403,.008,.013),GOLD)
        box(f'cargo_rail_{k}',(-.026,k*.187,.414),(.259,.015,.027),GREY)
        box(f'body_{k}',(.349,k*.215,.22),(.333,.016,.17),TEAL)
        box(f'side_step_{k}',(.347,k*.239,.129),(.353,.078,.026),BLACK)
        box(f'step_rib_{k}',(.347,k*.267,.144),(.330,.016,.009),GREY)
        box(f'door_frame_{k}',(.411,k*.224,.227),(.166,.009,.098),MOSS)
        box(f'panel_{k}',(.411,k*.230,.227),(.155,.004,.087),SNOW)
        _part(base,f'step_{k}','box',(.347,k*.239,.129),(.353,.078,.026))
        for j in range(6):
            box(f'slot_{k}_{j}',(.211+j*.018,k*.224,.22),(.009,.005,.099),BLACK,(0,.23,0))
        for j in range(3):
            box(f'decal_{k}_{j}',(.204+j*.021,k*.27,.352),(.012,.005,.026),SNOW,(0,.30,0))
        for j in range(4):
            box(f'bonnet_{k}_{j}',(.630+j*.030,k*.117,.395),(.014,.089,.005),STEEL)
        box(f'marker_{k}',(.791,k*.022,.396),(.071,.012,.005),GOLD,(0,0,-k*pi/4))
        # 分段数码字形构成车号 04，左右侧按观察方向排列。
        segs=[(0,.031,.039,.009),(.017,.016,.009,.031),(.017,-.016,.009,.031),
              (0,-.031,.039,.009),(-.017,-.016,.009,.031),(-.017,.016,.009,.031),
              (0,0,.039,.009)]
        for j,pattern in enumerate(((0,1,2,3,4,5),(1,2,5,6))):
            for idx in pattern:
                xp,zp,w,h=segs[idx]
                box(f'num_{k}_{j}_{idx}',(.411-k*(xp+(j-.5)*.060),k*.233,.227+zp),
                    (w,.0025,h),INK)

    # 摄像机支座上沿 z=.398，向前留出镜片视野。
    box('camera_plinth',(.91,0,.386),(.046,.161,.024),STEEL)
    _part(base,'camera_plinth','box',(.91,0,.386),(.046,.161,.024))
    return base


def _wheel(m,front,sign):
    letter='l' if sign==1 else 'r'
    side='left' if sign==1 else 'right'
    code=('f' if front else 'r')+letter
    center=(WHEELBASE if front else 0.,sign*TRACK/2,RADIUS)
    parent='base_link'
    if front:
        # 理想主销竖直穿过前轮轮心。转向节质量在轴承中心等效集中。
        parent='knuckle_'+side
        inertia=KNUCKLE_MASS*.06**2/2
        knuckle=_link(m,parent,center,KNUCKLE_MASS,ZERO,(inertia,)*3)
        _part(knuckle,'bearing','cylinder',(0,-sign*.059,0),(.030,.033),GREY,AXLE)
        _part(knuckle,'pin','cylinder',(0,-sign*.064,0),(.014,.088),INK)
        _joint(m,'steer_'+side,'base_link',parent,True)
    name='tire_'+code
    # 均匀圆柱的轴向惯量对应本地 Y。
    ir=WHEEL_MASS*(3*RADIUS**2+WIDTH**2)/12
    wheel=_link(m,name,center,WHEEL_MASS,ZERO,(ir,WHEEL_MASS*RADIUS**2/2,ir))
    _part(wheel,'contact','cylinder',ZERO,(RADIUS,WIDTH),rot=AXLE,mu=1.05)

    def disk(label,y,r,h,c,x=0,z=0):
        _part(wheel,label,'cylinder',(x,sign*y,z),(r,h),c,AXLE)

    disk('rubber',0,.139,.083,RUBBER)
    disk('band',.038,.118,.008,TREAD)
    disk('outer',.039,.096,.006,GREY)
    disk('inset',.040,.085,.005,BLACK)
    disk('inner',.040,.041,.0053,TEAL)
    disk('cover',.041,.021,.0034,GOLD)
    for i in range(6):
        a=i*pi/3
        u,v=sin(a),cos(a)
        _part(wheel,f'spoke_{i}','box',(.061*u,sign*.041,.061*v),(.016,.0035,.043),STEEL,(0,a,0))
        disk(f'bolt_{i}',.0415,.005,.0025,SNOW,.032*u,.032*v)
    # 胎块的圆周外缘小于物理滚动半径，避免穿进地面。
    for i in range(24):
        a=i*pi/12
        _part(wheel,f'tread_{i}','box',(.141*sin(a),0,.141*cos(a)),
              (.025,.085,.006),TREAD,(0,a,0))
    _joint(m,'wheel_'+code,parent,name)


def build():
    """生成动力学和外观模型。外部装配器添加控制插件及传感器。"""
    m=ET.Element('model',name='ql_car',canonical_link='base_link')
    _t(m,'static','false')
    _t(m,'self_collide','false')
    base = _carrier(m)
    pad.install(base, _part)
    for f in (True,False):
        for s in (1,-1):
            _wheel(m,f,s)
    return m
