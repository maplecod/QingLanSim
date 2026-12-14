"""青岚南区 · 实体台阶、碎石、坡道及双层交通试验场。

局部 X 东 Y 北 Z 上，以米为单位。车轮接触的是已有地面 z=0 和这里
添加的独立碰撞体。参数、路线、网格和碰撞几何使用同一份纵断面。
"""
from math import atan2, cos, sin, hypot, pi
from random import Random

PAVING = '#525f68'
EDGE = '#b8bdaf'
WHITE = '#fbf7df'
GOLD = '#f6b633'
INK = '#243e49'
STEEL = '#546e75'
MINT = '#60b59f'
CLAY = '#cc5534'
TEAL = '#127f81'
BAY = ('#0e9087', '#2879a2', '#d99132', '#bb5137')
LANES = (-58, -78, -98, -118)
STEPS = (2, 5, 9, 15)       # cm
GRADES = (4, 8, 15, 25)    # %
CENTRAL_Y = -188
TIMBER_Y = -226


def _paint(s, x, y, dx, dy, color, z=.015, yaw=0):
    s.box(x, y, z-.001, dx, dy, .002, color, yaw=yaw, solid=False)


def _axis(s, x, y, length, width, north=False):
    """道路分层涂装，十字口及训练区入口刻意留出转向空间。"""
    a = pi/2 if north else 0
    z = .011 if north else .007
    def mark(d, b, ln, w, color, h=0):
        _paint(s, x+d*cos(a)-b*sin(a), y+d*sin(a)+b*cos(a),
               ln, w, color, z+h, a)
    mark(0, 0, length, width+1.6, EDGE, -.003)
    mark(0, 0, length, width, PAVING)
    for sign in (-1, 1):
        mark(0, sign*(width/2-.30), length-.6, .12, WHITE, .001)
    for i in range(-int(length/2)+5, int(length/2)-2, 10):
        mark(i, 0, 3, .13, GOLD, .0015)


def _digit(s, x, y, value, c, k=1.):
    """双位数字标出厘米或坡度百分比，所有字符沿车头 +X 方向可读。"""
    table = ('abcdef','bc','abdeg','abcdg','bcfg','acdfg','acdefg','abc',
             'abcdefg','abcdfg')
    seg = {'a':(.94,0,.15,.88), 'b':(.48,-.47,.80,.15),
           'c':(-.48,-.47,.80,.15), 'd':(-.94,0,.15,.88),
           'e':(-.48,.47,.80,.15), 'f':(.48,.47,.80,.15),
           'g':(0,0,.15,.88)}
    _paint(s, x, y, 3.25*k, 4.7*k, c, .013)
    for j, n in enumerate(f'{value:02}'):
        for key in table[int(n)]:
            u,v,a,b = seg[key]
            _paint(s, x+u*k, y+(v+.735-1.47*j)*k, a*k, b*k, WHITE, .017)


def _lane(s, a, b, y, color, value):
    # 各试验道与左右集散路齐平，入口标线在测试段之外。
    _paint(s, (a+b)/2, y, b-a, 9, EDGE, .0025)
    _paint(s, (a+b)/2, y, b-a, 7.6, PAVING, .0045)
    for sign in (-1,1):
        _paint(s, (a+b)/2, y+3.46*sign, b-a-.2, .16, color, .008)
    _digit(s, a+7, y, value, color)
    for sign in (-1,1):
        _paint(s, a+11, y+.55*sign, 1.75, .20, WHITE, .012, -.70*sign)
        for x in (a+2,b-2):
            s.cyl(x,y+sign*3.95,.51,.11,1.02,INK,n=8)
            s.cyl(x,y+sign*3.95,.88,.116,.16,color,solid=False,n=8)


def _slab(s, y, point0, point1, width, depth, color, *, dz=0., solid=True):
    """以顶面端点建倾斜长方体，按真实法向抵消半板厚，拼缝无高度跳变。"""
    x0,z0 = point0
    x1,z1 = point1
    a = atan2(z1-z0, x1-x0)
    s.box((x0+x1)/2+sin(a)*depth/2, y, (z0+z1)/2+dz-cos(a)*depth/2,
          hypot(x1-x0,z1-z0), width, depth, color, pitch=-a, solid=solid)


def _profile(start, end, grade, ease):
    """以四段渐变坡连接恒坡段，左右对称布置。"""
    run = end-start
    assert start < end < 0 and run > 4*ease
    x,z = start,0.
    profile = [(x,z)]
    for length, factor in ((ease,.25),(ease,.75),(run-4*ease,1.),
                           (ease,.75),(ease,.25)):
        x += length
        z += length*factor*grade
        profile.append((x,round(z,8)))
    return profile+[(-x,z) for x,z in reversed(profile)]


def _height(profile,x):
    for (a,za),(b,zb) in zip(profile,profile[1:]):
        if a<=x<=b:
            return za + (zb-za)*(x-a)/(b-a)
    return 0.


def _stripe(s, profile, y, x0, x1, width, color, lift=.008):
    for (a,za),(b,zb) in zip(profile,profile[1:]):
        l,r = max(a,x0), min(b,x1)
        if r-l>1.e-5:
            _slab(s,y,(l,_height(profile,l)),(r,_height(profile,r)),
                  width,.003,color,dz=lift,solid=False)


def _steps(s, meta):
    treads = 8
    run = 1.35
    left = -189.
    right = left+2*(treads-1)*run+8.
    for n,(y,cm) in enumerate(zip(LANES, STEPS)):
        h=cm/100
        _lane(s,-214,-122,y,BAY[n],cm)
        route = [[-208,y,0], [left-.5,y,0]]
        for i in range(treads*2-1):
            level = min(i+1,2*treads-1-i)
            w = 8. if level==treads else run
            x0 = left+i*run+(8.-run if i>=treads else 0.)
            x = x0+w*.5
            z = round(h*level,6)
            # 矩形碰撞体一直埋入基础 2 cm。只有端线和标尺不参与碰撞。
            s.box(x,y,(z-.02)/2,w,5.6,z+.02,('#96a7a7','#abb9b9')[i%2])
            _paint(s,x0+.035,y,.068,5.5,WHITE,z+.0035)
            for sign in (-1,1):
                _paint(s,x,y+sign*2.51,w-.01,.30,BAY[n],z+.005)
                if i%2==0:
                    s.box(x,y+sign*2.92,(z+.32)/2,.15,.16,z+.32,INK)
                    s.box(x,y+sign*2.92,z+.29,.155,.165,.075,GOLD,solid=False)
            route.append([round(x,5),y,z])
        route.extend([[round(right+.5,5), y, 0],[-128,y,0]])
        key=f'steps_{cm:02}'
        meta['routes'][key]=route
        meta['route_labels'][key]=f'{cm} cm 台阶'
        meta['steps'].append(dict(id=key,height_m=h,treads=treads,
                                  tread_m=run,plateau_m=8.,width_m=5.6,
                                  start=left,end=right,y=y))


def _gravel(s,meta):
    """固定散石，主石块有碰撞，细粒只作视觉层。种子不依赖其他分区。"""
    rng=Random(801125)
    colors=('#887969','#656265','#b9ad94','#817f79','#575655','#9c9488')
    for n,y in enumerate(LANES):
        _lane(s,-110,-6,y,BAY[n],n+1 if n<3 else 0)
        key='bypass' if n==3 else 'gravel_'+str(n+1)
        meta['routes'][key]=[[-104,y,0],[-89,y,0],[-34,y,0],[-16,y,0]]
        meta['route_labels'][key]='无障碍绕行' if n==3 else ('细','中','粗')[n]+'碎石道'
        if n==3:
            for x in range(-93,-15,8):
                _paint(s,x,y,3,.12,WHITE,.009)
            continue
        lo,hi=((.015,.032),(.034,.066),(.067,.125))[n]
        _paint(s,-61.5,y,55,5.5,('#ab9d83','#948b79','#847967')[n],.007)
        for side in (-1,1):
            s.box(-61.5,y+side*2.84,.07,55,.16,.14,EDGE)
            for x in range(-88,-33,4):
                _paint(s,x,y+side*2.84,1.55,.15,INK,.143)
        rocks = 0
        # 微小扰动的交错分布。每道穿插五组左右轮迹都能遇到的横向密集带。
        for band in range(5):
            for row in range(6):
                for i in range(12):
                    if i not in (5,6) and rng.random()<.17:
                        continue
                    x=-86+11.1*band+row*.49+rng.uniform(-.10,.10)
                    v=y+(i-5.5)*.421+rng.uniform(-.062,.062)
                    r=rng.uniform(.080+.02*n,.132+.018*n)
                    h=rng.uniform(lo,hi)
                    # 小角倾斜，最高点不超过档位上界，最低面埋入地基。
                    a=rng.uniform(.02,.19)*h/r
                    depth=(h+.025)/cos(a)
                    z=(h-.025)*.5-r*sin(a)
                    s.cyl(x,v,z,r,depth,rng.choice(colors),yaw=rng.random()*pi*2,
                          pitch=a,n=rng.randrange(5,9))
                    rocks+=1
        # 砾屑低于主石块，逐粒随机偏转。只画近地纹理，减少碰撞开销。
        for i in range(600):
            x,v = rng.uniform(-88.8,-34.2),y+rng.uniform(-2.63,2.63)
            r=rng.uniform(.015,.055)
            a=rng.uniform(-pi,pi)
            u,w=cos(a)*r,sin(a)*r
            col=rng.choice(colors)
            peak=(x,v,.009+min(lo*.55,r*.36))
            rim=[(x+u,v+w,.0071),(x-.74*w,v+.74*u,.0071),
                 (x-u,v-w,.0071),(x+.64*w,v-.64*u,.0071)]
            for j in range(4):
                s.extra.append((col,[rim[j-1],rim[j],peak]))
        meta['gravel'].append(dict(id=key,y=y,width_m=5.5,high_m=hi,low_m=lo,
                                    rocks=rocks,start=-89,end=-34))



def _slopes(s,meta):
    for n,(y,pct) in enumerate(zip(LANES,GRADES)):
        _lane(s,6,214,y,BAY[n],pct)
        profile=[(x+110,z) for x,z in _profile(-68,-16,pct/100,4)]
        for (a,h),(b,k) in zip(profile,profile[1:]):
            _slab(s,y,(a,h),(b,k),6.4,.25,'#72878d')
            for side in (-1,1):
                _slab(s,y+side*3.06,(a,h),(b,k),.26,.42,BAY[n],dz=.17)
                _slab(s,y+side*2.66,(a,h),(b,k),.14,.004,WHITE,dz=.006,solid=False)
            # 侧面防护板与石质路基按纵断面收口，封闭的部分用内接阶梯体填充。
            count=max(1,round((b-a)/4))
            for i in range(count):
                x0=a+(b-a)*i/count
                x1=a+(b-a)*(i+1)/count
                zmin=min(_height(profile,x0),_height(profile,x1))-.10
                if zmin>.02:
                    s.box((x0+x1)/2,y,zmin/2,x1-x0,6.16,zmin,'#606f73')
            for sign in (-1,1):
                yy=y+sign*3.10
                low1,low2=max(.008,h-.17),max(.008,k-.17)
                if max(low1,low2)>.009:
                    face=[(a,yy,-.024),(b,yy,-.024),(b,yy,low2),(a,yy,low1)]
                    if sign==1:face.reverse()
                    s.extra.append(('#819192',face))
        for i,x in enumerate(range(46,177,8)):
            h=_height(profile,x)
            for sign in (-1,1):
                s.box(x,y+sign*3.09,h*.5+.27,.28,.28,h+.54,STEEL)
                s.box(x,y+sign*3.09,h+.55,.30,.30,.16,WHITE,solid=False)
            _stripe(s,profile,y,x-1.2,x+1.2,.118,GOLD)
        key=f'grade_{pct:02}'
        meta['routes'][key]=[[12,y,0]]+[[x,y,z] for x,z in profile]+[[202,y,0]]
        meta['route_labels'][key]=f'{pct}% 纵坡'
        meta['grades'].append(dict(id=key,y=y,width_m=6.4,grade=pct/100,profile=profile))


def _bridge(s,meta,timber):
    """东西向两座独立桥梁，每个拼接点由相同的端点生成面板与侧边护栏。"""
    if timber:
        y,width,depth,grade,edge=TIMBER_Y,3.6,.24,3.2/48,.88
        deck,beam,guard='#9d795c','#644d40','#c29d73'
        profile=_profile(-88,-24,grade,8)
        piers=(18,36,54,68)
        key='timber_bridge'
        title='木栈桥'
    else:
        y,width,depth,grade,edge=CENTRAL_Y,10.4,.48,.084,1.12
        deck,beam,guard='#485961',INK,CLAY
        profile=_profile(-184,-64,grade,10)
        piers=(54,81,108,135,156)
        key='arch_bridge'
        title='双肋钢拱桥'
    e=width/2
    for (a,h),(b,k) in zip(profile,profile[1:]):
        _slab(s,y,(a,h),(b,k),width,depth,deck)
        for side in (-1,1):
            # 连续混凝土缘石，上添扶手。两条纵向承重梁之间留出通风空间。
            _slab(s,y+side*(e-.14),(a,h),(b,k),.25,.35,guard,dz=.23)
            _slab(s,y+side*(e-.15),(a,h),(b,k),.115,.12,guard,dz=edge)
            _slab(s,y+side*(e-.15),(a,h),(b,k),.063,.074,STEEL,dz=edge*.62,solid=False)
            _slab(s,y+side*(e-.45),(a,h),(b,k),.108,.003,WHITE,dz=.006,solid=False)
            _slab(s,y+side*(.6*e),(a,h),(b,k),.30 if timber else .6,
                  .22 if timber else .60,beam,dz=-depth+.025)
    # 逐点沿面布设护栏立杆，桥口位置无横杆。
    start=profile[0][0]
    for n,x in enumerate(range(start,1-start,4)):
        z=_height(profile,x)
        for side in (-1,1):
            s.box(x,y+side*(e-.15),z+edge/2,.12,.12,edge,beam)
            if n%2==0:
                s.box(x,y+side*(e-.15),z+edge+.033,.15,.15,.096,
                      GOLD if timber else WHITE,solid=False)
    for x in range(start+1,-start,2 if timber else 10):
        if timber:
            _stripe(s,profile,y,x-.025,x+.025,width-.56,beam,.004)
        else:
            _stripe(s,profile,y,x,x+3,.15,GOLD)
    for X in piers:
        for sign in (-1,1):
            x=sign*X
            z=_height(profile,x)
            cap=z-depth-(.22 if timber else .60)
            if timber:
                s.box(x,y,cap-.10,.46,width+.4,.26,beam)
                for side in (-1,1):
                    s.cyl(x,y+side*1.24,cap/2,.194,cap,beam,n=10)
                    s.rod((x,y+side*1.2,.075),(x,y-side*1.2,cap-.12),.079,guard,True,7)
            else:
                s.box(x,y,cap-.36,2.6,width+.6,.88,'#9ea8aa')
                for side in (-1,1):
                    s.cyl(x,y+side*3.12,cap/2,.85,cap,'#a2acaf',n=14)
                    s.box(x,y+side*3.12,.20,2.84,2.84,.40,STEEL)
                    s.cyl(x,y+side*3.12,cap-.86,1.02,.34,CLAY,solid=False,n=14)
    if timber:
        # 木桥自身也是回路，可直接走桥下南北通道。
        for side in (-1,1):
            for d in (-1,1):
                s.cyl(side*90,y+d*2.2,.85,.22,1.7,beam,n=10)
                s.cyl(side*90,y+d*2.2,1.61,.226,.18,WHITE,solid=False,n=10)
    else:
        # 主跨的两根橙红钢肋、垂直吊杆和顶面交叉横撑。净高按实际最低梁端计算。
        for side in (-1,1):
            yy=y+side*(e+.34)
            arc=[]
            for x in range(-54,55,6):
                z=8.20+19.50*(1.-(x/54.)**2)
                arc.append((x,yy,z))
                if abs(x)<54:
                    s.rod((x,yy,8.15),(x,yy,z),.079,STEEL,True,7)
                s.box(x,y+side*(e+.035),8.10,.46,.99,.42,INK)
            for a,b in zip(arc,arc[1:]):
                s.rod(a,b,.52,CLAY,True,10)
                if side==1 and abs(a[0])<=36 and abs(b[0])<=36:
                    s.rod(a,(a[0],2*y-yy,a[2]),.28,CLAY,True,8)
                    s.rod(a,(b[0],2*y-yy,b[2]),.122,INK,True,7)
                    if b[0]==36:
                        s.rod(b,(b[0],2*y-yy,b[2]),.28,CLAY,True,8)
    # 地坪标识与桥宽对应，伸入引桥下 2 cm 以消除背景缝隙。
    for sign in (-1,1):
        extent=214.
        length=extent+start
        _paint(s,sign*(-start+length/2),y,length+.04,width,'#696e6b' if timber else deck,.004)
        for j in (-1,1):
            _paint(s,sign*(-start+length/2),y+j*(e-.33),length-.4,.13,WHITE,.006)
        for n in range(2,int(length)-3,9):
            _paint(s,sign*(-start+n),y,2.9,.15,GOLD,.006)
    meta['bridges'].append(dict(id=key,y=y,width_m=width,profile=profile,
                                elevation_m=profile[5][1],grade=grade,
                                min_clearance_m=round(profile[5][1]-depth+.025-(.22 if timber else .60),3)))
    meta['routes'][key]=[[-205,y,0]]+[[x,y,z] for x,z in profile]+[[205,y,0]]
    meta['route_labels'][key]=title


def _landscaping(s):
    # 独立随机序列，不因其他分区、加载次序或视点改变。
    rng=Random(771)
    for side in (-1,1):
        for row in range(17):
            x=side*rng.uniform(243,260)
            y=-260+row*13+rng.uniform(-2,2)
            if abs(y+188)<18 or abs(y+73)<18:continue
            s.tree(x,y,rng.uniform(6,15),1)
            if row%2:
                s.tree(x-side*5,y+2,rng.uniform(4,8),0)
        s.pad(side*246,-188,8)
        for x in (side*205,side*169,side*123,side*71,side*28):
            s.tree(x,-267,8+rng.random()*4,1)
            s.tree(x+7,-263,5+rng.random()*3,1)
        for j in range(15):
            x=side*rng.uniform(32,204)
            y=rng.uniform(-163,-151)
            r=rng.uniform(.6,2.)
            s.ball(x,y,r*.32,r,rng.choice(('#756f68','#8c8981','#aaa596')))
            if j%3==1:
                s.tree(x,y+3,5+rng.random()*4,1)
    for x in range(-196,209,40):
        if abs(x)<14:continue
        for y,sg in ((-31,-1),(-256,1)):
            s.cyl(x,y,2.9,.095,5.8,INK,n=8)
            s.rod((x,y,5.69),(x,y+sg*1.5,6.19),.08,STEEL,True,6)
            s.box(x,y+sg*1.61,6.12,.48,.97,.16,WHITE)


def build(s):
    """向空场景添加南区。路线 z 是标称路面高度，未加车身或显示高度。"""
    meta=dict(spawn=[-205,CENTRAL_Y,.015,0],routes={},route_labels={},steps=[],
              gravel=[],grades=[],bridges=[],views=[])
    for x in (-220,0,220):
        _axis(s,x,-132,244,10,True)
    _axis(s,-116,-86.5,103,10,True)
    for y in (-40,-134,-248):
        _axis(s,0,y,428,10)
    _steps(s,meta)
    _gravel(s,meta)
    _slopes(s,meta)
    _bridge(s,meta,False)
    _bridge(s,meta,True)
    _landscaping(s)
    meta['routes']['under_bridges']=[[0,y,0] for y in (-11,-144,-188,-226,-248)]
    meta['route_labels']['under_bridges']='双桥下穿'
    for label,x,y,z,d,yaw,pitch,route in (
            ('南区全景',0,-143,2,416,80,48,'arch_bridge'),
            ('分级台阶',-178,-98,.7,27,23,26,'steps_09'),
            ('碎石横带',-71,-98,.1,11,32,24,'gravel_3'),
            ('多档坡道',110,-85,4,162,54,28,'grade_15'),
            ('钢拱桥',0,CENTRAL_Y,10,111,61,19,'arch_bridge'),
            ('木栈桥',0,TIMBER_Y,2.2,56,42,14,'timber_bridge'),
            ('桥下通道',0,CENTRAL_Y,2,24,-90,1,'under_bridges')):
        meta['views'].append(dict(label=label,x=x,y=y,z=z,distance=d,yaw=yaw,
                                  pitch=pitch,route=route))
    return meta
