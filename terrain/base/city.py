"""青岚的天际线与花园居住区。尺寸单位为米，局部坐标与全图同向。"""
from math import atan2, cos, hypot, pi, sin
from random import Random

_HAZE = '#d5dcdb'
_WHITE = '#f4f3e9'
_AMBER = '#ffbe51'
_INK = '#263d4c'
_VEHICLES = ['#bd4b3a', '#266482', '#ede7d1', '#7c958f', '#3c4a5a', '#f6b755']
_GLASS = ['#306481', '#41778a', '#457e8d', '#455773', '#246673', '#3f5971']
_STONE = ['#ddd7c6', '#bccad2', '#e2d5c5', '#eae7dc', '#d9c4ac']
_TILES = ['#a9573d', '#41576a', '#638483', '#b16441', '#7e5047', '#716163']


def _stripe(s, a, b, z, w, color, height=.018):
    """只画地坪线或装饰条，避免把毫米级路面标线变成路障。"""
    dx, dy = b[0] - a[0], b[1] - a[1]
    s.box((a[0]+b[0])/2, (a[1]+b[1])/2, z, hypot(dx, dy)+.02,
          w, height, color, yaw=atan2(dy, dx), solid=False)


def _loop(s, x, y, rx, ry, width, z, color, n=44):
    a = (x+rx, y)
    for k in range(1, n+1):
        ang = 2*pi*k/n
        b = (x+rx*cos(ang), y+ry*sin(ang))
        _stripe(s, a, b, z, width, color)
        a = b


def _roads(s, layout):
    # 侧路末端在主干路的两侧收口，两区均有外围环线。
    for u in layout:
        for v in (-u, u):
            for d in (-1, 1):
                s.road(v, 9.1*d, v, 266*d, w=8)
                s.road(9.1*d, v, 266*d, v, w=8)


def _auto(s, x, y, yaw, paint, bus=False):
    """一辆停泊车辆用一个主碰撞盒。轮胎与后视窗为外观细节。"""
    def part(dx, dy, z, l, w, h, c, solid=False):
        s.box(x+dx*cos(yaw)-dy*sin(yaw), y+dx*sin(yaw)+dy*cos(yaw),
              z, l, w, h, c, yaw=yaw, solid=solid)
    a,b,h = (5.7, 1.33, 3.2) if bus else (2.27, .94, 1.55)
    part(0, 0, h*.51, 2*a, 2*b, h*.97, paint, True)
    part(-.14, 0, h*.756, 2*a+.05, 2*b+.05, h*.31, _INK)
    part(0, 0, h*.984, 2*a, 2*b+.04, h*.069, paint)
    for d in (-1, 1):
        for e in (-1, 1):
            part(e*a*.68, d*b, h*.14, h*.33, .16, h*.28, '#223138')
            part(e*a, d*b*.72, h*.46, .12, .32, .18, _WHITE if e>0 else '#eb553b')
        if bus:
            for i in range(-4, 5):
                part(i*1.17, d*b, h*.76, .084, .12, h*.32, _HAZE)
        else:
            part(.15, d*b, 1.16, .11, .11, .56, paint)
    if bus:
        part(0,0,3.37,3.5,1.9,.25,_HAZE)


def _carpark(s, x, y, rng, pairs=7):
    s.box(x, y, .039, pairs*6+10, 43, .026, '#667684', solid=False)
    for d in (-1, 1):
        for k in range(2*pairs+1):
            xx = x + (k-pairs)*3
            s.box(xx, y+12*d, .061, .13, 5.7, .012, _WHITE, solid=False)
            s.box(xx, y+5*d, .061, .13, 5.7, .012, _WHITE, solid=False)
            if k<2*pairs and k%4==0:
                _auto(s, xx+1.5, y+12*d, pi/2*d, rng.choice(_VEHICLES))
        s.box(x, y+14.82*d, .065, pairs*6, .12, .012, _WHITE, solid=False)
    for v in (-8,8):
        for d in (-1,1):
            _stripe(s, (x+v, y+.3), (x+v-1.2*d, y+1.5), .072,.20,_WHITE)


def _streetcorner(s, x, y):
    """一组人行横道和具备横向挑臂的信号灯。"""
    for k in range(-4,5):
        s.box(x+k*.79,y+7,.082,.44,3,.018,_WHITE,solid=False)
    s.cyl(x+5.8,y+5.7,2.85,.13,5.7,_INK,n=8)
    s.box(x+3.7,y+5.7,5.6,4.35,.16,.17,_INK,solid=False)
    s.box(x+1.72,y+5.7,5.14,.49,.42,1.34,_INK)
    for k,c in enumerate(('#d74230','#feb04a','#22ac79')):
        s.cyl(x+1.72,y+5.46,5.55-.41*k,.155,.075,c,roll=pi/2,solid=False,n=8)


def _plaza(s, x, y, rng):
    s.box(x,y,.042,67,66,.036,'#c6cabb',solid=False)
    for d in (-1,1):
        for e in (-1,1):
            s.box(x+d*21,y+e*19,.08,17,15,.036,'#799b64',solid=False)
            s.tree(x+d*21,y+e*19,rng.uniform(7,12),kind=0)
        for t in (-8, 8):
            s.box(x+t,y+d*22,.35,3,.73,.7,'#8a6244')
            s.box(x+t,y+d*22+d*.33,.93,3,.11,.56,'#ba865b',solid=False)
    # 阶梯水景为静态装饰，中心灯柱同时提供纵向尺度线索。
    s.cyl(x,y,.3,10.5,.6,_WHITE,n=24)
    s.cyl(x,y,.622,9.7,.04,'#51a9bc',solid=False,n=24)
    s.cyl(x,y,1.1,2.55,2.2,_HAZE,n=16)
    s.cyl(x,y,2.24,3.7,.16,_WHITE,n=20)
    s.cyl(x,y,6.32,.45,8,'#d1a15b',n=10)
    s.ball(x,y,10.7,.93,'#f2d488',solid=False)
    for i in range(12):
        a=i*pi/6
        s.cyl(x+7*cos(a),y+7*sin(a),1.23,.13,1.2,'#98dae3',solid=False,n=6)


def _tower(s,x,y,w,d,z,h,glass,stone,pattern):
    """玻璃幕墙的水平层线、竖梃、交错室内光带均为纯视觉。"""
    s.box(x,y,z+h/2,w,d,h,glass)
    floors=max(2,int(h/4))
    for k in range(1,floors):
        zz=z+h*k/floors
        c=stone if k%4==0 or pattern==1 else '#88a4ad'
        s.box(x,y,zz,w+.23,d+.23,.51 if k%4==0 else .24,c,solid=False)
        if k%3==pattern%3:
            for sign in (-1,1):
                for i in range(-2,3):
                    if (i*sign+k+pattern)%3==1:
                        s.box(x+i*w/6,y+sign*(d/2+.019),zz+1.62,w*.121,.059,1.9,
                              '#a8c9ca' if k%2 else '#7ba1ab',solid=False)
    count=6 if pattern==2 else 4
    for sign in (-1,1):
        for k in range(count+1):
            u=k/count-.5
            s.box(x+w*u,y+sign*d/2,z+h/2,.34,.5,h,stone,solid=False)
            s.box(x+sign*w/2,y+d*u,z+h/2,.49,.34,h,stone,solid=False)
    s.box(x,y,z+h-.08,w+.4,d+.4,.30,_HAZE,solid=False)


def _hvac(s,x,y,z):
    s.box(x,y,z+1.45,8.3,7,2.90,'#96aaaf')
    for u in (-2,2):
        s.cyl(x+u,y,z+2.97,1.56,.18,_INK,solid=False,n=10)
        s.cyl(x+u,y,z+3.08,.48,.08,_HAZE,solid=False,n=8)
    for u in range(-3,4):
        s.box(x+u,y-3.54,z+1.5,.45,.08,1.86,_INK,solid=False)


def _atrium(s,x,y):
    """会展中心保留中间无柱通道，净高 9 m。"""
    for u in (-20,20):
        s.box(x+u,y,4.5,10,46,9,'#456779')
        for v in (-21,-14,-7,0,7,14,21):
            s.box(x+u,y+v,4.5,10.25,.88,9,_WHITE,solid=False)
    s.box(x,y,14,52,48,10,'#427283')
    for i in range(-5,6):
        s.box(x+i*4.8,y,14.45,.38,48.45,10.8,_WHITE,solid=False)
        s.box(x+i*4.8,y,19.58,2.35,46,.24,'#607782',solid=False)
    for d in (-1,1):
        s.box(x,y+22*d,9.6,54,4,1.2,'#d69b54')
        for k in range(-3,4):
            s.box(x+k*3.2,y+d*30,.06,1.72,5,.023,_WHITE,solid=False)
    for i in range(-5,6):
        s.box(x,y+3*i,.054,.15,1.6,.015,_AMBER,solid=False)



def _beacon(s,x,y):
    """北部阶梯退台，尖顶天线形成远处的高度标尺。"""
    for level,(z,top,width) in enumerate(((0,23,55),(23,101,40),(101,162,32),(162,192,24))):
        _tower(s,x,y,width,width,z,top-z,'#235775','#d3e3df',2)
        for u in (-1,1):
            for v in (-1,1):
                s.box(x+u*width/2,y+v*width/2,(z+top)/2,1.15,1.15,
                      top-z,'#cca96a',solid=False)
        for h in (top-3,top-1):
            s.box(x,y,h,width+.79,width+.79,.78,_AMBER,solid=False)
    s.cyl(x,y,197,9.5,10,_HAZE,n=8)
    s.cyl(x,y,205,5,6,_INK,n=8)
    s.cyl(x,y,214,.68,12,_HAZE,n=8)
    for z in (211,215,219):
        s.cyl(x,y,z,.7,1.75,'#d84f39',solid=False,n=8)


def skyline(s):
    """高层区。入口、广场、商务楼、天桥及架空层均与周边环路相通。"""
    rng=Random(34216)
    _roads(s,(92,182,266))
    for u in (-182,-92,92,182):
        for v in (-182,-92,92,182):
            _streetcorner(s,u,v)
    centers=(-224,-137,-51,51,137,224)
    for i,x in enumerate(centers):
        for j,y in enumerate(centers):
            p=x,y
            if p in [(-51,51),(-224,-51),(137,-137),(224,224),(-137,-224)]:
                _plaza(s,x,y,rng)
                continue
            if p in [(-51,-51),(224,51),(-224,224),(51,-224)]:
                _carpark(s,x,y,rng)
                _auto(s,x+10,y+28,0,'#228c9e',True)
                for u in (-25,25):
                    s.tree(x+u,y-27,10)
                continue
            s.box(x,y,.018,68,68,.034,'#b7bdbb',solid=False)
            if p in [(51,-51),(224,-224)]:
                _atrium(s,x,y)
                continue
            if p==(51,51):
                _beacon(s,x,y)
                continue
            stone=rng.choice(_STONE)
            glass=rng.choice(_GLASS)
            for u in (-1,1):
                s.tree(x+u*28,y-28,rng.randint(7,10),kind=(i+j)%2)
            if p in [(51,224),(-224,-137),(137,51),(-137,51)]:
                # 八角塔，顶部机房和楼层挑檐。
                top=rng.choice([62,78,82,97,126])
                s.cyl(x,y,top/2,22,top,glass,n=12)
                for z in range(3,top,4):
                    s.cyl(x,y,z,22.3,.57,stone,solid=False,n=12)
                for k in range(12):
                    a=k*pi/6
                    s.box(x+22*cos(a),y+22*sin(a),top/2,.7,.7,top,_WHITE,yaw=a,solid=False)
                s.cyl(x,y,top+2,12,4,stone,n=12)
                _hvac(s,x,y,top+4)
                continue
            if p in [(-224,137),(-137,137)]:
                _tower(s,x,y,38,38,0,114 if x==-224 else 96,'#457c90',_WHITE,0)
                _hvac(s,x,y,114 if x==-224 else 96)
                continue
            if p==(-51,-137):
                # 屋面标记的下方是单独一整块水平碰撞面。
                _tower(s,x,y,48,44,0,61,'#386a7b',_WHITE,2)
                s.box(x,y,61.5,49,45,1,'#667479')
                s.pad(x,y,r=12,z=62)
                continue
            h=rng.choice([33,41,54,59,77,88,103,119,132])
            w,d=rng.randint(28,42),rng.randint(28,42)
            k=(i+j)%3
            _tower(s,x,y,48,47,0,13,'#627e86',stone,1)
            _tower(s,x,y,w,d,13,h,glass,stone,k)
            if k==0:
                _tower(s,x+1,y-1,w-10,d-10,13+h,17,glass,stone,2)
                h+=17
            _hvac(s,x,y,13+h)
            for u in (-1,1):
                s.box(x+u*4.4,y-25.5,2,.38,.38,4,stone)
            s.box(x,y-25.5,4.25,11.5,5,.5,stone)
    # 两栋塔楼的内侧面分别为 -205 和 -156，连廊贴合墙面。
    s.box(-180.5,137,56,49,8,8,'#377b8a')
    for zz in (52.3,59.7):
        s.box(-180.5,137,zz,49,8.5,.68,_WHITE,solid=False)
    for i in range(13):
        s.box(-204.5+4*i,137,56,.24,8.4,7.8,_WHITE,solid=False)


def _house(s,x,y,side,rng):
    """双坡屋顶用两块同角度的薄板形成，屋脊、窗框和光伏片分层建模。"""
    w,d=18,14
    h=rng.choice([4.4,7.5,7.5,8.1])
    rise=rng.uniform(2.6,4.2)
    body,roof=rng.choice(_STONE),rng.choice(_TILES)
    s.box(x,y,h/2,w,d,h,body)
    slope=atan2(rise,8)
    for e in (-1,1):
        s.box(x,y+e*4,h+rise/2-.08,w+1.5,hypot(8,rise),.34,roof,roll=-e*slope)
        if e==-1 and rng.randint(0,3)!=0:
            for k in range(5):
                for j in (-1,1):
                    off=j*1.10
                    s.box(x+(k-2)*2.03,y-4+off,h+rise/2+.19+off*rise/8,
                          1.92,2.19,.095,'#254865',roll=slope,solid=False)
        for z in ([2.4,5.6] if h>5 else [2.4]):
            for i in (-6,-3,3,6):
                s.box(x+i,y+e*7.035,z,1.86,.09,1.60,_INK,solid=False)
                s.box(x+i,y+e*7.115,z,.095,.09,1.63,_WHITE,solid=False)
                s.box(x+i,y+e*7.14,z-.77,2.09,.22,.12,_WHITE,solid=False)
            for i in (-3.4,3.4):
                s.box(x+e*9.05,y+i,z,.12,1.71,1.49,'#385669',solid=False)
        for j in range(8):
            span=15.8*(1-(j+.5)/8)
            s.box(x+e*8.91,y,h+(j+.5)*rise/8-.1,.19,span,rise/8+.02,body,solid=False)
    s.box(x,y,h+rise,.6+w,.42,.38,roof,solid=False)
    s.box(x,y+side*7.05,1.3,1.75,.16,2.6,'#784838',solid=False)
    s.box(x,y+side*8,2.86,3.4,2.15,.24,roof,solid=False)
    s.box(x,y+side*13,.04,2.7,12,.027,'#d9d3b8',solid=False)
    s.box(x+6,y+1.6,h+rise-.33,1.1,1.23,2.4,'#8a5343',solid=False)


def _cottages(s,x,y,rng):
    s.road(x-58,y,x+58,y,w=7)
    for d in (-1,1):
        for k in (-45,-15,15,45):
            _house(s,x+k,y+d*23,-d,rng)
            # 低花墙与后院留出间隙，以便小车沿庭院绕行。
            s.box(x+k,y+d*39,.52,22,.65,1.04,'#5e834f')
        s.tree(x+30*d,y+d*44,rng.uniform(8,12),kind=1)
        s.tree(x-32*d,y+d*12,rng.uniform(7,9))
    for d in (-1,1):
        s.box(x,y+50*d,.033,110,3,.022,'#cfbf9e',solid=False)
        _auto(s,x+30*d,y+7*d,0,rng.choice(_VEHICLES))


def _residence(s,x,y,rng):
    # 四栋回字式公寓形成向各个方向开口的共享小院。
    for u in (-30,30):
        for v in (-32,32):
            xx,yy=x+u,y+v
            h=rng.choice([14,17.4,20.8])
            stone=rng.choice(_STONE)
            s.box(xx,yy,h/2,40,18,h,stone)
            for z in range(2,int(h),3):
                for d in (-1,1):
                    s.box(xx,yy+d*9,z,37,.23,1.73,'#375c6c',solid=False)
                    for p in range(-18,19,4):
                        s.box(xx+p,yy+d*9,z,.51,.37,2.16,stone,solid=False)
                    s.box(xx,yy+9.24*d,z-1,37,.9,.19,_WHITE,solid=False)
            s.box(xx,yy,h+.32,41,19,.64,'#737e85')
            _hvac(s,xx,yy,h+.64)
            s.tree(x+u,y+v*.42,rng.randint(6,9))
    s.road(x-58,y,x+58,y,w=6)
    for k in (-3,-2,-1,0,1,2,3):
        s.box(x+k*2.5,y+49,.028,1.7,7,.02,'#c2b897',solid=False)



def _school(s,x,y,rng):
    # 环形田径场俯视图。地坪由内外同心圆弧和直道构成。
    y0=y-14
    s.box(x,y0,.027,105,64,.02,'#74a66a',solid=False)
    for d in (-1,1):
        s.cyl(x+22*d,y0,.049,29,.018,'#b55741',solid=False,n=48)
        s.cyl(x+22*d,y0,.087,20,.018,'#619363',solid=False,n=48)
    s.box(x,y0,.063,44,58,.026,'#b55741',solid=False)
    s.box(x,y0,.105,44,40,.015,'#619363',solid=False)
    for d in (-1,1):
        for r in [20.4,22.1,23.7,25.3,26.95,28.52]:
            _stripe(s,(x-22,y0+d*r),(x+22,y0+d*r),.134,.135,_WHITE)
            a=(x+22*d,y0-r)
            for k in range(1,25):
                t=pi*k/24
                b=(x+d*(22+r*sin(t)),y0-r*cos(t))
                _stripe(s,a,b,.134,.135,_WHITE)
                a=b
        _stripe(s,(x-29,y0+d*16),(x+29,y0+d*16),.13,.19,_WHITE)
        _stripe(s,(x+29*d,y0-16),(x+29*d,y0+16),.13,.19,_WHITE)
        for e in (-1,1):
            s.cyl(x+29*d,y0+3.2*e,1.18,.09,2.36,_WHITE,n=8)
        s.box(x+29*d,y0,2.36,.17,6.6,.17,_WHITE)
    _stripe(s,(x,y0-16),(x,y0+16),.128,.16,_WHITE)
    _loop(s,x,y0,5.2,5.2,.16,.132,_WHITE,26)
    _tower(s,x-6,y+37,81,19,0,15,'#47778a','#e1c5a1',1)
    s.box(x-6,y+37,15.4,83,21,.8,'#9f5843')
    s.box(x-5,y+26.3,4.65,25,2.8,.5,_HAZE)
    for t in (-16,0,17):
        s.box(x+t-5,y+27.2,2,3.34,1,4,_INK,solid=False)
    for d in (-1,1):
        s.tree(x+d*50,y+24,8)
        s.tree(x+d*50,y+40,8)
    _auto(s,x+44,y+35,pi/2,'#edb238',True)


def _garden(s,x,y,rng):
    """环形草径与曲线步道穿过树林。凉亭下可穿行。"""
    s.box(x,y,.017,108,106,.026,'#7da16c',solid=False)
    _loop(s,x,y,49,45,4,.062,'#e6d2ad',56)
    path=[(x-59+118*i/48,y+sin(2*pi*i/48)*15) for i in range(49)]
    for a,b in zip(path,path[1:]):
        _stripe(s,a,b,.085,4.8,'#e3cea7')
    for k in range(12):
        a=2*pi*(k+.5)/12
        s.tree(x+39*cos(a),y+34*sin(a),rng.uniform(6,12),kind=k%2)
    # 六边形廊亭和花坛。
    for k in range(6):
        a=k*pi/3
        s.cyl(x+7*cos(a),y+7*sin(a),2.2,.33,4.4,'#925d41',n=8)
    s.cyl(x,y,4.7,9.4,.6,'#a8563e',n=6)
    s.cyl(x,y,5.6,6.5,1.2,'#954d38',n=6)
    s.cyl(x,y,6.6,3.9,.8,'#864434',n=6)
    for d in (-1,1):
        s.cyl(x+9*d,y-21*d,.32,7,.64,'#b6896c',n=15)
        for i in range(21):
            a=2*pi*i/21
            s.ball(x+9*d+5*cos(a),y-21*d+5*sin(a),.85,.63,
                   ['#e27762','#d8c863','#f8cdc2'][i%3],solid=False)


def _market(s,x,y,rng):
    _carpark(s,x+23,y-17,rng,pairs=6)
    s.box(x-29,y,6,34,93,12,'#d3cec0')
    s.box(x-29,y,12.5,36,95,1,'#62939b')
    s.box(x-11.93,y,3.4,.25,84,5.33,'#3e6a78',solid=False)
    s.box(x-10.72,y,6.54,3.5,89,.6,'#cd623d')
    for k in range(-40,42,5):
        s.box(x-11.7,y+k,3.21,.45,.46,6.4,_WHITE,solid=False)
    for k in range(-4,5):
        for j in (-1,1):
            s.box(x-29+j*8,y+k*9,13.15,10,7,.24,'#375875',solid=False)
    # 入口廊棚，棚柱下方留有连续通路。
    for e in (-1,1):
        for d in (-1,1):
            s.cyl(x+23+e*17,y+25+d*7,2.35,.28,4.7,_INK,n=8)
    s.box(x+23,y+25,5,37,17,.6,'#efc971')
    for u in (-12,-4,4,12):
        s.box(x+23+u,y+25,5.42,6,15,.18,'#405d78',solid=False)
    _auto(s,x+20,y+42,0,'#af553b',True)


def _chapel(s,x,y,rng):
    """钟楼和双排林荫步道。"""
    s.box(x,y,.02,109,102,.035,'#b6b69a',solid=False)
    s.box(x,y+12,6,27,44,12,'#e0d4bc')
    for d in (-1,1):
        s.box(x+7.5*d,y+12,16,17,46,.7,'#944934',pitch=d*atan2(8,15))
        for i in range(-1,6):
            s.box(x+d*13.53,y+5*i,7,.23,1.71,6.31,'#294d5e',solid=False)
        for v in (-41,-25,-9,7,23,39):
            s.tree(x+d*32,y+v,10,kind=1)
    s.box(x,y-15,14,13,12,28,'#e0cdb0')
    s.box(x,y-15,28.5,14,13,1,'#8c513b')
    s.cyl(x,y-15,31,6,5,'#4f6874',n=8)
    s.cyl(x,y-15,36,3.5,5,'#485862',n=8)
    s.cyl(x,y-21.18,22,3,.46,_WHITE,roll=pi/2,solid=False,n=24)
    s.box(x,y-21.43,22.91,.23,.12,1.82,_INK,solid=False)
    s.box(x+.68,y-21.43,22,1.54,.12,.22,_INK,solid=False)
    s.box(x,y-21.03,2.77,4,.36,5.54,'#573e32',solid=False)
    s.box(x,y-37,.045,10,32,.018,'#ecdcb9',solid=False)


def town(s):
    """低层片区，支路环线连接学校、花园、钟楼、公寓、排屋和社区商业。"""
    _roads(s,(138,266))
    rng=Random(93314)
    for u in (-138,138):
        for v in (-138,138):
            _streetcorner(s,u,v)
    blocks=(
        (_school, _cottages, _cottages, _residence),
        (_cottages, _residence, _garden, _market),
        (_cottages, _residence, _cottages, _market),
        (_garden, _chapel, _cottages, _school))
    for row,y in zip(blocks,(202,72,-72,-202)):
        for fun,x in zip(row,(-202,-72,72,202)):
            fun(s,x,y,rng)

