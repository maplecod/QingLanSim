"""青岚港区及工业设施。全部尺寸为米，坐标以各分区中心为原点。"""
from math import atan2, pi, hypot, sin, cos
from random import Random

# 暖色钢构配蓝绿色玻璃，箱体色按确定的种子选取。
INK, STEEL, MIST, ICE = '#334757', '#647a86', '#a5b6bc', '#e2e8e7'
BLUE, GLASS, TEAL = '#296388', '#295568', '#197f85'
OCHRE, GOLD, RED = '#db882a', '#f4bb46', '#c24d31'
SAND, ASPH, LIME = '#c9b498', '#777f85', '#a6bd57'
COLORS = ['#c2503d', '#b24436', '#c66436', '#d3a74e', '#327d80',
          '#1b6e77', '#2d6593', '#345777', '#92acb1', '#dfddd2']


def _deco(s,x,y,z,w,d,h,c,yaw=0,pitch=0,roll=0):
    s.box(x,y,z,w,d,h,c,yaw,pitch,roll,False)


def _paint(s,x,y,w,d,c=ICE,z=.042):
    _deco(s,x,y,z,w,d,.006,c)


def _bin(s,x,y,z,r,h,c,n=16):
    s.cyl(x,y,z,r,h,c,solid=False,n=n)


def _pipe(s,x,y,z,r,length,c,axis='x',solid=True):
    # 圆柱在局部 z 轴延伸。
    s.cyl(x,y,z,r,length,c,pitch=pi/2 if axis=='x' else 0,
          roll=pi/2 if axis=='y' else 0,solid=solid,n=12)


def _bar(s,a,b,t,c,solid=False):
    dx,dy,dz=(b[i]-a[i] for i in range(3))
    d=hypot(dx,dy)
    s.box(*[(a[i]+b[i])/2 for i in range(3)],hypot(d,dz),t,t,c,
          yaw=atan2(dy,dx),pitch=-atan2(dz,d),solid=solid)


def _yard(s):
    # 四块场坪，十字主路由总装脚本设置。周边设环形服务车道。
    for k in (-1,1):
        for j in (-1,1):
            _deco(s,141.5*k,141.5*j,.004,264,264,.008,
                  '#a5a9a7' if j==k else '#acafac')
            s.road(9.2*k,261*j,261*k,261*j,9)
            s.road(261*k,9.2*j,261*k,261*j,9)
            s.road(9.2*k,23*j,261*k,23*j,8)
            s.road(23*k,9.2*j,23*k,261*j,8)
            for a,b in ((32,32),(253,32),(253,253),(32,253)):
                x,y=k*a,j*b
                s.cyl(x,y,6,.22,12,STEEL,n=8)
                _bin(s,x,y,.8,.4,1.6,GOLD,8)
                _deco(s,x,y,12,4,.22,.32,INK)
                for dx in (-1.7,1.7):
                    _deco(s,x+dx,y,11.8,.8,1.5,.18,ICE)
            for u in (60,108,156,204,241):
                s.tree(270*k,u*j,6+u%5,0)


def _shed(s,x,y,w,d,h,c,faces=(-1,1),open_front=False):
    """仓库的敞口完全开放，门柱独立参与碰撞。"""
    for side in (-1,1):
        s.box(x+side*(w/2-.24),y,h/2,.48,d,h,c)
        if not open_front:
            s.box(x,y+side*(d/2-.25),h/2,w-.96,.5,h,c)
        for i in range(1,int(d/8)):
            _deco(s,x+side*(w/2+.07),y-d/2+i*8,h/2,.15,.23,h,MIST)
    if not open_front:
        # 实心独立建筑用四壁封闭，门板和窗棂为表面表现。
        for side in faces:
            yy=y+side*d/2
            _deco(s,x,yy+side*.08,h*.77,w-.5,.18,1.7,GLASS)
            count=max(1,int(w/11))
            for i in range(count):
                a=x-w/2+w/count*(i+.5)
                _deco(s,a,yy+.08*side,2.5,5.5,.16,5,INK)
                _deco(s,a,yy+.17*side,2.46,4.8,.08,4.7,MIST)
                _deco(s,a,yy+.23*side,4.2,4.5,.05,.64,GLASS)
                _deco(s,a,yy+.32*side,5.16,6,.75,.32,GOLD)
                for j in (-1,1):
                    _deco(s,a+2.6*j,yy+.18*side,.68,.36,.36,1.36,GOLD)
                _paint(s,a-3.5,yy+side*9,.15,17,ICE)
    else:
        for side in (-1,1):
            yy=y+side*(d/2-.35)
            for j in range(1,4):
                s.box(x-w/2+w*j/4,yy,h/2,.7,.7,h,INK)
                _deco(s,x-w/2+w*j/4,yy,1,.76,.76,2,GOLD)
            s.box(x,yy,h-1.6,w-.96,.68,3.2,c)
            _deco(s,x,yy+.4*side,h-2.95,w,.2,.42,GOLD)
    s.box(x,y,h+.2,w+1.8,d+1.8,.4,c)
    for i in range(1,int(w/4)):
        xx=x-w/2+4*i
        _deco(s,xx,y,h+.45,.16,d+.9,.12,MIST)
        if i%4==2:
            for q in (-1,1):
                _deco(s,xx,y+q*d*.22,h+.54,2.7,d*.31,.18,'#628b9b')
    for side in (-1,1):
        _deco(s,x,y+side*(d/2+.87),h,w+2,.26,1,INK)


def _cargo(s,rng,x,y,nx=1,ny=1,nz=1,z=0,rich=False,aisle=False):
    """用单个盒体表示整垛贴合货箱的碰撞体，顶层外观单独绘制。"""
    # 箱组中不留可通行的缝隙，走道总是独立留出。
    w,d,h=12.2*nx,2.44*ny,2.59*nz
    if nx==ny==nz==1:
        s.box(x,y,z+h/2,w,d,h,rng.choice(COLORS))
    else:
        s.box(x,y,z+h/2,w-.035,d if aisle else d-.035,h-.02,rng.choice(COLORS))
        for i in range(nx):
            xx=x-w/2+(i+.5)*12.2
            for j in range(ny):
                yy=y-d/2+(j+.5)*2.44
                _deco(s,xx,yy,z+h-.03,12.16,2.42,.06,rng.choice(COLORS))
            for side in (-1,1):
                yy=y+side*d/2
                for k in range(nz):
                    _deco(s,xx,yy,z+(k+.5)*2.59,12.16,.002 if aisle else .045,2.54,rng.choice(COLORS))
                    if aisle:continue
                    _deco(s,xx-4.7,yy+side*.028,z+k*2.59+1.92,1.8,.025,.52,ICE)
                    if rich:
                        for j in range(8):
                            _deco(s,xx-5.5+1.57*j,yy+side*.025,z+k*2.59+1.295,.1,.04,2.43,STEEL)
        for side in (-1,1):
            xx=x+side*w/2
            for j in range(ny):
                yy=y-d/2+(j+.5)*2.44
                for k in range(nz):
                    _deco(s,xx,yy,z+(k+.5)*2.59,.05,2.4,2.54,rng.choice(COLORS))
                _deco(s,xx+.03*side,yy,z+h/2,.04,.08,h,INK)
    if (nx==ny==nz==1 or rich) and not aisle:
        for side in (-1,1):
            _deco(s,x,y+side*(d/2+.045),z+h-.22,w,.075,.15,INK)
            if nx==ny==nz==1:
                xx=x+side*w/2
                for off in (-.85,-.22,.22,.85):
                    _deco(s,xx+.035*side,y+off,z+1.29,.065,.07,2.36,MIST)
                _deco(s,x-4.5,y+side*(d/2+.04),z+1.7,2.25,.05,.6,ICE)
                for j in range(12):
                    _deco(s,x-5.5+1*j,y+side*(d/2+.025),z+1.25,.08,.05,2.39,INK)


def _truck(s,rng,x,y,sign=1):
    # 车头朝正或负 Y，挂车下缘留出真实空隙。
    c=rng.choice([RED,OCHRE,BLUE,TEAL,ICE])
    s.box(x,y,1.07,2.46,15.6,.55,INK)
    s.box(x,y+6.4*sign,2.5,2.52,2.92,2.92,c)
    s.box(x,y-1.44*sign,2.69,2.55,12.16,2.7,rng.choice([MIST,ICE,BLUE]))
    _deco(s,x,y+7.885*sign,3.16,2.3,.09,1.02,GLASS)
    _deco(s,x,y+7.89*sign,1.76,1.68,.1,.76,INK)
    _deco(s,x,y+6.52*sign,4.04,2.5,2.1,.18,c)
    for side in (-1,1):
        _deco(s,x+1.27*side,y+6.73*sign,3.16,.09,1.74,1.02,GLASS)
        _deco(s,x+1.29*side,y-1.44*sign,2.3,.07,12,.32,c)
        _deco(s,x+.99*side,y+7.92*sign,1.53,.4,.08,.25,ICE)
    for k in (-6.26,-4.95,3.88,6.76):
        yy=y+k*sign
        _pipe(s,x,yy,.56,.56,2.58,INK,'x')
        for side in (-1,1):
            _pipe(s,x+1.07*side,yy,.56,.566,.45,'#282f35','x',False)
            _pipe(s,x+1.31*side,yy,.56,.29,.04,MIST,'x',False)


def _gantry(s,x,y):
    for j in (-1,1):
        yy=y+35*j
        s.box(x,yy,1.34,18,2.4,1.4,INK)
        for i in (-1,1):
            xx=x+7*i
            _pipe(s,xx,yy,.88,.88,2.65,STEEL,'y',False)
            _bar(s,(xx,yy,1.7),(x+3*i,yy,24),1.72,GOLD,True)
            _bar(s,(xx,yy,3),(x-3*i,yy,21),.52,OCHRE,True)
        s.box(x,yy,23.3,11,2.7,2.2,GOLD)
    for i in (-1,1):
        xx=x+3.5*i
        s.box(xx,y,25.5,1.3,91,1.8,GOLD)
        s.box(xx,y,30,.78,90,.72,OCHRE)
        for k in range(18):
            _bar(s,(xx,y-45+k*5,26+4*(k%2)),
                 (xx,y-40+k*5,30-4*(k%2)),.52,GOLD,True)
    s.box(x,y+5,27.4,9.2,9.2,2.6,INK)
    s.box(x+4,y+5,24.1,3.5,4.6,3.2,GLASS)
    _deco(s,x+4,y+5,22.46,3.6,4.7,.32,GOLD)
    for side in (-1,1):
        s.cyl(x+2.8*side,y+5,21,.12,10,INK,n=8)
    s.box(x,y+5,16,11.6,2.3,1.4,OCHRE)
    for i in range(12):
        _deco(s,x-5.2+i*.94,y+5,16.1,.38,2.35,1.29,INK,pitch=.34)


def _rail(s,rng,y):
    _paint(s,-141,y,215,5.5,STEEL)
    for i in range(144):
        _deco(s,-248+i*1.49,y,.111,.23,3.8,.14,'#746557')
    for k in (-1,1):
        _deco(s,-141,y+k*.82,.212,214,.13,.1,MIST)
    for k in range(9):
        x=-233+k*18
        s.box(x,y,1.1,17.6,3.1,.8,INK)
        for dx in (-6.05,6.05):
            s.box(x+dx,y,.57,3.94,2.66,.85,STEEL)
            for d in (-1.28,1.28):
                _pipe(s,x+dx+d,y,.66,.48,2.75,INK,'y',False)
        _cargo(s,rng,x,y,nz=1,z=1.5)
    _deco(s,-79.7,y,1.1,1.5,1.1,.4,INK)
    s.box(-70,y,2.06,18.5,3.32,3.24,TEAL)
    s.box(-64,y,4.08,5,3.5,1.96,OCHRE)
    _deco(s,-64,y,4.4,5.05,3.56,.95,GLASS)
    _deco(s,-64,y,5.14,5.36,3.8,.2,ICE)
    _deco(s,-70,y,2,18.57,3.48,.38,GOLD)
    for k in range(7):
        _deco(s,-77+k*1.4,y,3.74,1.02,2.8,.18,INK)
    for x in (-76,-65):
        s.box(x,y,.48,4,2.76,.88,STEEL)

def freight(s):
    rng=Random(347)
    _yard(s)
    # 东北龙门吊堆场。钢轨错开箱垛和横穿车道，四排箱组可从两侧进出。
    s.road(9.2,134,261,134,9)
    for y in (80,194):
        for j in (-1,1):
            yy=y+35*j
            _deco(s,142,yy,.057,209,1.44,.095,STEEL)
            _deco(s,142,yy,.118,209,.17,.048,INK)
            _paint(s,142,yy-2.7,208,.22,GOLD)
            _paint(s,142,yy+2.7,208,.22,GOLD)
    _gantry(s,96,80)
    _gantry(s,177,194)
    for j,y in enumerate((62,86,102,151,174,197,218,242)):
        for i,x in enumerate((65,117,167,220)):
            ny=4 if j in (2,3,6,7) else 6
            nz=rng.choice([2,3,4,5])
            if (i,j) in ((2,1),(3,5),(1,3),(0,4)):continue
            _cargo(s,rng,x,y,3,ny,nz,rich=(j==0 and i%2==0))
    # 西北铁路换装线，列车静置。各股道间有宽窄两类空隙。
    s.road(-9.2,136,-261,136,11)
    for y in (47,60,77):
        _rail(s,rng,y)
    for x in (-218,-167,-116,-65):
        _cargo(s,rng,x,105,3,6,rng.randint(1,3))
    _shed(s,-177,214,116,56,18,BLUE)
    for x in (-215,-186,-147):
        _truck(s,rng,x,172,-1)
    s.pad(-76,219,19)
    for i in range(5):
        _paint(s,-102+i*14,170,.23,31)
    for x in (-95,-67,-53):
        _truck(s,rng,x,168,1)
    # 西南物流库与月台，两排车位留出中间回转面。
    s.road(-9.2,-147,-261,-147,11)
    _shed(s,-142,-215,205,52,14,TEAL,faces=(1,))
    _shed(s,-75,-76,68,56,13,STEEL)
    _shed(s,-195,-76,89,56,13,BLUE)
    for i in range(16):
        x=-235+i*12.4
        if i not in (2,3,8,11,13):
            _truck(s,rng,x,-178,1)
        _paint(s,x-5,-174,.2,22,GOLD)
    for x in (-221,-207,-161,-97,-63):
        _truck(s,rng,x,-115,-1)
    for i in range(6):
        _paint(s,-130,-45-i*14,13,.47,GOLD)
    # 东南区正交箱体迷宫，高低不同，三组狭窄通道净宽 1.2、1.8、2.5 m。
    s.road(9.2,-135,261,-135,10)
    for j,y in enumerate((-44,-62,-80,-98,-116)):
        for i,x in enumerate((61,108,155,202,235)):
            if (j,i) in ((0,1),(2,2),(3,3),(4,0)):continue
            _cargo(s,rng,x,y,2 if i!=4 else 1,4,rng.randint(1,3),rich=(i==0))
        for i in range(4):
            if (i+j)%3==1:continue
            s.box(84.5+47*i if i<3 else 218,y-8,1.45,2.7,12,2.9,
                  rng.choice(COLORS))
    for j,gap in enumerate((1.2,1.8,2.5)):
        y=-163-35*j
        for k in (-1,1):
            for x in (70,125,180,226):
                _cargo(s,rng,x,y+k*(gap/2+2.44),3 if x<200 else 2,2,2,aisle=True)
        for i in range(32):
            _paint(s,48+6*i,y,2,.09,GOLD)
        for x in (45,242):
            for k in (-1,1):
                s.cyl(x,y+k*(gap/2+.21),.6,.18,1.2,OCHRE,n=8)
                _bin(s,x,y+k*(gap/2+.21),.86,.19,.2,ICE,8)

def _tank(s,x,y,r,h,band):
    # 罐基、罐体和罐顶独立，罐顶布置检修口、通气管及登高梯。
    s.cyl(x,y,.36,r+1.15,.72,STEEL,n=32)
    s.cyl(x,y,h/2+.72,r,h,'#d6ded9',n=32)
    s.cyl(x,y,h+.78,r+.19,.28,MIST,n=32)
    _bin(s,x,y,h*.74,r+.055,h*.12,band,32)
    for k in range(1,6):
        _bin(s,x,y,.72+h*k/6,r+.086,.27,STEEL,32)
    for a in (-.5,.5):
        _bin(s,x+r*a,y,h+1.29,1.5,.81,INK,16)
        _bin(s,x+r*a,y,h+1.74,1.7,.14,band,16)
    for dx in (-.55,.55):
        _bin(s,x+dx,y-r-.35,h*.5+1.18,.09,h+1.5,GOLD,8)
    for i in range(int(h/.49)+1):
        _deco(s,x,y-r-.35,1.2+i*.49,1.1,.12,.12,OCHRE)
    s.cyl(x+r+.82,y,h*.5+.98,.51,h+.8,band,n=12)
    _pipe(s,x+r-.45,y,h+1.38,.51,2.56,band)


def _rack(s,x,y,size):
    # 货架载货边界由一整块封闭货箱代表。外侧立柱和托梁只增添表面细节。
    s.box(x,y,4.4,4.2,size,8.8,'#927554')
    frame_count=int(size/3.8)
    stride=size/frame_count
    for i in range(frame_count+1):
        yy=y-size/2+i*stride
        for sign in (-1,1):
            _deco(s,x+sign*2.15,yy,4.5,.18,.2,9,BLUE)
        if i==frame_count:break
        for k in range(4):
            _deco(s,x,yy+stride*.5,1.12+2.2*k,4.25,stride-.22,1.99,
                  (SAND,'#c49865',MIST,'#a58d75')[(i+2*k+int(x))%4])
            for side in (-1,1):
                _deco(s,x+2.13*side,yy+.54,1.66+k*2.2,.035,.58,.34,ICE)
    for k in range(5):
        _deco(s,x,y,.1+2.2*k,4.4,size+.1,.2,OCHRE)


def _truss(s,y,bottom):
    # 桁架横跨服务车道，bottom 是横梁的最低净空。
    for x in (-236,-199,-162,-122,-85,-48):
        for side in (-1,1):
            j=y+side*4.7
            s.box(x,j,bottom/2+.4,1.2,1.2,bottom+.8,STEEL)
            _deco(s,x,j,1.16,1.25,1.25,2.32,GOLD)
            for k in range(3):
                _deco(s,x,j,.4+k*.73,1.28,1.28,.28,INK)
        s.box(x,y,bottom+.38,1.5,11,.76,INK)
    for j in (y-4.45,y+4.45):
        for k in (1.04,4.6):
            s.box(-142,j,bottom+k,196,.64,.56,TEAL)
        for i in range(28):
            _bar(s,(-240+7*i,j,bottom+1.04+(i%2)*3.56),
                 (-233+7*i,j,bottom+4.6-(i%2)*3.56),.35,GOLD)
    for i,c in enumerate((MIST,OCHRE,ICE,RED)):
        j=y-3+i*2
        height=bottom+1.65
        _pipe(s,-142,j,height,.84,196,c)
        for k in range(20):
            _pipe(s,-237+k*10,j,height,.94,.28,INK,'x',False)
        for x in (-240,-44):
            s.cyl(x,j,height*.5,.84,height,c)
            _bin(s,x,j,1.15,1,.26,INK)
            _bin(s,x,j,height-.35,1,.26,INK)
            s.ball(x,j,height,.85,c,solid=False)


def _chimney(s,x,y,h):
    s.cyl(x,y,h/2,6.8,h,'#dadbce',n=24)
    _bin(s,x,y,h*.10,6.94,h*.2,STEEL,24)
    for k in range(4):
        _bin(s,x,y,h-(.5+2*k)*h/14,6.87,h/14,RED,24)
    for k in range(1,5):
        a=h*k/5
        s.cyl(x,y,a,8.1,.38,INK,n=24)
        for i in range(12):
            theta=pi*i/6
            _bin(s,x+7.86*cos(theta),y+7.86*sin(theta),a+.8,.08,1.35,GOLD,6)
    _bin(s,x,y,h+.11,5.87,.22,INK,24)
    for k in (-1,1):
        _bin(s,x+6.16*k,y,h+.56,.52,1.18,RED,8)
        _bin(s,x+6.16*k,y,h+1.18,.41,.16,GOLD,8)


def plant(s):
    rng=Random(728)
    _yard(s)
    # 东北储罐区。筒仓中间留两条通车通道，阀组位于长轴端头。
    for y in (103,179):
        s.road(9.2,y,261,y,9)
    s.road(140,9.2,140,261,9)
    for i,x in enumerate((61,111,168,219)):
        for j,y in enumerate((63,141,217)):
            _tank(s,x,y,15 if j!=1 else 18,20+4*((2*i+j)%4),[TEAL,BLUE,OCHRE][j])
    for y in (91,193):
        for k,c in enumerate((ICE,OCHRE,BLUE)):
            yy=y+k*1.42
            _pipe(s,142,yy,6.45,.54,204,c)
            for x in (40,244):
                s.cyl(x,yy,3.225,.54,6.45,c)
                s.ball(x,yy,6.45,.55,c,solid=False)
            for i in range(17):
                _pipe(s,46+12*i,yy,6.45,.63,.28,INK,'x',False)
        for x in (50,80,110,170,200,230):
            s.box(x,y+1.42,2.8,.73,.84,5.6,STEEL)
            s.box(x,y+1.42,5.65,1.16,5.8,.55,INK)
    # 西北为南北贯通的高货架仓库，四扇敞开大门，内设三组横向通道。
    s.road(-9.2,84,-261,84,10)
    s.road(-121,9.2,-121,261,9)
    _shed(s,-145,166,182,130,17,BLUE,open_front=True)
    _deco(s,-145,166,.013,181,130,.006,'#c3c9c7')
    for x in (-222,-206,-190,-173,-157,-134,-109,-94,-76,-62):
        for y in (125,166,207):
            _rack(s,x,y,26)
            for sign in (-1,1):
                _paint(s,x+2.95*sign,y,.19,28,GOLD)
    for y in (145,187):
        for j in (-1,1):
            _paint(s,-145,y+4*j,178,.19,GOLD)
        for i in range(24):
            _paint(s,-231+i*7.4,y,3,.15,ICE)
    for i in range(8):
        for j in range(4):
            x,y=-224+22*i,120+30*j
            _deco(s,x,y,16.56,4.9,1,.28,INK)
            _deco(s,x,y,16.38,4.5,.62,.16,ICE)
    for x in (-213,-174,-78):
        _cargo(s,rng,x,52,2,4,2,rich=True)
    # 西南管架走廊。净空指横梁，管道与其两侧桁架均保留立体高差。
    s.road(-142,-9.2,-142,-261,11)
    s.road(-9.2,-148,-261,-148,11)
    for y,h in ((-51,4.5),(-111,8),(-185,14),(-233,22)):
        _truss(s,y,h)
    for x in (-201,-80):
        for y in (-79,-206):
            s.box(x,y,3.7,38,17,7.4,STEEL)
            _deco(s,x,y,7.43,39,18,.17,ICE)
            for dx in (-12,0,12):
                _bin(s,x+dx,y,7.83,4.9,.72,INK,16)
                _bin(s,x+dx,y,8.28,1.26,.25,MIST)
                for z in range(5):
                    _deco(s,x+dx,y,8.22,9,.44,.18,MIST,yaw=pi*z/5)
            for j in range(17):
                _deco(s,x-16+2*j,y,4,.24,17.24,5,INK)
    s.pad(-66,-130,9)
    # 东南热电站，三座高度不同的烟囱、锅炉房、外置蒸汽管及卧式罐群。
    s.road(9.2,-107,261,-107,10)
    s.road(9.2,-194,261,-194,10)
    _shed(s,144,-151,150,60,33,TEAL)
    for x,h in ((84,84),(144,112),(204,96)):
        _chimney(s,x,-226,h)
        for side in (-1,1):
            xx=x+4*side
            _pipe(s,xx,-200,19,2.18,45,MIST,'y')
            for j in range(7):
                _pipe(s,xx,-219+6*j,19,2.33,.49,STEEL,'y',False)
        s.box(x,-210,8.2,1.4,1.8,16.4,STEEL)
        s.box(x,-210,16.45,14,2,.82,INK)
    for i,x in enumerate((55,97,139,181,223)):
        _pipe(s,x,-65,8.5,6.3,35,MIST,'y')
        for side in (-1,1):
            yy=-65+17.5*side
            s.ball(x,yy,8.5,6.3,MIST)
            _pipe(s,x,yy,8.5,6.49,.37,TEAL,'y',False)
            s.box(x,-65+side*11,2.55,10,3.6,5.1,STEEL)
        _pipe(s,x,-65,8.5,6.41,5,TEAL if i%2 else OCHRE,'y',False)
        s.cyl(x,-65,15.57,1.22,1.8,STEEL)
        _bin(s,x,-65,16.52,1.5,.28,INK)
