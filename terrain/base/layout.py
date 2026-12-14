"""青岚试验场布局。每一块地都有独立的局部坐标，可分别载入。"""
from terrain.geometry import Scene
from .city import skyline,town
from .industry import freight,plant
from .airport import airport
from .valley import woodland,fields
from .training import lab,aerial
from .landscape import alpine,canal
from math import pi,cos,sin

# 区名、中心 X/Y、地被、建模函数
ZONES=[
    ('alpine','青岚山口',-900,600,'#799958',alpine),
    ('woodland','林道营地',-300,600,'#739454',woodland),
    ('fields','风电农场',300,600,'#99af62',fields),
    ('canal','运河双桥',900,600,'#78a56d',canal),
    ('aerial','立体穿越场',-900,0,'#91ab71',aerial),
    ('lab','地面试验场',-300,0,'#9bab7d',lab),
    ('town','花园街区',300,0,'#8ca966',town),
    ('skyline','滨河新城',900,0,'#88a371',skyline),
    ('airport','青岚通用机场',-600,-600,'#82a067',airport),
    ('plant','工业与仓储',300,-600,'#a9b297',plant),
    ('freight','多式联运站',900,-600,'#a3ac96',freight)]

def street(s,x,y,length,angle=0,width=12,outer=False):
    def paint(k,off,h,l,w,col):
        s.flat(x+k*cos(angle)-off*sin(angle),y+k*sin(angle)+off*cos(angle),l,w,col,h,angle)
    z=.038 if outer else .029
    if angle!=0:z+=.002
    paint(0,0,z-.018,length,width+5.8,'#b3b5a7')
    paint(0,0,z,length,width,'#414d55' if outer else '#505b62')
    for sign in (-1,1):
        paint(0,(width*.5-.46)*sign,z+.006,length,.135,'#eeede2')
        if outer:paint(0,.145*sign,z+.006,length,.096,'#edbd60')
    for i in range(-int(length/2)+6,int(length/2)-2,12):
        if outer:
            for sign in [-1,1]:paint(i,4.05*sign,z+.006,4,.16,'#e3e6e4')
        else:paint(i,0,z+.006,4,.158,'#f7d072')

def district(idx):
    name,label,x,y,grass,fn=ZONES[idx]
    s=Scene(name,x,y,1200 if name=='airport' else 600)
    if name!='canal':s.flat(0,0,s.w,s.h,grass,.0001)
    if name not in ['canal','alpine','airport']:
        street(s,0,0,600)
        street(s,0,0,600,pi/2)
    fn(s)
    return s

def network():
    s=Scene('network',0,0,2400,1800)
    for y in (-882,-300,300,882):street(s,0,y,2378,0,17,True)
    for x in (-1182,-600,0,600,1182):
        start=-300 if x==-600 else -890
        street(s,x,(890+start)/2,890-start,pi/2,17,True)
        for y in (-882,-300,300,882):
            if y<start:continue
            s.flat(x,y,17.05,17.05,'#414d55',.052)
            for sign in [-1,1]:
                if abs(y+sign*20)<888 and y+sign*20>=start:
                    for d in range(-7,8):s.flat(x+d,y+sign*12,.48,3,'#e6e3da',.057)
                if abs(x+sign*20)<1188:
                    for d in range(-7,8):s.flat(x+sign*12,y+d,3,.48,'#e6e3da',.057)
    # 大路的照明、路牌和里程标识均置于路侧。
    for y in [-300,300]:
        for x in range(-1140,1141,60):
            if x%300==0:continue
            k=1 if (x//60)%2==0 else -1
            s.cyl(x,y+k*10.5,4.5,.156,9,'#4a555a',n=8)
            s.rod((x,y+k*10.5,8.7),(x,y+k*7,9.45),.106,'#63717a',True,7)
            s.box(x,y+k*6.8,9.45,.62,1.38,.23,'#eae2ce')
    for y in [-618,-450,-155,155,450,724]:
        for side in [-1,1]:
            s.box(11*side,y,4.1,.4,.4,8.2,'#69777c')
        s.box(0,y,8.4,22.5,.54,.64,'#7d8889')
        s.box(0,y,9.74,14,.4,2.9,'#266e69')
        for j in [-1,1]:
            for k in range(3):
                s.box(j*3.7,y-.211,9.1+.58*k,4-.78*k,.045,.25,'#f5eddc',solid=False)
    # 在十字路口附近提供近距离定位特征与起飞标志
    for side in [-1,1]:
        s.cyl(side*16,-15,2.5,.55,5,'#f9eace')
        s.cyl(side*16,-15,3.6,.57,1.1,'#e48b36',solid=False)
        s.ball(side*16,-15,5.3,.8,'#236d75')
        s.tree(side*16,15,9,0)
    s.pad(-16,35,5)
    return s

def starter():
    # 可以单文件复制的最小标定场。直路、两组箱体、备选通道和架空门。
    s=Scene('starter',0,0,120,90)
    s.box(0,0,-.3,120,90,.6,'#adba9f')
    street(s,0,0,116)
    s.pad(-35,24,7)
    for y in [-41,41]:s.box(0,y,1,114,.4,2,'#647178')
    for x in [-57,57]:s.box(x,0,1,.4,82,2,'#647178')
    for i in range(7):
        x=-27+8*i
        s.cyl(x,-15+(-1)**i*2,.55,.33,1.1,'#ec8639')
        s.cyl(x,-15+(-1)**i*2,.79,.34,.20,'#f7f5df',solid=False)
    for x in [-14,0,14]:
        for y in [15,32]:
            s.box(x,y,1.25,8,7,2.5,'#49778b')
    for y in [19,28]:s.box(32,y,3,.6,.6,6,'#dc6443')
    s.box(32,23.5,6.25,.65,9.6,.5,'#df7638')
    for x in [-40,40]:
        for y in [-31,-25]:s.box(x,y,1.3,9,2,2.6,'#c18e59')
    return s
