"""青岚自然景观，长度单位 m，原点为各地块十字路中心，Z 向上。

林区主线中心点按行进顺序收录在 TRAILS；营地 H 点 (-145, 137)、
塔旁 H 点 (185, 158)、林间捷径中心线 x=89, y=-168 到 -128。
农区 H 点 (-72,-64)；温室外主街 y=132，风场南北支路 x=148。
竖向构件采用基本体近似；草叶、果实、屋檐饰件与标线只需视觉。
"""
from math import cos, sin, atan2, pi, hypot, sqrt
from random import Random

# 每条路的首尾两段与主路垂直，便于拼接。在中间段用 Catmull-Rom 平滑。
TRAILS = (
    [(-85, 9.2), (-85, 30), (-63, 66), (-94, 89), (-165, 93),
     (-210, 119), (-219, 171), (-178, 206), (-135, 216), (-80, 178),
     (-42, 140), (-9.2, 140)],
    [(9.2, 87), (33, 87), (56, 65), (77, 51), (112, 72), (100, 125),
     (75, 160), (115, 213), (174, 217), (216, 188), (235, 133),
     (196, 90), (181, 52), (182, 30), (182, 9.2)],
    [(-9.2, -52), (-33, -52), (-79, -105), (-76, -155), (-113, -188),
     (-177, -190), (-235, -144), (-231, -111), (-200, -85), (-161, -64),
     (-148, -37), (-148, -9.2)],
    [(9.2, -224), (30, -224), (75, -233), (129, -222), (130, -189),
     (68, -176), (43, -147), (89, -119), (150, -142), (208, -148),
     (220, -112), (154, -82), (146, -53), (185, -26), (185, -9.2)]
)


def _surface(s, x, y, a, b, color, z=.009, yaw=0):
    s.box(x, y, z-.003, a, b, .006, color, yaw=yaw, solid=False)


def _rail(s, a, b, width, color, solid=False):
    """木梁或斜拉杆，输入两个端点，长度按斜边计算。"""
    x,y,z = a
    u,v,w = b
    dx,dy,dz = u-x, v-y, w-z
    d = hypot(dx,dy)
    s.box((x+u)*.5, (y+v)*.5, (z+w)*.5, hypot(d,dz), width, width,
          color, yaw=atan2(dy,dx), pitch=-atan2(dz,d), solid=solid)


def _smooth(nodes):
    out = []
    for i,(a,b) in enumerate(zip(nodes, nodes[1:])):
        pre = nodes[max(0, i-1)]
        post = nodes[min(len(nodes)-1, i+2)]
        if i in (0,len(nodes)-2):
            out.append(a)
            continue
        n = max(3,round(hypot(b[0]-a[0],b[1]-a[1])/8.5))
        for j in range(n):
            t = j/n
            out.append(tuple((2*q + (r-p)*t + (2*p-5*q+4*r-v)*t*t +
                              (-p+3*q-3*r+v)*t**3)*.5
                             for p,q,r,v in zip(pre,a,b,post)))
    return out+[nodes[-1]]


def _trail(s, nodes, width, segments, seed, spur=False):
    """只表现碎石路面和轮迹，平地碰撞由总场景提供。"""
    points = nodes if spur else _smooth(nodes)
    for k,((x,y),(a,b)) in enumerate(zip(points,points[1:])):
        dx,dy = a-x,b-y
        length=hypot(dx,dy)
        u,v=(a+x)/2,(b+y)/2
        yaw=atan2(dy,dx)
        margin=1 if spur else min(1.65,length*.15)
        if abs(x)<10 or abs(y)<10:
            u+=margin*dx/length/2
            v+=margin*dy/length/2
            length+=margin
        elif abs(a)<10 or abs(b)<10:
            u-=margin*dx/length/2
            v-=margin*dy/length/2
            length+=margin
        else:
            length+=margin*2
        seg=(x,y,a,b,width/2)
        segments.append(seg)
        z=(.017 if not spur else .027)+(k%3)*.0005
        _surface(s,u,v,length,width+1.4,'#8b8359',z,yaw)
        _surface(s,u,v,length,width,('#baa47c','#b7a074','#bbab8c','#b6996b')[seed],z+.003,yaw)
        for sign in [-1,1]:
            off=sign*min(.84,width*.24)
            _surface(s,u-sin(yaw)*off,v+cos(yaw)*off,length,.43,'#998263',z+.005,yaw)


def _near_road(x,y,r,segments):
    for a,b,c,d,w in segments:
        dx,dy=c-a,d-b
        t=max(0,min(1,((x-a)*dx+(y-b)*dy)/(dx*dx+dy*dy)))
        if hypot(x-a-dx*t,y-b-dy*t)<r+w:
            return True
    return False


def _house(s,x,y,l,w,h,wall,roof,front=1,barn=False):
    """东西向屋脊，分片双坡屋顶；在山墙和外檐添加木构细节。"""
    rise=.32*w
    s.box(x,y,h*.5,l,w,h,wall)
    s.box(x,y,.28,l+.12,w+.12,.56,'#746c5c',solid=False)
    pitch=atan2(rise,w*.5)
    for side in [-1,1]:
        s.box(x,y+side*w*.25,h+rise*.5,l+1,hypot(w*.5,rise)+.9,.32,roof,
              roll=-side*pitch)
        s.box(x,y+side*(w/2+.25),h-.12,l+1,.18,.24,'#ede1be',solid=False)
        for i in range(1,6):
            s.box(x+side*(l/2-.08),y,h+rise*(i-.5)/5,.17,w*(6-i)/5,rise/5,wall,solid=False)
        for k in (-1,1):
            s.box(x+side*(l*.5-.15),y+k*w*.5,h*.5,.43,.45,h,'#e2d4b3',solid=False)
    s.box(x,y,h+rise+.12,l+1,.36,.28,'#413f36',solid=False)
    dw=5.8 if barn else 2.3
    dh=h*.76 if barn else h*.64
    fy=y+front*(w*.5+.06)
    s.box(x,fy,dh/2,dw,.18,dh,'#533a2e',solid=False)
    for side in (-1,1):
        s.box(x+side*dw*.5,fy+.08*front,dh*.5,.19,.2,dh,'#ffe9c2',solid=False)
        wx=x+side*l*.30
        s.box(wx,fy,h*.53,l*.18,.17,h*.33,'#355663',solid=False)
        for j in [-1,0,1]:
            s.box(wx+j*l*.09,fy+.1*front,h*.53,.13,.16,h*.33,'#f5ead5',solid=False)
        s.box(wx,fy+.08*front,h*.35,l*.21,.28,.22,'#eadaba',solid=False)
        if barn:
            _rail(s,(x+side*dw*.49,fy+front*.14,.24),(x-side*dw*.49,fy+front*.14,dh-.24),.19,'#f9e4c2')
    if not barn:
        s.box(x-l*.31,y-w*.1,h+rise*.82,1,1,rise*.85,'#9c6649')
        s.box(x-l*.31,y-w*.1,h+rise*1.245,1.2,1.2,.22,'#55514b',solid=False)


def _tower(s,x,y):
    oak='#805435'
    steel='#3a4945'
    for a in [-1,1]:
        for b in [-1,1]:
            s.box(x+4.4*a,y+4.4*b,14.2,.72,.72,28.4,oak)
            s.box(x+4.4*a,y+4.4*b,.6,1.25,1.25,1.2,'#aca89d',solid=False)
        for k in range(4):
            z=k*7
            # 每个面采用单斜撑，上下层方向相反。
            p=4.38*(-1)**k
            _rail(s,(x+p,y+4.4*a,z+.3),(x-p,y+4.4*a,z+6.8),.37,steel,True)
            _rail(s,(x+4.4*a,y-p,z+.3),(x+4.4*a,y+p,z+6.8),.37,steel,True)
    for z in [7,14,21,28]:
        w=13 if z==28 else 10
        s.box(x,y,z,w,w,.55,oak)
        for side in (-1,1):
            s.box(x,y+side*w*.5,z+1,w,.16,1.45,steel,solid=True)
            s.box(x+side*w*.5,y,z+1,.16,w,1.45,steel,solid=True)
            s.box(x,y+side*w*.5,z+1.76,w,.26,.2,'#f4bf6c',solid=False)
            s.box(x+side*w*.5,y,z+1.76,.26,w,.2,'#f4bf6c',solid=False)
    s.box(x,y,30.2,7.4,7.4,4.2,'#3f636d')
    for sgn in (-1,1):
        for n in range(-3,4):
            s.box(x+n*1.2,y+sgn*3.7,30,.134,.15,4,'#ead4ac',solid=False)
            s.box(x+sgn*3.7,y+n*1.2,30,.15,.134,4,'#ead4ac',solid=False)
        s.box(x,y+sgn*2.4,33,10,5.3,.32,'#b55532',roll=-sgn*.33)
    s.cyl(x+1,y,36,.16,7,'#c6c5bb')
    s.ball(x+1,y,39.5,.27,'#e97342',solid=False)


def _camp(s):
    x,y=-145,154
    s.cyl(x,y,.008,40,.007,'#b3a36f',solid=False,n=20)
    for side in (-1,1):
        for yy in [125,159]:
            xx=x+side*22
            fabric='#d38c43' if yy==125 else '#447b74'
            s.box(xx,yy,.17,8,6,.34,'#735b45',solid=False)
            for a in (-1,1):
                s.box(xx+a*1.9,yy,2.1,5.42,6.3,.21,fabric,pitch=a*.785)
                _rail(s,(xx,yy-3.25,4.1),(xx+a*3.81,yy-3.25,.2),.17,'#f1d7a6')
                for i in range(6):
                    s.box(xx,yy+3*a,.5+i*.6,7.42-i*1.2,.16,.61,fabric,solid=False)
            s.box(xx,yy,1.12,4.2,6,2.2,fabric)
            s.box(xx,yy-3.12,1.17,2,.16,2.15,'#453f31',solid=False)
    _house(s,x,180,15,8.4,4.7,'#976246','#325c57',front=-1)
    s.pad(-145,137,6.5)
    # 营火台与原木坐凳
    s.cyl(x,y,.24,2.3,.48,'#6d6257',n=12)
    for i in range(12):
        a=i*pi/6
        s.box(x+2.05*cos(a),y+2.05*sin(a),.44,.64,1,.42,'#a7a69b',yaw=a,solid=False)
        if i%3==0:
            s.cyl(x+6*cos(a),y+6*sin(a),.48,.46,5.3,'#996139',yaw=a,roll=pi/2)
    for a in range(3):
        s.cyl(x,y,.7+a*.18,.19,2.5,'#564636',yaw=pi*a/3,roll=pi/2,solid=False)


def woodland(s):
    """四种林道。所有随机树和石头都避开道路、建筑与起降点。"""
    rng=Random(321142)
    seg=[]
    for k,nodes in enumerate(TRAILS):
        _trail(s,nodes,[7.2,6.6,8.2,5.4][k],seg,k)
    for a,b,w in [
        ((-145,92),(-145,149),6.8),((231,155),(155,155),6.8),
        ((-77,-138),(-238,-138),6.5),((89,-177),(89,-118),3.2)]:
        _trail(s,[a,b],w,seg,0,True)
    _camp(s)
    _tower(s,152,159)
    s.pad(185,158,7.5)
    for i in range(3):
        x=-185+i*29
        for side in (-1,1):
            y=-139+side*22
            _surface(s,x,-139+side*9,4.7,18,'#b9ab8a',.016)
            _house(s,x,y,15,10,4.4,'#ad8255',['#584d40','#853e30','#466463'][i],-side)
    # 林间近道，2.2 m 净宽木门与高 3.6 m 的横梁。
    for y in (-164,-149,-133):
        for side in (-1,1):
            s.box(89+side*1.28,y,1.8,.36,.36,3.6,'#84552f')
            s.box(89+side*1.28,y,2.7,.38,.38,.44,'#f7d875',solid=False)
            s.cyl(89+side*5.8,y,.58,.56,7.4,'#82542f',pitch=pi/2)
        s.box(89,y,3.84,3.4,.44,.48,'#6f5035')
    # 大块落叶地表和稀疏蕨草，使用不同层级避免地面重叠闪烁。
    trees=[]
    def allowed(x,y,r):
        if min(abs(x),abs(y))<11+r or max(abs(x),abs(y))>274-r:
            return False
        for u,v,a,b in [(-145,149,40,47),(169,158,41,27),(-156,-139,53,40),(89,-149,11,28)]:
            if abs(x-u)<a+r and abs(y-v)<b+r:
                return False
        if _near_road(x,y,r+1.3,seg):
            return False
        return all(hypot(x-xx,y-yy)>.79*(r+rr) for xx,yy,rr in trees)
    for k,(sx,sy) in enumerate([(-1,1),(1,1),(-1,-1),(1,-1)]):
        anchors=[(sx*rng.uniform(40,243),sy*rng.uniform(40,243)) for _ in range(12)]
        for i,(x,y) in enumerate(anchors):
            r=rng.uniform(18,29)
            clr=rng.choice(['#819457','#8b9957','#7a9458','#739054','#799a59'])
            s.cyl(x,y,.0059+i*.00031,r,.002,clr,solid=False,n=13)
        for i in range(14):
            for _ in range(120):
                x,y=sx*rng.uniform(21,264),sy*rng.uniform(21,264)
                if allowed(x,y,6):
                    break
            else:
                continue
            trees.append((x,y,5.5))
            a,b,c=rng.uniform(3.2,7.5),rng.uniform(2.8,4.7),rng.uniform(2,5)
            s.box(x,y,c*.32,a,b,c,rng.choice(['#73796e','#9c9e8e','#87877d']),
                  yaw=rng.uniform(0,pi),pitch=rng.uniform(-.45,.45),roll=rng.uniform(.04,.38))
            for j in range(4):
                u=x+rng.uniform(-4,4)
                v=y+rng.uniform(-3,3)
                s.box(u,v,.21,.82,.94,.65,'#a7aa96',yaw=rng.random()*pi,roll=.3,solid=False)
        for i in range([57,63,48,55][k]):
            for attempt in range(120):
                if attempt<60 and i%3:
                    a,b=rng.choice(anchors)
                    x,y=rng.gauss(a,21),rng.gauss(b,21)
                else:
                    x,y=sx*rng.uniform(20,264),sy*rng.uniform(20,264)
                h=rng.uniform(8,22)
                rr=max(h*.38,5)
                if allowed(x,y,rr):
                    break
            else:
                continue
            trees.append((x,y,rr))
            s.tree(x,y,h,1 if rng.random()<[.6,.83,.34,.48][k] else 0)
            for j in range(4):
                tx=x+rng.uniform(-3.2,3.2)
                ty=y+rng.uniform(-3.2,3.2)
                s.cyl(tx,ty,.16,rng.uniform(.4,1.34),rng.uniform(.32,.67),
                      rng.choice(['#69803c','#647743','#7e9a41']),solid=False,n=6)


def _wind(s,x,y,angle):
    # 静态风机，叶片使用三段变截面碰撞，塔顶标高 62 m。
    s.cyl(x,y,.4,5.1,.8,'#adaea5',n=16)
    for i,r in enumerate([2.15,1.81,1.48,1.18]):
        s.cyl(x,y,8+i*15.5,r,15.5,'#e3e8e8',n=16)
    s.cyl(x,y,6,2.18,1.25,'#ce6545',solid=False,n=16)
    s.box(x,y,62,4,7.2,3.8,'#eff0eb')
    s.cyl(x,y-4.6,62,1.65,3.7,'#b3bebe',roll=pi/2)
    s.ball(x,y-6.5,62,2.1,'#ecede9',solid=False)
    for i in range(3):
        a=angle+i*2*pi/3
        for lo,hi,w,color in [(1.3,10,2.25,'#eaede9'),(10,26,1.48,'#f4f6f2'),(26,29,.98,'#e16344')]:
            c=(lo+hi)*.5
            s.box(x+cos(a)*c,y-6,62+sin(a)*c,hi-lo,.74,w,color,pitch=-a)


def _greenhouse(s,x,y):
    # 半圆形拱棚，内部作物不参与碰撞。每道拱肋外加浅色盖板。
    glazing='#a6ccd1'
    frame='#e8f0ed'
    s.box(x,y,1.48,16,79,2.96,'#739896')
    for j in range(8):
        a=(j+.5)*pi/8
        s.box(x+7.9*cos(a),y,2.9+7.9*sin(a),3.18,79,.17,glazing,pitch=pi/2-a)
        for iy in range(-4,5):
            s.box(x+8.04*cos(a),y+iy*9.8,2.9+8.04*sin(a),3.23,.26,.15,frame,
                  pitch=pi/2-a,solid=False)
    for side in [-1,1]:
        yy=y+39.5*side
        for i in range(6):
            h=8*(i+.5)/6
            span=sqrt(64-h*h)*2
            s.box(x,yy,2.9+h,span,.18,8/6,'#83adaf',solid=False)
        s.box(x,yy+.17*side,2.35,4,.21,4.7,'#e7ebe0',solid=False)
        s.box(x,yy+.30*side,2.26,3.6,.1,4.5,'#476d76',solid=False)
        s.box(x,yy+.38*side,2.26,.13,.08,4.5,frame,solid=False)
        s.box(x,yy+.14*side,6.3,15.1,.18,.23,frame,solid=False)


def _orchard(s,x,y,color,rng):
    _surface(s,x,y,105,104,'#b6a05f')
    for i in range(7):
        xx=x+14*i-42
        _surface(s,xx,y,6.6,101,'#7e9b3c',.014)
        s.box(xx+1.4,y,.063,.105,99,.126,'#374d43',solid=False)
        for j in range(8):
            yy=y+12*j-42
            h=rng.uniform(2.95,3.95)
            s.cyl(xx,yy,h/2,.33,h,'#815c38',n=8)
            s.ball(xx,yy,h,2.28,rng.choice(['#477631','#598936','#5b8237']))
            for k in range(5):
                theta=(k*2*pi/5)+rng.uniform(-.28,.28)
                a=rng.uniform(.15,1.1)
                s.ball(xx+2.23*cos(theta)*cos(a),yy+2.23*sin(theta)*cos(a),h+2.23*sin(a),
                       .25,color,solid=False)


def _grain(s,x,y,dx,dy,var,along=True):
    # 农田分垄，用窄带保持低空俯视时可追踪的纹理。
    soil,row,edge=[
        ('#b58c42','#d9b651','#e6c96c'),
        ('#817f37','#9baa3e','#b3bf53'),
        ('#8b6b42','#70943b','#91a658'),
        ('#a88650','#bf9854','#d5ae69'),
        ('#6b873f','#809c4b','#9db061')][var]
    _surface(s,x,y,dx,dy,soil)
    span=dx if along else dy
    n=max(1,int(span/2.4))
    w=span/n
    for i in range(n):
        off=w*(i+.5)-span/2
        if along:
            s.box(x+off,y,.085,w*.75,dy-.4,.15,row,solid=False)
            s.box(x+off-w*.25,y,.17,w*.15,dy-.4,.03,edge,solid=False)
        else:
            s.box(x,y+off,.085,dx-.4,w*.75,.15,row,solid=False)
            s.box(x,y+off-w*.25,.17,dx-.4,w*.15,.03,edge,solid=False)


def _grain_store(s,x,y,h):
    s.cyl(x,y,h/2,7,h,'#b6c2c0',n=20)
    for i in range(1,7):
        s.cyl(x,y,h*i/7,7.14,.27,'#717b7e',solid=False,n=20)
    for j in range(5):
        s.cyl(x,y,h+.45+j*.9,7-j*1.28,.9,'#737d80',solid=(j==0),n=20)
    s.cyl(x,y,h+4.95,.96,1.1,'#ece9dc',solid=False)
    for sign in (-1,1):
        s.cyl(x+sign*.6,y-7.4,h*.51,.12,h*1.02,'#eae4c4',solid=False)
    for i in range(int(h/.55)):
        s.box(x,y-7.4,.48+i*.55,1.35,.14,.1,'#edead2',solid=False)


def _tractor(s,x,y):
    s.box(x,y,1.18,4.8,2.45,2.36,'#507437')
    s.box(x-1.05,y,2.56,2.25,2.51,1.7,'#36596a')
    s.box(x-1.05,y,3.52,2.71,2.9,.23,'#e6d9b4',solid=False)
    for side in (-1,1):
        for i in [-1,1]:
            xx=x+1.59*i
            yy=y+side*1.36
            r=1.17 if i<0 else .82
            s.cyl(xx,yy,r,r,.62,'#3d3b37',roll=pi/2,n=14)
            s.cyl(xx,yy+side*.36,r,.55*r,.12,'#ecbc48',roll=pi/2,solid=False)
            s.box(x-1.05+i*1.05,y+side*1.26,2.69,.14,.14,1.48,'#a9b0a0',solid=False)
    s.cyl(x+1.2,y-.94,2.74,.113,1.68,'#393c37',solid=False)


def fields(s):
    """金色麦田、果园、玻璃拱棚与风电农场。"""
    rng=Random(88412)
    # 主路连接处在地块边界内留出 9.2 m，接总图路肩。
    for x1,y1,x2,y2 in [
        (-135,9.2,-135,266),(-268,85,-9.2,85),(-268,191,-9.2,191),
        (-137,-9.2,-137,-267),(-267,-136,-9.2,-136),
        (145,9.2,145,268),(9.2,132,266,132),
        (148,-9.2,148,-264),(9.2,-145,264,-145)]:
        # road() 为接缝自动各延长半个路宽，此处回缩一半，保持总图中通路边界。
        d=hypot(x2-x1,y2-y1)
        ax,ay=(x2-x1)*3.7/d,(y2-y1)*3.7/d
        s.road(x1+ax,y1+ay,x2-ax,y2-ay,7.4)
    # 西北田块，大小和主垄方向交错。
    for i,x in enumerate((-202,-72)):
        for j,(y,depth) in enumerate([(46,58),(138,83),(231,58)]):
            _grain(s,x,y,108,depth,(3*i+j)%5,along=(i+j)%2==0)
    for j in range(5):
        for i in range(3):
            x,y=-242+18*j+rng.uniform(-6,6),31+13*i+rng.uniform(-3,3)
            a=rng.random()*pi
            s.cyl(x,y,1.42,1.42,2.6,'#ecce84',yaw=a,pitch=pi/2,n=14)
            for sign in (-1,1):
                s.cyl(x+cos(a)*.88*sign,y+sin(a)*.88*sign,1.42,1.45,.11,
                      '#956230',yaw=a,pitch=pi/2,solid=False,n=14)
    _tractor(s,-101,77)
    for x in [-250,-198,-160,-108,-74,-37]:
        s.tree(x,183,8.5,0)
    # 西南果园。保持行间有空隙，供小车研究相似特征环境的定位。
    _orchard(s,-202,-72,'#e95a35',rng)
    _orchard(s,-202,-201,'#f4d059',rng)
    _orchard(s,-72,-201,'#f49829',rng)
    _surface(s,-72,-72,108,103,'#c5b18c')
    _surface(s,-72,-129,12,20,'#bca67e')
    _surface(s,-15,-64,12,13,'#bca67e')
    s.pad(-72,-64,8)
    _house(s,-90,-35,43,17,7,'#c4a379','#496763',front=-1,barn=True)
    _house(s,-46,-102,39,18,6.4,'#c6a57a','#9e5340',front=1,barn=True)
    _tractor(s,-45,-62)
    for i in range(5):
        for j in range(3):
            x,y=-114+i*6,-110+j*6.7
            h=rng.choice([1.4,2.8,4.2])
            s.box(x,y,h/2,4.4,4.4,h,'#b58649')
            for k in range(round(h/1.4)):
                s.box(x,y,k*1.4+1.22,4.48,4.48,.17,'#80552d',solid=False)
            for a in range(3):
                for b in range(3):
                    s.ball(x+1.37*(a-1),y+1.37*(b-1),h,.56,
                           rng.choice(['#cc4b29','#eca23b','#ca7432']),solid=False)
    # 东北温室带与粮仓。支路从两排玻璃棚之间进入。
    for y in (67,198):
        _surface(s,77,y,113,103,'#a5ac70')
        for x in (36,63,90,117):
            _greenhouse(s,x,y)
        for x in (49.5,76.5,103.5):
            _surface(s,x,y,4.9,115,'#bdb49a',.015)
    _surface(s,209,200,104,114,'#c7b699')
    _surface(s,200,140,16,12,'#bbab90')
    _house(s,190,179,51,26,10,'#b5583e','#5a6267',front=-1,barn=True)
    _house(s,231,245,47,17,7.3,'#ede3cb','#944c3c',front=-1)
    for i,h in enumerate([23,26,19]):
        _grain_store(s,174+19*i,220,h)
    for x in (235,245,255):
        for j,y in enumerate((160,171,182)):
            s.cyl(x,y,2.7,4.2,5.4,'#a2a39d',n=16)
            s.cyl(x,y,5.49,4.28,.21,'#6f7b7d',solid=False,n=16)
    _surface(s,210,68,103,100,'#9db256')
    for x in [168,201,234]:
        _house(s,x,55,22,15,6,'#e4c7a3','#a75740')
        _surface(s,x,97,6.5,65,'#beab84',.014)
    for i,x in enumerate([163,178,187,211,220,245,254,261]):
        for y in [27,88]:
            s.tree(x,y,7.4,i%2)
    # 东南风场，轮毂高度 62 m，叶轮扫掠半径 29 m；留出两条贯通检修道。
    for i,x in enumerate((82,211)):
        for j,y in enumerate((-78,-211)):
            for direction in [-1,1]:
                _grain(s,x,y+direction*31.5,106,44,[1,0,2,4][i*2+j],along=(i==j))
            _surface(s,x,y,18,18,'#bdbaab',.015)
            _surface(s,(x+148)/2,y,abs(148-x)-8,5.5,'#b5ae94',.012)
            _wind(s,x,y,pi/2+.36*i-.48*j)
    for k in range(15):
        if k!=8:
            s.tree(22,-30-k*15,7.7+2.7*(k%3),k%2)



