# -*- coding: utf-8 -*-
"""青岚 · 小车试验场和多高度飞行试验场。

坐标均为所在分区的局部坐标，米制，Z 向上。x、y 轴主路各留出 18 m 宽。
lab 小车场
  * 标准门宽 0.70、0.80、0.90、1.20、1.60、2.40 m，平行于 X 轴。
    门中心 x=60，y=45、56、67、78、89、100。地面数字单位 cm。
    推荐入口 (20,78) → (60,78) → (103,78)，这条路线的净宽为 1.20 m。
  * 双通道 (25,200) → (74,200) → (74,185) → (183,185) →
    (183,200) → (253,200)，另一条通道 y=215。空地标线预留了布障位置。
  * 三座坡桥由西向东，中心线 y=-58、-108、-158，坡度 6%、12%、20%。
    x=-234 开始上坡，x=-184 进入平台，x=-144 下坡，x=-94 回到平地。
  * 台阶高 3、6、12、18 cm，中心 y=-202、-220、-238、-256。
  * 西北迷宫东门 (-24,55)，西门 (-264,237)。东南 S 弯由南向北。
aerial 飞行场
  * 矩形门线路 (24,72,10) → (60,72,10) → (99,72,12) → (138,72,15)
    → (177,72,13) → (216,72,10) → (258,72,10)，首尾地面各设 H。
  * 多边形环线中心 (55,148,22)、(108,148,27)、(161,148,32)、(214,148,36)。
  * 西北窗墙以 y=80、148、216 和 z=9、23 为洞口中心，沿 X 方向穿行。
  * 西南柱阵中心 y=-144 留有贯通走廊。东南门架列平行于 Y 轴，x=65。
位姿示例只描述几何环境，实际起始高度需按机器人模型的参考点调整。
"""
import math
import random

CONCRETE = '#c4c7be'
DARK = '#364857'
BLACK = '#23333c'
STEEL = '#7c93a0'
LIGHT = '#f4f3df'
BLUE = '#2374a0'
TEAL = '#208983'
RUST = '#ce6442'
GOLD = '#f3b737'
SLATE = '#626d72'
RED = '#d54d38'
MINT = '#76bda7'
GLASS = '#38636f'
HALF = math.pi/2


def _mark(s, x, y, w, d, color=LIGHT, yaw=0, z=.034):
    """薄涂装不增加车轮碰撞体，物理地面在 z=0。"""
    s.box(x, y, z-.003, w, d, .006, color, yaw=yaw, solid=False)


def _floor(s, x, y, w, d, color):
    s.box(x, y, .0055, w, d, .011, color, solid=False)


def _line(s, a, b, w, color=LIGHT, z=.034):
    dx, dy = b[0]-a[0], b[1]-a[1]
    _mark(s, (a[0]+b[0])*.5, (a[1]+b[1])*.5, math.hypot(dx,dy), w,
          color, math.atan2(dy,dx), z)


def _arrow(s, x, y, a=0, k=1, c=LIGHT):
    for j in (-1,1):
        b = a+j*math.pi/4
        _mark(s, x-k*math.cos(b), y-k*math.sin(b), 2*k, .30*k, c, b, .042)


def _number(s, x, y, text, size, c=LIGHT, z=.039):
    """用七段式数字在地面、楼顶标出实测规格。"""
    digits = ['abcdef','bc','abged','abgcd','fgbc','afgcd','afgecd','abc','abcdefg','abcdfg']
    segments = dict(a=(0,1,1,.16), b=(.47,.5,.16,.94), c=(.47,-.5,.16,.94),
                    d=(0,-1,1,.16), e=(-.47,-.5,.16,.94), f=(-.47,.5,.16,.94),
                    g=(0,0,1,.16))
    for i,d in enumerate(str(text)):
        xc = x+(i-(len(str(text))-1)/2)*size*1.5
        for bit in digits[int(d)]:
            px,py,w,h = segments[bit]
            _mark(s,xc+px*size,y+py*size,w*size,h*size,c,z=z)


def _gate_lane(s):
    _floor(s,61,72,103,94,'#717e83')
    for i,opening in enumerate((.70,.80,.90,1.2,1.6,2.4)):
        y = 45+i*11
        col = (RED,RUST,GOLD,TEAL,BLUE,DARK)[i]
        _mark(s,60,y,51,7.1,'#505e65',z=.016)
        _mark(s,29,y,9.4,7,col,z=.018)
        _number(s,29,y,round(opening*100),1.65)
        for xx in (39,44,80,85,90):
            _arrow(s,xx,y,k=.81)
        for sign in (-1,1):
            cy = y+sign*(opening/2+.25)
            # 所有涂装都位于墙体外侧或顶面，开口为内侧面间距。
            s.box(60,cy,.89,14,.50,1.78,CONCRETE)
            s.box(60,cy,1.81,14,.50,.06,col,solid=False)
            for xi in (53.1,55,58,61,64,66.9):
                s.box(xi,cy,.9,.23,.505,1.8,col,solid=False)
            for side in (-1,1):
                ang=math.atan2(sign*2,side*5)
                xx=60+side*9.5
                s.box(xx,cy+sign,.60,math.hypot(5,2),.42,1.20,STEEL,yaw=ang)
                s.box(xx,cy+sign,1.222,math.hypot(5,2),.43,.044,col,yaw=ang,solid=False)
                for f in (.15,.50,.85):
                    s.box(60+side*(7+5*f),cy+sign*2*f,.60,.3,.425,1.2,
                          LIGHT,yaw=ang,solid=False)
            _mark(s,60,y+sign*4.8,92,.15,LIGHT)
        _mark(s,61,y,.15,opening*.78,GOLD)
    # 标定板与短距离颜色/几何识别标志。
    for i in range(5):
        x=22+19*i
        s.box(x,113,2,9,.40,4,DARK)
        for j in range(9):
            for k in range(4):
                if (j+k+i)%2:
                    s.box(x+j-4,112.78,k+.5,1,.045,1,LIGHT,solid=False)
    for x in (38,83):
        _mark(s,x,26,22,2.8,GOLD,z=.019)
        for i in range(12):
            _mark(s,x-9.9+1.8*i,26,.72,2.45,DARK,-.32)


def _car(s,x,y,c):
    """静置车用一个外包络作为接触体，车窗和轮胎单独着色。"""
    s.box(x,y,.81,2.06,4.7,1.62,c)
    s.box(x,y,1.18,2.09,3.35,.69,GLASS,solid=False)
    s.box(x,y,1.58,2.10,3.47,.12,c,solid=False)
    for j in (-1,1):
        s.box(x+j*1.045,y,1.18,.04,.14,.69,BLACK,solid=False)
        for l in (-1,1):
            s.cyl(x+j*1.005,y+l*1.52,.36,.36,.15,BLACK,pitch=HALF,solid=False)
            s.cyl(x+j*1.088,y+l*1.52,.36,.18,.025,STEEL,pitch=HALF,solid=False)
            s.box(x+j*.68,y+2.36,.62,.50,.04,.20,LIGHT,solid=False)


def _parking(s):
    _floor(s,201,69,142,118,'#67747a')
    for k in range(3):
        y=32+k*23
        for j in (-1,1):
            _mark(s,199,y+j*8.6,134,.24,LIGHT)
        for i in range(10):
            x=145+12*i
            dy=(0,1.5,3)[k]*(-1)**i
            # 高反光路桩。底、杆、顶按同一外包半径建模。
            s.cyl(x,y+dy,.59,.32,1.18,RUST,n=10)
            for z in (.5,.92):
                s.cyl(x,y+dy,z,.325,.15,LIGHT,n=10,solid=False)
            for dy2 in (-2.5,2.5):
                _mark(s,x,y+dy2,1.4,.16,GOLD)
    for i in range(31):
        x=141+4*i
        _mark(s,x,114,.11,7,LIGHT)
        _mark(s,x,108,1.1,.20,GOLD)
        if i%5 in (0,2) and i<30:
            _car(s,x+2,114,(RUST,BLUE,LIGHT,TEAL,BLACK)[i%7%5])
    _mark(s,201,117.5,120,.11,LIGHT)
    for i in range(12):
        _arrow(s,142+i*10,98,k=1.3,c=GOLD)


def _bypass(s):
    _floor(s,132,200,245,101,'#979f9e')
    for y in (185,215):
        _mark(s,132,y,118,15,'#525e65',z=.016)
        for x in range(79,184,9):
            _mark(s,x,y,4,.28,LIGHT)
        for x in (90,163):
            _mark(s,x,y,.65,11.7,GOLD)
            for i in range(7):
                _mark(s,x,y-4.5+1.5*i,.65,.64,DARK,z=.041)
    for x in (49,216):
        _mark(s,x,200,70,43,'#535f67',z=.018)
        for k in range(6):
            _arrow(s,x-24+9*k,200,k=1.56)
    for y in (171,229):
        s.box(130,y,2.4,204,1.1,4.8,CONCRETE)
        s.box(130,y,4.91,204,1.1,.22,DARK,solid=False)
        for i in range(34):
            s.box(31+6*i,y,2.5,.40,1.13,5.0,STEEL,solid=False)
    s.box(128.5,200,3.5,89,18,7,TEAL)
    s.box(128.5,200,7.12,89,18,.24,DARK,solid=False)
    for j in range(10):
        x=90+j*8.5
        for y in (190.96,209.04):
            s.box(x,y,3.65,7,.10,5.7,STEEL,solid=False)
            for i in range(6):
                s.box(x,y+(.06 if y>200 else -.06),1.1+i,6.8,.04,.062,LIGHT,solid=False)
        for k in range(4):
            s.box(x,194+k*4,7.30,5.6,3.4,.11,GLASS,pitch=.038,solid=False)
    for j in (-1,1):
        xc=128.5+j*44.54
        for k in range(5):
            s.box(xc,193+3.5*k,3.5,.09,1.4,6.8,GOLD,solid=False)
        for i in range(3):
            x=128.5+j*(20+33*i)
            s.box(x,258,4,26,15,8,('#6b9297','#ddd4be',BLUE)[i])
            for d in (-1,1):
                s.box(x,258+d*3.75,8.75,26,7.64,.18,DARK,roll=-d*.19,solid=False)
            for k in range(4):
                s.box(x-9+6*k,250.4,3,4.3,.2,5.9,STEEL,solid=False)


def _maze(s):
    """固定种子的生成树迷宫，另开少量环路，合并连续墙减少碰撞数。"""
    rnd=random.Random(117)
    nx,ny=16,14
    x0,y0=-264,48
    dx,dy=15,14
    _floor(s,-144,146,248,204,'#88969a')
    v=[[True]*ny for _ in range(nx+1)]
    h=[[True]*nx for _ in range(ny+1)]
    stack=[(nx-1,0)]
    seen=set(stack)
    while stack:
        x,y=stack[-1]
        opts=[(a,b) for a,b in ((x+1,y),(x-1,y),(x,y+1),(x,y-1))
              if 0<=a<nx and 0<=b<ny and (a,b) not in seen]
        if not opts:
            stack.pop()
            continue
        a,b=rnd.choice(opts)
        if a!=x:
            v[max(x,a)][y]=False
        else:
            h[max(y,b)][x]=False
        stack.append((a,b))
        seen.add((a,b))
    v[-1][0]=v[0][-1]=False
    for i in range(26):
        v[rnd.randrange(1,nx)][rnd.randrange(ny)]=False
        h[rnd.randrange(1,ny)][rnd.randrange(nx)]=False
    # 标志色按四个建筑分区切换，不依赖随机纹理。
    for along_x,mask in [(True,h),(False,v)]:
        for j,row in enumerate(mask):
            k=0
            while k<len(row):
                if not row[k]:
                    k+=1
                    continue
                a=k
                while k<len(row) and row[k]:
                    k+=1
                ix,iy=((k+a)/2,j) if along_x else (j,(k+a)/2)
                xx,yy=x0+dx*ix,y0+dy*iy
                w,d=((k-a)*dx+.45,.48) if along_x else (.48,(k-a)*dy+.45)
                c=(RUST,TEAL,BLUE,GOLD)[(ix>=8)+2*(iy>=7)]
                s.box(xx,yy,2.75,w,d,5.5,'#d2d3c8')
                s.box(xx,yy,5.55,w+.03,d+.03,.10,c,solid=False)
                s.box(xx,yy,1.1,w+.035,d+.035,.32,c,solid=False)
                s.box(xx,yy,.15,w+.034,d+.034,.30,DARK,solid=False)
                for i in range(a,k):
                    xx=x0+dx*(i+.5 if along_x else j)
                    yy=y0+dy*(j if along_x else i+.5)
                    s.box(xx,yy,3.6,5 if along_x else .50,.50 if along_x else 5,1.4,GLASS,solid=False)
    for i in range(nx):
        for j in range(ny):
            if (i+j)%2==0:
                _mark(s,x0+(i+.5)*dx,y0+(j+.5)*dy,dx-.20,dy-.2,'#98a3a4',z=.017)
    # 两处外围走廊带实顶，其他区域敞顶，便于俯视比较算法。
    for i,j in ((1,0),(8,ny-1)):
        for col in range(i,i+5):
            xx=x0+(col+.5)*dx
            yy=y0+(j+.5)*dy
            s.box(xx,yy,5.75,dx-.015,dy+.4,.30,STEEL)
            s.box(xx,yy,5.93,8,10,.08,GLASS,solid=False)
    for i in range(10):
        _mark(s,-255+i*24,30,19,14,'#657372',z=.017)
        _number(s,-255+i*24,30,10+i,4.0)
    for x,y in ((-15,55),(-271,237)):
        _arrow(s,x,y,math.pi if x>-100 else 0,k=2,c=GOLD)

def _bridges(s):
    _floor(s,-142,-141,256,257,'#a3a7a0')
    for i,h in enumerate((3,6,10)):
        y=-58-50*i
        angle=math.atan(h/50)
        col=(TEAL,BLUE,RUST)[i]
        _mark(s,-142,y,248,16,SLATE,z=.017)
        _number(s,-249,y,h*2,3.5)
        # 使用上表面的几何中心定位实体，坡下端与地面共面。
        for x,z,run,p in ((-209,h/2,50,-angle),(-164,h,40,0),(-119,h/2,50,angle)):
            u=math.sin(p)
            v=math.cos(p)
            length=run/v
            s.box(x-.25*u,y,z-.25*v,length,16,.50,SLATE,pitch=p)
            for j in (-1,1):
                s.box(x+.38*u,y+7.7*j,z+.38*v,length,.6,.76,col,pitch=p)
                s.box(x+.77*u,y+7.7*j,z+.77*v,length,.61,.025,LIGHT,pitch=p,solid=False)
                s.box(x+.01*u,y+6.6*j,z+.01*v,length,.18,.02,GOLD,pitch=p,solid=False)
            for j in range(6):
                a=(j-2.5)*length/6
                s.box(x+a*v+.013*u,y,z-a*u+.013*v,3.4,.25,.026,LIGHT,pitch=p,solid=False)
        for x in (-181,-147):
            for j in (-1,1):
                s.box(x,y+5.2*j,(h-.5)/2,2.5,2.5,h-.5,CONCRETE)
        for j in (-1,1):
            _mark(s,-164+j*6.5,y,.24,46,GOLD,z=.020)
        for x in (-70,-50,-30):
            _arrow(s,x,y,k=2)
    for i,h in enumerate((.03,.06,.12,.18)):
        y=-202-i*18
        _mark(s,-147,y,233,12,SLATE,z=.015)
        _number(s,-248,y,round(h*100),3.4)
        for j in range(15):
            hh=h*min(j+1,15-j)
            x=-196+7*j
            s.box(x,y,hh/2,7,10,hh,STEEL if j%2 else DARK)
            _mark(s,x-3.26,y,.4,9.9,GOLD,z=hh+.007)
            _mark(s,x+3.26,y,.4,9.9,GOLD,z=hh+.007)


def _snake(s):
    _floor(s,142,-141,254,250,'#81937a')
    def at(u):
        return (142+55*math.sin(4*math.pi*u),-254+222*u)
    def side(u,d):
        a,b=at(u)
        q=55*4*math.pi*math.cos(4*math.pi*u)
        f=d/math.hypot(q,222)
        return (a+222*f,b-q*f)
    n=56
    # 连续短墙围出变曲率通道，路床仅着色。
    for i in range(n):
        a,b=at(i/n),at((i+1)/n)
        _line(s,a,b,9.7,SLATE,.018)
        _line(s,a,((a[0]+b[0])/2,(a[1]+b[1])/2),.17,LIGHT)
        for d in (-5,5):
            x,y=side(i/n,d)
            X,Y=side((i+1)/n,d)
            length=math.hypot(X-x,Y-y)
            ang=math.atan2(Y-y,X-x)
            s.box((x+X)/2,(y+Y)/2,.52,length+.16,.41,1.04,CONCRETE,yaw=ang)
            s.box((x+X)/2,(y+Y)/2,1.08,length,.42,.08,RED if i%2 else LIGHT,
                  yaw=ang,solid=False)
    for x in (32,252):
        s.road(x,-268,x,-14,10)
    for x in (49,235):
        for y in range(-237,-20,42):
            s.tree(x,y,h=9,kind=1)
    for x,y in ((125,-173),(155,-114),(125,-60),(156,-227)):
        s.cyl(x,y,1.2,11,2.4,STEEL,n=20)
        s.pad(x,y,r=9,z=2.4)


def lab(s):
    _gate_lane(s)
    _parking(s)
    _bypass(s)
    _maze(s)
    _bridges(s)
    _snake(s)


def _hoops(s):
    _floor(s,141,72,262,65,'#566772')
    _floor(s,141,148,262,65,'#889a99')
    for y in (72,148):
        for j in (-1,1):
            _mark(s,141,y+j*15,258,.5,GOLD)
            _mark(s,141,y+j*16,258,.15,LIGHT)
        for x in range(38,250,8):
            _arrow(s,x,y,k=1.9)
        for x in (24,258):
            s.pad(x,y,r=10,z=.012)
    for i,(x,z) in enumerate(zip((60,99,138,177,216),(10,12,15,13,10))):
        c=(TEAL,BLUE,GOLD,RUST,RED)[i]
        w=15-i*2
        h=12-i*1.5
        _number(s,x,48,i+1,4)
        for sign in (-1,1):
            y=72+sign*(w/2+.5)
            top=z+h/2+1
            s.box(x,y,top/2,1.7,1,top,c)
            s.box(x,y,1,3,2,2,DARK)
            s.box(x,72,z+sign*(h/2+.5),1.7,w,1,c)
            for j in range(6):
                yy=72+w*(j-2.5)/6
                s.box(x,yy,z+sign*(h/2+.5),1.72,w/12,1,LIGHT,solid=False)
            for j in range(4):
                s.box(x,y,z+h*(j-1.5)/4,1.72,1,h/8,LIGHT,solid=False)
    for i,(x,z) in enumerate(zip((55,108,161,214),(22,27,32,36))):
        r=12-i*1.75
        col=(RED,BLUE,TEAL,GOLD)[i]
        _number(s,x,124,i+1,3)
        for j in range(16):
            a=2*math.pi*j/16
            s.box(x,148+r*math.cos(a),z+r*math.sin(a),1.7,1.3,
                  (2*r+1.3)*math.tan(math.pi/16),col if j%4 else LIGHT,roll=a)
        s.cyl(x,148,(z-r)/2,1,z-r,DARK)
        s.cyl(x,148,.8,3,1.6,col)
        for j in range(3):
            s.cyl(x,148,3+2*j,1.01,.6,LIGHT,solid=False)
    for x in (35,103,171,239):
        s.box(x,232,4,52,54,8,CONCRETE)
        s.box(x,232,8.25,52,54,.50,DARK)
        s.pad(x,232,r=16,z=8.5)
        for j in range(3):
            s.box(x+(j-1)*16,204.85,3,13,.30,6,BLUE,solid=False)
            for k in range(3):
                s.box(x+(j-1)*16,204.68,1+k*1.8,12.8,.06,.23,LIGHT,solid=False)


def _windows(s):
    _floor(s,-141,148,257,220,'#67727a')
    for y in (80,148,216):
        for j in (-1,1):
            _mark(s,-141,y+10*j,253,.3,LIGHT)
        for x in range(-250,-15,16):
            _arrow(s,x,y,k=2)
    for i,x in enumerate((-226,-171,-116,-61)):
        col=(BLUE,TEAL,GOLD,RUST)[i]
        w=24-4*i
        h=10-1.5*i
        pieces=[(45,80-w/2),(80+w/2,148-w/2),(148+w/2,216-w/2),(216+w/2,251)]
        for a,b in pieces:
            y=(a+b)/2
            s.box(x,y,16,3,b-a,32,CONCRETE)
            for k in range(3):
                s.box(x,y+3*(k-1),16,3.1,1,32,STEEL,solid=False)
        for y in (80,148,216):
            for a,b in ((0,9-h/2),(9+h/2,23-h/2),(23+h/2,32)):
                s.box(x,y,(a+b)/2,3,w,b-a,col)
            for z in (9,23):
                for j in (-1,1):
                    s.box(x,y+j*(w/2+.6),z,3.18,1.2,h+1.6,col,solid=False)
                    for k in range(5):
                        s.box(x,y+(k-2)*w/5,z+j*(h/2+.43),3.12,w/10,.84,LIGHT,solid=False)
        for y in (54,113,182,242):
            s.box(x,y,32.2,3,7,.4,DARK,solid=False)
        _number(s,x,23,i+1,7,GOLD)

def _pillars(s):
    rnd=random.Random(872)
    _floor(s,-142,-142,254,254,'#919c85')
    s.road(-267,-144,-15,-144,11)
    for row in range(10):
        y0=-32-21*row-(34 if row>=5 else 0)
        for col in range(11):
            x=-249+21*col+rnd.uniform(-4,4)
            y=y0+rnd.uniform(-3,3)
            h=rnd.choice((8,12,16,22,28,35,45,57))
            r=rnd.uniform(1.6,4.7)
            color=(TEAL,BLUE,GOLD,RUST)[(col+row)%4]
            s.cyl(x,y,h/2,r,h,STEEL,n=12)
            s.cyl(x,y,h-.8,r+.04,1.61,color,solid=False,n=12)
            for k in range(1,int(h//5)):
                s.cyl(x,y,k*5,r+.03,.24,LIGHT,solid=False,n=12)
            if h>=35:
                s.cyl(x,y,h-2.0,r+.03,.51,LIGHT,solid=False,n=12)
    for i in range(6):
        s.tree(-21,-44-36*i,h=10)


def _towers(s):
    _floor(s,65,-143,99,251,'#747d7e')
    for j in (-1,1):
        _mark(s,65+13*j,-143,.42,237,GOLD)
    for i in range(9):
        y=-36-26*i
        h=(22,18,15,12,9,7,6,5,4)[i]
        col=(BLUE,GOLD,RED)[i%3]
        for j in (-1,1):
            x=65+j*18
            s.box(x,y,h/2,2.4,3,h,DARK)
            s.box(x,y,.75,4.4,5,1.5,CONCRETE)
            s.box(x,y,h-.75,2.46,3.1,1.55,col,solid=False)
        s.box(65,y,h+1.2,38.4,3,2.4,col)
        for k in range(10):
            s.box(48+k*3.8,y,h+1.2,1.8,3.025,2.4,LIGHT,solid=False)
        _number(s,100,y,h,3.75)
        _arrow(s,65,y-10,HALF,k=2)
    # 不同高度的落脚面与观测塔，中央峡谷用连廊形成高度分层。
    _floor(s,196,-143,141,246,'#8a938c')
    for i in range(4):
        y=-50-61*i
        low=14+12*i
        for j,x in enumerate((150,242)):
            h=low+12*j
            col=(TEAL,GOLD,BLUE,RUST)[i]
            s.box(x,y,h/2,38,40,h,GLASS)
            for k in range(2,h,5):
                s.box(x,y,k,38.08,40.08,.7,STEEL,solid=False)
            for a in (-1,1):
                for b in (-1,1):
                    s.box(x+17*a,y+18*b,h/2,4.1,4.1,h,col,solid=False)
            s.box(x,y,h+.25,38,40,.50,DARK)
            s.pad(x,y,r=14,z=h+.5)
            _number(s,x,y+16,i+1,1.25,LIGHT,z=h+.524)
        s.box(196,y,low-5,54,8,4,STEEL)
        for j in (-1,1):
            s.box(196,y+4.05*j,low-5,54,.1,2.7,GLASS,solid=False)
            for k in range(12):
                s.box(171+4.5*k,y+4.12*j,low-5,.25,.09,2.7,LIGHT,solid=False)
        _arrow(s,196,y-17,HALF,k=3,c=GOLD)
    for i in range(15):
        s.tree(121,-22-i*17,h=7,kind=0)


def aerial(s):
    _hoops(s)
    _windows(s)
    _pillars(s)
    _towers(s)
