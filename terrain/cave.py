"""回音峡，四口相连的灰岩洞群。场地坐标单位 m，Z 向上。

网格索引只定义通道拓扑。岩壁边缘在不同层高各自扰动，每条边共享端点，
地表、洞顶、岩壁、天井和埋入地面以下的岩底合成闭合的静态三角网格。
在洞腔上方另设少量埋入岩层的碰撞体，入口、天井与洞厅均保持空心。
"""
from functools import lru_cache
from math import atan2, cos, exp, hypot, pi, sin
from random import Random

CELL = 8.0
CY = 148.
S = [(0,-16),(0,-8),(3,-8),(3,-4),(0,-4),(0,0)]
N = [(0,0),(0,5),(-4,5),(-4,15)]
W = [(-32,0),(-18,0),(-14,0),(-14,3),(-8,3),(-8,0),(0,0)]
E = [(0,0),(9,0),(9,-2),(15,-2),(15,1),(32,1)]
WEST = [(-18,0),(-18,-5),(-13,-5),(-13,-8),(0,-8)]
EAST = [(15,1),(15,5),(9,5),(9,8),(2,8),(2,5),(0,5)]
EXTRA = [[(-8,3),(-8,7),(-4,7)], [(-8,7),(-12,7)],
         [(9,-2),(9,-6),(6,-6)], [(15,3),(19,3)], [(7,0),(7,2)]]
WELLS = {(1,1),(9,6)}
LABELS = dict(cave_spine='南北穿山', cave_cross='东西长廊', cave_west='西环低洞',
              cave_east='东环天井', cave_flight='洞厅穿飞')
# 颜色从土黄色浅岩过渡到带有橄榄地衣的石灰岩表面。
LIMESTONE = ('#aea08c','#b4a692','#b9aa93','#a69682','#a69989','#b0a38f')
SHALE = ('#847b74','#968a7f','#8e8379','#897c72','#80766e')
MOSS = ('#858759','#788358','#7b8555','#8f905d','#7f8954')
WALL = ('#7c746d','#867c74','#726d67','#857c73','#706862','#7a746e')
ROOF = ('#514e4d','#5c5753','#5a554f','#635d55','#635d59')
PAVING = ('#827c71','#857e73','#8a8277','#8a8477','#8c867c')


def _pos(cell):
    return cell[0]*CELL, CY+cell[1]*CELL


def _chain(path):
    """返回正交折线经过的全部格心，拐角不重复。"""
    yield path[0]
    for (i,j),(k,l) in zip(path,path[1:]):
        if i!=k and j!=l:
            raise ValueError('通道拓扑采用正交格')
        while (i,j)!=(k,l):
            i+=(k>i)-(k<i)
            j+=(l>j)-(l<j)
            yield i,j


def _layout():
    # 使用超椭圆和多尺度岸线扰动控制山体边界，岛体端点远离其余赛道。
    body=set()
    for i in range(-30,31):
        for j in range(-14,15):
            edge=(abs(i/26.)**2.3+abs(j/11.9)**2.3)**(1/2.3)
            if edge<1.+.043*sin(.51*i+.43*j)+.024*cos(.9*i-.52*j)+.032*sin(.96*j):
                body.add((i,j))
    air=set()
    for path in [S,N,W,E,WEST,EAST]+EXTRA:
        air.update(_chain(path))
    # 中央有挑高石厅；偏东上侧和西侧有小厅，沿线还有转弯避车位。
    for x,y,a,b in [(0,0,2,2),(9,6,1,1),(-14,3,1,1),(-8,-8,1,0),
                    (-18,-5,1,1),(15,-2,1,1),(0,-10,1,1),(3,-8,1,1),
                    (0,5,1,0),(-4,7,1,0),(9,0,1,0),(19,3,0,1),(-12,7,1,0)]:
        air.update((i,j) for i in range(x-a,x+a+1) for j in range(y-b,y+b+1))
    # 在孤立的对角相接处打开相邻格，避免网格沿一条边自接触。
    def repair(mask,available=None):
        changed=True
        while changed:
            changed=False
            for i in range(-30,31):
                for j in range(-14,15):
                    corners=((i,j),(i+1,j),(i+1,j+1),(i,j+1))
                    occ=tuple(int(p in mask) for p in corners)
                    if occ in ((1,0,1,0),(0,1,0,1)):
                        options=[p for p in corners if p not in mask and
                                 (available is None or p in available)]
                        if options:
                            mask.add(options[0])
                            changed=True
    repair(body)
    air.intersection_update(body)
    repair(air,body)
    # 不允许两个实心岩柱只在角部相连。
    rock=body-air
    air=body-rock
    # 去除边缘孤立的薄石块，保留可以贯穿的洞口。
    changed=True
    while changed:
        changed=False
        for i in range(-30,31):
            for j in range(-14,15):
                cells=((i,j),(i+1,j),(i+1,j+1),(i,j+1))
                occ=tuple(int(p in rock) for p in cells)
                if occ in ((1,0,1,0),(0,1,0,1)):
                    p=min((p for p in cells if p in rock),
                          key=lambda p:sum((p[0]+a,p[1]+b) in rock for a,b in ((1,0),(0,1),(-1,0),(0,-1))))
                    rock.remove(p)
                    air.add(p)
                    changed=True
    if not WELLS.issubset(air):
        raise ValueError('天井下方必须有通道')
    return body-WELLS,rock,air


def _grid(rng,air):
    """每个格角定义六个可重复使用的高度截面。"""
    @lru_cache(None)
    def corner(i,j):
        x=(i-.5)*CELL
        y=(j-.5)*CELL+CY
        u,v=i-.5,j-.5
        # 西环低洞、中央高厅及东天井使用平滑过渡的不同岩顶。
        h=7.8+.95*sin(.43*u-.33*v)+.62*cos(.31*v+.4*u)
        if -9.9<=u<=-4.1 and -9.0<v<-7.0:
            h=2.68+.13*sin(u*3+v)
        elif -12.1<u<-2.5 and -9.1<v<-6.8:
            h=4.65+.43*sin(u-v)
        if 2.1<u<7.7 and v>=7.1:
            h=4.5+.56*sin(v+.6*u)
        for cx,cy,rise in ((0,0,13.),(9,6,6.7),(-14,3,5.5),(-18,-5,4.2),(15,-2,6.)):
            h+=rise*exp(-((u-cx)**2+(v-cy)**2)/5.)
        # 岩脊高度在洞顶之上至少 3.5 m，天井从顶面真实贯通。
        d=max(0.,1.-((u/27.)**2+(v/12.6)**2)**.5)
        height=11.8+29*d+14*exp(-((u+8)**2/46+(v-2)**2/22))
        height+=16*exp(-((u-12)**2/42+(v+3)**2/16))
        height+=3.7*sin(.43*u+.28*v)+2.9*cos(.91*v-.27*u)+rng.uniform(-1.55,1.55)
        height=max(height,h+3.5)
        is_inner=any((a,b) in air for a in (i-1,i) for b in (j-1,j))
        r=.52 if is_inner else 1.12
        dx=rng.uniform(-r,r)
        dy=rng.uniform(-r,r)
        def pt(z,noise,lean=0.):
            return (x+dx+rng.uniform(-noise,noise)+lean*cos(.8*u),
                    y+dy+rng.uniform(-noise,noise)+lean*sin(.8*v),z)
        return (pt(-.35,.25),pt(.24*h,.54),pt(.77*h,.74),pt(h,.7),
                pt(h+.35*(height-h),.88,.37),pt(h+.75*(height-h),.92,.3),pt(height,1.12))
    return corner


def _slab(s,rng,upper,rock,corner):
    """对实体格只生成暴露的面，表面与内部通道使用同一份碰撞三角网格。"""
    def quad(a,b,c,d,palette):
        col=rng.choice(palette)
        if rng.random()<.5:
            s.terrain.extend(((col,(a,b,c)),(col,(a,c,d))))
        else:
            s.terrain.extend(((col,(a,b,d)),(col,(b,c,d))))
    for i,j in sorted(upper):
        # 从上看为逆时针，侧面右手法线始终指向空气。
        q=[corner(i,j),corner(i+1,j),corner(i+1,j+1),corner(i,j+1)]
        a,b,c,d=q
        z=sum(p[6][2] for p in q)*.25
        grade=max(abs(z-p[6][2]) for p in q)
        cover=MOSS if grade<2.0 and z<39 and rng.random()<.75 else LIMESTONE
        quad(a[6],b[6],c[6],d[6],cover)
        h=0 if (i,j) in rock else 3
        quad(a[h],d[h],c[h],b[h],SHALE if h==0 else ROOF)
        for k,(di,dj) in enumerate(((0,-1),(1,0),(0,1),(-1,0))):
            nb=(i+di,j+dj)
            first,second=q[k],q[(k+1)%4]
            if h==0 and nb not in rock:
                for m,col in enumerate((SHALE,WALL,LIMESTONE)):
                    quad(first[m],second[m],second[m+1],first[m+1],col)
            if nb not in upper:
                for m,col in enumerate((SHALE,LIMESTONE,WALL),3):
                    quad(first[m],second[m],second[m+1],first[m+1],col)
        # 碰撞核心只嵌在厚实区域，薄壁、天井、洞口及不规则过渡均按网格碰撞。
        if (i,j) in rock and i%5==1 and j%4==1:
            x,y=_pos((i,j))
            s.coll.append(('box',(x,y,2.45,0,0,0),(3.2,3.2,5.1),'#716459',0))
        if h==3 and i%3==0:
            low=max(p[3][2] for p in q)+.45
            high=min(p[6][2] for p in q)-.45
            if high>low+.4:
                x,y=_pos((i,j))
                s.coll.append(('box',(x,y,(low+high)/2,0,0,0),(2.,2.,high-low),'#716459',0))


def _spike(s,rng,x,y,z,rise,radius,color):
    """带两圈棱面和封底的石笋或钟乳石，锥尖随水流略微偏移。"""
    sign=1 if rise>0 else -1
    angle=rng.uniform(0,pi/3)
    loops=[]
    for h,r in ((0.,radius),(.37,.59*radius)):
        row=[]
        for i in range(6):
            theta=angle+i*sign*pi/3
            scale=r*rng.uniform(.81,1.07)
            row.append((x+scale*cos(theta),y+scale*sin(theta),z+h*rise))
        loops.append(row)
    end=(x+rng.uniform(-.2,.2)*radius,y+rng.uniform(-.2,.2)*radius,z+rise)
    a,b=loops
    for i in range(6):
        s.terrain.append((color,((x,y,z),a[i],a[i-1])))
        s.terrain.append((color,(a[i-1],a[i],b[i])))
        s.terrain.append((color,(a[i-1],b[i],b[i-1])))
        s.terrain.append((color,(b[i-1],b[i],end)))


def _details(s,rng,upper,rock,air,corner):
    # 凹凸的石灰岩地面与基准地面共用平整碰撞平面。
    for i,j in sorted(air):
        x,y=_pos((i,j))
        s.flat(x,y,CELL,CELL,rng.choice(PAVING),.002)
        if (i,j) not in upper:continue
        contacts=[]
        for di,dj in ((1,0),(0,1),(-1,0),(0,-1)):
            if (i+di,j+dj) in rock:contacts.append((di,dj))
        # 靠壁石笋，离车道轴线 2.6 m 以上。
        if contacts and rng.random()<.47:
            dx,dy=rng.choice(contacts)
            t=rng.uniform(-1.25,1.25)
            a,b=x+2.88*dx-dy*t,y+2.88*dy+dx*t
            if rng.random()<.67:
                _spike(s,rng,a,b,-.07,rng.uniform(.55,1.85),rng.uniform(.18,.51),
                       rng.choice(LIMESTONE))
            for _ in range(rng.randint(2,4)):
                r=rng.uniform(.08,.37)
                s.ball(a+rng.uniform(-.36,.36),b+rng.uniform(-.36,.36),r*.43,r,rng.choice(SHALE))
        # 钟乳石从局部岩顶以上长出，高度变化区域不放置，避免悬空。
        heights=[corner(i+a,j+b)[3][2] for a,b in ((0,0),(0,1),(1,1),(1,0))]
        h=max(heights)
        if min(heights)>5.7 and h-min(heights)<1.65 and rng.random()<.37:
            a,b=rng.choice([(-1,1),(1,-1),(1,1),(-1,-1)])
            for k in range(rng.randint(1,3)):
                _spike(s,rng,x+a*rng.uniform(1.6,2.8),y+b*rng.uniform(.7,2.5),h+.12,
                       -rng.uniform(1.8,3.4),rng.uniform(.22,.64),rng.choice(WALL))
    # 天井底部水洼和磷灰色晶柱。外侧留出通道。
    for i,j in sorted(WELLS):
        x,y=_pos((i,j))
        s.cyl(x,y,.009,2.74,.01,'#59817c',solid=False,n=14)
        s.cyl(x+.24,y,.015,2.29,.01,'#3d6767',solid=False,n=14)
        for n in range(5):
            theta=pi*n/6+.2
            a,b=x+2.56*cos(theta),y+2.56*sin(theta)
            r=rng.uniform(.2,.44)
            s.ball(a,b,r*.54,r,rng.choice(WALL))
        for n in range(5):
            a,b=x+rng.uniform(1.8,2.8),y+rng.uniform(.5,1.6)
            _spike(s,rng,a,b,-.05,rng.uniform(1.4,3.2),rng.uniform(.2,.4),
                   rng.choice(('#c1d4c9','#bad2ca','#93b6ac')))
    # 中央大洞厅外围留四组石柱作为立体障碍；交错摆放不侵入贯通主轴。
    for i,j in ((-1,1),(-1,-1),(2,-2),(-2,2)):
        x,y=_pos((i,j))
        x+=rng.uniform(-.8,.8)
        y+=rng.uniform(-.8,.8)
        h=max(corner(i+a,j+b)[3][2] for a,b in ((0,0),(0,1),(1,1),(1,0)))
        s.cyl(x,y,h*.5,.91,h+.35,rng.choice(SHALE),n=8)
        for k in range(5):
            rad=1.75-.21*k
            s.cyl(x+.16*sin(k),y+.16*cos(k),k*.59+.31,rad,.68,rng.choice(LIMESTONE),n=8)
        for k in range(4):
            phi=k*pi/2
            _spike(s,rng,x+1.35*cos(phi),y+1.35*sin(phi),-.1,
                   rng.uniform(1.9,4.1),.66,rng.choice(SHALE))
    # 少量山地松覆盖岩台。以已有三角形重心为树根，不横跨洞口或天井。
    for i,j in sorted(upper):
        if rng.random()>.082 or abs(i)<2 and abs(j)<4:continue
        pts=[corner(i+a,j+b)[6] for a,b in ((0,0),(1,0),(1,1),(0,1))]
        if max(p[2] for p in pts)-min(p[2] for p in pts)>5:continue
        x,y,z=[sum(c)/4 for c in zip(*pts)]
        h=rng.uniform(2.8,6.2)
        s.cyl(x,y,z+.22*h-.6,.032*h,.52*h+1.5,'#674d39',n=7)
        for k in range(3):
            r=h*(.237-.039*k)
            bottom=z+h*(.2+.205*k)
            ring=[(x+r*cos(n*pi/4),y+r*sin(n*pi/4),bottom) for n in range(8)]
            color=('#334f42','#3b604f','#476952')[k]
            s.extra.append((color,list(reversed(ring))))
            for n in range(8):
                s.extra.append((color,[ring[n],ring[(n+1)%8],(x,y,bottom+h*.38)]))
        s.coll.append(('cyl',(x,y,z+.58*h,0,0,0),(.165*h,.165*h,.83*h),'#334f42',8))


def _entrance(s,rng,x,y,a,band):
    # 四处洞口色带。洞口外岩堆和路桩离通行中线至少三米。
    c,t=cos(a),sin(a)
    def local(u,v):
        return x+c*u-t*v,y+t*u+c*v
    for side in (-1,1):
        px,py=local(-5,side*3.77)
        s.box(px,py,.83,.44,.47,1.66,'#354441',a)
        s.box(px,py,1.33,.46,.49,.33,band,a,solid=False)
        s.box(px,py,.89,.46,.49,.099,'#efe7c6',a,solid=False)
        s.box(px,py,1.73,.56,.6,.14,'#e6dcba',a)
        for k in range(6):
            px,py=local(rng.uniform(-6,1),side*rng.uniform(7.,14.4))
            r=rng.uniform(.62,2.12)
            s.ball(px,py,r*rng.uniform(.34,.8),r,rng.choice(SHALE))
        for u in (-8,-3,2,7):
            px,py=local(u,side*2.54)
            s.flat(px,py,1.6,.15,band,.021,a)


def _trail(s):
    # 从主街北缘 y=10 到开阔前庭，地面碰撞由总图统一提供。
    s.flat(0,29,7.3,38,'#505a5b',.012)
    for sign in (-1,1):
        s.flat(3.34*sign,29,.12,38,'#eee9d4',.018)
    for y in range(12,43,6):
        s.flat(0,y, .091,2.95,'#eac86e',.018)
    for i,j,color in [(0,-7,'#efa845'),(-10,-8,'#e28c42'),(2,7,'#7dbdcb'),
                      (0,3,'#809fc6'),(-16,0,'#78b49b'),(12,-2,'#7dbdcb')]:
        x,y=_pos((i,j))
        for k in (-1,1):
            # 地面短标线，辅助区分同形分叉。
            s.flat(x+1.75*k,y,.32,1.2,color,.009)


def _route(nodes,z=.075):
    """直角弯折采用半径 3 m 的四分之一圆过渡，输入输出均为局部坐标。"""
    pts=[_pos(i) for i in nodes]
    raw=[[*pts[0],z]]
    for (x0,y0),(x,y),(x1,y1) in zip(pts,pts[1:],pts[2:]):
        ax,ay=x-x0,y-y0
        bx,by=x1-x,y1-y
        la,lb=hypot(ax,ay),hypot(bx,by)
        ax,ay,bx,by=ax/la,ay/la,bx/lb,by/lb
        if abs(ax*by-ay*bx)<.5:
            raw.append([x,y,z])
            continue
        for k in range(9):
            theta=k*pi/16
            u,v=3*(sin(theta)-1),3*(1-cos(theta))
            raw.append([round(x+ax*u+bx*v,5),round(y+ay*u+by*v,5),z])
    raw.append([*pts[-1],z])
    return raw


def build(s):
    """添加静态山体，返回可序列化、与分区原点一致的坐标和路线。"""
    rng=Random(32425)
    upper,rock,air=_layout()
    corner=_grid(rng,air)
    _slab(s,rng,upper,rock,corner)
    _details(s,rng,upper,rock,air,corner)
    _trail(s)
    entries={'south':(0,48,pi/2,'#eb9b45'),'north':(-32,240,-pi/2,'#7fa8da'),
             'west':(-204,148,0,'#8fc7b0'),'east':(228,156,pi,'#d1715d')}
    for key,val in entries.items():
        _entrance(s,rng,*val)
    # 东环经过天井西侧的避车湾，绕开井底石群和积水。
    east_dry=[(15,5),(8,5),(8,7),(9,7)]+EAST[3:]
    paths=dict(cave_spine=_route(S+N[1:]),cave_cross=_route(W+E[1:]),
               cave_west=_route(WEST+S[2:]+list(reversed(W[1:-1]))),
               cave_east=_route(E[:5]+east_dry+[(0,0)]),
               cave_flight=_route(S+N[1:],3.15))
    paths['cave_spine'][0]=[0,18,.075]
    views=[dict(label='回音峡全景',x=0,y=148,z=13,distance=470,yaw=82,pitch=42),
           dict(label='南口 · 进山',x=0,y=51,z=3.7,distance=20,yaw=90,pitch=4),
           dict(label='中央洞厅',x=4,y=152,z=5.3,distance=13,yaw=45,pitch=-8),
           dict(label='西环低洞',x=-56,y=84,z=1.25,distance=10,yaw=0,pitch=1),
           dict(label='东井 · 仰视',x=72,y=196,z=11,distance=12,yaw=90,pitch=-42)]
    return dict(spawn=[0,18,.015,90],routes=paths,route_labels=LABELS.copy(),views=views,
                portals={k:[t[0],t[1],0.] for k,t in entries.items()},
                roof_openings=[[*_pos(pt)] for pt in sorted(WELLS)],
                name='回音峡',cell_m=CELL)
