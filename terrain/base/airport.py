"""青岚通用机场。以下为本区局部坐标，长度单位为米。

09/27 跑道长 1100、宽 42，中心 (0, 0)，两条平行滑行道 y=±84。
停机坪 (-445, -158)、(-380, -158) 为地面 H 标记，可在其上方放置飞行器。
3 号开放机库 (145, -216) 向北开门，可从 (145, -156) 沿中线进入。
所有标线、灯片与铺地仅作视觉层。地面接触由主场景的地板提供。
"""
from math import sin, cos, pi, atan2, hypot


def airport(s):
    """机场、航站区、维修区和陆侧接驳区。"""
    white, chalk = '#F5F7F2', '#DDE5E5'
    steel, dark, ink = '#657781', '#37495A', '#253745'
    glass, blue, marine = '#3B7188', '#327CAD', '#115677'
    ocean, mint = '#0B8897', '#77C6CA'
    yellow, orange, red = '#FFD04A', '#E98333', '#CB483B'
    pad, asphalt, shoulder = '#A5AEB0', '#424D56', '#637076'
    b, c = s.box, s.cyl

    def trim(x, y, z, dx, dy, dz, col, yaw=0, pitch=0, roll=0):
        b(x, y, z, dx, dy, dz, col, yaw=yaw, pitch=pitch, roll=roll,
          solid=False)

    def paint(x, y, dx, dy, col=white, top=.046, yaw=0):
        trim(x, y, top-.002, dx, dy, .004, col, yaw=yaw)

    def line(x, y, u, v, w, col, top=.047):
        paint((x+u)*.5, (y+v)*.5, hypot(u-x, v-y), w, col, top,
              atan2(v-y, u-x))

    def hoop(x, y, r, w, col, top=.047, steps=32):
        for j in range(steps):
            a = 2*pi*j/steps
            paint(x+r*cos(a), y+r*sin(a), 2*pi*r/steps+.03, w, col,
                  top+.001*(j % 2), a+pi/2)

    def disk(x, y, z, r, h, col, n=16):
        c(x, y, z, r, h, col, solid=False, n=n)

    # 一划一块的跑道数字。面朝东向时，左侧数字在北面。
    def number(x, y, char, direction, scale=1, col=white, level=.045):
        strokes = {
            '0': 'abcdef', '1': 'bc', '2': 'abdeg', '3': 'abcdg',
            '4': 'bcfg', '5': 'acdfg', '6': 'acdefg', '7': 'abc',
            '8': 'abcdefg', '9': 'abcdfg'
        }
        for k, (u, v, du, dv) in zip(
                'abcdefg', [(7.3, 0, 1.4, 6.8), (3.65, -2.7, 5.9, 1.4),
                            (-3.65, -2.7, 5.9, 1.4), (-7.3, 0, 1.4, 6.8),
                            (-3.65, 2.7, 5.9, 1.4), (3.65, 2.7, 5.9, 1.4),
                            (0, 0, 1.4, 6.8)]):
            if k in strokes[char]:
                paint(x+direction*u*scale, y+direction*v*scale,
                      du*scale, dv*scale, col, level)

    # 两个停机坪底板及混凝土板缝，保留专门的接驳道路。
    for side in (1, -1):
        y = side*140
        paint(0, y, 1066, 102, '#8A9599', .010)
        paint(0, y, 1056, 98, pad, .013)
        for x in range(-520, 521, 12):
            paint(x, y, .045, 97.8, '#818E93', .016)
        for j in range(8):
            paint(0, side*(97+j*12), 1055, .045, '#818E93', .017)
        # 平行滑行道、五处垂直联络道与两条快速脱离道。
        y = side*84
        paint(0, y, 1050, 26, shoulder, .018)
        paint(0, y, 1044, 21, '#525D68', .020)
        for x in (-510, -278, 0, 278, 510):
            paint(x, side*58, 22, 82, shoulder, .021)
            paint(x, side*58, 18, 83, '#525D68', .022)
            for sy in (1, -1):
                for sx in (1, -1):
                    paint(x+sx*8.2, side*(49+sy*25.5), 19, 9, '#525D68',
                          .0224+.0003*sy, atan2(sx*sy*side, 1))
            # 等待线和中线。标记在主跑道边线外终止。
            paint(x, side*54, .29, 60, yellow, .037)
            for k in (-1, 1):
                paint(x, side*(44+k*.35), 17, .23, yellow, .039)
                for j in range(-5, 6):
                    paint(x+1.53*j, side*(45.7+k*.32), .94, .22, yellow, .039)
        for sx in (-1, 1):
            line(98*sx, 15*side, 198*sx, 85*side, 18, '#525D68', .025)
            line(111*sx, 24.1*side, 197*sx, 84.3*side, .32, yellow, .039)
        paint(0, y, 1020, .32, yellow, .040)
        # 联络道之间的蓝色小型滑行灯。
        for k in range(-500, 501, 25):
            if min(abs(k-t) for t in (-510,-278,-198,0,198,278,510)) > 14:
                disk(k, side*74.2, .043, .21, .025, '#4CBBEB', 8)
        for j in range(-15,16):
            x = 33*j
            paint(x, side*95.6, 13, .18, yellow, .032)
            paint(x, side*96.1, 13, .18, yellow, .032)
        # 短边 H 形引导停止位，服务道路在机位后方。
        for k in range(-10,11):
            x = 45*k
            if side < 0 and x < -310:
                continue
            paint(x, side*115, .24, 62, yellow, .041)
            for j in (0, 1, 2):
                paint(x, side*(144-j*3.7), 5.5-j, .28, yellow, .042)
            paint(x+21, side*132, .22, 52, white, .037)
            paint(x+17, side*158, 8, .24, white, .038)
        paint(0, side*164, 1034, 9, '#7A868E', .026)
        for k in range(-51,52):
            paint(k*10, side*164, 4.5, .16, white, .036)
        for x in (-462, -237, 236, 462):
            for j in range(-3,4):
                paint(x+j*1.1, side*164, .53, 7.4, white, .035)
    # 跑道白色边线，入口内移标线、接地区和瞄准点。
    paint(0,0,1112,51,shoulder,.027)
    paint(0,0,1100,42,asphalt,.032)
    for side, digits in ((1, '09'), (-1, '27')):
        start_x = -side*550
        paint(0, side*20.25, 1098, .52, white, .043)
        paint(start_x+side*1.5, 0, 1.35, 40, white, .043)
        for i in range(6):
            for row in (-1, 1):
                paint(start_x+side*18, row*(2.7+3.03*i), 26, 1.56, white, .043)
        for j, digit in enumerate(digits):
            number(start_x+side*49, side*(4.8-9.6*j), digit, side)
        for cross in (-1,1):
            for offset,count in ((106,3),(179,2),(333,1),(419,1)):
                for i in range(count):
                    paint(start_x+side*offset, cross*(10+2.45*i),23,1.45,white,.043)
            paint(start_x+side*256, cross*11, 38, 5, white, .043)
            for j in range(4):
                disk(start_x+side*.45, cross*(8+3.45*j), .039, .25, .014,
                     '#53D39F', 8)
        for j in range(-27,28):
            disk(j*20,side*21.6,.044,.25,.022,white if abs(j)<21 else yellow,8)
    for j in range(-16,17):
        paint(29*j, 0, 15, .58, white, .044)

    # 低位引导牌与风向袋，布置在跑道净空带以外。
    for x in (-490,-259,20,299,488):
        for side in (1,-1):
            y = 51*side
            b(x,y,.59,4,.42,1.18,ink)
            trim(x-1.2,y,.68,1.3,.45,.74,red)
            trim(x+.65,y,.68,2.28,.45,.74,yellow)
            trim(x+.56,y,.68,1.46,.47,.12,ink)
            for u in (-1,1):
                trim(x+1.16,y,.68+u*.107,.46,.47,.093,ink,pitch=u*.53)
    for x,y in ((-407,55),(405,-55)):
        c(x,y,3.35,.115,6.7,white)
        disk(x,y,.1,.76,.2,steel)
        for j in range(6):
            trim(x,y,1+j*.92,.212,.212,.36,red)
            # 分段锥形风向袋沿横向伸出，颜色交替。
            c(x+.32+j*.61,y,6.57-j*.12,.57-j*.066,.64,
              orange if j%2==0 else white,pitch=pi/2+.195,solid=False)
        hoop(x,y,4.4,.17,white)


    def jet(x,y,sign,accent):
        # 小型民航客机。客舱、主翼、发动机、尾翼和机轮均有实体。
        # 机头朝向由 sign 决定，机身轴线沿 Y。
        def py(v):
            return y+sign*v
        c(x,y,3.36,1.64,20,white,roll=pi/2,n=20)
        for j,(r,h) in enumerate(((1.61,1.7),(1.45,1.4),(1.16,1.34),
                                   (.78,1.12),(.46,.76))):
            offset = (10.78,12.25,13.55,14.73,15.59)[j]
            c(x,py(offset),3.36-j*.095,r,h,white,roll=pi/2,n=16)
        for j in range(5):
            c(x,py(-10.52-j*1.05),3.46+j*.19,1.51-j*.258,1.12,
              white,roll=pi/2,solid=False,n=16)
        b(x,py(-12.65),3.8,1.9,5.34,1.92,white,solid=False)
        # 机尾用一个倾斜的实体垂直翼补足锥段的主体包络。
        b(x,py(-13),6.0,.48,3.9,6.5,accent,roll=sign*.33)
        trim(x,py(-13.82),8.63,.505,3.43,.46,white,roll=sign*.33)
        for k in (-1,1):
            b(x+k*8.26,py(-1.98),2.95,15.1,3.79,.49,chalk,yaw=-k*sign*.31)
            trim(x+k*8.36,py(-3.39),3.22,14.3,.72,.09,steel,yaw=-k*sign*.31)
            b(x+k*15.37,py(-4.28),3.59,.22,2.75,1.72,accent,
              yaw=-k*sign*.31,pitch=k*.19)
            b(x+k*3.25,py(-12.97),4.32,6.52,1.77,.27,chalk,yaw=-k*sign*.4)
            c(x+k*5.42,py(.21),1.97,1.04,3.93,accent,roll=pi/2,n=14)
            for j in (-1,1):
                c(x+k*5.42,py(.21+j*1.99),1.97,.88,.15,ink,roll=pi/2,
                  solid=False,n=14)
                c(x+k*5.42,py(.21+j*2.08),1.97,.25,.07,steel,roll=pi/2,
                  solid=False)
            trim(x+k*5.42,py(-.1),2.77,.39,3.3,.85,steel)
            trim(x+k*1.602,y,3.1,.088,19.93,.3,accent)
            for i in range(-13,14):
                trim(x+k*1.617,py(.685*i),3.7,.054,.378,.36,ink)
            trim(x+k*1.632,py(9.36),3.48,.08,.89,1.28,steel)
            trim(x+k*.73,py(13.73),3.95,.83,1.11,.26,glass,
                 yaw=k*sign*.47,roll=-sign*.22)
        for k,dy in ((-1,-2.7),(1,-2.7),(0,10.7)):
            c(x+k*2.93,py(dy),1.51,.20,2.72,steel)
            c(x+k*2.93,py(dy),.53,.53,.96,ink,pitch=pi/2,n=12)
            for v in (-.49,.49):
                c(x+k*2.93+v,py(dy),.53,.21,.05,steel,pitch=pi/2,solid=False)
    for x,y,sgn,col in ((-90,131,1,ocean),(45,131,1,orange),(315,131,1,blue),
                        (-225,-132,-1,ocean),(270,-132,-1,red)):
        jet(x,y,sgn,col)

    def hangar(x,w,accent,idx):
        # 满高开放式机库，机库内部为空。南墙与两侧墙支承分段拱形屋顶。
        y=-216
        paint(x,y,w+2.2,58,'#89979E',.023)
        paint(x,y,w-1.6,55,'#B6C3C4',.027)
        b(x,-243.6,6.46,w,.8,12.92,chalk)
        for k in (-1,1):
            b(x+k*(w/2-.44),y,6.46,.88,56,12.92,chalk)
            trim(x+k*(w/2-.44),y,1.4,.94,56,2.8,accent)
            trim(x+k*(w/2-.44),y,9.7,.94,56,1.66,glass)
            for i in range(12):
                trim(x+k*(w/2-.44),-242+i*4.72,6.4,1.12,.21,12.8,steel)
            b(x+k*(w*.5-4.29),-188.6,6.4,7.7,1.2,12.8,accent)
            for j in range(5):
                trim(x+k*(w*.5-1.3-j*1.24),-187.93,6.35,.29,.2,12.7,steel)
            for j in range(6):
                trim(x+k*(w*.5-8.06),-187.90,.55+j*.62,.43,.22,.53,
                     yellow if j%2 else ink)
            for v in range(11):
                paint(x+k*(w/2-6.5),-191.5-4.72*v,4.03,.33,yellow,.052,.64*k)
            trim(x+k*.24*w,-243.12,7.22,.33,.19,11.54,steel)
            for l in range(3):
                trim(x+k*.24*w,-242.64,12.37-l*3,.27,.22,.42,white)
        b(x,-188.65,12.03,w,1.3,1.72,accent)
        trim(x,-187.96,12.42,w,.13,.25,white)
        trim(x,-187.95,11.64,w,.12,.21,ink)
        # 屋顶各面和碰撞体倾角一致，避免无人机落到透明盒上。
        n=10
        for j in range(n):
            u,v=-1+2*j/n,-1+2*(j+1)/n
            za,zb=12.88+4.4*(1-u*u),12.88+4.4*(1-v*v)
            pitch=-atan2(zb-za,w/n)
            span=hypot(w/n,zb-za)
            px=x+(u+v)*w/4
            z=(za+zb)/2
            b(px,y,z,span+.025,57,.54,'#D2DEDD',pitch=pitch)
            for fy in (-237,-222,-207,-192):
                trim(px,fy,z+.31,span+.015,.19,.18,steel,pitch=pitch)
            if j in (2,6):
                for fy in (-231,-216,-201):
                    trim(px,fy,z+.291,span*.72,7.7,.088,glass,pitch=pitch)
            h=min(za,zb)-12.8
            if h>.05:
                trim(px,-243.6,12.8+h/2,w/n,.8,h,chalk)
                trim(px,-188.68,12.8+h/2,w/n,1.24,h,accent)
        # 背墙上沿补齐中部高度，入口净高为 11.17 米。
        b(x,-243.6,14.04,w*.64,.78,2.28,chalk)
        b(x,-188.68,14.04,w*.64,1.17,2.28,accent)
        paint(x,-205,.22,64,yellow,.054)
        paint(x,-222,9.75,.30,yellow,.056)
        for j in range(6):
            paint(x-11+4.4*j,-186.1,2.86,.41,white,.044)
        number(x+11.5,-196.3,str(idx),1,.42,white,.055)
        # 机库深处放置低矮的货箱，中央保留贯通空间。
        for k in (-1,1):
            for j in range(3):
                xx = x+k*(w*.5-6.5-4.87*j)
                h = 2.7 if (j+idx)%2 else 4.1
                b(xx,-236.2,h/2,4.28,5.72,h,'#BA9269')
                for dx in (-1.11,1.11):
                    trim(xx+dx,-236.2,h/2,.15,5.77,h+.05,dark)

    for i,(x,w,accent) in enumerate(((-228,84,blue),(22,80,steel),(145,94,ocean),
                                     (270,84,orange),(415,102,blue)),1):
        hangar(x,w,accent,i)

    # 直升机坪与外围人员通道。平台中心留给主引擎的 H 标线。
    for px in (-445,-380):
        paint(px,-158,55,55,'#5F727A',.032)
        paint(px,-158,51,51,'#657C7B',.034)
        hoop(px,-158,19.4,.34,white,.052,48)
        for j in range(12):
            a=j*pi/6
            disk(px+21*cos(a),-158+21*sin(a),.058,.27,.022,yellow,8)
        s.pad(px,-158,r=13,z=.040)
        paint(px,-117,.39,29,yellow,.044)
    for px in (-504,-160):
        paint(px,-190,9,134,'#70808B',.021)
        for j in range(13):
            paint(px,-127-j*10,.19,4,white,.044)


    # 客运主楼。中间为有弧形天窗的出发大厅，两翼为登机区。
    paint(0,198,292,51,'#A8AFAE',.018)
    b(0,196,6.12,264,38,12.24,glass)
    for y in (177,215):
        q=1 if y>200 else -1
        for j in range(67):
            x=-131.7+j*3.99
            trim(x,y+q*.08,6,.24,.39,11.94,chalk)
            if j%3==0:
                trim(x,y+q*.32,6.12,.52,.79,12.24,white)
        for z in (1.17,3.45,5.69,8.61,10.78):
            trim(0,y+q*.18,z,264,.36,.105,steel)
        trim(0,y+q*.12,.44,264,.47,.88,steel)
        trim(0,y+q*.46,5.81,266,1.12,.44,chalk)
        trim(0,y+q*.32,11.68,266,1.12,.88,ocean)
        for k in (-1,1):
            for i in range(4):
                trim(k*(38+25*i),y+q*.27,2.73,8.2,.56,5.46,marine)
                for a in (-1,0,1):
                    trim(k*(38+25*i)+a*2.34,y+q*.56,2.49,.10,.06,4.98,mint)
    for sign in (-1,1):
        for y in (177.5,214.5):
            trim(sign*132.2,y,6.2,.57,.85,12.4,white)
        for j in range(10):
            trim(sign*132.1,178+j*4,6.1,.27,.21,12.2,white)
        x=sign*83
        b(x,196,12.56,105.6,42,.73,chalk)
        trim(x,196,12.972,101,38,.10,'#BECAD0')
        for i in range(11):
            trim(x-50+10*i,196,13.06,.28,41,.21,white)
        # 光伏阵列、空调外机和风扇。
        for k in range(6):
            for j in range(4):
                trim(x-39+k*13.5,182+j*5.38,13.59,12.63,4.59,.155,
                     '#3D617E',roll=.17)
                for h in (-3.11,0,3.11):
                    trim(x-39+k*13.5+h,182+j*5.38,13.68,.057,4.62,.055,
                         steel,roll=.17)
        for i in range(3):
            ax=x+24*i-28
            b(ax,208,14.03,12.9,6,2.06,steel)
            for j in (-1,1):
                disk(ax+j*3,208,15.16,2.042,.23,dark)
                disk(ax+j*3,208,15.31,.51,.21,chalk)
                for k in range(3):
                    trim(ax+j*3,208,15.30,3.7,.2,.055,steel,yaw=k*pi/3)
    # 中央圆拱用多面近似，雨棚保持足够的车辆净空。
    b(0,196,14.87,63,38,5.26,marine)
    for y in (176.9,215.1):
        for j in range(17):
            trim(-30+j*3.75,y,14.88,.26,.42,5.76,white)
    for j in range(12):
        x0=-34+j*68/12
        x1=x0+68/12
        z0=17.43+5.38*(1-(x0/34)**2)
        z1=17.43+5.38*(1-(x1/34)**2)
        xx,zz=(x0+x1)/2,(z0+z1)/2
        theta=-atan2(z1-z0,x1-x0)
        span=hypot(x1-x0,z1-z0)
        b(xx,196,zz,span+.015,42,.53,glass if 2<=j<=9 else white,pitch=theta)
        for i in range(10):
            trim(xx,175+i*4.66,zz+.33,span+.02,.35,.21,white,pitch=theta)
        trim(x0,196,z0+.38,.13,42,.125,chalk)
        h=min(z0,z1)-17.29
        for y in (177.12,214.88):
            trim(xx,y,17.29+h*.5,68/12,.22,h,marine)
    b(0,220,5.94,229,11.17,.48,white)
    for j in range(-9,10):
        c(j*12,224.7,2.89,.22,5.78,steel)
        trim(j*12,224.7,5.37,.53,.53,.7,orange)
    trim(0,225.64,5.97,228,.2,.24,orange)
    for j in range(-5,6):
        paint(20*j,219.4,13.12,2.52,'#C3C4BC',.021)
        paint(20*j,217.93,15.67,.16,yellow,.025)
    # 五座廊桥，下部保留穿越空间。桥头在飞机停靠线之后。
    for j,x in enumerate((-90,-45,0,45,90),1):
        b(x,167.7,4.88,4.5,18.7,3.22,glass)
        trim(x,167.7,6.55,4.85,18.85,.22,white)
        trim(x,167.7,3.37,4.68,18.85,.41,steel)
        for k in range(7):
            trim(x,160+k*2.71,4.86,4.59,.18,3.05,white)
        b(x,156.44,4.91,5.87,4.04,3.67,steel)
        trim(x,154.39,4.85,4.66,.31,2.52,ink)
        trim(x,156.2,6.78,6.09,4.52,.25,orange)
        c(x,156.86,1.64,.56,3.28,ink)
        for k in (-1,1):
            c(x+k*.75,156.2,.51,.51,.47,ink,pitch=pi/2,solid=False)
        number(x+10,149,str(j),1,.47,white,.055)

    # 塔台、环形外平台、全景玻璃层、雷达罩及信标。
    tx,ty=-224,197
    paint(tx,ty,56,48,'#9BA4A5',.021)
    b(tx,ty,3.86,29,25,7.72,steel)
    for j in (-1,1):
        trim(tx,ty+j*12.55,5.4,27,.16,2.6,glass)
        for i in range(8):
            trim(tx-12.6+i*3.6,ty+j*12.64,5.39,.2,.14,2.7,white)
    for z,r,h,col,n in ((8.14,10.2,1.12,chalk,12),(23.2,6.75,29.75,chalk,12),
                        (38.9,8.15,2.14,steel,12),(40.64,10.1,1.58,dark,12),
                        (41.74,12.22,.71,white,16),(44.36,9.88,4.73,glass,12),
                        (46.87,11.06,.68,chalk,12),(47.55,8.4,.89,steel,12),
                        (48.87,4.6,1.82,marine,16),(54.31,.22,8.95,orange,8)):
        c(tx,ty,z,r,h,col,n=n)
    for j in range(12):
        a=2*pi*j/12
        for z,r,h,w,col in ((22.66,6.67,29.14,.68,steel),
                            (44.32,9.86,4.75,.35,chalk),
                            (42.79,12.1,1.5,.15,steel)):
            trim(tx+r*cos(a),ty+r*sin(a),z,.21,w,h,col,yaw=a)
    for i in range(7):
        disk(tx,ty,11+i*4.25,6.79,.19,steel,12)
    disk(tx,ty,36.6,6.86,1.43,orange,12)
    for z in (43.51,43.03):
        for j in range(12):
            a=pi*(j+.5)/6
            trim(tx+11.68*cos(a),ty+11.68*sin(a),z,6.27,.19,.102,
                 steel,yaw=a+pi/2)
    s.ball(tx+5.74,ty+2.14,50.09,2.17,white)
    s.ball(tx,ty,58.79,.44,red,solid=False)


    # 北端旅客接驳环及南端维修道路，以两侧端点接入环城公路。
    s.road(-572,240,572,240,w=12)
    s.road(-572,-257,572,-257,w=10)
    for x in (-157,157):
        s.road(x,230,x,292,w=10)
    for x in (-328,344):
        s.road(x,-292,x,-128,w=8)
    s.road(-157,230,157,230,w=7)
    for x in (-572,572):
        # 道路以外的实体止于区内，交叉口由主路系统统一处理。
        for y in (-257,240):
            sign=1 if x<0 else -1
            for j in range(4):
                paint(x+sign*(19+j*1.05),y,.51,8.3,white,.056)
    for x in (-311,-491,216,408,493):
        s.road(x,171,x,238,w=8)
    for x in (-113,113,-31,31):
        for j in range(5):
            paint(x+j*1.07,231,.46,6.48,white,.055)
    # 地勤中心与北侧停车区。接驳路、车位线和隔离墩不越过入口。
    def car(x,y,col,yaw=0):
        def local(u,v):
            return x+u*cos(yaw)-v*sin(yaw),y+u*sin(yaw)+v*cos(yaw)
        b(x,y,.703,4.66,1.92,1.25,col,yaw=yaw)
        trim(*local(-.22,0),1.392,2.85,1.75,.62,ink,yaw=yaw)
        trim(*local(-.28,0),1.715,2.3,1.8,.122,col,yaw=yaw)
        for k in (-1,1):
            for u in (-1.48,1.48):
                c(*local(u,.939*k),.37,.37,.23,ink,yaw=yaw,roll=pi/2,solid=False,n=10)
                c(*local(u,1.066*k),.37,.16,.034,chalk,yaw=yaw,roll=pi/2,solid=False,n=8)
            trim(*local(2.34,.66*k),.91,.08,.34,.24,white,yaw=yaw)
            trim(*local(-2.34,.66*k),.88,.08,.37,.22,red,yaw=yaw)
            trim(*local(-.23,.88*k),1.44,.17,.08,.51,col,yaw=yaw)

    def shuttle(x,y,col):
        b(x,y,1.79,11.83,2.70,3.21,col)
        trim(x,y,2.14,11.91,2.76,1.3,glass)
        trim(x,y,3.39,11.98,2.76,.19,white)
        trim(x,y,1.39,11.97,2.75,.19,white)
        for i in range(8):
            trim(x-5.27+i*1.52,y,2.14,.095,2.79,1.36,ink)
        trim(x+4.47,y,.94,1.39,2.79,1.37,ink)
        for k in (-1,1):
            for u in (-3.92,3.58):
                c(x+u,y+k*1.33,.55,.55,.27,ink,roll=pi/2,solid=False)
                c(x+u,y+k*1.48,.55,.23,.058,steel,roll=pi/2,solid=False)
        trim(x-1.32,y,3.66,3.3,2.21,.44,chalk)

    def tug(x,y,col):
        b(x,y,.99,4.3,2.23,1.65,col)
        trim(x+1.01,y,2.12,1.55,2.14,1.21,glass)
        trim(x+1.01,y,2.77,1.73,2.26,.19,white)
        disk(x+.95,y,3.04,.18,.38,orange)
        for dx in (-1.34,1.34):
            c(x+dx,y,.48,.48,2.33,ink,roll=pi/2,solid=False)
        for i in range(3):
            xx=x-4.42-4.25*i
            b(xx,y,.88,3.44,2.17,1.37,steel)
            trim(xx+1.94,y,.43,1.05,.24,.12,ink)
            for k in (-1,1):
                c(xx+k*1.15,y,.30,.30,2.28,dark,roll=pi/2,solid=False)
                trim(xx+k*.88,y,1.77,1.59,1.94,.74,
                     (orange,blue,chalk)[(i+(k+1)//2)%3])
    paint(312,209,194,10,steel,.021)
    paint(-401,209,180,10,steel,.021)
    for f,x in enumerate((257,335,-369,-440)):
        paint(x,209,64,42,'#74828A',.025)
        for j in range(21):
            for k in (-1,1):
                paint(x-30+3*j,209+13.6*k,.118,6.45,white,.042)
            if j<20:
                for k in (-1,1):
                    if (j*7+5*f+3*k)%11<=4:
                        car(x-28.5+j*3,209+13.6*k,
                            (blue,red,chalk,marine,steel,white,orange,ink)[(f+j+k)%8],
                            k*pi/2)
        for m in range(-3,4):
            paint(x+8*m,209,3.95,.14,white,.043)
        for k in (-1,1):
            paint(x+31.13*k,220,1.65,7.71,'#9DAD82',.033)
            s.tree(x+31.13*k,220,6.0,0)
    for x,y,col in ((-77,218,ocean),(54,218.4,yellow),(85,218,blue),
                    (188,198,orange),(-183,209,ocean),(189,205,blue)):
        shuttle(x,y,col)
    for x,y,col in ((-66,145,yellow),(75,142,white),(299,148,orange),
                    (-190,-145,white),(-122,-159,orange),(310,-150,yellow)):
        tug(x,y,col)
    for x,y in ((-420,131),(-376,131),(410,131),(450,131),
                (-67,-131),(23,-131),(454,-131)):
        # 无动力行李架与带防雨篷的货物堆。
        for j in (-1,0,1):
            xx=x+j*5.63
            h=2.35 if j else 3.86
            b(xx,y,h/2,4.92,6.7,h,'#C19870')
            trim(xx,y,h+.07,4.97,6.78,.18,marine if j else orange)
            for k in (-1,1):
                trim(xx+k*1.34,y,h*.5,.12,6.81,h+.28,dark)

    def station(x,y,w,h,col):
        b(x,y,h/2,w,31,h,chalk)
        b(x,y,h+.27,w+1.62,32.82,.55,col)
        for j in (-1,1):
            trim(x,y+j*15.52,h*.71,w+.11,.25,1.91,glass)
            trim(x,y+j*15.6,1.31,w+.22,.36,2.62,steel)
            for i in range(6):
                trim(x+(i-2.5)*w/6,y+j*15.77,h*.5,.38,.23,h,col)
        for i in range(4):
            xx=x+(i-1.5)*w/4.6
            sign=-1 if y>0 else 1
            trim(xx,y+sign*15.89,2.38,w/5.7,.31,4.76,ink)
            for j in range(5):
                trim(xx,y+sign*16.09,.54+.92*j,w/6,.16,.8,steel)
            trim(xx,y+sign*16.25,4.96,w/5,.18,.28,yellow)
            trim(xx,y,h+.59,2.42,28,.13,glass)

    station(-417,-218,129,8.78,red)
    station(-113,-218,69,9.7,steel)
    station(450,207,54,8.5,marine)
    station(-271,209,42,7.76,blue)
    # 靠近航站楼及机场边界的高杆照明。灯杆有物理体，灯片为装饰。
    for x in (-508,-362,-207,-135,86,207,359,509):
        for side in (-1,1):
            y=side*173
            c(x,y,8.78,.24,17.56,steel)
            disk(x,y,.43,.61,.86,ink)
            b(x,y,17.6,4.8,.83,.56,dark)
            for k in range(4):
                trim(x+(k-1.5)*1.09,y-side*.39,17.37,.94,.52,.49,
                     '#FFF0BF',roll=side*.38)
    # 小型气象观测塔，远看可与主塔台区分。
    x,y=-520,205
    c(x,y,9.5,6.35,19,white,n=16)
    disk(x,y,12,6.42,2.9,orange,16)
    c(x,y,19.51,8.18,1.02,steel,n=16)
    s.ball(x,y,27.95,8.04,chalk)
    for i in range(8):
        u=i*pi/4
        trim(x+6*cos(u),y+6*sin(u),9.5,.47,.47,19,steel)
    for x in (-150,-107,-65,-22,22,65,107,150):
        s.tree(x,255,6.7 if abs(x)>80 else 8.6,0)

