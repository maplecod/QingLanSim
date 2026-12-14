"""山地与运河。高程网格共用渲染和碰撞顶点。"""
from math import pi,sin,cos,exp,atan2,hypot,sqrt
from random import Random

def alpine(s):
    rng=Random(90477)
    # 路面纵向以六米分段，两旁网格跟随道路弯曲。所有接缝高程完全一致。
    def v(i,j):
        x=i*6
        t=(x+264)/528
        y0=(35*sin(4*pi*t)+11*sin(8*pi*t))*sin(pi*t)**2
        y=j*6+y0*(1-abs(j)/44)
        edge=min(1,(264-abs(x))/45,(264-abs(y))/40)
        g=max(0,min(1,(abs(y-y0)-8)/52))
        g=g*g*(3-2*g)
        mass=0
        for a,b,h,r in [(-122,140,128,82),(32,165,112,81),(155,104,101,69),(-160,-131,102,77),(-41,-151,144,79),(112,-130,119,73),(208,-168,52,53)]:
            mass+=h*exp(-((x-a)**2+(y-b)**2)/r**2)
        rough=8*sin(x*.057)*cos(y*.071)+6*cos(x*.088+y*.093)+4*sin(x*.29)*sin(y*.185)
        road=17*sin(pi*t)**2+2.6*sin(pi*t*4)*sin(pi*t)**2
        z=.008+road*(1-abs(j)/44)+g*max(0,mass+rough)*edge
        if abs(j)<=1:z=.008+road
        return (x,y,z)
    V={(i,j):v(i,j) for i in range(-44,45) for j in range(-44,45)}
    palettes=[['#799957','#87a45b','#749355'],['#587d50','#598356','#65895b'],['#728270','#7f8a78','#72857a'],['#989593','#918f88','#8a8986'],['#d8dcd9','#c7d2cf','#ebeee7']]
    for i in range(-44,44):
        for j in range(-44,44):
            a,b,c,d=[V[k] for k in [(i,j),(i+1,j),(i+1,j+1),(i,j+1)]]
            for tri in [(a,b,c),(c,d,a)]:
                h=sum(pt[2] for pt in tri)/3+rng.uniform(-5,5)
                col='#586263' if j in (-1,0) else rng.choice(palettes[sum(h>th for th in (15,48,83,123))])
                s.terrain.append((col,tri))
        if (i+44)%2==0:
            a,b=V[i,0],V[i+1,0]
            s.rod((a[0],a[1],a[2]+.022),(b[0],b[1],b[2]+.022),.099,'#f5e4a6',False,5)
        for side in (-1,1):
            if i%3==0:
                x,y,z=V[i,side]
                s.cyl(x,y,z+.43,.105,1.02,'#ede8d7',n=6)
                s.cyl(x,y,z+.78,.115,.16,'#d46d37',solid=False,n=6)
    for i in [-1,1]:
        s.road(i*264,0,i*300,0,w=12)
    # 封闭山体侧缘及底面，共用三角形边界。
    ring=[V[i,-44] for i in range(-44,44)]+[V[44,j] for j in range(-44,44)]+[V[i,44] for i in range(44,-44,-1)]+[V[-44,j] for j in range(44,-44,-1)]
    for a,b in zip(ring,ring[1:]+ring[:1]):
        p,q=(*a[:2],-.45),(*b[:2],-.45)
        s.terrain.extend([('#6a8447',(a,p,b)),('#6a8447',(p,q,b)),('#5c7848',((0,0,-.45),q,p))])
    planted=[]
    for i,j in rng.sample(list(V),len(V)):
        x,y,z=V[i,j]
        if abs(j)<4 or max(abs(i),abs(j))>42 or z>75 or any(hypot(x-u,y-v)<9 for u,v in planted):continue
        h=rng.uniform(6,15)
        s.tree(x,y,h,1)
        # 将树干贴到高程网格顶点，避免悬浮
        for arr in (s.parts,s.coll):
            for k in ([-1] if arr is s.parts else [-2,-1]):
                typ,pose,dims,col,n=arr[k]
                arr[k]=(typ,(*pose[:2],pose[2]+z,*pose[3:]),dims,col,n)
        for k in range(-27,0):s.extra[k]=(s.extra[k][0],[(a,b,c+z) for a,b,c in s.extra[k][1]])
        planted.append((x,y))
        if len(planted)==214:break
    top=max(V.values(),key=lambda item:item[2])
    x,y,z=top
    s.cyl(x,y,z+3,2.1,8,'#687576')
    s.cyl(x,y,z+9,.8,11,'#efeedc')
    s.cyl(x,y,z+15,.78,4,'#d86646')
    s.ball(x,y,z+18,1.2,'#f7e0b4')
    s.top=top
    s.passroad=[V[i,0] for i in range(-44,45)]

def canal(s):
    # 河槽宽110米，床底-5米；表面标高-1.8米，只表示水色，不产生浮力。
    c=s.cyl;b=s.box
    b(0,0,-5.5,110,540,1,'#344f54')
    s.flat(0,0,110,540,'#3e95aa',-1.8)
    for side in [-1,1]:
        b(side*177.5,0,-2.5,245,600,5,'#80a76a')
        b(0,side*285,-2.5,110,30,5,'#88a965')
        s.flat(side*65,0,20,540,'#b8b7aa',.01)
        s.road(side*180,-290,side*180,290,12)
        s.road(side*58,-172,side*287,-172,11)
        s.road(side*166,0,side*300,0,12)
        for y in range(-246,260,16):
            if min(abs(y),abs(y+172),abs(y-160))<15:continue
            s.tree(side*81,y,8+(y%7))
            s.tree(side*256,y,7+(y%6))
        for k in range(5):
            yy=82+33*k
            if k==2:continue
            b(side*111,yy,4,31,17,8,'#ded2b8')
            b(side*111,yy,8.29,33,19,.65,'#356471')
            for j in range(-2,3):
                b(side*111+j*5,yy-8.6,4,3.9,.2,4,'#597b84',solid=False)
        for i in range(5):
            yy=-31-i*25
            b(side*222,yy,2.7,29,16,5.4,'#e7ded0')
            b(side*222,yy,5.7,30,17,.7,'#ae674a')
        # 主跨和坡道上表面严密拼合
        A,B=60,160
        slope=atan2(9,100);L=hypot(100,9);t=.65
        x=side*(110-sin(slope)*t/2)
        b(x,0,4.5-cos(slope)*t/2,L,13,t,'#57646e',pitch=side*slope)
        for yy in [-6.2,6.2]:
            b(side*(110+.53*sin(slope)),yy,4.5+.53*cos(slope),L,.29,1.06,'#d9ddda',pitch=side*slope)
        for i in range(10):
            b(side*(65+i*10),0,9-(5+i*10)*.09+.024,4,.19,.016,'#ffdb88',pitch=side*slope,solid=False)
        for xx in [77,100,128]:
            z=9-(xx-60)*.09-.64
            b(side*xx,0,z/2,2.3,10,z,'#9eaaa7')
        # 斜拉桥，门型塔及拉索
        for k in [-1,1]:
            xx,yy=side*42,k*7
            b(xx,yy,22,3.8,2.4,54,'#e8dec9')
            b(xx,yy,46,4.1,2.7,3,'#df6542',solid=False)
            b(0,k*6.25,9.56,120,.3,1.12,'#daece7')
            for j in range(1,7):
                for p in [-1,1]:
                    u=42+p*j*6.6
                    s.rod((xx,yy,39+j*1.3),(side*u,yy,9-max(u-60,0)*.09),.112,'#f6eddc',True,7)
        b(side*42,0,42.5,3.3,14,2.1,'#ede7d7')
    b(0,0,8.6,120,13,.8,'#57646e')
    for xx in range(-55,60,10):s.flat(xx,0,4,.19,'#ffdb88',9.025)
    b(0,-172,-.38,110,11,.76,'#5a6669')
    for y in [-177.4,-166.6]:b(0,y,.52,110,.3,1.04,'#f4e5c8')
    for x in [-28,0,28]:b(x,-172,-2.75,1.6,9,4.5,'#9b978f')
    # 北码头、港灯和静态游艇
    for j in range(4):
        y=84+j*45
        b(39,y,-.24,33,4,.52,'#ae8061')
        for x in (25,38,50):c(x,y,-2.4,.46,5.2,'#61503d')
        b(31,y+7,-1.39,13,4.7,1.16,'#e2e6df')
        b(30,y+7,-.35,6,3.6,1.3,'#427487')
        c(30,y+7,4.33,.115,9.9,'#eae6d9')
    for i in range(8):
        c(-67,163,2+i*4,5.5-.32*i,4,'#f5f0e4' if i%2==0 else '#c84f38',n=24)
    c(-67,163,32.45,5,.9,'#334862',n=24)
    c(-67,163,35,2.58,4.2,'#eab143',n=20)
    c(-67,163,37.6,3.8,1.1,'#364d5a',n=20)
    s.pad(-123,-93,10)
    for j in (-1,1):
        for i in range(3):
            x=j*(202+i*21)
            b(x,158,1.3,7,97,2.6,'#445c6a')
            for l in range(8):b(x,117+12*l,2.76,6.8,11,.42,'#316680',pitch=.22,solid=False)
