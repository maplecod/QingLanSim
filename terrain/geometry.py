"""青岚场景建模工具。几何单位为米，Z 向上，角度为弧度。仅依赖标准库。"""
from math import sin,cos,pi,hypot,atan2,sqrt
from random import Random
from functools import lru_cache

def mat(yaw,pitch,roll):
    a,b=cos(yaw),sin(yaw)
    c,d=cos(pitch),sin(pitch)
    e,f=cos(roll),sin(roll)
    return ((a*c,a*d*f-b*e,a*d*e+b*f),(b*c,b*d*f+a*e,b*d*e-a*f),(-d,c*f,c*e))

def norm(a,b,c):
    x,y,z=[b[i]-a[i] for i in range(3)]
    p,q,r=[c[i]-a[i] for i in range(3)]
    u,v,w=y*r-z*q,z*p-x*r,x*q-y*p
    t=sqrt(u*u+v*v+w*w)
    if t<1e-11: raise ValueError((a,b,c))
    return u/t,v/t,w/t

@lru_cache(None)
def primitive(typ,n):
    if typ=='box':
        v=[(x*.5,y*.5,z*.5) for z in (-1,1) for x,y in [(-1,-1),(1,-1),(1,1),(-1,1)]]
        f=[(0,3,2,1),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)]
    elif typ=='cyl':
        v=[(cos(2*pi*i/n),sin(2*pi*i/n),z) for z in (-.5,.5) for i in range(n)]
        f=[tuple(reversed(range(n))),tuple(range(n,2*n))]
        f.extend((i,(i+1)%n,(i+1)%n+n,i+n) for i in range(n))
    else:
        # 低多边形球体，上下截面错开，避免尖瘦三角片。
        v=[(0,0,1)]+[(cos(i*pi/5)*2/sqrt(5),sin(i*pi/5)*2/sqrt(5),(-1)**i/sqrt(5)) for i in range(10)]+[(0,0,-1)]
        f=[]
        for i in range(0,10,2):
            a,b,c,d=[(i+j)%10+1 for j in range(4)]
            f.extend([(0,a,c),(a,b,c),(c,b,d),(11,d,b)])
    return v,f

class Scene:
    def __init__(self,name,ox,oy,w=600,h=600,seed=3507):
        self.name=name
        self.ox,self.oy,self.w,self.h=ox,oy,w,h
        self.parts=[];self.coll=[];self.extra=[];self.terrain=[]
        self.rng=Random(seed+ox*11+oy*23)
    def _add(self,typ,x,y,z,dims,color,yaw,pitch,roll,solid,n=0):
        assert min(dims)>0,(typ,dims)
        assert len(color)==7 and color[0]=='#',color
        part=(typ,(x,y,z,roll,pitch,yaw),dims,color.lower(),n)
        self.parts.append(part)
        if solid:self.coll.append(part)
    def box(self,x,y,z,dx,dy,dz,color,yaw=0,pitch=0,roll=0,solid=True):
        self._add('box',x,y,z,(dx,dy,dz),color,yaw,pitch,roll,solid)
    def cyl(self,x,y,z,r,h,color,yaw=0,pitch=0,roll=0,solid=True,n=12):
        self._add('cyl',x,y,z,(r,r,h),color,yaw,pitch,roll,solid,max(3,int(n)))
    def ball(self,x,y,z,r,color,solid=True):
        self._add('ball',x,y,z,(r,r,r),color,0,0,0,solid)
    def rod(self,a,b,r,color,solid=True,n=8):
        x,y,z=[b[i]-a[i] for i in range(3)]
        self.cyl(*[(a[i]+b[i])/2 for i in range(3)],r,sqrt(x*x+y*y+z*z),color,atan2(y,x),atan2(hypot(x,y),z),0,solid,n)
    def flat(self,x,y,w,h,col,z=.012,yaw=0):
        self.box(x,y,z-.003,w,h,.006,col,yaw,solid=False)
    def road(self,x1,y1,x2,y2,w=8):
        dx,dy=x2-x1,y2-y1
        length=hypot(dx,dy)
        if length<.01:return
        a=atan2(dy,dx)
        self.flat((x1+x2)/2,(y1+y2)/2,length+max(w,7.2),w,'#656e72',.023,a)
        for i in range(4,int(length-2),9):
            self.flat(x1+dx*i/length,y1+dy*i/length,3,.13,'#eaddac',.028,a)
    def tree(self,x,y,h=9,kind=0):
        r=self.rng
        self.cyl(x,y,h*.27,h*.026,h*.54,'#735645',n=7)
        if kind==1:
            col=r.choice(['#2c614d','#29594a','#396956','#446d54'])
            for i in range(3):
                z=h*(.23+.21*i)
                radius=h*(.197-.039*i)
                ring=[(x+radius*cos(pi*k/4),y+radius*sin(pi*k/4),z) for k in range(8)]
                self.extra.append((col,list(reversed(ring))))
                for j in range(8):self.extra.append((col,[ring[j],ring[(j+1)%8],(x,y,z+h*.35)]))
            self.coll.append(('cyl',(x,y,h*.615,0,0,0),(h*.16,h*.16,h*.77),col,8))
        else:
            col=r.choice(['#4e8548','#819d49','#5c915d','#699655','#397555','#9aa34b'])
            self.ball(x,y,h*.695,h*.312,col)
            self.ball(x+h*.19,y+h*.08,h*.585,.191*h,col,False)
            self.ball(x-h*.18,y-h*.057,h*.6,.16*h,col,False)
    def pad(self,x,y,r=6,z=0):
        self.cyl(x,y,z+.022,r,.05,'#386b69',solid=False,n=40)
        self.cyl(x,y,z+.049,.91*r,.008,'#fbf5d9',solid=False,n=40)
        self.cyl(x,y,z+.055,.84*r,.008,'#386b69',solid=False,n=40)
        for a in [-.31,.31]:self.flat(x+r*a,y,.165*r,1.06*r,'#f6e7b0',z+.068)
        self.flat(x,y,.62*r,.155*r,'#f6e7b0',z+.068)
        for i in range(4):
            u=i*pi/2
            self.flat(x+r*.92*cos(u),y+r*.92*sin(u),r*.14,r*.1,'#ffba31',z+.069,u)
    def faces(self):
        for typ,pose,dims,col,n in self.parts:
            x,y,z,rx,ry,rz=pose
            points,faces=primitive(typ,n)
            a,b,c=dims
            if not (rx or ry or rz):
                pts=[(x+i*a,y+j*b,z+k*c) for i,j,k in points]
            else:
                R=mat(rz,ry,rx)
                pts=[tuple(tt+i*a*r[0]+j*b*r[1]+k*c*r[2] for r,tt in zip(R,(x,y,z))) for i,j,k in points]
            for f in faces:yield col,[pts[i] for i in f]
        yield from self.extra
        yield from self.terrain
