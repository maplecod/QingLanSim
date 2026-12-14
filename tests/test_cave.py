"""山洞回归。直接检查待写入 STL 的三角网格及静态碰撞体。"""
import math
from collections import Counter,defaultdict
from unittest import TestCase

from terrain import cave
from terrain.geometry import Scene, norm


def _bounds(s):
    """以保守包围盒覆盖岩表、埋入支撑体、石块、树和路桩。"""
    for _,face in s.terrain:
        yield tuple((min(line),max(line)) for line in zip(*face))
    for kind,(x,y,z,_,_,yaw),dims,_,_ in s.coll:
        if kind=='box':
            a,b,c=[v/2 for v in dims]
            u,v=abs(math.cos(yaw)),abs(math.sin(yaw))
            h=(u*a+v*b,u*b+v*a,c)
        elif kind=='ball':
            h=dims
        else:
            h=(dims[0],dims[1],dims[2]/2)
        yield tuple((p-d,p+d) for p,d in zip((x,y,z),h))


def _cells(a,b):
    return range(math.floor(a/8),math.floor(b/8)+1)


def _height(x,y,faces):
    """由岩面重心坐标计算指定竖线上最低的正高度交点。"""
    low=math.inf
    for _,((a,b,c),(d,e,f),(g,h,i)) in faces:
        det=(d-a)*(h-b)-(e-b)*(g-a)
        if abs(det)<1e-9:continue
        u=((x-a)*(h-b)-(y-b)*(g-a))/det
        v=((y-b)*(d-a)-(x-a)*(e-b))/det
        if min(u,v,1.-u-v)<-1.e-8:continue
        t=c+(f-c)*u+(i-c)*v
        if t>0:low=min(low,t)
    return low


class CaveChecks(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scene=Scene('cave',0,0)
        cls.meta=cave.build(cls.scene)
        cls.index=defaultdict(list)
        for bounds in _bounds(cls.scene):
            xx,yy,zz=bounds
            if zz[1]<0 or zz[0]>5:continue
            for i in _cells(*xx):
                for j in _cells(*yy):cls.index[i,j].append(bounds)

    def test_manifold(self):
        directed=Counter()
        for _,face in self.scene.terrain:
            self.assertEqual(len(face),3)
            norm(*face)
            for a,b in zip(face,face[1:]+face[:1]):
                directed[a,b]+=1
        self.assertTrue(directed)
        for (a,b),n in directed.items():
            self.assertEqual(n,1)
            self.assertEqual(directed[b,a],1)

    def test_rock_height(self):
        s=self.scene.terrain
        for x,y in self.meta['roof_openings']:
            self.assertTrue(math.isinf(_height(x,y,s)))
        self.assertGreater(_height(0,148,s),16.)
        self.assertLess(_height(0,148,s),23.)
        self.assertGreater(_height(-56,84,s),2.45)
        self.assertLess(_height(-56,84,s),3.0)

    def test_entries_and_loops(self):
        upper,rock,air=cave._layout()
        self.assertTrue(rock.issubset(upper))
        portals={p for p in air if any((p[0]+i,p[1]+j) not in (air|rock)
                                        for i,j in ((1,0),(0,1),(-1,0),(0,-1)))}
        self.assertEqual(len(portals),4)
        for label in ('cave_east','cave_west'):
            line=self.meta['routes'][label]
            self.assertEqual(line[0],line[-1])
            self.assertGreater(sum(math.dist(p,q) for p,q in zip(line,line[1:])),350)

    def test_full_size_starts(self):
        # 以越野车含传感器外廓加余量，检查每个地面入口。起点不代表全线可通行。
        for name, line in self.meta['routes'].items():
            if name == 'cave_flight':
                continue
            (x, y, _), b = line[:2]
            angle = math.atan2(b[1]-y, b[0]-x)
            c, s = math.cos(angle), math.sin(angle)
            pts = [(x+u*c-v*s, y+u*s+v*c) for u in (-1.14, 4.03) for v in (-1.20, 1.20)]
            span = [(min(axis), max(axis)) for axis in zip(*pts)]+[(.012, 2.08)]
            for i in _cells(*span[0]):
                for j in _cells(*span[1]):
                    for ob in self.index[i,j]:
                        self.assertTrue(any(hi<u or lo>v for (lo,hi),(u,v) in zip(span,ob)), (name,ob))

    def test_route_clearance(self):
        """逐段覆盖整条路线，不仅检查稀疏航点。车体平面包络按后轴左右各 1.1 m。"""
        for name,line in self.meta['routes'].items():
            airborne=name=='cave_flight'
            half=.43 if airborne else 1.10
            for p,q in zip(line,line[1:]):
                n=math.ceil(math.dist(p,q)/.4)
                for k in range(n):
                    span=[]
                    for a,b in zip(p[:2],q[:2]):
                        v=a+(b-a)*k/n
                        w=a+(b-a)*(k+1)/n
                        span.append((min(v,w)-half,max(v,w)+half))
                    span.append((p[2]-.36,p[2]+.36) if airborne else (0.,1.10))
                    for i in _cells(*span[0]):
                        for j in _cells(*span[1]):
                            for obstacle in self.index[i,j]:
                                self.assertTrue(any(hi<u or lo>v for (lo,hi),(u,v) in zip(span,obstacle)),
                                                (name,span,obstacle))
